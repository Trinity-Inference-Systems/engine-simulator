//! The sensor bank: every chain, the supplies, the auxiliary models and the wheels, run
//! once per tick on the truth at `t_k` (sensors design, Sections 3.2 step 2, 4.1–4.9).

use esim_rng::{Philox4x32, stream_id};

use crate::aux::{AuxSpec, OilPressureModel};
use crate::edges::{EdgeBuf, Hermite, WheelFaults, WheelSpec, emit};
use crate::error::SensorError;
use crate::transfer::Transfer;

/// Where a channel reads its truth value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Location {
    /// A plant signal at `t_k`, by index.
    Signal(usize),
    /// Coolant temperature, thermal state `y_s` (K).
    Coolant,
    /// Oil temperature, thermal state `y_s` (K).
    Oil,
    /// Ambient pressure, boundary (Pa).
    AmbientPressure,
    /// Auxiliary oil gallery pressure, gauge (Pa) (Q15).
    OilGauge,
    /// Auxiliary rail pressure, gauge (Pa) (Q16).
    Rail,
    /// Scenario fuel supply temperature (K) (Q17).
    FuelSupplyT,
    /// Scenario ECU temperature (K) (Q17).
    EcuT,
    /// Scenario battery voltage (V) (Q17).
    Battery,
    /// Scenario throttle lever position in [0, 1].
    Throttle,
    /// Scenario water in fuel (1 wet, 0 dry).
    Wif,
    /// Output voltage of sensor supply `n` (0-based) (V).
    Supply(usize),
}

impl Location {
    /// Resolves a truth-column name: `thermal.t_coolant_k`, `thermal.t_oil_k`,
    /// `amb.p_pa`, `aux.p_oil_gauge_pa`, `aux.p_rail_pa`, `scn.fuel_supply_t_k`,
    /// `scn.ecu_t_k`, `scn.battery_v`, `scn.throttle`, `scn.wif`, `sup.<n>_v` (1-based), or
    /// a plant signal name.
    ///
    /// # Errors
    ///
    /// [`SensorError::UnknownLocation`] for anything else.
    pub fn resolve(name: &str, signals: &[String]) -> Result<Self, SensorError> {
        Ok(match name {
            "thermal.t_coolant_k" => Self::Coolant,
            "thermal.t_oil_k" => Self::Oil,
            "amb.p_pa" => Self::AmbientPressure,
            "aux.p_oil_gauge_pa" => Self::OilGauge,
            "aux.p_rail_pa" => Self::Rail,
            "scn.fuel_supply_t_k" => Self::FuelSupplyT,
            "scn.ecu_t_k" => Self::EcuT,
            "scn.battery_v" => Self::Battery,
            "scn.throttle" => Self::Throttle,
            "scn.wif" => Self::Wif,
            "sup.1_v" => Self::Supply(0),
            "sup.2_v" => Self::Supply(1),
            "sup.3_v" => Self::Supply(2),
            _ => Self::Signal(
                signals
                    .iter()
                    .position(|s| s == name)
                    .ok_or_else(|| SensorError::UnknownLocation(name.to_string()))?,
            ),
        })
    }
}

/// Scenario quantities used as locations (Q17).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scenario {
    /// Fuel supply temperature (K).
    pub fuel_supply_t_k: f64,
    /// ECU temperature (K).
    pub ecu_t_k: f64,
    /// Battery voltage (V).
    pub battery_v: f64,
    /// Throttle lever position in [0, 1].
    pub throttle: f64,
    /// Water in fuel.
    pub wif: bool,
}

/// The truth at `t_k` the sensors read.
#[derive(Clone, Copy, Debug)]
pub struct TruthView<'a> {
    /// Plant signals at `t_k`.
    pub signals: &'a [f64],
    /// Coolant temperature (K).
    pub t_coolant_k: f64,
    /// Oil temperature (K).
    pub t_oil_k: f64,
    /// Ambient pressure (Pa).
    pub p_amb_pa: f64,
    /// Crank speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Crank phase as the plant holds it (rad, wrapping at `phase_period_rad`).
    pub phase_rad: f64,
    /// Scenario quantities.
    pub scenario: Scenario,
    /// The controller's rail pressure set point held from `t_{k−1}` (Pa gauge).
    pub rail_set_pa: f64,
    /// Factor on the oil's kinematic viscosity (dimensionless, 1 for sound oil), the
    /// plant's oil fault hook, read by the oil pressure stand-in (Q15).
    pub oil_viscosity_factor: f64,
}

/// The wiring of one input pin (Q3, Q7, Q9).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circuit {
    /// ECU pull-up to the ADC reference (Ω), thermistor inputs.
    pub r_pull_up: Option<f64>,
    /// ECU pull-down to ground (Ω), voltage inputs.
    pub r_pull_down: Option<f64>,
    /// Signal wire series resistance (Ω).
    pub r_series: f64,
    /// Sensor output resistance (Ω), voltage outputs.
    pub r_source: f64,
    /// Sensor supply (0-based regulator), `None` for internal channels referred to the ADC
    /// reference.
    pub supply: Option<usize>,
    /// Internal to the ECU: no harness wiring, the transfer output is the pin voltage.
    pub internal: bool,
}

/// Unit-to-unit tolerance of a sensor (Q12), drawn once at tick 0 when enabled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tolerance {
    /// No tolerance.
    None,
    /// Offset uniform within ± this (SI units of the element).
    Uniform(f64),
    /// Thermistor temperature offset uniform within ± `at_25` (K) at 25 °C and ± `at_100`
    /// at 100 °C, linear in between and held beyond.
    Thermistor {
        /// Bound at 25 °C (K).
        at_25: f64,
        /// Bound at 100 °C (K).
        at_100: f64,
    },
}

/// One analog channel.
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelSpec {
    /// Channel id (`ect`, `map`, …).
    pub id: String,
    /// Truth location name.
    pub location: String,
    /// Element time constant (s); 0 for none (Q8).
    pub tau_s: f64,
    /// Transfer.
    pub transfer: Transfer,
    /// Wiring.
    pub circuit: Circuit,
    /// Pin noise standard deviation (V) (Q12).
    pub noise_v: f64,
    /// Unit tolerance.
    pub tolerance: Tolerance,
}

/// A sensor supply regulator (Q35).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupplySpec {
    /// Open-circuit voltage (V).
    pub v_nominal: f64,
    /// Output resistance (Ω).
    pub r_out: f64,
    /// Current limit (A).
    pub i_limit: f64,
}

/// The ADC (Q10).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Adc {
    /// Bits.
    pub bits: u8,
    /// Reference (V).
    pub v_ref: f64,
    /// Input clamp below ground and above the reference (V) (Q9).
    pub clamp_v: f64,
}

/// The sensor bank's description.
#[derive(Clone, Debug, PartialEq)]
pub struct SensorSpec {
    /// Controller tick (s).
    pub tick_s: f64,
    /// ADC.
    pub adc: Adc,
    /// Analog channels, in ADC channel order.
    pub channels: Vec<ChannelSpec>,
    /// Sensor supplies.
    pub supplies: Vec<SupplySpec>,
    /// Supply and return wire resistance (Ω) (Q9).
    pub r_supply_wire: f64,
    /// Resistance of a short (Ω).
    pub r_short: f64,
    /// Crank wheel.
    pub crank: WheelSpec,
    /// Pump wheel.
    pub pump: WheelSpec,
    /// Period of the plant's crank phase (rad).
    pub phase_period_rad: f64,
    /// Auxiliary models.
    pub aux: AuxSpec,
    /// Unit tolerance on (Q12; default off).
    pub tolerance_on: bool,
    /// Run seed.
    pub seed: u64,
}

/// A fault hook of a chain, a supply, an ADC channel or a wheel (sensors design, Section
/// 4.9).
#[derive(Clone, Debug, PartialEq)]
pub enum SensorFault {
    /// The element reads another truth column.
    LocationWrong(String),
    /// The location is stuck at this value (SI), or at its value when set if NaN.
    LocationStuck(f64),
    /// The location reads this much more (SI): a location effect such as a sensor in the
    /// wrong place.
    LocationOffset(f64),
    /// Element bias (SI).
    Bias(f64),
    /// Element gain factor.
    Gain(f64),
    /// Element drift (SI per second from the fault's start).
    Drift(f64),
    /// Element output stuck at its value when set.
    Stuck,
    /// Element time constant times this factor.
    Slow(f64),
    /// Added Gaussian noise at the element (SI standard deviation).
    Noise(f64),
    /// Intermittent dropout: the output holds during "off" dwell; mean dwells (s).
    Dropout {
        /// Mean connected dwell (s).
        tau_on_s: f64,
        /// Mean dropout dwell (s).
        tau_off_s: f64,
    },
    /// Quadratic nonlinearity: `y + c (y − x0)^2`.
    Quadratic {
        /// Coefficient (1/SI).
        c: f64,
        /// Reference value (SI).
        x0: f64,
    },
    /// A wrong transfer characteristic.
    Transfer(Transfer),
    /// Open signal wire.
    OpenSignal,
    /// Open sensor supply wire.
    OpenSupply,
    /// Open sensor return wire.
    OpenReturn,
    /// Signal short to ground.
    ShortGround,
    /// Signal short to the sensor supply.
    ShortSupply,
    /// Signal short to battery.
    ShortBattery,
    /// Added series resistance (Ω) (drift, contact resistance).
    SeriesResistance(f64),
    /// Leakage to ground (Ω).
    Leakage(f64),
    /// Intermittent contact of the signal wire; mean dwells (s).
    Intermittent {
        /// Mean connected dwell (s).
        tau_on_s: f64,
        /// Mean open dwell (s).
        tau_off_s: f64,
    },
    /// Supply output offset (V).
    SupplyOffset(f64),
    /// Supply output shorted to ground.
    SupplyShortGround,
    /// Supply output shorted to battery.
    SupplyShortBattery,
    /// Supply output open.
    SupplyOpen,
    /// ADC gain factor.
    AdcGain(f64),
    /// ADC offset (V).
    AdcOffset(f64),
    /// ADC bit (0-based) stuck at a value.
    AdcStuckBit {
        /// Bit.
        bit: u8,
        /// Value.
        value: bool,
    },
    /// ADC channel stuck at a count.
    AdcStuckCount(u16),
    /// Wheel open circuit: no edges.
    MissingEdges,
    /// One tooth (index) without an edge.
    MissingTooth(usize),
    /// Extra edges at a Poisson rate (1/s).
    ExtraEdges(f64),
    /// Wheel timing offset (rad of the wheel).
    TimingOffset(f64),
    /// Crank and pump inputs swapped (target `crank` or `pump`).
    Swap,
}

impl SensorFault {
    fn name(&self) -> &'static str {
        match self {
            Self::LocationWrong(_) => "location_wrong",
            Self::LocationStuck(_) => "location_stuck",
            Self::LocationOffset(_) => "location_offset",
            Self::Bias(_) => "bias",
            Self::Gain(_) => "gain",
            Self::Drift(_) => "drift",
            Self::Stuck => "stuck",
            Self::Slow(_) => "slow",
            Self::Noise(_) => "noise",
            Self::Dropout { .. } => "dropout",
            Self::Quadratic { .. } => "quadratic",
            Self::Transfer(_) => "transfer",
            Self::OpenSignal => "open_signal",
            Self::OpenSupply => "open_supply",
            Self::OpenReturn => "open_return",
            Self::ShortGround => "short_ground",
            Self::ShortSupply => "short_supply",
            Self::ShortBattery => "short_battery",
            Self::SeriesResistance(_) => "series_resistance",
            Self::Leakage(_) => "leakage",
            Self::Intermittent { .. } => "intermittent",
            Self::SupplyOffset(_) => "supply_offset",
            Self::SupplyShortGround => "supply_short_ground",
            Self::SupplyShortBattery => "supply_short_battery",
            Self::SupplyOpen => "supply_open",
            Self::AdcGain(_) => "adc_gain",
            Self::AdcOffset(_) => "adc_offset",
            Self::AdcStuckBit { .. } => "adc_stuck_bit",
            Self::AdcStuckCount(_) => "adc_stuck_count",
            Self::MissingEdges => "missing_edges",
            Self::MissingTooth(_) => "missing_tooth",
            Self::ExtraEdges(_) => "extra_edges",
            Self::TimingOffset(_) => "timing_offset",
            Self::Swap => "swap",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Markov {
    tau_on_s: f64,
    tau_off_s: f64,
    off: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum StuckState {
    /// Armed before the channel's first sample; latches on the first tick.
    Pending,
    /// Latched at this SI value.
    Latched(f64),
}

#[derive(Clone, Debug, Default, PartialEq)]
struct ChainFaults {
    loc_wrong: Option<Location>,
    loc_stuck: Option<StuckState>,
    loc_offset: f64,
    bias: f64,
    gain: Option<f64>,
    drift: Option<(f64, u64)>,
    stuck: Option<StuckState>,
    slow: Option<f64>,
    noise: f64,
    dropout: Option<Markov>,
    quadratic: Option<(f64, f64)>,
    transfer: Option<Transfer>,
    open_signal: bool,
    open_supply: bool,
    open_return: bool,
    short_ground: bool,
    short_supply: bool,
    short_battery: bool,
    r_series_add: f64,
    leak_gnd: Option<f64>,
    intermittent: Option<Markov>,
    adc_gain: Option<f64>,
    adc_offset: f64,
    adc_bit: Option<(u8, bool)>,
    adc_count: Option<u16>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct SupplyFaults {
    offset: f64,
    short_ground: bool,
    short_battery: bool,
    open: bool,
}

#[derive(Clone, Debug)]
struct Chain {
    spec: ChannelSpec,
    loc: Location,
    alpha: f64,
    unit_draw: f64,
    y: f64,
    started: bool,
    faults: ChainFaults,
    noise_stream: u64,
    unit_stream: u64,
    elem_noise_stream: u64,
    dropout_stream: u64,
    intermittent_stream: u64,
    // Truth columns of the last sample.
    loc_v: f64,
    elem_v: f64,
    xdcr_v: f64,
    pin_v: f64,
}

/// Inputs of the controller at one tick: ADC counts per analog channel and edge
/// timestamps of the two speed inputs. Nothing else crosses to the controller.
#[derive(Clone, Debug, PartialEq)]
pub struct EcuInputs {
    /// Tick index.
    pub tick: u64,
    /// ADC counts, in the channel order of the sensor description.
    pub counts: Vec<u16>,
    /// Crank input edges of `[t_{k−1}, t_k)`.
    pub crank: EdgeBuf,
    /// Pump input edges of `[t_{k−1}, t_k)`.
    pub pump: EdgeBuf,
}

impl EcuInputs {
    /// Inputs for `n_channels` analog channels.
    #[must_use]
    pub fn new(n_channels: usize) -> Self {
        Self {
            tick: 0,
            counts: vec![0; n_channels],
            crank: EdgeBuf::default(),
            pump: EdgeBuf::default(),
        }
    }
}

/// The sensor bank.
#[derive(Clone, Debug)]
pub struct SensorBank {
    spec: SensorSpec,
    signal_names: Vec<String>,
    chains: Vec<Chain>,
    supply_faults: Vec<SupplyFaults>,
    supply_v: Vec<f64>,
    oil: OilPressureModel,
    alpha_rail: f64,
    p_oil_gauge: f64,
    p_rail: f64,
    p_rail_set: f64,
    p_amb: f64,
    scn: Scenario,
    rng: Philox4x32,
    crank_faults: WheelFaults,
    pump_faults: WheelFaults,
    swap: bool,
    extra_streams: [u64; 2],
    theta: f64,
    phase_prev: f64,
    omega_prev: f64,
    started: bool,
    edges_crank: usize,
    edges_pump: usize,
}

fn lag_alpha(dt: f64, tau: f64) -> f64 {
    if tau > 0.0 {
        1.0 - libm::exp(-dt / tau)
    } else {
        1.0
    }
}

fn validate_transfer(t: &Transfer) -> Result<(), SensorError> {
    match t {
        Transfer::Thermistor(_) => Ok(()),
        Transfer::Ratiometric {
            p_min,
            p_max,
            lo,
            span,
        } => {
            if !(p_min.is_finite()
                && p_max.is_finite()
                && *p_max > *p_min
                && lo.is_finite()
                && span.is_finite())
            {
                return Err(SensorError::BadParameter(
                    "ratiometric transfer requires finite parameters with p_max > p_min".into(),
                ));
            }
            Ok(())
        }
        Transfer::Potentiometer { lo, span } => {
            if !(lo.is_finite() && span.is_finite()) {
                return Err(SensorError::BadParameter(
                    "potentiometer transfer parameters must be finite".into(),
                ));
            }
            Ok(())
        }
        Transfer::Level { dry_v, wet_v } => {
            if !(dry_v.is_finite() && wet_v.is_finite()) {
                return Err(SensorError::BadParameter(
                    "level transfer voltages must be finite".into(),
                ));
            }
            Ok(())
        }
        Transfer::Divider { ratio } => {
            if !ratio.is_finite() {
                return Err(SensorError::BadParameter(
                    "divider ratio must be finite".into(),
                ));
            }
            Ok(())
        }
    }
}

impl SensorBank {
    /// The bank of `spec`, resolving locations against the plant's `signal_names`.
    ///
    /// # Errors
    ///
    /// [`SensorError`] for an unknown location, a supply index out of range, an invalid
    /// parameter or a rejected auxiliary model.
    pub fn build(spec: &SensorSpec, signal_names: &[String]) -> Result<Self, SensorError> {
        if !(spec.tick_s.is_finite() && spec.tick_s > 0.0) {
            return Err(SensorError::BadParameter(
                "tick_s must be finite and positive".into(),
            ));
        }
        if !(1..=16).contains(&spec.adc.bits) {
            return Err(SensorError::BadParameter(format!(
                "adc.bits {} out of 1..=16",
                spec.adc.bits
            )));
        }
        if !(spec.adc.v_ref.is_finite() && spec.adc.v_ref > 0.0) {
            return Err(SensorError::BadParameter(
                "adc.v_ref must be finite and positive".into(),
            ));
        }
        if !(spec.adc.clamp_v.is_finite() && spec.adc.clamp_v >= 0.0) {
            return Err(SensorError::BadParameter(
                "adc.clamp_v must be finite and non-negative".into(),
            ));
        }
        if !(spec.phase_period_rad.is_finite() && spec.phase_period_rad > 0.0) {
            return Err(SensorError::BadParameter(
                "phase_period_rad must be finite and positive".into(),
            ));
        }
        if !(spec.r_short.is_finite() && spec.r_short > 0.0) {
            return Err(SensorError::BadParameter(
                "r_short must be finite and positive".into(),
            ));
        }
        if !(spec.r_supply_wire.is_finite() && spec.r_supply_wire >= 0.0) {
            return Err(SensorError::BadParameter(
                "r_supply_wire must be finite and non-negative".into(),
            ));
        }
        if !(spec.aux.rail_tau_s.is_finite() && spec.aux.rail_tau_s >= 0.0) {
            return Err(SensorError::BadParameter(
                "aux.rail_tau_s must be finite and non-negative".into(),
            ));
        }
        spec.crank.validate()?;
        spec.pump.validate()?;
        for (idx, s) in spec.supplies.iter().enumerate() {
            if !(s.v_nominal.is_finite()
                && s.v_nominal >= 0.0
                && s.r_out.is_finite()
                && s.r_out >= 0.0
                && s.i_limit.is_finite()
                && s.i_limit >= 0.0)
            {
                return Err(SensorError::BadParameter(format!(
                    "supply {} has invalid parameters",
                    idx + 1
                )));
            }
        }
        let rng = Philox4x32::new(spec.seed);
        let mut chains = Vec::with_capacity(spec.channels.len());
        for c in &spec.channels {
            if !(c.tau_s.is_finite() && c.tau_s >= 0.0) {
                return Err(SensorError::BadParameter(format!(
                    "{}: tau_s must be finite and non-negative",
                    c.id
                )));
            }
            if !(c.noise_v.is_finite() && c.noise_v >= 0.0) {
                return Err(SensorError::BadParameter(format!(
                    "{}: noise_v must be finite and non-negative",
                    c.id
                )));
            }
            if let Some(r) = c.circuit.r_pull_up
                && !(r.is_finite() && r > 0.0)
            {
                return Err(SensorError::BadParameter(format!(
                    "{}: r_pull_up must be finite and positive",
                    c.id
                )));
            }
            if let Some(r) = c.circuit.r_pull_down
                && !(r.is_finite() && r > 0.0)
            {
                return Err(SensorError::BadParameter(format!(
                    "{}: r_pull_down must be finite and positive",
                    c.id
                )));
            }
            if !(c.circuit.r_series.is_finite()
                && c.circuit.r_series >= 0.0
                && c.circuit.r_source.is_finite()
                && c.circuit.r_source >= 0.0)
            {
                return Err(SensorError::BadParameter(format!(
                    "{}: circuit resistances must be finite and non-negative",
                    c.id
                )));
            }
            if let Some(s) = c.circuit.supply
                && s >= spec.supplies.len()
            {
                return Err(SensorError::BadParameter(format!(
                    "{}: supply {} out of range",
                    c.id,
                    s + 1
                )));
            }
            validate_transfer(&c.transfer)?;
            let loc = Location::resolve(&c.location, signal_names)?;
            if let Location::Supply(n) = loc
                && n >= spec.supplies.len()
            {
                return Err(SensorError::UnknownLocation(c.location.clone()));
            }
            chains.push(Chain {
                loc,
                alpha: lag_alpha(spec.tick_s, c.tau_s),
                unit_draw: 0.0,
                y: 0.0,
                started: false,
                faults: ChainFaults::default(),
                noise_stream: stream_id(&format!("sensor.{}.noise", c.id)),
                unit_stream: stream_id(&format!("sensor.{}.unit", c.id)),
                elem_noise_stream: stream_id(&format!("sensor.{}.element_noise", c.id)),
                dropout_stream: stream_id(&format!("sensor.{}.dropout", c.id)),
                intermittent_stream: stream_id(&format!("wiring.{}.intermittent", c.id)),
                loc_v: 0.0,
                elem_v: 0.0,
                xdcr_v: 0.0,
                pin_v: 0.0,
                spec: c.clone(),
            });
        }
        Ok(Self {
            oil: OilPressureModel::new(&spec.aux)?,
            alpha_rail: lag_alpha(spec.tick_s, spec.aux.rail_tau_s),
            supply_faults: vec![SupplyFaults::default(); spec.supplies.len()],
            supply_v: spec.supplies.iter().map(|s| s.v_nominal).collect(),
            spec: spec.clone(),
            signal_names: signal_names.to_vec(),
            chains,
            p_oil_gauge: 0.0,
            p_rail: 0.0,
            p_rail_set: 0.0,
            p_amb: 0.0,
            scn: Scenario {
                fuel_supply_t_k: 0.0,
                ecu_t_k: 0.0,
                battery_v: 0.0,
                throttle: 0.0,
                wif: false,
            },
            rng,
            crank_faults: WheelFaults::default(),
            pump_faults: WheelFaults::default(),
            swap: false,
            extra_streams: [
                stream_id("sensor.crank.extra_edges"),
                stream_id("sensor.pump.extra_edges"),
            ],
            theta: 0.0,
            phase_prev: 0.0,
            omega_prev: 0.0,
            started: false,
            edges_crank: 0,
            edges_pump: 0,
        })
    }

    /// The description.
    #[must_use]
    pub fn spec(&self) -> &SensorSpec {
        &self.spec
    }

    /// Channel index of `id`.
    #[must_use]
    pub fn channel(&self, id: &str) -> Option<usize> {
        self.chains.iter().position(|c| c.spec.id == id)
    }

    fn location_value(&self, loc: Location, t: &TruthView<'_>) -> f64 {
        match loc {
            Location::Signal(i) => t.signals.get(i).copied().unwrap_or(0.0),
            Location::Coolant => t.t_coolant_k,
            Location::Oil => t.t_oil_k,
            Location::AmbientPressure => t.p_amb_pa,
            Location::OilGauge => self.p_oil_gauge,
            Location::Rail => self.p_rail,
            Location::FuelSupplyT => t.scenario.fuel_supply_t_k,
            Location::EcuT => t.scenario.ecu_t_k,
            Location::Battery => t.scenario.battery_v,
            Location::Throttle => t.scenario.throttle,
            Location::Wif => f64::from(u8::from(t.scenario.wif)),
            Location::Supply(n) => self.supply_v.get(n).copied().unwrap_or(0.0),
        }
    }

    /// Step 2 of the tick: auxiliary models over `[t_{k−1}, t_k)` with the inputs held at
    /// `t_{k−1}`, every chain sampled at `t_k`, the edges of `[t_{k−1}, t_k)`. Writes the
    /// controller inputs into `out`; no allocation.
    #[allow(clippy::too_many_lines)]
    pub fn sample(&mut self, k: u64, t: &TruthView<'_>, out: &mut EcuInputs) {
        let dt_ns = libm::round(self.spec.tick_s * 1e9) as u64;
        // Auxiliary models (Q15, Q16): oil pressure algebraic in the held speed and oil
        // temperature; rail pressure lags the controller's set point held from t_{k−1}
        // (zero-tick pass-through when rail_tau_s == 0).
        self.p_rail_set = t.rail_set_pa;
        if self.started {
            self.p_rail += self.alpha_rail * (self.p_rail_set - self.p_rail);
        } else {
            self.p_rail = self.p_rail_set;
        }
        self.p_oil_gauge =
            self.oil
                .pressure_gauge_pa(t.omega_rad_per_s, t.t_oil_k, t.oil_viscosity_factor);
        self.p_amb = t.p_amb_pa;
        self.scn = t.scenario;
        // Supplies (Q35): Thevenin source (v_nominal behind r_out, feeding the harness
        // through r_supply_wire); the sensors' normal load is not modelled, so the output
        // is the open-circuit voltage unless faulted. A short to ground draws the
        // Thevenin short current v_nominal / (r_out + r_supply_wire + r_short) capped by
        // i_limit, yielding i_short * r_short across the short; an open supply reads 0 V
        // on both the supply monitor and dependent sensors.
        for (i, s) in self.spec.supplies.iter().enumerate() {
            let f = self.supply_faults[i];
            self.supply_v[i] = if f.open {
                0.0
            } else if f.short_battery {
                t.scenario.battery_v
            } else if f.short_ground {
                let r_total = s.r_out + self.spec.r_supply_wire + self.spec.r_short;
                let i_short = (s.v_nominal / r_total).min(s.i_limit);
                (i_short * self.spec.r_short).min(s.v_nominal)
            } else {
                (s.v_nominal + f.offset).max(0.0)
            };
        }
        let adc = self.spec.adc;
        let full = f64::from(1u32 << adc.bits);
        let max_count = (1u32 << adc.bits) - 1;
        for i in 0..self.chains.len() {
            let loc = {
                let c = &self.chains[i];
                let l = c.faults.loc_wrong.unwrap_or(c.loc);
                match c.faults.loc_stuck {
                    Some(StuckState::Latched(v)) => v,
                    Some(StuckState::Pending) => {
                        let live = self.location_value(l, t) + c.faults.loc_offset;
                        self.chains[i].faults.loc_stuck = Some(StuckState::Latched(live));
                        live
                    }
                    None => self.location_value(l, t) + c.faults.loc_offset,
                }
            };
            let v_bat = t.scenario.battery_v;
            let v_sup = match self.chains[i].spec.circuit.supply {
                Some(s) if self.supply_faults[s].open => 0.0,
                Some(s) => self.supply_v[s],
                None => adc.v_ref,
            };
            let rng = self.rng;
            let dt = self.spec.tick_s;
            let tolerance_on = self.spec.tolerance_on;
            let c = &mut self.chains[i];
            c.loc_v = loc;
            // Unit tolerance (Q12): draw the unit's sample w in [-1, 1] once at the
            // first sample from stream `sensor.<id>.unit`, and evaluate the bound at the
            // live location so thermistor tolerance scales smoothly between 25 °C and
            // 100 °C as temperature changes.
            if !c.started && tolerance_on {
                c.unit_draw = 2.0 * rng.uniform(c.unit_stream, 0) - 1.0;
            }
            let unit_offset = if tolerance_on {
                match c.spec.tolerance {
                    Tolerance::None => 0.0,
                    Tolerance::Uniform(b) => c.unit_draw * b,
                    Tolerance::Thermistor { at_25, at_100 } => {
                        let x = ((loc - 298.15) / 75.0).clamp(0.0, 1.0);
                        c.unit_draw * (at_25 + (at_100 - at_25) * x)
                    }
                }
            } else {
                0.0
            };
            // Element dynamics: first-order lag, settled at the first input.
            let x = loc + unit_offset;
            let alpha = match c.faults.slow {
                Some(f) => lag_alpha(dt, c.spec.tau_s * f),
                None => c.alpha,
            };
            let dropout_off = match &mut c.faults.dropout {
                Some(m) => markov_step(m, &rng, c.dropout_stream, k, dt),
                None => false,
            };
            if !c.started {
                c.y = x;
                c.started = true;
            } else if !matches!(c.faults.stuck, Some(StuckState::Latched(_))) && !dropout_off {
                c.y += alpha * (x - c.y);
            }
            let mut e = c.y;
            if let Some(g) = c.faults.gain {
                e *= g;
            }
            e += c.faults.bias;
            if let Some((rate, k0)) = c.faults.drift {
                e += rate * k.saturating_sub(k0) as f64 * dt;
            }
            if let Some((q, x0)) = c.faults.quadratic {
                e += q * (e - x0) * (e - x0);
            }
            if c.faults.noise > 0.0 {
                e += c.faults.noise * rng.normal(c.elem_noise_stream, k);
            }
            match c.faults.stuck {
                Some(StuckState::Latched(s)) => e = s,
                Some(StuckState::Pending) => c.faults.stuck = Some(StuckState::Latched(e)),
                None => {}
            }
            c.elem_v = e;
            let transfer = c.faults.transfer.as_ref().unwrap_or(&c.spec.transfer);
            let xdcr = transfer.eval(e, v_sup);
            c.xdcr_v = xdcr;
            // Wiring: one linear node per pin.
            let cir = c.spec.circuit;
            let intermittent_open = match &mut c.faults.intermittent {
                Some(m) => markov_step(m, &rng, c.intermittent_stream, k, dt),
                None => false,
            };
            let mut pin = if cir.internal {
                xdcr
            } else {
                let f = &c.faults;
                let (mut g, mut gv) = (0.0, 0.0);
                if let Some(r) = cir.r_pull_up {
                    g += 1.0 / r;
                    gv += adc.v_ref / r;
                }
                if let Some(r) = cir.r_pull_down {
                    g += 1.0 / r;
                }
                let sensor_connected = !(f.open_signal || intermittent_open);
                let r_wire = cir.r_series + f.r_series_add;
                if sensor_connected {
                    if transfer.is_resistive() {
                        // Thermistor to sensor ground through the signal wire (a
                        // thermistor has no supply wire; its return is the ECU ground).
                        let r_tot = xdcr + r_wire;
                        if !f.open_return && r_tot > 0.0 {
                            g += 1.0 / r_tot;
                        }
                    } else if !(f.open_supply || f.open_return) {
                        let r = cir.r_source + r_wire;
                        if r > 0.0 {
                            g += 1.0 / r;
                            gv += xdcr / r;
                        }
                    }
                }
                let rs = self.spec.r_short;
                if f.short_ground {
                    g += 1.0 / rs;
                }
                if let Some(r) = f.leak_gnd
                    && r > 0.0
                {
                    g += 1.0 / r;
                }
                if f.short_battery {
                    g += 1.0 / rs;
                    gv += v_bat / rs;
                }
                if f.short_supply {
                    g += 1.0 / rs;
                    gv += v_sup / rs;
                }
                if g > 0.0 { gv / g } else { 0.0 }
            };
            if c.spec.noise_v > 0.0 {
                pin += c.spec.noise_v * rng.normal(c.noise_stream, k);
            }
            pin = if pin.is_finite() {
                pin.clamp(-adc.clamp_v, adc.v_ref + adc.clamp_v)
            } else {
                0.0
            };
            c.pin_v = pin;
            // ADC (Q10).
            let f = &c.faults;
            let v = pin * f.adc_gain.unwrap_or(1.0) + f.adc_offset;
            let raw_count = if v.is_finite() {
                libm::floor(v / adc.v_ref * full).clamp(0.0, f64::from(max_count)) as u32
            } else {
                0
            };
            let mut count = raw_count;
            if let Some((bit, val)) = f.adc_bit {
                if val {
                    count |= 1 << bit;
                } else {
                    count &= !(1 << bit);
                }
            }
            if let Some(s) = f.adc_count {
                count = u32::from(s);
            }
            if let Some(slot) = out.counts.get_mut(i) {
                *slot = count.min(max_count) as u16;
            }
        }
        // Wheels: unwrap the plant's crank phase around the speed-predicted advance,
        // interpolate over the tick, emit edges.
        out.crank.clear();
        out.pump.clear();
        if self.started {
            let period = self.spec.phase_period_rad;
            let d_raw = t.phase_rad - self.phase_prev;
            let d_est = if self.omega_prev.is_finite() && t.omega_rad_per_s.is_finite() {
                0.5 * (self.omega_prev + t.omega_rad_per_s) * self.spec.tick_s
            } else if self.omega_prev.is_finite() {
                self.omega_prev * self.spec.tick_s
            } else {
                0.0
            };
            let d = if d_raw.is_finite() && d_est.is_finite() {
                d_raw + libm::round((d_est - d_raw) / period) * period
            } else {
                0.0
            };
            let th1 = self.theta + d;
            let h = Hermite {
                th0: self.theta,
                th1,
                m0: self.omega_prev * self.spec.tick_s,
                m1: t.omega_rad_per_s * self.spec.tick_s,
            };
            let t0_ns = k.saturating_sub(1).saturating_mul(dt_ns);
            let (a, b) = if self.swap {
                (&mut out.pump, &mut out.crank)
            } else {
                (&mut out.crank, &mut out.pump)
            };
            emit(&self.spec.crank, &self.crank_faults, &h, t0_ns, dt_ns, a);
            emit(&self.spec.pump, &self.pump_faults, &h, t0_ns, dt_ns, b);
            for (j, f) in [self.crank_faults, self.pump_faults].iter().enumerate() {
                let lambda = f.extra_rate_per_s * self.spec.tick_s;
                if lambda > 0.0 && lambda.is_finite() {
                    let mut s_acc = 0.0;
                    for idx in 0..crate::edges::EDGE_CAPACITY {
                        let blk = self.rng.block(
                            self.extra_streams[j],
                            k.wrapping_mul(64).wrapping_add((idx / 2) as u64),
                        );
                        let u = if idx % 2 == 0 {
                            esim_rng::uniform(blk[0], blk[1])
                        } else {
                            esim_rng::uniform(blk[2], blk[3])
                        };
                        s_acc += -libm::log(u) / lambda;
                        if s_acc >= 1.0 {
                            break;
                        }
                        let t_us =
                            libm::floor((t0_ns as f64 + s_acc * dt_ns as f64) / 1000.0) as u64;
                        let buf = if (j == 0) != self.swap {
                            &mut out.crank
                        } else {
                            &mut out.pump
                        };
                        buf.push(t_us);
                    }
                }
            }
            self.theta = th1;
        } else {
            self.theta = if t.phase_rad.is_finite() {
                t.phase_rad
            } else {
                0.0
            };
        }
        self.edges_crank = out.crank.as_slice().len();
        self.edges_pump = out.pump.as_slice().len();
        self.phase_prev = t.phase_rad;
        self.omega_prev = t.omega_rad_per_s;
        self.started = true;
        out.tick = k;
    }

    /// Names and units of the truth columns [`Self::truth_row`] writes; `signal_units`
    /// gives the units of the plant signals (in the order of the names the bank was built
    /// with).
    #[must_use]
    pub fn truth_columns<'a>(&self, signal_units: &[&'a str]) -> Vec<(String, &'a str)> {
        let mut v = Vec::new();
        for c in &self.chains {
            let unit = match c.loc {
                Location::Signal(i) => signal_units.get(i).copied().unwrap_or("1"),
                l => loc_unit(l),
            };
            v.push((format!("loc.{}", c.spec.id), unit));
            v.push((format!("elem.{}", c.spec.id), unit));
            v.push((
                format!("xdcr.{}", c.spec.id),
                if c.spec.transfer.is_resistive() {
                    "ohm"
                } else {
                    "V"
                },
            ));
            v.push((format!("pin.{}_v", c.spec.id), "V"));
        }
        for i in 0..self.spec.supplies.len() {
            v.push((format!("sup.{}_v", i + 1), "V"));
        }
        for (n, u) in [
            ("loc.crank_rad", "rad"),
            ("xdcr.crank", "count"),
            ("xdcr.pump", "count"),
            ("aux.p_oil_pa", "Pa"),
            ("aux.p_rail_pa", "Pa"),
            ("aux.p_rail_set_pa", "Pa"),
            ("scn.fuel_supply_t_k", "K"),
            ("scn.ecu_t_k", "K"),
            ("scn.battery_v", "V"),
            ("scn.throttle", "1"),
            ("scn.wif", "1"),
        ] {
            v.push((n.to_string(), u));
        }
        v
    }

    /// The truth columns of the last sample, in [`Self::truth_columns`] order, appended to
    /// `out`. `aux.p_oil_pa` is absolute (gauge plus ambient).
    pub fn truth_row(&self, out: &mut Vec<f64>) {
        for c in &self.chains {
            out.extend_from_slice(&[c.loc_v, c.elem_v, c.xdcr_v, c.pin_v]);
        }
        out.extend_from_slice(&self.supply_v);
        out.extend_from_slice(&[
            self.theta,
            self.edges_crank as f64,
            self.edges_pump as f64,
            self.p_oil_gauge + self.p_amb,
            self.p_rail,
            self.p_rail_set,
            self.scn.fuel_supply_t_k,
            self.scn.ecu_t_k,
            self.scn.battery_v,
            self.scn.throttle,
            f64::from(u8::from(self.scn.wif)),
        ]);
    }

    /// The oil pressure model.
    #[must_use]
    pub fn oil_model(&self) -> &OilPressureModel {
        &self.oil
    }

    /// Element output of channel `i` (SI) of the last sample.
    #[must_use]
    pub fn element(&self, i: usize) -> f64 {
        self.chains[i].elem_v
    }

    /// Pin voltage of channel `i` of the last sample (V).
    #[must_use]
    pub fn pin(&self, i: usize) -> f64 {
        self.chains[i].pin_v
    }

    /// Sets (`on`) or clears a fault hook on `target`: a channel id, `sup1`–`sup3`,
    /// `crank` or `pump`, at tick `k` (drift starts there).
    ///
    /// # Errors
    ///
    /// [`SensorError::UnknownTarget`], [`SensorError::FaultNotApplicable`],
    /// [`SensorError::UnknownLocation`], or [`SensorError::BadParameter`].
    #[allow(clippy::too_many_lines)]
    pub fn set_fault(
        &mut self,
        target: &str,
        fault: &SensorFault,
        on: bool,
        k: u64,
    ) -> Result<(), SensorError> {
        let na = || SensorError::FaultNotApplicable {
            target: target.to_string(),
            fault: fault.name().to_string(),
        };
        let bad =
            |msg: &str| SensorError::BadParameter(format!("{target} {}: {msg}", fault.name()));
        if let Some(n) = target
            .strip_prefix("sup")
            .and_then(|s| s.parse::<usize>().ok())
        {
            let f = self
                .supply_faults
                .get_mut(n.wrapping_sub(1))
                .ok_or_else(|| SensorError::UnknownTarget(target.to_string()))?;
            match fault {
                SensorFault::SupplyOffset(v) => {
                    if on && !v.is_finite() {
                        return Err(bad("offset must be finite"));
                    }
                    f.offset = if on { *v } else { 0.0 };
                }
                SensorFault::SupplyShortGround => f.short_ground = on,
                SensorFault::SupplyShortBattery => f.short_battery = on,
                SensorFault::SupplyOpen => f.open = on,
                _ => return Err(na()),
            }
            return Ok(());
        }
        if target == "crank" || target == "pump" {
            let n_angles = if target == "crank" {
                self.spec.crank.angles_rad.len()
            } else {
                self.spec.pump.angles_rad.len()
            };
            let w = if target == "crank" {
                &mut self.crank_faults
            } else {
                &mut self.pump_faults
            };
            match fault {
                SensorFault::MissingEdges => w.open = on,
                SensorFault::MissingTooth(i) => {
                    if on && *i >= n_angles {
                        return Err(bad("tooth index out of range"));
                    }
                    w.missing_tooth = on.then_some(*i);
                }
                SensorFault::ExtraEdges(r) => {
                    if on && !(r.is_finite() && *r >= 0.0) {
                        return Err(bad("extra edge rate must be finite and non-negative"));
                    }
                    w.extra_rate_per_s = if on { *r } else { 0.0 };
                }
                SensorFault::TimingOffset(a) => {
                    if on && !a.is_finite() {
                        return Err(bad("timing offset must be finite"));
                    }
                    w.offset_rad = if on { *a } else { 0.0 };
                }
                SensorFault::Swap => self.swap = on,
                _ => return Err(na()),
            }
            return Ok(());
        }
        let i = self
            .channel(target)
            .ok_or_else(|| SensorError::UnknownTarget(target.to_string()))?;
        let wrong = match fault {
            SensorFault::LocationWrong(n) if on => {
                let loc = Location::resolve(n, &self.signal_names)?;
                if let Location::Supply(s) = loc
                    && s >= self.spec.supplies.len()
                {
                    return Err(SensorError::UnknownLocation(n.clone()));
                }
                Some(loc)
            }
            _ => None,
        };
        let adc_bits = self.spec.adc.bits;
        let c = &mut self.chains[i];
        let f = &mut c.faults;
        let markov = |a: f64, b: f64| -> Result<Markov, SensorError> {
            if !(a.is_finite() && a > 0.0 && b.is_finite() && b > 0.0) {
                return Err(bad("dwell times must be finite and positive"));
            }
            Ok(Markov {
                tau_on_s: a,
                tau_off_s: b,
                off: false,
            })
        };
        match fault {
            SensorFault::LocationWrong(_) => f.loc_wrong = wrong,
            SensorFault::LocationStuck(v) => {
                f.loc_stuck = if on {
                    if v.is_nan() {
                        Some(if c.started {
                            StuckState::Latched(c.loc_v)
                        } else {
                            StuckState::Pending
                        })
                    } else if v.is_finite() {
                        Some(StuckState::Latched(*v))
                    } else {
                        return Err(bad("stuck value must be finite or NaN"));
                    }
                } else {
                    None
                };
            }
            SensorFault::LocationOffset(d) => {
                if on && !d.is_finite() {
                    return Err(bad("offset must be finite"));
                }
                f.loc_offset = if on { *d } else { 0.0 };
            }
            SensorFault::Bias(b) => {
                if on && !b.is_finite() {
                    return Err(bad("bias must be finite"));
                }
                f.bias = if on { *b } else { 0.0 };
            }
            SensorFault::Gain(g) => {
                if on && !g.is_finite() {
                    return Err(bad("gain must be finite"));
                }
                f.gain = on.then_some(*g);
            }
            SensorFault::Drift(r) => {
                if on && !r.is_finite() {
                    return Err(bad("drift rate must be finite"));
                }
                f.drift = on.then_some((*r, k));
            }
            SensorFault::Stuck => {
                f.stuck = if on {
                    Some(if c.started {
                        StuckState::Latched(c.elem_v)
                    } else {
                        StuckState::Pending
                    })
                } else {
                    None
                };
            }
            SensorFault::Slow(x) => {
                if on && !(x.is_finite() && *x >= 0.0) {
                    return Err(bad("slow factor must be finite and non-negative"));
                }
                f.slow = on.then_some(*x);
            }
            SensorFault::Noise(s) => {
                if on && !(s.is_finite() && *s >= 0.0) {
                    return Err(bad("noise std dev must be finite and non-negative"));
                }
                f.noise = if on { *s } else { 0.0 };
            }
            SensorFault::Dropout {
                tau_on_s,
                tau_off_s,
            } => {
                f.dropout = if on {
                    Some(markov(*tau_on_s, *tau_off_s)?)
                } else {
                    None
                };
            }
            SensorFault::Quadratic { c: q, x0 } => {
                if on && !(q.is_finite() && x0.is_finite()) {
                    return Err(bad("quadratic parameters must be finite"));
                }
                f.quadratic = on.then_some((*q, *x0));
            }
            SensorFault::Transfer(t) => {
                if on {
                    validate_transfer(t)?;
                }
                f.transfer = on.then(|| t.clone());
            }
            SensorFault::OpenSignal => f.open_signal = on,
            SensorFault::OpenSupply => f.open_supply = on,
            SensorFault::OpenReturn => f.open_return = on,
            SensorFault::ShortGround => f.short_ground = on,
            SensorFault::ShortSupply => f.short_supply = on,
            SensorFault::ShortBattery => f.short_battery = on,
            SensorFault::SeriesResistance(r) => {
                if on && !(r.is_finite() && *r >= 0.0) {
                    return Err(bad("series resistance must be finite and non-negative"));
                }
                f.r_series_add = if on { *r } else { 0.0 };
            }
            SensorFault::Leakage(r) => {
                if on && !(r.is_finite() && *r > 0.0) {
                    return Err(bad("leakage resistance must be finite and positive"));
                }
                f.leak_gnd = on.then_some(*r);
            }
            SensorFault::Intermittent {
                tau_on_s,
                tau_off_s,
            } => {
                f.intermittent = if on {
                    Some(markov(*tau_on_s, *tau_off_s)?)
                } else {
                    None
                };
            }
            SensorFault::AdcGain(g) => {
                if on && !g.is_finite() {
                    return Err(bad("ADC gain must be finite"));
                }
                f.adc_gain = on.then_some(*g);
            }
            SensorFault::AdcOffset(o) => {
                if on && !o.is_finite() {
                    return Err(bad("ADC offset must be finite"));
                }
                f.adc_offset = if on { *o } else { 0.0 };
            }
            SensorFault::AdcStuckBit { bit, value } => {
                if on && *bit >= adc_bits {
                    return Err(bad("ADC bit index out of range"));
                }
                f.adc_bit = on.then_some((*bit, *value));
            }
            SensorFault::AdcStuckCount(n) => f.adc_count = on.then_some(*n),
            _ => return Err(na()),
        }
        Ok(())
    }

    /// Whether channel `i`'s intermittent contact is open after the last sample.
    #[must_use]
    pub fn intermittent_open(&self, i: usize) -> bool {
        self.chains[i].faults.intermittent.is_some_and(|m| m.off)
    }
}

/// One tick of a two-state Markov chain: switch when `u < 1 − exp(−Δt/τ)` of the current
/// state's mean dwell, `u` from `stream` at tick `k`. Returns whether it is "off" (open).
fn markov_step(m: &mut Markov, rng: &Philox4x32, stream: u64, k: u64, dt: f64) -> bool {
    let tau = if m.off { m.tau_off_s } else { m.tau_on_s };
    let p = 1.0 - libm::exp(-dt / tau);
    if rng.uniform(stream, k) < p {
        m.off = !m.off;
    }
    m.off
}

fn loc_unit(l: Location) -> &'static str {
    match l {
        Location::Coolant | Location::Oil | Location::FuelSupplyT | Location::EcuT => "K",
        Location::AmbientPressure | Location::OilGauge | Location::Rail => "Pa",
        Location::Battery | Location::Supply(_) => "V",
        Location::Throttle | Location::Wif | Location::Signal(_) => "1",
    }
}
