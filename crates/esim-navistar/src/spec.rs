//! The DT 466 ECM's description, assembled from the parameter set's `ecm` group (sensor
//! chains, thresholds, EWPS, CAN 2; assumptions N36-N43), the controller groups of the
//! bench (governor, air-path maps and loops, ICP), the code table
//! (`navistar-dt466.codes.toml`) and the two message sets (`navistar-dt466.j1587.toml`,
//! `navistar-dt466.j1939.toml` with the shared J1939 layouts).

use std::f64::consts::PI;
use std::path::Path;

use esim_bench::EngineModel;
use esim_bench::dt466::bench::{governor_params, loop_params};
use esim_bench::dt466::{maps, ratings};
use esim_ecu::control::ControllerParams;
use esim_ecu::egr_vgt::{AirPathMaps, LoopParams};
use esim_j1587::Ident;
use esim_plant::IcpParams;
use esim_sensor::{
    Adc, AuxSpec, ChannelSpec, Circuit, SensorSpec, SupplySpec, ThermistorTable, Tolerance,
    Transfer, WheelSpec,
};
use serde::Deserialize;

use crate::error::NavistarError;

/// The quantities the ECM publishes, in the order of [`crate::Ecm::published`]; the
/// message sets bind to these names.
pub const QUANTITIES: [&str; 28] = [
    "engine_speed",
    "throttle",
    "load",
    "oil_pressure",
    "boost_pressure",
    "coolant_temperature",
    "intake_manifold_temperature",
    "ambient_air_temperature",
    "oil_temperature",
    "fuel_temperature",
    "battery",
    "fuel_rate",
    "barometric_pressure",
    "injection_control_pressure",
    "engine_hours",
    "engine_revolutions",
    "total_fuel",
    "rated_power",
    "rated_speed",
    "torque_mode",
    "demand_torque",
    "actual_torque",
    "friction_torque",
    "desired_speed",
    "fuel_delivery_pressure",
    "low_idle_speed",
    "high_idle_speed",
    "reference_torque",
];

/// Analog channels in ADC order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    /// Engine coolant temperature (thermistor).
    Ect = 0,
    /// Engine oil temperature (thermistor).
    Eot = 1,
    /// Intake air temperature at the air filter (thermistor).
    Iat = 2,
    /// Manifold air temperature (thermistor).
    Mat = 3,
    /// Manifold absolute pressure (variable capacitance).
    Map = 4,
    /// Exhaust back pressure (variable capacitance).
    Ebp = 5,
    /// Barometric absolute pressure (variable capacitance, in the cab).
    Bap = 6,
    /// Engine oil pressure (variable capacitance).
    Eop = 7,
    /// Injection control pressure (micro strain gauge).
    Icp = 8,
    /// Accelerator position sensor (potentiometer).
    Aps = 9,
    /// Battery (B+) monitor.
    Battery = 10,
    /// Internal 5 V sensor supply monitor (`sup1`).
    Sup1 = 11,
}

/// Channel ids, in ADC order.
pub const CHANNELS: [&str; 12] = [
    "ect", "eot", "iat", "mat", "map", "ebp", "bap", "eop", "icp", "aps", "bat", "sup1",
];

impl Channel {
    /// All channels in ADC order.
    pub const ALL: [Self; 12] = [
        Self::Ect,
        Self::Eot,
        Self::Iat,
        Self::Mat,
        Self::Map,
        Self::Ebp,
        Self::Bap,
        Self::Eop,
        Self::Icp,
        Self::Aps,
        Self::Battery,
        Self::Sup1,
    ];

    /// The channel of an id of [`CHANNELS`].
    #[must_use]
    pub fn of(id: &str) -> Option<Self> {
        CHANNELS.iter().position(|c| *c == id).map(|i| Self::ALL[i])
    }
}

/// What a code's diagnostic evaluates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    /// Pin below its printed low voltage.
    Low(Channel),
    /// Pin above its printed high voltage.
    High(Channel),
    /// B+ below its printed minimum (113).
    BatLow,
    /// B+ above its printed maximum (112).
    BatHigh,
    /// MAP above its printed limit at low idle (123).
    MapIdle,
    /// EBP above the printed gauge limit (343).
    EbpExcess,
    /// ICP above the system working range (331).
    IcpExcess,
    /// ICP away from desired by more than the printed difference (333).
    IcpDev,
    /// ICP away from desired by the larger printed difference (334).
    IcpDevLarge,
    /// Oil pressure below the warning line (313).
    OilWarning,
    /// Oil pressure below the critical line (314).
    OilCritical,
    /// Engine speed above the warning level (315).
    Overspeed,
    /// Coolant above the warning level (321).
    EctWarning,
    /// Coolant above the critical level (322).
    EctCritical,
    /// Coolant above the derate threshold (325).
    Derate,
    /// EGR actuator fault reported by the EGR drive module (365).
    EgrPosition,
    /// No EGR drive module message on CAN 2 (368).
    EgrModule,
    /// No IDM message on CAN 2 (543).
    Idm,
    /// Injector coil circuit open, cylinder (0-based) (421-426).
    InjectorOpen(usize),
}

/// The ENGINE lamp a code lights.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lamp {
    /// None.
    None,
    /// Amber ENGINE lamp.
    Amber,
    /// Red ENGINE lamp (EWPS).
    Red,
}

/// One code of the table.
#[derive(Clone, Debug, PartialEq)]
pub struct CodeDef {
    /// Navistar DTC number.
    pub dtc: u16,
    /// J1587 PID or SID.
    pub ident: Ident,
    /// J1939 SPN carried in DM1/DM2.
    pub spn: u32,
    /// FMI.
    pub fmi: u8,
    /// Lamp.
    pub lamp: Lamp,
    /// EWPS critical code (shuts down under 3-way protection).
    pub critical: bool,
    /// Text as printed.
    pub text: String,
    /// Condition.
    pub cond: Condition,
    /// Maturation time (s).
    pub mature_s: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CodesFile {
    code: Vec<CodeFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CodeFile {
    dtc: u16,
    code: String,
    #[serde(default)]
    spn: Option<u32>,
    lamp: String,
    text: String,
    condition: String,
    #[serde(default)]
    critical: bool,
}

/// Parses the code table; `mature` gives each condition's maturation time (s).
///
/// # Errors
///
/// [`NavistarError::Spec`] for malformed codes, lamps or conditions.
pub fn parse_codes(
    text: &str,
    mature: &dyn Fn(Condition) -> Result<f64, NavistarError>,
) -> Result<Vec<CodeDef>, NavistarError> {
    let f: CodesFile = toml::from_str(text).map_err(|e| NavistarError::Spec(e.to_string()))?;
    let bad = |m: &str| NavistarError::Spec(format!("code table: {m}"));
    f.code
        .iter()
        .map(|c| {
            let (id, fmi) = c.code.split_once(' ').ok_or_else(|| bad(&c.code))?;
            let n: u8 = id
                .get(1..)
                .and_then(|x| x.parse().ok())
                .ok_or_else(|| bad(&c.code))?;
            let ident = match id.get(..1) {
                Some("p") => Ident::Pid(n),
                Some("s") => Ident::Sid(n),
                _ => return Err(bad(&c.code)),
            };
            let fmi: u8 = fmi.parse().map_err(|_| bad(&c.code))?;
            let lamp = match c.lamp.as_str() {
                "none" => Lamp::None,
                "amber" => Lamp::Amber,
                "red" => Lamp::Red,
                x => return Err(bad(x)),
            };
            let mut words = c.condition.split_whitespace();
            let head = words.next().ok_or_else(|| bad(&c.condition))?;
            let arg = words.next();
            if words.next().is_some() {
                return Err(bad(&c.condition));
            }
            let ch = |s: &str| {
                Channel::of(s)
                    .filter(|c| !matches!(c, Channel::Battery | Channel::Sup1))
                    .ok_or_else(|| bad(&c.condition))
            };
            let cond = match (head, arg) {
                ("low", Some("bat")) => Condition::BatLow,
                ("high", Some("bat")) => Condition::BatHigh,
                ("low", Some(a)) => Condition::Low(ch(a)?),
                ("high", Some(a)) => Condition::High(ch(a)?),
                ("map_idle", None) => Condition::MapIdle,
                ("ebp_excess", None) => Condition::EbpExcess,
                ("icp_excess", None) => Condition::IcpExcess,
                ("icp_dev", None) => Condition::IcpDev,
                ("icp_dev_large", None) => Condition::IcpDevLarge,
                ("oil_warning", None) => Condition::OilWarning,
                ("oil_critical", None) => Condition::OilCritical,
                ("overspeed", None) => Condition::Overspeed,
                ("ect_warning", None) => Condition::EctWarning,
                ("ect_critical", None) => Condition::EctCritical,
                ("derate", None) => Condition::Derate,
                ("egr_position", None) => Condition::EgrPosition,
                ("egr_module", None) => Condition::EgrModule,
                ("idm", None) => Condition::Idm,
                ("injector_open", Some(a)) => Condition::InjectorOpen(
                    a.parse::<usize>()
                        .ok()
                        .filter(|&x| (1..=8).contains(&x))
                        .ok_or_else(|| bad(&c.condition))?
                        - 1,
                ),
                _ => return Err(bad(&c.condition)),
            };
            let spn = c.spn.unwrap_or(match ident {
                Ident::Pid(p) => u32::from(p),
                Ident::Sid(s) => 650 + u32::from(s),
            });
            Ok(CodeDef {
                dtc: c.dtc,
                ident,
                spn,
                fmi,
                lamp,
                critical: c.critical,
                text: c.text.clone(),
                cond,
                mature_s: mature(cond)?,
            })
        })
        .collect()
}

/// EWPS option (assumption N40).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ewps {
    /// 3-way warning: lamps only.
    Warning,
    /// 3-way protection: an active critical code shuts the engine down.
    Protection,
}

/// A pressure sensor line: pressures (Pa) and pin voltages (V) at its two ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PressureLine {
    /// Pressures at the ends (Pa; absolute or gauge as the channel's location).
    pub p_pa: [f64; 2],
    /// Pin voltages at the ends (V) with the nominal supply.
    pub v: [f64; 2],
}

impl PressureLine {
    /// Pressure (Pa) read from pin voltage `v` (V), clamped non-negative so low-voltage
    /// or open-pin excursions cannot produce negative absolute or gauge pressures.
    #[must_use]
    pub fn pressure(&self, v: f64) -> f64 {
        let dv = self.v[1] - self.v[0];
        if !(v.is_finite() && dv.is_finite() && dv.abs() > 0.0) {
            return self.p_pa[0].max(0.0);
        }
        (self.p_pa[0] + (v - self.v[0]) * (self.p_pa[1] - self.p_pa[0]) / dv).max(0.0)
    }
}

/// A thermistor input: the curve and the ECM's input circuit as its Thevenin source.
#[derive(Clone, Debug, PartialEq)]
pub struct ThermistorInput {
    /// Resistance-temperature curve.
    pub table: ThermistorTable,
    /// Open-circuit pin voltage (V).
    pub v_s: f64,
    /// Thevenin parallel pull-up/pull-down resistance (Ω).
    pub r_p: f64,
    /// Signal-wire series resistance (Ω), subtracted from the inverted sensor branch.
    pub r_series: f64,
}

impl ThermistorInput {
    /// Temperature (K) read from pin voltage `v` (V).
    #[must_use]
    pub fn temperature(&self, v: f64) -> f64 {
        let r = self.r_p * v / (self.v_s - v).max(1e-9) - self.r_series;
        self.table.temperature(r.max(1e-3))
    }
}

/// The ECM's description.
#[derive(Clone, Debug)]
pub struct EcmSpec {
    /// Controller tick (s).
    pub tick_s: f64,
    /// Sensor bank description.
    pub sensor: SensorSpec,
    /// ADC reference (V) and bits.
    pub adc: (f64, u8),
    /// Nominal sensor supply, VREF (V).
    pub v_supply: f64,
    /// Thermistor inputs: ECT, EOT, IAT, MAT.
    pub thermistors: [ThermistorInput; 4],
    /// Pressure lines: MAP, EBP, BAP (absolute), EOP, ICP (gauge).
    pub pressures: [PressureLine; 5],
    /// Accelerator pin voltages at idle and full (V).
    pub aps_v: [f64; 2],
    /// Battery monitor divider.
    pub battery_ratio: f64,
    /// Alternate thermistor table for the `wrong_transfer` sensor fault hook.
    pub alt_thermistor: ThermistorTable,
    /// Low and high fault voltage per channel (V; NaN where the channel has none).
    pub fault_v: [(f64, f64); 12],
    /// Healing time (s).
    pub heal_s: f64,
    /// B+ low and high limits (V).
    pub bat_limits_v: (f64, f64),
    /// MAP limit at low idle (Pa, absolute).
    pub map_idle_high_pa: f64,
    /// EBP limit (Pa gauge).
    pub ebp_excess_pa: f64,
    /// ICP limit (Pa gauge).
    pub icp_excess_pa: f64,
    /// ICP differences from desired (Pa): 333, 334.
    pub icp_dev_pa: (f64, f64),
    /// Substitutes: ECT start and run, EOT start and run, IAT (K), BAP (Pa).
    pub substitutes: [f64; 6],
    /// Coolant derate threshold (K) and fuel fraction per K.
    pub derate: (f64, f64),
    /// Coolant warning and critical levels (K).
    pub ect_levels_k: (f64, f64),
    /// Oil pressure lines: speeds (rad/s), warning and critical pressures (Pa gauge).
    pub oil_lines: ([f64; 3], [f64; 3], [f64; 3]),
    /// Overspeed level (rad/s).
    pub overspeed_rad_per_s: f64,
    /// EWPS option.
    pub ewps: Ewps,
    /// CAN 2: bit rate (bit/s), command, position and IDM status periods (s).
    pub can2: (f64, f64, f64, f64),
    /// Timeouts (s): EGR drive module (368), IDM (543), a module without commands.
    pub timeouts_s: (f64, f64, f64),
    /// The EGR drive module's actuator monitor behind DTC 365: largest difference
    /// (travel fraction) between valve and drive position, and the time it must last (s).
    pub egr_monitor: (f64, f64),
    /// Governor and limits.
    pub gov: ControllerParams,
    /// Air-path maps.
    pub maps: AirPathMaps,
    /// Air-path loop gains.
    pub loops: LoopParams,
    /// The ICP system.
    pub icp: IcpParams,
    /// Least measured ICP for injection (Pa gauge).
    pub icp_start_pa: f64,
    /// Rated speed (rad/s) and power (W) of the base rating.
    pub rated: (f64, f64),
    /// Peak torque of the base rating, the reference torque (N m).
    pub t_ref_n_m: f64,
    /// Fuel density (kg/m^3).
    pub rho_fuel: f64,
    /// Cylinders.
    pub n_cyl: usize,
    /// Crank wheel tooth positions and missing teeth.
    pub crank_wheel: (usize, usize),
    /// Code table.
    pub codes: Vec<CodeDef>,
    /// J1587 message set.
    pub j1587: esim_j1587::MessageSet,
    /// J1939 message set.
    pub j1939: esim_j1939::MessageSet,
}

fn read(path: &Path) -> Result<String, NavistarError> {
    std::fs::read_to_string(path).map_err(|e| NavistarError::Io(format!("{}: {e}", path.display())))
}

impl EcmSpec {
    /// The description of calibrated `model` (variant in `dir`) at controller tick
    /// `tick_s`.
    ///
    /// # Errors
    ///
    /// [`NavistarError`] for missing parameters or malformed files.
    #[allow(clippy::too_many_lines)]
    pub fn build(model: &EngineModel, dir: &Path, tick_s: f64) -> Result<Self, NavistarError> {
        let s = |k: &str| model.s("ecm", k).map_err(NavistarError::from);
        let v = |k: &str| model.v("ecm", k).map_err(NavistarError::from);
        let v_ref = s("v_ref_volt")?;
        let bits = s("adc_bits")? as u8;
        let noise = s("noise_volt")?;
        let r_series = s("r_series_ohm")?;
        let (tau_l, tau_a, tau_p) = (s("tau_liquid_s")?, s("tau_air_s")?, s("tau_pressure_s")?);
        let voltage = |supply: Option<usize>| -> Result<Circuit, NavistarError> {
            Ok(Circuit {
                r_pull_up: None,
                r_pull_down: Some(s("r_pull_down_ohm")?),
                r_series,
                r_source: s("r_source_ohm")?,
                supply,
                internal: false,
            })
        };
        let ch = |id: &str, location: &str, tau_s: f64, transfer: Transfer, circuit: Circuit| {
            let tolerance = match &transfer {
                Transfer::Thermistor(_) => Tolerance::Thermistor {
                    at_25: 1.4,
                    at_100: 3.4,
                },
                Transfer::Ratiometric { p_min, p_max, .. } => {
                    Tolerance::Uniform(0.01 * (p_max - p_min))
                }
                Transfer::Potentiometer { .. } => Tolerance::Uniform(0.01),
                _ => Tolerance::None,
            };
            ChannelSpec {
                id: id.into(),
                location: location.into(),
                tau_s,
                transfer,
                circuit,
                noise_v: noise,
                tolerance,
            }
        };
        let mut channels = Vec::with_capacity(CHANNELS.len());
        let mut thermistors = Vec::with_capacity(4);
        let mut alt_thermistor = None;
        for (id, location, tau) in [
            ("ect", "thermal.t_coolant_k", tau_l),
            ("eot", "thermal.t_oil_k", tau_l),
            ("iat", "ci.t_k", tau_a),
            ("mat", "im.t_k", tau_a),
        ] {
            let t = v(&format!("{id}_t_k"))?;
            let r = v(&format!("{id}_r_ohm"))?;
            if t.len() != r.len() {
                return Err(NavistarError::Spec(format!(
                    "{id}: temperature and resistance tables must have the same length"
                )));
            }
            let pts: Vec<(f64, f64)> = t.into_iter().zip(r).collect();
            if alt_thermistor.is_none() {
                let alt_pts: Vec<(f64, f64)> = pts.iter().map(|&(tk, ro)| (tk, 2.0 * ro)).collect();
                alt_thermistor = Some(
                    ThermistorTable::new(&alt_pts)
                        .map_err(|e| NavistarError::Spec(format!("{id} alt: {e}")))?,
                );
            }
            let table = ThermistorTable::new(&pts)
                .map_err(|e| NavistarError::Spec(format!("{id}: {e}")))?;
            let r_up = s(&format!("{id}_r_pull_up_ohm"))?;
            let r_down = s(&format!("{id}_r_pull_down_ohm"))?;
            channels.push(ch(
                id,
                location,
                tau,
                Transfer::Thermistor(table.clone()),
                Circuit {
                    r_pull_up: Some(r_up),
                    r_pull_down: Some(r_down),
                    r_series,
                    r_source: 0.0,
                    supply: None,
                    internal: false,
                },
            ));
            thermistors.push(ThermistorInput {
                table,
                v_s: v_ref * r_down / (r_up + r_down),
                r_p: r_up * r_down / (r_up + r_down),
                r_series,
            });
        }
        let mut pressures = Vec::with_capacity(5);
        for (id, location) in [
            ("map", "im.p_pa"),
            ("ebp", "em.p_pa"),
            ("bap", "amb.p_pa"),
            ("eop", "aux.p_oil_gauge_pa"),
            ("icp", "aux.p_rail_pa"),
        ] {
            let p = v(&format!("{id}_p_pa"))?;
            let x = v(&format!("{id}_volt"))?;
            if p.len() < 2 || x.len() < 2 {
                return Err(NavistarError::Spec(format!(
                    "{id}: pressure and voltage lines require two points"
                )));
            }
            let line = PressureLine {
                p_pa: [p[0], p[1]],
                v: [x[0], x[1]],
            };
            channels.push(ch(
                id,
                location,
                tau_p,
                Transfer::Ratiometric {
                    p_min: p[0],
                    p_max: p[1],
                    lo: x[0] / v_ref,
                    span: (x[1] - x[0]) / v_ref,
                },
                voltage(Some(0))?,
            ));
            pressures.push(line);
        }
        let aps = v("aps_volt")?;
        if aps.len() < 2 {
            return Err(NavistarError::Spec("aps_volt requires two points".into()));
        }
        channels.push(ch(
            "aps",
            "scn.throttle",
            0.0,
            Transfer::Potentiometer {
                lo: aps[0] / v_ref,
                span: (aps[1] - aps[0]) / v_ref,
            },
            voltage(Some(0))?,
        ));
        let battery_ratio = s("battery_ratio")?;
        channels.push(ch(
            "bat",
            "scn.battery_v",
            0.0,
            Transfer::Divider {
                ratio: battery_ratio,
            },
            voltage(None)?,
        ));
        channels.push(ch(
            "sup1",
            "sup.1_v",
            0.0,
            Transfer::Divider { ratio: 0.5 },
            Circuit {
                r_pull_up: None,
                r_pull_down: None,
                r_series: 0.0,
                r_source: 0.0,
                supply: None,
                internal: true,
            },
        ));
        let nu_a = model.s("crank", "nu_a_m2_per_s")?;
        let nu_b = model.s("crank", "nu_b_m2_per_s")?;
        let positions = s("crank_positions")? as usize;
        let missing = s("crank_missing")? as usize;
        let sensor = SensorSpec {
            tick_s,
            adc: Adc {
                bits,
                v_ref,
                clamp_v: s("clamp_volt")?,
            },
            channels,
            supplies: vec![SupplySpec {
                v_nominal: v_ref,
                r_out: s("supply_r_out_ohm")?,
                i_limit: s("supply_i_limit_amp")?,
            }],
            r_supply_wire: s("r_supply_wire_ohm")?,
            r_short: s("r_short_ohm")?,
            // 60-2 CKP crank wheel (sensor.crank_position.teeth, .missing_teeth) and one
            // CMP camshaft peg (sensor.cam_position.teeth; angle unpublished, placed at 0).
            // The CMP `pump` wheel is populated for sensor-bank completeness and truth-log
            // edge telemetry (`xdcr.pump`); `Ecm::speed` derives engine speed from the
            // 60-2 CKP crank wheel.
            crank: WheelSpec::crank(positions, missing),
            pump: WheelSpec {
                angles_rad: vec![0.0],
                ratio: 0.5,
            },
            phase_period_rad: 4.0 * PI,
            aux: AuxSpec {
                oil_visc_points: [
                    (nu_a, model.s("crank", "t_a_k")?),
                    (nu_b, model.s("crank", "t_b_k")?),
                ],
                oil_p_ref_pa: s("oil_p_ref_pa")?,
                oil_n_ref_rad_per_s: s("oil_omega_ref_rad_per_s")?,
                oil_t_ref_k: s("oil_t_ref_k")?,
                oil_p_cap_pa: s("oil_p_cap_pa")?,
                // The ICP rail is the bench's state; its value passes through unlagged.
                rail_tau_s: 0.0,
            },
            tolerance_on: false,
            seed: 0,
        };
        let pair = |id: &str| -> Result<(f64, f64), NavistarError> {
            Ok((
                s(&format!("{id}_low_volt"))?,
                s(&format!("{id}_high_volt"))?,
            ))
        };
        let mut fault_v = [(f64::NAN, f64::NAN); 12];
        for (i, id) in CHANNELS.iter().enumerate().take(10) {
            fault_v[i] = pair(id)?;
        }
        let mature_default = s("mature_s")?;
        let mature = |c: Condition| -> Result<f64, NavistarError> {
            let side = |ch: Channel, hi: bool| {
                s(&format!(
                    "{}_{}_s",
                    CHANNELS[ch as usize],
                    if hi { "high" } else { "low" }
                ))
            };
            match c {
                Condition::Low(ch) => side(ch, false),
                Condition::High(ch) => side(ch, true),
                Condition::BatHigh => s("bat_high_s"),
                Condition::EbpExcess => s("ebp_excess_s"),
                Condition::IcpExcess => s("icp_excess_s"),
                Condition::IcpDev => s("icp_dev_s"),
                Condition::IcpDevLarge => s("icp_dev_large_s"),
                // The communication codes time out on their own clocks, and the EGR
                // drive module times the actuator fault it reports.
                Condition::EgrPosition
                | Condition::EgrModule
                | Condition::Idm
                | Condition::InjectorOpen(_) => Ok(0.0),
                _ => Ok(mature_default),
            }
        };
        let codes = parse_codes(&read(&dir.join("navistar-dt466.codes.toml"))?, &mature)?;
        let tick_ms = libm::round(tick_s * 1e3) as u64;
        let j1587 = esim_j1587::MessageSet::parse(
            &read(&dir.join("navistar-dt466.j1587.toml"))?,
            &QUANTITIES,
            tick_ms,
        )
        .map_err(|e| NavistarError::Spec(e.to_string()))?;
        let root = dir
            .ancestors()
            .find(|p| p.join("data").join("datalink").is_dir())
            .ok_or_else(|| NavistarError::Io("no repository root".into()))?;
        let layouts = read(&root.join("data/datalink/j1939-layouts.toml"))?;
        let j1939 = esim_j1939::MessageSet::parse(
            &layouts,
            &read(&dir.join("navistar-dt466.j1939.toml"))?,
            &QUANTITIES,
            libm::round(tick_s * 1e9) as u64,
        )
        .map_err(|e| NavistarError::Spec(e.to_string()))?;
        let rs = ratings(model)?;
        let base = rs
            .first()
            .ok_or_else(|| NavistarError::Spec("no rating".into()))?;
        let three = |x: &[f64]| -> Result<[f64; 3], NavistarError> {
            x.try_into()
                .map_err(|_| NavistarError::Spec("an oil pressure line has three points".into()))
        };
        let oil_w = three(&v("oil_line_rad_per_s")?)?;
        let raw_warn = three(&v("oil_warning_pa")?)?;
        let raw_crit = three(&v("oil_critical_pa")?)?;
        // EGES-270-1 p. 447 prints the 1400 and 2000 rpm columns swapped between DTC 313
        // (10/20 psi) and DTC 314 (12/22 psi); keep the facts verbatim and enforce
        // warning >= critical at every speed so warning DTC 313 precedes shutdown DTC 314.
        let mut oil_warn = [0.0; 3];
        let mut oil_crit = [0.0; 3];
        for i in 0..3 {
            oil_warn[i] = raw_warn[i].max(raw_crit[i]);
            oil_crit[i] = raw_warn[i].min(raw_crit[i]);
        }
        let can2_bit_rate = s("can2_bit_rate_per_s")?;
        if !(can2_bit_rate.is_finite() && can2_bit_rate > 0.0) {
            return Err(NavistarError::Spec(
                "can2_bit_rate_per_s must be finite and positive".into(),
            ));
        }
        Ok(Self {
            tick_s,
            sensor,
            adc: (v_ref, bits),
            v_supply: v_ref,
            thermistors: thermistors
                .try_into()
                .map_err(|_| NavistarError::Spec("four thermistors".into()))?,
            pressures: pressures
                .try_into()
                .map_err(|_| NavistarError::Spec("five pressure sensors".into()))?,
            aps_v: [aps[0], aps[1]],
            battery_ratio,
            alt_thermistor: alt_thermistor
                .ok_or_else(|| NavistarError::Spec("no thermistor table".into()))?,
            fault_v,
            heal_s: s("heal_s")?,
            bat_limits_v: (s("bat_low_volt")?, s("bat_high_volt")?),
            map_idle_high_pa: s("map_idle_high_pa")?,
            ebp_excess_pa: s("ebp_excess_pa")?,
            icp_excess_pa: s("icp_excess_pa")?,
            icp_dev_pa: (s("icp_dev_pa")?, s("icp_dev_large_pa")?),
            substitutes: [
                s("sub_ect_start_k")?,
                s("sub_ect_run_k")?,
                s("sub_eot_start_k")?,
                s("sub_eot_run_k")?,
                s("sub_iat_k")?,
                s("sub_bap_pa")?,
            ],
            derate: (s("derate_k")?, s("derate_per_k")?),
            ect_levels_k: (s("ect_warning_k")?, s("ect_critical_k")?),
            oil_lines: (oil_w, oil_warn, oil_crit),
            overspeed_rad_per_s: s("overspeed_rad_per_s")?,
            ewps: if s("ewps_option")? > 0.5 {
                Ewps::Protection
            } else {
                Ewps::Warning
            },
            can2: (
                can2_bit_rate,
                s("can2_command_period_s")?,
                s("can2_position_period_s")?,
                s("can2_idm_status_period_s")?,
            ),
            timeouts_s: (
                s("egr_module_timeout_s")?,
                s("idm_timeout_s")?,
                s("module_timeout_s")?,
            ),
            egr_monitor: (s("egr_position_dev")?, s("egr_position_dev_s")?),
            gov: governor_params(model, base, tick_s)?,
            maps: maps(model)?,
            loops: loop_params(model, tick_s)?,
            icp: esim_bench::dt466::icp_params(model)?,
            icp_start_pa: model.s("icp", "p_start_pa")?,
            rated: (base.omega[0], base.omega[0] * base.torque[0]),
            t_ref_n_m: base.torque[1],
            rho_fuel: model.s("cyl", "rho_ref_kg_per_m3")?,
            n_cyl: model.s("cyl", "n_cyl")? as usize,
            crank_wheel: (positions, missing),
            codes,
            j1587,
            j1939,
        })
    }
}
