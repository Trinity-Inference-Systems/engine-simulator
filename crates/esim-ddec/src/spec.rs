//! The DDEC IV controller's description, assembled from the parameter set's `ddec` group,
//! the code table (`<variant>.codes.toml`) and the two message sets
//! (`<variant>.j1587.toml`, `<variant>.j1939.toml` with the shared J1939 layouts). Every
//! number is a leaf of the parameter set with its fact or assumption (DQ1–DQ16).

use std::f64::consts::PI;
use std::path::Path;

use esim_bench::EngineModel;
use esim_bench::controller::controller_params;
use esim_ecu::control::ControllerParams;
use esim_j1587::Ident;
use esim_sensor::{
    Adc, AuxSpec, ChannelSpec, Circuit, SensorSpec, SupplySpec, ThermistorTable, Tolerance,
    Transfer, WheelSpec,
};
use serde::Deserialize;

use crate::error::DdecError;

/// The quantities the controller publishes, in the order of [`crate::ecu::Ddec::published`];
/// the message sets bind to these names.
pub const QUANTITIES: [&str; 26] = [
    "engine_speed",
    "throttle",
    "load",
    "oil_pressure",
    "boost_pressure",
    "coolant_temperature",
    "air_temperature",
    "oil_temperature",
    "fuel_temperature",
    "battery",
    "fuel_rate",
    "barometric_pressure",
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
    /// Coolant temperature sensor.
    Cts = 0,
    /// Oil temperature sensor.
    Ots = 1,
    /// Fuel temperature sensor.
    Fts = 2,
    /// Air temperature sensor (intake manifold, after the cooler).
    Ats = 3,
    /// Turbo boost sensor.
    Tbs = 4,
    /// Oil pressure sensor.
    Ops = 5,
    /// Throttle position sensor.
    Tps = 6,
    /// Battery monitor.
    Battery = 7,
    /// Internal 5 V sensor supply monitor (`sup1`).
    Sup1 = 8,
}

/// Channel ids, in ADC order.
pub const CHANNELS: [&str; 9] = [
    "cts", "ots", "fts", "ats", "tbs", "ops", "tps", "bat", "sup1",
];

/// What a code's diagnostic evaluates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    /// Pin above the 95 % fault voltage.
    High(Channel),
    /// Pin below the 5 % fault voltage.
    Low(Channel),
    /// Coolant temperature above its protection limit.
    ProtectCoolant,
    /// Oil temperature above its protection limit.
    ProtectOilT,
    /// Oil pressure below its protection line.
    ProtectOilP,
    /// Engine speed above the overspeed limit.
    Overspeed,
    /// Unit injector (0-based) response time long.
    EuiLong(usize),
    /// Unit injector (0-based) response time short.
    EuiShort(usize),
}

/// Electronic fault (CEL) or engine protection (CEL and SEL).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodeKind {
    /// CEL.
    Electronic,
    /// CEL and SEL, engine protection.
    Protection,
}

/// One code of the table.
#[derive(Clone, Debug, PartialEq)]
pub struct CodeDef {
    /// PID or SID.
    pub ident: Ident,
    /// FMI.
    pub fmi: u8,
    /// Flash code.
    pub flash: u8,
    /// Text as printed.
    pub text: String,
    /// Kind.
    pub kind: CodeKind,
    /// Condition.
    pub cond: Condition,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CodesFile {
    code: Vec<CodeFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CodeFile {
    code: String,
    flash: u8,
    text: String,
    kind: String,
    condition: String,
}

/// Parses the code table.
///
/// # Errors
///
/// [`DdecError::Spec`] for malformed codes, kinds or conditions.
pub fn parse_codes(text: &str) -> Result<Vec<CodeDef>, DdecError> {
    let f: CodesFile = toml::from_str(text).map_err(|e| DdecError::Spec(e.to_string()))?;
    let bad = |m: &str| DdecError::Spec(format!("code table: {m}"));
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
            let kind = match c.kind.as_str() {
                "electronic" => CodeKind::Electronic,
                "protection" => CodeKind::Protection,
                x => return Err(bad(x)),
            };
            let channel = |s: &str| -> Result<Channel, DdecError> {
                Ok(match s {
                    "cts" => Channel::Cts,
                    "ots" => Channel::Ots,
                    "fts" => Channel::Fts,
                    "ats" => Channel::Ats,
                    "tbs" => Channel::Tbs,
                    "ops" => Channel::Ops,
                    "tps" => Channel::Tps,
                    x => return Err(bad(x)),
                })
            };
            let mut words = c.condition.split_whitespace();
            let head = words.next().ok_or_else(|| bad(&c.condition))?;
            let arg = words.next();
            if words.next().is_some() {
                return Err(bad(&c.condition));
            }
            let cyl = |a: Option<&str>| -> Result<usize, DdecError> {
                a.and_then(|x| x.parse::<usize>().ok())
                    .filter(|&x| (1..=8).contains(&x))
                    .map(|x| x - 1)
                    .ok_or_else(|| bad(&c.condition))
            };
            let cond = match (head, arg) {
                ("high", Some(a)) => Condition::High(channel(a)?),
                ("low", Some(a)) => Condition::Low(channel(a)?),
                ("protect_coolant", None) => Condition::ProtectCoolant,
                ("protect_oil_t", None) => Condition::ProtectOilT,
                ("protect_oil_p", None) => Condition::ProtectOilP,
                ("overspeed", None) => Condition::Overspeed,
                ("eui_long", a) => Condition::EuiLong(cyl(a)?),
                ("eui_short", a) => Condition::EuiShort(cyl(a)?),
                _ => return Err(bad(&c.condition)),
            };
            Ok(CodeDef {
                ident,
                fmi,
                flash: c.flash,
                text: c.text.clone(),
                kind,
                cond,
            })
        })
        .collect()
}

/// Engine protection option.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protection {
    /// Lamps only.
    WarningOnly,
    /// Lamps and a 30 s rampdown of the full-load fuel.
    Rampdown,
    /// Lamps and a shutdown 30 s after the SEL.
    Shutdown,
}

/// The controller's description.
#[derive(Clone, Debug)]
pub struct DdecSpec {
    /// Controller tick (s).
    pub tick_s: f64,
    /// Sensor bank description.
    pub sensor: SensorSpec,
    /// Thermistor curve.
    pub thermistor: ThermistorTable,
    /// Thermistor pull-up (Ω).
    pub r_pull_up: f64,
    /// ADC reference (V) and bits.
    pub adc: (f64, u8),
    /// Nominal sensor supply (V).
    pub v_supply: f64,
    /// Fault voltages low, high (V).
    pub fault_v: (f64, f64),
    /// Pressure sensor output low fraction and span.
    pub pressure_lo_span: (f64, f64),
    /// Oil pressure sensor range (Pa gauge).
    pub oil_range: (f64, f64),
    /// Boost sensor range (Pa absolute; its low end is the vent pressure).
    pub boost_range: (f64, f64),
    /// Throttle low fraction and span.
    pub throttle_lo_span: (f64, f64),
    /// Battery monitor divider.
    pub battery_ratio: f64,
    /// Alternate thermistor table for the `wrong_transfer` sensor fault hook.
    pub alt_thermistor: ThermistorTable,
    /// Maturation and healing (s).
    pub mature_heal_s: (f64, f64),
    /// Warm-engine enable of the thermistor high codes (K).
    pub warm_k: f64,
    /// Protection limits: coolant (K), oil temperature (K).
    pub limits_k: (f64, f64),
    /// Oil pressure line: (rad/s, Pa gauge) at low idle and rated.
    pub oil_line: [(f64, f64); 2],
    /// Protection delays: coolant, oil temperature, oil pressure (s).
    pub delays_s: (f64, f64, f64),
    /// Rampdown time (s) and the full-load fraction it ends at.
    pub rampdown: (f64, f64),
    /// Protection option.
    pub protection: Protection,
    /// Flash timing: on, off, digit pause, code pause (s).
    pub flash_s: [f64; 4],
    /// Bulb check (s).
    pub bulb_check_s: f64,
    /// Unit injector: delivery (kg/rad), nominal, long and short response time (s).
    pub eui: [f64; 4],
    /// Oil temperature enabling the injector response codes (K).
    pub eui_enable_oil_k: f64,
    /// No injection below this speed (rad/s).
    pub injector_enable_rad_per_s: f64,
    /// TRS teeth.
    pub trs_teeth: usize,
    /// Substitutes: coolant, air, fuel, oil (K).
    pub substitutes_k: [f64; 4],
    /// Overspeed limit (rad/s).
    pub overspeed_rad_per_s: f64,
    /// Rated speed (rad/s), the start of the governor droop.
    pub rated_rad_per_s: f64,
    /// Rated power (W).
    pub rated_w: f64,
    /// Peak torque (N m), the reference torque.
    pub t_ref_n_m: f64,
    /// Fuel density at reference temperature (kg/m^3).
    pub rho_fuel: f64,
    /// Fuel thermal expansion coefficient (1/K).
    pub beta_fuel: f64,
    /// Reference temperature for fuel density (K).
    pub t_rho_ref_k: f64,
    /// Control law (full-load curve, smoke limit, governor).
    pub ctrl: ControllerParams,
    /// Cylinders.
    pub n_cyl: usize,
    /// Code table.
    pub codes: Vec<CodeDef>,
    /// J1587 message set.
    pub j1587: esim_j1587::MessageSet,
    /// J1939 message set.
    pub j1939: esim_j1939::MessageSet,
}

fn read(path: &Path) -> Result<String, DdecError> {
    std::fs::read_to_string(path).map_err(|e| DdecError::Io(format!("{}: {e}", path.display())))
}

impl DdecSpec {
    /// The description of `model` (variant in `dir`) at controller tick `tick_s`.
    ///
    /// # Errors
    ///
    /// [`DdecError`] for missing parameters or malformed files.
    pub fn build(model: &EngineModel, dir: &Path, tick_s: f64) -> Result<Self, DdecError> {
        let s = |k: &str| model.s("ddec", k).map_err(DdecError::from);
        let v = |k: &str| model.v("ddec", k).map_err(DdecError::from);
        let variant = &model.variant;
        let t = v("thermistor_t_k")?;
        let r = v("thermistor_r_ohm")?;
        if t.len() != r.len() {
            return Err(DdecError::Spec(
                "thermistor_t_k and thermistor_r_ohm must have the same length".into(),
            ));
        }
        let pts: Vec<(f64, f64)> = t.into_iter().zip(r).collect();
        let thermistor = ThermistorTable::new(&pts).map_err(|e| DdecError::Spec(e.to_string()))?;
        let alt_pts: Vec<(f64, f64)> = pts.iter().map(|&(tk, ro)| (tk, 2.0 * ro)).collect();
        let alt_thermistor =
            ThermistorTable::new(&alt_pts).map_err(|e| DdecError::Spec(e.to_string()))?;
        let r_pull_up = s("r_pull_up_ohm")?;
        let v_ref = s("v_ref_volt")?;
        let bits = s("adc_bits")? as u8;
        let v_sup = s("supply_volt")?;
        let (lo, span) = (s("pressure_lo")?, s("pressure_span")?);
        let oil = v("oil_range_pa")?;
        let boost = v("boost_range_pa")?;
        if oil.len() < 2 || boost.len() < 2 {
            return Err(DdecError::Spec(
                "oil_range_pa and boost_range_pa require two values".into(),
            ));
        }
        let (tl, ts) = (s("throttle_lo")?, s("throttle_span")?);
        let ratio = s("battery_ratio")?;
        let noise = s("noise_volt")?;
        let thermistor_circuit = Circuit {
            r_pull_up: Some(r_pull_up),
            r_pull_down: None,
            r_series: s("r_series_ohm")?,
            r_source: 0.0,
            supply: None,
            internal: false,
        };
        let voltage = |supply: Option<usize>| -> Result<Circuit, DdecError> {
            Ok(Circuit {
                r_pull_up: None,
                r_pull_down: Some(s("r_pull_down_ohm")?),
                r_series: s("r_series_ohm")?,
                r_source: s("r_source_ohm")?,
                supply,
                internal: false,
            })
        };
        let ch = |id: &str,
                  location: &str,
                  tau_s: f64,
                  transfer: Transfer,
                  circuit: Circuit|
         -> ChannelSpec {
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
        let th = Transfer::Thermistor(thermistor.clone());
        let ratiometric = |p: &[f64]| Transfer::Ratiometric {
            p_min: p[0],
            p_max: p[1],
            lo,
            span,
        };
        let (tau_l, tau_a, tau_p) = (s("tau_liquid_s")?, s("tau_air_s")?, s("tau_pressure_s")?);
        let channels = vec![
            ch(
                "cts",
                "thermal.t_coolant_k",
                tau_l,
                th.clone(),
                thermistor_circuit,
            ),
            ch(
                "ots",
                "thermal.t_oil_k",
                tau_l,
                th.clone(),
                thermistor_circuit,
            ),
            ch(
                "fts",
                "scn.fuel_supply_t_k",
                tau_l,
                th.clone(),
                thermistor_circuit,
            ),
            ch("ats", "cac.t_out_k", tau_a, th, thermistor_circuit),
            ch(
                "tbs",
                "im.p_pa",
                tau_p,
                ratiometric(&boost),
                voltage(Some(0))?,
            ),
            ch(
                "ops",
                "aux.p_oil_gauge_pa",
                tau_p,
                ratiometric(&oil),
                voltage(Some(0))?,
            ),
            ch(
                "tps",
                "scn.throttle",
                0.0,
                Transfer::Potentiometer { lo: tl, span: ts },
                voltage(Some(0))?,
            ),
            ch(
                "bat",
                "scn.battery_v",
                0.0,
                Transfer::Divider { ratio },
                voltage(None)?,
            ),
            ch(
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
            ),
        ];
        let teeth = s("trs_teeth")? as usize;
        let srs = s("srs_btdc_rad")?;
        let nu_a = model.s("crank", "nu_a_m2_per_s")?;
        let nu_b = model.s("crank", "nu_b_m2_per_s")?;
        let sensor = SensorSpec {
            tick_s,
            adc: Adc {
                bits,
                v_ref,
                clamp_v: s("clamp_volt")?,
            },
            channels,
            supplies: vec![SupplySpec {
                v_nominal: v_sup,
                r_out: s("supply_r_out_ohm")?,
                i_limit: s("supply_i_limit_amp")?,
            }],
            r_supply_wire: s("r_supply_wire_ohm")?,
            r_short: s("r_short_ohm")?,
            crank: WheelSpec::crank(teeth, 0),
            // Synchronous Reference Sensor (SRS): one bull-gear pin per camshaft turn,
            // 45 deg crank before TDC of cylinder 1 (crank phase 0 is TDC of cylinder 1),
            // at cam angle (720 - 45)/2 deg. Populated for sensor-bank completeness,
            // truth-log edge telemetry (`xdcr.pump`), and future cam-sync fault hooks;
            // `Ddec::step` derives engine speed from the 36-tooth TRS crank wheel.
            pump: WheelSpec {
                angles_rad: vec![(4.0 * PI - srs) / 2.0],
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
                rail_tau_s: 0.1,
            },
            tolerance_on: false,
            seed: 0,
        };
        let line_w = v("oil_p_limit_omega_rad_per_s")?;
        let line_p = v("oil_p_limit_pa")?;
        if line_w.len() < 2 || line_p.len() < 2 {
            return Err(DdecError::Spec(
                "oil_p_limit vectors require two values".into(),
            ));
        }
        let protection = match s("protection_option")? as i64 {
            0 => Protection::WarningOnly,
            1 => Protection::Rampdown,
            _ => Protection::Shutdown,
        };
        let codes = parse_codes(&read(&dir.join(format!("{variant}.codes.toml")))?)?;
        let tick_ms = libm::round(tick_s * 1e3) as u64;
        let j1587 = esim_j1587::MessageSet::parse(
            &read(&dir.join(format!("{variant}.j1587.toml")))?,
            &QUANTITIES,
            tick_ms,
        )
        .map_err(|e| DdecError::Spec(e.to_string()))?;
        let root = dir
            .ancestors()
            .find(|p| p.join("data").join("datalink").is_dir())
            .ok_or_else(|| DdecError::Io("no repository root".into()))?;
        let layouts = read(&root.join("data/datalink/j1939-layouts.toml"))?;
        let j1939 = esim_j1939::MessageSet::parse(
            &layouts,
            &read(&dir.join(format!("{variant}.j1939.toml")))?,
            &QUANTITIES,
            libm::round(tick_s * 1e9) as u64,
        )
        .map_err(|e| DdecError::Spec(e.to_string()))?;
        let rated = model.s("rated", "omega_rad_per_s")?;
        Ok(Self {
            tick_s,
            sensor,
            thermistor,
            r_pull_up,
            adc: (v_ref, bits),
            v_supply: v_sup,
            fault_v: (s("fault_low_volt")?, s("fault_high_volt")?),
            pressure_lo_span: (lo, span),
            oil_range: (oil[0], oil[1]),
            boost_range: (boost[0], boost[1]),
            throttle_lo_span: (tl, ts),
            battery_ratio: ratio,
            alt_thermistor,
            mature_heal_s: (s("mature_s")?, s("heal_s")?),
            warm_k: s("warm_enable_k")?,
            limits_k: (s("coolant_limit_k")?, s("oil_t_limit_k")?),
            oil_line: [(line_w[0], line_p[0]), (line_w[1], line_p[1])],
            delays_s: (
                s("coolant_delay_s")?,
                s("oil_t_delay_s")?,
                s("oil_p_delay_s")?,
            ),
            rampdown: (s("rampdown_s")?, s("rampdown_fraction")?),
            protection,
            flash_s: [
                s("flash_on_s")?,
                s("flash_off_s")?,
                s("flash_digit_pause_s")?,
                s("flash_code_pause_s")?,
            ],
            bulb_check_s: s("bulb_check_s")?,
            eui: [
                s("eui_kg_per_rad")?,
                s("eui_response_s")?,
                s("eui_response_long_s")?,
                s("eui_response_short_s")?,
            ],
            eui_enable_oil_k: s("eui_enable_oil_k")?,
            injector_enable_rad_per_s: s("injector_enable_rad_per_s")?,
            trs_teeth: teeth,
            substitutes_k: [
                s("sub_coolant_k")?,
                s("sub_air_k")?,
                s("sub_fuel_k")?,
                s("sub_oil_k")?,
            ],
            overspeed_rad_per_s: s("overspeed_rad_per_s")?,
            rated_rad_per_s: rated,
            rated_w: model.s("rated", "power_w")?,
            t_ref_n_m: model.s("controller", "low_torque_n_m")?,
            rho_fuel: model.s("cyl", "rho_ref_kg_per_m3")?,
            beta_fuel: model.s("cyl", "beta_per_k")?,
            t_rho_ref_k: model.s("cyl", "t_rho_ref_k")?,
            ctrl: controller_params(model, tick_s)?,
            n_cyl: model.s("cyl", "n_cyl")? as usize,
            codes,
            j1587,
            j1939,
        })
    }
}
