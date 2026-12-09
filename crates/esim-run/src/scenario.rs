//! Scenario files (sensors design, Section 12.1): run settings, start point, controller
//! options, scenario quantities, the schedule, scripted bus input, faults and jitter.

use esim_j1939::{MessageSet, NodeConfig};
use serde::Deserialize;

use crate::error::RunError;

/// Run mode.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    /// As fast as possible.
    #[default]
    Afap,
    /// Real time on a live interface.
    Realtime,
}

/// Plant fidelity level (ADR 0002).
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum Level {
    /// Mean-value cylinders and crankshaft.
    #[default]
    MeanValue,
    /// Crank-angle cylinders and crankshaft (`esim-cycle`).
    CrankAngle,
}

/// `[run]`.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunSection {
    /// Run seed.
    pub seed: u64,
    /// Duration (s).
    pub duration_s: f64,
    /// Mode.
    #[serde(default)]
    pub mode: Mode,
    /// Truth log every this many ticks.
    #[serde(default = "ten")]
    pub truth_every_ticks: u64,
    /// Measured log every this many ticks.
    #[serde(default = "ten")]
    pub measured_every_ticks: u64,
    /// Pin noise on (Q12).
    #[serde(default = "yes")]
    pub noise: bool,
    /// Unit tolerance on (Q12).
    #[serde(default)]
    pub tolerance: bool,
    /// Plant level.
    #[serde(default)]
    pub level: Level,
}

fn ten() -> u64 {
    10
}

fn yes() -> bool {
    true
}

/// `[start]`: the steady state the run starts from.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StartSection {
    /// Speed (rpm).
    pub speed_rpm: f64,
    /// Fuel as a fraction of full-load fuel at that speed.
    pub fuel_fraction: f64,
    /// Every thermal node at ambient.
    #[serde(default)]
    pub cold: bool,
}

/// `[ecu]`.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct EcuSection {
    /// `none`, `derate` or `derate_shutdown` (Q24); the parameter set's default when absent.
    pub protection: Option<String>,
    /// Source address (J2).
    pub source_address: Option<u8>,
    /// Running time at the start (s).
    pub t_run_s: Option<f64>,
    /// Engine hours at the start (h).
    #[serde(default)]
    pub hours_h: f64,
    /// Engine revolutions at the start.
    #[serde(default)]
    pub revolutions: f64,
}

/// `[aux]`: scenario quantities (Q17); absent values take the defaults.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct AuxSection {
    /// Fuel supply temperature (K).
    pub fuel_supply_t_k: Option<f64>,
    /// ECU temperature (K).
    pub ecu_t_k: Option<f64>,
    /// Battery voltage (V).
    pub battery_v: Option<f64>,
    /// Water in fuel.
    #[serde(default)]
    pub wif: bool,
}

/// `[schedule.vehicle]`: rigid-driveline vehicle road-load parameters when
/// `schedule.dyno = "vehicle"`.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleSection {
    /// Vehicle mass (kg).
    pub m_kg: f64,
    /// Rolling-resistance coefficient (dimensionless).
    pub c_rr: f64,
    /// Aerodynamic drag area `C_d A` (m^2).
    pub cd_a_m2: f64,
    /// Tire rolling radius (m).
    pub r_wheel_m: f64,
    /// Gearbox ratio (dimensionless).
    pub i_gear: f64,
    /// Final-drive axle ratio (dimensionless).
    pub i_axle: f64,
    /// Driveline mechanical efficiency in `(0, 1]`.
    pub eta_drive: f64,
    /// Wheel and driveline inertia referred to the wheels (kg m^2).
    #[serde(default)]
    pub j_wheel_kg_m2: f64,
}

impl VehicleSection {
    /// Converts to the plant's [`esim_plant::VehicleLoad`].
    #[must_use]
    pub fn to_load(self) -> esim_plant::VehicleLoad {
        esim_plant::VehicleLoad {
            m_kg: self.m_kg,
            c_rr: self.c_rr,
            cd_a_m2: self.cd_a_m2,
            r_wheel_m: self.r_wheel_m,
            i_gear: self.i_gear,
            i_axle: self.i_axle,
            eta_drive: self.eta_drive,
            j_wheel_kg_m2: self.j_wheel_kg_m2,
        }
    }
}

/// `[schedule.genset]`: constant electrical power load parameters when
/// `schedule.dyno = "genset"`.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GensetSection {
    /// Generator electrical efficiency in `(0, 1]`.
    pub eta_gen: f64,
    /// Generator rotor inertia referred to the crank (kg m^2).
    pub j_kg_m2: f64,
}

/// Governor selection of `[schedule]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GovernorKind {
    /// All-speed governor (lever sets target speed).
    AllSpeed,
    /// Pedal / min-max governor (lever sets fuel/torque demand).
    Pedal,
}

/// Validated dynamometer / load mode of `[schedule]`: carries the required load
/// parameters inside the variant so missing `[schedule.vehicle]` or `[schedule.genset]`
/// sections are unrepresentable after parsing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DynoKind {
    /// Torque setpoint (N m).
    Torque,
    /// Speed setpoint (rpm).
    Speed,
    /// Rigid-driveline vehicle road load; setpoint is road grade (rad).
    Vehicle(VehicleSection),
    /// Constant electrical power load; setpoint is electrical power (W).
    Genset(GensetSection),
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawScheduleSection {
    governor: String,
    lever: Vec<[f64; 2]>,
    dyno: String,
    dyno_setpoint: Vec<[f64; 2]>,
    #[serde(default)]
    vehicle: Option<VehicleSection>,
    #[serde(default)]
    genset: Option<GensetSection>,
    #[serde(default)]
    diag_request: Vec<[f64; 2]>,
}

/// `[schedule]`: piecewise-linear lever and dynamometer set points `[[t_s, value], …]`.
#[derive(Clone, Debug, Deserialize)]
#[serde(try_from = "RawScheduleSection")]
pub struct ScheduleSection {
    /// Validated governor mode.
    pub governor: GovernorKind,
    /// Throttle lever position in [0, 1].
    pub lever: Vec<[f64; 2]>,
    /// Validated dynamometer / load mode with any required parameters attached.
    pub dyno: DynoKind,
    /// Load setpoint: torque (N m), speed (rpm), road grade (rad), or electrical power (W).
    pub dyno_setpoint: Vec<[f64; 2]>,
    /// Engine 2: the Diagnostic Request Switch held over `[[t_on_s, t_off_s], …]`.
    pub diag_request: Vec<[f64; 2]>,
}

impl TryFrom<RawScheduleSection> for ScheduleSection {
    type Error = String;

    fn try_from(raw: RawScheduleSection) -> Result<Self, Self::Error> {
        let governor = match raw.governor.as_str() {
            "all_speed" => GovernorKind::AllSpeed,
            "pedal" => GovernorKind::Pedal,
            _ => {
                return Err(
                    "schedule.governor is all_speed or pedal; schedule.dyno is torque, speed, vehicle or genset"
                        .into(),
                );
            }
        };
        let dyno = match raw.dyno.as_str() {
            "torque" => DynoKind::Torque,
            "speed" => DynoKind::Speed,
            "vehicle" => {
                let v = raw.vehicle.ok_or_else(|| {
                    "schedule.dyno = \"vehicle\" requires [schedule.vehicle]".to_string()
                })?;
                if !(v.m_kg.is_finite()
                    && v.m_kg > 0.0
                    && v.r_wheel_m.is_finite()
                    && v.r_wheel_m > 0.0
                    && v.i_gear.is_finite()
                    && v.i_gear > 0.0
                    && v.i_axle.is_finite()
                    && v.i_axle > 0.0
                    && v.eta_drive.is_finite()
                    && v.eta_drive > 0.0
                    && v.eta_drive <= 1.0
                    && v.c_rr.is_finite()
                    && v.c_rr >= 0.0
                    && v.cd_a_m2.is_finite()
                    && v.cd_a_m2 >= 0.0
                    && v.j_wheel_kg_m2.is_finite()
                    && v.j_wheel_kg_m2 >= 0.0)
                {
                    return Err("[schedule.vehicle] parameters out of physical range".into());
                }
                DynoKind::Vehicle(v)
            }
            "genset" => {
                let g = raw.genset.ok_or_else(|| {
                    "schedule.dyno = \"genset\" requires [schedule.genset]".to_string()
                })?;
                if !(g.eta_gen.is_finite()
                    && g.eta_gen > 0.0
                    && g.eta_gen <= 1.0
                    && g.j_kg_m2.is_finite()
                    && g.j_kg_m2 >= 0.0)
                {
                    return Err(
                        "[schedule.genset] requires finite 0 < eta_gen <= 1 and j_kg_m2 >= 0"
                            .into(),
                    );
                }
                DynoKind::Genset(g)
            }
            _ => {
                return Err(
                    "schedule.governor is all_speed or pedal; schedule.dyno is torque, speed, vehicle or genset"
                        .into(),
                );
            }
        };
        Ok(Self {
            governor,
            lever: raw.lever,
            dyno,
            dyno_setpoint: raw.dyno_setpoint,
            diag_request: raw.diag_request,
        })
    }
}

/// `[wear]`: initial engine degradation state loaded from a TOML snapshot and/or inline
/// state overrides, applied to the plant hooks before tick 0.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct WearSection {
    /// Optional path to a TOML wear-state snapshot file containing any subset of the
    /// [`esim_wear::WearState`] fields.
    pub state_file: Option<String>,
    /// Soot in oil (mass fraction).
    pub soot: Option<f64>,
    /// Fuel in oil (mass fraction).
    pub fuel: Option<f64>,
    /// Oil TBN (kg KOH per kg oil).
    pub tbn: Option<f64>,
    /// Permanent shear loss of oil viscosity (fraction of new).
    pub shear: Option<f64>,
    /// Oil age since the last change (s).
    pub oil_age_s: Option<f64>,
    /// Dust captured by the air cleaner element (kg).
    pub dust_kg: Option<f64>,
    /// Charge air cooler fouling (fraction of its asymptote).
    pub cac: Option<f64>,
    /// Compressor fouling (fraction of its asymptote).
    pub comp: Option<f64>,
    /// Turbine fouling (fraction of its asymptote).
    pub turb: Option<f64>,
    /// Injector deposits (fraction of their asymptote).
    pub inj: Option<f64>,
    /// Liner wear at the top-ring reversal (m).
    pub liner_m: Option<f64>,
    /// Operating time since overhaul (s).
    pub engine_s: Option<f64>,
    /// Rod bearing clearance growth (m).
    pub bearing_m: Option<f64>,
    /// Intake valve seat recession (m).
    pub rec_in_m: Option<f64>,
    /// Exhaust valve seat recession (m).
    pub rec_ex_m: Option<f64>,
    /// Intake valve lash (m).
    pub lash_in_m: Option<f64>,
    /// Exhaust valve lash (m).
    pub lash_ex_m: Option<f64>,
    /// Coolant inhibitor (fraction of new).
    pub inhibitor: Option<f64>,
}

impl WearSection {
    /// True when neither a snapshot file nor any inline degradation field is set.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.state_file.is_none()
            && self.soot.is_none()
            && self.fuel.is_none()
            && self.tbn.is_none()
            && self.shear.is_none()
            && self.oil_age_s.is_none()
            && self.dust_kg.is_none()
            && self.cac.is_none()
            && self.comp.is_none()
            && self.turb.is_none()
            && self.inj.is_none()
            && self.liner_m.is_none()
            && self.engine_s.is_none()
            && self.bearing_m.is_none()
            && self.rec_in_m.is_none()
            && self.rec_ex_m.is_none()
            && self.lash_in_m.is_none()
            && self.lash_ex_m.is_none()
            && self.inhibitor.is_none()
    }

    /// Overlays every `Some` field onto `state` and clamps to physical bounds.
    pub fn apply_to(&self, state: &mut esim_wear::WearState) {
        if let Some(v) = self.soot {
            state.soot = v;
        }
        if let Some(v) = self.fuel {
            state.fuel = v;
        }
        if let Some(v) = self.tbn {
            state.tbn = v;
        }
        if let Some(v) = self.shear {
            state.shear = v;
        }
        if let Some(v) = self.oil_age_s {
            state.oil_age_s = v;
        }
        if let Some(v) = self.dust_kg {
            state.dust_kg = v;
        }
        if let Some(v) = self.cac {
            state.cac = v;
        }
        if let Some(v) = self.comp {
            state.comp = v;
        }
        if let Some(v) = self.turb {
            state.turb = v;
        }
        if let Some(v) = self.inj {
            state.inj = v;
        }
        if let Some(v) = self.liner_m {
            state.liner_m = v;
        }
        if let Some(v) = self.engine_s {
            state.engine_s = v;
        }
        if let Some(v) = self.bearing_m {
            state.bearing_m = v;
        }
        if let Some(v) = self.rec_in_m {
            state.rec_in_m = v;
        }
        if let Some(v) = self.rec_ex_m {
            state.rec_ex_m = v;
        }
        if let Some(v) = self.lash_in_m {
            state.lash_in_m = v;
        }
        if let Some(v) = self.lash_ex_m {
            state.lash_ex_m = v;
        }
        if let Some(v) = self.inhibitor {
            state.inhibitor = v;
        }
        *state = state.clamped();
    }
}

/// `[[bus_input]]`: a scripted received frame.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BusInput {
    /// Delivery time (s), rounded down to a tick.
    pub t_s: f64,
    /// Frame `IIIIIIII#DD…`.
    pub frame: String,
}

/// `[[j1587_input]]`: a scripted J1587 message from a client on the J1708 link (engine 2).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct J1587Input {
    /// Delivery time (s), rounded to a tick.
    pub t_s: f64,
    /// Characters as hex, checksum included.
    pub hex: String,
}

/// `[[fault]]` (faults design, Section 4): what is injected (layer, target, hook and its
/// parameters), when (onset, optional end) and how (step, or a linear ramp from the
/// hook's sound value to `value`).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaultSection {
    /// Catalogue id of the fault, carried into the event log for scoring.
    #[serde(default)]
    pub id: String,
    /// `plant`, `sensor`, `ecu` or `datalink`.
    pub layer: String,
    /// Component, channel, supply, wheel, code, PGN or `node`.
    pub target: String,
    /// Hook name.
    pub hook: String,
    /// On (s).
    pub t_on_s: f64,
    /// Off (s); absent for the rest of the run.
    pub t_off_s: Option<f64>,
    /// Ramp time (s) from the sound value to `value`; 0 for a step. Only hooks with a
    /// numeric magnitude ramp.
    #[serde(default)]
    pub ramp_s: f64,
    /// Main parameter (the magnitude).
    #[serde(default)]
    pub value: f64,
    /// Mean dwell on (s), intermittent hooks.
    #[serde(default)]
    pub tau_on_s: f64,
    /// Mean dwell off (s), intermittent hooks.
    #[serde(default)]
    pub tau_off_s: f64,
    /// Text parameter (a location name, a NAME in hex).
    #[serde(default)]
    pub text: String,
    /// Byte index (0-based) of the datalink `corrupt` hook.
    #[serde(default)]
    pub byte: u8,
    /// XOR mask of the datalink `corrupt` hook.
    #[serde(default)]
    pub mask: u8,
    /// TP.DT packet number (from 1) of the datalink `tp_drop` hook.
    #[serde(default)]
    pub packet: u8,
}

/// `[obd2]`: optional OBD-II (ISO 15765-2 + SAE J1979) responder on the CAN bus.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct Obd2Section {
    /// Enable the OBD-II responder on the CAN bus.
    #[serde(default)]
    pub enabled: bool,
    /// CAN addressing mode: `"11bit"` (default) or `"29bit"`.
    #[serde(default = "default_obd2_addressing")]
    pub addressing: String,
    /// 17-character VIN for Service `0x09` PID `0x02`.
    pub vin: Option<String>,
    /// Calibration ID for Service `0x09` PID `0x04`.
    pub calid: Option<String>,
    /// ECU name for Service `0x09` PID `0x0A`, `"<acronym>-<name>"` with a 1–4 character
    /// acronym and a 1–15 character name (e.g. `"ECM-EngineControl"`).
    pub ecuname: Option<String>,
}

fn default_obd2_addressing() -> String {
    "11bit".to_string()
}

/// `[j1939]`.
#[derive(Clone, Debug, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct J1939Section {
    /// Jitter `J` (ticks) per PGN.
    #[serde(default)]
    pub jitter: Vec<Jitter>,
    /// Where the set sends DM1 only while a fault is active: one DM1 without codes at once
    /// when the active list becomes empty (the alternative of J20; default off, the engine
    /// falls silent at the heal).
    #[serde(default)]
    pub dm1_all_clear: bool,
}

impl J1939Section {
    /// The node configuration of `set` under these options and the run seed.
    #[must_use]
    pub fn node_config(&self, set: &MessageSet, seed: u64) -> NodeConfig {
        let mut set = set.clone();
        set.dm1_all_clear_on_heal = self.dm1_all_clear;
        NodeConfig {
            set,
            seed,
            jitter_ticks: self.jitter.iter().map(|j| (j.pgn, j.ticks)).collect(),
        }
    }
}

/// Jitter of one group.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Jitter {
    /// PGN.
    pub pgn: u32,
    /// Ticks.
    pub ticks: u64,
}

/// A scenario.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// Description.
    #[serde(default)]
    pub description: String,
    /// Engine variant.
    pub variant: String,
    /// Run settings.
    pub run: RunSection,
    /// Start.
    pub start: StartSection,
    /// Controller options.
    #[serde(default)]
    pub ecu: EcuSection,
    /// Scenario quantities.
    #[serde(default)]
    pub aux: AuxSection,
    /// Schedule.
    pub schedule: ScheduleSection,
    /// Scripted bus input.
    #[serde(default)]
    pub bus_input: Vec<BusInput>,
    /// Faults.
    #[serde(default)]
    pub fault: Vec<FaultSection>,
    /// Datalink options.
    #[serde(default)]
    pub j1939: J1939Section,
    /// Scripted J1587 input (engine 2).
    #[serde(default)]
    pub j1587_input: Vec<J1587Input>,
    /// Optional initial engine wear state applied to the plant hooks before tick 0.
    #[serde(default)]
    pub wear: WearSection,
    /// Optional OBD-II (ISO-TP / SAE J1979) responder on the CAN bus.
    #[serde(default)]
    pub obd2: Obd2Section,
}

impl Scenario {
    /// Parses a scenario.
    ///
    /// # Errors
    ///
    /// [`RunError::Spec`] for malformed TOML or an invalid schedule.
    pub fn parse(text: &str) -> Result<Self, RunError> {
        let s: Self = toml::from_str(text).map_err(|e| RunError::Spec(format!("scenario: {e}")))?;
        if !(s.run.duration_s.is_finite() && s.run.duration_s > 0.0) {
            return Err(RunError::Spec(
                "run.duration_s must be finite and positive".into(),
            ));
        }
        if s.run.truth_every_ticks == 0 || s.run.measured_every_ticks == 0 {
            return Err(RunError::Spec(
                "run.truth_every_ticks and run.measured_every_ticks must be >= 1".into(),
            ));
        }
        if !(s.start.speed_rpm.is_finite() && s.start.speed_rpm > 0.0) {
            return Err(RunError::Spec(
                "start.speed_rpm must be finite and positive".into(),
            ));
        }
        if !(s.start.fuel_fraction.is_finite() && (0.0..=1.2).contains(&s.start.fuel_fraction)) {
            return Err(RunError::Spec(
                "start.fuel_fraction must be finite and in [0, 1.2]".into(),
            ));
        }
        for (name, pts) in [
            ("lever", &s.schedule.lever),
            ("dyno_setpoint", &s.schedule.dyno_setpoint),
        ] {
            if pts.is_empty()
                || pts.iter().any(|p| !(p[0].is_finite() && p[1].is_finite()))
                || pts
                    .windows(2)
                    .any(|w| w[1][0].partial_cmp(&w[0][0]).is_none_or(|o| o.is_lt()))
            {
                return Err(RunError::Spec(format!(
                    "schedule.{name} must be non-empty, finite, and ascending in time"
                )));
            }
        }
        for (i, b) in s.bus_input.iter().enumerate() {
            if !(b.t_s.is_finite() && b.t_s >= 0.0) {
                return Err(RunError::Spec(format!(
                    "bus_input[{i}].t_s must be finite and non-negative"
                )));
            }
        }
        for (i, b) in s.j1587_input.iter().enumerate() {
            if !(b.t_s.is_finite() && b.t_s >= 0.0) {
                return Err(RunError::Spec(format!(
                    "j1587_input[{i}].t_s must be finite and non-negative"
                )));
            }
        }
        if s.obd2.enabled && !matches!(s.obd2.addressing.as_str(), "11bit" | "29bit") {
            return Err(RunError::Spec(
                "[obd2] addressing must be \"11bit\" or \"29bit\"".into(),
            ));
        }
        if let Some(name) = &s.obd2.ecuname
            && esim_obd2::EcuName::parse(name).is_none()
        {
            return Err(RunError::Spec(format!(
                "[obd2] ecuname {name:?} must be \"<acronym>-<name>\" with a 1-4 character \
                 acronym and a 1-15 character printable ASCII name"
            )));
        }
        for (i, f) in s.fault.iter().enumerate() {
            let finite_nonneg = |x: f64| x.is_finite() && x >= 0.0;
            if !finite_nonneg(f.t_on_s)
                || !finite_nonneg(f.ramp_s)
                || f.t_off_s.is_some_and(|t| !(t.is_finite() && t > f.t_on_s))
            {
                return Err(RunError::Spec(format!(
                    "fault {i}: t_on_s and ramp_s must be finite and non-negative, t_off_s after t_on_s"
                )));
            }
        }
        Ok(s)
    }
}

/// Piecewise-linear interpolation of `[[t, v], …]`, held beyond the ends.
#[must_use]
pub fn pwl(pts: &[[f64; 2]], t: f64) -> f64 {
    let Some(first) = pts.first() else {
        return 0.0;
    };
    if t <= first[0] {
        return first[1];
    }
    for w in pts.windows(2) {
        if t <= w[1][0] {
            let dt = w[1][0] - w[0][0];
            return if dt > 0.0 {
                w[0][1] + (w[1][1] - w[0][1]) * (t - w[0][0]) / dt
            } else {
                w[1][1]
            };
        }
    }
    pts.last().map_or(0.0, |p| p[1])
}
