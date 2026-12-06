//! The controller: tasks of Section 3.3 on the inputs of each tick (sensors design,
//! Sections 5.1–5.8).

use std::f64::consts::PI;

use esim_sensor::EcuInputs;

use crate::control::{Controller, Demand, Limit};
use crate::diag::{
    Alarm, Cond, DtcChange, DtcDef, DtcState, DtcStatus, Enable, is_error_fmi, step,
};
use crate::spec::{EcuSpec, InputKind, Protection};
use crate::speed::Wheel;

/// Published quantities, in the order of [`PUBLISHED`].
pub const PUBLISHED: [&str; 34] = [
    "engine_speed",
    "torque_mode",
    "demand_torque",
    "actual_torque",
    "accelerator",
    "load",
    "friction_torque",
    "desired_speed",
    "coolant_temperature",
    "fuel_temperature",
    "oil_temperature",
    "fuel_delivery_pressure",
    "oil_pressure",
    "boost_pressure",
    "intake_manifold_temperature",
    "barometric_pressure",
    "rail_pressure",
    "fuel_rate",
    "battery_potential",
    "engine_hours",
    "engine_revolutions",
    "low_idle_speed",
    "high_idle_speed",
    "reference_torque",
    "ec1_torque_1",
    "ec1_speed_2",
    "ec1_torque_2",
    "ec1_speed_3",
    "ec1_torque_3",
    "ec1_speed_4",
    "ec1_torque_4",
    "ec1_speed_5",
    "ec1_torque_5",
    "total_fuel",
];

/// Status of a published or processed value (Section 5.8).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Measured.
    Valid = 0,
    /// A default is in use.
    Substituted = 1,
    /// An error-indicator FMI is active on the quantity's SPN.
    Error = 2,
    /// No sensor.
    NotAvailable = 3,
}

/// A published value (SI) with its status.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Published {
    /// Value in SI.
    pub value: f64,
    /// Status.
    pub status: Status,
}

/// An active or previously active code as published.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dtc {
    /// SPN.
    pub spn: u32,
    /// FMI.
    pub fmi: u8,
    /// Occurrence count.
    pub oc: u8,
    /// Tick of activation.
    pub since_tick: u64,
}

/// Lamp states as J1939 2-bit codes (0 off, 1 on).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Lamps {
    /// Amber warning lamp.
    pub awl: u8,
    /// Red stop lamp.
    pub rsl: u8,
}

/// Everything the controller publishes, refreshed every tick.
#[derive(Clone, Debug)]
pub struct EcuPublished {
    /// Quantities in [`PUBLISHED`] order.
    pub q: Vec<Published>,
    /// Active codes, oldest activation first, ties by SPN then FMI.
    pub active: Vec<Dtc>,
    /// Previously active codes, same order.
    pub previous: Vec<Dtc>,
    /// Lamps.
    pub lamps: Lamps,
}

/// Engine state (Section 5.2, Q20).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngineState {
    /// Stopped.
    Stopped = 0,
    /// Cranking.
    Cranking = 1,
    /// Running.
    Running = 2,
}

/// Speed source (Section 5.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpeedSource {
    /// Crank wheel.
    Crank = 0,
    /// Pump wheel.
    Pump = 1,
    /// Neither: fuel cut.
    None = 2,
}

/// The operator's demand mode: the throttle sets the all-speed governor's set point, or a
/// fraction of the full-load fuel (pedal).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GovernorMode {
    /// All-speed governor between low and high idle.
    AllSpeed,
    /// Pedal: the throttle is a fraction of full-load fuel.
    Pedal,
}

/// Diagnostic services (DM3, DM11).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagService {
    /// Clear previously active codes and their counts.
    ClearPrevious,
    /// Clear active codes.
    ClearActive,
}

/// An event of the controller for the event log.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EcuEvent {
    /// A code changed state.
    Dtc {
        /// SPN.
        spn: u32,
        /// FMI.
        fmi: u8,
        /// Change.
        change: DtcChange,
        /// Occurrence count after it.
        oc: u8,
    },
    /// Lamps changed.
    Lamps(Lamps),
    /// The derate target changed (fraction).
    Derate(f64),
    /// Shutdown warning (1109.31) started.
    ShutdownWarning,
    /// Shutdown executed.
    Shutdown,
    /// Engine state changed.
    State(EngineState),
}

/// Errors of the controller build.
#[derive(Clone, Debug, PartialEq)]
pub enum EcuError {
    /// An input the diagnostics need is missing.
    MissingInput(&'static str),
    /// An invalid table or parameter.
    BadParameter(String),
}

impl std::fmt::Display for EcuError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingInput(n) => write!(f, "the controller needs input {n:?}"),
            Self::BadParameter(e) => write!(f, "invalid controller parameter: {e}"),
        }
    }
}

impl std::error::Error for EcuError {}

#[derive(Clone, Copy, Debug)]
struct Ch {
    ect: usize,
    fuel_t: usize,
    mat: usize,
    map: usize,
    oil_p: usize,
    rail_p: usize,
    bap: usize,
    ecu_t: usize,
    thr: usize,
    wif: usize,
    vbat: usize,
    sup: [usize; 3],
}

#[derive(Clone, Copy, Debug)]
struct InputState {
    count: u16,
    volts: f64,
    check_v: f64,
    value: f64,
    filtered: f64,
    used: f64,
    status: Status,
    started: bool,
}

impl Default for InputState {
    fn default() -> Self {
        Self {
            count: 0,
            volts: 0.0,
            check_v: 0.0,
            value: 0.0,
            filtered: 0.0,
            used: 0.0,
            status: Status::Valid,
            started: false,
        }
    }
}

/// The engine controller.
#[derive(Clone, Debug)]
pub struct Ecu {
    spec: EcuSpec,
    ch: Ch,
    alpha: Vec<f64>,
    inputs: Vec<InputState>,
    crank: Wheel,
    pump: Wheel,
    crank_index: usize,
    segments: crate::speed::Segments,
    pump_ref_bad_revs: u32,
    pump_ref_bad: bool,
    omega: f64,
    speed_valid: bool,
    source: SpeedSource,
    state: EngineState,
    t_run_s: f64,
    stopped_s: f64,
    dtcs: Vec<DtcDef>,
    status: Vec<DtcStatus>,
    ctrl: Controller,
    q_cmd: f64,
    q_fl: f64,
    n_set: f64,
    derate: f64,
    derate_target: f64,
    speed_limited: bool,
    shutdown_timer_s: f64,
    shutdown: bool,
    overspeed_cut: bool,
    map_model_pa: f64,
    steady_prev: (f64, f64),
    rail_set_pa: f64,
    hours_s: f64,
    revolutions: f64,
    /// Total fuel used (m^3), at the controller's fuel density.
    fuel_m3: f64,
    published: EcuPublished,
    events: Vec<EcuEvent>,
    error_spns: Vec<u32>,
    lamps: Lamps,
}

fn interp(t: &[(f64, f64)], x: f64) -> f64 {
    if t.is_empty() || !x.is_finite() {
        return 0.0;
    }
    if x <= t[0].0 {
        return t[0].1;
    }
    for w in t.windows(2) {
        if x <= w[1].0 {
            let dx = w[1].0 - w[0].0;
            return if dx > 0.0 {
                w[0].1 + (w[1].1 - w[0].1) * (x - w[0].0) / dx
            } else {
                w[0].1
            };
        }
    }
    t[t.len() - 1].1
}

/// Whether the throttle is at zero for the torque mode (J9): within 0.5 %, a few counts of
/// the 12-bit potentiometer input.
fn mode_low_idle(throttle: f64) -> bool {
    throttle < 0.005
}

fn lag(dt: f64, tau: f64) -> f64 {
    if tau > 0.0 {
        1.0 - libm::exp(-dt / tau)
    } else {
        1.0
    }
}

impl Ecu {
    /// The controller of `spec` with `extra` codes that are not simulated (M5 injection);
    /// the governor integral starts at `q0` (kg per cycle).
    ///
    /// # Errors
    ///
    /// [`EcuError`] when an input the diagnostics need is missing.
    pub fn build(spec: &EcuSpec, extra: &[(u32, u8, bool)], q0: f64) -> Result<Self, EcuError> {
        if !(spec.tick_s.is_finite() && spec.tick_s > 0.0) {
            return Err(EcuError::BadParameter(
                "tick_s must be finite and positive".into(),
            ));
        }
        if !(spec.adc.0.is_finite() && spec.adc.0 > 0.0 && (1..=16).contains(&spec.adc.1)) {
            return Err(EcuError::BadParameter(
                "adc requires finite positive v_ref and bits in 1..=16".into(),
            ));
        }
        if !(spec.v_supply_nominal.is_finite() && spec.v_supply_nominal > 0.0) {
            return Err(EcuError::BadParameter(
                "v_supply_nominal must be finite and positive".into(),
            ));
        }
        if spec.speed.crank_positions == 0
            || spec.speed.crank_teeth == 0
            || spec.speed.pump_edges == 0
        {
            return Err(EcuError::BadParameter(
                "wheel geometry requires positive crank_positions, crank_teeth and pump_edges"
                    .into(),
            ));
        }
        for c in &spec.inputs {
            match c.kind {
                InputKind::Ratiometric {
                    monitor: Some(m), ..
                }
                | InputKind::Potentiometer { monitor: m, .. }
                    if m >= spec.inputs.len() =>
                {
                    return Err(EcuError::BadParameter(format!(
                        "{}: supply monitor index {m} out of range",
                        c.id
                    )));
                }
                _ => {}
            }
        }
        let find = |id: &'static str| {
            spec.inputs
                .iter()
                .position(|c| c.id == id)
                .ok_or(EcuError::MissingInput(id))
        };
        let ch = Ch {
            ect: find("ect")?,
            fuel_t: find("fuel_t")?,
            mat: find("mat")?,
            map: find("map")?,
            oil_p: find("oil_p")?,
            rail_p: find("rail_p")?,
            bap: find("bap")?,
            ecu_t: find("ecu_t")?,
            thr: find("thr")?,
            wif: find("wif")?,
            vbat: find("vbat")?,
            sup: [find("sup1")?, find("sup2")?, find("sup3")?],
        };
        let d = &spec.diag;
        let h_t = d.hysteresis.0;
        let (m, h) = (d.mature_s, d.heal_s);
        let def = |spn, fmi, alarm, enable, cond| DtcDef {
            spn,
            fmi,
            alarm,
            enable,
            mature_s: m,
            heal_s: h,
            cond,
        };
        use Alarm::{Stop, Warning};
        use Enable::{Key, Run, Run3Min, Stopped};
        let (tlo, thi) = d.thermistor_v;
        let (rlo, rhi) = d.ratiometric_v;
        let mut dtcs = vec![
            def(110, 3, Warning, Key, Cond::PinHigh(ch.ect, thi)),
            def(110, 4, Warning, Key, Cond::PinLow(ch.ect, tlo)),
            def(
                110,
                15,
                Warning,
                Run3Min,
                Cond::Above(ch.ect, d.coolant_k[0], h_t),
            ),
            def(
                110,
                16,
                Warning,
                Run3Min,
                Cond::Above(ch.ect, d.coolant_k[1], h_t),
            ),
            def(
                110,
                0,
                Stop,
                Run3Min,
                Cond::Above(ch.ect, d.coolant_k[2], h_t),
            ),
            def(105, 3, Warning, Key, Cond::PinHigh(ch.mat, thi)),
            def(105, 4, Warning, Key, Cond::PinLow(ch.mat, tlo)),
            def(105, 15, Warning, Run, Cond::Above(ch.mat, d.mat_k[0], h_t)),
            def(105, 16, Warning, Run, Cond::Above(ch.mat, d.mat_k[1], h_t)),
            def(105, 0, Stop, Run3Min, Cond::Above(ch.mat, d.mat_k[2], h_t)),
            def(174, 3, Warning, Key, Cond::PinHigh(ch.fuel_t, thi)),
            def(174, 4, Warning, Key, Cond::PinLow(ch.fuel_t, tlo)),
            def(
                174,
                16,
                Warning,
                Run3Min,
                Cond::Above(ch.fuel_t, d.fuel_k[0], h_t),
            ),
            def(
                174,
                0,
                Stop,
                Run3Min,
                Cond::Above(ch.fuel_t, d.fuel_k[1], h_t),
            ),
            def(100, 4, Warning, Key, Cond::PinLow(ch.oil_p, rlo)),
            def(100, 18, Warning, Run, Cond::OilLow(0)),
            def(100, 1, Stop, Run, Cond::OilLow(1)),
            def(100, 31, Warning, Stopped, Cond::OilStopped),
            def(157, 3, Stop, Key, Cond::PinHigh(ch.rail_p, d.rail_v.1)),
            def(157, 4, Stop, Key, Cond::PinLow(ch.rail_p, d.rail_v.0)),
            DtcDef {
                mature_s: d.rail_mismatch.1,
                ..def(1347, 7, Warning, Run, Cond::RailMismatch)
            },
            def(108, 2, Warning, Key, Cond::Bap),
            DtcDef {
                mature_s: d.map_model.1,
                ..def(102, 2, Warning, Run, Cond::MapModel)
            },
            def(
                91,
                3,
                Warning,
                Key,
                Cond::PinHigh(ch.thr, d.throttle_frac.1),
            ),
            def(91, 4, Warning, Key, Cond::PinLow(ch.thr, d.throttle_frac.0)),
            def(97, 3, Warning, Key, Cond::PinHigh(ch.wif, rhi)),
            def(97, 4, Warning, Key, Cond::PinLow(ch.wif, rlo)),
            DtcDef {
                mature_s: d.wif.1,
                ..def(97, 16, Warning, Key, Cond::Water)
            },
        ];
        for (i, spn) in [3509u32, 3510, 3511].into_iter().enumerate() {
            dtcs.push(def(spn, 3, Warning, Key, Cond::SupplyHigh(ch.sup[i])));
            dtcs.push(def(spn, 4, Warning, Key, Cond::SupplyLow(ch.sup[i])));
        }
        dtcs.extend([
            DtcDef {
                mature_s: d.battery_low.1,
                ..def(627, 18, Warning, Run, Cond::BatteryLow)
            },
            def(
                1136,
                16,
                Warning,
                Key,
                Cond::Above(ch.ecu_t, d.ecu_k[0], h_t),
            ),
            def(1136, 0, Stop, Key, Cond::Above(ch.ecu_t, d.ecu_k[1], h_t)),
            def(190, 16, Warning, Run, Cond::Overspeed(d.overspeed.0)),
            def(190, 0, Warning, Run, Cond::Overspeed(d.overspeed.1)),
            def(637, 8, Warning, Run, Cond::CrankMissing),
            def(637, 2, Warning, Run, Cond::CrankExtra),
            def(637, 10, Warning, Run, Cond::CrankGap),
            def(636, 8, Warning, Run, Cond::PumpMissing),
            def(636, 2, Warning, Run, Cond::PumpExtra),
            def(636, 10, Warning, Run, Cond::PumpGap),
            def(637, 7, Warning, Run, Cond::PumpRef),
        ]);
        let info = |spn, fmi, alarm, cond| DtcDef {
            spn,
            fmi,
            alarm,
            enable: Key,
            mature_s: 0.0,
            heal_s: 0.0,
            cond,
        };
        dtcs.extend([
            info(1569, 31, Warning, Cond::Derating),
            info(189, 0, Warning, Cond::SpeedDerate),
            info(1109, 31, Warning, Cond::ShutdownWarning),
            info(1110, 31, Stop, Cond::Shutdown),
        ]);
        // Alarm levels of the simulated codes come from the facts; the status codes 1569.31,
        // 189.00, 1109.31 and 1110.31 included.
        for d in &mut dtcs {
            match spec
                .alarm_levels
                .iter()
                .find(|a| a.0 == d.spn && a.1 == d.fmi)
            {
                Some(a) => d.alarm = if a.2 { Stop } else { Warning },
                None => {
                    return Err(EcuError::BadParameter(format!(
                        "no alarm level for {}.{:02}",
                        d.spn, d.fmi
                    )));
                }
            }
        }
        for &(spn, fmi, stop) in extra {
            if !dtcs.iter().any(|x| x.spn == spn && x.fmi == fmi) {
                dtcs.push(def(
                    spn,
                    fmi,
                    if stop { Stop } else { Warning },
                    Key,
                    Cond::Never,
                ));
            }
        }
        let n = dtcs.len();
        let published = EcuPublished {
            q: vec![
                Published {
                    value: 0.0,
                    status: Status::NotAvailable,
                };
                PUBLISHED.len()
            ],
            active: Vec::with_capacity(n),
            previous: Vec::with_capacity(n),
            lamps: Lamps::default(),
        };
        Ok(Self {
            alpha: spec
                .inputs
                .iter()
                .map(|c| lag(spec.tick_s, c.tau_filter_s))
                .collect(),
            inputs: vec![InputState::default(); spec.inputs.len()],
            crank: Wheel::new(spec.speed.crank_teeth, false),
            pump: Wheel::new(spec.speed.pump_edges, true),
            crank_index: 0,
            segments: crate::speed::Segments::default(),
            pump_ref_bad_revs: 0,
            pump_ref_bad: false,
            omega: 0.0,
            speed_valid: false,
            source: SpeedSource::Crank,
            state: if spec.t_run_start_s.is_some() {
                EngineState::Running
            } else {
                EngineState::Stopped
            },
            t_run_s: spec.t_run_start_s.unwrap_or(0.0),
            stopped_s: 0.0,
            status: vec![DtcStatus::default(); n],
            dtcs,
            ctrl: Controller::new(spec.control.clone(), q0),
            q_cmd: q0,
            q_fl: 0.0,
            n_set: spec.control.omega_low_idle,
            derate: 0.0,
            derate_target: 0.0,
            speed_limited: false,
            shutdown_timer_s: 0.0,
            shutdown: false,
            overspeed_cut: false,
            map_model_pa: 0.0,
            steady_prev: (0.0, 0.0),
            rail_set_pa: spec.rail.p_lo_pa,
            hours_s: spec.totals_start.0,
            revolutions: spec.totals_start.1,
            fuel_m3: 0.0,
            published,
            events: Vec::with_capacity(64),
            error_spns: Vec::with_capacity(n),
            lamps: Lamps::default(),
            ch,
            spec: spec.clone(),
        })
    }

    /// The code table.
    #[must_use]
    pub fn dtcs(&self) -> &[DtcDef] {
        &self.dtcs
    }

    /// Fault-manager record of the code `spn.fmi`.
    #[must_use]
    pub fn dtc(&self, spn: u32, fmi: u8) -> Option<&DtcStatus> {
        let i = self
            .dtcs
            .iter()
            .position(|d| d.spn == spn && d.fmi == fmi)?;
        Some(&self.status[i])
    }

    /// Forces (M5 injection at the controller layer) or releases the code `spn.fmi`;
    /// `false` when the table has no such code.
    pub fn force_dtc(&mut self, spn: u32, fmi: u8, on: bool) -> bool {
        match self.dtcs.iter().position(|d| d.spn == spn && d.fmi == fmi) {
            Some(i) => {
                self.status[i].forced = on;
                true
            }
            None => false,
        }
    }

    /// Suppresses (M5 injection at the controller layer: a diagnostic that fails to
    /// detect) or restores the code `spn.fmi`; `false` when the table has no such code.
    pub fn suppress_dtc(&mut self, spn: u32, fmi: u8, on: bool) -> bool {
        match self.dtcs.iter().position(|d| d.spn == spn && d.fmi == fmi) {
            Some(i) => {
                self.status[i].suppressed = on;
                true
            }
            None => false,
        }
    }

    /// What the controller publishes.
    #[must_use]
    pub fn published(&self) -> &EcuPublished {
        &self.published
    }

    /// Events of the last tick.
    #[must_use]
    pub fn events(&self) -> &[EcuEvent] {
        &self.events
    }

    /// Rail pressure set point of the last tick (Pa gauge), the input of the rail stand-in.
    #[must_use]
    pub fn rail_set_pa(&self) -> f64 {
        self.rail_set_pa
    }

    /// Measured engine speed (rad/s).
    #[must_use]
    pub fn speed(&self) -> f64 {
        self.omega
    }

    /// Engine state.
    #[must_use]
    pub fn state(&self) -> EngineState {
        self.state
    }

    /// Current derate (fraction).
    #[must_use]
    pub fn derate(&self) -> f64 {
        self.derate
    }

    /// Value the control used for channel `id` (SI).
    #[must_use]
    pub fn used(&self, id: &str) -> Option<f64> {
        let i = self.spec.inputs.iter().position(|c| c.id == id)?;
        Some(self.inputs[i].used)
    }

    /// Processed (filtered, before substitution) value of channel `id` (SI).
    #[must_use]
    pub fn value(&self, id: &str) -> Option<f64> {
        let i = self.spec.inputs.iter().position(|c| c.id == id)?;
        Some(self.inputs[i].filtered)
    }

    /// The governor set point (rad/s).
    #[must_use]
    pub fn n_set(&self) -> f64 {
        self.n_set
    }

    /// The control law.
    #[must_use]
    pub fn controller(&self) -> &Controller {
        &self.ctrl
    }

    /// Performs a diagnostic service (DM3, DM11).
    pub fn service(&mut self, s: DiagService) {
        for (i, st) in self.status.iter_mut().enumerate() {
            match s {
                DiagService::ClearPrevious => {
                    if st.state == DtcState::PreviouslyActive {
                        st.state = DtcState::Inactive;
                        st.before = DtcState::Inactive;
                        st.oc = 0;
                        st.t_mature = 0;
                        st.t_heal = 0;
                        st.cond = false;
                        self.events.push(EcuEvent::Dtc {
                            spn: self.dtcs[i].spn,
                            fmi: self.dtcs[i].fmi,
                            change: DtcChange::Cleared,
                            oc: 0,
                        });
                    } else if st.state == DtcState::Pending
                        && st.before == DtcState::PreviouslyActive
                    {
                        // Clear the remembered previous history so a transient pending
                        // condition that drops cannot resurrect a DM3-cleared DTC.
                        st.before = DtcState::Inactive;
                        st.oc = 0;
                        self.events.push(EcuEvent::Dtc {
                            spn: self.dtcs[i].spn,
                            fmi: self.dtcs[i].fmi,
                            change: DtcChange::Cleared,
                            oc: 0,
                        });
                    }
                }
                DiagService::ClearActive => {
                    if st.state == DtcState::Active {
                        st.state = DtcState::Inactive;
                        st.before = DtcState::Inactive;
                        st.oc = 0;
                        st.t_mature = 0;
                        st.t_heal = 0;
                        st.cond = false;
                        self.events.push(EcuEvent::Dtc {
                            spn: self.dtcs[i].spn,
                            fmi: self.dtcs[i].fmi,
                            change: DtcChange::Cleared,
                            oc: 0,
                        });
                    }
                }
            }
        }
        self.rebuild_error_spns();
        self.publish_lists();
    }

    fn rebuild_error_spns(&mut self) {
        self.error_spns.clear();
        for (def, st) in self.dtcs.iter().zip(&self.status) {
            if st.state == DtcState::Active
                && is_error_fmi(def.fmi)
                && !self.error_spns.contains(&def.spn)
            {
                self.error_spns.push(def.spn);
            }
        }
    }

    fn active(&self, spn: u32, fmi: u8) -> bool {
        self.dtcs
            .iter()
            .zip(&self.status)
            .any(|(d, s)| d.spn == spn && d.fmi == fmi && s.state == DtcState::Active)
    }

    fn any_active(&self, spn: u32, fmis: &[u8]) -> bool {
        fmis.iter().any(|&f| self.active(spn, f))
    }

    /// Fast, diagnostic and slow tasks due at tick `k` (Section 3.3); returns `u_k` (kg
    /// per cylinder and cycle). No allocation.
    pub fn tick(&mut self, k: u64, inputs: &EcuInputs, mode: GovernorMode) -> f64 {
        self.events.clear();
        let dt = self.spec.tick_s;
        let now_us = libm::round(k as f64 * dt * 1e6) as u64;
        self.process_inputs(inputs);
        self.process_speed(inputs, now_us);
        // The state follows the speed once a full revolution of edges defines it; while
        // waiting for edges, keep accumulating time in the current state so KOEO stopped
        // checks and steady running starts advance monotonically.
        if self.speed_valid {
            self.update_state(dt);
        } else {
            match self.state {
                EngineState::Running => self.t_run_s += dt,
                EngineState::Stopped => self.stopped_s += dt,
                EngineState::Cranking => {}
            }
        }
        if k.is_multiple_of(10) {
            self.diagnostics(k, 10.0 * dt);
        }
        self.substitute();
        let q = self.control(mode);
        if k > 0 && k.is_multiple_of(100) && self.state != EngineState::Stopped {
            self.hours_s += 100.0 * dt;
        }
        self.revolutions += self.omega * dt / (2.0 * PI);
        self.publish(q);
        q
    }

    fn process_inputs(&mut self, inputs: &EcuInputs) {
        let (v_ref, bits) = self.spec.adc;
        let full = f64::from(1u32 << bits);
        let v_nom = self.spec.v_supply_nominal;
        let (sup_lo, sup_hi) = self.spec.diag.supply_v;
        for (i, s) in self.inputs.iter_mut().enumerate() {
            s.count = inputs.counts.get(i).copied().unwrap_or(0);
            s.volts = (f64::from(s.count) + 0.5) * v_ref / full;
        }
        for i in 0..self.spec.inputs.len() {
            let v = self.inputs[i].volts;
            let (x, check) = match &self.spec.inputs[i].kind {
                InputKind::Thermistor { table, r_pull_up } => {
                    let r = r_pull_up * v / (v_ref - v).max(1e-9);
                    (table.temperature(r.max(1e-6)), v)
                }
                InputKind::Ratiometric {
                    p_min,
                    p_max,
                    lo,
                    span,
                    monitor,
                } => {
                    // Only apply ratiometric supply correction when the monitored supply
                    // is within its valid range; dividing by a shorted/open supply's
                    // half-LSB ADC voltage would fabricate phantom mid-scale readings.
                    let v_corr = match monitor {
                        Some(m) => {
                            let v_sup = self.monitor_volts(*m);
                            if v_sup >= sup_lo && v_sup <= sup_hi && v_sup > 0.0 {
                                v * v_nom / v_sup
                            } else {
                                v
                            }
                        }
                        None => v * v_nom / v_ref,
                    };
                    let p = if span.abs() > 0.0 {
                        p_min + (v_corr / v_nom - lo) / span * (p_max - p_min)
                    } else {
                        *p_min
                    };
                    let (lo_p, hi_p) = if p_min <= p_max {
                        (*p_min, *p_max)
                    } else {
                        (*p_max, *p_min)
                    };
                    (p.clamp(lo_p, hi_p), v_corr)
                }
                InputKind::Potentiometer { lo, span, monitor } => {
                    let v_sup = self.monitor_volts(*monitor);
                    let frac = if v_sup >= sup_lo && v_sup <= sup_hi && v_sup > 0.0 {
                        v / v_sup
                    } else {
                        v / v_nom
                    };
                    let pos = if span.abs() > 0.0 {
                        ((frac - lo) / span).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    (pos, frac)
                }
                InputKind::Level => (v, v),
                InputKind::Divider { ratio } => {
                    let val = if ratio.abs() > 0.0 { v / ratio } else { 0.0 };
                    (val, val)
                }
            };
            let a = self.alpha[i];
            let s = &mut self.inputs[i];
            s.value = x;
            s.check_v = check;
            if s.started {
                s.filtered += a * (x - s.filtered);
            } else {
                s.filtered = x;
                s.started = true;
            }
        }
    }

    fn monitor_volts(&self, m: usize) -> f64 {
        match self.spec.inputs[m].kind {
            InputKind::Divider { ratio } => self.inputs[m].volts / ratio,
            _ => self.inputs[m].volts,
        }
    }

    fn process_speed(&mut self, inputs: &EcuInputs, now_us: u64) {
        let (c, p) = (inputs.crank.as_slice(), inputs.pump.as_slice());
        let (mut i, mut j) = (0, 0);
        let step_rad = 2.0 * PI / self.spec.speed.crank_positions as f64;
        while i < c.len() || j < p.len() {
            let crank_next = j >= p.len() || (i < c.len() && c[i] <= p[j]);
            if crank_next {
                if self.crank.edge(c[i]) {
                    self.crank_index = 0;
                } else {
                    self.crank_index += 1;
                }
                if self.crank.synced && self.crank.missing_marker_revs == 0 {
                    self.segments.tooth(
                        self.crank_index,
                        c[i],
                        step_rad,
                        self.spec.speed.crank_teeth,
                        self.spec.speed.crank_positions,
                    );
                } else {
                    self.segments.lose_sync();
                }
                self.pump.other_edges_since += 1;
                i += 1;
            } else {
                let t = p[j];
                if self.pump.edge(t) && self.crank.synced {
                    self.segments.cycle_reference();
                    // Crank angle at the pump's extra notch, from the tooth index since the
                    // gap and the last tooth period.
                    if let (Some(last), Some(per)) = (self.crank.last(), self.crank.last_period())
                        && per > 0
                    {
                        let frac = (t.saturating_sub(last)) as f64 / per as f64;
                        let ang = (self.crank_index as f64 + frac) * step_rad;
                        let expected = self.spec.speed.pump_extra_crank_rad;
                        let mut dev = (ang - expected) % (2.0 * PI);
                        if dev > PI {
                            dev -= 2.0 * PI;
                        } else if dev < -PI {
                            dev += 2.0 * PI;
                        }
                        if dev.abs() > self.spec.diag.pump_ref_tol_rad {
                            self.pump_ref_bad_revs += 1;
                        } else {
                            self.pump_ref_bad_revs = 0;
                        }
                        self.pump_ref_bad = self.pump_ref_bad_revs >= 2;
                    }
                }
                self.crank.other_edges_since += 1;
                j += 1;
            }
        }
        // A crank code, or crank edges missing while the pump's arrive (the condition of
        // 637.08, before it matures), switches to the pump wheel.
        let crank_failed = self.any_active(637, &[8, 2, 10])
            || (self.crank.other_edges_since >= 2 && self.pump.valid());
        let pump_failed = self.any_active(636, &[8, 2, 10]) || !self.pump.valid();
        // Maximum angular gap between consecutive edges on each wheel (with 1.5x margin
        // for deceleration across the gap before capping elapsed-time speed).
        let crank_missing = self
            .spec
            .speed
            .crank_positions
            .saturating_sub(self.spec.speed.crank_teeth);
        let crank_gap = 1.5 * (crank_missing + 1) as f64 * step_rad;
        let pump_notches = self.spec.speed.pump_edges.saturating_sub(1).max(1) as f64;
        let pump_gap = 1.5 * (2.0 * PI / pump_notches);
        self.source = if !crank_failed {
            SpeedSource::Crank
        } else if !pump_failed {
            SpeedSource::Pump
        } else {
            SpeedSource::None
        };
        self.speed_valid = match self.source {
            SpeedSource::Crank => self.crank.valid(),
            SpeedSource::Pump => self.pump.valid(),
            SpeedSource::None => true,
        };
        self.omega = match self.source {
            SpeedSource::Crank => self.crank.speed(now_us, crank_gap),
            // The pump wheel turns at half crank speed: one pump revolution is 720° crank.
            SpeedSource::Pump => 2.0 * self.pump.speed(now_us, pump_gap),
            SpeedSource::None => 0.0,
        };
    }

    fn update_state(&mut self, dt: f64) {
        let s = &self.spec.state;
        let before = self.state;
        self.state = match self.state {
            EngineState::Stopped if self.omega > s.cranking_rad_per_s => EngineState::Cranking,
            EngineState::Cranking if self.omega >= s.running_rad_per_s => EngineState::Running,
            EngineState::Cranking if self.omega < s.cranking_rad_per_s => EngineState::Stopped,
            EngineState::Running if self.omega < s.stopped_rad_per_s => EngineState::Stopped,
            x => x,
        };
        match self.state {
            EngineState::Running => self.t_run_s += dt,
            EngineState::Stopped => {
                self.t_run_s = 0.0;
                self.stopped_s += dt;
            }
            EngineState::Cranking => {}
        }
        if self.state != EngineState::Stopped {
            self.stopped_s = 0.0;
        }
        if self.state != before {
            self.events.push(EcuEvent::State(self.state));
        }
    }

    fn spn_pin_fault_inhibit(&self, spn: u32) -> bool {
        if self.error_spns.contains(&spn) {
            return true;
        }
        self.dtcs.iter().zip(&self.status).any(|(def, st)| {
            def.spn == spn
                && matches!(def.cond, Cond::PinHigh(..) | Cond::PinLow(..))
                && (st.state == DtcState::Active
                    || st.state == DtcState::Pending
                    || (st.cond && !st.suppressed)
                    || st.forced)
        })
    }

    fn is_status_cond(cond: Cond) -> bool {
        matches!(
            cond,
            Cond::Derating | Cond::SpeedDerate | Cond::ShutdownWarning | Cond::Shutdown
        )
    }

    fn cond_of(&self, i: usize, prev: bool) -> bool {
        let d = &self.spec.diag;
        let inp = &self.inputs;
        let ch = &self.ch;
        let hyst = |on: bool, off: bool| if prev { !off } else { on };
        match self.dtcs[i].cond {
            Cond::PinHigh(c, lim) => inp[c].check_v > lim,
            Cond::PinLow(c, lim) => inp[c].check_v < lim,
            Cond::Above(c, thr, h) => {
                // Level codes need a valid channel and are inhibited while an OOR pin
                // condition on the same SPN is true, pending or active.
                let spn = self.spec.inputs[c].spn;
                if self.spn_pin_fault_inhibit(spn) {
                    return false;
                }
                let v = inp[c].filtered;
                hyst(v >= thr, v < thr - h)
            }
            Cond::OilLow(t) => {
                if self.spn_pin_fault_inhibit(100) {
                    return false;
                }
                let thr = interp(&d.oil_tables[t], self.omega);
                let v = inp[ch.oil_p].filtered;
                hyst(v < thr, v >= thr + d.hysteresis.1)
            }
            Cond::OilStopped => {
                !self.spn_pin_fault_inhibit(100)
                    && self.state == EngineState::Stopped
                    && self.stopped_s >= d.stopped_check_s
                    && inp[ch.oil_p].filtered > d.oil_stopped_pa
            }
            Cond::RailMismatch => {
                !self.spn_pin_fault_inhibit(157)
                    && (inp[ch.rail_p].filtered - self.rail_set_pa).abs() > d.rail_mismatch.0
            }
            Cond::Bap => {
                let b = inp[ch.bap].filtered;
                let out = b < d.bap_range_pa.0 || b > d.bap_range_pa.1;
                let diff = self.state == EngineState::Stopped
                    && self.stopped_s >= d.stopped_check_s
                    && !self.error_spns.contains(&102)
                    && (b - inp[ch.map].filtered).abs() > d.bap_map_pa;
                out || diff
            }
            Cond::MapModel => (inp[ch.map].filtered - self.map_model_pa).abs() > d.map_model.0,
            Cond::Water => {
                !self.spn_pin_fault_inhibit(97)
                    && inp[ch.wif].check_v >= d.ratiometric_v.0
                    && inp[ch.wif].check_v < d.wif.0
            }
            Cond::SupplyHigh(c) => inp[c].value > d.supply_v.1,
            Cond::SupplyLow(c) => inp[c].value < d.supply_v.0,
            Cond::BatteryLow => inp[ch.vbat].value < d.battery_low.0,
            Cond::Overspeed(thr) => {
                hyst(self.omega >= thr, self.omega < thr * (1.0 - d.hysteresis.2))
            }
            Cond::CrankMissing => self.crank.other_edges_since >= 2,
            Cond::CrankExtra => self.crank.extra_edges,
            Cond::CrankGap => self.crank.missing_marker_revs >= 2,
            Cond::PumpMissing => self.pump.other_edges_since >= 2 * self.spec.speed.crank_teeth,
            Cond::PumpExtra => self.pump.extra_edges,
            Cond::PumpGap => self.pump.missing_marker_revs >= 2,
            Cond::PumpRef => self.pump_ref_bad,
            Cond::Derating => self.derate > 0.0 && !self.shutdown,
            Cond::SpeedDerate => self.speed_limited,
            Cond::ShutdownWarning => self.shutdown_warning(),
            Cond::Shutdown => self.shutdown,
            Cond::Never => false,
        }
    }

    fn shutdown_warning(&self) -> bool {
        !self.shutdown
            && self.spec.diag.protection == Protection::DerateShutdown
            && [(110, 0), (105, 0), (100, 1), (174, 0)]
                .iter()
                .any(|&(s, f)| self.active(s, f))
    }

    fn step_dtc(&mut self, i: usize, enable: bool, k: u64, step_s: f64) {
        let def = self.dtcs[i];
        let prev = self.status[i].cond;
        let cond = self.cond_of(i, prev);
        self.status[i].cond = cond;
        let sm = libm::round(def.mature_s / step_s) as u32;
        let sh = libm::round(def.heal_s / step_s) as u32;
        if let Some(change) = step(&mut self.status[i], cond, enable, sm, sh, k) {
            if change == DtcChange::Active
                && is_error_fmi(def.fmi)
                && !self.error_spns.contains(&def.spn)
            {
                self.error_spns.push(def.spn);
            }
            self.events.push(EcuEvent::Dtc {
                spn: def.spn,
                fmi: def.fmi,
                change,
                oc: self.status[i].oc,
            });
            if def.spn == 1109 && change == DtcChange::Active {
                self.events.push(EcuEvent::ShutdownWarning);
            }
        }
    }

    fn diagnostics(&mut self, k: u64, step_s: f64) {
        let d = &self.spec.diag;
        let run = self.state == EngineState::Running;
        let run3 = run && self.t_run_s >= d.run_enable_s;
        let stopped = self.state == EngineState::Stopped;
        let steady_lim = d.map_model.2;
        let (w0, q0) = self.steady_prev;
        let steady_ok = w0 > 0.0
            && ((self.omega - w0) / w0).abs() / step_s < steady_lim
            && (q0 <= 0.0 || ((self.q_cmd - q0) / q0).abs() / step_s < steady_lim);
        // MAP model at the measured speed and the current fuel fraction (Q27).
        self.map_model_pa = self.map_model(
            self.omega,
            if self.q_fl > 0.0 {
                self.q_cmd / self.q_fl
            } else {
                0.0
            },
        );
        // Pass 1: sensor, rationality, speed and protection codes (updating error_spns
        // inline on activation so level codes on the same SPN cannot co-activate).
        for i in 0..self.dtcs.len() {
            let def = self.dtcs[i];
            if Self::is_status_cond(def.cond) {
                continue;
            }
            let base_enable = match def.enable {
                Enable::Key => true,
                Enable::Run => run,
                Enable::Run3Min => run3,
                Enable::Stopped => stopped,
            };
            let enable = if matches!(def.cond, Cond::MapModel) {
                base_enable && steady_ok
            } else {
                base_enable
            };
            self.step_dtc(i, enable, k, step_s);
        }
        self.steady_prev = (self.omega, self.q_cmd);
        // Rebuild error SPNs (Section 5.8) so healed error-FMI codes are cleared.
        self.rebuild_error_spns();
        // Reactions (Section 5.6).
        let d = &self.spec.diag;
        let dr = d.derates;
        let mut target: f64 = 0.0;
        if d.protection != Protection::None {
            for (spn, fmi, x) in [
                (110, 16, dr.coolant.0),
                (110, 0, dr.coolant.1),
                (105, 16, dr.mat.0),
                (105, 0, dr.mat.1),
                (174, 0, dr.fuel),
                (100, 18, dr.oil.0),
                (100, 1, dr.oil.1),
                (157, 3, dr.rail),
                (157, 4, dr.rail),
                (97, 16, dr.wif),
                (637, 8, dr.crank),
                (637, 2, dr.crank),
                (637, 10, dr.crank),
            ] {
                if self.active(spn, fmi) {
                    target = target.max(x);
                }
            }
        }
        if target != self.derate_target {
            self.events.push(EcuEvent::Derate(target));
        }
        self.derate_target = target;
        let r = d.derate_rate_per_s * step_s;
        self.derate = if self.derate < target {
            (self.derate + r).min(target)
        } else {
            (self.derate - r).max(target)
        };
        self.speed_limited = self.active(1136, 0);
        if self.shutdown_warning() {
            self.shutdown_timer_s += step_s;
            if self.shutdown_timer_s >= d.shutdown_lead_s - 1e-9 {
                self.shutdown = true;
                self.events.push(EcuEvent::Shutdown);
            }
        } else if !self.shutdown {
            self.shutdown_timer_s = 0.0;
        }
        // Only latch overspeed_cut while an overspeed code is active AND its overspeed
        // condition still holds (or is forced); once speed drops below high idle, a
        // healing 190.16/.00 must not re-latch fuel cuts during its heal timer.
        let overspeed_latched = [(190u32, 16u8), (190, 0)].iter().any(|&(spn, fmi)| {
            self.dtcs.iter().zip(&self.status).any(|(def, st)| {
                def.spn == spn
                    && def.fmi == fmi
                    && st.state == DtcState::Active
                    && ((st.cond && !st.suppressed) || st.forced)
            })
        });
        if overspeed_latched {
            self.overspeed_cut = true;
        }
        // Pass 2: status codes (1569.31, 189.00, 1109.31, 1110.31) reflect this step's
        // reactions immediately without a one-step lag.
        for i in 0..self.dtcs.len() {
            if Self::is_status_cond(self.dtcs[i].cond) {
                self.step_dtc(i, true, k, step_s);
            }
        }
        self.publish_lists();
    }

    fn map_model(&self, omega: f64, frac: f64) -> f64 {
        let (ws, fs, rows) = &self.spec.est.map_model;
        if ws.is_empty() || fs.is_empty() || rows.len() < ws.len() {
            return 0.0;
        }
        let idx = |v: &[f64], x: f64| -> (usize, f64) {
            if !x.is_finite() || x <= v[0] {
                return (0, 0.0);
            }
            for i in 0..v.len() - 1 {
                if x <= v[i + 1] {
                    let dx = v[i + 1] - v[i];
                    return if dx > 0.0 {
                        (i, (x - v[i]) / dx)
                    } else {
                        (i, 0.0)
                    };
                }
            }
            (v.len().saturating_sub(2), 1.0)
        };
        if ws.len() == 1 || fs.len() == 1 {
            return rows[0].first().copied().unwrap_or(0.0);
        }
        let (i, a) = idx(ws, omega);
        let (j, b) = idx(fs, frac);
        let f = |ri: usize, cj: usize| rows.get(ri).and_then(|r| r.get(cj)).copied().unwrap_or(0.0);
        (1.0 - a) * ((1.0 - b) * f(i, j) + b * f(i, j + 1))
            + a * ((1.0 - b) * f(i + 1, j) + b * f(i + 1, j + 1))
    }

    fn publish_lists(&mut self) {
        let p = &mut self.published;
        p.active.clear();
        p.previous.clear();
        let mut lamps = Lamps::default();
        for (def, st) in self.dtcs.iter().zip(&self.status) {
            let dtc = Dtc {
                spn: def.spn,
                fmi: def.fmi,
                oc: st.oc,
                since_tick: st.since_tick,
            };
            match st.state {
                DtcState::Active => {
                    p.active.push(dtc);
                    match def.alarm {
                        Alarm::Warning => lamps.awl = 1,
                        Alarm::Stop => lamps.rsl = 1,
                    }
                }
                DtcState::PreviouslyActive => p.previous.push(dtc),
                _ => {}
            }
        }
        let key = |d: &Dtc| (d.since_tick, d.spn, d.fmi);
        p.active.sort_unstable_by_key(key);
        p.previous.sort_unstable_by_key(key);
        p.lamps = lamps;
        if lamps != self.lamps {
            self.events.push(EcuEvent::Lamps(lamps));
            self.lamps = lamps;
        }
    }

    fn substitute(&mut self) {
        let d = self.spec.diag.defaults;
        let ch = self.ch;
        for s in &mut self.inputs {
            s.used = s.filtered;
            s.status = Status::Valid;
        }
        let sub = |me: &mut Self, c: usize, v: f64| {
            me.inputs[c].used = v;
            me.inputs[c].status = Status::Substituted;
        };
        if self.any_active(110, &[3, 4]) {
            sub(self, ch.ect, d.coolant_k);
        }
        if self.any_active(105, &[3, 4]) {
            sub(self, ch.mat, d.mat_k);
        }
        if self.any_active(174, &[3, 4]) {
            sub(self, ch.fuel_t, d.fuel_k);
        }
        if self.active(108, 2) {
            let v = if self.error_spns.contains(&102) {
                d.bap_pa
            } else {
                self.inputs[ch.map].filtered
            };
            sub(self, ch.bap, v);
        }
        if self.active(102, 2) {
            let v = self.map_model_pa;
            sub(self, ch.map, v);
        }
        if self.any_active(91, &[3, 4]) {
            sub(self, ch.thr, 0.0);
        }
        if self.any_active(157, &[3, 4]) {
            sub(self, ch.rail_p, d.rail_pa);
        }
        for (i, c) in self.spec.inputs.iter().enumerate() {
            if self.inputs[i].status == Status::Valid && self.error_spns.contains(&c.spn) {
                self.inputs[i].status = Status::Error;
            }
        }
    }

    fn control(&mut self, mode: GovernorMode) -> f64 {
        let ch = self.ch;
        let c = &self.spec.control;
        let thr = self.inputs[ch.thr].used;
        let w_lim = self
            .spec
            .diag
            .speed_limit_rad_per_s
            .clamp(c.omega_low_idle, c.omega_high_idle);
        let mut n_set = c.omega_low_idle + thr * (c.omega_high_idle - c.omega_low_idle);
        if self.speed_limited {
            n_set = n_set.min(w_lim);
        }
        let demand = match mode {
            GovernorMode::AllSpeed => Demand::Speed(n_set),
            GovernorMode::Pedal => {
                if self.speed_limited && self.omega > w_lim {
                    Demand::Pedal(0.0)
                } else {
                    Demand::Pedal(thr)
                }
            }
        };
        self.n_set = match mode {
            GovernorMode::AllSpeed => n_set.clamp(c.omega_low_idle, c.omega_high_idle),
            GovernorMode::Pedal => {
                if self.speed_limited {
                    w_lim
                } else {
                    c.omega_high_idle
                }
            }
        };
        if self.overspeed_cut && self.omega < c.omega_high_idle {
            self.overspeed_cut = false;
        }
        if !self.speed_valid {
            // No speed yet: hold the command (the start's fuel for a run from a steady
            // state, none from standstill).
            return self.q_cmd;
        }
        let cut = self.shutdown || self.overspeed_cut || self.source == SpeedSource::None;
        let q = if cut {
            self.ctrl.track_integral(0.0);
            self.ctrl.demand = 0.0;
            self.ctrl.limit = Limit::Zero;
            0.0
        } else {
            let p_im = self.inputs[ch.map].used;
            let t_im = self.inputs[ch.mat].used;
            self.ctrl
                .update_limited(self.omega, p_im, t_im, demand, 1.0 - self.derate)
        };
        self.q_fl = self.ctrl.full_load_fuel(self.omega);
        self.q_cmd = q;
        // Rail set point (Q16), 200 MPa after a rail sensor fault.
        let r = &self.spec.rail;
        let dn = r.n_hi_rad_per_s - r.n_lo_rad_per_s;
        let x = if dn > 0.0 {
            ((self.omega - r.n_lo_rad_per_s) / dn).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let y = if self.q_fl > 0.0 {
            (q / self.q_fl).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.rail_set_pa = if self.any_active(157, &[3, 4]) {
            self.spec.diag.defaults.rail_pa
        } else {
            r.p_lo_pa + (r.p_hi_pa - r.p_lo_pa) * x * y
        };
        q
    }

    fn torque_pct(&self, q: f64) -> f64 {
        let e = &self.spec.est;
        if self.q_fl <= 0.0 || e.t_ref_n_m <= 0.0 {
            return 0.0;
        }
        let t = (q / self.q_fl)
            * (interp(&e.t_full_load, self.omega) + interp(&e.t_friction, self.omega));
        t / e.t_ref_n_m
    }

    fn publish(&mut self, q: f64) {
        let ch = self.ch;
        let e = &self.spec.est;
        let c = &self.spec.control;
        let st = |me: &Self, spn: u32| {
            if me.error_spns.contains(&spn) {
                Status::Error
            } else {
                Status::Valid
            }
        };
        let val = |v: f64, s: Status| Published {
            value: v,
            status: s,
        };
        let mode = match self.ctrl.limit {
            Limit::Zero
                if self.overspeed_cut
                    || self.omega > c.omega_high_idle
                    || (self.speed_limited && self.omega > self.n_set) =>
            {
                9.0
            }
            Limit::FullLoad | Limit::Smoke => 8.0,
            _ if self.derate > 0.0 && q >= self.q_fl * (1.0 - self.derate) - 1e-15 && q > 0.0 => {
                8.0
            }
            // Low idle governor: the throttle at zero within the potentiometer's quantisation
            // (J9).
            _ if mode_low_idle(self.inputs[ch.thr].used) => 0.0,
            _ => 1.0,
        };
        let friction = if e.t_ref_n_m > 0.0 {
            interp(&e.t_friction, self.omega) / e.t_ref_n_m
        } else {
            0.0
        };
        // Fuel density corrected with the measured fuel temperature (Q32); the reference
        // density at the reference temperature when the coefficient is zero.
        let rho_fuel = e.rho_fuel_kg_per_m3
            / (1.0 + e.rho_fuel_beta_per_k * (self.inputs[ch.fuel_t].used - e.rho_fuel_t_ref_k))
                .max(0.1);
        let fuel_rate = if rho_fuel > 0.0 {
            q * c.n_cyl * self.omega / (4.0 * PI) / rho_fuel
        } else {
            0.0
        };
        self.fuel_m3 += fuel_rate * self.spec.tick_s;
        // Engine configuration (J18): point 1 at low idle, point 2 at the highest speed of
        // the full-load curve, three points equally spaced between them, each with the
        // full-load torque as a fraction of the reference torque.
        let w1 = c.omega_low_idle;
        let w2 = e.t_full_load.last().map_or(w1, |x| x.0);
        let ec1 = |k: f64| {
            let w = w1 + (w2 - w1) * k;
            (w, interp(&e.t_full_load, w) / e.t_ref_n_m)
        };
        let ec1 = [ec1(0.0), ec1(1.0), ec1(0.25), ec1(0.5), ec1(0.75)];
        let i = &self.inputs;
        let boost = i[ch.map].filtered - i[ch.bap].used;
        let boost_status = if self.error_spns.contains(&102) || self.error_spns.contains(&108) {
            Status::Error
        } else {
            Status::Valid
        };
        let values = [
            val(self.omega, Status::Valid),
            val(mode, Status::Valid),
            val(self.torque_pct(self.ctrl.demand), Status::Valid),
            val(self.torque_pct(q), Status::Valid),
            val(i[ch.thr].filtered, st(self, 91)),
            val(
                if self.q_fl > 0.0 { q / self.q_fl } else { 0.0 },
                Status::Valid,
            ),
            val(friction, Status::Valid),
            val(self.n_set, Status::Valid),
            val(i[ch.ect].filtered, st(self, 110)),
            val(i[ch.fuel_t].filtered, st(self, 174)),
            val(0.0, Status::NotAvailable),
            val(0.0, Status::NotAvailable),
            val(i[ch.oil_p].filtered, st(self, 100)),
            val(boost, boost_status),
            val(i[ch.mat].filtered, st(self, 105)),
            val(i[ch.bap].filtered, st(self, 108)),
            val(i[ch.rail_p].filtered, st(self, 157)),
            val(fuel_rate, Status::Valid),
            val(i[ch.vbat].filtered, st(self, 168)),
            val(self.hours_s, Status::Valid),
            val(self.revolutions, Status::Valid),
            val(c.omega_low_idle, Status::Valid),
            val(c.omega_high_idle, Status::Valid),
            val(e.t_ref_n_m, Status::Valid),
            val(ec1[0].1, Status::Valid),
            val(ec1[1].0, Status::Valid),
            val(ec1[1].1, Status::Valid),
            val(ec1[2].0, Status::Valid),
            val(ec1[2].1, Status::Valid),
            val(ec1[3].0, Status::Valid),
            val(ec1[3].1, Status::Valid),
            val(ec1[4].0, Status::Valid),
            val(ec1[4].1, Status::Valid),
            val(self.fuel_m3, Status::Valid),
        ];
        self.published.q.copy_from_slice(&values);
    }

    /// Names, units and integer flags of the measured-log columns [`Self::measured_row`]
    /// writes (Section 6.2), after `tick` and `t_s`.
    #[must_use]
    pub fn measured_columns(&self) -> Vec<(String, &'static str, bool)> {
        let mut v = Vec::new();
        for c in &self.spec.inputs {
            let unit = match c.kind {
                InputKind::Thermistor { .. } => "K",
                InputKind::Ratiometric { .. } => "Pa",
                InputKind::Potentiometer { .. } => "1",
                InputKind::Level | InputKind::Divider { .. } => "V",
            };
            v.push((format!("{}.counts", c.id), "count", true));
            v.push((format!("{}.v", c.id), "V", false));
            v.push((format!("{}.value", c.id), unit, false));
            v.push((format!("{}.used", c.id), unit, false));
            v.push((format!("{}.status", c.id), "1", true));
        }
        for (n, u, int) in [
            ("ecu.speed_rad_per_s", "rad/s", false),
            ("ecu.speed_source", "1", true),
            ("ecu.state", "1", true),
            ("ecu.t_run_s", "s", false),
            ("ecu.n_set_rad_per_s", "rad/s", false),
            ("ecu.q_cmd_kg", "kg", false),
            ("ecu.limit", "1", true),
            ("ecu.derate", "1", false),
            ("ecu.derate_target", "1", false),
            ("ecu.shutdown_timer_s", "s", false),
            ("ecu.lamp_awl", "1", true),
            ("ecu.lamp_rsl", "1", true),
            ("ecu.rail_set_pa", "Pa", false),
        ] {
            v.push((n.to_string(), u, int));
        }
        for c in self.spec.speed.firing_order {
            v.push((format!("seg.cyl{c}_dev"), "1", false));
        }
        v.push(("seg.ready".to_string(), "1", true));
        for d in &self.dtcs {
            v.push((format!("dtc.{}_{}.state", d.spn, d.fmi), "1", true));
            v.push((format!("dtc.{}_{}.oc", d.spn, d.fmi), "count", true));
        }
        v
    }

    /// The measured-log row of the last tick in [`Self::measured_columns`] order (integer
    /// columns as exact doubles), appended to `out`.
    pub fn measured_row(&self, out: &mut Vec<f64>) {
        for s in &self.inputs {
            out.extend_from_slice(&[
                f64::from(s.count),
                s.volts,
                s.value,
                s.used,
                f64::from(s.status as u8),
            ]);
        }
        let limit = match self.ctrl.limit {
            Limit::Demand => 0.0,
            Limit::FullLoad => 1.0,
            Limit::Smoke => 2.0,
            Limit::Zero => 3.0,
        };
        out.extend_from_slice(&[
            self.omega,
            self.source as u8 as f64,
            self.state as u8 as f64,
            self.t_run_s,
            self.n_set,
            self.q_cmd,
            limit,
            self.derate,
            self.derate_target,
            self.shutdown_timer_s,
            f64::from(self.lamps.awl),
            f64::from(self.lamps.rsl),
            self.rail_set_pa,
        ]);
        let (dev, ready) = self.segments.deviations();
        out.extend_from_slice(&dev);
        out.push(f64::from(u8::from(ready)));
        for st in &self.status {
            out.extend_from_slice(&[st.state as u8 as f64, f64::from(st.oc)]);
        }
    }
}
