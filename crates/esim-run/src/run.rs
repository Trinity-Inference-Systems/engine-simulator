//! The composed tick loop (sensors design, Section 3.2) and its outputs.
//!
//! The bench steps the plant; after each step the [`Composed`] hook runs steps 2–8 of the
//! tick at `t_k`: faults due, sensors, truth row, bus receive (scripted, journal or live),
//! controller tasks, J1939 node, bus model, measured row and events. The command it returns
//! acts on the plant from the next tick.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::fs::File;
use std::io::Write as _;
use std::path::{Path, PathBuf};

use esim_bench::{ControlHook, Setpoints, TickTruth};
use esim_bus::{Lateness, LiveBus};
use esim_cycle::CaEngine;
use esim_ecu::{DiagService, Ecu, EcuEvent, EcuSpec, GovernorMode, Limit, Status};
use esim_engine::{PlantHook, Simulation};
use esim_j1939::{
    BusModel, CanFrame, DtcEntry, GroupFault, Lamps, Node, NodeConfig, NodeOutput, PgRecord,
    Published, Service, TimedFrame, ValueStatus, candump_line, parse_candump_line,
};
use esim_log::{ColKind, Column, ParquetLog, Value};
use esim_plant::ThermalWear;
use esim_sensor::{
    EcuInputs, Scenario as Scn, SensorBank, SensorFault, SensorSpec, Transfer, TruthView,
};
use sha2::{Digest, Sha256};

use crate::error::RunError;

/// Logical interface name of every capture (Section 9.3).
pub const IFACE: &str = "esim0";

/// A plant fault hook (faults design, Section 3.1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlantFault {
    /// An air-path hook: a restriction's area factor, a cooler's fouling resistance, a
    /// compressor's or turbine's efficiency factor.
    Air(PlantHook),
    /// Injector flow factor `k_inj` on the fuel command (dimensionless).
    InjectorFlow,
    /// Coolant pump flow factor `k_pump` (dimensionless).
    PumpFlow,
    /// Thermostat calibration shift (K).
    ThermostatOffset,
    /// Thermostat stuck at a lift in [0, 1].
    ThermostatStuck,
    /// Oil viscosity factor `k_visc` (dimensionless): friction, turbocharger bearings and
    /// the oil pressure stand-in.
    OilViscosity,
    /// Fuel factor of one cylinder (0-based) at the crank-angle level (dimensionless): 0 is
    /// a misfire, other values an injector flow drift.
    CylinderFuel(usize),
    /// Leak area from one cylinder (0-based) to the crankcase at the crank-angle level
    /// (m^2): compression loss.
    CylinderLeak(usize),
}

/// A controller-layer hook on one diagnostic code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DtcHook {
    /// The code is set whatever the condition (a spurious code).
    Force,
    /// The diagnostic never sees its condition (a missed detection).
    Suppress,
}

/// A fault of the scenario, resolved.
#[derive(Clone, Debug)]
pub enum FaultAction {
    /// A plant hook and the magnitude it takes when the fault is fully on.
    Plant(PlantFault, f64),
    /// A sensor-chain hook on a target.
    Sensor(String, SensorFault),
    /// A datalink hook on a periodic group.
    Group(u32, GroupFault),
    /// A competing Address Claimed with this NAME, sent once at the fault's start.
    CompetingClaim(u64),
    /// The engine's node bus-off.
    BusOff,
    /// A controller hook on code `spn.fmi`.
    Dtc(u32, u8, DtcHook),
    /// A unit injector (0-based) whose solenoid response time is this factor times the
    /// nominal (engine 2).
    InjectorResponse(usize, f64),
    /// A J1587 code forced or suppressed (engines 2 and 3): SID (true) or PID, its number,
    /// FMI and hook.
    J1587Code(bool, u8, u8, DtcHook),
    /// A J1587 datalink fault on a periodic PID (engines 2 and 3).
    J1587(u16, esim_j1587::PidFault),
    /// The engine's J1587 node bus-off (engines 2 and 3).
    J1587BusOff,
}

/// A scheduled fault.
#[derive(Clone, Debug)]
pub struct ScheduledFault {
    /// What it does.
    pub action: FaultAction,
    /// Tick on.
    pub on: u64,
    /// Tick off (exclusive), `u64::MAX` for never.
    pub off: u64,
    /// Ramp length (ticks) from the sound value to the magnitude; 0 for a step.
    pub ramp: u64,
    /// Truth-log flag column name.
    pub name: String,
    /// Layer, target and hook, for the event log.
    pub label: (String, String, String),
    /// Catalogue id, for the event log.
    pub id: String,
}

impl ScheduledFault {
    /// Whether the fault is on at tick `k`, and while it ramps the fraction in (0, 1] of
    /// its magnitude reached at `k`.
    pub(crate) fn at(&self, k: u64) -> (bool, Option<f64>) {
        let on = k >= self.on && k < self.off;
        let r = (on && self.ramp > 0 && k - self.on < self.ramp)
            .then(|| (k - self.on + 1) as f64 / self.ramp as f64);
        (on, r)
    }
}

/// The sensor fault at ramp fraction `r` of its magnitude, for the hooks with a numeric
/// magnitude whose sound value is zero (offsets, resistances, noise) or one (gains);
/// `None` for the others.
#[must_use]
pub fn sensor_ramped(f: &SensorFault, r: f64) -> Option<SensorFault> {
    Some(match *f {
        SensorFault::LocationOffset(d) => SensorFault::LocationOffset(r * d),
        SensorFault::Bias(b) => SensorFault::Bias(r * b),
        SensorFault::Gain(g) => SensorFault::Gain(1.0 + r * (g - 1.0)),
        SensorFault::Noise(s) => SensorFault::Noise(r * s),
        SensorFault::SeriesResistance(x) => SensorFault::SeriesResistance(r * x),
        SensorFault::SupplyOffset(v) => SensorFault::SupplyOffset(r * v),
        SensorFault::AdcGain(g) => SensorFault::AdcGain(1.0 + r * (g - 1.0)),
        SensorFault::AdcOffset(o) => SensorFault::AdcOffset(r * o),
        _ => return None,
    })
}

/// The numeric magnitude of a sensor fault for the event log: the value of a hook that has
/// one (offsets, bias, gains, drift, resistance, noise, ADC gain and offset, wheel rate
/// and timing), `None` for the faults without one (stuck, open, short, transfer,
/// intermittent and the other dwell- or state-shaped hooks).
fn sensor_magnitude(f: &SensorFault) -> Option<f64> {
    Some(match *f {
        SensorFault::LocationStuck(v) => v,
        SensorFault::LocationOffset(v) => v,
        SensorFault::Bias(v) => v,
        SensorFault::Gain(v) => v,
        SensorFault::Drift(v) => v,
        SensorFault::Slow(v) => v,
        SensorFault::Noise(v) => v,
        SensorFault::SeriesResistance(v) => v,
        SensorFault::Leakage(v) => v,
        SensorFault::SupplyOffset(v) => v,
        SensorFault::AdcGain(v) => v,
        SensorFault::AdcOffset(v) => v,
        SensorFault::ExtraEdges(v) => v,
        SensorFault::TimingOffset(v) => v,
        _ => return None,
    })
}

/// The magnitude a fault action carries into the event log: a plant hook's value, a sensor
/// hook's numeric magnitude or a datalink drop's probability; `None` for the actions
/// without one.
pub(crate) fn fault_magnitude(action: &FaultAction) -> Option<f64> {
    match action {
        FaultAction::Plant(_, v) | FaultAction::InjectorResponse(_, v) => Some(*v),
        FaultAction::Sensor(_, sf) => sensor_magnitude(sf),
        FaultAction::Group(_, GroupFault::Drop(p))
        | FaultAction::J1587(_, esim_j1587::PidFault::Drop(p)) => Some(*p),
        _ => None,
    }
}

/// The plant's fault hooks outside the air path as last written: the thermal network's
/// hooks and the oil viscosity factor.
#[derive(Clone, Debug)]
pub(crate) struct PlantHooks {
    /// The thermal network's hooks.
    pub(crate) thermal_wear: ThermalWear,
}

impl PlantHooks {
    /// Every hook at its sound value.
    pub(crate) fn new() -> Self {
        Self {
            thermal_wear: ThermalWear::default(),
        }
    }

    /// The current value of a plant hook (`NaN` for a thermostat that is not stuck).
    pub(crate) fn value(&self, pf: PlantFault, sim: &Simulation) -> f64 {
        match pf {
            PlantFault::Air(h) => sim.air().plant_hook_value(h),
            PlantFault::InjectorFlow => sim.air().held().cylinder_wear.k_inj,
            PlantFault::PumpFlow => self.thermal_wear.k_pump,
            PlantFault::ThermostatOffset => self.thermal_wear.d_t_open_k,
            PlantFault::ThermostatStuck => self.thermal_wear.stuck_lift.unwrap_or(f64::NAN),
            PlantFault::OilViscosity => sim.air().held().oil_viscosity_ratio,
            PlantFault::CylinderFuel(_) | PlantFault::CylinderLeak(_) => f64::NAN,
        }
    }

    /// Writes a plant hook.
    pub(crate) fn set(&mut self, pf: PlantFault, v: f64, sim: &mut Simulation) {
        match pf {
            PlantFault::Air(h) => sim.air_mut().set_plant_hook(h, v),
            PlantFault::InjectorFlow => sim.held_mut().cylinder_wear.k_inj = v,
            PlantFault::PumpFlow => self.thermal_wear.k_pump = v.max(0.0),
            PlantFault::ThermostatOffset => self.thermal_wear.d_t_open_k = v,
            PlantFault::ThermostatStuck => {
                self.thermal_wear.stuck_lift = (!v.is_nan()).then_some(v);
            }
            PlantFault::OilViscosity => {
                let held = sim.held_mut();
                held.friction_wear.k_visc = v;
                held.oil_viscosity_ratio = v;
            }
            PlantFault::CylinderFuel(_) | PlantFault::CylinderLeak(_) => {}
        }
        if matches!(
            pf,
            PlantFault::PumpFlow | PlantFault::ThermostatOffset | PlantFault::ThermostatStuck
        ) {
            sim.set_thermal_wear(&self.thermal_wear);
        }
    }
}

/// Plant faults of `faults` due at tick `k`, written before the plant step: onset, ramp and
/// end (the value at onset is restored). `state` and `onset` hold each fault's state and
/// value at onset; the indices of the faults that switched are pushed to `changed`.
pub(crate) fn apply_plant_faults(
    faults: &[ScheduledFault],
    state: &mut [bool],
    onset: &mut [f64],
    hooks: &mut PlantHooks,
    k: u64,
    sim: &mut Simulation,
    changed: &mut Vec<usize>,
) {
    for (i, f) in faults.iter().enumerate() {
        let FaultAction::Plant(pf, target) = f.action else {
            continue;
        };
        if matches!(
            pf,
            PlantFault::CylinderFuel(_) | PlantFault::CylinderLeak(_)
        ) {
            continue;
        }
        let (want, ramp) = f.at(k);
        let switched = want != state[i];
        if !switched && ramp.is_none() {
            continue;
        }
        if switched && want {
            // Preserve the true un-faulted baseline if an overlapping fault already modified `pf`.
            onset[i] = faults
                .iter()
                .enumerate()
                .find_map(|(j, other)| {
                    (j != i
                        && state[j]
                        && matches!(other.action, FaultAction::Plant(opf, _) if opf == pf))
                    .then_some(onset[j])
                })
                .unwrap_or_else(|| hooks.value(pf, sim));
        }
        let v0 = onset[i];
        if switched {
            state[i] = want;
            changed.push(i);
        }
        if want {
            let v = match ramp {
                Some(r) => v0 + r * (target - v0),
                None => target,
            };
            hooks.set(pf, v, sim);
        } else {
            // If another fault on the same hook is still active, leave its value rather than
            // clobbering it with `v0`; otherwise restore the original baseline.
            let still_active = faults.iter().enumerate().rev().find_map(|(j, other)| {
                if j != i
                    && state[j]
                    && let FaultAction::Plant(opf, otarget) = other.action
                    && opf == pf
                {
                    let (_, oramp) = other.at(k);
                    let ov0 = onset[j];
                    Some(match oramp {
                        Some(r) => ov0 + r * (otarget - ov0),
                        None => otarget,
                    })
                } else {
                    None
                }
            });
            hooks.set(pf, still_active.unwrap_or(v0), sim);
        }
    }
}

/// Per-cylinder faults of `faults` due at tick `k`, written into the crank-angle engine
/// before the plant step (as [`apply_plant_faults`]).
///
/// # Errors
///
/// [`RunError::Spec`] for a cylinder the engine does not have.
pub(crate) fn apply_cylinder_faults(
    faults: &[ScheduledFault],
    state: &mut [bool],
    onset: &mut [f64],
    k: u64,
    engine: &mut CaEngine,
    changed: &mut Vec<usize>,
) -> Result<(), RunError> {
    for (i, fault) in faults.iter().enumerate() {
        let FaultAction::Plant(pf, target) = fault.action else {
            continue;
        };
        let c = match pf {
            PlantFault::CylinderFuel(c) | PlantFault::CylinderLeak(c) => c,
            _ => continue,
        };
        if c >= engine.n_cyl() {
            return Err(RunError::Spec(format!(
                "cylinder {} of {}",
                c + 1,
                engine.n_cyl()
            )));
        }
        let (want, ramp) = fault.at(k);
        let switched = want != state[i];
        if !switched && ramp.is_none() {
            continue;
        }
        let mut f = engine.faults(c);
        let slot = match pf {
            PlantFault::CylinderFuel(_) => &mut f.fuel_factor,
            _ => &mut f.leak_area_m2,
        };
        if switched && want {
            onset[i] = faults
                .iter()
                .enumerate()
                .find_map(|(j, other)| {
                    (j != i
                        && state[j]
                        && matches!(other.action, FaultAction::Plant(opf, _) if opf == pf))
                    .then_some(onset[j])
                })
                .unwrap_or(*slot);
        }
        let v0 = onset[i];
        if switched {
            state[i] = want;
            changed.push(i);
        }
        if want {
            *slot = match ramp {
                Some(r) => v0 + r * (target - v0),
                None => target,
            };
        } else {
            let still_active = faults.iter().enumerate().rev().find_map(|(j, other)| {
                if j != i
                    && state[j]
                    && let FaultAction::Plant(opf, otarget) = other.action
                    && opf == pf
                {
                    let (_, oramp) = other.at(k);
                    let ov0 = onset[j];
                    Some(match oramp {
                        Some(r) => ov0 + r * (otarget - ov0),
                        None => otarget,
                    })
                } else {
                    None
                }
            });
            *slot = still_active.unwrap_or(v0);
        }
        engine.set_faults(c, f);
    }
    Ok(())
}

/// The `fault_on` or `fault_off` event payload of `f`.
pub(crate) fn fault_payload(f: &ScheduledFault) -> String {
    let (layer, target, hook) = &f.label;
    crate::common::format_fault_payload(
        &f.id,
        layer,
        target,
        hook,
        fault_magnitude(&f.action),
        f.ramp,
    )
}

/// The J1939 side of a run's capture: the bus model, the datalink records waiting for
/// their frames, and the `bus.log` lines of a tick in time order.
pub(crate) struct J1939Capture {
    bus: BusModel,
    open: Vec<OpenRecord>,
    finished: Vec<TimedFrame>,
    lines: Vec<(u64, u32, CanFrame)>,
    line: String,
}

impl J1939Capture {
    /// An empty capture.
    pub(crate) fn new() -> Self {
        Self {
            bus: BusModel::new(256),
            open: Vec::with_capacity(64),
            finished: Vec::with_capacity(256),
            lines: Vec::with_capacity(256),
            line: String::with_capacity(128),
        }
    }

    /// Frames received at `t_ns`: on the capture at their delivery time, and on the
    /// receive journal.
    pub(crate) fn received(
        &mut self,
        t_ns: u64,
        rx: &[CanFrame],
        outputs: &mut Option<Outputs>,
    ) -> Result<(), RunError> {
        for f in rx {
            self.lines.push((t_ns, f.id, *f));
            if let Some(o) = outputs
                && let Some(j) = &mut o.rx_log
            {
                self.line.clear();
                candump_line(t_ns, IFACE, f, &mut self.line);
                j.write_all(self.line.as_bytes())?;
            }
        }
        Ok(())
    }

    /// The node's output of a tick onto the bus model and the open records.
    pub(crate) fn release(&mut self, out: &NodeOutput, tick_ns: u64) {
        for r in &out.records {
            self.open.push(OpenRecord {
                rec: *r,
                released: 0,
                finished: 0,
                first_end: 0,
                last_end: 0,
                closed: false,
            });
        }
        for f in &out.tx {
            self.bus.push(f.frame, f.tick * tick_ns, f.seq);
            if let Some(o) = self.open.iter_mut().find(|o| o.rec.seq == f.seq) {
                o.released += 1;
            }
        }
        for s in &out.closed {
            if let Some(o) = self.open.iter_mut().find(|o| o.rec.seq == *s) {
                o.closed = true;
            }
        }
    }

    /// Advances the bus to `until_ns`: finished frames go to the live bus (when given), the
    /// records and `bus.log`.
    pub(crate) fn flush(
        &mut self,
        until_ns: u64,
        inclusive: bool,
        outputs: &mut Option<Outputs>,
        mut live: Option<&mut LiveBus>,
        tick_ns: u64,
    ) -> Result<(), RunError> {
        let mut fin = std::mem::take(&mut self.finished);
        fin.clear();
        self.bus.advance(until_ns, inclusive, &mut |f| fin.push(*f));
        for f in &fin {
            self.lines.push((f.end_ns, f.frame.id, f.frame));
            if let Some(bus) = live.as_deref_mut() {
                bus.send(f.end_ns, f.frame);
            }
            if let Some(o) = self.open.iter_mut().find(|o| o.rec.seq == f.seq) {
                if o.finished == 0 {
                    o.first_end = f.end_ns;
                }
                o.finished += 1;
                o.last_end = f.end_ns;
            }
        }
        self.finished = fin;
        // Records complete when closed and every released frame finished.
        let mut i = 0;
        while i < self.open.len() {
            let o = self.open[i];
            if o.closed && o.finished == o.released {
                if let Some(out) = outputs {
                    out.pg_record(&o, tick_ns)?;
                }
                self.open.remove(i);
            } else {
                i += 1;
            }
        }
        // bus.log lines of this tick in time order, ties by identifier.
        self.lines.sort_by_key(|l| (l.0, l.1));
        if let Some(o) = outputs {
            for (t, _, f) in &self.lines {
                self.line.clear();
                candump_line(*t, IFACE, f, &mut self.line);
                o.bus_log.write_all(self.line.as_bytes())?;
            }
        }
        self.lines.clear();
        Ok(())
    }

    /// Every waiting frame onto the bus and every open record into the log.
    pub(crate) fn finish(
        &mut self,
        outputs: &mut Option<Outputs>,
        live: Option<&mut LiveBus>,
        tick_ns: u64,
    ) -> Result<(), RunError> {
        self.flush(u64::MAX, true, outputs, live, tick_ns)?;
        for o in std::mem::take(&mut self.open) {
            if let Some(out) = outputs {
                out.pg_record(&o, tick_ns)?;
            }
        }
        Ok(())
    }
}

/// Where received frames come from.
pub enum RxSource {
    /// Scripted frames (scenario `[[bus_input]]` or a replayed journal), by delivery tick.
    Script(Vec<(u64, CanFrame)>),
    /// A live interface.
    Live(Box<LiveBus>),
}

/// The outputs of a run.
pub struct Outputs {
    dir: PathBuf,
    truth: ParquetLog,
    measured: ParquetLog,
    events: ParquetLog,
    pg: ParquetLog,
    spn: ParquetLog,
    bus_log: std::io::BufWriter<File>,
    rx_log: Option<std::io::BufWriter<File>>,
    live: Option<LiveStream>,
}

/// The live stream `live.jsonl`: a header line with the truth and measured column names
/// and units, then one line per truth row and per measured row every `every` ticks and one
/// per event, flushed at every sampled tick so that a reader can follow a run while it
/// computes. It is a decimated copy of the logs; the logs and their hashes do not depend
/// on it.
struct LiveStream {
    w: std::io::BufWriter<File>,
    every: u64,
    line: String,
}

impl LiveStream {
    /// One row as `{"k":kind,"v":[…]}`; non-finite values as `null`.
    fn record(&mut self, kind: &str, row: &[f64]) -> Result<(), RunError> {
        self.line.clear();
        let _ = write!(self.line, "{{\"k\":\"{kind}\",\"v\":[");
        for (i, v) in row.iter().enumerate() {
            if i > 0 {
                self.line.push(',');
            }
            if v.is_finite() {
                let _ = write!(self.line, "{v:?}");
            } else {
                self.line.push_str("null");
            }
        }
        self.line.push_str("]}\n");
        self.w.write_all(self.line.as_bytes())?;
        Ok(())
    }
}

/// Build identifier carrying crate version and git commit SHA.
#[must_use]
pub fn build_id() -> String {
    format!(
        "esim-run {} ({})",
        env!("CARGO_PKG_VERSION"),
        env!("ESIM_GIT_SHA")
    )
}

/// Run identity written into every Parquet file and `summary.json`.
#[derive(Clone, Debug)]
pub struct Identity {
    /// SHA-256 of the scenario file.
    pub scenario_hash: String,
    /// Seed.
    pub seed: u64,
    /// Parameter set hash.
    pub params_hash: String,
    /// SHA-256 over the engine's sidecar configuration files (IO, codes, datalinks, fault edges).
    pub sidecars_hash: String,
    /// Integrator name (`sdirk3` or `sdirk3+rk4_ca`).
    pub integrator: String,
    /// Tick (s).
    pub tick_s: f64,
}

#[derive(Clone, Copy, Debug)]
struct OpenRecord {
    rec: PgRecord,
    released: u32,
    finished: u32,
    first_end: u64,
    last_end: u64,
    closed: bool,
}

/// What [`Composed::finish`] returns: the files written and the live lateness of tick
/// starts and frame writes.
pub type Finished = (Vec<PathBuf>, Option<(Lateness, Lateness)>);

/// The composed hook: sensors, controller, node, bus, logs.
pub struct Composed {
    /// Sensor bank.
    pub bank: SensorBank,
    /// Controller.
    pub ecu: Ecu,
    /// J1939 node.
    pub node: Node,
    can_bus_off: bool,
    obd2: Option<crate::common::Obd2Link>,
    cap: J1939Capture,
    inputs: EcuInputs,
    out: NodeOutput,
    values: Vec<(f64, ValueStatus)>,
    active: Vec<DtcEntry>,
    previous: Vec<DtcEntry>,
    rx: RxSource,
    rx_idx: usize,
    rx_now: Vec<CanFrame>,
    rx_live: Vec<CanFrame>,
    faults: Vec<ScheduledFault>,
    fault_state: Vec<bool>,
    /// Per fault, the plant hook's value at onset (restored at the end).
    onset: Vec<f64>,
    /// The plant hooks as last written.
    pub(crate) hooks: PlantHooks,
    /// Faults switched by the plant hooks this tick.
    changed: Vec<usize>,
    /// Extra truth columns written after `dyno.torque_n_m` (used by IT4 aftertreatment/EGR).
    pub(crate) extra_truth: Vec<f64>,
    /// Extra local fault activity flags written after shared fault flags (used by IT4).
    pub(crate) extra_fault_state: Vec<bool>,
    scn: Scn,
    lever: Box<dyn Fn(f64) -> f64>,
    governor: GovernorMode,
    p_amb_pa: f64,
    tick_ns: u64,
    truth_every: u64,
    measured_every: u64,
    row: Vec<f64>,
    outputs: Option<Outputs>,
    /// Ticks completed.
    pub ticks: u64,
    /// Tick-start lateness excursions over 1 ms (real time).
    pub late_ticks: u64,
    error: Option<RunError>,
}

/// Configuration of a composed hook.
pub struct ComposedConfig {
    /// Sensor description.
    pub sensors: SensorSpec,
    /// Plant signal names.
    pub signal_names: Vec<String>,
    /// Controller description.
    pub ecu: EcuSpec,
    /// Codes not simulated.
    pub extra_dtcs: Vec<(u32, u8, bool)>,
    /// Governor integral start (kg).
    pub q0: f64,
    /// Node configuration.
    pub node: NodeConfig,
    /// Received frames.
    pub rx: RxSource,
    /// Faults.
    pub faults: Vec<ScheduledFault>,
    /// Scenario quantities (throttle replaced by the lever each tick).
    pub scn: Scn,
    /// Lever position against time (s).
    pub lever: Box<dyn Fn(f64) -> f64>,
    /// Governor mode.
    pub governor: GovernorMode,
    /// Ambient pressure (Pa).
    pub p_amb_pa: f64,
    /// Truth and measured rates (ticks).
    pub rates: (u64, u64),
}

impl Composed {
    /// The hook of `cfg`, writing logs into `outputs` when given.
    ///
    /// # Errors
    ///
    /// [`RunError`] for an invalid sensor or controller description or a fault target.
    pub fn new(cfg: ComposedConfig, outputs: Option<Outputs>) -> Result<Self, RunError> {
        let bank = SensorBank::build(&cfg.sensors, &cfg.signal_names)?;
        let ecu = Ecu::build(&cfg.ecu, &cfg.extra_dtcs, cfg.q0)?;
        let n = cfg.sensors.channels.len();
        let tick_ns = libm::round(cfg.sensors.tick_s * 1e9) as u64;
        let nf = cfg.faults.len();
        Ok(Self {
            node: Node::new(&cfg.node),
            can_bus_off: false,
            obd2: None,
            bank,
            ecu,
            cap: J1939Capture::new(),
            inputs: EcuInputs::new(n),
            out: NodeOutput::with_capacity(),
            values: vec![(0.0, ValueStatus::NotAvailable); esim_ecu::PUBLISHED.len()],
            active: Vec::with_capacity(64),
            previous: Vec::with_capacity(64),
            rx: cfg.rx,
            rx_idx: 0,
            rx_now: Vec::with_capacity(64),
            rx_live: Vec::with_capacity(64),
            faults: cfg.faults,
            fault_state: vec![false; nf],
            onset: vec![f64::NAN; nf],
            hooks: PlantHooks::new(),
            changed: Vec::with_capacity(nf),
            extra_truth: Vec::new(),
            extra_fault_state: Vec::new(),
            scn: cfg.scn,
            lever: cfg.lever,
            governor: cfg.governor,
            p_amb_pa: cfg.p_amb_pa,
            tick_ns,
            truth_every: cfg.rates.0.max(1),
            measured_every: cfg.rates.1.max(1),
            row: Vec::with_capacity(1024),
            outputs,
            ticks: 0,
            late_ticks: 0,
            error: None,
        })
    }

    /// Attaches an optional OBD-II responder sharing the CAN bus with J1939.
    pub(crate) fn with_obd2(mut self, obd2: Option<crate::common::Obd2Link>) -> Self {
        self.obd2 = obd2;
        self
    }

    /// Pre-allocates extra truth columns and local fault flags (for IT4 wrapper runs).
    pub(crate) fn with_extra_truth(mut self, n_truth: usize, n_local_faults: usize) -> Self {
        self.extra_truth = vec![0.0; n_truth];
        self.extra_fault_state = vec![false; n_local_faults];
        self
    }

    pub(crate) fn event(
        &mut self,
        k: u64,
        kind: &str,
        source: &str,
        payload: &str,
    ) -> Result<(), RunError> {
        crate::common::log_event(&mut self.outputs, k, self.tick_ns, kind, source, payload)
    }

    /// The `fault_on` or `fault_off` event of fault `i`.
    fn fault_event(&mut self, k: u64, i: usize, on: bool) -> Result<(), RunError> {
        crate::common::log_fault_event(&mut self.outputs, k, self.tick_ns, &self.faults[i], on)
    }

    /// The fault events of the faults the plant hooks switched this tick.
    fn changed_events(&mut self, k: u64) -> Result<(), RunError> {
        crate::common::log_changed_fault_events(
            &mut self.outputs,
            k,
            self.tick_ns,
            &self.faults,
            &self.fault_state,
            &mut self.changed,
        )
    }

    /// Sensor, controller and datalink faults due at tick `k`: onset, ramp of numeric
    /// sensor hooks, and end.
    fn apply_faults(&mut self, k: u64) -> Result<(), RunError> {
        for i in 0..self.faults.len() {
            if matches!(self.faults[i].action, FaultAction::Plant(..)) {
                continue;
            }
            let (want, ramp) = self.faults[i].at(k);
            let changed = want != self.fault_state[i];
            if !changed && ramp.is_none() {
                continue;
            }
            let f = &self.faults[i];
            match &f.action {
                FaultAction::Plant(..) => {}
                FaultAction::Sensor(t, sf) => match ramp.and_then(|r| sensor_ramped(sf, r)) {
                    Some(s) => self.bank.set_fault(t, &s, true, k)?,
                    None => self.bank.set_fault(t, sf, want, k)?,
                },
                FaultAction::Group(..) | FaultAction::CompetingClaim(..) | FaultAction::BusOff => {
                    if matches!(f.action, FaultAction::BusOff) {
                        self.can_bus_off = want;
                    }
                    crate::common::apply_j1939_fault(
                        &f.action,
                        want,
                        &mut self.node,
                        &mut self.rx_now,
                    )?;
                }
                FaultAction::Dtc(spn, fmi, hook) => {
                    let known = match hook {
                        DtcHook::Force => self.ecu.force_dtc(*spn, *fmi, want),
                        DtcHook::Suppress => self.ecu.suppress_dtc(*spn, *fmi, want),
                    };
                    if !known {
                        return Err(RunError::Spec(format!(
                            "code {spn}.{fmi} is not in the controller's table"
                        )));
                    }
                }
                FaultAction::InjectorResponse(..)
                | FaultAction::J1587Code(..)
                | FaultAction::J1587(..)
                | FaultAction::J1587BusOff => {
                    return Err(RunError::Spec(format!(
                        "{}: not a hook of this controller",
                        f.label.2
                    )));
                }
            }
            if changed {
                self.fault_state[i] = want;
                self.fault_event(k, i, want)?;
            }
        }
        Ok(())
    }

    fn receive(&mut self, k: u64) -> Result<(), RunError> {
        if let Some(late) = crate::common::receive_j1939(
            &mut self.rx,
            &mut self.rx_idx,
            &mut self.rx_now,
            &mut self.rx_live,
            k,
            self.tick_ns,
        )? {
            self.late_ticks += 1;
            let p = format!("{{\"lateness_ns\":{late}}}");
            self.event(k, "rt_lateness", "tick", &p)?;
        }
        Ok(())
    }

    fn publish_view(&mut self) {
        let p = self.ecu.published();
        for (v, q) in self.values.iter_mut().zip(&p.q) {
            *v = (
                q.value,
                match q.status {
                    Status::Valid | Status::Substituted => ValueStatus::Valid,
                    Status::Error => ValueStatus::Error,
                    Status::NotAvailable => ValueStatus::NotAvailable,
                },
            );
        }
        self.active.clear();
        self.previous.clear();
        for d in &p.active {
            self.active.push(DtcEntry {
                spn: d.spn,
                fmi: d.fmi,
                oc: d.oc,
            });
        }
        for d in &p.previous {
            self.previous.push(DtcEntry {
                spn: d.spn,
                fmi: d.fmi,
                oc: d.oc,
            });
        }
    }

    fn flush_bus(&mut self, until_ns: u64, inclusive: bool) -> Result<(), RunError> {
        let live = match &mut self.rx {
            RxSource::Live(b) => Some(b.as_mut()),
            RxSource::Script(_) => None,
        };
        self.cap
            .flush(until_ns, inclusive, &mut self.outputs, live, self.tick_ns)
    }

    fn tick(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), RunError> {
        let k = t.k;
        let dt = self.tick_ns as f64 * 1e-9;
        let t_s = k as f64 * dt;
        self.apply_faults(k)?;
        // Step 2: sensors at t_k.
        let mode = match sp.demand {
            esim_ecu::Demand::Speed(_) => self.governor,
            esim_ecu::Demand::Pedal(_) => GovernorMode::Pedal,
        };
        self.scn.throttle = (self.lever)(t_s);
        let th = t.thermal.unwrap_or(esim_plant::ThermalState {
            t_metal_k: f64::NAN,
            t_coolant_k: f64::NAN,
            t_oil_k: f64::NAN,
            t_wax_k: f64::NAN,
            t_exhaust_wall_k: f64::NAN,
        });
        let view = TruthView {
            signals: t.signals,
            t_coolant_k: th.t_coolant_k,
            t_oil_k: th.t_oil_k,
            p_amb_pa: self.p_amb_pa,
            omega_rad_per_s: t.omega,
            phase_rad: t.phase,
            scenario: self.scn,
            rail_set_pa: self.ecu.rail_set_pa(),
            oil_viscosity_factor: t.sim.air().held().oil_viscosity_ratio,
        };
        self.bank.sample(k, &view, &mut self.inputs);
        // Step 3: truth row.
        let live_due = self.outputs.as_ref().is_some_and(|o| o.live_due(k));
        let log_truth = k.is_multiple_of(self.truth_every);
        if (log_truth || live_due) && self.outputs.is_some() {
            self.row.clear();
            self.row.push(k as f64);
            self.row.push(t_s);
            self.row.extend_from_slice(t.signals);
            self.row.extend_from_slice(&[
                t.omega,
                th.t_coolant_k,
                th.t_oil_k,
                th.t_metal_k,
                t.torque_load,
            ]);
            self.row.extend_from_slice(&self.extra_truth);
            self.bank.truth_row(&mut self.row);
            for &s in &self.fault_state {
                self.row.push(f64::from(u8::from(s)));
            }
            for &s in &self.extra_fault_state {
                self.row.push(f64::from(u8::from(s)));
            }
            if let Some(o) = &mut self.outputs {
                o.truth_row(&self.row, log_truth, live_due)?;
            }
        }
        // Step 4: bus receive.
        self.receive(k)?;
        // Step 5: controller.
        let q = self.ecu.tick(k, &self.inputs, mode);
        let limit = self.ecu.controller().limit;
        // Step 6: node.
        self.publish_view();
        let lamps = self.ecu.published().lamps;
        // When OBD-II is enabled, keep J1939 DM1 SPN 1213 (MIL) consistent with OBD-II
        // Service 01 PID 01 MIL status (on whenever any confirmed emission-related DTC is
        // stored, off when clear or when only non-emission protection faults are active).
        let dm1_mil = if self.obd2.is_some() {
            u8::from(
                self.active
                    .iter()
                    .chain(&self.previous)
                    .any(|d| esim_obd2::Dtc::from_j1939(d.spn, d.fmi).is_emission_related()),
            )
        } else {
            3
        };
        let rx = std::mem::take(&mut self.rx_now);
        {
            let p = Published {
                values: &self.values,
                active: &self.active,
                previous: &self.previous,
                lamps: Lamps {
                    mil: dm1_mil,
                    awl: lamps.awl,
                    rsl: lamps.rsl,
                    ..Lamps::default()
                },
            };
            self.node.tick(k, &rx, &p, &mut self.out);
        }
        let mut obd_clear = false;
        if let Some(obd) = &mut self.obd2
            && !self.can_bus_off
        {
            let q = &self.ecu.published().q;
            let ok = |i: usize| {
                (q[i].status == Status::Valid && q[i].value.is_finite()).then_some(q[i].value)
            };
            let bap = ok(15).unwrap_or(self.p_amb_pa);
            let live = esim_obd2::LiveData {
                rpm: ok(0).map(|w| w * 30.0 / PI),
                throttle_pct: ok(4).map(|x| x * 100.0),
                load_pct: ok(5).map(|x| x * 100.0),
                ect_c: ok(8).map(|t| t - 273.15),
                eot_c: ok(10).map(|t| t - 273.15),
                map_kpa: ok(13).map(|boost| (boost + bap) * 1e-3),
                iat_c: ok(14).map(|t| t - 273.15),
                bap_kpa: ok(15).map(|p| p * 1e-3),
                rail_p_kpa: ok(16).map(|p| p * 1e-3),
                battery_v: ok(18),
                maf_g_per_s: None,
            };
            // SAE J1979 Mode 03 confirmed DTCs persist after a fault heals (PreviouslyActive)
            // until cleared by Service 04 / DM3 / DM11.
            let confirmed = self
                .ecu
                .published()
                .active
                .iter()
                .chain(&self.ecu.published().previous)
                .map(|d| esim_obd2::Dtc::from_j1939(d.spn, d.fmi));
            let pending = self
                .ecu
                .dtcs()
                .iter()
                .filter(|def| {
                    self.ecu
                        .dtc(def.spn, def.fmi)
                        .is_some_and(|st| st.state == esim_ecu::diag::DtcState::Pending)
                })
                .map(|def| esim_obd2::Dtc::from_j1939(def.spn, def.fmi));
            obd_clear = obd.tick_with_dtcs(k, &rx, &live, confirmed, pending, &mut self.out.tx);
        }
        for s in &self.out.services {
            self.ecu.service(match s {
                Service::ClearPrevious => DiagService::ClearPrevious,
                Service::ClearActive => DiagService::ClearActive,
            });
        }
        if obd_clear {
            self.ecu.service(DiagService::ClearActive);
            self.ecu.service(DiagService::ClearPrevious);
        }
        // Received frames go on the capture at the delivery tick, and to the journal.
        self.cap
            .received(k * self.tick_ns, &rx, &mut self.outputs)?;
        self.rx_now = rx;
        self.rx_now.clear();
        // Step 7: bus model.
        self.cap.release(&self.out, self.tick_ns);
        self.flush_bus((k + 1) * self.tick_ns, false)?;
        // Events.
        crate::common::log_j1939_events(k, self.tick_ns, &self.out.events, &mut self.outputs)?;
        if self.outputs.is_some() {
            let evs: Vec<EcuEvent> = self.ecu.events().to_vec();
            for e in evs {
                let (kind, source, payload) = match e {
                    EcuEvent::Dtc {
                        spn,
                        fmi,
                        change,
                        oc,
                    } => (
                        match change {
                            esim_ecu::DtcChange::Pending => "dtc_pending",
                            esim_ecu::DtcChange::Active => "dtc_active",
                            esim_ecu::DtcChange::Healed => "dtc_healed",
                            esim_ecu::DtcChange::Cleared => "dtc_cleared",
                        },
                        format!("{spn}.{fmi}"),
                        format!("{{\"spn\":{spn},\"fmi\":{fmi},\"oc\":{oc}}}"),
                    ),
                    EcuEvent::Lamps(l) => (
                        "lamp",
                        "ecu".into(),
                        format!("{{\"awl\":{},\"rsl\":{}}}", l.awl, l.rsl),
                    ),
                    EcuEvent::Derate(d) => ("derate", "ecu".into(), format!("{{\"target\":{d}}}")),
                    EcuEvent::ShutdownWarning => ("shutdown_warning", "ecu".into(), "{}".into()),
                    EcuEvent::Shutdown => ("shutdown", "ecu".into(), "{}".into()),
                    EcuEvent::State(s) => (
                        "engine_state",
                        "ecu".into(),
                        format!("{{\"state\":{}}}", s as u8),
                    ),
                };
                self.event(k, kind, &source, &payload)?;
            }
        }
        // Step 8: measured row.
        let log_measured = k.is_multiple_of(self.measured_every);
        if (log_measured || live_due) && self.outputs.is_some() {
            self.row.clear();
            self.row.push(k as f64);
            self.row.push(t_s);
            self.ecu.measured_row(&mut self.row);
            if let Some(o) = &mut self.outputs {
                o.measured_row(&self.row, log_measured, live_due)?;
            }
        }
        self.ticks = k + 1;
        Ok((q, limit))
    }

    /// Finishes the bus (every waiting frame) and the logs; returns the paths written and
    /// the live lateness statistics (ticks, writes).
    ///
    /// # Errors
    ///
    /// [`RunError`] from the writers or the live bus.
    pub fn finish(mut self) -> Result<Finished, RunError> {
        crate::common::finish_links_and_outputs(
            self.error.take(),
            &mut self.cap,
            &mut self.rx,
            &mut self.outputs,
            self.tick_ns,
            |_, _| Ok(()),
        )
    }

    pub(crate) fn keep<T>(&mut self, r: Result<T, RunError>) -> Result<T, esim_bench::BenchError> {
        crate::common::keep_error(&mut self.error, r)
    }
}

impl crate::common::RunHook for Composed {
    fn ticks(&self) -> u64 {
        self.ticks
    }

    fn finish_run(self) -> Result<Finished, RunError> {
        self.finish()
    }
}

impl ControlHook for Composed {
    fn command(
        &mut self,
        truth: &TickTruth<'_>,
        sp: &Setpoints,
    ) -> Result<(f64, Limit), esim_bench::BenchError> {
        let r = self.tick(truth, sp);
        self.keep(r)
    }

    fn before_step(&mut self, k: u64, sim: &mut Simulation) -> Result<(), esim_bench::BenchError> {
        apply_plant_faults(
            &self.faults,
            &mut self.fault_state,
            &mut self.onset,
            &mut self.hooks,
            k,
            sim,
            &mut self.changed,
        );
        let r = self.changed_events(k);
        self.keep(r)
    }

    fn before_step_ca(
        &mut self,
        k: u64,
        engine: &mut CaEngine,
    ) -> Result<(), esim_bench::BenchError> {
        let r = apply_cylinder_faults(
            &self.faults,
            &mut self.fault_state,
            &mut self.onset,
            k,
            engine,
            &mut self.changed,
        )
        .and_then(|()| self.changed_events(k));
        self.keep(r)
    }
}

impl Outputs {
    /// Whether tick `k` writes a row to the live stream.
    pub(crate) fn live_due(&self, k: u64) -> bool {
        self.live
            .as_ref()
            .is_some_and(|l| k.is_multiple_of(l.every))
    }

    /// One event row (`payload` is JSON), also on the live stream.
    pub(crate) fn event(
        &mut self,
        k: u64,
        t_s: f64,
        kind: &str,
        source: &str,
        payload: &str,
    ) -> Result<(), RunError> {
        self.events.append(&[
            Value::I64(k as i64),
            Value::F64(t_s),
            Value::Str(kind),
            Value::Str(source),
            Value::Str(payload),
        ])?;
        if let Some(l) = &mut self.live {
            let source = serde_json::Value::String(source.to_string());
            writeln!(
                l.w,
                "{{\"k\":\"event\",\"tick\":{k},\"t\":{t_s:?},\"kind\":\"{kind}\",\"source\":{source},\"payload\":{payload}}}"
            )?;
        }
        Ok(())
    }

    /// A truth row into the log (`log`) and the live stream (`live`).
    pub(crate) fn truth_row(&mut self, row: &[f64], log: bool, live: bool) -> Result<(), RunError> {
        if log {
            self.truth.append_numeric(row)?;
        }
        if live && let Some(l) = &mut self.live {
            l.record("truth", row)?;
        }
        Ok(())
    }

    /// A measured row into the log (`log`) and the live stream (`live`); a live row
    /// flushes the live stream and `bus.log`.
    pub(crate) fn measured_row(
        &mut self,
        row: &[f64],
        log: bool,
        live: bool,
    ) -> Result<(), RunError> {
        if log {
            self.measured.append_numeric(row)?;
        }
        if live && let Some(l) = &mut self.live {
            l.record("measured", row)?;
            l.w.flush()?;
            self.bus_log.flush()?;
        }
        Ok(())
    }

    /// A completed datalink record into `datalink_pg` and its parameters into
    /// `datalink_spn`.
    fn pg_record(&mut self, r: &OpenRecord, tick_ns: u64) -> Result<(), RunError> {
        let dt = tick_ns as f64 * 1e-9;
        let rec = &r.rec;
        self.pg.append(&[
            Value::I64(rec.seq as i64),
            Value::I64(rec.tick_release as i64),
            Value::F64(rec.tick_release as f64 * dt),
            Value::F64(r.first_end as f64 * 1e-9),
            Value::F64(r.last_end as f64 * 1e-9),
            Value::I64(i64::from(rec.pgn)),
            Value::I32(i32::from(rec.priority)),
            Value::I32(i32::from(rec.sa)),
            Value::I32(i32::from(rec.da)),
            Value::I32(i32::from(rec.transport)),
            Value::I32(i32::from(rec.length)),
            Value::Bytes(rec.payload()),
            Value::I32(i32::from(rec.cause)),
        ])?;
        for s in rec.spn_rows() {
            self.spn.append(&[
                Value::I64(rec.seq as i64),
                Value::I64(i64::from(s.spn)),
                Value::F64(s.value),
                Value::Str(s.unit),
                Value::I64(s.raw as i64),
                Value::I32(i32::from(s.state)),
            ])?;
        }
        Ok(())
    }

    /// The output directory.
    pub(crate) fn dir(&self) -> &Path {
        &self.dir
    }

    /// Closes every log; returns the paths written.
    pub(crate) fn finish(self) -> Result<Vec<PathBuf>, RunError> {
        self.truth.finish()?;
        self.measured.finish()?;
        self.events.finish()?;
        self.pg.finish()?;
        self.spn.finish()?;
        let mut b = self.bus_log;
        b.flush()?;
        if let Some(mut r) = self.rx_log {
            r.flush()?;
        }
        if let Some(mut l) = self.live {
            l.w.flush()?;
        }
        let mut paths = Vec::new();
        for n in [
            "truth.parquet",
            "measured.parquet",
            "events.parquet",
            "datalink_pg.parquet",
            "datalink_spn.parquet",
            "bus.log",
            "rx.log",
        ] {
            let p = self.dir.join(n);
            if p.exists() {
                paths.push(p);
            }
        }
        Ok(paths)
    }
}

impl Outputs {
    /// Creates the log files in `dir` for a run with these truth and measured columns.
    ///
    /// # Errors
    ///
    /// [`RunError`] when a file cannot be created.
    pub fn create(
        dir: &Path,
        id: &Identity,
        truth_cols: &[(String, &str)],
        measured_cols: &[(String, &str, bool)],
        rates: (u64, u64),
        journal: bool,
    ) -> Result<Self, RunError> {
        std::fs::create_dir_all(dir)?;
        let meta = |rate: u64| -> Vec<(String, String)> {
            vec![
                ("esim.scenario_hash".into(), id.scenario_hash.clone()),
                ("esim.seed".into(), id.seed.to_string()),
                ("esim.build_id".into(), build_id()),
                ("esim.params_hash".into(), id.params_hash.clone()),
                ("esim.sidecars_hash".into(), id.sidecars_hash.clone()),
                ("esim.tick_s".into(), format!("{}", id.tick_s)),
                ("esim.rate_ticks".into(), rate.to_string()),
                ("esim.integrator".into(), id.integrator.clone()),
            ]
        };
        let mut tc = vec![
            Column::new("tick", ColKind::I64, "1"),
            Column::new("t_s", ColKind::F64, "s"),
        ];
        for (n, u) in truth_cols {
            tc.push(Column::new(
                n.clone(),
                if n.starts_with("fault.") {
                    ColKind::I32
                } else {
                    ColKind::F64
                },
                *u,
            ));
        }
        let mut mc = vec![
            Column::new("tick", ColKind::I64, "1"),
            Column::new("t_s", ColKind::F64, "s"),
        ];
        for (n, u, int) in measured_cols {
            mc.push(Column::new(
                n.clone(),
                if *int { ColKind::I32 } else { ColKind::F64 },
                *u,
            ));
        }
        let ev = [
            Column::new("tick", ColKind::I64, "1"),
            Column::new("t_s", ColKind::F64, "s"),
            Column::new("kind", ColKind::Utf8, "1"),
            Column::new("source", ColKind::Utf8, "1"),
            Column::new("payload", ColKind::Utf8, "1"),
        ];
        let pg = [
            Column::new("seq", ColKind::I64, "1"),
            Column::new("tick_release", ColKind::I64, "1"),
            Column::new("t_release_s", ColKind::F64, "s"),
            Column::new("t_first_end_s", ColKind::F64, "s"),
            Column::new("t_last_end_s", ColKind::F64, "s"),
            Column::new("pgn", ColKind::I64, "1"),
            Column::new("priority", ColKind::I32, "1"),
            Column::new("sa", ColKind::I32, "1"),
            Column::new("da", ColKind::I32, "1"),
            Column::new("transport", ColKind::I32, "1"),
            Column::new("length", ColKind::I32, "byte"),
            Column::new("payload", ColKind::Bytes, "1"),
            Column::new("cause", ColKind::I32, "1"),
        ];
        let spn = [
            Column::new("seq", ColKind::I64, "1"),
            Column::new("spn", ColKind::I64, "1"),
            Column::new("value", ColKind::F64, "J1939 unit"),
            Column::new("unit", ColKind::Utf8, "1"),
            Column::new("raw", ColKind::I64, "1"),
            Column::new("state", ColKind::I32, "1"),
        ];
        Ok(Self {
            dir: dir.to_path_buf(),
            truth: ParquetLog::create(&dir.join("truth.parquet"), &tc, &meta(rates.0))?,
            measured: ParquetLog::create(&dir.join("measured.parquet"), &mc, &meta(rates.1))?,
            events: ParquetLog::create(&dir.join("events.parquet"), &ev, &meta(1))?,
            pg: ParquetLog::create(&dir.join("datalink_pg.parquet"), &pg, &meta(1))?,
            spn: ParquetLog::create(&dir.join("datalink_spn.parquet"), &spn, &meta(1))?,
            bus_log: std::io::BufWriter::new(File::create(dir.join("bus.log"))?),
            rx_log: if journal {
                Some(std::io::BufWriter::new(File::create(dir.join("rx.log"))?))
            } else {
                None
            },
            live: None,
        })
    }

    /// Adds the live stream `live.jsonl`: a header line with the truth and measured column
    /// names and units, one truth and one measured row every `every_ticks` ticks and one
    /// line per event, flushed at every sampled tick. The logs do not depend on it.
    ///
    /// # Errors
    ///
    /// [`RunError`] when the file cannot be created or written.
    pub fn with_live(
        mut self,
        every_ticks: u64,
        tick_s: f64,
        truth_cols: &[(String, &str)],
        measured_cols: &[(String, &str, bool)],
    ) -> Result<Self, RunError> {
        let mut w = std::io::BufWriter::new(File::create(self.dir.join("live.jsonl"))?);
        let lead = [("tick", "1"), ("t_s", "s")];
        let truth: Vec<(&str, &str)> = lead
            .into_iter()
            .chain(truth_cols.iter().map(|(n, u)| (n.as_str(), *u)))
            .collect();
        let measured: Vec<(&str, &str)> = lead
            .into_iter()
            .chain(measured_cols.iter().map(|(n, u, _)| (n.as_str(), *u)))
            .collect();
        let (tn, tu): (Vec<&str>, Vec<&str>) = truth.into_iter().unzip();
        let (mn, mu): (Vec<&str>, Vec<&str>) = measured.into_iter().unzip();
        let header = serde_json::json!({
            "k": "header",
            "tick_s": tick_s,
            "every_ticks": every_ticks,
            "truth": tn,
            "truth_units": tu,
            "measured": mn,
            "measured_units": mu,
        });
        writeln!(w, "{header}")?;
        w.flush()?;
        self.live = Some(LiveStream {
            w,
            every: every_ticks.max(1),
            line: String::with_capacity(4096),
        });
        Ok(self)
    }
}

/// SHA-256 of a file as hex.
///
/// # Errors
///
/// [`RunError::Io`] when the file cannot be read.
pub fn file_sha256(p: &Path) -> Result<String, RunError> {
    let b = std::fs::read(p)?;
    Ok(Sha256::digest(&b).iter().fold(String::new(), |mut s, x| {
        let _ = write!(s, "{x:02x}");
        s
    }))
}

/// Parses a journal or capture into scripted frames sorted stably by delivery tick.
#[must_use]
pub fn parse_journal(text: &str, tick_ns: u64) -> Vec<(u64, CanFrame)> {
    if tick_ns == 0 {
        return Vec::new();
    }
    let mut frames: Vec<(u64, CanFrame)> = text
        .lines()
        .filter_map(parse_candump_line)
        .map(|(t, _, f)| (t / tick_ns, f))
        .collect();
    frames.sort_by_key(|(k, _)| *k);
    frames
}

/// The lever position of a governor set point `omega` (rad/s): the inverse of the throttle
/// map (Section 5.7).
#[must_use]
pub fn lever_of_speed(omega: f64, low: f64, high: f64) -> f64 {
    ((omega - low) / (high - low)).clamp(0.0, 1.0)
}

/// rpm to rad/s.
#[must_use]
pub fn rpm(n: f64) -> f64 {
    n * PI / 30.0
}

/// Resolves a sensor hook of a scenario fault.
///
/// # Errors
///
/// [`RunError::Spec`] for an unknown hook.
pub fn sensor_fault(
    hook: &str,
    value: f64,
    tau_on: f64,
    tau_off: f64,
    text: &str,
    mat: Option<&Transfer>,
) -> Result<SensorFault, RunError> {
    Ok(match hook {
        "location_wrong" => SensorFault::LocationWrong(text.to_string()),
        "location_stuck" => SensorFault::LocationStuck(value),
        "location_offset" => SensorFault::LocationOffset(value),
        "bias" => SensorFault::Bias(value),
        "gain" => SensorFault::Gain(value),
        "drift" => SensorFault::Drift(value),
        "stuck" => SensorFault::Stuck,
        "slow" => SensorFault::Slow(value),
        "noise" => SensorFault::Noise(value),
        "dropout" => SensorFault::Dropout {
            tau_on_s: tau_on,
            tau_off_s: tau_off,
        },
        "quadratic" => SensorFault::Quadratic { c: value, x0: 0.0 },
        "wrong_transfer" => SensorFault::Transfer(
            mat.cloned()
                .ok_or_else(|| RunError::Spec("wrong_transfer needs the MAT table".into()))?,
        ),
        "open_signal" => SensorFault::OpenSignal,
        "open_supply" => SensorFault::OpenSupply,
        "open_return" => SensorFault::OpenReturn,
        "short_ground" => SensorFault::ShortGround,
        "short_supply" => SensorFault::ShortSupply,
        "short_battery" => SensorFault::ShortBattery,
        "series_resistance" => SensorFault::SeriesResistance(value),
        "leakage" => SensorFault::Leakage(value),
        "intermittent" => SensorFault::Intermittent {
            tau_on_s: tau_on,
            tau_off_s: tau_off,
        },
        "supply_offset" => SensorFault::SupplyOffset(value),
        "supply_short_ground" => SensorFault::SupplyShortGround,
        "supply_short_battery" => SensorFault::SupplyShortBattery,
        "supply_open" => SensorFault::SupplyOpen,
        "adc_gain" => SensorFault::AdcGain(value),
        "adc_offset" => SensorFault::AdcOffset(value),
        "adc_stuck_bit" => SensorFault::AdcStuckBit {
            bit: value as u8,
            value: !text.is_empty() && text != "0",
        },
        "adc_stuck_count" => SensorFault::AdcStuckCount(value as u16),
        "missing_edges" => SensorFault::MissingEdges,
        "missing_tooth" => SensorFault::MissingTooth(value as usize),
        "extra_edges" => SensorFault::ExtraEdges(value),
        "timing_offset" => SensorFault::TimingOffset(value),
        "swap" => SensorFault::Swap,
        x => return Err(RunError::Spec(format!("unknown sensor hook {x:?}"))),
    })
}
