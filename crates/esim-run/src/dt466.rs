//! Composed runs of engine 3, the Navistar DT 466 EPA04 (`navistar-dt466-*`; sensors design
//! Section 8.2, VGT, EGR and ICP design): the bench's plant with the ICP rail, the DT 466
//! sensor chains and ECM (`esim-navistar`) with its codes, EWPS and ENGINE lamps, the
//! injector drive module and EGR drive module on the private CAN 2 link (captured in
//! `can2.log`), the J1587 node on the ATA (J1708) link (`j1708.log`, optionally a
//! pseudo-terminal) and the J1939 node on CAN 1 with DM1, with the logs of engine 1:
//! `truth.parquet`, `measured.parquet`, `events.parquet`, `datalink_pg.parquet`,
//! `datalink_spn.parquet`, `bus.log`, `rx.log`, `live.jsonl` and `summary.json`.
//!
//! The scenario format is engine 1's. Differences: the start's `fuel_fraction` is the
//! fraction of the base rating's full-load torque at the start speed (the steady start
//! holds the controller's part-load targets); `[ecu] protection` is the EWPS option,
//! `warning` (3-way warning) or `protection` (3-way protection); `[[j1587_input]]`
//! scripts service-tool messages. Faults: engine 1's plant, sensor (channels `ect`, `eot`,
//! `iat`, `mat`, `map`, `ebp`, `bap`, `eop`, `icp`, `aps`, `bat`, wheels `crank`, `pump`,
//! supply `sup1`) and J1939 datalink hooks, plus
//!
//! | layer | target | hook | value |
//! |---|---|---|---|
//! | `actuator` | `vgt`, `egr` | `stuck` | position (0 closed, 1 open) |
//! | `icp` | `pump` | `displacement_factor` | factor on the pump displacement (ramps) |
//! | `icp` | `ipr` | `stuck` | regulator duty |
//! | `injector` | `1`–`6` | `open` | — (coil open: no injection, DTC 421-426) |
//! | `can2` | `idm`, `egr_module`, `bus` | `silent` | — |
//! | `ecu` | `p<PID>.<FMI>`, `s<SID>.<FMI>` | `force` | — |
//!
//! Events besides the fault, code, lamp, derate and J1939 ones: `j1587_rx` for each
//! message received on the ATA link (payload: sender `mid` and the parameter blocks),
//! `can2_lost` and `can2_restored` when the ECM stops or starts hearing a CAN 2 module
//! (source `idm` or `egr_module`), and `can2_safe_state` when a module enters (`on` 1) or
//! leaves (`on` 0) its safe state.

use std::fs::File;
use std::io::Write as _;

use esim_bench::bench::{ControlHook, Setpoints, TickTruth};
use esim_bench::dt466::bench::bench_at_level;
use esim_bench::dt466::point::Context;
use esim_bench::dt466::{Which, ratings};
use esim_bench::model::variant_dir;
use esim_bench::{BenchError, EngineModel};
use esim_cycle::CaEngine;
use esim_ecu::control::{Demand, Limit};
use esim_engine::Simulation;
use esim_j1587::{Ident, Message, Pty};
use esim_j1939::{CanFrame, Node, NodeConfig, NodeOutput, Published, ValueStatus};
use esim_navistar::can2::EcmCommands;
use esim_navistar::ecm::EcmOutputs;
use esim_navistar::spec::{CHANNELS, Channel, Ewps};
use esim_navistar::{Can2, Can2Fault, Ecm, EcmSpec};
use esim_plant::{IcpParams, ThermalNetworkParams, delivered_fuel_kg};
use esim_sensor::{EcuInputs, Scenario as Scn, SensorBank, TruthView};

use crate::common::{self, J1708Link};
use crate::error::RunError;
use crate::run::{
    self, DtcHook, FaultAction, J1939Capture, Outputs, PlantHooks, RxSource, ScheduledFault,
};
use crate::scenario::{self, Level, Mode, Scenario};
use crate::{RunOptions, RunReport};

/// Battery voltage of a run without `[aux] battery_v` (V): between the B+ limits of the
/// ECM (`ecu.supply_voltage.min`, `.max`) and the IDM's 7-16 V window.
const BATTERY_V: f64 = 14.0;

/// Capture interface name of CAN 2.
const CAN2_IFACE: &str = "can2";

/// An engine-3 hook outside the shared fault layers.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Local {
    /// VGT position held at the value.
    VgtStuck,
    /// EGR valve position held at the value.
    EgrStuck,
    /// ICP pump displacement times the value.
    PumpFactor,
    /// IPR duty held at the value.
    IprStuck,
    /// Injector coil (0-based cylinder) open.
    InjectorOpen(usize),
    /// A CAN 2 fault.
    Can2(Can2Fault),
}

/// A scheduled engine-3 fault.
#[derive(Clone, Debug)]
struct LocalFault {
    kind: Local,
    value: f64,
    on: u64,
    off: u64,
    ramp: u64,
    name: String,
    label: (String, String, String),
    id: String,
}

impl LocalFault {
    fn at(&self, k: u64) -> (bool, Option<f64>) {
        let on = k >= self.on && k < self.off;
        let r = (on && self.ramp > 0 && k - self.on < self.ramp)
            .then(|| (k - self.on + 1) as f64 / self.ramp as f64);
        (on, r)
    }

    fn payload(&self) -> String {
        let (layer, target, hook) = &self.label;
        common::format_fault_payload(&self.id, layer, target, hook, Some(self.value), self.ramp)
    }
}

/// Resolves the scenario's faults on engine 3 into the shared list and the engine's own.
///
/// # Errors
///
/// [`RunError::Spec`] for an unknown layer, target or hook, or a schedule error.
fn resolve_faults(
    s: &Scenario,
    spec: &EcmSpec,
    air: &esim_engine::AirPath,
    tick_s: f64,
) -> Result<(Vec<ScheduledFault>, Vec<LocalFault>), RunError> {
    let mut shared = Vec::with_capacity(s.fault.len());
    let mut local = Vec::with_capacity(s.fault.len());
    let tick = |t: f64| libm::round(t / tick_s) as u64;
    for (i, f) in s.fault.iter().enumerate() {
        let bad = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
        let in01 = |x: f64| (0.0..=1.0).contains(&x);
        let kind = match (f.layer.as_str(), f.target.as_str(), f.hook.as_str()) {
            ("actuator", "vgt", "stuck") if in01(f.value) => Some(Local::VgtStuck),
            ("actuator", "egr", "stuck") if in01(f.value) => Some(Local::EgrStuck),
            ("actuator", _, _) => {
                return Err(bad(
                    "actuator faults are vgt or egr stuck at a position in [0, 1]",
                ));
            }
            ("icp", "pump", "displacement_factor") if f.value.is_finite() && f.value >= 0.0 => {
                Some(Local::PumpFactor)
            }
            ("icp", "ipr", "stuck") if in01(f.value) => Some(Local::IprStuck),
            ("icp", _, _) => {
                return Err(bad(
                    "ICP faults are pump displacement_factor (>= 0) or ipr stuck (duty in [0, 1])",
                ));
            }
            ("injector", c, "open") => {
                let c = c
                    .parse::<usize>()
                    .ok()
                    .filter(|c| (1..=spec.n_cyl).contains(c))
                    .ok_or_else(|| bad(&format!("no injector {c:?}")))?;
                Some(Local::InjectorOpen(c - 1))
            }
            ("injector", _, _) => return Err(bad("the injector hook is open")),
            ("can2", t, "silent") => Some(Local::Can2(match t {
                "idm" => Can2Fault::IdmSilent,
                "egr_module" => Can2Fault::EgrModuleSilent,
                "bus" => Can2Fault::BusOpen,
                x => return Err(bad(&format!("no CAN 2 target {x:?}"))),
            })),
            ("can2", _, _) => return Err(bad("the CAN 2 hook is silent")),
            _ => None,
        };
        if let Some(kind) = kind {
            if f.ramp_s > 0.0 && kind != Local::PumpFactor {
                return Err(bad("only the pump displacement factor ramps"));
            }
            let on = tick(f.t_on_s);
            let off = f.t_off_s.map_or(u64::MAX, tick);
            if off <= on {
                return Err(bad("t_off_s is not after t_on_s"));
            }
            local.push(LocalFault {
                kind,
                value: f.value,
                on,
                off,
                ramp: tick(f.ramp_s),
                name: format!("fault.{i}.{}.{}", f.target, f.hook),
                label: (f.layer.clone(), f.target.clone(), f.hook.clone()),
                id: f.id.clone(),
            });
            continue;
        }
        let action = match f.layer.as_str() {
            "ecu" => common::resolve_j1587_code_fault(i, f, |ident, fmi| {
                spec.codes.iter().any(|c| c.ident == ident && c.fmi == fmi)
            })?,
            "j1587" => common::resolve_j1587_fault(i, f)?,
            "sensor"
                if !CHANNELS.contains(&f.target.as_str())
                    && !matches!(f.target.as_str(), "crank" | "pump" | "sup1") =>
            {
                return Err(bad(&format!("no sensor channel {:?}", f.target)));
            }
            _ => {
                let alt = esim_sensor::Transfer::Thermistor(spec.alt_thermistor.clone());
                crate::resolve_fault(i, f, s.run.level, Some(&alt), air, spec.n_cyl)?
            }
        };
        if let FaultAction::Dtc(..) = action {
            return Err(bad("DT 466 codes are p<PID>.<FMI> or s<SID>.<FMI>"));
        }
        shared.push(crate::schedule_fault(i, f, action, tick_s)?);
    }
    Ok((shared, local))
}

/// Settings of the hook from the scenario.
struct Config {
    faults: Vec<ScheduledFault>,
    local: Vec<LocalFault>,
    rx: RxSource,
    j1587_rx: Vec<(u64, Message)>,
    lever: Vec<[f64; 2]>,
    scn: Scn,
    ecu_t_k: Option<f64>,
    p_amb_pa: f64,
    rates: (u64, u64),
    node: NodeConfig,
    obd2: Option<common::Obd2Link>,
    pty: Option<Pty>,
    j1708_log: Option<File>,
    can2_log: Option<File>,
    ctx: Context,
    thermal: ThermalNetworkParams,
    p_icp_pa: f64,
    sig_egr: usize,
    crank_angle: bool,
}

/// The ECM, its modules and datalinks, the ICP rail and the logs in the bench loop.
pub struct Dt466Run {
    /// The ECM.
    pub ecm: Ecm,
    /// The CAN 2 link and modules.
    pub can2: Can2,
    bank: SensorBank,
    inputs: EcuInputs,
    link: J1708Link,
    can2_log: Option<std::io::BufWriter<File>>,
    node: Node,
    can_bus_off: bool,
    obd2: Option<common::Obd2Link>,
    out: NodeOutput,
    values: Vec<(f64, ValueStatus)>,
    cap: J1939Capture,
    rx: RxSource,
    rx_idx: usize,
    rx_now: Vec<CanFrame>,
    rx_live: Vec<CanFrame>,
    faults: Vec<ScheduledFault>,
    fault_state: Vec<bool>,
    onset: Vec<f64>,
    hooks: PlantHooks,
    changed: Vec<usize>,
    cyl_fuel_base: Vec<f64>,
    crank_angle: bool,
    local: Vec<LocalFault>,
    local_state: Vec<bool>,
    lever: Vec<[f64; 2]>,
    scn: Scn,
    ecu_t_k: Option<f64>,
    p_amb_pa: f64,
    tick_ns: u64,
    truth_every: u64,
    measured_every: u64,
    row: Vec<f64>,
    line: String,
    lamps: (bool, bool),
    /// CAN 2 states as of the last event: IDM and EGR drive module lost by the ECM, IDM
    /// and EGR drive module in their safe states.
    can2_state: [bool; 4],
    derating: bool,
    shut_down: bool,
    outputs: Option<Outputs>,
    // The plant side of the controller's outputs.
    ctx: Context,
    icp: IcpParams,
    thermal: ThermalNetworkParams,
    /// Rail gauge pressure (Pa).
    pub p_icp_pa: f64,
    last: EcmOutputs,
    omega: f64,
    sig_egr: usize,
    vgt_stuck: Option<f64>,
    egr_stuck: Option<f64>,
    ipr_stuck: Option<f64>,
    q_delivered: f64,
    /// Ticks completed.
    pub ticks: u64,
    error: Option<RunError>,
}

impl Dt466Run {
    /// The measured columns: per channel the ADC count, pin voltage, processed value and
    /// status (0 in range, 1 out of range); the ECM's speed, fuel command, delivered fuel,
    /// limit, derate, air-path commands and targets, the reported EGR position, the CAN 2
    /// flags, lamps and shutdown; per code its state and occurrence count.
    fn measured_columns(spec: &EcmSpec) -> Vec<(String, &'static str, bool)> {
        let units = [
            "K", "K", "K", "K", "Pa", "Pa", "Pa", "Pa", "Pa", "1", "V", "V",
        ];
        let mut v = Vec::new();
        for (id, unit) in CHANNELS.iter().zip(units) {
            v.push((format!("{id}.counts"), "count", true));
            v.push((format!("{id}.v"), "V", false));
            v.push((format!("{id}.value"), unit, false));
            v.push((format!("{id}.status"), "1", true));
        }
        for (n, u, int) in [
            ("ecu.speed_rad_per_s", "rad/s", false),
            ("ecu.q_cmd_kg", "kg", false),
            ("ecu.q_delivered_kg", "kg", false),
            ("ecu.limit", "1", true),
            ("ecu.derate", "1", false),
            ("ecu.x_vgt", "1", false),
            ("ecu.x_egr", "1", false),
            ("ecu.ipr_duty", "1", false),
            ("ecu.ebp_target_pa", "Pa", false),
            ("ecu.icp_target_pa", "Pa", false),
            ("ecu.egr_position", "1", false),
            ("ecu.can2_egr_lost", "1", true),
            ("ecu.can2_idm_lost", "1", true),
            ("ecu.lamp_amber", "1", true),
            ("ecu.lamp_red", "1", true),
            ("ecu.shutdown", "1", true),
        ] {
            v.push((n.to_string(), u, int));
        }
        for c in &spec.codes {
            v.push((format!("code.dtc{}.state", c.dtc), "1", true));
            v.push((format!("code.dtc{}.count", c.dtc), "count", true));
        }
        v
    }

    fn new(ecm: Ecm, can2: Can2, bank: SensorBank, cfg: Config, outputs: Option<Outputs>) -> Self {
        let spec = &ecm.spec;
        let mut j1587 = esim_j1587::Node::new(spec.j1587.clone()).with_seed(cfg.node.seed);
        j1587.set_descriptions(
            spec.codes
                .iter()
                .map(|c| (c.ident, c.fmi, c.text.clone()))
                .collect(),
        );
        let n = spec.sensor.channels.len();
        let nf = cfg.faults.len();
        let nl = cfg.local.len();
        let tick_ns = libm::round(spec.tick_s * 1e9) as u64;
        let nq = esim_navistar::spec::QUANTITIES.len();
        let q0 = ecm.last.0.q_kg;
        Self {
            can2,
            bank,
            inputs: EcuInputs::new(n),
            link: J1708Link::new(j1587, cfg.j1587_rx, cfg.pty, cfg.j1708_log),
            can2_log: cfg.can2_log.map(std::io::BufWriter::new),
            node: Node::new(&cfg.node),
            can_bus_off: false,
            obd2: cfg.obd2,
            out: NodeOutput::with_capacity(),
            values: vec![(0.0, ValueStatus::NotAvailable); nq],
            cap: J1939Capture::new(),
            rx: cfg.rx,
            rx_idx: 0,
            rx_now: Vec::with_capacity(64),
            rx_live: Vec::with_capacity(64),
            faults: cfg.faults,
            fault_state: vec![false; nf],
            onset: vec![f64::NAN; nf],
            hooks: PlantHooks::new(),
            changed: Vec::with_capacity(nf),
            cyl_fuel_base: vec![1.0; spec.n_cyl],
            crank_angle: cfg.crank_angle,
            local: cfg.local,
            local_state: vec![false; nl],
            lever: cfg.lever,
            scn: cfg.scn,
            ecu_t_k: cfg.ecu_t_k,
            p_amb_pa: cfg.p_amb_pa,
            tick_ns,
            truth_every: cfg.rates.0.max(1),
            measured_every: cfg.rates.1.max(1),
            row: Vec::with_capacity(1024),
            line: String::with_capacity(128),
            lamps: (false, false),
            can2_state: [false; 4],
            derating: false,
            shut_down: false,
            outputs,
            icp: cfg.ctx.icp,
            ctx: cfg.ctx,
            thermal: cfg.thermal,
            p_icp_pa: cfg.p_icp_pa,
            last: ecm.last.0,
            omega: ecm.omega,
            sig_egr: cfg.sig_egr,
            vgt_stuck: None,
            egr_stuck: None,
            ipr_stuck: None,
            q_delivered: q0,
            ticks: 0,
            error: None,
            ecm,
        }
    }

    fn event(&mut self, k: u64, kind: &str, source: &str, payload: &str) -> Result<(), RunError> {
        common::log_event(&mut self.outputs, k, self.tick_ns, kind, source, payload)
    }

    fn changed_events(&mut self, k: u64) -> Result<(), RunError> {
        common::log_changed_fault_events(
            &mut self.outputs,
            k,
            self.tick_ns,
            &self.faults,
            &self.fault_state,
            &mut self.changed,
        )
    }

    /// Sensor, code, datalink and engine-3 faults due at tick `k`.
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
                FaultAction::Plant(..)
                | FaultAction::Dtc(..)
                | FaultAction::InjectorResponse(..) => {}
                FaultAction::Sensor(t, sf) => match ramp.and_then(|r| run::sensor_ramped(sf, r)) {
                    Some(s) => self.bank.set_fault(t, &s, true, k)?,
                    None => self.bank.set_fault(t, sf, want, k)?,
                },
                FaultAction::J1587Code(sid, id, fmi, hook) => {
                    let ident = if *sid {
                        Ident::Sid(*id)
                    } else {
                        Ident::Pid(*id)
                    };
                    let ok = match hook {
                        DtcHook::Force => self.ecm.force(ident, *fmi, want),
                        DtcHook::Suppress => self.ecm.suppress(ident, *fmi, want),
                    };
                    if !ok {
                        return Err(RunError::Spec(format!(
                            "unknown DT 466 code {ident:?}.{fmi}"
                        )));
                    }
                }
                FaultAction::J1587(..) | FaultAction::J1587BusOff => {
                    self.link.apply_fault(&f.action, want)?;
                }
                FaultAction::Group(..) | FaultAction::CompetingClaim(..) | FaultAction::BusOff => {
                    if matches!(f.action, FaultAction::BusOff) {
                        self.can_bus_off = want;
                    }
                    common::apply_j1939_fault(&f.action, want, &mut self.node, &mut self.rx_now)?;
                }
            }
            if changed {
                self.fault_state[i] = want;
                common::log_fault_event(&mut self.outputs, k, self.tick_ns, &self.faults[i], want)?;
            }
        }
        for i in 0..self.local.len() {
            let (want, ramp) = self.local[i].at(k);
            let changed = want != self.local_state[i];
            if !changed && ramp.is_none() {
                continue;
            }
            let f = &self.local[i];
            let held = want.then_some(f.value);
            match f.kind {
                Local::VgtStuck => self.vgt_stuck = held,
                Local::EgrStuck => self.egr_stuck = held,
                Local::IprStuck => self.ipr_stuck = held,
                Local::PumpFactor => {
                    let x = match (want, ramp) {
                        (false, _) => 1.0,
                        (true, Some(r)) => 1.0 + r * (f.value - 1.0),
                        (true, None) => f.value,
                    };
                    self.icp.d_pump_m3 = self.ctx.icp.d_pump_m3 * x;
                }
                Local::InjectorOpen(c) => {
                    let bit = 1u8 << c;
                    if want {
                        self.can2.coil_open |= bit;
                    } else {
                        self.can2.coil_open &= !bit;
                    }
                }
                Local::Can2(c) => self.can2.set_fault(c, want),
            }
            if changed {
                self.local_state[i] = want;
                let payload = self.local[i].payload();
                let target = self.local[i].label.1.clone();
                self.event(
                    k,
                    if want { "fault_on" } else { "fault_off" },
                    &target,
                    &payload,
                )?;
            }
        }
        Ok(())
    }

    /// Paces a run on the pseudo-terminal without a live CAN interface in real time.
    fn pace(&mut self, t_s: f64) {
        self.link.pace(t_s, matches!(self.rx, RxSource::Live(_)));
    }

    fn receive(&mut self, k: u64) -> Result<(), RunError> {
        if let Some(late) = common::receive_j1939(
            &mut self.rx,
            &mut self.rx_idx,
            &mut self.rx_now,
            &mut self.rx_live,
            k,
            self.tick_ns,
        )? {
            let p = format!("{{\"lateness_ns\":{late}}}");
            self.event(k, "rt_lateness", "tick", &p)?;
        }
        self.link.receive(k)
    }

    /// The J1587 node: received messages on the log and as `j1587_rx` events (sender MID
    /// and parameter blocks), the node's tick on the ECM's values and code table.
    fn j1587_tick(&mut self, k: u64, t_s: f64) -> Result<(), RunError> {
        let view = self.ecm.j1587_view();
        self.link
            .tick_rx(k, t_s, &view, &mut self.outputs, self.tick_ns)
    }

    /// Sends the J1587 node's output and performs its services.
    fn j1587_send(&mut self, k: u64, t_s: f64) -> Result<(), RunError> {
        let ecm = &mut self.ecm;
        self.link
            .send_and_service(k, t_s, &mut self.outputs, self.tick_ns, |which| {
                ecm.clear(which);
            })
    }

    /// Code, lamp, derate and shutdown events of the ECM's last step.
    fn controller_events(&mut self, k: u64) -> Result<(), RunError> {
        if self.outputs.is_none() {
            return Ok(());
        }
        for i in 0..self.ecm.events.len() {
            let e = self.ecm.events[i];
            let d = &self.ecm.spec.codes[e.code];
            let r = &self.ecm.codes[e.code];
            let name = common::code_name(d.ident, d.fmi);
            let (kind_id, id) = match d.ident {
                Ident::Pid(x) => ("pid", x),
                Ident::Sid(x) => ("sid", x),
            };
            let payload = format!(
                "{{\"dtc\":{},\"{kind_id}\":{id},\"fmi\":{},\"count\":{}}}",
                d.dtc, d.fmi, r.count
            );
            let kind = if e.pending {
                "dtc_pending"
            } else if e.active {
                "dtc_active"
            } else {
                "dtc_healed"
            };
            self.event(k, kind, &name, &payload)?;
        }
        if self.ecm.lamps != self.lamps {
            self.lamps = self.ecm.lamps;
            let p = format!(
                "{{\"amber\":{},\"red\":{}}}",
                u8::from(self.lamps.0),
                u8::from(self.lamps.1)
            );
            self.event(k, "lamp", "ecu", &p)?;
        }
        let derating = self.ecm.fl_factor < 1.0;
        if derating != self.derating {
            self.derating = derating;
            let p = format!("{{\"fl_factor\":{:?}}}", self.ecm.fl_factor);
            self.event(k, "derate", "ecu", &p)?;
        }
        if self.ecm.shut_down && !self.shut_down {
            self.shut_down = true;
            self.event(k, "shutdown", "ecu", "{}")?;
        }
        Ok(())
    }

    fn measured_row(&mut self, k: u64, t_s: f64) {
        let e = &self.ecm;
        let r = &e.readings;
        self.row.clear();
        self.row.push(k as f64);
        self.row.push(t_s);
        for i in 0..Channel::ALL.len() {
            self.row.extend_from_slice(&[
                f64::from(self.inputs.counts[i]),
                r.pins[i],
                r.values[i],
                f64::from(u8::from(!r.ok[i])),
            ]);
        }
        let (o, limit) = e.last;
        let limit = match limit {
            Limit::Demand => 0.0,
            Limit::FullLoad => 1.0,
            Limit::Smoke => 2.0,
            Limit::Zero => 3.0,
        };
        let v = self.can2.view();
        self.row.extend_from_slice(&[
            e.omega,
            o.q_kg,
            self.q_delivered,
            limit,
            1.0 - e.fl_factor,
            o.air.x_vgt,
            o.air.x_egr,
            o.air.ipr_duty,
            o.air.targets.ebp_gauge_pa,
            o.air.targets.icp_pa,
            v.egr_position,
            f64::from(u8::from(v.egr_lost)),
            f64::from(u8::from(v.idm_lost)),
            f64::from(u8::from(e.lamps.0)),
            f64::from(u8::from(e.lamps.1)),
            f64::from(u8::from(e.shut_down)),
        ]);
        for c in &e.codes {
            self.row
                .extend_from_slice(&[f64::from(u8::from(c.active)), f64::from(c.count)]);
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

    /// CAN 2 events of tick `k` at `t_s` (s): a module the ECM stops or starts hearing
    /// (`can2_lost`, `can2_restored`), a module entering or leaving its safe state
    /// (`can2_safe_state`, payload `on`).
    fn can2_events(&mut self, k: u64, t_s: f64) -> Result<(), RunError> {
        let v = self.can2.view();
        let (idm_safe, egr_safe) = self.can2.safe_states(t_s);
        let now = [v.idm_lost, v.egr_lost, idm_safe, egr_safe];
        for (i, &on) in now.iter().enumerate() {
            if on == self.can2_state[i] {
                continue;
            }
            self.can2_state[i] = on;
            let module = if i % 2 == 0 { "idm" } else { "egr_module" };
            let (kind, payload) = match (i < 2, on) {
                (true, true) => ("can2_lost", "{}"),
                (true, false) => ("can2_restored", "{}"),
                (false, true) => ("can2_safe_state", "{\"on\":1}"),
                (false, false) => ("can2_safe_state", "{\"on\":0}"),
            };
            self.event(k, kind, module, payload)?;
        }
        Ok(())
    }

    fn can2_capture(&mut self) -> Result<(), RunError> {
        if let Some(w) = &mut self.can2_log {
            for (t, f) in &self.can2.frames {
                self.line.clear();
                esim_j1939::candump_line(*t, CAN2_IFACE, f, &mut self.line);
                w.write_all(self.line.as_bytes())?;
            }
        }
        Ok(())
    }

    #[allow(clippy::too_many_lines)]
    fn tick(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), RunError> {
        let k = t.k;
        let dt = self.tick_ns as f64 * 1e-9;
        let t_s = k as f64 * dt;
        self.pace(t_s);
        self.apply_faults(k)?;
        let th = t
            .thermal
            .ok_or_else(|| RunError::Spec("engine 3 needs the thermal network".into()))?;
        self.scn.throttle = scenario::pwl(&self.lever, t_s);
        self.scn.ecu_t_k = self.ecu_t_k.unwrap_or(th.t_coolant_k);
        let view = TruthView {
            signals: t.signals,
            t_coolant_k: th.t_coolant_k,
            t_oil_k: th.t_oil_k,
            p_amb_pa: self.p_amb_pa,
            omega_rad_per_s: t.omega,
            phase_rad: t.phase,
            scenario: self.scn,
            rail_set_pa: self.p_icp_pa,
            oil_viscosity_factor: t.sim.air().held().oil_viscosity_ratio,
        };
        self.bank.sample(k, &view, &mut self.inputs);
        // Truth row.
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
                self.p_icp_pa,
                self.q_delivered,
            ]);
            self.bank.truth_row(&mut self.row);
            for &s in &self.fault_state {
                self.row.push(f64::from(u8::from(s)));
            }
            for &s in &self.local_state {
                self.row.push(f64::from(u8::from(s)));
            }
            if let Some(o) = &mut self.outputs {
                o.truth_row(&self.row, log_truth, live_due)?;
            }
        }
        // Receive, ECM, CAN 2.
        self.receive(k)?;
        let link = self.can2.view();
        let out = self.ecm.step(k, &self.inputs, sp.demand, &link);
        let limit = self.ecm.last.1;
        self.last = out;
        self.omega = t.omega;
        let x_valve = t.signals[self.sig_egr];
        self.can2.tick(t_s, &out.can2, x_valve);
        self.can2_capture()?;
        self.can2_events(k, t_s)?;
        self.controller_events(k)?;
        // J1587 (the node reads the published values and the code table).
        self.j1587_tick(k, t_s)?;
        self.j1587_send(k, t_s)?;
        // J1939 with DM1 and DM2.
        for ((st, &v), &err) in self
            .values
            .iter_mut()
            .zip(&self.ecm.published)
            .zip(&self.ecm.published_err)
        {
            *st = if err {
                (0.0, ValueStatus::Error)
            } else if v.is_nan() {
                (0.0, ValueStatus::NotAvailable)
            } else {
                (v, ValueStatus::Valid)
            };
        }
        let rx = std::mem::take(&mut self.rx_now);
        let obd_enabled = self.obd2.is_some();
        {
            let (active, previous, mut lamps) = self.ecm.dm();
            if obd_enabled {
                lamps.mil = u8::from(
                    active
                        .iter()
                        .chain(previous.iter())
                        .any(|d| esim_obd2::Dtc::from_j1939(d.spn, d.fmi).is_emission_related()),
                );
            }
            self.node.tick(
                k,
                &rx,
                &Published {
                    values: &self.values,
                    active,
                    previous,
                    lamps,
                },
                &mut self.out,
            );
        }
        let mut obd_clear = false;
        if let Some(obd) = &mut self.obd2
            && !self.can_bus_off
        {
            let p = &self.ecm.published;
            let err = &self.ecm.published_err;
            let ok = |i: usize| (!err[i] && p[i].is_finite()).then_some(p[i]);
            let bap = ok(12).unwrap_or(self.p_amb_pa);
            let live = esim_obd2::LiveData {
                rpm: ok(0).map(|w| w * 30.0 / std::f64::consts::PI),
                throttle_pct: ok(1).map(|x| x * 100.0),
                load_pct: ok(2).map(|x| x * 100.0),
                map_kpa: ok(4).map(|boost| (boost + bap) * 1e-3),
                ect_c: ok(5).map(|t| t - 273.15),
                iat_c: ok(6).map(|t| t - 273.15),
                eot_c: ok(8).map(|t| t - 273.15),
                battery_v: ok(10),
                bap_kpa: ok(12).map(|v| v * 1e-3),
                rail_p_kpa: ok(13).map(|v| v * 1e-3),
                maf_g_per_s: None,
            };
            let dtc_of = |def: &esim_navistar::spec::CodeDef| {
                let (is_sid, num) = match def.ident {
                    Ident::Pid(n) => (false, n),
                    Ident::Sid(n) => (true, n),
                };
                esim_obd2::Dtc::from_j1587(is_sid, num, def.fmi)
            };
            let confirmed = self
                .ecm
                .spec
                .codes
                .iter()
                .zip(&self.ecm.codes)
                .filter(|&(_, rt)| rt.active || rt.logged)
                .map(|(def, _)| dtc_of(def));
            let pending = self
                .ecm
                .spec
                .codes
                .iter()
                .zip(&self.ecm.codes)
                .filter(|&(_, rt)| rt.pending)
                .map(|(def, _)| dtc_of(def));
            obd_clear = obd.tick_with_dtcs(k, &rx, &live, confirmed, pending, &mut self.out.tx);
        }
        self.cap
            .received(k * self.tick_ns, &rx, &mut self.outputs)?;
        self.rx_now = rx;
        self.rx_now.clear();
        self.cap.release(&self.out, self.tick_ns);
        self.flush_bus((k + 1) * self.tick_ns, false)?;
        let ecm = &mut self.ecm;
        common::handle_j1939_services(
            &self.out.services,
            k,
            self.tick_ns,
            &mut self.outputs,
            |s| match s {
                esim_j1939::Service::ClearActive => ecm.clear_active(),
                esim_j1939::Service::ClearPrevious => ecm.clear(None),
            },
        )?;
        if obd_clear {
            self.ecm.clear_active();
            self.ecm.clear(None);
        }
        common::log_j1939_events(k, self.tick_ns, &self.out.events, &mut self.outputs)?;
        // Measured row.
        let log_measured = k.is_multiple_of(self.measured_every);
        if (log_measured || live_due) && self.outputs.is_some() {
            self.measured_row(k, t_s);
            if let Some(o) = &mut self.outputs {
                o.measured_row(&self.row, log_measured, live_due)?;
            }
        }
        self.ticks = k + 1;
        Ok((out.q_kg, limit))
    }

    /// The actuators, the EGR cooler's coolant, the ICP rail and the injectors before the
    /// plant step of tick `k + 1` (VGT, EGR and ICP design, Section 7, with the IDM and
    /// the EGR drive module between the ECM and the plant).
    fn actuate(&mut self, k: u64, sim: &mut Simulation) -> Result<(), RunError> {
        let t_s = k as f64 * self.tick_ns as f64 * 1e-9;
        let x_vgt = self.vgt_stuck.unwrap_or(self.last.air.x_vgt);
        let x_egr = self.egr_stuck.unwrap_or_else(|| self.can2.egr_drive(t_s));
        sim.set_commands(&[x_vgt, x_egr])
            .map_err(|e| RunError::Spec(format!("actuators: {e}")))?;
        let thermal = &self.thermal;
        let n_rpm = self.omega.max(0.0) * 30.0 / std::f64::consts::PI;
        let mdot_c = self.ctx.egr_coolant_fraction
            * thermal.pump.mdot_kg_per_s(n_rpm)
            * self.hooks.thermal_wear.k_pump;
        let cp_c = thermal.coolant.cp_j_per_kg_k(thermal.thermostat.t_full_k);
        let air = sim.air_mut();
        for i in 0..air.coolant_cooler_holds().len() {
            let h = air.coolant_cooler_holds()[i];
            let c = &mut air.held_mut().coolers[h];
            c.mdot_kg_per_s = mdot_c;
            c.cp_j_per_kg_k = cp_c;
        }
        // The IDM injects its last command, timed on the ICP the ECM sent; an open coil
        // leaves its cylinder without fuel and draws no actuation oil from the ICP rail.
        let (q_idm, p_meas) = self.can2.idm_command(t_s);
        let duty = self.ipr_stuck.unwrap_or(self.last.air.ipr_duty);
        let open = f64::from(self.can2.coil_open.count_ones());
        let live_cyl = (self.ctx.n_cyl - open).max(0.0);
        let draw = {
            let mdot_f = q_idm * live_cyl * self.omega.max(0.0) / (4.0 * std::f64::consts::PI);
            self.icp
                .oil_draw_m3_per_s(mdot_f, self.ctx.rho_fuel_kg_per_m3)
        };
        let f = self
            .icp
            .step(
                self.p_icp_pa,
                self.tick_ns as f64 * 1e-9,
                self.omega,
                duty,
                draw,
            )
            .map_err(|e| RunError::Spec(format!("ICP rail: {e}")))?;
        self.p_icp_pa = f.p_pa;
        let live = live_cyl / self.ctx.n_cyl;
        let q_raw = delivered_fuel_kg(&self.icp, q_idm, f.p_pa, p_meas.max(1.0));
        let held = sim.air_mut().held_mut();
        let w = held.cylinder_wear;
        let q_per_live_cyl = (w.k_inj * q_raw + w.dq_inj_kg).max(0.0);
        let q_mean = live * q_per_live_cyl;
        self.q_delivered = q_mean;
        held.p_acc_w += f.p_drive_w;
        // In crank-angle mode, open coils zero their individual cylinder fuel_factor in
        // before_step_ca; in mean-value mode, scale the lumped cycle fuel by live fraction.
        held.q_fuel_kg = if self.crank_angle {
            q_per_live_cyl
        } else {
            q_mean
        };
        Ok(())
    }

    /// Finishes the buses and the logs; returns the paths written and the live lateness.
    ///
    /// # Errors
    ///
    /// [`RunError`] from the writers or the live bus.
    pub fn finish(mut self) -> Result<run::Finished, RunError> {
        common::finish_links_and_outputs(
            self.error.take(),
            &mut self.cap,
            &mut self.rx,
            &mut self.outputs,
            self.tick_ns,
            |dir, paths| {
                let link_res = self
                    .link
                    .finish(dir.unwrap_or_else(|| std::path::Path::new("")), paths);
                let can2_res = if let Some(mut w) = self.can2_log.take() {
                    w.flush().map(|()| {
                        if let Some(d) = dir {
                            paths.push(d.join("can2.log"));
                        }
                    })
                } else {
                    Ok(())
                };
                link_res?;
                can2_res?;
                Ok(())
            },
        )
    }

    fn keep<T>(&mut self, r: Result<T, RunError>) -> Result<T, BenchError> {
        common::keep_error(&mut self.error, r)
    }
}

impl common::RunHook for Dt466Run {
    fn ticks(&self) -> u64 {
        self.ticks
    }

    fn finish_run(self) -> Result<run::Finished, RunError> {
        self.finish()
    }
}

impl ControlHook for Dt466Run {
    fn command(
        &mut self,
        truth: &TickTruth<'_>,
        sp: &Setpoints,
    ) -> Result<(f64, Limit), BenchError> {
        let r = self.tick(truth, sp);
        self.keep(r)
    }

    fn before_step(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        run::apply_plant_faults(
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

    fn after_inputs(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        let r = self.actuate(k, sim);
        self.keep(r)
    }

    fn before_step_ca(&mut self, k: u64, engine: &mut CaEngine) -> Result<(), BenchError> {
        for (c, &base) in self.cyl_fuel_base.iter().enumerate().take(engine.n_cyl()) {
            let mut f = engine.faults(c);
            f.fuel_factor = base;
            engine.set_faults(c, f);
        }
        let r = run::apply_cylinder_faults(
            &self.faults,
            &mut self.fault_state,
            &mut self.onset,
            k,
            engine,
            &mut self.changed,
        )
        .and_then(|()| self.changed_events(k));
        for c in 0..engine.n_cyl().min(self.cyl_fuel_base.len()) {
            let mut f = engine.faults(c);
            self.cyl_fuel_base[c] = f.fuel_factor;
            if self.can2.coil_open & (1 << c) != 0 {
                f.fuel_factor = 0.0;
                engine.set_faults(c, f);
            }
        }
        self.keep(r)
    }
}

/// The base rating's full-load torque (N m) at `omega` (rad/s): linear between the peak
/// torque and the rated point, held outside.
fn full_load_torque(r: &esim_bench::dt466::Rating, omega: f64) -> f64 {
    let (w_pk, w_r) = (r.omega[Which::Peak.index()], r.omega[Which::Rated.index()]);
    let (t_pk, t_r) = (
        r.torque[Which::Peak.index()],
        r.torque[Which::Rated.index()],
    );
    let s = ((omega - w_pk) / (w_r - w_pk)).clamp(0.0, 1.0);
    t_pk + s * (t_r - t_pk)
}

/// Runs `scenario` (its text and parsed form) on engine 3 and writes the logs into
/// `opts.out`; with `opts.j1708_pty`, the ATA link is also on a pseudo-terminal whose
/// slave device is printed (`j1708 <path>`) before the run starts.
///
/// # Errors
///
/// As [`run_with`].
pub fn run_scenario(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
) -> Result<RunReport, RunError> {
    run_inner(text, scenario, opts, None, true)
}

/// Runs `scenario` on engine 3 with the ATA link also on `pty` when given (the run is then
/// paced in real time).
///
/// # Errors
///
/// [`RunError`] for an invalid scenario or controller description, a start state that
/// does not converge, a live interface that cannot be opened, or a writer error.
#[allow(clippy::too_many_lines)]
pub fn run_with(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
    pty: Option<Pty>,
) -> Result<RunReport, RunError> {
    run_inner(text, scenario, opts, pty, false)
}

#[allow(clippy::too_many_lines)]
fn run_inner(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
    pty: Option<Pty>,
    open_pty_from_opts: bool,
) -> Result<RunReport, RunError> {
    if scenario.aux.wif {
        return Err(RunError::Spec(
            "[aux] wif: the DT 466 water-in-fuel input is not modelled".into(),
        ));
    }
    if scenario.ecu.t_run_s.is_some() {
        return Err(RunError::Spec(
            "[ecu] t_run_s: no run timer on engine 3".into(),
        ));
    }
    let dir = variant_dir(&scenario.variant)?;
    let mut model = EngineModel::load(&dir, &scenario.variant)?;
    crate::build::add_fault_edges(&mut model, &dir)?;
    let n0 = run::rpm(scenario.start.speed_rpm);
    let rs = ratings(&model)?;
    let base = rs
        .first()
        .ok_or_else(|| RunError::Spec("engine 3 has no rating".into()))?;
    let torque0 = scenario.start.fuel_fraction * full_load_torque(base, n0);
    let dt466 = bench_at_level(
        &model,
        0,
        n0,
        torque0,
        scenario.start.cold,
        scenario.run.duration_s,
        scenario.run.level == Level::CrankAngle,
    )?;
    let mut bench = dt466.bench;
    let h = dt466.hook;
    common::apply_scenario_wear(scenario, &dir, bench.sim_mut().air_mut())?;
    let tick_s = bench.sim().settings().tick_s;
    let tick_ns = libm::round(tick_s * 1e9) as u64;
    let mut spec = EcmSpec::build(&model, &dir, tick_s)
        .map_err(|e| RunError::Spec(format!("ECM description: {e}")))?;
    common::configure_sensors(&mut spec.sensor, &scenario.run);
    let e = &scenario.ecu;
    if let Some(p) = &e.protection {
        spec.ewps = match p.as_str() {
            "warning" => Ewps::Warning,
            "protection" => Ewps::Protection,
            x => {
                return Err(RunError::Spec(format!(
                    "the DT 466 EWPS option is warning or protection, not {x:?}"
                )));
            }
        };
    }
    if let Some(sa) = e.source_address {
        spec.j1939.source_address = sa;
    }
    let (faults, local) = resolve_faults(scenario, &spec, bench.sim().air(), tick_s)?;
    let names = bench.sim().air().signal_table().names.clone();
    let sig_egr = names
        .iter()
        .position(|n| n == "egr_valve.x")
        .ok_or_else(|| RunError::Spec("no signal egr_valve.x".into()))?;
    let bank = SensorBank::build(&spec.sensor, &names)?;
    let (w_lo, w_hi) = (spec.gov.omega_low_idle, spec.gov.omega_high_idle);
    let j1587_rx = common::parse_j1587_inputs(scenario, tick_s)?;
    let live = scenario.run.mode == Mode::Realtime || opts.iface.is_some();
    std::fs::create_dir_all(&opts.out)?;
    let rx = common::build_rx_source(scenario, opts, tick_s, tick_ns, live)?;
    let p_amb_pa = model.conditions()?.p_amb_pa;
    let scn = Scn {
        fuel_supply_t_k: scenario.aux.fuel_supply_t_k.unwrap_or(f64::NAN),
        ecu_t_k: scenario.aux.ecu_t_k.unwrap_or(f64::NAN),
        battery_v: scenario.aux.battery_v.unwrap_or(BATTERY_V),
        throttle: 0.0,
        wif: false,
    };
    let rates = (
        scenario.run.truth_every_ticks,
        scenario.run.measured_every_ticks,
    );
    // Columns and outputs.
    let truth_cols = common::build_truth_cols(
        &names,
        &bench.sim().air().signal_table().units,
        &[("icp.p_rail_pa", "Pa"), ("idm.q_delivered_kg", "kg")],
        &bank,
        &faults,
        local.iter().map(|f| f.name.as_str()),
    );
    let measured_cols = Dt466Run::measured_columns(&spec);
    let id = common::build_identity(text, scenario, &model, &dir, tick_s)?;
    let outputs =
        common::create_outputs(opts, &id, &truth_cols, &measured_cols, rates, tick_s, live)?;
    let node = scenario.j1939.node_config(&spec.j1939, scenario.run.seed);
    let q0 = bench.sim().air().held().q_fuel_kg;
    let eot0 = bench.sim().thermal_state().map_or(360.0, |t| t.t_oil_k);
    let x_egr0 = h.out.x_egr;
    let start = (h.air.last.x_vgt, x_egr0, h.air.last.ipr_duty);
    let can2 = Can2::new(
        (spec.can2.1, spec.can2.2, spec.can2.3),
        spec.timeouts_s,
        spec.rho_fuel,
        EcmCommands {
            q_kg: q0,
            eot_k: eot0,
            icp_pa: h.p_icp_pa,
            x_egr: x_egr0,
        },
    )
    .with_bit_rate(spec.can2.0)
    .with_egr_monitor(spec.egr_monitor.0, spec.egr_monitor.1);
    let pedal = scenario.schedule.governor == scenario::GovernorKind::Pedal;
    let mut ecm = Ecm::new(spec, q0, n0, start, e.hours_h * 3600.0);
    ecm.totals.1 = e.revolutions;
    ecm.all_speed_from_aps = !pedal;
    let pty = match pty {
        Some(p) => Some(p),
        None if open_pty_from_opts => common::open_pty(opts)?,
        None => None,
    };
    let cfg = Config {
        faults,
        local,
        rx,
        j1587_rx,
        lever: scenario.schedule.lever.clone(),
        scn,
        ecu_t_k: scenario.aux.ecu_t_k,
        p_amb_pa,
        rates,
        node,
        obd2: common::Obd2Link::from_scenario(
            scenario,
            esim_obd2::EcuName::new("ECM", "NavistarDT466"),
            tick_s,
        ),
        pty,
        j1708_log: Some(File::create(opts.out.join("j1708.log"))?),
        can2_log: Some(File::create(opts.out.join("can2.log"))?),
        ctx: h.ctx,
        thermal: h.thermal,
        p_icp_pa: h.p_icp_pa,
        sig_egr,
        crank_angle: scenario.run.level == Level::CrankAngle,
    };
    let hook = Dt466Run::new(ecm, can2, bank, cfg, Some(outputs));
    let lever = scenario.schedule.lever.clone();
    let sched_section = scenario.schedule.clone();
    let schedule = move |t: f64| Setpoints {
        dyno: common::dyno_setpoint(&sched_section, t),
        demand: if pedal {
            Demand::Pedal(0.0)
        } else {
            Demand::Speed(w_lo + scenario::pwl(&lever, t).clamp(0.0, 1.0) * (w_hi - w_lo))
        },
    };
    common::run_and_finalize(
        &mut bench,
        &schedule,
        scenario.run.duration_s,
        hook,
        opts,
        &id,
    )
}
