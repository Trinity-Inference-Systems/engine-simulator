//! Composed runs of engine 2, the Series 60 DDEC IV (`ddc-s60-*`; DDEC IV design
//! `docs/design/ddec-iv-eui-j1587.md`, sensors design Section 8.1): the bench's plant, the
//! DDEC IV sensor chains and controller (`esim-ddec`) with its unit injectors, codes, lamps
//! and flash codes, the J1587 node on the J1708 link (`j1708.log`, optionally a
//! pseudo-terminal) and the J1939 node with the printed table (no DM1), with the logs of
//! engine 1: `truth.parquet`, `measured.parquet`, `events.parquet`, `datalink_pg.parquet`,
//! `datalink_spn.parquet`, `bus.log`, `rx.log`, `live.jsonl` and `summary.json`.
//!
//! The scenario format is engine 1's. Differences: the governor `pedal` is DDEC IV's
//! limiting-speed governor on the throttle sensor, `all_speed` a variable-speed governor
//! whose set point the lever places between low and high idle; `[ecu] protection` is
//! `warning_only`, `rampdown` or `shutdown`; `[schedule] diag_request` holds the Diagnostic
//! Request Switch; `[[j1587_input]]` scripts client messages. Faults: engine 1's plant,
//! sensor (channels `cts`, `ots`, `fts`, `ats`, `tbs`, `ops`, `tps`, `bat`, wheel `trs`)
//! and J1939 datalink hooks, plus layer `injector` (target the cylinder 1–6, hook
//! `response_factor`: the solenoid response time over the nominal) and layer `ecu` with
//! target `p<PID>.<FMI>` or `s<SID>.<FMI>` and hook `force`.

use std::fs::File;

use esim_bench::bench::{ControlHook, Setpoints, TickTruth};
use esim_bench::duty::bench_at_level;
use esim_bench::model::variant_dir;
use esim_bench::{BenchError, EngineModel};
use esim_cycle::CaEngine;
use esim_ddec::spec::{CHANNELS, Channel, DdecSpec, Protection};
use esim_ddec::{Ddec, Switches};
use esim_ecu::control::{Demand, Limit};
use esim_engine::Simulation;
use esim_j1587::{Ident, Message, Pty};
use esim_j1939::{CanFrame, Lamps, Node, NodeConfig, NodeOutput, Published, ValueStatus};
use esim_sensor::{EcuInputs, Scenario as Scn, SensorBank, TruthView};

use crate::common::{self, J1708Link};
use crate::error::RunError;
use crate::run::{
    self, DtcHook, FaultAction, J1939Capture, Outputs, PlantHooks, RxSource, ScheduledFault,
};
use crate::scenario::{self, Level, Mode, Scenario};
use crate::{RunOptions, RunReport};

/// Battery voltage of a run without `[aux] battery_v` (V), inside the 11–14 V the
/// controller reads as normal (`ecu.supply_voltage`).
const BATTERY_V: f64 = 14.0;

/// Resolves the scenario's faults on engine 2.
///
/// # Errors
///
/// [`RunError::Spec`] for an unknown layer, target or hook, or a schedule error.
fn resolve_faults(
    s: &Scenario,
    spec: &DdecSpec,
    air: &esim_engine::AirPath,
    tick_s: f64,
) -> Result<Vec<ScheduledFault>, RunError> {
    let mut out = Vec::with_capacity(s.fault.len());
    for (i, f) in s.fault.iter().enumerate() {
        let bad = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
        let action = match f.layer.as_str() {
            "injector" => {
                let c = f
                    .target
                    .parse::<usize>()
                    .ok()
                    .filter(|c| (1..=spec.n_cyl).contains(c))
                    .ok_or_else(|| bad(&format!("no injector {:?}", f.target)))?;
                if f.hook != "response_factor" {
                    return Err(bad("the injector hook is response_factor"));
                }
                if !(f.value.is_finite() && f.value > 0.0) {
                    return Err(bad("a response factor is positive"));
                }
                FaultAction::InjectorResponse(c - 1, f.value)
            }
            "ecu" => common::resolve_j1587_code_fault(i, f, |ident, fmi| {
                spec.codes.iter().any(|c| c.ident == ident && c.fmi == fmi)
            })?,
            "j1587" => common::resolve_j1587_fault(i, f)?,
            "sensor" if !CHANNELS.contains(&f.target.as_str()) && f.target != "trs" => {
                return Err(bad(&format!("no sensor channel {:?}", f.target)));
            }
            _ => {
                let alt = esim_sensor::Transfer::Thermistor(spec.alt_thermistor.clone());
                crate::resolve_fault(i, f, s.run.level, Some(&alt), air, spec.n_cyl)?
            }
        };
        if let FaultAction::Dtc(..) = action {
            return Err(bad("DDEC IV codes are p<PID>.<FMI> or s<SID>.<FMI>"));
        }
        out.push(crate::schedule_fault(i, f, action, tick_s)?);
    }
    Ok(out)
}

/// Settings of the hook from the scenario.
struct Config {
    faults: Vec<ScheduledFault>,
    rx: RxSource,
    j1587_rx: Vec<(u64, Message)>,
    diag: Vec<[f64; 2]>,
    lever: Vec<[f64; 2]>,
    scn: Scn,
    ecu_t_k: Option<f64>,
    p_amb_pa: f64,
    rates: (u64, u64),
    node: NodeConfig,
    obd2: Option<common::Obd2Link>,
    pty: Option<Pty>,
    j1708_log: Option<File>,
}

/// The controller, its datalinks and the logs in the bench loop.
pub struct S60Hook {
    /// The controller.
    pub ddec: Ddec,
    bank: SensorBank,
    inputs: EcuInputs,
    link: J1708Link,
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
    eui_factors: Vec<f64>,
    diag: Vec<[f64; 2]>,
    lever: Vec<[f64; 2]>,
    scn: Scn,
    /// Controller temperature of the scenario; the coolant temperature when absent.
    ecu_t_k: Option<f64>,
    p_amb_pa: f64,
    tick_ns: u64,
    truth_every: u64,
    measured_every: u64,
    row: Vec<f64>,
    lamps: (bool, bool),
    derating: bool,
    shut_down: bool,
    outputs: Option<Outputs>,
    /// Ticks completed.
    pub ticks: u64,
    error: Option<RunError>,
}

impl S60Hook {
    /// The measured columns: per channel the ADC count, pin voltage, processed value and
    /// status (0 in range, 1 out of range and substituted); the controller's speed, fuel
    /// command and delivery, limit, protection derate, lamps and shutdown; per code its
    /// state and occurrence count.
    fn measured_columns(spec: &DdecSpec) -> Vec<(String, &'static str, bool)> {
        let units = ["K", "K", "K", "K", "Pa", "Pa", "1", "V", "V"];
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
            ("ecu.lamp_sel", "1", true),
            ("ecu.lamp_cel", "1", true),
            ("ecu.shutdown", "1", true),
        ] {
            v.push((n.to_string(), u, int));
        }
        for c in &spec.codes {
            let n = common::code_name(c.ident, c.fmi).replace('.', "_");
            v.push((format!("code.{n}.state"), "1", true));
            v.push((format!("code.{n}.count"), "count", true));
        }
        v
    }

    fn new(
        ddec: Ddec,
        bank: SensorBank,
        cfg: Config,
        outputs: Option<Outputs>,
    ) -> Result<Self, RunError> {
        let spec = &ddec.spec;
        let mut j1587 = esim_j1587::Node::new(spec.j1587.clone()).with_seed(cfg.node.seed);
        j1587.set_descriptions(
            spec.codes
                .iter()
                .map(|c| (c.ident, c.fmi, c.text.clone()))
                .collect(),
        );
        let n = spec.sensor.channels.len();
        let nf = cfg.faults.len();
        let tick_ns = libm::round(spec.tick_s * 1e9) as u64;
        let nq = esim_ddec::spec::QUANTITIES.len();
        Ok(Self {
            bank,
            inputs: EcuInputs::new(n),
            link: J1708Link::new(j1587, cfg.j1587_rx, cfg.pty, cfg.j1708_log),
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
            eui_factors: vec![1.0; spec.n_cyl],
            diag: cfg.diag,
            lever: cfg.lever,
            scn: cfg.scn,
            ecu_t_k: cfg.ecu_t_k,
            p_amb_pa: cfg.p_amb_pa,
            tick_ns,
            truth_every: cfg.rates.0.max(1),
            measured_every: cfg.rates.1.max(1),
            row: Vec::with_capacity(1024),
            lamps: (false, false),
            derating: false,
            shut_down: false,
            outputs,
            ticks: 0,
            error: None,
            ddec,
        })
    }

    fn event(&mut self, k: u64, kind: &str, source: &str, payload: &str) -> Result<(), RunError> {
        common::log_event(&mut self.outputs, k, self.tick_ns, kind, source, payload)
    }

    fn fault_event(&mut self, k: u64, i: usize, on: bool) -> Result<(), RunError> {
        common::log_fault_event(&mut self.outputs, k, self.tick_ns, &self.faults[i], on)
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

    /// Sensor, injector, code and datalink faults due at tick `k`.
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
                FaultAction::Plant(..) | FaultAction::Dtc(..) => {}
                FaultAction::Sensor(t, sf) => {
                    let target = if t == "trs" { "crank" } else { t.as_str() };
                    match ramp.and_then(|r| run::sensor_ramped(sf, r)) {
                        Some(s) => self.bank.set_fault(target, &s, true, k)?,
                        None => self.bank.set_fault(target, sf, want, k)?,
                    }
                }
                FaultAction::InjectorResponse(c, x) => {
                    let factor = match (want, ramp) {
                        (false, _) => 1.0,
                        (true, Some(r)) => 1.0 + r * (x - 1.0),
                        (true, None) => *x,
                    };
                    let nominal = self.ddec.injectors.t_nominal_s;
                    self.ddec.injectors.actual_s[*c] = nominal * factor;
                }
                FaultAction::J1587Code(sid, id, fmi, hook) => {
                    let ident = if *sid {
                        Ident::Sid(*id)
                    } else {
                        Ident::Pid(*id)
                    };
                    match hook {
                        DtcHook::Force => {
                            self.ddec.force(ident, *fmi, want);
                        }
                        DtcHook::Suppress => {
                            self.ddec.suppress(ident, *fmi, want);
                        }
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
                self.fault_event(k, i, want)?;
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

    /// The J1587 node: received messages on the log, services, transmissions.
    fn j1587_tick(&mut self, k: u64, t_s: f64) -> Result<(), RunError> {
        {
            let view = self.ddec.j1587_view();
            self.link
                .tick_rx(k, t_s, &view, &mut self.outputs, self.tick_ns)?;
        }
        let ddec = &mut self.ddec;
        self.link
            .send_and_service(k, t_s, &mut self.outputs, self.tick_ns, |which| {
                ddec.clear(which);
            })
    }

    /// Code, lamp and protection events of the controller's last step.
    fn controller_events(&mut self, k: u64) -> Result<(), RunError> {
        if self.outputs.is_none() {
            return Ok(());
        }
        for i in 0..self.ddec.events.len() {
            let e = self.ddec.events[i];
            let d = &self.ddec.spec.codes[e.code];
            let r = &self.ddec.codes[e.code];
            let name = common::code_name(d.ident, d.fmi);
            let (kind_id, id) = match d.ident {
                Ident::Pid(x) => ("pid", x),
                Ident::Sid(x) => ("sid", x),
            };
            let payload = format!(
                "{{\"{kind_id}\":{id},\"fmi\":{},\"flash\":{},\"count\":{}}}",
                d.fmi, d.flash, r.count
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
        if self.ddec.lamps != self.lamps {
            self.lamps = self.ddec.lamps;
            let p = format!(
                "{{\"sel\":{},\"cel\":{}}}",
                u8::from(self.lamps.0),
                u8::from(self.lamps.1)
            );
            self.event(k, "lamp", "ecu", &p)?;
        }
        let derating = self.ddec.fl_factor < 1.0;
        if derating != self.derating {
            self.derating = derating;
            let target = if derating {
                1.0 - self.ddec.spec.rampdown.1
            } else {
                0.0
            };
            self.event(k, "derate", "ecu", &format!("{{\"target\":{target:?}}}"))?;
        }
        if self.ddec.shut_down && !self.shut_down {
            self.shut_down = true;
            self.event(k, "shutdown", "ecu", "{}")?;
        }
        Ok(())
    }

    fn measured_row(&mut self, k: u64, t_s: f64, q_delivered: f64) {
        let d = &self.ddec;
        let r = &d.readings;
        let values = [
            r.coolant_k,
            r.oil_k,
            r.fuel_k,
            r.air_k,
            r.boost_pa,
            r.oil_pa,
            r.throttle,
            r.battery_v,
            r.sup1_v,
        ];
        self.row.clear();
        self.row.push(k as f64);
        self.row.push(t_s);
        for (i, &value) in values.iter().enumerate() {
            let v = r.pins[i];
            let ok = v >= d.spec.fault_v.0 && v <= d.spec.fault_v.1;
            // The battery and internal supply monitors have no range check.
            let status = if ok || i == Channel::Battery as usize || i == Channel::Sup1 as usize {
                0.0
            } else {
                1.0
            };
            self.row
                .extend_from_slice(&[f64::from(self.inputs.counts[i]), v, value, status]);
        }
        let limit = match d.last.1 {
            Limit::Demand => 0.0,
            Limit::FullLoad => 1.0,
            Limit::Smoke => 2.0,
            Limit::Zero => 3.0,
        };
        self.row.extend_from_slice(&[
            d.omega,
            d.last.0,
            q_delivered,
            limit,
            1.0 - d.fl_factor,
            f64::from(u8::from(d.lamps.0)),
            f64::from(u8::from(d.lamps.1)),
            f64::from(u8::from(d.shut_down)),
        ]);
        for c in &d.codes {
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

    fn tick(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), RunError> {
        let k = t.k;
        let dt = self.tick_ns as f64 * 1e-9;
        let t_s = k as f64 * dt;
        self.pace(t_s);
        self.apply_faults(k)?;
        // Sensors at t_k.
        let th = t
            .thermal
            .ok_or_else(|| RunError::Spec("engine 2 needs the thermal network".into()))?;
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
            rail_set_pa: 0.0,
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
            ]);
            self.bank.truth_row(&mut self.row);
            for &s in &self.fault_state {
                self.row.push(f64::from(u8::from(s)));
            }
            if let Some(o) = &mut self.outputs {
                o.truth_row(&self.row, log_truth, live_due)?;
            }
        }
        // Receive, controller.
        self.receive(k)?;
        let sw = Switches {
            diag_request: self.diag.iter().any(|w| t_s >= w[0] && t_s < w[1]),
        };
        let q = self.ddec.step(k, &self.inputs, sw, sp.demand);
        let limit = self.ddec.last.1;
        self.ddec.injectors.per_cylinder_factors(
            self.ddec.last.0,
            self.ddec.omega,
            &mut self.eui_factors,
        );
        self.controller_events(k)?;
        // J1587.
        self.j1587_tick(k, t_s)?;
        // J1939: the printed table, no DM1.
        for ((st, &v), &err) in self
            .values
            .iter_mut()
            .zip(&self.ddec.published)
            .zip(&self.ddec.published_err)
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
        // DDEC IV's printed J1939 PGN table (7SA742 p.566–584) has no DM1/DM2 groups
        // (faults go over J1587 PID 194, flash codes, and optional OBD-II), so active/previous
        // lists stay empty here, while Published::lamps still carries the live DDEC IV lamp
        // states (Stop Engine = red, Check Engine = amber, MIL synced with OBD-II when enabled).
        let has_emission_confirmed = self
            .ddec
            .spec
            .codes
            .iter()
            .zip(&self.ddec.codes)
            .filter(|&(_, rt)| rt.active || rt.logged)
            .any(|(def, _)| {
                let (is_sid, num) = match def.ident {
                    Ident::Pid(n) => (false, n),
                    Ident::Sid(n) => (true, n),
                };
                esim_obd2::Dtc::from_j1587(is_sid, num, def.fmi).is_emission_related()
            });
        let dm1_lamps = Lamps {
            mil: if self.obd2.is_some() {
                u8::from(has_emission_confirmed)
            } else {
                3
            },
            rsl: u8::from(self.ddec.lamps.0),
            awl: u8::from(self.ddec.lamps.1),
            ..Lamps::default()
        };
        self.node.tick(
            k,
            &rx,
            &Published {
                values: &self.values,
                active: &[],
                previous: &[],
                lamps: dm1_lamps,
            },
            &mut self.out,
        );
        let ddec = &mut self.ddec;
        common::handle_j1939_services(
            &self.out.services,
            k,
            self.tick_ns,
            &mut self.outputs,
            |s| match s {
                esim_j1939::Service::ClearPrevious => ddec.clear(None),
                esim_j1939::Service::ClearActive => ddec.clear_active(),
            },
        )?;
        if let Some(obd) = &mut self.obd2
            && !self.can_bus_off
        {
            let p = &self.ddec.published;
            let err = &self.ddec.published_err;
            let ok = |i: usize| (!err[i] && p[i].is_finite()).then_some(p[i]);
            let live = esim_obd2::LiveData {
                rpm: ok(0).map(|w| w * 30.0 / std::f64::consts::PI),
                throttle_pct: ok(1).map(|x| x * 100.0),
                load_pct: ok(2).map(|x| x * 100.0),
                map_kpa: ok(4).map(|boost| (boost + self.ddec.spec.boost_range.0) * 1e-3),
                ect_c: ok(5).map(|t| t - 273.15),
                iat_c: ok(6).map(|t| t - 273.15),
                eot_c: ok(7).map(|t| t - 273.15),
                battery_v: ok(9),
                bap_kpa: ok(11).map(|v| v * 1e-3),
                ..esim_obd2::LiveData::default()
            };
            let dtc_of = |def: &esim_ddec::spec::CodeDef| {
                let (is_sid, num) = match def.ident {
                    Ident::Pid(n) => (false, n),
                    Ident::Sid(n) => (true, n),
                };
                esim_obd2::Dtc::from_j1587(is_sid, num, def.fmi)
            };
            let confirmed = self
                .ddec
                .spec
                .codes
                .iter()
                .zip(&self.ddec.codes)
                .filter(|&(_, rt)| rt.active || rt.logged)
                .map(|(def, _)| dtc_of(def));
            let pending = self
                .ddec
                .spec
                .codes
                .iter()
                .zip(&self.ddec.codes)
                .filter(|&(_, rt)| rt.pending)
                .map(|(def, _)| dtc_of(def));
            if obd.tick_with_dtcs(k, &rx, &live, confirmed, pending, &mut self.out.tx) {
                self.ddec.clear_active();
                self.ddec.clear(None);
            }
        }
        self.cap
            .received(k * self.tick_ns, &rx, &mut self.outputs)?;
        self.rx_now = rx;
        self.rx_now.clear();
        self.cap.release(&self.out, self.tick_ns);
        self.flush_bus((k + 1) * self.tick_ns, false)?;
        common::log_j1939_events(k, self.tick_ns, &self.out.events, &mut self.outputs)?;
        // Measured row.
        let log_measured = k.is_multiple_of(self.measured_every);
        if (log_measured || live_due) && self.outputs.is_some() {
            self.measured_row(k, t_s, q);
            if let Some(o) = &mut self.outputs {
                o.measured_row(&self.row, log_measured, live_due)?;
            }
        }
        self.ticks = k + 1;
        Ok((q, limit))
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
                self.link
                    .finish(dir.unwrap_or_else(|| std::path::Path::new("")), paths)
            },
        )
    }

    fn keep<T>(&mut self, r: Result<T, RunError>) -> Result<T, BenchError> {
        common::keep_error(&mut self.error, r)
    }
}

impl common::RunHook for S60Hook {
    fn ticks(&self) -> u64 {
        self.ticks
    }

    fn finish_run(self) -> Result<run::Finished, RunError> {
        self.finish()
    }
}

impl ControlHook for S60Hook {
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
            f.fuel_factor *= self.eui_factors[c];
            engine.set_faults(c, f);
        }
        self.keep(r)
    }
}

/// Runs `scenario` (its text and parsed form) on engine 2 and writes the logs into
/// `opts.out`; with `opts.j1708_pty`, the J1708 link is also on a pseudo-terminal whose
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

/// Runs `scenario` on engine 2 with the J1708 link also on `pty` when given (the run is
/// then paced in real time).
///
/// # Errors
///
/// [`RunError`] for an invalid scenario or controller description, a start state that
/// does not converge, a live interface that cannot be opened, or a writer error.
pub fn run_with(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
    pty: Option<Pty>,
) -> Result<RunReport, RunError> {
    run_inner(text, scenario, opts, pty, false)
}

fn run_inner(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
    pty: Option<Pty>,
    open_pty_from_opts: bool,
) -> Result<RunReport, RunError> {
    let dir = variant_dir(&scenario.variant)?;
    let mut model = EngineModel::load(&dir, &scenario.variant)?;
    crate::build::add_fault_edges(&mut model, &dir)?;
    let n0 = run::rpm(scenario.start.speed_rpm);
    let ctrl_p = esim_bench::controller::controller_params(&model, 1.0e-3)?;
    let q0 = scenario.start.fuel_fraction
        * esim_ecu::control::Controller::new(ctrl_p, 0.0).full_load_fuel(n0);
    let (mut bench, _) = bench_at_level(
        &model,
        n0,
        q0,
        scenario.start.cold,
        scenario.run.duration_s,
        scenario.run.level == Level::CrankAngle,
    )?;
    common::apply_scenario_wear(scenario, &dir, bench.sim_mut().air_mut())?;
    let tick_s = bench.sim().settings().tick_s;
    let tick_ns = libm::round(tick_s * 1e9) as u64;
    let mut spec = DdecSpec::build(&model, &dir, tick_s)?;
    common::configure_sensors(&mut spec.sensor, &scenario.run);
    let e = &scenario.ecu;
    if let Some(p) = &e.protection {
        spec.protection = match p.as_str() {
            "warning_only" => Protection::WarningOnly,
            "rampdown" => Protection::Rampdown,
            "shutdown" => Protection::Shutdown,
            x => {
                return Err(RunError::Spec(format!(
                    "DDEC IV protection is warning_only, rampdown or shutdown, not {x:?}"
                )));
            }
        };
    }
    if let Some(sa) = e.source_address {
        spec.j1939.source_address = sa;
    }
    if e.t_run_s.is_some() {
        return Err(RunError::Spec(
            "[ecu] t_run_s: DDEC IV has no run timer input".into(),
        ));
    }
    if scenario.aux.wif {
        return Err(RunError::Spec(
            "[aux] wif: DDEC IV has no water-in-fuel input".into(),
        ));
    }
    let faults = resolve_faults(scenario, &spec, bench.sim().air(), tick_s)?;
    let names = bench.sim().air().signal_table().names.clone();
    let bank = SensorBank::build(&spec.sensor, &names)?;
    // Governor: the limiting-speed governor on the throttle sensor, or a variable-speed
    // governor whose set point the lever places between low and high idle.
    let (w_lo, w_hi) = (spec.ctrl.omega_low_idle, spec.ctrl.omega_high_idle);
    let j1587_rx = common::parse_j1587_inputs(scenario, tick_s)?;
    let live = scenario.run.mode == Mode::Realtime || opts.iface.is_some();
    std::fs::create_dir_all(&opts.out)?;
    let rx = common::build_rx_source(scenario, opts, tick_s, tick_ns, live)?;
    let p_amb_pa = model.conditions()?.p_amb_pa;
    let scn = Scn {
        fuel_supply_t_k: scenario
            .aux
            .fuel_supply_t_k
            .unwrap_or(spec.substitutes_k[2]),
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
        &[],
        &bank,
        &faults,
        std::iter::empty(),
    );
    let measured_cols = S60Hook::measured_columns(&spec);
    let id = common::build_identity(text, scenario, &model, &dir, tick_s)?;
    let outputs =
        common::create_outputs(opts, &id, &truth_cols, &measured_cols, rates, tick_s, live)?;
    let j1708_log = Some(File::create(opts.out.join("j1708.log"))?);
    let pty = match pty {
        Some(p) => Some(p),
        None if open_pty_from_opts => common::open_pty(opts)?,
        None => None,
    };
    let node = scenario.j1939.node_config(&spec.j1939, scenario.run.seed);
    let mut ddec = Ddec::new(spec, q0, n0, e.hours_h * 3600.0);
    ddec.totals.1 = e.revolutions;
    let pedal = scenario.schedule.governor == scenario::GovernorKind::Pedal;
    ddec.all_speed_from_tps = !pedal;
    let cfg = Config {
        faults,
        rx,
        j1587_rx,
        diag: scenario.schedule.diag_request.clone(),
        lever: scenario.schedule.lever.clone(),
        scn,
        ecu_t_k: scenario.aux.ecu_t_k,
        p_amb_pa,
        rates,
        node,
        obd2: common::Obd2Link::from_scenario(
            scenario,
            esim_obd2::EcuName::new("ECM", "DdcS60Ddec4"),
            tick_s,
        ),
        pty,
        j1708_log,
    };
    let hook = S60Hook::new(ddec, bank, cfg, Some(outputs))?;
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
