//! Shared runtime helpers for composed scenario runs across Engine 1 (Deere 4045),
//! Engine 2 (Series 60 DDEC IV) and Engine 3 (Navistar DT 466): J1939/J1708 input parsing,
//! run identity and report finalization, shared datalink fault resolution and dispatch,
//! and the J1708/J1587 link driver (capture, pacing, pseudo-terminal, and zero-alloc
//! periodic fault hooks).

use std::fmt::Write as _;
use std::fs::File;
use std::io::Write as _;
use std::path::{Path, PathBuf};

use esim_bench::{Bench, BenchError, ControlHook, EngineModel, Schedule};
use esim_ecu::Protection;
use esim_j1587::{Bus, Ident, Message, PidFault, Pty, Service as J1587Service};
use esim_j1939::{CanFrame, Node, Service as J1939Service, TxFrame};
use esim_obd2::{
    Addressing, Dtc as Obd2Dtc, EcuName, LiveData, Node as Obd2Node, NodeConfig as Obd2Config,
    VehicleInfo,
};
use esim_sensor::{Scenario as Scn, SensorBank, SensorSpec};
use sha2::{Digest, Sha256};

use crate::build::EngineIo;
use crate::error::RunError;
use crate::run::{
    self, DtcHook, FaultAction, Identity, J1939Capture, Outputs, RxSource, ScheduledFault,
};
use crate::scenario::{self, AuxSection, EcuSection, FaultSection, RunSection, Scenario};
use crate::{LIVE_PERIOD_S, RunOptions, RunReport};

/// Parses a hex byte string (whitespace ignored) into bytes.
pub(crate) fn parse_hex(s: &str) -> Option<Vec<u8>> {
    let s: String = s.chars().filter(|c| !c.is_whitespace()).collect();
    if !s.len().is_multiple_of(2) {
        return None;
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(s.get(i..i + 2)?, 16).ok())
        .collect()
}

/// The event-log name of a J1587 code: `p110.3`, `s3.0`.
pub(crate) fn code_name(ident: Ident, fmi: u8) -> String {
    match ident {
        Ident::Pid(x) => format!("p{x}.{fmi}"),
        Ident::Sid(x) => format!("s{x}.{fmi}"),
    }
}

/// Parses `p<PID>.<FMI>` or `s<SID>.<FMI>` into `(is_sid, number, fmi)`.
pub(crate) fn parse_code(target: &str) -> Option<(bool, u8, u8)> {
    let (kind, rest) = target.split_at_checked(1)?;
    let sid = match kind {
        "p" => false,
        "s" => true,
        _ => return None,
    };
    let (id, fmi) = rest.split_once('.')?;
    Some((sid, id.parse().ok()?, fmi.parse().ok()?))
}

/// Opens a J1708 pseudo-terminal if requested by `opts`, announcing its slave path.
pub(crate) fn open_pty(opts: &RunOptions) -> Result<Option<Pty>, RunError> {
    if !opts.j1708_pty {
        return Ok(None);
    }
    let p = Pty::open()?;
    println!("j1708 {}", p.slave_path().display());
    std::io::stdout().flush()?;
    Ok(Some(p))
}

/// Parses scripted `[[j1587_input]]` messages from `scenario`, sorted by tick.
pub(crate) fn parse_j1587_inputs(
    scenario: &Scenario,
    tick_s: f64,
) -> Result<Vec<(u64, Message)>, RunError> {
    let mut out = Vec::with_capacity(scenario.j1587_input.len());
    for m in &scenario.j1587_input {
        let bytes = parse_hex(&m.hex)
            .ok_or_else(|| RunError::Spec(format!("j1587_input {:?} is not hex", m.hex)))?;
        let msg = Message::parse(&bytes)
            .map_err(|e| RunError::Spec(format!("j1587_input {:?}: {e}", m.hex)))?;
        out.push((libm::round(m.t_s / tick_s) as u64, msg));
    }
    out.sort_by_key(|r| r.0);
    Ok(out)
}

/// Builds the J1939 receive source (live SocketCAN, replay journal, or scripted frames).
pub(crate) fn build_rx_source(
    scenario: &Scenario,
    opts: &RunOptions,
    tick_s: f64,
    tick_ns: u64,
    live: bool,
) -> Result<RxSource, RunError> {
    if live {
        let iface = opts
            .iface
            .clone()
            .ok_or_else(|| RunError::Spec("a real-time run needs --iface".into()))?;
        std::fs::create_dir_all(&opts.out)?;
        Ok(RxSource::Live(Box::new(esim_bus::LiveBus::open(
            &iface,
            &opts.out.join("rx.log"),
            run::IFACE,
        )?)))
    } else if let Some(j) = &opts.replay {
        Ok(RxSource::Script(run::parse_journal(
            &std::fs::read_to_string(j)?,
            tick_ns,
        )))
    } else {
        let mut v = Vec::new();
        for b in &scenario.bus_input {
            let line = format!("(0.000000) x {}", b.frame);
            let (_, _, f) = esim_j1939::parse_candump_line(&line)
                .ok_or_else(|| RunError::Spec(format!("bus_input frame {:?}", b.frame)))?;
            v.push(((b.t_s / tick_s + 1e-9).floor() as u64, f));
        }
        v.sort_by_key(|x| x.0);
        Ok(RxSource::Script(v))
    }
}

/// Applies scenario seed, tolerance, and noise switches to `sensors`.
pub(crate) fn configure_sensors(sensors: &mut SensorSpec, run: &RunSection) {
    sensors.seed = run.seed;
    sensors.tolerance_on = run.tolerance;
    if !run.noise {
        for c in &mut sensors.channels {
            c.noise_v = 0.0;
        }
    }
}

/// Applies Engine 1 / IT4 `[ecu]` overrides (protection, source address, run timer, totals).
pub(crate) fn apply_deere_ecu_settings(io: &mut EngineIo, e: &EcuSection) -> Result<(), RunError> {
    if let Some(p) = &e.protection {
        io.ecu.diag.protection = match p.as_str() {
            "none" => Protection::None,
            "derate" => Protection::Derate,
            "derate_shutdown" => Protection::DerateShutdown,
            x => return Err(RunError::Spec(format!("protection {x:?}"))),
        };
    }
    if let Some(sa) = e.source_address {
        io.set.source_address = sa;
    }
    if let Some(t) = e.t_run_s {
        io.ecu.t_run_start_s = Some(t);
    }
    io.ecu.totals_start = (e.hours_h * 3600.0, e.revolutions);
    Ok(())
}

/// Builds the sensor [`Scn`] for Engine 1 / IT4 from `[aux]` overrides and IO defaults.
pub(crate) fn deere_aux_scenario(aux: &AuxSection, defaults: (f64, f64, f64)) -> Scn {
    let (t_fuel, t_ecu, v_bat) = defaults;
    Scn {
        fuel_supply_t_k: aux.fuel_supply_t_k.unwrap_or(t_fuel),
        ecu_t_k: aux.ecu_t_k.unwrap_or(t_ecu),
        battery_v: aux.battery_v.unwrap_or(v_bat),
        throttle: 0.0,
        wif: aux.wif,
    }
}

/// Builds the `truth.parquet` column list: plant signals, base crank/thermal/dyno columns,
/// optional engine-specific truth columns, sensor-bank truth columns, shared fault flags,
/// and optional engine-local fault flags.
pub(crate) fn build_truth_cols<'a>(
    names: &[String],
    units: &[&'static str],
    extra_truth: &[(&str, &'static str)],
    bank: &SensorBank,
    faults: &[ScheduledFault],
    extra_fault_names: impl IntoIterator<Item = &'a str>,
) -> Vec<(String, &'static str)> {
    let mut truth_cols: Vec<(String, &'static str)> =
        names.iter().cloned().zip(units.iter().copied()).collect();
    for (n, u) in [
        ("crank.omega_rad_per_s", "rad/s"),
        ("thermal.t_coolant_k", "K"),
        ("thermal.t_oil_k", "K"),
        ("thermal.t_metal_k", "K"),
        ("dyno.torque_n_m", "N m"),
    ]
    .into_iter()
    .chain(extra_truth.iter().copied())
    {
        truth_cols.push((n.to_string(), u));
    }
    truth_cols.extend(bank.truth_columns(units));
    for f in faults {
        truth_cols.push((f.name.clone(), "1"));
    }
    for name in extra_fault_names {
        truth_cols.push((name.to_string(), "1"));
    }
    truth_cols
}

/// Creates the run's Parquet/text outputs and attaches `live.jsonl` when `opts.live` is set.
pub(crate) fn create_outputs(
    opts: &RunOptions,
    id: &Identity,
    truth_cols: &[(String, &str)],
    measured_cols: &[(String, &str, bool)],
    rates: (u64, u64),
    tick_s: f64,
    live_bus: bool,
) -> Result<Outputs, RunError> {
    let mut outputs = Outputs::create(&opts.out, id, truth_cols, measured_cols, rates, !live_bus)?;
    if opts.live {
        let every = (libm::round(LIVE_PERIOD_S / tick_s) as u64).max(1);
        outputs = outputs.with_live(every, tick_s, truth_cols, measured_cols)?;
    }
    Ok(outputs)
}

/// Builds the run [`Identity`] block written to `summary.json` and parquet metadata.
pub(crate) fn build_identity(
    text: &str,
    scenario: &Scenario,
    model: &EngineModel,
    dir: &Path,
    tick_s: f64,
) -> Result<Identity, RunError> {
    Ok(Identity {
        scenario_hash: Sha256::digest(text.as_bytes())
            .iter()
            .map(|b| format!("{b:02x}"))
            .collect(),
        seed: scenario.run.seed,
        params_hash: model.params.hash(),
        sidecars_hash: crate::sidecars_hash(dir, &scenario.variant)?,
        integrator: crate::integrator_name(scenario.run.level),
        tick_s,
    })
}

/// Stores a hook [`RunError`] in `slot` and returns a [`BenchError`] so the bench stops
/// cleanly and `finish()` surfaces the original [`RunError`].
pub(crate) fn keep_error<T>(
    slot: &mut Option<RunError>,
    r: Result<T, RunError>,
) -> Result<T, BenchError> {
    r.map_err(|e| {
        let msg = e.to_string();
        *slot = Some(e);
        BenchError::Derivation(msg)
    })
}

/// Finishes J1939 capture, live CAN bus, and primary `outputs`, invoking `finish_extra` so
/// engine-specific sidecar logs (`j1708.log`, `can2.log`) are flushed before propagating any
/// `prior_err` or teardown error.
pub(crate) fn finish_links_and_outputs(
    prior_err: Option<RunError>,
    cap: &mut J1939Capture,
    rx: &mut RxSource,
    outputs: &mut Option<Outputs>,
    tick_ns: u64,
    finish_extra: impl FnOnce(Option<&Path>, &mut Vec<PathBuf>) -> Result<(), RunError>,
) -> Result<run::Finished, RunError> {
    let live = match rx {
        RxSource::Live(b) => Some(b.as_mut()),
        RxSource::Script(_) => None,
    };
    let cap_res = cap.finish(outputs, live, tick_ns);
    let late_res = match std::mem::replace(rx, RxSource::Script(Vec::new())) {
        RxSource::Live(b) => b.finish().map(Some),
        RxSource::Script(_) => Ok(None),
    };
    let mut paths = Vec::new();
    let mut out_res = Ok(());
    let dir = if let Some(o) = outputs.take() {
        let d = o.dir().to_path_buf();
        match o.finish() {
            Ok(p) => paths = p,
            Err(e) => out_res = Err(e),
        }
        Some(d)
    } else {
        None
    };
    let extra_res = finish_extra(dir.as_deref(), &mut paths);
    if let Some(e) = prior_err {
        return Err(e);
    }
    cap_res?;
    let late = late_res?;
    out_res?;
    extra_res?;
    Ok((paths, late))
}

/// Composed-run hook abstraction for shared bench execution and teardown.
pub(crate) trait RunHook: ControlHook + Sized {
    fn ticks(&self) -> u64;
    fn finish_run(self) -> Result<run::Finished, RunError>;
}

/// Runs `bench` for `duration_s` with `schedule` and `hook`, closes logs cleanly, and
/// writes `summary.json`. Any hook-captured [`RunError`] is surfaced by `finish_run()`; a
/// genuine runtime [`BenchError`] from the bench loop is preserved as [`RunError::Bench`].
pub(crate) fn run_and_finalize<H: RunHook>(
    bench: &mut Bench,
    schedule: Schedule<'_>,
    duration_s: f64,
    mut hook: H,
    opts: &RunOptions,
    id: &Identity,
) -> Result<RunReport, RunError> {
    let summary = bench.run_with(schedule, duration_s, &mut hook);
    finish_bench_summary(summary, hook, opts, id)
}

fn finish_bench_summary<H: RunHook>(
    summary: Result<esim_bench::RunSummary, BenchError>,
    hook: H,
    opts: &RunOptions,
    id: &Identity,
) -> Result<RunReport, RunError> {
    let ticks = hook.ticks();
    let violation = match summary {
        Ok(s) => s.violation.map(|v| format!("{v:?}")),
        Err(e) => {
            // The hook's own error (if any) is surfaced by finish_run().
            hook.finish_run()?;
            return Err(RunError::Bench(e));
        }
    };
    let (paths, lateness) = hook.finish_run()?;
    finalize_report(opts, id, ticks, paths, lateness, violation)
}

/// Computes SHA-256 digests of every output file, writes `summary.json`, and returns
/// the finished [`RunReport`].
pub(crate) fn finalize_report(
    opts: &RunOptions,
    id: &Identity,
    ticks: u64,
    paths: Vec<PathBuf>,
    lateness: Option<(esim_bus::Lateness, esim_bus::Lateness)>,
    violation: Option<String>,
) -> Result<RunReport, RunError> {
    let mut files: Vec<(PathBuf, String)> = Vec::with_capacity(paths.len());
    for p in paths {
        let h = run::file_sha256(&p)?;
        files.push((p, h));
    }
    let report = RunReport {
        ticks,
        files,
        violation,
        lateness,
    };
    crate::write_summary(&opts.out, id, &report)?;
    Ok(report)
}

/// Resolves an Engine 2/3 `layer = "ecu"` code fault (`force` or `suppress`) against a
/// table check `has_code(ident, fmi)`.
pub(crate) fn resolve_j1587_code_fault(
    i: usize,
    f: &FaultSection,
    has_code: impl Fn(Ident, u8) -> bool,
) -> Result<FaultAction, RunError> {
    let bad = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
    let (sid, id, fmi) = parse_code(&f.target).ok_or_else(|| {
        bad(&format!(
            "ecu target {:?} is not p<PID>.<FMI> or s<SID>.<FMI>",
            f.target
        ))
    })?;
    let hook = match f.hook.as_str() {
        "force" => DtcHook::Force,
        "suppress" => DtcHook::Suppress,
        x => {
            return Err(bad(&format!(
                "unknown ecu code hook {x:?} (expected force or suppress)"
            )));
        }
    };
    let ident = if sid { Ident::Sid(id) } else { Ident::Pid(id) };
    if !has_code(ident, fmi) {
        return Err(bad(&format!("code {} is not in the table", f.target)));
    }
    Ok(FaultAction::J1587Code(sid, id, fmi, hook))
}

/// Resolves a `layer = "j1587"` datalink fault (`stop`, `drop`, `freeze`, `corrupt`,
/// `bad_checksum`, `bus_off`).
pub(crate) fn resolve_j1587_fault(i: usize, f: &FaultSection) -> Result<FaultAction, RunError> {
    let bad = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
    let pid = || {
        f.target
            .parse::<u16>()
            .map_err(|_| bad(&format!("j1587 target {:?} is not a PID", f.target)))
    };
    match f.hook.as_str() {
        "stop" => Ok(FaultAction::J1587(pid()?, PidFault::Stop)),
        "drop" => {
            if !(0.0..=1.0).contains(&f.value) {
                return Err(bad("j1587 drop probability must be in [0, 1]"));
            }
            Ok(FaultAction::J1587(pid()?, PidFault::Drop(f.value)))
        }
        "freeze" => Ok(FaultAction::J1587(pid()?, PidFault::Freeze)),
        "corrupt" => Ok(FaultAction::J1587(
            pid()?,
            PidFault::Corrupt {
                byte: f.byte,
                xor: f.mask,
            },
        )),
        "bad_checksum" => Ok(FaultAction::J1587(pid()?, PidFault::BadChecksum)),
        "bus_off" => Ok(FaultAction::J1587BusOff),
        x => Err(bad(&format!("unknown j1587 hook {x:?}"))),
    }
}

/// Applies shared J1939 datalink faults (`Group`, `CompetingClaim`, `BusOff`). Returns
/// `Ok(true)` if the action was handled.
pub(crate) fn apply_j1939_fault(
    action: &FaultAction,
    want: bool,
    node: &mut Node,
    rx_now: &mut Vec<CanFrame>,
) -> Result<bool, RunError> {
    match action {
        FaultAction::Group(pgn, gf) => {
            if !node.set_group_fault(*pgn, want.then_some(*gf)) {
                return Err(RunError::Spec(format!("PGN {pgn} is not a periodic group")));
            }
            Ok(true)
        }
        FaultAction::CompetingClaim(name) => {
            if want {
                let sa = node.source_address();
                rx_now.push(CanFrame::from_bytes(
                    esim_j1939::id::make_id(6, 60928, 255, sa),
                    name.to_le_bytes(),
                    8,
                ));
            }
            Ok(true)
        }
        FaultAction::BusOff => {
            node.set_bus_off(want);
            Ok(true)
        }
        _ => Ok(false),
    }
}

/// Receives J1939 frames due at tick `k` from `rx` (live SocketCAN or scripted), returning
/// any real-time lateness above 1 ms to log as an `rt_lateness` event.
pub(crate) fn receive_j1939(
    rx: &mut RxSource,
    rx_idx: &mut usize,
    rx_now: &mut Vec<CanFrame>,
    rx_live: &mut Vec<CanFrame>,
    k: u64,
    tick_ns: u64,
) -> Result<Option<u64>, RunError> {
    match rx {
        RxSource::Script(v) => {
            while *rx_idx < v.len() && v[*rx_idx].0 <= k {
                rx_now.push(v[*rx_idx].1);
                *rx_idx += 1;
            }
            Ok(None)
        }
        RxSource::Live(bus) => {
            let late = bus.wait_tick(k, tick_ns);
            bus.drain_rx(k, tick_ns, rx_live)?;
            rx_now.extend_from_slice(rx_live);
            Ok((late > 1_000_000).then_some(late))
        }
    }
}

/// Shared J1708/J1587 link driver for Engines 2 and 3: node, bus timing, log writer,
/// scripted inputs, optional pseudo-terminal, and wall-clock pacing.
pub(crate) struct J1708Link {
    pub(crate) node: esim_j1587::Node,
    pub(crate) out: esim_j1587::Output,
    bus: Bus,
    log: Option<std::io::BufWriter<File>>,
    pty: Option<Pty>,
    pty_buf: Vec<u8>,
    rx: Vec<(u64, Message)>,
    rx_idx: usize,
    rx_now: Vec<Message>,
    line: String,
    t0: Option<std::time::Instant>,
}

impl J1708Link {
    /// Creates a new J1708 link driver with pre-allocated scratch buffers.
    pub(crate) fn new(
        node: esim_j1587::Node,
        rx: Vec<(u64, Message)>,
        pty: Option<Pty>,
        log: Option<File>,
    ) -> Self {
        Self {
            node,
            out: esim_j1587::Output::with_capacity(),
            bus: Bus::default(),
            log: log.map(std::io::BufWriter::new),
            pty,
            pty_buf: Vec::with_capacity(64),
            rx,
            rx_idx: 0,
            rx_now: Vec::with_capacity(8),
            line: String::with_capacity(96),
            t0: None,
        }
    }

    /// Paces a pseudo-terminal run without a live CAN interface in real time.
    pub(crate) fn pace(&mut self, t_s: f64, live_can: bool) {
        if self.pty.is_none() || live_can {
            return;
        }
        match self.t0 {
            Some(t0) => {
                let due = t0 + std::time::Duration::from_secs_f64(t_s);
                let now = std::time::Instant::now();
                if due > now {
                    std::thread::sleep(due - now);
                }
            }
            None => self.t0 = Some(std::time::Instant::now()),
        }
    }

    /// Pulls scripted J1587 messages and any PTY bytes due at tick `k`.
    pub(crate) fn receive(&mut self, k: u64) -> Result<(), RunError> {
        self.rx_now.clear();
        while self.rx_idx < self.rx.len() && self.rx[self.rx_idx].0 <= k {
            self.rx_now.push(self.rx[self.rx_idx].1);
            self.rx_idx += 1;
        }
        if let Some(p) = &mut self.pty {
            p.receive(&mut self.pty_buf)?;
            if !self.pty_buf.is_empty() {
                let (msgs, used) = esim_j1587::split_stream(&self.pty_buf);
                self.pty_buf.drain(..used);
                self.rx_now.extend(msgs);
            }
        }
        Ok(())
    }

    /// Applies a `FaultAction::J1587` or `FaultAction::J1587BusOff`; returns `Ok(true)` if
    /// handled.
    pub(crate) fn apply_fault(
        &mut self,
        action: &FaultAction,
        want: bool,
    ) -> Result<bool, RunError> {
        match action {
            FaultAction::J1587(pid, pf) => {
                if !self.node.set_pid_fault(*pid, want.then_some(*pf)) {
                    return Err(RunError::Spec(format!(
                        "PID {pid} is not in the J1587 message set"
                    )));
                }
                Ok(true)
            }
            FaultAction::J1587BusOff => {
                self.node.set_bus_off(want);
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn write_line(&mut self, t_s: f64, bytes: &[u8]) -> Result<(), RunError> {
        if let Some(w) = &mut self.log {
            self.line.clear();
            let _ = write!(self.line, "({t_s:.6}) j1708 ");
            for b in bytes {
                let _ = write!(self.line, "{b:02X}");
            }
            self.line.push('\n');
            w.write_all(self.line.as_bytes())?;
        }
        Ok(())
    }

    /// Logs received messages to `j1708.log` and `events.parquet` (`j1587_rx`), ticks the
    /// J1587 node against `view`, and leaves outgoing messages and services in `self.out`.
    pub(crate) fn tick_rx(
        &mut self,
        k: u64,
        t_s: f64,
        view: &esim_j1587::Published<'_>,
        outputs: &mut Option<Outputs>,
        tick_ns: u64,
    ) -> Result<(), RunError> {
        let rx = std::mem::take(&mut self.rx_now);
        let mut buf = [0u8; esim_j1587::MAX_MESSAGE];
        for m in &rx {
            let n = m.write_to(&mut buf);
            self.bus.occupied_until(
                t_s + (n as f64) * esim_j1587::link::BITS_PER_CHAR / esim_j1587::link::BIT_RATE,
            );
            self.write_line(t_s, &buf[..n])?;
            if outputs.is_some() {
                let payload = format_j1587_rx_payload(m);
                log_event(outputs, k, tick_ns, "j1587_rx", "j1587", &payload)?;
            }
        }
        self.out.clear();
        self.node.tick(k, &rx, view, &mut self.out);
        self.rx_now = rx;
        self.rx_now.clear();
        Ok(())
    }

    /// Dispatches diagnostic services via `on_service` and transmits queued messages over
    /// the J1708 bus model, `j1708.log` and optional PTY.
    pub(crate) fn send_and_service(
        &mut self,
        k: u64,
        t_s: f64,
        outputs: &mut Option<Outputs>,
        tick_ns: u64,
        mut on_service: impl FnMut(Option<(Ident, u8)>),
    ) -> Result<(), RunError> {
        let mut buf = [0u8; esim_j1587::MAX_MESSAGE];
        for i in 0..self.out.services.len() {
            let (which, name) = match self.out.services[i] {
                J1587Service::ClearCount(id, fmi) => (Some((id, fmi)), code_name(id, fmi)),
                J1587Service::ClearAll => (None, "all".to_string()),
            };
            on_service(which);
            log_event(outputs, k, tick_ns, "dtc_cleared", &name, "{}")?;
        }
        for i in 0..self.out.tx.len() {
            let tx = self.out.tx[i];
            let n = tx.message.write_to(&mut buf);
            let timed = self.bus.schedule(t_s, tx.priority, n);
            self.write_line(timed.t_start_s, &buf[..n])?;
            if let Some(p) = &mut self.pty {
                p.send(&buf[..n])?;
            }
        }
        Ok(())
    }

    /// Flushes `j1708.log` and appends its path to `paths`.
    pub(crate) fn finish(&mut self, dir: &Path, paths: &mut Vec<PathBuf>) -> Result<(), RunError> {
        if let Some(mut w) = self.log.take() {
            w.flush()?;
            paths.push(dir.join("j1708.log"));
        }
        Ok(())
    }
}

/// Logs one event row to `outputs` (if attached) at tick `k` with timestamp `k * tick_ns * 1e-9`.
pub(crate) fn log_event(
    outputs: &mut Option<Outputs>,
    k: u64,
    tick_ns: u64,
    kind: &str,
    source: &str,
    payload: &str,
) -> Result<(), RunError> {
    if let Some(o) = outputs.as_mut() {
        o.event(k, k as f64 * (tick_ns as f64 * 1e-9), kind, source, payload)?;
    }
    Ok(())
}

/// Formats the JSON payload of a `fault_on` / `fault_off` event.
pub(crate) fn format_fault_payload(
    id: &str,
    layer: &str,
    target: &str,
    hook: &str,
    value: Option<f64>,
    ramp_ticks: u64,
) -> String {
    let value = value.filter(|v| v.is_finite());
    serde_json::json!({
        "id": id,
        "layer": layer,
        "hook": hook,
        "target": target,
        "value": value,
        "ramp_ticks": ramp_ticks,
    })
    .to_string()
}

/// Logs a `fault_on` or `fault_off` event for a scheduled fault `f`.
pub(crate) fn log_fault_event(
    outputs: &mut Option<Outputs>,
    k: u64,
    tick_ns: u64,
    f: &ScheduledFault,
    on: bool,
) -> Result<(), RunError> {
    if outputs.is_none() {
        return Ok(());
    }
    let payload = run::fault_payload(f);
    log_event(
        outputs,
        k,
        tick_ns,
        if on { "fault_on" } else { "fault_off" },
        &f.label.1,
        &payload,
    )
}

/// Logs `fault_on` / `fault_off` events for every fault index recorded in `changed`, then clears
/// `changed`.
pub(crate) fn log_changed_fault_events(
    outputs: &mut Option<Outputs>,
    k: u64,
    tick_ns: u64,
    faults: &[ScheduledFault],
    fault_state: &[bool],
    changed: &mut Vec<usize>,
) -> Result<(), RunError> {
    for &i in changed.iter() {
        log_fault_event(outputs, k, tick_ns, &faults[i], fault_state[i])?;
    }
    changed.clear();
    Ok(())
}

/// Dispatches J1939 DM3/DM11 clear services via `on_clear` and logs `dtc_cleared` events.
pub(crate) fn handle_j1939_services(
    services: &[J1939Service],
    k: u64,
    tick_ns: u64,
    outputs: &mut Option<Outputs>,
    mut on_clear: impl FnMut(J1939Service),
) -> Result<(), RunError> {
    for &s in services {
        on_clear(s);
        let payload = match s {
            J1939Service::ClearPrevious => "{\"scope\":\"previous\"}",
            J1939Service::ClearActive => "{\"scope\":\"active\"}",
        };
        log_event(outputs, k, tick_ns, "dtc_cleared", "j1939", payload)?;
    }
    Ok(())
}

/// Formats a `j1587_rx` event payload JSON string for a received J1587 message.
pub(crate) fn format_j1587_rx_payload(m: &Message) -> String {
    let mut p = format!("{{\"mid\":{},\"params\":[", m.mid());
    for (j, b) in m.params().map_while(Result::ok).enumerate() {
        let sep = if j == 0 { "" } else { "," };
        let _ = write!(p, "{sep}{{\"pid\":{},\"data\":\"", b.pid);
        for x in b.data {
            let _ = write!(p, "{x:02X}");
        }
        p.push_str("\"}");
    }
    p.push_str("]}");
    p
}

/// Logs every J1939 [`esim_j1939::NodeEvent`] emitted on tick `k` to `outputs`.
pub(crate) fn log_j1939_events(
    k: u64,
    tick_ns: u64,
    events: &[esim_j1939::NodeEvent],
    outputs: &mut Option<Outputs>,
) -> Result<(), RunError> {
    if outputs.is_none() {
        return Ok(());
    }
    for &e in events {
        let (kind, payload) = match e {
            esim_j1939::NodeEvent::AddressClaim { sa } => {
                ("address_claim", format!("{{\"sa\":{sa}}}"))
            }
            esim_j1939::NodeEvent::CannotClaim { sa, competitor } => (
                "cannot_claim",
                format!("{{\"sa\":{sa},\"competitor_name\":\"{competitor:016X}\"}}"),
            ),
            esim_j1939::NodeEvent::RequestRx { pgn, from, da } => (
                "request_rx",
                format!("{{\"pgn\":{pgn},\"from\":{from},\"da\":{da}}}"),
            ),
            esim_j1939::NodeEvent::NackTx { pgn, to } => {
                ("nack_tx", format!("{{\"pgn\":{pgn},\"to\":{to}}}"))
            }
            esim_j1939::NodeEvent::TpAbort { pgn, peer, reason } => (
                "tp_abort",
                format!("{{\"pgn\":{pgn},\"peer\":{peer},\"reason\":{reason}}}"),
            ),
            esim_j1939::NodeEvent::RxFrameIgnored { id } => {
                ("rx_frame_ignored", format!("{{\"id\":\"{id:08X}\"}}"))
            }
            esim_j1939::NodeEvent::TpDtDropped { pgn, seq, packet } => (
                "tp_dt_dropped",
                format!("{{\"pgn\":{pgn},\"seq\":{seq},\"packet\":{packet}}}"),
            ),
            esim_j1939::NodeEvent::DmTruncated { pgn, total, sent } => (
                "dm_truncated",
                format!("{{\"pgn\":{pgn},\"total\":{total},\"sent\":{sent}}}"),
            ),
        };
        log_event(outputs, k, tick_ns, kind, "j1939", &payload)?;
    }
    Ok(())
}

/// Evaluates the scenario's dyno/load setpoint at time `t` (s).
pub(crate) fn dyno_setpoint(
    sched: &scenario::ScheduleSection,
    t: f64,
) -> esim_bench::bench::DynoMode {
    let val = scenario::pwl(&sched.dyno_setpoint, t);
    match sched.dyno {
        scenario::DynoKind::Torque => esim_bench::bench::DynoMode::Torque(val),
        scenario::DynoKind::Speed => esim_bench::bench::DynoMode::Speed(run::rpm(val)),
        scenario::DynoKind::Vehicle(v) => esim_bench::bench::DynoMode::Vehicle {
            load: v.to_load(),
            grade_rad: val,
        },
        scenario::DynoKind::Genset(g) => esim_bench::bench::DynoMode::Genset {
            eta_gen: g.eta_gen,
            j_kg_m2: g.j_kg_m2,
            power_w: val,
        },
    }
}

/// Applies the scenario's optional `[wear]` state (TOML snapshot and/or inline overrides)
/// to `air` before tick 0, using `<variant>.wear.toml` and `<variant>.wear-calibration.toml`
/// in `dir`.
pub(crate) fn apply_scenario_wear(
    scenario: &Scenario,
    dir: &Path,
    air: &mut esim_engine::AirPath,
) -> Result<(), RunError> {
    if scenario.wear.is_empty() {
        return Ok(());
    }
    let wear_path = dir.join(format!("{}.wear.toml", scenario.variant));
    let raw = std::fs::read_to_string(&wear_path).map_err(|e| {
        RunError::Spec(format!(
            "[wear] requires {} for variant {}: {e}",
            wear_path.display(),
            scenario.variant
        ))
    })?;
    let mut ps = esim_engine::ParameterSet::from_toml(&raw)
        .map_err(|e| RunError::Spec(format!("wear params {}: {e}", wear_path.display())))?;
    let cal_path = dir.join(format!("{}.wear-calibration.toml", scenario.variant));
    let wp = if cal_path.exists() {
        let cal = std::fs::read_to_string(&cal_path)?;
        ps.merge_overlay(&cal)
            .map_err(|e| RunError::Spec(format!("wear calibration {}: {e}", cal_path.display())))?;
        esim_wear::WearParams::from_params(&ps)
            .map_err(|e| RunError::Spec(format!("wear params: {e}")))?
    } else {
        esim_wear::WearParams::from_base(&ps)
            .map_err(|e| RunError::Spec(format!("wear params: {e}")))?
    };
    let mut state = esim_wear::WearState::new(&wp);
    if let Some(sf) = &scenario.wear.state_file {
        let p = Path::new(sf);
        let text = std::fs::read_to_string(p)
            .map_err(|e| RunError::Spec(format!("[wear] state_file {}: {e}", p.display())))?;
        let file_wear: scenario::WearSection = toml::from_str(&text)
            .map_err(|e| RunError::Spec(format!("[wear] state_file {}: {e}", p.display())))?;
        file_wear.apply_to(&mut state);
    }
    scenario.wear.apply_to(&mut state);
    let h = esim_wear::model::hooks(&state, &wp);
    for (comp, hook, v) in [
        ("air_filter", "area_factor", h.filter_area_factor()),
        ("cac", "fouling", h.cac_r_k_per_w),
        ("comp", "eta_factor", h.comp_eta),
        ("turb", "eta_factor", h.turb_eta),
    ] {
        if let Some(ph) = air.plant_hook(comp, hook) {
            air.set_plant_hook(ph, v);
        }
    }
    let held = air.held_mut();
    held.cylinder_wear.k_inj = h.k_inj;
    held.cylinder_wear.k_eta_inj = h.k_eta_inj;
    held.cylinder_wear.x_blowby = h.x_blowby;
    held.friction_wear.k_visc = h.k_visc;
    held.oil_viscosity_ratio = h.k_visc;
    Ok(())
}

/// Optional OBD-II responder (ISO-TP + SAE J1979) sharing the CAN bus with J1939.
pub(crate) struct Obd2Link {
    node: Obd2Node,
    tx: Vec<CanFrame>,
    pub(crate) confirmed: Vec<Obd2Dtc>,
    pub(crate) pending: Vec<Obd2Dtc>,
}

impl Obd2Link {
    /// Builds an [`Obd2Link`] when `scenario.obd2.enabled` is true; `None` otherwise. The
    /// scenario's `ecuname` (validated by [`Scenario::parse`]) overrides `default_ecu_name`.
    pub(crate) fn from_scenario(
        scenario: &Scenario,
        default_ecu_name: EcuName,
        tick_s: f64,
    ) -> Option<Self> {
        if !scenario.obd2.enabled {
            return None;
        }
        let addressing = if scenario.obd2.addressing == "29bit" {
            Addressing::extended_29bit()
        } else {
            Addressing::standard_11bit()
        };
        let vin = scenario.obd2.vin.as_deref().unwrap_or("1ESIM000000000001");
        let default_calid = match scenario.variant.as_str() {
            "deere-4045-hf285-t3" => "DEERE-4045-T3",
            "deere-4045-it4-below-130kw" => "DEERE-4045-IT4",
            "ddc-s60-12.7-ddec4" => "DDC-S60-127-D4",
            "navistar-dt466-epa04" => "DT466-EPA04-210",
            "navistar-dt466-epa04-245hp" => "DT466-EPA04-245",
            other => other,
        };
        let calid = scenario.obd2.calid.as_deref().unwrap_or(default_calid);
        let ecuname = scenario
            .obd2
            .ecuname
            .as_deref()
            .and_then(EcuName::parse)
            .unwrap_or(default_ecu_name);
        let cfg = Obd2Config {
            addressing,
            info: VehicleInfo::from_strings(vin, calid, ecuname),
        };
        Some(Self {
            node: Obd2Node::with_tick_ms(cfg, tick_s * 1e3),
            tx: Vec::with_capacity(8),
            confirmed: Vec::with_capacity(64),
            pending: Vec::with_capacity(64),
        })
    }

    /// Populates deduplicated confirmed (Mode 03) and pending (Mode 07) DTC lists, ticks the
    /// OBD-II responder into `tx_out`, and returns `true` when Service `0x04` requested a clear.
    pub(crate) fn tick_with_dtcs(
        &mut self,
        k: u64,
        rx: &[CanFrame],
        data: &LiveData,
        confirmed: impl IntoIterator<Item = esim_obd2::Dtc>,
        pending: impl IntoIterator<Item = esim_obd2::Dtc>,
        tx_out: &mut Vec<TxFrame>,
    ) -> bool {
        self.confirmed.clear();
        for dtc in confirmed {
            if !self.confirmed.contains(&dtc) {
                self.confirmed.push(dtc);
            }
        }
        self.pending.clear();
        for dtc in pending {
            if !self.confirmed.contains(&dtc) && !self.pending.contains(&dtc) {
                self.pending.push(dtc);
            }
        }
        self.tick_into(k, rx, data, tx_out);
        self.node.take_clear_requested()
    }

    /// Processes incoming CAN frames and appends any OBD-II response frames directly into
    /// `tx_out` for arbitration and capture on the shared CAN bus.
    pub(crate) fn tick_into(
        &mut self,
        k: u64,
        rx: &[CanFrame],
        data: &LiveData,
        tx_out: &mut Vec<TxFrame>,
    ) {
        self.tx.clear();
        self.node
            .tick(k, rx, data, &self.confirmed, &self.pending, &mut self.tx);
        for &frame in &self.tx {
            tx_out.push(TxFrame {
                frame,
                tick: k,
                seq: 0,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct StubHook {
        ticks: u64,
        finish_err: Option<RunError>,
    }

    impl ControlHook for StubHook {
        fn command(
            &mut self,
            _truth: &esim_bench::TickTruth<'_>,
            _sp: &esim_bench::Setpoints,
        ) -> Result<(f64, esim_ecu::Limit), BenchError> {
            Ok((0.0, esim_ecu::Limit::Demand))
        }
    }

    impl RunHook for StubHook {
        fn ticks(&self) -> u64 {
            self.ticks
        }

        fn finish_run(self) -> Result<run::Finished, RunError> {
            if let Some(e) = self.finish_err {
                Err(e)
            } else {
                Ok((Vec::new(), None))
            }
        }
    }

    fn dummy_identity() -> Identity {
        Identity {
            scenario_hash: String::new(),
            seed: 0,
            params_hash: String::new(),
            sidecars_hash: String::new(),
            integrator: "sdirk3".into(),
            tick_s: 1e-3,
        }
    }

    #[test]
    fn bench_error_is_preserved_as_run_error_bench() {
        let hook = StubHook {
            ticks: 42,
            finish_err: None,
        };
        let err = finish_bench_summary(
            Err(BenchError::Derivation("solver diverged".into())),
            hook,
            &RunOptions::default(),
            &dummy_identity(),
        )
        .unwrap_err();
        assert!(
            matches!(err, RunError::Bench(BenchError::Derivation(_))),
            "expected RunError::Bench, got {err:?}"
        );
    }

    #[test]
    fn hook_error_takes_precedence_over_bench_error() {
        let hook = StubHook {
            ticks: 7,
            finish_err: Some(RunError::Io("disk full".into())),
        };
        let err = finish_bench_summary(
            Err(BenchError::Derivation("stopped".into())),
            hook,
            &RunOptions::default(),
            &dummy_identity(),
        )
        .unwrap_err();
        assert!(
            matches!(err, RunError::Io(_)),
            "expected RunError::Io, got {err:?}"
        );
    }

    #[test]
    fn obd2_link_propagates_tick_period_to_isotp_timing() {
        let raw = r#"
description = "obd2 tick timing check"
variant = "deere-4045-hf285-t3"

[run]
seed = 1
duration_s = 1.0

[start]
speed_rpm = 1200.0
fuel_fraction = 0.2

[schedule]
governor = "pedal"
lever = [[0.0, 0.0]]
dyno = "speed"
dyno_setpoint = [[0.0, 1200.0]]

[obd2]
enabled = true
"#;
        let scenario = Scenario::parse(raw).expect("parse scenario");
        let mut link = Obd2Link::from_scenario(&scenario, EcuName::new("ECM", "TestEcu"), 5.0e-3)
            .expect("obd2 link");
        let live = LiveData::default();
        let mut tx = Vec::new();
        // Service 09 PID 02 (VIN) triggers a multi-frame ISO-TP response (First Frame + CFs).
        let req = CanFrame::from_bytes_standard(0x7DF, [0x02, 0x09, 0x02, 0, 0, 0, 0, 0], 8);
        link.tick_into(0, &[req], &live, &mut tx);
        assert_eq!(tx.len(), 1, "expected ISO-TP First Frame");
        assert_eq!(tx[0].frame.data[0] >> 4, 0x1);
        tx.clear();

        // Flow Control: CTS, BS=0, STmin=10 ms -> at 5 ms/tick, consecutive frames space by 2 ticks.
        let fc = CanFrame::from_bytes_standard(0x7E0, [0x30, 0x00, 0x0A, 0, 0, 0, 0, 0], 8);
        link.tick_into(1, &[fc], &live, &mut tx);
        assert_eq!(tx.len(), 1, "first CF sent immediately on FC");
        tx.clear();

        // Tick 2 (+5 ms < 10 ms): no CF yet.
        link.tick_into(2, &[], &live, &mut tx);
        assert!(
            tx.is_empty(),
            "CF must not fire after 5 ms when STmin=10 ms"
        );

        // Tick 3 (+10 ms): second CF fires (would have needed tick 11 if hard-coded at 1 ms/tick).
        link.tick_into(3, &[], &live, &mut tx);
        assert_eq!(
            tx.len(),
            1,
            "second CF must fire after 2 ticks at 5 ms/tick for STmin=10 ms"
        );
    }
}
