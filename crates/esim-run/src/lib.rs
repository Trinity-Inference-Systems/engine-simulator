//! Composed runs of the simulator (sensors design, Sections 3.2, 9 and 12): Engine 1's
//! sensors, controller and J1939 node built from its description, the tick loop around
//! the bench's plant, the logs, and the `esim-run` and `esim-ecu-cal` binaries; engine 2
//! (Series 60 DDEC IV) runs through [`s60`].

#![forbid(unsafe_code)]

pub mod build;
pub(crate) mod common;
pub mod dt466;
pub mod ecucal;
pub mod error;
pub mod it4;
pub mod run;
pub mod s60;
pub mod scenario;

use std::path::{Path, PathBuf};

use esim_bench::duty::bench_at_level;
use esim_bench::model::deere_dir;
use esim_bench::{EngineFamily, EngineModel};
use esim_ecu::GovernorMode;
use esim_j1939::GroupFault;

pub use build::{EcuCalibration, EngineIo};
pub use error::RunError;
pub use esim_bus::Lateness;
pub use run::{
    Composed, ComposedConfig, DtcHook, FaultAction, Identity, Outputs, PlantFault, RxSource,
    ScheduledFault,
};
pub use scenario::Scenario;

/// Options of a run besides the scenario.
#[derive(Clone, Debug, Default)]
pub struct RunOptions {
    /// Output directory.
    pub out: PathBuf,
    /// Live interface for a real-time run.
    pub iface: Option<String>,
    /// A receive journal to replay instead of the scenario's scripted input.
    pub replay: Option<PathBuf>,
    /// Writes the live stream `live.jsonl` (truth and measured rows every 100 ms of
    /// simulated time, and every event) while the run computes.
    pub live: bool,
    /// Engine 2: the J1708 link also on a pseudo-terminal (its slave device is printed),
    /// the run paced in real time.
    pub j1708_pty: bool,
}

/// Period of the live stream's rows (s of simulated time).
pub const LIVE_PERIOD_S: f64 = 0.1;

/// What a run produced.
#[derive(Clone, Debug)]
pub struct RunReport {
    /// Ticks completed.
    pub ticks: u64,
    /// Files written with their SHA-256.
    pub files: Vec<(PathBuf, String)>,
    /// Invariant violation, if one stopped the run.
    pub violation: Option<String>,
    /// Real-time lateness of tick starts and frame writes.
    pub lateness: Option<(esim_bus::Lateness, esim_bus::Lateness)>,
}

/// Resolves the scenario's faults into ticks and actions (faults design, Sections 3 and
/// 4); plant hooks resolve against the plant's air path `air`.
///
/// # Errors
///
/// [`RunError::Spec`] for unknown layers, targets or hooks, an end before the onset, a
/// negative ramp, or a ramp on a hook without a numeric magnitude.
pub fn resolve_faults(
    s: &Scenario,
    io: &EngineIo,
    air: &esim_engine::AirPath,
    tick_s: f64,
) -> Result<Vec<ScheduledFault>, RunError> {
    let mat = io
        .sensors
        .channels
        .iter()
        .find(|c| c.id == "mat")
        .map(|c| c.transfer.clone());
    let mut out = Vec::new();
    for (i, f) in s.fault.iter().enumerate() {
        let action = resolve_fault(i, f, s.run.level, mat.as_ref(), air, 4)?;
        out.push(schedule_fault(i, f, action, tick_s)?);
    }
    Ok(out)
}

/// Resolves fault `i` of a scenario on the plant, sensor, datalink and controller layers
/// shared by the engines: plant hooks against the air path `air` and `n_cyl` cylinders,
/// sensor hooks (`mat` is the table of the `wrong_transfer` hook), J1939 hooks, and
/// `SPN.FMI` code hooks.
///
/// # Errors
///
/// [`RunError::Spec`] as [`resolve_faults`].
pub(crate) fn resolve_fault(
    i: usize,
    f: &scenario::FaultSection,
    level: scenario::Level,
    mat: Option<&esim_sensor::Transfer>,
    air: &esim_engine::AirPath,
    n_cyl: usize,
) -> Result<FaultAction, RunError> {
    let spec = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
    let action = match f.layer.as_str() {
        "plant" => {
            let cylinder = f
                .target
                .strip_prefix("cyl")
                .and_then(|n| n.parse::<usize>().ok())
                .filter(|&n| (1..=n_cyl).contains(&n));
            let pf = match (cylinder, f.target.as_str(), f.hook.as_str()) {
                (Some(c), _, "fuel_factor") => PlantFault::CylinderFuel(c - 1),
                (Some(c), _, "leak_area") => PlantFault::CylinderLeak(c - 1),
                (Some(_), _, h) => return Err(spec(&format!("no cylinder hook {h:?}"))),
                (None, t, h) => match (t, h) {
                    ("injector", "flow_factor") => PlantFault::InjectorFlow,
                    ("coolant_pump", "flow_factor") => PlantFault::PumpFlow,
                    ("thermostat", "offset") => PlantFault::ThermostatOffset,
                    ("thermostat", "stuck") => PlantFault::ThermostatStuck,
                    ("oil", "viscosity_factor") => PlantFault::OilViscosity,
                    (target, hook) => {
                        PlantFault::Air(air.plant_hook(target, hook).ok_or_else(|| {
                            spec(&format!("no plant hook {hook:?} on {target:?}"))
                        })?)
                    }
                },
            };
            if matches!(
                pf,
                PlantFault::CylinderFuel(_) | PlantFault::CylinderLeak(_)
            ) && level != scenario::Level::CrankAngle
            {
                return Err(spec(
                    "per-cylinder faults need [run] level = \"crank_angle\"",
                ));
            }
            if matches!(pf, PlantFault::CylinderLeak(_)) && f.value < 0.0 {
                return Err(spec("a leak area is not negative"));
            }
            if pf == PlantFault::ThermostatStuck && !(0.0..=1.0).contains(&f.value) {
                return Err(spec("a stuck thermostat's lift lies in [0, 1]"));
            }
            if pf == PlantFault::ThermostatStuck && f.ramp_s > 0.0 {
                return Err(spec("a stuck thermostat does not ramp"));
            }
            FaultAction::Plant(pf, f.value)
        }
        "sensor" => {
            let sf = run::sensor_fault(&f.hook, f.value, f.tau_on_s, f.tau_off_s, &f.text, mat)?;
            if f.ramp_s > 0.0 && run::sensor_ramped(&sf, 1.0).is_none() {
                return Err(spec("this sensor hook has no magnitude to ramp"));
            }
            FaultAction::Sensor(f.target.clone(), sf)
        }
        "datalink" => {
            let pgn = || {
                f.target.parse::<u32>().map_err(|_| {
                    RunError::Spec(format!("datalink target {:?} is not a PGN", f.target))
                })
            };
            match f.hook.as_str() {
                "stop" => FaultAction::Group(pgn()?, GroupFault::Stop),
                "drop" => FaultAction::Group(pgn()?, GroupFault::Drop(f.value)),
                "freeze" => FaultAction::Group(pgn()?, GroupFault::Freeze),
                "corrupt" => FaultAction::Group(
                    pgn()?,
                    GroupFault::Corrupt {
                        byte: f.byte,
                        xor: f.mask,
                    },
                ),
                "tp_drop" if f.packet > 0 => {
                    FaultAction::Group(pgn()?, GroupFault::TpDrop(f.packet))
                }
                "tp_drop" => return Err(spec("tp_drop needs packet >= 1")),
                "competing_claim" => FaultAction::CompetingClaim(
                    u64::from_str_radix(f.text.trim_start_matches("0x"), 16)
                        .map_err(|_| RunError::Spec(format!("NAME {:?} is not hex", f.text)))?,
                ),
                "bus_off" => FaultAction::BusOff,
                x => return Err(RunError::Spec(format!("unknown datalink hook {x:?}"))),
            }
        }
        "ecu" => {
            let (spn, fmi) = f
                .target
                .split_once('.')
                .and_then(|(a, b)| Some((a.parse().ok()?, b.parse().ok()?)))
                .ok_or_else(|| {
                    RunError::Spec(format!("ecu target {:?} is not SPN.FMI", f.target))
                })?;
            let hook = match f.hook.as_str() {
                "force" => DtcHook::Force,
                "suppress" => DtcHook::Suppress,
                x => return Err(RunError::Spec(format!("unknown ecu hook {x:?}"))),
            };
            FaultAction::Dtc(spn, fmi, hook)
        }
        x => return Err(RunError::Spec(format!("unknown fault layer {x:?}"))),
    };
    Ok(action)
}

/// Schedules fault `i` of a scenario with its resolved `action`: onset, end and ramp in
/// ticks of `tick_s`.
///
/// # Errors
///
/// [`RunError::Spec`] for a ramp on a hook that does not ramp or an end before the onset.
pub(crate) fn schedule_fault(
    i: usize,
    f: &scenario::FaultSection,
    action: FaultAction,
    tick_s: f64,
) -> Result<ScheduledFault, RunError> {
    let spec = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
    let tick = |t: f64| libm::round(t / tick_s) as u64;
    if f.ramp_s > 0.0
        && !matches!(
            action,
            FaultAction::Plant(..) | FaultAction::Sensor(..) | FaultAction::InjectorResponse(..)
        )
    {
        return Err(spec("only plant, sensor and injector hooks ramp"));
    }
    let on = tick(f.t_on_s);
    let off = f.t_off_s.map_or(u64::MAX, tick);
    if off <= on {
        return Err(spec("t_off_s is not after t_on_s"));
    }
    Ok(ScheduledFault {
        action,
        on,
        off,
        ramp: tick(f.ramp_s),
        name: format!("fault.{i}.{}.{}", f.target, f.hook),
        label: (f.layer.clone(), f.target.clone(), f.hook.clone()),
        id: f.id.clone(),
    })
}

/// Runs `scenario` (its text and parsed form) on Engine 1 and writes the logs into
/// `opts.out`.
///
/// # Errors
///
/// [`RunError`] for an invalid scenario, a start state that does not converge, a live
/// interface that cannot be opened, or a writer error.
pub fn run_scenario(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
) -> Result<RunReport, RunError> {
    match EngineFamily::parse_variant(&scenario.variant)? {
        EngineFamily::DdcS60 => return s60::run_scenario(text, scenario, opts),
        EngineFamily::NavistarDt466 => return dt466::run_scenario(text, scenario, opts),
        EngineFamily::DeereIt4 => return it4::run_scenario(text, scenario, opts),
        EngineFamily::DeereT3 => {}
    }
    let dir = deere_dir();
    let mut model = EngineModel::load(&dir, &scenario.variant)?;
    build::add_fault_edges(&mut model, &dir)?;
    let n0 = run::rpm(scenario.start.speed_rpm);
    let ctrl_p = esim_bench::controller::controller_params(&model, 1.0e-3)?;
    let q0 = scenario.start.fuel_fraction
        * esim_ecu::Controller::new(ctrl_p.clone(), 0.0).full_load_fuel(n0);
    let crank_angle = scenario.run.level == scenario::Level::CrankAngle;
    let (mut bench, _) = bench_at_level(
        &model,
        n0,
        q0,
        scenario.start.cold,
        scenario.run.duration_s,
        crank_angle,
    )?;
    common::apply_scenario_wear(scenario, &dir, bench.sim_mut().air_mut())?;
    let tick_s = bench.sim().settings().tick_s;
    let tick_ns = libm::round(tick_s * 1e9) as u64;
    let mut io = EngineIo::build(&model, &dir, &scenario.variant, tick_s)?;
    common::configure_sensors(&mut io.sensors, &scenario.run);
    common::apply_deere_ecu_settings(&mut io, &scenario.ecu)?;
    let faults = resolve_faults(scenario, &io, bench.sim().air(), tick_s)?;
    let scn = common::deere_aux_scenario(&scenario.aux, io.scenario_defaults);
    let live = scenario.run.mode == scenario::Mode::Realtime || opts.iface.is_some();
    let rx = common::build_rx_source(scenario, opts, tick_s, tick_ns, live)?;
    let lever_pts = scenario.schedule.lever.clone();
    let governor = match scenario.schedule.governor {
        scenario::GovernorKind::Pedal => GovernorMode::Pedal,
        scenario::GovernorKind::AllSpeed => GovernorMode::AllSpeed,
    };
    let sched_section = scenario.schedule.clone();
    let lever_sched = lever_pts.clone();
    let schedule = move |t: f64| esim_bench::Setpoints {
        dyno: common::dyno_setpoint(&sched_section, t),
        demand: if governor == GovernorMode::Pedal {
            esim_ecu::Demand::Pedal(scenario::pwl(&lever_sched, t))
        } else {
            esim_ecu::Demand::Speed(0.0)
        },
    };
    let rates = (
        scenario.run.truth_every_ticks,
        scenario.run.measured_every_ticks,
    );
    let signal_names = bench.sim().air().signal_table().names.clone();
    let id = common::build_identity(text, scenario, &model, &dir, tick_s)?;
    let cfg = ComposedConfig {
        sensors: io.sensors.clone(),
        signal_names: signal_names.clone(),
        ecu: io.ecu.clone(),
        extra_dtcs: io.extra_dtcs.clone(),
        q0,
        node: scenario.j1939.node_config(&io.set, scenario.run.seed),
        rx,
        faults: faults.clone(),
        scn,
        lever: Box::new(move |t| scenario::pwl(&lever_pts, t)),
        governor,
        p_amb_pa: model.conditions()?.p_amb_pa,
        rates,
    };
    // Column lists from a throwaway hook (no outputs).
    let probe = esim_sensor::SensorBank::build(&io.sensors, &signal_names)?;
    let probe_ecu = esim_ecu::Ecu::build(&io.ecu, &io.extra_dtcs, q0)?;
    let truth_cols = common::build_truth_cols(
        &signal_names,
        &bench.sim().air().signal_table().units,
        &[],
        &probe,
        &faults,
        std::iter::empty(),
    );
    let measured_cols = probe_ecu.measured_columns();
    let outputs =
        common::create_outputs(opts, &id, &truth_cols, &measured_cols, rates, tick_s, live)?;
    let hook = Composed::new(cfg, Some(outputs))?.with_obd2(common::Obd2Link::from_scenario(
        scenario,
        esim_obd2::EcuName::new("ECM", "Deere4045T3"),
        tick_s,
    ));
    common::run_and_finalize(
        &mut bench,
        &schedule,
        scenario.run.duration_s,
        hook,
        opts,
        &id,
    )
}

pub(crate) fn integrator_name(level: scenario::Level) -> String {
    match level {
        scenario::Level::MeanValue => "sdirk3".to_string(),
        scenario::Level::CrankAngle => "sdirk3+rk4_ca".to_string(),
    }
}

/// SHA-256 over the engine's sidecar configuration files (IO, codes, datalinks, fault edges,
/// ECU calibration) present in `dir` for `variant`, plus the shared J1939 layouts file.
pub(crate) fn sidecars_hash(dir: &Path, variant: &str) -> Result<String, RunError> {
    use sha2::{Digest, Sha256};
    let mut paths: Vec<PathBuf> = Vec::new();
    let stem = variant
        .split_once("-epa04")
        .map_or(variant, |(prefix, _)| prefix);
    for prefix in [variant, stem] {
        for suffix in [
            "io.toml",
            "codes.toml",
            "j1939.toml",
            "j1587.toml",
            "ecu-calibration.toml",
            "fault-edges.toml",
            "plant.toml",
            "aftertreatment.toml",
            "wear.toml",
            "wear-calibration.toml",
        ] {
            let p = dir.join(format!("{prefix}.{suffix}"));
            if p.is_file() && !paths.contains(&p) {
                paths.push(p);
            }
        }
    }
    if let Some(root) = dir.parent().and_then(Path::parent).and_then(Path::parent) {
        let layouts = root.join("datalink/j1939-layouts.toml");
        if layouts.is_file() {
            paths.push(layouts);
        }
    }
    paths.sort();
    let mut h = Sha256::new();
    for p in paths {
        if let Some(name) = p.file_name() {
            h.update(name.to_string_lossy().as_bytes());
        }
        h.update(b"\0");
        h.update(std::fs::read(&p)?);
        h.update(b"\0");
    }
    let hex: String = h.finalize().iter().map(|b| format!("{b:02x}")).collect();
    Ok(format!("sha256:{hex}"))
}

pub(crate) fn write_summary(dir: &Path, id: &Identity, r: &RunReport) -> Result<(), RunError> {
    let mut files = serde_json::Map::new();
    for (p, h) in &r.files {
        let name = p
            .file_name()
            .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        files.insert(name, serde_json::Value::String(h.clone()));
    }
    let lat = |l: &esim_bus::Lateness| serde_json::json!({"n": l.n, "p50_ns": l.p50_ns, "p99_ns": l.p99_ns, "max_ns": l.max_ns, "over_1ms": l.over_1ms});
    let v = serde_json::json!({
        "ticks": r.ticks,
        "violation": r.violation,
        "identity": {
            "scenario_hash": id.scenario_hash,
            "seed": id.seed,
            "build_id": run::build_id(),
            "params_hash": id.params_hash,
            "sidecars_hash": id.sidecars_hash,
            "integrator": id.integrator,
            "tick_s": id.tick_s,
        },
        "sha256": files,
        "lateness": r.lateness.as_ref().map(|(a, b)| serde_json::json!({"tick_start": lat(a), "frame_write": lat(b)})),
    });
    let text = serde_json::to_string_pretty(&v).map_err(|e| RunError::Io(e.to_string()))?;
    std::fs::write(dir.join("summary.json"), text + "\n")?;
    Ok(())
}
