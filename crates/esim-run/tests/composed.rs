//! Composed runs on the plant: the M3 duty cycles with the controller reading the sensor
//! chains (EC11), the shutdown sequence bringing the engine to rest (EC6), and the
//! controller calibration derived from the nominal plant (Q33).

use std::f64::consts::PI;
use std::rc::Rc;

use esim_bench::duty::{Cycle, prepare_cycle};
use esim_bench::model::{DEERE, deere_dir};
use esim_bench::{BenchError, ControlHook, EngineModel, RunSummary, Setpoints, TickTruth};
use esim_cycle::CaEngine;
use esim_ecu::{Demand, GovernorMode, Limit, Protection};
use esim_engine::Simulation;
use esim_j1939::NodeConfig;
use esim_run::run::lever_of_speed;
use esim_run::{Composed, ComposedConfig, EngineIo, RxSource, ScheduledFault};
use esim_sensor::Scenario;

fn n_rpm(w: f64) -> f64 {
    w * 30.0 / PI
}

/// The composed hook, recording the plant signals at `idx` after every tick as
/// `(t_s, values)` rows.
struct Traced<'a> {
    hook: &'a mut Composed,
    idx: Vec<usize>,
    rows: Vec<(f64, Vec<f64>)>,
}

impl ControlHook for Traced<'_> {
    fn command(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), BenchError> {
        if !self.idx.is_empty() {
            let values = self.idx.iter().map(|&i| t.signals[i]).collect();
            self.rows.push((t.sim.t_s(), values));
        }
        self.hook.command(t, sp)
    }

    fn before_step(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        self.hook.before_step(k, sim)
    }

    fn after_inputs(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        self.hook.after_inputs(k, sim)
    }

    fn before_step_ca(&mut self, k: u64, engine: &mut CaEngine) -> Result<(), BenchError> {
        self.hook.before_step_ca(k, engine)
    }
}

/// Runs `cycle` with sensors, controller and node in the loop, recording the plant signals
/// named in `trace` after every tick.
fn run(
    model: &EngineModel,
    cycle: Cycle,
    duration_s: f64,
    protection: Protection,
    faults: Vec<ScheduledFault>,
    trace: &[&str],
) -> (RunSummary, Vec<(f64, Vec<f64>)>) {
    let mut p = prepare_cycle(model, cycle, duration_s).unwrap();
    let tick_s = p.bench.sim().settings().tick_s;
    let mut io = EngineIo::build(model, &deere_dir(), DEERE, tick_s).unwrap();
    io.sensors.seed = 11;
    io.ecu.diag.protection = protection;
    let (lo, hi) = (
        io.ecu.control.omega_low_idle,
        io.ecu.control.omega_high_idle,
    );
    let sched: Rc<dyn Fn(f64) -> Setpoints> = Rc::from(p.schedule);
    let s2 = Rc::clone(&sched);
    let lever = move |t: f64| match s2(t).demand {
        Demand::Speed(w) => lever_of_speed(w, lo, hi),
        Demand::Pedal(x) => x,
    };
    let names = p.bench.sim().air().signal_table().names.clone();
    let idx = trace
        .iter()
        .map(|n| names.iter().position(|m| m == n).unwrap())
        .collect();
    let (t_fuel, t_ecu, v_bat) = io.scenario_defaults;
    let cfg = ComposedConfig {
        sensors: io.sensors.clone(),
        signal_names: names,
        ecu: io.ecu.clone(),
        extra_dtcs: io.extra_dtcs.clone(),
        q0: p.q0,
        node: NodeConfig {
            set: io.set.clone(),
            seed: 11,
            jitter_ticks: vec![],
        },
        rx: RxSource::Script(vec![]),
        faults,
        scn: Scenario {
            fuel_supply_t_k: t_fuel,
            ecu_t_k: t_ecu,
            battery_v: v_bat,
            throttle: 0.0,
            wif: false,
        },
        lever: Box::new(lever),
        governor: GovernorMode::AllSpeed,
        p_amb_pa: model.conditions().unwrap().p_amb_pa,
        rates: (10, 10),
    };
    let mut hook = Composed::new(cfg, None).unwrap();
    let mut traced = Traced {
        hook: &mut hook,
        idx,
        rows: Vec::new(),
    };
    let s = p.bench.run_with(&*sched, duration_s, &mut traced).unwrap();
    let rows = traced.rows;
    if std::env::var("ESIM_DEBUG").is_ok() {
        eprintln!(
            "{cycle:?}: active {:?} derate {} mat used {} map used {}",
            hook.ecu.published().active,
            hook.ecu.derate(),
            hook.ecu.used("mat").unwrap(),
            hook.ecu.used("map").unwrap()
        );
    }
    hook.finish().unwrap();
    (s, rows)
}

fn clean(s: &RunSummary) {
    assert!(s.violation.is_none(), "violation {:?}", s.violation);
}

/// The full-load brake torque on the bench at table speed `n` (the M3 test's reference).
fn installed_full_load_torque(model: &EngineModel, n: f64) -> f64 {
    let v = esim_bench::validate::validate(model).unwrap();
    let p = v
        .full_load
        .iter()
        .find(|p| (n_rpm(p.spec.omega_rad_per_s) - n).abs() < 0.5)
        .unwrap();
    p.torque_n_m - p.p_fan_w / p.spec.omega_rad_per_s
}

/// EC11: the M3 duty-cycle assertions hold with the controller reading the sensors (speed
/// from the crank edges over one revolution, MAP and MAT through their chains and filters,
/// the throttle through its potentiometer and ADC).
#[test]
fn ec11_m3_duty_cycles_with_sensors() {
    let model = EngineModel::deere().unwrap();
    // Load steps at 1800 rpm.
    let (s, _) = run(
        &model,
        Cycle::LoadSteps,
        Cycle::LoadSteps.duration_s(),
        Protection::Derate,
        vec![],
        &[],
    );
    clean(&s);
    for t_end in [8.9, 14.9, 20.9, 29.9] {
        let x = s.samples.iter().find(|x| x.t_s >= t_end).unwrap();
        assert!(
            (n_rpm(x.omega) - 1800.0).abs() < 2.0,
            "t {t_end}: {} rpm",
            n_rpm(x.omega)
        );
        assert!((x.torque_brake - x.torque_load).abs() < 0.02 * x.torque_load.abs().max(10.0));
    }
    let phi_max = s.samples.iter().map(|x| x.phi).fold(0.0, f64::max);
    assert!(phi_max < 1.0 / 1.2, "phi {phi_max}");
    // Full-load speed ramp. The MAT element lags 15 s (Q8): after the ramp the reading
    // needs about three time constants to settle, so the hold at 1000 rpm runs 50 s instead
    // of M3's 2 s before the end-of-cycle assertions.
    let (s, _) = run(
        &model,
        Cycle::SpeedRamp,
        75.0,
        Protection::Derate,
        vec![],
        &[],
    );
    clean(&s);
    for n in [2000.0, 1800.0, 1600.0, 1400.0, 1200.0] {
        let x = s.samples.iter().find(|x| n_rpm(x.omega) <= n).unwrap();
        let tq = installed_full_load_torque(&model, n);
        assert!(
            (x.torque_brake / tq - 1.0).abs() < 0.03,
            "{n} rpm: {} vs {tq}",
            x.torque_brake
        );
    }
    let last = s.samples.last().unwrap();
    assert!((n_rpm(last.omega) - 1000.0).abs() < 15.0);
    let tq = installed_full_load_torque(&model, 1000.0);
    // Since the assumption audit the published full-load fuel at 1000 rpm is no longer the
    // smoke-limited fuel (E16 is a reported check: the turbocharger sized on the rated boost
    // gives 0.93 of it), so with the sensors in the loop the smoke limit binds there and
    // holds the torque below the installed curve, as in M3's ramp.
    assert_eq!(last.limit, Limit::Smoke);
    assert!(
        (0.95..1.03).contains(&(last.torque_brake / tq)),
        "1000 rpm: {} vs {tq}",
        last.torque_brake
    );
    // Pedal steps at 1500 rpm.
    let (s, _) = run(
        &model,
        Cycle::PedalSteps,
        Cycle::PedalSteps.duration_s(),
        Protection::Derate,
        vec![],
        &[],
    );
    clean(&s);
    assert!(
        s.samples
            .iter()
            .any(|x| x.t_s > 1.0 && x.t_s < 3.0 && x.limit == Limit::Smoke)
    );
    let full = s.samples.iter().find(|x| x.t_s >= 7.9).unwrap();
    let tq = installed_full_load_torque(&model, 1500.0);
    assert!(
        (full.torque_brake / tq - 1.0).abs() < 0.03,
        "{} vs {tq}",
        full.torque_brake
    );
    let (first, last) = (s.samples.first().unwrap(), s.samples.last().unwrap());
    assert!((last.torque_brake - first.torque_brake).abs() < 0.01 * first.torque_brake);
    // Cold start, 60 s.
    let (s, _) = run(
        &model,
        Cycle::ColdStart,
        60.0,
        Protection::Derate,
        vec![],
        &[],
    );
    clean(&s);
    let at = |t: f64| s.samples.iter().find(|x| x.t_s >= t).unwrap();
    let (a, b) = (at(35.0), at(59.9));
    assert!(b.t_coolant > a.t_coolant && b.t_oil > a.t_oil);
    assert!((n_rpm(b.omega) - 1800.0).abs() < 2.0);
    assert!(b.q_fuel < a.q_fuel, "fuel {} -> {}", a.q_fuel, b.q_fuel);
    assert!((n_rpm(at(19.9).omega) - 800.0).abs() < 5.0);
}

/// EC6 on the plant: with `derate_shutdown` and the coolant reading 113.5 °C from the start,
/// the fuel is cut 31 s later and the engine comes to rest (below 300 rpm).
///
/// With the printed engine inertia (1.04 kg m²) the engine is at rest at about 41 s while
/// the turbocharger still turns, so the compressor runs on with no
/// flow through the stopped engine. At zero through-flow it holds the pressure rise of
/// its speed line at zero flow, its power is the rotor's disc friction, and the outlet
/// temperature of the delivered gas stays bounded (turbomachinery design, section 4.8):
/// the run reaches its end without a violation, the turbocharger runs down, and the
/// compressor outlet stays within a few kelvin of its inlet.
#[test]
fn ec6_shutdown_stops_the_engine() {
    let model = EngineModel::deere().unwrap();
    let stuck = ScheduledFault {
        action: esim_run::FaultAction::Sensor(
            "ect".into(),
            esim_sensor::SensorFault::LocationStuck(113.5 + 273.15),
        ),
        on: 0,
        off: u64::MAX,
        ramp: 0,
        name: "fault.0.ect.location_stuck".into(),
        label: ("sensor".into(), "ect".into(), "location_stuck".into()),
        id: String::new(),
    };
    let (s, rows) = run(
        &model,
        Cycle::LoadSteps,
        50.0,
        Protection::DerateShutdown,
        vec![stuck],
        &["comp.t_out_k", "ci.t_k", "comp.mdot_kg_per_s"],
    );
    clean(&s);
    let rest = s.samples.iter().find(|x| n_rpm(x.omega) < 1.0).unwrap();
    let last = s.samples.last().unwrap();
    assert!((39.0..42.0).contains(&rest.t_s), "rest at {} s", rest.t_s);
    assert!(last.t_s > 49.9, "last sample {} s", last.t_s);
    let at = |t: f64| s.samples.iter().find(|x| x.t_s >= t).unwrap();
    assert!(at(30.9).q_fuel > 0.0);
    assert_eq!(at(31.1).q_fuel, 0.0);
    assert!(n_rpm(last.omega) < 300.0, "{} rpm", n_rpm(last.omega));
    // The turbocharger still turns when the engine stops and runs down after it, braked by
    // its bearings and the compressor's disc friction.
    assert!(
        rest.omega_tc > 500.0,
        "turbocharger {} rad/s",
        rest.omega_tc
    );
    assert!(
        last.omega_tc < rest.omega_tc,
        "{} -> {} rad/s",
        rest.omega_tc,
        last.omega_tc
    );
    // At standstill the compressor flow swings about zero between the compressor and the
    // closed intake, a decaying oscillation, and the delivered gas leaves within a few
    // kelvin of the inlet: the disc-friction work per unit flow is bounded.
    let mut worst_k = 0.0_f64;
    let mut late_flow_kg_per_s = 0.0_f64;
    for (t, v) in rows.iter().filter(|(t, _)| *t >= rest.t_s) {
        assert!(v[0].is_finite(), "outlet temperature {}", v[0]);
        worst_k = worst_k.max((v[0] - v[1]).abs());
        if *t >= last.t_s - 5.0 {
            late_flow_kg_per_s = late_flow_kg_per_s.max(v[2].abs());
        }
    }
    if std::env::var("ESIM_DEBUG").is_ok() {
        eprintln!(
            "EC6: rest at {} s, turbocharger {} -> {} rad/s, flow over the last 5 s up to \
             {late_flow_kg_per_s} kg/s, outlet above inlet up to {worst_k} K",
            rest.t_s, rest.omega_tc, last.omega_tc
        );
    }
    // With physically scaled compressor disc friction (`c_l * s_w / s_n`), the turbocharger
    // coasts down smoothly (~557 -> 83 rad/s over 9 s) while late standstill flow decays to
    // ~0.12 g/s (< 0.2 g/s, ~0.12 % of rated airflow) and outlet rise stays well under 10 K.
    assert!(
        late_flow_kg_per_s < 2.0e-4,
        "compressor flow up to {late_flow_kg_per_s} kg/s over the last 5 s"
    );
    assert!(worst_k < 10.0, "outlet above inlet by up to {worst_k} K");
}

/// The committed controller calibration (`<variant>.ecu-calibration.toml`) is what the
/// derivation from the nominal plant gives (Q33).
#[test]
fn ecu_calibration_is_current() {
    let model = EngineModel::deere().unwrap();
    let derived = esim_run::ecucal::derive(&model).unwrap();
    let text = std::fs::read_to_string(esim_run::build::model_file(
        &deere_dir(),
        DEERE,
        "ecu-calibration.toml",
    ))
    .unwrap();
    let committed: esim_run::EcuCalibration = toml::from_str(&text).unwrap();
    let close = |a: &[f64], b: &[f64]| {
        a.len() == b.len()
            && a.iter()
                .zip(b)
                .all(|(x, y)| (x - y).abs() <= 1e-9 * y.abs().max(1.0))
    };
    assert!(close(
        &derived.friction_torque_n_m,
        &committed.friction_torque_n_m
    ));
    assert!(close(
        &derived.friction_omega_rad_per_s,
        &committed.friction_omega_rad_per_s
    ));
    for (a, b) in derived.map_pa.iter().zip(&committed.map_pa) {
        assert!(close(a, b));
    }
}
