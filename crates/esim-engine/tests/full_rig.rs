//! The full conservation rig (design document section 12.3, A8 on an assembled plant
//! with every component kind): every per-tick and cumulative invariant check passes
//! over a load step.

mod common;

use esim_engine::{
    InitialState, IntegrationSettings, Simulation, SteadyGuess, ViolationKind, steady_state,
};

/// Coupled steady state (design document section 11): on the full rig with the thermal
/// network, the steady solve treats the thermal temperatures as unknowns and evaluates
/// the air path at them, whatever the caller held. Started from held temperatures of
/// 300 K, it converges (update and physical criteria, physical residual ≤ 1e-9), leaves
/// the air path holding the solution's temperatures, and the solution is a fixed point
/// of the tick loop: 20 ticks from it change no volume pressure or temperature, shaft
/// or crank speed or thermal temperature by more than 1e-9 relative.
#[test]
fn coupled_steady_point_is_steady_for_the_tick_loop() {
    let (mut plant, initial) = common::full_rig(IntegrationSettings::default());
    {
        let held = plant.air.held_mut();
        held.t_metal_k = 300.0;
        held.t_oil_k = 300.0;
        held.t_wall_k = 300.0;
        held.coolers[0].t_k = 300.0;
    }
    let guess = SteadyGuess {
        volumes: Some(initial.volumes.clone()),
        comp_flows: None,
        shaft_omegas: Some(initial.shaft_omegas.clone()),
        crank_omega: initial.crank_omega,
        thermal: initial.thermal,
    };
    let res = steady_state(&mut plant, Some(&guess), 400).unwrap();
    println!(
        "steady: converged {} in {} iterations, residual {:.3e}, physical {:.3e}",
        res.converged, res.iterations, res.residual, res.physical_residual
    );
    assert!(res.converged);
    assert!(res.physical_residual <= 1.0e-9);

    let net = plant.thermal.unwrap();
    let st = net.state_to(&res.y_s);
    let held = plant.air.held();
    assert_eq!(held.t_metal_k, st.t_metal_k);
    assert_eq!(held.t_oil_k, st.t_oil_k);
    assert_eq!(held.t_wall_k, st.t_exhaust_wall_k);
    assert_eq!(held.coolers[0].t_k, st.t_coolant_k);

    let lay = plant.air.layout();
    let (k_tc, k_e) = (lay.shaft_omega(0), lay.crank_off.unwrap());
    let n_vol = lay.n_volumes;
    let start = InitialState {
        volumes: (0..n_vol)
            .map(|i| {
                (
                    res.signals[3 * i],
                    res.signals[3 * i + 1],
                    res.signals[3 * i + 2],
                )
            })
            .collect(),
        comp_flows: Vec::new(),
        shaft_omegas: vec![res.y_f[k_tc]],
        crank_omega: Some(res.y_f[k_e]),
        crank_phase: Some(0.0),
        actuators: None,
        thermal: Some([
            st.t_metal_k,
            st.t_coolant_k,
            st.t_oil_k,
            st.t_wax_k,
            st.t_exhaust_wall_k,
        ]),
    };
    let mut sim = Simulation::new(plant, &start, 21).unwrap();
    // The steady exhaust wall runs above the default 600 K thermal range.
    sim.monitor_mut().set_thermal_t_range(200.0, 1000.0);
    sim.run(21).unwrap();
    // signals() now holds signals(t_20), the boundary evaluation of the last tick.
    let mut worst = 0.0f64;
    for i in 0..2 * n_vol {
        let k = 3 * (i / 2) + i % 2;
        worst = worst.max((sim.signals()[k] - res.signals[k]).abs() / res.signals[k].abs());
    }
    let y = sim.state().0;
    for k in [k_tc, k_e] {
        worst = worst.max((y[k] - res.y_f[k]).abs() / res.y_f[k].abs());
    }
    let st1 = sim.thermal_state().unwrap();
    for (a, b) in [
        (st1.t_metal_k, st.t_metal_k),
        (st1.t_coolant_k, st.t_coolant_k),
        (st1.t_oil_k, st.t_oil_k),
        (st1.t_wax_k, st.t_wax_k),
        (st1.t_exhaust_wall_k, st.t_exhaust_wall_k),
    ] {
        worst = worst.max((a - b).abs() / b);
    }
    println!("steady point after 20 ticks: largest relative change {worst:.3e}");
    assert!(worst <= 1.0e-9, "the steady point drifts by {worst:.3e}");
}

/// A8 Whole-plant conservation over a load step: ambient boundary, forward compressor,
/// coolant-cooled charge air cooler on a restriction, intake volume, cylinder bank,
/// walled exhaust volume, turbine and actuator-driven wastegate to ambient, a shaft
/// with bearing friction, a free crank with friction, accessories and a dynamometer
/// load, and the thermal network. 0.3 s at the low load, then 0.3 s after a step to
/// the high load: the monitor checks the gas balances M, B, E to the rounding bound,
/// the shaft, crank and thermal balances to their integration bounds, the cumulative
/// drift, ranges and finiteness every tick, and no check fails. Every ledger term the
/// checks read is active (non-zero) so none passes vacuously.
#[test]
fn full_rig_conservation_over_load_step() {
    let n = 300;
    let (plant, initial) = common::full_rig(IntegrationSettings {
        truth_every_ticks: 1,
        ..IntegrationSettings::default()
    });
    let mut sim = Simulation::new(plant, &initial, 2 * n).unwrap();
    sim.run(n).unwrap();
    sim.held_mut().load_torque_n_m = common::LOAD_HIGH_N_M;
    sim.run(n).unwrap();

    // Every ledger slot carried a non-zero power in the last logged tick.
    let log = sim.log();
    let row = log.n_rows() - 1;
    for c in log
        .columns
        .iter()
        .filter(|c| c.name.starts_with("ledger_power."))
    {
        // The blow-by streams are zero in this bank, and the compressor draws fresh
        // air (no burned gas) from the ambient boundary.
        if c.name.contains("_bb_") || c.name.contains("mb_bnd_comp") {
            continue;
        }
        assert!(c.values[row] != 0.0, "ledger term {} is zero", c.name);
    }

    let m = sim.monitor();
    let s = m.cumulative_scales();
    for (k, kind) in [
        ViolationKind::CumulativeMass,
        ViolationKind::CumulativeBurnedMass,
        ViolationKind::CumulativeEnergy,
    ]
    .into_iter()
    .enumerate()
    {
        let (sum, comp) = m.cumulative(kind);
        let rel = (sum + comp).abs() / s[k];
        println!(
            "A8 {kind}: cumulative residual {:.3e} = {rel:.3e} of throughput",
            sum + comp
        );
        assert!(rel <= 1.0e-12, "{kind} cumulative drift {rel:.3e}");
    }
    let y = sim.state().0;
    let lay = sim.air().layout();
    println!(
        "A8 end: omega_e = {:.3} rad/s, omega_tc = {:.1} rad/s, thermal {:?}",
        y[lay.crank_off.unwrap()],
        y[lay.shaft_omega(0)],
        sim.thermal_state().unwrap()
    );
}

/// Free-crank cold guess starts from `omega_high_idle` instead of standstill, and
/// `steady_state` always returns populated diagnostic signals even if the caller
/// previously disabled `compute_signals`.
#[test]
fn steady_state_free_crank_cold_guess_and_populated_signals() {
    let (mut plant, _) = common::full_rig(IntegrationSettings::default());
    let crank_off = plant.air.layout().crank_off.unwrap();
    let omega_hi = plant.crank_check.as_ref().unwrap().omega_high_idle;

    // Even with compute_signals disabled and zero iterations, the cold guess initializes
    // crank speed from omega_high_idle and the final residual populates all signals.
    plant.air.set_compute_signals(false);
    let cold0 = steady_state(&mut plant, None, 0).unwrap();
    assert!((cold0.y_f[crank_off] - 0.5 * omega_hi).abs() <= 1.0e-12);
    assert!(
        cold0.signals.iter().all(|v| v.is_finite()),
        "expected all signals populated even when compute_signals was false"
    );

    // Full solve from cold guess converges with positive crank speed and populated signals.
    plant.air.set_compute_signals(false);
    let res = steady_state(&mut plant, None, 400).unwrap();
    assert!(
        res.converged,
        "free-crank cold guess did not converge (res={:.3e}, phys={:.3e})",
        res.residual, res.physical_residual
    );
    assert!(res.y_f[crank_off] > 0.0);
    assert!(res.signals.iter().all(|v| v.is_finite()));
}
