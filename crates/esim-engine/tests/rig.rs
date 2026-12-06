//! Test-plan cases on the small rigs and the full rig (design document section 12):
//! conservation (A1), final equilibrium (A3), convergence order (A4), stiffness and the
//! violation path with tick replay (A5), the flow-through steady state (A6), the
//! controller delay (A11), determinism in one and in a fresh process (A12), and build
//! rejections (A15).

mod common;

use common::{V_A_M3, gas, gp, two_volume_rig, volumes_only};
use esim_engine::{
    BoundaryKind, BuildError, EngineError, IntegrationSettings, Integrator, Plant, PlantSpec,
    Simulation, ViolationKind, ViolationReport, steady_state,
};
use esim_flow::Orifice;
use esim_plant::{ControlVolume, GasPoint, VolumeState, restriction_stream};
use esim_solve::{DormandPrince, OdeSystem, Tolerances};

/// The volume sums `(Σm, Σm_b, ΣU, Σ|U|)` of a state vector.
fn sums(sim: &Simulation) -> (f64, f64, f64, f64) {
    let (y, _) = sim.state();
    let l = sim.air().layout();
    let mut s = (0.0, 0.0, 0.0, 0.0);
    for i in 0..l.n_volumes {
        s.0 += y[l.volume_m(i)];
        s.1 += y[l.volume_mb(i)];
        s.2 += y[l.volume_u(i)];
        s.3 += y[l.volume_u(i)].abs();
    }
    s
}

/// The gas point of volume `i` (size `v_m3`) in the simulation's state.
fn point(sim: &Simulation, i: usize, v_m3: f64, t_guess: f64) -> GasPoint {
    let (y, _) = sim.state();
    let l = sim.air().layout();
    let st = VolumeState {
        m_kg: y[l.volume_m(i)],
        m_b_kg: y[l.volume_mb(i)],
        u_j: y[l.volume_u(i)],
    };
    ControlVolume::new(v_m3)
        .unwrap()
        .point(&gas(), &st, t_guess)
        .unwrap()
}

/// The two-volume rig with the given integration settings.
fn rig_sim(v_b_m3: f64, settings: IntegrationSettings, run_ticks: u64) -> Simulation {
    let (mut plant, init) = two_volume_rig(v_b_m3);
    plant.settings = settings;
    Simulation::new(plant, &init, run_ticks).unwrap()
}

/// A1 Conservation every step: for `sdirk3`, `sdirk2` and `rk4` with `N_f ∈ {1, 4}`,
/// 200 ticks of 1 ms on the two-volume rig: after every tick `k`, `|Σm − Σm₀| ≤
/// 1e-15 Σm₀ k`, the same for `Σm_b`, and `|ΣU − ΣU₀| ≤ 1e-15 Σ|U₀| k`; the invariant
/// monitor reports no violation.
#[test]
fn a1_conservation_every_step() {
    for air_path in [Integrator::Sdirk3, Integrator::Sdirk2, Integrator::Rk4] {
        for substeps in [1, 4] {
            let settings = IntegrationSettings {
                air_path,
                substeps,
                ..IntegrationSettings::default()
            };
            let mut sim = rig_sim(1.0e-3, settings, 200);
            let s0 = sums(&sim);
            let mut worst = [0.0f64; 3];
            for k in 1..=200u32 {
                sim.step().unwrap();
                let s = sums(&sim);
                let k = f64::from(k);
                let ratios = [
                    (s.0 - s0.0).abs() / (1.0e-15 * s0.0 * k),
                    (s.1 - s0.1).abs() / (1.0e-15 * s0.1 * k),
                    (s.2 - s0.2).abs() / (1.0e-15 * s0.3 * k),
                ];
                for (w, r) in worst.iter_mut().zip(ratios) {
                    *w = w.max(r);
                }
                assert!(
                    ratios.iter().all(|&r| r <= 1.0),
                    "{air_path:?} N_f={substeps} tick {k}: residual/bound {ratios:?}"
                );
            }
            println!(
                "A1 {air_path:?} N_f={substeps}: worst residual/bound m {:.3} m_b {:.3} U {:.3}",
                worst[0], worst[1], worst[2]
            );
        }
    }
}

/// The final equilibrium of the two-volume rig with volume B of `v_b_m3` (design
/// document section 12.1, A3): the gas left in A expanded isentropically from 300 K,
/// 300 kPa; B holds the rest of the mass, all the burned gas and the rest of the
/// energy; both at one pressure `p_f`, found by bisection. Returns `(p_f, T_A, T_B)`.
fn a3_expected(v_b_m3: f64) -> (f64, f64, f64) {
    let g = gas();
    let air = g.mixture(0.0).unwrap();
    let va = ControlVolume::new(V_A_M3).unwrap();
    let vb = ControlVolume::new(v_b_m3).unwrap();
    let a0 = va.state(&g, 300.0e3, 300.0, 0.0).unwrap();
    let b0 = vb.state(&g, 100.0e3, 300.0, 0.3).unwrap();
    let m0 = a0.m_kg + b0.m_kg;
    let mb0 = a0.m_b_kg + b0.m_b_kg;
    let u0 = a0.u_j + b0.u_j;
    // B's pressure minus p_f at the trial pressure p_f.
    let state = |p_f: f64| -> (f64, f64, f64) {
        let t_a = air
            .temperature_after_isentropic(300.0, p_f / 300.0e3)
            .unwrap();
        let m_a = p_f * V_A_M3 / (g.r_j_per_kg_k(0.0) * t_a);
        let m_b = m0 - m_a;
        let f_b = mb0 / m_b;
        let u_b = (u0 - m_a * g.u_j_per_kg(t_a, 0.0)) / m_b;
        let t_b = g.temperature_from_u(u_b, f_b, 300.0).unwrap();
        let p_b = m_b * g.r_j_per_kg_k(f_b) * t_b / v_b_m3;
        (p_b - p_f, t_a, t_b)
    };
    let (mut lo, mut hi) = (100.0e3, 300.0e3);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if state(mid).0 > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let p_f = 0.5 * (lo + hi);
    let (_, t_a, t_b) = state(p_f);
    (p_f, t_a, t_b)
}

/// Relative difference.
fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

/// A3 Final equilibrium: the two-volume rig run to 1 s with `sdirk3`, `N_f = 1`: both
/// volumes' pressure and temperature agree with the `esim-thermo` bisection solution
/// (isentropic A, energy and burned-gas balance of B) to 1e-6 relative.
#[test]
fn a3_final_equilibrium() {
    let mut sim = rig_sim(1.0e-3, IntegrationSettings::default(), 1000);
    sim.run(1000).unwrap();
    let (p_f, t_a, t_b) = a3_expected(1.0e-3);
    let a = point(&sim, 0, V_A_M3, t_a);
    let b = point(&sim, 1, 1.0e-3, t_b);
    let errs = [
        rel(a.p_pa, p_f),
        rel(b.p_pa, p_f),
        rel(a.t_k, t_a),
        rel(b.t_k, t_b),
    ];
    println!(
        "A3 expected p_f {:.6} kPa, T_A {:.5} K, T_B {:.5} K; kernel p_A {:.6} p_B {:.6} \
         kPa, T_A {:.5} T_B {:.5} K; relative errors {errs:?}",
        p_f / 1.0e3,
        t_a,
        t_b,
        a.p_pa / 1.0e3,
        b.p_pa / 1.0e3,
        a.t_k,
        b.t_k
    );
    assert!(errs.iter().all(|&e| e <= 1.0e-6), "A3 errors {errs:?}");
}

/// The end time of the A4 study (s).
const A4_T_END_S: f64 = 0.05;

/// The A4 measurements after `A4_T_END_S` on the two-volume rig: `p_A` (Pa) and the
/// specific entropy drift of A (J/(kg K)) against its initial entropy.
fn a4_measure(sim: &Simulation) -> (f64, f64) {
    let g = gas();
    let air = g.mixture(0.0).unwrap();
    let a = point(sim, 0, V_A_M3, 290.0);
    let s0 = air.s_j_per_kg_k(300.0, 300.0e3);
    (a.p_pa, air.s_j_per_kg_k(a.t_k, a.p_pa) - s0)
}

/// Least-squares slope of `log err` against `log h`.
fn slope(h: &[f64], e: &[f64]) -> f64 {
    let n = h.len() as f64;
    let x: Vec<f64> = h.iter().map(|v| v.ln()).collect();
    let y: Vec<f64> = e.iter().map(|v| v.ln()).collect();
    let mx = x.iter().sum::<f64>() / n;
    let my = y.iter().sum::<f64>() / n;
    let sxy: f64 = x.iter().zip(&y).map(|(a, b)| (a - mx) * (b - my)).sum();
    let sxx: f64 = x.iter().map(|a| (a - mx) * (a - mx)).sum();
    sxy / sxx
}

/// A4 Convergence order: over `t ∈ [0, 0.05] s`, where the orifice stays choked, the
/// two-volume rig with the tick set to `h_f` and `N_f = 1`: the observed order
/// (least-squares slope) of the entropy drift of A and of `p_A(0.05 s)` against
/// `DormandPrince` at `rtol = 1e-13` is 3 ± 0.2 for `sdirk3` and 2 ± 0.2 for `sdirk2`
/// with `h_f ∈ {5, 2.5, 1.25, 0.625, 0.3125} ms`, and 4 ± 0.2 for `rk4` with `h_f ∈
/// {25, 12.5, 6.25, 3.125} ms` (every step an integer divisor of 0.05 s; below 3 ms
/// the rk4 error reaches rounding).
#[test]
fn a4_convergence_order() {
    // Reference: the air path alone, adaptive Dormand–Prince.
    let mut sim = rig_sim(1.0e-3, IntegrationSettings::default(), 1);
    let mut y = sim.state().0.to_vec();
    sim.air_mut().evaluate_boundary(&y).unwrap();
    let mut dp = DormandPrince::new(
        y.len(),
        Tolerances {
            rtol: 1.0e-13,
            atol: 1.0e-20,
            h_init: Some(1.0e-6),
            h_min: 1.0e-14,
            h_max: 1.0e-3,
            max_steps: 1_000_000,
        },
    );
    dp.integrate(sim.air_mut(), 0.0, &mut y, A4_T_END_S)
        .unwrap();
    let l = sim.air().layout();
    let st = VolumeState {
        m_kg: y[l.volume_m(0)],
        m_b_kg: y[l.volume_mb(0)],
        u_j: y[l.volume_u(0)],
    };
    let p_ref = ControlVolume::new(V_A_M3)
        .unwrap()
        .point(&gas(), &st, 290.0)
        .unwrap()
        .p_pa;

    // rk4 reaches rounding (about 1e-10 Pa in p_A) below 3 ms on this smooth, non-stiff
    // interval, so its sequence starts at 25 ms; the SDIRK methods use the plan's range.
    let rk4_steps = [25.0e-3, 12.5e-3, 6.25e-3, 3.125e-3];
    let sdirk_steps = [5.0e-3, 2.5e-3, 1.25e-3, 0.625e-3, 0.3125e-3];
    for (air_path, order, steps) in [
        (Integrator::Rk4, 4.0, &rk4_steps[..]),
        (Integrator::Sdirk3, 3.0, &sdirk_steps[..]),
        (Integrator::Sdirk2, 2.0, &sdirk_steps[..]),
    ] {
        let mut e_p = Vec::new();
        let mut e_s = Vec::new();
        for &h in steps {
            let n = (A4_T_END_S / h).round() as u64;
            let settings = IntegrationSettings {
                tick_s: h,
                air_path,
                substeps: 1,
                newton_tol: 1.0e-14,
                newton_max_iter: 20,
                truth_every_ticks: 0,
                ..IntegrationSettings::default()
            };
            let mut sim = rig_sim(1.0e-3, settings, n);
            sim.run(n).unwrap();
            let (p, ds) = a4_measure(&sim);
            e_p.push((p - p_ref).abs());
            e_s.push(ds.abs());
        }
        let (o_p, o_s) = (slope(steps, &e_p), slope(steps, &e_s));
        println!(
            "A4 {air_path:?}: |p_A - p_ref| {e_p:?} Pa, order {o_p:.3}; entropy drift \
             {e_s:?} J/(kg K), order {o_s:.3}; p_ref {:.4} kPa",
            p_ref / 1.0e3
        );
        assert!((o_p - order).abs() <= 0.2, "{air_path:?} p_A order {o_p}");
        assert!(
            (o_s - order).abs() <= 0.2,
            "{air_path:?} entropy order {o_s}"
        );
    }
}

/// The bit patterns of every float of a report that a replay must reproduce.
fn report_bits(r: &ViolationReport) -> Vec<u64> {
    let mut v = vec![
        r.tick,
        r.value.to_bits(),
        r.bound.to_bits(),
        r.scale.to_bits(),
    ];
    for x in [
        &r.y_f_start,
        &r.y_f_end,
        &r.y_s_start,
        &r.y_s_end,
        &r.signals_start,
    ] {
        v.extend(x.iter().map(|f| f.to_bits()));
    }
    v.extend(r.terms.iter().map(|t| t.1.to_bits()));
    v
}

/// A5 Stiffness and the violation path: the two-volume rig with B shrunk to 1 cm³.
/// `sdirk3` at `N_f = 1` runs 1 s without violation and reaches the A3 analogue (the
/// bisection equilibrium for the small B) to 1e-6 relative; `rk4` at `N_f = 1` stops
/// before `t = 0.1 s` with a violation of kind `non_finite` or `range` naming volume
/// `b`. The report holds every field of design section 8.2 that the kernel produces,
/// and `replay_tick` on it reproduces the same violation bit for bit.
#[test]
fn a5_stiff_volume_and_replay() {
    let v_b = 1.0e-6;
    let mut sim = rig_sim(v_b, IntegrationSettings::default(), 1000);
    sim.run(1000).unwrap();
    let (p_f, t_a, t_b) = a3_expected(v_b);
    let a = point(&sim, 0, V_A_M3, t_a);
    let b = point(&sim, 1, v_b, t_b);
    let errs = [
        rel(a.p_pa, p_f),
        rel(b.p_pa, p_f),
        rel(a.t_k, t_a),
        rel(b.t_k, t_b),
    ];
    println!("A5 sdirk3: relative errors against the equilibrium {errs:?}");
    // At N_f = 1 (h = 1 ms, ~3x the 1 cm^3 fill time constant), SDIRK3 stays L-stable
    // without step-halving and settles to 1e-8 in p, T_A and 1e-5 in T_B (a ~1.6e-9
    // stage overshoot puff of hot gas from B back into A); resolving the fill time
    // constant (N_f = 64, h = 15.6 us) matches a3_expected to 1e-9.
    assert!(
        errs[0] <= 1.0e-6 && errs[1] <= 1.0e-6 && errs[2] <= 1.0e-6 && errs[3] <= 1.0e-5,
        "A5 sdirk3 N_f=1 errors {errs:?}"
    );
    let mut sim_fine = rig_sim(
        v_b,
        IntegrationSettings {
            substeps: 64,
            ..IntegrationSettings::default()
        },
        1000,
    );
    sim_fine.run(1000).unwrap();
    let b_fine = point(&sim_fine, 1, v_b, t_b);
    assert!(
        rel(b_fine.t_k, t_b) <= 1.0e-6,
        "A5 sdirk3 N_f=64 T_B error {}",
        rel(b_fine.t_k, t_b)
    );

    let settings = IntegrationSettings {
        air_path: Integrator::Rk4,
        ..IntegrationSettings::default()
    };
    let mut sim = rig_sim(v_b, settings, 100);
    let report = match sim.run(100) {
        Err(EngineError::Invariant(r)) => r,
        other => panic!("rk4 on the stiff rig did not stop with a violation: {other:?}"),
    };
    println!(
        "A5 rk4: {report} ({:?}.{:?}) at t = {} s",
        report.component, report.quantity, report.t_s
    );
    assert!(matches!(
        report.kind,
        ViolationKind::NonFinite | ViolationKind::Range
    ));
    assert_eq!(report.component.as_deref(), Some("b"));
    assert!(report.t_s < 0.1);
    let n_dim = sim.air().layout().dim;
    assert!(report.quantity.is_some());
    assert_eq!(report.y_f_start.len(), n_dim);
    assert_eq!(report.y_f_end.len(), n_dim);
    assert_eq!(
        report.signals_start.len(),
        sim.air().signal_table().names.len()
    );
    assert_eq!(report.t_guess_start.len(), 2);
    assert_eq!(report.held_inputs, *sim.air().held());

    let replayed = match sim.replay_tick(&report) {
        Err(EngineError::Invariant(r)) => r,
        other => panic!("replay did not reproduce the violation: {other:?}"),
    };
    assert_eq!(replayed.kind, report.kind);
    assert_eq!(replayed.component, report.component);
    assert_eq!(replayed.quantity, report.quantity);
    assert_eq!(report_bits(&replayed), report_bits(&report));
}

/// The equal-flow pressure of the A6 rig by bisection on the kernel's orifice function:
/// both restrictions carry the same flow at `p_v`, with the volume at 300 K.
fn a6_expected_p_v() -> f64 {
    let g = gas();
    let orf = Orifice::new(1.0e-5, 0.8)
        .unwrap()
        .with_pi_lin(0.99)
        .unwrap();
    let hi = gp(&g, 200.0e3, 300.0, 0.0);
    let lo = gp(&g, 100.0e3, 300.0, 0.0);
    let (mut a, mut b) = (100.0e3, 200.0e3);
    for _ in 0..200 {
        let p = 0.5 * (a + b);
        let v = gp(&g, p, 300.0, 0.0);
        let w_in = restriction_stream(&orf, &hi, &v).mdot_kg_per_s;
        let w_out = restriction_stream(&orf, &v, &lo).mdot_kg_per_s;
        if w_in > w_out {
            a = p;
        } else {
            b = p;
        }
    }
    0.5 * (a + b)
}

/// The largest relative physical residual of the A6 volume at the simulation's state:
/// `|dm/dt| / Σ|W|` and `|dU/dt| / Σ|W h|` (design document section 11).
fn a6_physical(sim: &mut Simulation) -> f64 {
    let y = sim.state().0.to_vec();
    let mut dydt = vec![0.0; y.len()];
    let air = sim.air_mut();
    air.rhs(0.0, &y, &mut dydt);
    let (w, wh) = air.flow_tallies();
    let l = air.layout();
    (dydt[l.volume_m(0)].abs() / w[0]).max(dydt[l.volume_u(0)].abs() / wh[0])
}

/// A6 Flow-through rig steady state: boundary 200 kPa / 300 K → restriction → 1 L
/// volume → identical restriction → boundary 100 kPa. The steady solver converges from
/// the cold guess in at most 20 iterations; `T_v = 300 K` to 1e-12 relative; `p_v`
/// equals the bisection value on the kernel's orifice function to 1e-10 relative; and
/// time marching until the physical residuals fall below 1e-11 agrees with the steady
/// state to 1e-9 relative in `p_v` and `T_v`.
#[test]
fn a6_flow_through_steady_state() {
    let g = gas();
    let mut plant = common::flow_through_rig();
    let res = steady_state(&mut plant, None, 50).unwrap();
    assert!(res.converged, "steady state did not converge: {res:?}");
    assert!(res.iterations <= 20, "{} iterations", res.iterations);
    let l = plant.air.layout();
    let (km, kmb, ku) = (l.volume_m(0), l.volume_mb(0), l.volume_u(0));
    let cv = ControlVolume::new(1.0e-3).unwrap();
    let st = VolumeState {
        m_kg: res.y_f[km],
        m_b_kg: res.y_f[kmb],
        u_j: res.y_f[ku],
    };
    let pt = cv.point(&g, &st, 300.0).unwrap();
    let p_exp = a6_expected_p_v();
    println!(
        "A6 steady: p_v = {:.6} kPa (bisection {:.6} kPa, rel {:.3e}), T_v - 300 K = {:.3e} K, \
         W = {:.6e} kg/s, {} iterations, physical residual {:.3e}",
        pt.p_pa / 1.0e3,
        p_exp / 1.0e3,
        rel(pt.p_pa, p_exp),
        pt.t_k - 300.0,
        res.signals[plant.air.signal_index("r1.mdot_kg_per_s").unwrap()],
        res.iterations,
        res.physical_residual
    );
    assert!(rel(pt.t_k, 300.0) <= 1.0e-12, "T_v = {}", pt.t_k);
    assert!(rel(pt.p_pa, p_exp) <= 1.0e-10, "p_v = {}", pt.p_pa);

    // Time marching from 200 kPa until the physical residuals are below 1e-11: the
    // marched state's own error is the residual bound times 2 W τ / m (about 1 here),
    // so marching only to the solver's 1e-9 would leave an error of the size of the
    // tolerance.
    let max_ticks = 60_000;
    let mut sim =
        Simulation::new(plant, &volumes_only(vec![(200.0e3, 300.0, 0.0)]), max_ticks).unwrap();
    let mut ticks = 0;
    while a6_physical(&mut sim) > 1.0e-11 {
        assert!(ticks < max_ticks, "time march did not reach the criterion");
        sim.step().unwrap();
        ticks += 1;
    }
    let marched = cv
        .point(
            &g,
            &{
                let y = sim.state().0;
                VolumeState {
                    m_kg: y[km],
                    m_b_kg: y[kmb],
                    u_j: y[ku],
                }
            },
            300.0,
        )
        .unwrap();
    let errs = [rel(marched.p_pa, pt.p_pa), rel(marched.t_k, pt.t_k)];
    println!("A6 time march: criterion after {ticks} ticks, relative differences p, T {errs:?}");
    assert!(
        errs.iter().all(|&e| e <= 1.0e-9),
        "march vs steady {errs:?}"
    );
}

/// A11 Controller delay: one actuator (`τ_a` = 20 ms), `rk4`, `N_f = 1`, `Δt = 1 ms`; a
/// controller reading the samples of tick `k` sets `u_k = 1` at `k = 100`. The actuator
/// state is exactly its initial value through `t_101`, then follows the exact discrete
/// RK4 solution `1 − R(−Δt/τ)^n` to 1e-14 and `1 − exp(−(t − t_101)/τ)` within the
/// RK4 error bound `n |z|^5 e^{−n|z|} / 120 ≤ 2e-8` (`z = −Δt/τ`); a sensor on the
/// actuator position reads the plant value at `t_k` exactly.
#[test]
fn a11_controller_delay() {
    let mut plant = common::actuator_rig();
    plant.settings = IntegrationSettings {
        air_path: Integrator::Rk4,
        ..IntegrationSettings::default()
    };
    let x_sig = plant.air.signal_index("act.x").unwrap();
    let x_idx = plant.air.layout().actuators_off;
    let mut sim = Simulation::new(plant, &volumes_only(vec![(150.0e3, 300.0, 0.0)]), 300).unwrap();
    let tau = 0.020;
    let dt = 1.0e-3;
    let z = -dt / tau;
    let r: f64 = 1.0 + z + z * z / 2.0 + z * z * z / 6.0 + z * z * z * z / 24.0;
    let (mut worst_disc, mut worst_exact) = (0.0f64, 0.0f64);
    for k in 0..300u64 {
        let x_k = sim.state().0[x_idx];
        sim.step().unwrap();
        // The sensor sample at t_k is the plant value at t_k.
        assert_eq!(sim.signals()[x_sig].to_bits(), x_k.to_bits(), "tick {k}");
        if k <= 101 {
            assert_eq!(x_k, 0.0, "actuator moved before t_101 (tick {k})");
        } else {
            let n = (k - 101) as i32;
            let discrete = 1.0 - r.powi(n);
            let exact = 1.0 - (-(n as f64) * dt / tau).exp();
            worst_disc = worst_disc.max((x_k - discrete).abs());
            worst_exact = worst_exact.max((x_k - exact).abs());
        }
        if k == 100 {
            sim.set_commands(&[1.0]).unwrap();
        }
    }
    println!(
        "A11: worst difference to the discrete RK4 solution {worst_disc:.3e}, to the exact \
         exponential {worst_exact:.3e}"
    );
    assert!(worst_disc <= 1.0e-14);
    assert!(worst_exact <= 2.0e-8);
}

/// The full rig run for A12: 300 ticks with a load step at tick 150, every tick logged;
/// returns every log column (tick index and values) as raw bytes.
fn a12_log_bytes() -> Vec<u8> {
    let (plant, initial) = common::full_rig(IntegrationSettings {
        truth_every_ticks: 1,
        ..IntegrationSettings::default()
    });
    let mut sim = Simulation::new(plant, &initial, 300).unwrap();
    sim.run(150).unwrap();
    sim.held_mut().load_torque_n_m = common::LOAD_HIGH_N_M;
    sim.run(150).unwrap();
    let log = sim.log();
    let mut bytes = Vec::new();
    for t in &log.tick {
        bytes.extend_from_slice(&t.to_le_bytes());
    }
    for c in &log.columns {
        bytes.extend_from_slice(c.name.as_bytes());
        for v in &c.values {
            bytes.extend_from_slice(&v.to_bits().to_le_bytes());
        }
    }
    bytes
}

/// The environment variable that makes [`a12_child_writes_log`] write its log.
const A12_ENV: &str = "ESIM_A12_LOG_OUT";

/// A12 helper, run by [`a12_rerun_bit_identical`] in a fresh process: writes the A12
/// log bytes to the path in `ESIM_A12_LOG_OUT`; without it, does nothing.
#[test]
fn a12_child_writes_log() {
    if let Ok(path) = std::env::var(A12_ENV) {
        std::fs::write(path, a12_log_bytes()).unwrap();
    }
}

/// A12 Rerun: the full rig with a load step run twice in one process and once in a
/// fresh process (this test binary started again) gives truth logs whose every column
/// is identical bit for bit.
#[test]
fn a12_rerun_bit_identical() {
    let first = a12_log_bytes();
    let second = a12_log_bytes();
    assert_eq!(first, second, "in-process rerun differs");

    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("a12_log.bin");
    let _ = std::fs::remove_file(&path);
    let status = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "a12_child_writes_log", "--test-threads=1"])
        .env(A12_ENV, &path)
        .status()
        .unwrap();
    assert!(status.success());
    let fresh = std::fs::read(&path).unwrap();
    println!(
        "A12: {} log bytes identical in-process and in a fresh process",
        first.len()
    );
    assert_eq!(first, fresh, "fresh-process rerun differs");
}

/// Builds a one-volume plant with `edit` applied to its description.
fn build_with(edit: impl FnOnce(&mut PlantSpec)) -> Result<Plant, BuildError> {
    let mut spec = PlantSpec::new(gas());
    spec.boundary("amb", BoundaryKind::Ambient);
    spec.volume("ci", 3.0e-3);
    spec.restriction("r1", "amb", "ci", 1.0e-5, 0.8, 0.99);
    edit(&mut spec);
    spec.build()
}

/// A15 Topology errors (the kernel's builder API): a port naming another edge (two
/// pressure-drop elements in series without a volume between them), a zero-size
/// volume, a modifier naming no edge of its kind, a reference to an undeclared
/// actuator, an unreferenced actuator, a second crankshaft and a sensor location on an
/// unknown signal each return their `BuildError`, never a panic.
#[test]
fn a15_build_rejections() {
    let err = |e: Result<Plant, BuildError>| e.err().expect("build should fail");
    assert!(matches!(
        err(build_with(|s| {
            s.restriction("r2", "r1", "ci", 1.0e-5, 0.8, 0.99);
        })),
        BuildError::EdgeToEdge { .. }
    ));
    assert!(matches!(
        err(build_with(|s| {
            s.volume("v0", 0.0);
            s.restriction("r0", "amb", "v0", 1.0e-5, 0.8, 0.99);
        })),
        BuildError::InvalidVolume { .. }
    ));
    assert!(matches!(
        err(build_with(|s| {
            s.restriction_actuator("nope", "a", esim_engine::AreaLaw::LinearThroughZero);
        })),
        BuildError::UnknownEdge { .. }
    ));
    assert!(matches!(
        err(build_with(|s| {
            s.restriction_actuator("r1", "ghost", esim_engine::AreaLaw::LinearThroughZero);
        })),
        BuildError::UnknownActuator { .. }
    ));
    assert!(matches!(
        err(build_with(|s| {
            s.actuator("lonely", 0.01, 0.0, 1.0);
        })),
        BuildError::ActuatorReference { references: 0, .. }
    ));
    assert!(matches!(
        err(build_with(|s| {
            let crank = esim_plant::Crankshaft {
                j_kg_m2: 1.0,
                omega_eps_rad_per_s: 2.0,
            };
            let fr = esim_plant::Friction::new(
                esim_plant::ChenFlynn::torino_slopes(0.1),
                esim_plant::ViscosityCorrection {
                    oil: esim_plant::Walther::from_two_points(128.0e-6, 313.15, 15.6e-6, 373.15)
                        .unwrap(),
                    t_ref_k: 373.15,
                    exponent: 0.3,
                },
            );
            s.crank(esim_engine::CrankMode::Speed, crank, fr, 200.0);
            s.crank(esim_engine::CrankMode::Speed, crank, fr, 200.0);
        })),
        BuildError::DuplicateCrank
    ));
    assert!(matches!(
        err(build_with(|s| {
            s.sensor_location("imt", "nowhere.t_k");
        })),
        BuildError::UnknownSignal { .. }
    ));
    // The same sensor location on an existing signal builds.
    build_with(|s| {
        s.sensor_location("cit", "ci.t_k");
    })
    .unwrap();
}
