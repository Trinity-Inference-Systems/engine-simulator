//! Verification cases of the crank-angle level (crank-angle design, Section 11): closed
//! cycles against analytic results, closure of mass and energy, convergence with step
//! size, and the crankshaft speed fluctuation against the torque harmonics of the firing
//! order.

use std::f64::consts::PI;

use esim_cycle::{
    Bank, BankParams, CaEngine, CrankMode, CylinderFaults, EngineParams, Env, GasModel, Ignition,
    Latch, LiftLaw, NS, ReleaseSpec, Source, SteadySpec, ValveSpec, Woschni, rk4::Rk4,
    steady_cycle, tdc_from_firing_order,
};
use esim_plant::{
    CombustionEfficiency, Friction, FrictionWear, FuelData, GasPoint, Geometry, LiuPolynomial,
};
use esim_thermo::{DryAir, Fuel, WorkingGas};

fn gas() -> WorkingGas {
    WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap()
}

fn point(g: &GasModel, p: f64, t: f64, f: f64) -> GasPoint {
    let r = g.r(f);
    GasPoint {
        p_pa: p,
        t_k: t,
        f,
        r_j_per_kg_k: r,
        cp_j_per_kg_k: g.gamma(t, f) * (g.gamma(t, f) - 1.0).recip() * r,
        gamma: g.gamma(t, f),
        h_j_per_kg: g.h(t, f),
        rho_kg_per_m3: p / (r * t),
    }
}

/// Deere 4045-like geometry (bore 106 mm, stroke 127 mm, rod 203 mm, r_c 19, four
/// cylinders) with the engine's valve facts and the crank-angle assumptions.
fn params(gas: GasModel, valves: bool, woschni: f64, source: Source) -> BankParams {
    BankParams {
        geometry: Geometry {
            bore_m: 0.106,
            stroke_m: 0.127,
            rod_m: 0.203,
            n_cyl: 4,
            r_c: 19.0,
        },
        fuel: FuelData {
            lhv_j_per_kg: 42.64e6,
            cp_liquid_j_per_kg_k: 2000.0,
            rho_ref_kg_per_m3: 852.1,
            t_rho_ref_k: 288.65,
            beta_per_k: 8e-4,
        },
        comb: CombustionEfficiency::Smoke {
            a_c: 0.05,
            b_c: 0.12,
            p: 20.0,
        },
        gas,
        intake: ValveSpec {
            d_m: 0.0466,
            l_max_m: 0.00842,
            cd: 0.5,
            open_deg: 350.0,
            close_deg: 580.0,
            lift: LiftLaw::Sin2,
        },
        exhaust: ValveSpec {
            d_m: 0.0425,
            l_max_m: 0.01166,
            cd: 0.6,
            open_deg: 140.0,
            close_deg: 370.0,
            lift: LiftLaw::Sin2,
        },
        valves,
        woschni: Woschni {
            c1: 3.26,
            c2_gas_exchange: 6.18,
            c2_closed: 2.28,
            c3_m_per_s_k: 3.24e-3,
            n_motored: 1.32,
            lift_blend_m: 0.5e-3,
            eps_p_pa: 1.0e3,
            scale: woschni,
        },
        crown_factor: 1.0,
        release: ReleaseSpec {
            beta: 0.1,
            m_premixed: 3.0,
            dur_premixed_deg: 7.0,
            m_diffusion: 0.9,
            dur_diffusion_deg: [70.0, 0.0, 0.0],
            dur_rpm_bounds: None,
        },
        soi_deg: -2.5,
        cetane: 44.0,
        ignition: Ignition::HardenbergHase,
        n_c: 1.35,
        source,
    }
}

const IDEAL: GasModel = GasModel::Ideal {
    r_j_per_kg_k: 287.0,
    cv_j_per_kg_k: 717.5,
};

fn env(g: &GasModel) -> Env {
    Env {
        im: point(g, 234.8e3, 337.0, 0.0),
        em: point(g, 258.7e3, 884.0, 0.5),
        cc: point(g, 99.0e3, 360.0, 0.0),
        t_wall_k: 398.0,
        t_fuel_k: 313.15,
        dtheta_soi_deg: 0.0,
        a_c_wear: 0.0,
    }
}

/// Integrates one cylinder of `bank` at speed `omega` from local angle `th0` to `th1` in
/// `n` steps with `latch` fixed, recording `(θ, p, T, V)` at every step end.
#[allow(clippy::too_many_arguments)]
fn integrate(
    bank: &Bank,
    y: &mut [f64; NS],
    latch: &Latch,
    omega: f64,
    th0: f64,
    th1: f64,
    n: usize,
    env: &Env,
) -> Vec<[f64; 4]> {
    let dth = (th1 - th0) / n as f64;
    let h = dth / omega;
    let mut rk = Rk4::new(NS);
    let faults = CylinderFaults::default();
    let mut t = env.im.t_k;
    let mut out = Vec::with_capacity(n + 1);
    let (p, tt, v, _) = bank.charge(0, y, th0, t).unwrap();
    out.push([th0, p, tt, v]);
    for k in 0..n {
        let a = th0 + k as f64 * dth;
        t = bank.charge(0, y, a, t).unwrap().1;
        rk.step(y, h, |s, ys, d| {
            let th = a + [0.0, 0.5, 0.5, 1.0][s] * dth;
            bank.rates(0, ys, th, omega, latch, &faults, env, t, d)
                .map(|_| ())
        })
        .unwrap();
        let (p, tt, v, _) = bank.charge(0, y, a + dth, t).unwrap();
        out.push([a + dth, p, tt, v]);
    }
    out
}

/// A closed cylinder (no valves, no wall heat) at bottom dead centre with air at 1 bar
/// and 300 K, and its latch with combustion quantity `q` at intake valve closing.
fn closed_start(bank: &Bank, env: &Env, q: f64, omega: f64) -> ([f64; NS], Latch) {
    let mut y = [0.0; NS];
    let air = point(&bank.params().gas, 1.0e5, 300.0, 0.0);
    bank.fill(&mut y, &air, 3.0 * PI);
    let latch = bank.latch(0, &y, 3.0 * PI, omega, q, env, 300.0).unwrap();
    (y, latch)
}

/// Motored, closed and adiabatic with constant properties: compression and expansion
/// are isentropic, so `p V^γ` stays at its start value along the whole stroke pair, the
/// cylinder returns to its start state, and the net work vanishes.
#[test]
fn closed_motored_cycle_is_isentropic_with_constant_properties() {
    let bank = Bank::new(params(IDEAL, false, 0.0, Source::Heat)).unwrap();
    let e = env(&IDEAL);
    let omega = 2200.0 * PI / 30.0;
    let (mut y, latch) = closed_start(&bank, &e, 0.0, omega);
    let gamma = 1.4;
    let tr = integrate(&bank, &mut y, &latch, omega, 3.0 * PI, 5.0 * PI, 1440, &e);
    let c0 = tr[0][1] * tr[0][3].powf(gamma);
    let worst = tr
        .iter()
        .map(|r| (r[1] * r[3].powf(gamma) / c0 - 1.0).abs())
        .fold(0.0, f64::max);
    assert!(worst < 1e-10, "p V^gamma drift {worst:e}");
    let p_peak = tr.iter().map(|r| r[1]).fold(0.0, f64::max);
    // Peak at top dead centre: 1 bar times r_c^γ.
    assert!(
        (p_peak / (1.0e5 * 19f64.powf(1.4)) - 1.0).abs() < 1e-9,
        "{p_peak}"
    );
    assert!((tr.last().unwrap()[2] - 300.0).abs() < 1e-8);
    let w = y[esim_cycle::cylinder::ix::W_P];
    assert!(
        w.abs() < 1e-9 * tr.iter().map(|r| r[1]).sum::<f64>() * bank.kinematics().v_s_m3 / 1440.0
    );
}

/// Motored, closed and adiabatic with the working gas: the entropy of the charge stays
/// constant to the integrator's accuracy, and the temperature at top dead centre equals
/// the isentropic temperature of `esim-thermo` for the pressure ratio reached.
#[test]
fn closed_motored_cycle_is_isentropic_with_the_working_gas() {
    let wg = gas();
    let g = GasModel::Thermo(wg);
    let bank = Bank::new(params(g, false, 0.0, Source::Heat)).unwrap();
    let e = env(&g);
    let omega = 2200.0 * PI / 30.0;
    let (mut y, latch) = closed_start(&bank, &e, 0.0, omega);
    let tr = integrate(&bank, &mut y, &latch, omega, 3.0 * PI, 5.0 * PI, 1440, &e);
    let air = wg.mixture(0.0).unwrap();
    let s0 = air.s_j_per_kg_k(tr[0][2], tr[0][1]);
    let worst = tr
        .iter()
        .map(|r| (air.s_j_per_kg_k(r[2], r[1]) - s0).abs())
        .fold(0.0, f64::max);
    assert!(worst < 1e-7, "entropy drift {worst:e} J/(kg K)");
    let top = tr.iter().max_by(|a, b| a[1].total_cmp(&b[1])).unwrap();
    let t_is = air
        .temperature_after_isentropic(tr[0][2], top[1] / tr[0][1])
        .unwrap();
    assert!((top[2] - t_is).abs() < 1e-6, "{} vs {t_is}", top[2]);
}

/// With constant properties a closed adiabatic cylinder obeys exactly
/// `p V^γ = p_0 V_0^γ + (γ − 1) ∫ V^(γ−1) dQ` for any heat release. The simulated pressure
/// matches this quadrature (Simpson on a ten times finer grid) at every step.
#[test]
fn heat_release_follows_the_exact_constant_property_identity() {
    let mut p = params(IDEAL, false, 0.0, Source::Heat);
    p.ignition = Ignition::Fixed(0.0);
    p.soi_deg = -10.0;
    p.release = ReleaseSpec {
        beta: 0.0,
        m_premixed: 2.0,
        dur_premixed_deg: 10.0,
        m_diffusion: 2.0,
        dur_diffusion_deg: [40.0, 0.0, 0.0],
        dur_rpm_bounds: None,
    };
    let bank = Bank::new(p).unwrap();
    let e = env(&IDEAL);
    let omega = 1500.0 * PI / 30.0;
    let q = 1500.0;
    let (mut y, latch) = closed_start(&bank, &e, q, omega);
    let n = 1440;
    let tr = integrate(&bank, &mut y, &latch, omega, 3.0 * PI, 5.0 * PI, n, &e);
    let gamma: f64 = 1.4;
    let kin = *bank.kinematics();
    let vol = |th: f64| kin.volume_m3(kin.travel(th).s_m);
    let dq = |th: f64| {
        let phi = esim_cycle::wrap_cycle(th - latch.soc_rad);
        if phi < latch.window_rad {
            q * latch.release.rate(phi)
        } else {
            0.0
        }
    };
    let c0 = tr[0][1] * tr[0][3].powf(gamma);
    let mut integral = 0.0;
    let mut worst: f64 = 0.0;
    for w in tr.windows(2) {
        let (a, b) = (w[0][0], w[1][0]);
        let m = 10;
        let hh = (b - a) / (2 * m) as f64;
        let f = |th: f64| vol(th).powf(gamma - 1.0) * dq(th);
        let mut s = f(a) + f(b);
        for k in 1..2 * m {
            s += if k % 2 == 1 { 4.0 } else { 2.0 } * f(a + k as f64 * hh);
        }
        integral += s * hh / 3.0;
        let expect = c0 + (gamma - 1.0) * integral;
        let got = w[1][1] * w[1][3].powf(gamma);
        worst = worst.max((got / expect - 1.0).abs());
    }
    assert!(worst < 1e-8, "identity residual {worst:e}");
}

/// Constant-volume limit: heat `Q` released at top dead centre over a vanishing duration
/// raises the expansion work over the motored cylinder by `Q (1 − r_c^(1−γ))`, the Otto
/// efficiency. The deficit shrinks with the square of the duration (4 and 2 degrees) and
/// is below 2e-5 at 1 degree, where the step resolution limits it.
#[test]
fn short_heat_release_approaches_the_otto_efficiency() {
    let eta_otto = 1.0 - 19f64.powf(-0.4);
    let omega = 1500.0 * PI / 30.0;
    let q = 1000.0;
    let mut errs = Vec::new();
    for dur in [4.0, 2.0, 1.0] {
        let mut p = params(IDEAL, false, 0.0, Source::Heat);
        p.ignition = Ignition::Fixed(0.0);
        p.release = ReleaseSpec {
            beta: 1.0,
            m_premixed: 2.0,
            dur_premixed_deg: dur,
            m_diffusion: 2.0,
            dur_diffusion_deg: [dur, 0.0, 0.0],
            dur_rpm_bounds: None,
        };
        // The 50 % burned point of W(m = 2) at 0.4645 of the duration on top dead centre.
        p.soi_deg = -0.4645 * dur;
        let bank = Bank::new(p).unwrap();
        let e = env(&IDEAL);
        let steps = 7200;
        let w_bdc = |qq: f64| {
            let (mut y, latch) = closed_start(&bank, &e, qq, omega);
            integrate(&bank, &mut y, &latch, omega, 3.0 * PI, 5.0 * PI, steps, &e);
            y[esim_cycle::cylinder::ix::W_P]
        };
        let eta = (w_bdc(q) - w_bdc(0.0)) / q;
        errs.push(eta_otto - eta);
    }
    assert!(errs[0] > 0.0 && errs[1] > 0.0, "{errs:?}");
    assert!(errs[2].abs() < 2e-5, "{errs:?}");
    let order = (errs[0] / errs[1]).log2();
    assert!((1.8..2.2).contains(&order), "order {order}, {errs:?}");
}

fn fired_spec(g: &GasModel, step: f64) -> SteadySpec {
    SteadySpec {
        omega_rad_per_s: 2200.0 * PI / 30.0,
        q: 75.76e-6,
        env: env(g),
        faults: CylinderFaults::default(),
        step_deg: step,
        tol: 1e-10,
        max_cycles: 80,
    }
}

/// A fired cycle with valve flows, wall heat and the working gas closes its mass and
/// energy balances to rounding: the change of the charge equals the integrated flows,
/// because the integrals advance with the same Runge–Kutta stages as the state.
#[test]
fn fired_cycle_closes_mass_and_energy_to_rounding() {
    let g = GasModel::Thermo(gas());
    let bank = Bank::new(params(g, true, 1.0, Source::Fuel)).unwrap();
    let c = steady_cycle(&bank, &fired_spec(&g, 0.5), None, false).unwrap();
    let s = c.stats;
    assert!(
        s.mass_residual_kg().abs() < 1e-14 * s.m_iv_kg,
        "{:e}",
        s.mass_residual_kg()
    );
    let scale = s.fuel_e_j + s.h_iv_j.abs() + s.h_ev_j.abs();
    assert!(
        s.energy_residual_j().abs() < 1e-13 * scale,
        "{:e}",
        s.energy_residual_j()
    );
    // Periodic: the charge returns to its start state.
    assert!(s.dm_kg.abs() < 1e-8 * s.m_iv_kg);
    assert!(s.du_j.abs() < 1e-7 * scale);
    // Burned-gas books: the burned mass leaving equals what entered plus what the fuel
    // created, 1 + afr_s η_c per kg of fuel.
    let created = s.fuel_kg * c.latch.burned_per_q;
    let residual = s.mb_ev_kg - s.mb_iv_kg - created + s.dmb_kg;
    assert!(residual.abs() < 1e-8 * s.m_ev_kg, "{residual:e}");
}

/// A motored cylinder with valves and wall heat: periodic, so the cycle's net work and
/// the enthalpy carried through it equal the heat lost (first law over a cycle).
#[test]
fn motored_cycle_work_and_heat_balance() {
    let g = GasModel::Thermo(gas());
    let bank = Bank::new(params(g, true, 1.0, Source::Fuel)).unwrap();
    let mut spec = fired_spec(&g, 0.5);
    spec.q = 0.0;
    let c = steady_cycle(&bank, &spec, None, false).unwrap();
    let s = c.stats;
    let lhs = s.h_iv_j - s.h_ev_j;
    let rhs = s.q_wall_j + s.w_net_j;
    assert!((lhs - rhs).abs() < 1e-7 * s.h_iv_j.abs(), "{lhs} vs {rhs}");
    assert_eq!(s.fuel_kg, 0.0);
    assert!(s.w_net_j < 0.0, "a motored cycle absorbs work");
}

/// Convergence with step size: the fired cycle's net work, air flow and wall heat at 2,
/// 1, 0.5 and 0.25 degrees against 0.0625 degrees. The errors fall at least as the square
/// of the step, and at the production step of 0.5 degrees they are below 1e-4.
#[test]
fn fired_cycle_converges_with_step_size() {
    let g = GasModel::Thermo(gas());
    let bank = Bank::new(params(g, true, 1.0, Source::Fuel)).unwrap();
    let run = |step: f64| {
        steady_cycle(&bank, &fired_spec(&g, step), None, false)
            .unwrap()
            .stats
    };
    let r = run(0.0625);
    let steps = [2.0, 1.0, 0.5, 0.25];
    let errs: Vec<[f64; 3]> = steps
        .iter()
        .map(|&h| {
            let s = run(h);
            [
                (s.w_net_j / r.w_net_j - 1.0).abs(),
                (s.m_iv_kg / r.m_iv_kg - 1.0).abs(),
                (s.q_wall_j / r.q_wall_j - 1.0).abs(),
            ]
        })
        .collect();
    for q in 0..3 {
        assert!(errs[2][q] < 1e-4, "{errs:?}");
        let order = (errs[0][q] / errs[2][q]).log2() / 2.0;
        assert!(order > 1.9, "quantity {q}: order {order}, {errs:?}");
    }
}

fn engine_params(g: GasModel, m_rec: f64, step: f64) -> EngineParams {
    EngineParams {
        bank: params(g, true, 1.0, Source::Fuel),
        tdc_deg: tdc_from_firing_order(&[1, 3, 4, 2]).unwrap(),
        j_engine_kg_m2: 1.29,
        m_rec_kg: m_rec,
        omega_eps_rad_per_s: 2.0,
        friction: Friction::liu(LiuPolynomial {
            c_f0_pa: 0.0,
            c_f1_pa_per_rpm: 0.0,
            c_f2_pa_per_kg: 0.0,
            c_f3_pa_per_kg_rpm: 0.0,
        }),
        step_deg: step,
    }
}

fn tick_inputs(g: &GasModel, q: f64, load: f64) -> esim_cycle::TickInputs {
    let e = env(g);
    esim_cycle::TickInputs {
        im: e.im,
        em: e.em,
        cc: e.cc,
        q_fuel_kg: q,
        t_metal_k: 398.0,
        t_oil_k: 373.0,
        t_fuel_k: 313.15,
        dtheta_soi_deg: 0.0,
        load_torque_n_m: load,
        j_load_kg_m2: 0.0,
        p_acc_w: 0.0,
        friction_wear: FrictionWear::default(),
        a_c_wear: 0.0,
    }
}

/// The firing order 1-3-4-2 puts firing top dead centres 180 degrees apart.
#[test]
fn firing_order_sets_top_dead_centres() {
    assert_eq!(
        tdc_from_firing_order(&[1, 3, 4, 2]).unwrap(),
        vec![0.0, 540.0, 180.0, 360.0]
    );
    assert!(tdc_from_firing_order(&[1, 3, 3, 2]).is_err());
}

/// Per tick of the free crank: the cylinders' storage change equals the flows across the
/// bank's boundary to rounding (mass, burned mass, energy), and the kinetic energy
/// `½ J(θ) ω²` with the varying inertia of the reciprocating masses changes by the crank
/// work less friction, accessory and load work within the integrator's accuracy.
#[test]
fn engine_ticks_close_mass_energy_and_kinetic_energy() {
    let g = GasModel::Thermo(gas());
    let x = tick_inputs(&g, 75.76e-6, 380.0);
    let p = engine_params(g, 1.6, 0.5);
    let bank = Bank::new(p.bank).unwrap();
    let start = steady_cycle(&bank, &fired_spec(&g, 0.5), None, false).unwrap();
    let omega = 2200.0 * PI / 30.0;
    let mut e = CaEngine::new(&p, CrankMode::Free, 0.0, omega, &x, Some(&start)).unwrap();
    let mut worst_ke: f64 = 0.0;
    for _ in 0..200 {
        let t = e.step(1.0e-3, &x).unwrap();
        let m = t.storage.m_kg + t.exhaust.m_kg + t.blowby.m_kg - t.intake.m_kg - t.fuel_kg;
        let scale_m = t.intake.m_kg.abs() + t.exhaust.m_kg.abs() + t.fuel_kg;
        assert!(m.abs() < 1e-13 * scale_m, "mass {m:e}");
        let en = t.storage.e_j + t.exhaust.e_j + t.blowby.e_j - t.intake.e_j - t.fuel_e_j
            + t.q_wall_j
            + t.w_piston_j;
        let scale_e = t.fuel_e_j + t.intake.e_j.abs() + t.exhaust.e_j.abs() + t.w_piston_j.abs();
        assert!(en.abs() < 1e-12 * scale_e, "energy {en:e}");
        let ke = (t.ke_end_j - t.ke_start_j) - (t.w_crank_j - t.w_fric_j - t.w_acc_j - t.w_load_j);
        worst_ke = worst_ke.max(ke.abs() / (t.w_crank_j.abs() + t.w_load_j.abs()));
    }
    assert!(worst_ke < 1e-7, "kinetic energy residual {worst_ke:e}");
}

/// Samples of the free crank's speed and the imposed crank's gas torque, one per tick of
/// one substep, over `cycles` cycles after `settle` cycles.
fn speed_trace(
    e: &mut CaEngine,
    x: &esim_cycle::TickInputs,
    settle: usize,
    cycles: usize,
    n: usize,
) -> Vec<(f64, f64, f64)> {
    let omega = e.omega();
    let dt = 4.0 * PI / (omega * n as f64);
    for _ in 0..settle * n {
        e.step(dt, x).unwrap();
    }
    let mut out = Vec::with_capacity(cycles * n);
    let mut theta = 0.0;
    for _ in 0..cycles * n {
        let t = e.step(dt, x).unwrap();
        theta += t.theta_advance_rad;
        out.push((theta, t.omega_end, t.w_crank_j / t.theta_advance_rad));
    }
    out
}

/// Fourier amplitude of order `k` (per crank revolution) of samples `(θ, v)` over whole
/// cycles, after removing the mean and a linear trend.
fn amplitude(s: &[(f64, f64)], k: f64) -> f64 {
    let n = s.len() as f64;
    let (mt, mv) = s
        .iter()
        .fold((0.0, 0.0), |a, x| (a.0 + x.0 / n, a.1 + x.1 / n));
    let slope = s.iter().map(|x| (x.0 - mt) * (x.1 - mv)).sum::<f64>()
        / s.iter().map(|x| (x.0 - mt).powi(2)).sum::<f64>();
    let (mut c, mut d) = (0.0, 0.0);
    for &(th, v) in s {
        let r = v - mv - slope * (th - mt);
        c += r * (k * th).cos();
        d += r * (k * th).sin();
    }
    2.0 * (c * c + d * d).sqrt() / n
}

/// Crank speed fluctuation from the torque harmonics: with constant inertia (no
/// reciprocating mass), no friction and the load at the mean gas torque, the crank
/// equation `J ω dω/dθ = Tq(θ) − T̄q` gives a speed harmonic `T_k / (J ω̄ k)` for each
/// torque harmonic of order `k` (within 3 % at order 2 and 5 % at order 4). The four-cylinder firing order excites orders 2 and 4
/// (multiples of z/2); orders 0.5 and 1 are absent with equal cylinders and appear with a
/// misfire in cylinder 3, whose segment alone decelerates the crank.
#[test]
fn speed_fluctuation_matches_torque_harmonics_and_firing_order() {
    let g = GasModel::Thermo(gas());
    let p = engine_params(g, 0.0, 0.5);
    let bank = Bank::new(p.bank).unwrap();
    let start = steady_cycle(&bank, &fired_spec(&g, 0.5), None, false).unwrap();
    let omega = 1500.0 * PI / 30.0;
    let x0 = tick_inputs(&g, 75.76e-6, 0.0);
    let n = 1440;
    // Imposed speed: the gas torque over two cycles.
    let mut imposed = CaEngine::new(&p, CrankMode::Imposed, 0.0, omega, &x0, Some(&start)).unwrap();
    let tq = speed_trace(&mut imposed, &x0, 3, 2, n);
    let tq_mean = tq.iter().map(|s| s.2).sum::<f64>() / tq.len() as f64;
    let tq_s: Vec<(f64, f64)> = tq.iter().map(|s| (s.0, s.2)).collect();
    // Free crank with the load at the mean torque.
    let x = tick_inputs(&g, 75.76e-6, tq_mean);
    let mut free = CaEngine::new(&p, CrankMode::Free, 0.0, omega, &x, Some(&start)).unwrap();
    let sp = speed_trace(&mut free, &x, 3, 2, n);
    let sp_s: Vec<(f64, f64)> = sp.iter().map(|s| (s.0, s.1)).collect();
    let w_mean = sp.iter().map(|s| s.1).sum::<f64>() / sp.len() as f64;
    // The linear relation neglects the speed's own variation in `1/(J ω)` and in the gas
    // torque: second-order terms of a few per cent at order 4.
    for (k, tol) in [(2.0, 0.03), (4.0, 0.05)] {
        let predicted = amplitude(&tq_s, k) / (1.29 * w_mean * k);
        let got = amplitude(&sp_s, k);
        assert!(
            (got / predicted - 1.0).abs() < tol,
            "order {k}: {got} vs {predicted}"
        );
    }
    let a2 = amplitude(&sp_s, 2.0);
    let h05 = amplitude(&sp_s, 0.5);
    assert!(h05 < 0.05 * a2, "{}", h05 / a2);
    assert!(amplitude(&sp_s, 1.0) < 0.05 * a2);
    // Misfire in cylinder 3: half orders appear.
    let mut mis = CaEngine::new(&p, CrankMode::Free, 0.0, omega, &x, Some(&start)).unwrap();
    mis.set_faults(
        2,
        CylinderFaults {
            fuel_factor: 0.0,
            leak_area_m2: 0.0,
        },
    );
    let ms = speed_trace(&mut mis, &x, 1, 2, n);
    let ms_s: Vec<(f64, f64)> = ms.iter().map(|s| (s.0, s.1)).collect();
    assert!(amplitude(&ms_s, 0.5) > 5.0 * h05.max(0.02 * a2));
    // The crank decelerates over the 180 degrees after cylinder 3's firing top dead
    // centre (180 degrees in the cycle) and accelerates after the others'.
    let mean_in = |lo: f64, hi: f64| {
        let v: Vec<f64> = ms
            .iter()
            .filter(|s| {
                let a = esim_cycle::wrap_cycle(s.0);
                a >= lo && a < hi
            })
            .map(|s| s.1)
            .collect();
        v.iter().sum::<f64>() / v.len() as f64
    };
    let segs: Vec<f64> = [0.0f64, 540.0, 180.0, 360.0]
        .iter()
        .map(|&c| {
            let c = c.to_radians();
            mean_in(c + PI - 0.1, c + PI) - mean_in(c, c + 0.1)
        })
        .collect();
    let slowest = segs
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))
        .unwrap()
        .0;
    assert_eq!(slowest, 2, "{segs:?}");
}

/// Below the compression autoignition threshold (`p_tdc < 13.4 bar`), the cylinder misfires
/// (`eta_c = 0`) instead of igniting with a clamped delay; `dtheta_soi_deg` shifts SOC.
#[test]
fn compression_below_autoignition_misfires_and_soi_shift_moves_soc() {
    let g = GasModel::Thermo(gas());
    let bp = params(g, true, 1.0, Source::Fuel);
    let bank = Bank::new(bp).unwrap();
    let e = env(&g);
    let mut y = [0.0; NS];
    let ivc = bank.intake_valve().close_rad();
    let omega = 1500.0 * PI / 30.0;
    // Nominal charge: ignites and `dtheta_soi_deg = +5.0` retards SOC by 5 deg.
    bank.fill(&mut y, &e.im, ivc);
    let l0 = bank.latch(0, &y, ivc, omega, 50e-6, &e, e.im.t_k).unwrap();
    assert!(l0.eta_c > 0.5);
    let mut e_ret = e;
    e_ret.dtheta_soi_deg = 5.0;
    let l_ret = bank
        .latch(0, &y, ivc, omega, 50e-6, &e_ret, e.im.t_k)
        .unwrap();
    let shift_deg = esim_cycle::wrap_cycle(l_ret.soc_rad - l0.soc_rad).to_degrees();
    assert!((shift_deg - 5.0).abs() < 1e-9, "shift = {shift_deg}");
    // Severe compression loss (low trapped pressure -> p_tdc < 13.4 bar): misfires.
    let low = point(&g, 20.0e3, 300.0, 0.0);
    bank.fill(&mut y, &low, ivc);
    let l_mis = bank.latch(0, &y, ivc, omega, 50e-6, &e, low.t_k).unwrap();
    assert_eq!(l_mis.eta_c, 0.0, "expected misfire below 13.4 bar TDC");
}
