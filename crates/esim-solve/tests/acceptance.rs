//! Acceptance tests for `esim-solve`, written against independent references:
//! analytic solutions, published stability results and invariant identities.

use esim_solve::{
    DormandPrince, NewtonOptions, OdeSystem, Rk4, Sdirk, SdirkMethod, SolveError, Tolerances,
};

// ------------------------------------------------------------------ systems

/// y' = y cos t, y(0) = 1; exact solution y(t) = exp(sin t)
/// (separable: d(log y) = cos t dt).
struct Oscillator;
impl OdeSystem for Oscillator {
    fn dim(&self) -> usize {
        1
    }
    fn rhs(&mut self, t: f64, y: &[f64], dydt: &mut [f64]) {
        dydt[0] = y[0] * t.cos();
    }
}

/// Prothero-Robinson problem y' = lambda (y - sin t) + cos t, y(0) = 0;
/// exact solution y = sin t for every lambda (Prothero and Robinson 1974).
/// With lambda = -1e6 and h = 0.01 the problem is stiff: h*lambda = -1e4.
struct ProtheroRobinson {
    lambda: f64,
}
impl OdeSystem for ProtheroRobinson {
    fn dim(&self) -> usize {
        1
    }
    fn rhs(&mut self, t: f64, y: &[f64], dydt: &mut [f64]) {
        dydt[0] = self.lambda * (y[0] - t.sin()) + t.cos();
    }
}

/// y' = -y; exact solution y(t) = y(0) e^-t.
struct Decay;
impl OdeSystem for Decay {
    fn dim(&self) -> usize {
        1
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        dydt[0] = -y[0];
    }
}

/// Three volumes exchanging mass through nonlinear flows
/// q_ij = k * sign(m_i - m_j) * sqrt(|m_i - m_j|). The flows are
/// antisymmetric, so the total mass is an exact invariant of the ODE.
struct ThreeTanks {
    k: f64,
}
impl OdeSystem for ThreeTanks {
    fn dim(&self) -> usize {
        3
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let k = self.k;
        let d01 = y[0] - y[1];
        let d12 = y[1] - y[2];
        let d20 = y[2] - y[0];
        let q01 = k * d01.signum() * d01.abs().sqrt();
        let q12 = k * d12.signum() * d12.abs().sqrt();
        let q20 = k * d20.signum() * d20.abs().sqrt();
        dydt[0] = -q01 + q20;
        dydt[1] = q01 - q12;
        dydt[2] = q12 - q20;
    }
}

/// Prothero-Robinson problem with state-dependent stiffness:
/// x' = 1, y' = -(k0 + k1 x) (y - sin x) + cos x, x(0) = y(0) = 0; exact
/// solution x = t, y = sin t for every k0, k1 (Prothero and Robinson 1974,
/// with the decay rate a function of the state x). A step from x = 0 forms
/// its Jacobian where the decay rate is k0, while its stages lie where it is
/// k0 + k1 x, thousands of times larger: the stiffness grows inside the
/// step, as for a compressor flow state entering the steep reverse-flow
/// branch.
struct Stiffening {
    k0: f64,
    k1: f64,
}
impl OdeSystem for Stiffening {
    fn dim(&self) -> usize {
        2
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let x = y[0];
        dydt[0] = 1.0;
        dydt[1] = -(self.k0 + self.k1 * x) * (y[1] - x.sin()) + x.cos();
    }
}

/// x' = 1, y' = -y, with NaN derivatives once x exceeds `x_bad`.
struct BadBeyond {
    x_bad: f64,
}
impl OdeSystem for BadBeyond {
    fn dim(&self) -> usize {
        2
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        if y[0] > self.x_bad {
            dydt.fill(f64::NAN);
        } else {
            dydt[0] = 1.0;
            dydt[1] = -y[1];
        }
    }
}

/// Right-hand side that always returns NaN.
struct Nonsense;
impl OdeSystem for Nonsense {
    fn dim(&self) -> usize {
        1
    }
    fn rhs(&mut self, _t: f64, _y: &[f64], dydt: &mut [f64]) {
        dydt[0] = f64::NAN;
    }
}

/// y' = c - lambda * s(y) * y with slope factor s = a for y > 0 and s = b for
/// y <= 0: a stiff linear decay whose rate has a kink at y = 0, like the flow
/// of a restriction whose upstream side switches at zero pressure difference.
/// Started at y = 0 with c < 0, the solution moves to the b side, while the
/// forward-difference Jacobian at the start sees the a side.
struct Kinked {
    lambda: f64,
    a: f64,
    b: f64,
    c: f64,
}
impl OdeSystem for Kinked {
    fn dim(&self) -> usize {
        1
    }
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let s = if y[0] > 0.0 { self.a } else { self.b };
        dydt[0] = self.c - self.lambda * s * y[0];
    }
}

// ------------------------------------------------------------------ helpers

/// Uniform wrapper over the four fixed-step solvers used by the tests.
enum Stepper {
    Rk4(Rk4),
    Dopri5(DormandPrince),
    Sdirk2(Sdirk),
    Sdirk3(Sdirk),
}

impl Stepper {
    fn new_rk4(n: usize) -> Stepper {
        Stepper::Rk4(Rk4::new(n))
    }
    fn new_dopri5(n: usize) -> Stepper {
        Stepper::Dopri5(DormandPrince::new(
            n,
            Tolerances {
                rtol: 1.0e-8,
                atol: 1.0e-12,
                h_init: None,
                h_min: 1.0e-12,
                h_max: 1.0,
                max_steps: 1_000_000,
            },
        ))
    }
    fn new_sdirk(method: SdirkMethod, n: usize) -> Stepper {
        let sdirk = Sdirk::new(
            n,
            method,
            NewtonOptions {
                tol: 1.0e-12,
                max_iter: 50,
            },
        );
        match method {
            SdirkMethod::Two => Stepper::Sdirk2(sdirk),
            SdirkMethod::Three => Stepper::Sdirk3(sdirk),
        }
    }
    fn advance<S: OdeSystem>(&mut self, sys: &mut S, t: f64, y: &mut [f64], h: f64) {
        match self {
            Stepper::Rk4(s) => s.step(sys, t, y, h),
            Stepper::Dopri5(s) => s.step_fixed(sys, t, y, h),
            Stepper::Sdirk2(s) | Stepper::Sdirk3(s) => {
                s.step(sys, t, y, h).expect("SDIRK step failed");
            }
        }
    }
}

/// Global errors of a fixed-step solver on the oscillator problem at t = 2
/// for h = 0.1, 0.05, 0.025, 0.0125 (20, 40, 80, 160 steps), against the
/// analytic solution exp(sin t).
fn oscillator_errors(stepper: &mut Stepper) -> [f64; 4] {
    let hs = [0.1_f64, 0.05, 0.025, 0.0125];
    let nsteps = [20_usize, 40, 80, 160];
    let mut sys = Oscillator;
    let mut errs = [0.0_f64; 4];
    for (i, &h) in hs.iter().enumerate() {
        let mut y = [1.0_f64];
        let mut t = 0.0_f64;
        for _ in 0..nsteps[i] {
            stepper.advance(&mut sys, t, &mut y, h);
            t += h;
        }
        let exact = t.sin().exp();
        errs[i] = (y[0] - exact).abs();
    }
    errs
}

/// Mean observed order log2(e_h / e_h/2) over the three step halulings.
fn mean_order(errs: &[f64; 4]) -> f64 {
    let mut sum = 0.0;
    for i in 0..3 {
        sum += (errs[i] / errs[i + 1]).log2();
    }
    sum / 3.0
}

// ------------------------------------------------- convergence order tests

#[test]
fn rk4_observed_order_four() {
    let errs = oscillator_errors(&mut Stepper::new_rk4(1));
    let order = mean_order(&errs);
    assert!(
        (order - 4.0).abs() <= 0.2,
        "RK4 observed order = {order:.3}, errors = {errs:?}"
    );
}

#[test]
fn dopri5_fixed_step_observed_order_five() {
    let errs = oscillator_errors(&mut Stepper::new_dopri5(1));
    let order = mean_order(&errs);
    assert!(
        (order - 5.0).abs() <= 0.3,
        "DOPRI5 fixed-step observed order = {order:.3}, errors = {errs:?}"
    );
}

#[test]
fn sdirk_two_observed_order_two() {
    let errs = oscillator_errors(&mut Stepper::new_sdirk(SdirkMethod::Two, 1));
    let order = mean_order(&errs);
    assert!(
        (order - 2.0).abs() <= 0.2,
        "SDIRK Two observed order = {order:.3}, errors = {errs:?}"
    );
}

#[test]
fn sdirk_three_observed_order_three() {
    let errs = oscillator_errors(&mut Stepper::new_sdirk(SdirkMethod::Three, 1));
    let order = mean_order(&errs);
    assert!(
        (order - 3.0).abs() <= 0.2,
        "SDIRK Three observed order = {order:.3}, errors = {errs:?}"
    );
}

// ------------------------------------------------------------- stiffness

#[test]
fn stiff_prothero_robinson_sdirk_tracks_rk4_blows_up() {
    // h = 0.01 with lambda = -1e6 gives h*lambda = -1e4, far outside the
    // absolute-stability region of explicit RK4 (|R(z)| <= 1 needs
    // |z| <~ 2.8), while the L-stable SDIRK methods must track sin t.
    let mut sys = ProtheroRobinson { lambda: -1.0e6 };
    for mut stepper in [
        Stepper::new_sdirk(SdirkMethod::Two, 1),
        Stepper::new_sdirk(SdirkMethod::Three, 1),
    ] {
        let mut y = [0.0_f64];
        let mut t = 0.0_f64;
        for _ in 0..100 {
            stepper.advance(&mut sys, t, &mut y, 0.01);
            t += 0.01;
        }
        let err = (y[0] - 1.0_f64.sin()).abs();
        assert!(err < 1.0e-3, "SDIRK error at t=1 = {err:e}");
    }
    let mut rk = Rk4::new(1);
    let mut y = [0.0_f64];
    let mut t = 0.0_f64;
    for _ in 0..100 {
        rk.step(&mut sys, t, &mut y, 0.01);
        t += 0.01;
    }
    let err = (y[0] - 1.0_f64.sin()).abs();
    assert!(
        err.is_nan() || err > 1.0e3,
        "RK4 should blow up, got error {err:e}"
    );
}

// -------------------------------------------------------------- invariant

#[test]
fn three_tanks_mass_conserved_by_all_methods() {
    // The total mass is an exact invariant of the ODE (antisymmetric flows),
    // so every consistent method must preserve it to roundoff over 1000
    // steps of h = 0.01.
    let y0 = [1.0_f64, 0.5, 0.25];
    let total0: f64 = y0.iter().sum();
    let mut sys = ThreeTanks { k: 0.01 };
    let steppers = [
        Stepper::new_rk4(3),
        Stepper::new_dopri5(3),
        Stepper::new_sdirk(SdirkMethod::Two, 3),
        Stepper::new_sdirk(SdirkMethod::Three, 3),
    ];
    for mut stepper in steppers {
        let mut y = y0;
        let mut t = 0.0_f64;
        for _ in 0..1000 {
            stepper.advance(&mut sys, t, &mut y, 0.01);
            t += 0.01;
        }
        let drift = (y.iter().sum::<f64>() - total0).abs() / total0;
        assert!(drift < 1.0e-13, "mass drift = {drift:e}");
    }
}

// ------------------------------------------------------- adaptive DOPRI5

#[test]
fn adaptive_dopri5_endpoint_and_accuracy() {
    // y' = -y from 0 to 10 with rtol = 1e-8, atol = 1e-12: the integration
    // must land exactly on t1 and the relative error against e^-10 must be
    // below 1e-7.
    let mut sys = Decay;
    let mut dp = DormandPrince::new(
        1,
        Tolerances {
            rtol: 1.0e-8,
            atol: 1.0e-12,
            h_init: None,
            h_min: 1.0e-12,
            h_max: 10.0,
            max_steps: 100_000,
        },
    );
    let mut y = [1.0_f64];
    let stats = dp
        .integrate(&mut sys, 0.0, &mut y, 10.0)
        .expect("integrate");
    assert_eq!(stats.t_end, 10.0);
    assert!(stats.steps > 0);
    assert!(stats.h_last > 0.0 && stats.h_last <= 10.0);
    let exact = (-10.0_f64).exp();
    let rel = (y[0] - exact).abs() / exact;
    assert!(rel < 1.0e-7, "relative error = {rel:e}");

    // An awkward endpoint with an explicit h_init: still lands exactly on t1.
    let t1 = 7.325_f64;
    let mut dp2 = DormandPrince::new(
        1,
        Tolerances {
            rtol: 1.0e-8,
            atol: 1.0e-10,
            h_init: Some(0.3),
            h_min: 1.0e-10,
            h_max: 5.0,
            max_steps: 100_000,
        },
    );
    let mut y2 = [2.0_f64];
    let stats2 = dp2
        .integrate(&mut sys, 0.5, &mut y2, t1)
        .expect("integrate");
    assert_eq!(stats2.t_end, t1);
    let exact2 = 2.0 * (-(t1 - 0.5)).exp();
    assert!((y2[0] - exact2).abs() / exact2 < 1.0e-6);

    // Backward integration (t1 < t0) of y' = -y from 2 to 0: lands exactly
    // on 0 with y(0) = 1.
    let mut dp3 = DormandPrince::new(
        1,
        Tolerances {
            rtol: 1.0e-8,
            atol: 1.0e-12,
            h_init: None,
            h_min: 1.0e-12,
            h_max: 10.0,
            max_steps: 100_000,
        },
    );
    let mut y3 = [(-2.0_f64).exp()];
    let stats3 = dp3
        .integrate(&mut sys, 2.0, &mut y3, 0.0)
        .expect("integrate");
    assert_eq!(stats3.t_end, 0.0);
    assert!((y3[0] - 1.0).abs() < 1.0e-7, "backward y = {}", y3[0]);
}

// ------------------------------------------------------------------- LU

#[test]
fn lu_six_by_six_residual_and_singular_detection() {
    use esim_solve::linalg::LuFactors;

    // Well-conditioned, strictly diagonally dominant 6x6 system with the
    // known solution x = (1, -2, 3, -4, 5, -6); b is formed independently
    // in the test, so the residual A x - b checks the solve directly.
    let a: Vec<f64> = vec![
        4.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0, 5.0, 2.0, 0.0, 1.0, 0.0, 0.0, 2.0, 6.0, 1.0, 0.0, 1.0,
        1.0, 0.0, 1.0, 7.0, 2.0, 0.0, 0.0, 1.0, 0.0, 2.0, 8.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 9.0,
    ];
    let n = 6;
    let x_true = [1.0_f64, -2.0, 3.0, -4.0, 5.0, -6.0];
    let mut b = vec![0.0; n];
    for i in 0..n {
        let mut s = 0.0;
        for j in 0..n {
            s += a[i * n + j] * x_true[j];
        }
        b[i] = s;
    }
    let lu = LuFactors::factor(&a, n).expect("nonsingular");
    let mut x = b.clone();
    lu.solve(&mut x);
    let mut residual = 0.0_f64;
    for i in 0..n {
        let mut s = 0.0;
        for j in 0..n {
            s += a[i * n + j] * x[j];
        }
        residual = residual.max((s - b[i]).abs());
        assert!((x[i] - x_true[i]).abs() < 1.0e-12, "component {i}");
    }
    assert!(residual < 1.0e-12, "residual = {residual:e}");

    // factor_in_place reuses the buffers for a second matrix.
    let mut lu2 = lu;
    let a2: Vec<f64> = vec![4.0, 1.0, 1.0, 3.0];
    lu2.factor_in_place(&a2, 2).expect("nonsingular");
    let mut b2 = vec![5.0, 4.0]; // A2 * (1, 1)
    lu2.solve(&mut b2);
    assert!((b2[0] - 1.0).abs() < 1.0e-14 && (b2[1] - 1.0).abs() < 1.0e-14);

    // Rank-deficient matrix (all-ones, rank 1) is reported, not panicked on.
    let ones = vec![1.0; 36];
    assert!(matches!(
        LuFactors::factor(&ones, 6),
        Err(SolveError::Singular { .. })
    ));
}

// --------------------------------------------------------- Newton recovery

fn stiffening_sdirk() -> Sdirk {
    Sdirk::new(
        2,
        SdirkMethod::Two,
        NewtonOptions {
            tol: 1.0e-10,
            max_iter: 50,
        },
    )
}

#[test]
fn sdirk_halving_recovers_when_stiffness_grows_inside_the_step() {
    // k1 h = 1e4 against k0 = 1: the start-of-step Jacobian underestimates the
    // stage stiffness about 3000-fold, so simplified Newton diverges at the
    // full step and Sdirk must halve.
    let h = 0.01;
    let run = || {
        let mut sys = Stiffening { k0: 1.0, k1: 1.0e6 };
        let mut sd = stiffening_sdirk();
        let mut y = [0.0_f64, 0.0];
        let stats = sd.step(&mut sys, 0.0, &mut y, h).expect("halving recovers");
        (y, stats)
    };
    let (y, stats) = run();
    assert!(stats.subdivisions >= 1, "{stats:?}");
    assert!(stats.smallest_substep < h, "{stats:?}");
    // Every failed attempt is replaced by two: the substeps form a full binary
    // tree, whatever the order in which they converged; each failed attempt
    // also re-formed its Jacobian once at its iterate before it was halved.
    assert_eq!(
        stats.jacobian_evaluations,
        1 + 2 * stats.subdivisions + stats.jacobian_refreshes
    );
    // The substeps tile [0, h] exactly: x' = 1 integrates to h to rounding.
    assert!((y[0] - h).abs() <= 4.0 * f64::EPSILON * h, "x = {}", y[0]);
    // Accurate against the exact solution y = sin t.
    let err = (y[1] - h.sin()).abs();
    assert!(err < 1.0e-8, "error {err:e}, {stats:?}");
    // Deterministic: bit-identical result and statistics on rerun.
    let (y2, stats2) = run();
    assert_eq!(y, y2);
    assert_eq!(stats, stats2);
}

#[test]
fn sdirk_without_halving_reports_newton_failure_and_keeps_y() {
    let mut sys = Stiffening { k0: 1.0, k1: 1.0e6 };
    let mut sd = stiffening_sdirk();
    sd.set_max_halvings(0);
    let mut y = [0.0_f64, 0.0];
    let err = sd.step(&mut sys, 0.0, &mut y, 0.01).unwrap_err();
    match err {
        SolveError::NewtonDidNotConverge {
            iterations, t, h, ..
        } => {
            assert_eq!(iterations, 50);
            assert_eq!(t, 0.0);
            assert_eq!(h, 0.01);
        }
        other => panic!("unexpected error {other:?}"),
    }
    assert_eq!(y, [0.0, 0.0]);
}

#[test]
fn sdirk_failure_after_partial_substeps_restores_y() {
    // Derivatives turn NaN beyond x = 0.0055: the halves up to x = 0.005
    // succeed, the substep [0.005, 0.00625] still fails at the deepest level
    // (h / 8), and the step must report the failure with y as on entry.
    let mut sys = BadBeyond { x_bad: 0.0055 };
    let mut sd = Sdirk::new(
        2,
        SdirkMethod::Three,
        NewtonOptions {
            tol: 1.0e-12,
            max_iter: 50,
        },
    );
    sd.set_max_halvings(3);
    let mut y = [0.0_f64, 1.0];
    let err = sd.step(&mut sys, 0.0, &mut y, 0.01).unwrap_err();
    assert_eq!(err, SolveError::NonFinite);
    assert_eq!(y, [0.0, 1.0]);
}

#[test]
fn sdirk_converging_steps_do_not_depend_on_the_halving_limit() {
    // Stiff Prothero-Robinson (h lambda = -1e4): every step converges at its
    // full size, so the default solver and one with halving disabled agree
    // bit for bit, one Jacobian per step.
    let run = |halvings: Option<u32>| {
        let mut sys = ProtheroRobinson { lambda: -1.0e6 };
        let mut sd = Sdirk::new(
            1,
            SdirkMethod::Three,
            NewtonOptions {
                tol: 1.0e-12,
                max_iter: 50,
            },
        );
        if let Some(n) = halvings {
            sd.set_max_halvings(n);
        }
        let mut y = [0.0_f64];
        let mut t = 0.0_f64;
        for _ in 0..100 {
            let stats = sd.step(&mut sys, t, &mut y, 0.01).expect("step");
            assert_eq!(stats.subdivisions, 0);
            assert_eq!(stats.jacobian_evaluations, 1);
            assert_eq!(stats.smallest_substep, 0.01);
            t += 0.01;
        }
        y
    };
    assert_eq!(run(None), run(Some(0)));
}

#[test]
fn sdirk_refreshes_a_jacobian_formed_on_a_kink() {
    // The step starts on the kink: the start-of-step Jacobian has slope a = 1,
    // the solution lives on the b = 1.6 side, so simplified Newton contracts
    // only by about (b - a)/a = 0.6 per iteration at any step size down to
    // h g lambda ~ 1. Halving keeps the start and its Jacobian, so 10 halvings
    // (h/1024, h g lambda = 0.43, factor 0.18) still miss the tolerance in 8
    // iterations; the refresh at the iterate converges the full step.
    let (lambda, h) = (1.0e6, 1.0e-3);
    let newton = NewtonOptions {
        tol: 1.0e-10,
        max_iter: 8,
    };
    let mut sys = Kinked {
        lambda,
        a: 1.0,
        b: 1.6,
        c: -1.0e6,
    };
    let mut sd = Sdirk::new(1, SdirkMethod::Three, newton);
    let mut y = [0.0_f64];
    let stats = sd.step(&mut sys, 0.0, &mut y, h).expect("refresh recovers");
    assert_eq!(stats.subdivisions, 0, "{stats:?}");
    assert_eq!(stats.jacobian_refreshes, 1, "{stats:?}");
    assert_eq!(stats.jacobian_evaluations, 2, "{stats:?}");
    // The same step on the smooth b branch alone (a = b), which the first
    // Jacobian already describes exactly: the two agree to the tolerance.
    let mut smooth = Kinked {
        lambda,
        a: 1.6,
        b: 1.6,
        c: -1.0e6,
    };
    let mut sd_smooth = Sdirk::new(1, SdirkMethod::Three, newton);
    let mut y_smooth = [0.0_f64];
    sd_smooth
        .step(&mut smooth, 0.0, &mut y_smooth, h)
        .expect("smooth step");
    assert!(
        (y[0] - y_smooth[0]).abs() < 1.0e-9,
        "kinked {} smooth {}",
        y[0],
        y_smooth[0]
    );
}

// ------------------------------------------------------------------- NaN

#[test]
fn nan_rhs_returns_err_without_panicking() {
    let mut sys = Nonsense;
    let mut sd = Sdirk::new(
        1,
        SdirkMethod::Three,
        NewtonOptions {
            tol: 1.0e-12,
            max_iter: 50,
        },
    );
    let mut y = [1.0_f64];
    assert!(matches!(
        sd.step(&mut sys, 0.0, &mut y, 0.1),
        Err(SolveError::NonFinite)
    ));

    let mut dp = DormandPrince::new(
        1,
        Tolerances {
            rtol: 1.0e-8,
            atol: 1.0e-12,
            h_init: None,
            h_min: 1.0e-12,
            h_max: 1.0,
            max_steps: 1000,
        },
    );
    let mut y2 = [1.0_f64];
    assert!(matches!(
        dp.integrate(&mut sys, 0.0, &mut y2, 1.0),
        Err(SolveError::NonFinite)
    ));

    // RK4 has no error channel by design: NaN propagates, nothing panics.
    let mut rk = Rk4::new(1);
    let mut y3 = [1.0_f64];
    rk.step(&mut sys, 0.0, &mut y3, 0.1);
    assert!(y3[0].is_nan());
}

// ------------------------------------------------------------- determinism

#[test]
fn results_are_bit_identical_on_rerun() {
    // Adaptive DOPRI5 on y' = -y over [0, 10], twice with fresh solvers.
    let run_adaptive = || {
        let mut sys = Decay;
        let mut dp = DormandPrince::new(
            1,
            Tolerances {
                rtol: 1.0e-8,
                atol: 1.0e-12,
                h_init: None,
                h_min: 1.0e-12,
                h_max: 10.0,
                max_steps: 100_000,
            },
        );
        let mut y = [1.0_f64];
        let stats = dp
            .integrate(&mut sys, 0.0, &mut y, 10.0)
            .expect("integrate");
        (y, stats)
    };
    let (y1, s1) = run_adaptive();
    let (y2, s2) = run_adaptive();
    assert_eq!(y1, y2);
    assert_eq!(s1, s2);

    // Fixed-step SDIRK Three on the oscillator, twice.
    let run_sdirk = || {
        let mut sys = Oscillator;
        let mut sd = Sdirk::new(
            1,
            SdirkMethod::Three,
            NewtonOptions {
                tol: 1.0e-13,
                max_iter: 50,
            },
        );
        let mut y = [1.0_f64];
        let mut t = 0.0_f64;
        for _ in 0..40 {
            sd.step(&mut sys, t, &mut y, 0.05).expect("step");
            t += 0.05;
        }
        y
    };
    assert_eq!(run_sdirk(), run_sdirk());
}
