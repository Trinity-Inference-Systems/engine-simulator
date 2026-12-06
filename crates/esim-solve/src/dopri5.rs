//! Dormand-Prince 5(4) embedded Runge-Kutta pair with adaptive step control.
//!
//! The method is the standard DOPRI5 tableau of Dormand and Prince (1980),
//! "A family of embedded Runge-Kutta formulae", J. Comput. Appl. Math. 6,
//! also reproduced in Hairer, Nørsett and Wanner, *Solving Ordinary
//! Differential Equations I*. Seven stages, six function evaluations per step
//! thanks to first-same-as-last (FSAL): the seventh stage
//! `k7 = f(t + h, y5)` is the first stage of the next step.
//!
//! The fifth-order solution (used to continue the integration) has weights
//!
//! ```text
//! b  = [35/384, 0, 500/1113, 125/192, -2187/6784, 11/84, 0]
//! ```
//!
//! and the embedded fourth-order solution
//!
//! ```text
//! b* = [5179/57600, 0, 7571/16695, 393/640, -92097/339200, 187/2100, 1/40]
//! ```
//!
//! Their difference is the local error estimate. The adaptive controller
//! accepts a step when the RMS error norm
//!
//! ```text
//! errn = sqrt( (1/n) sum_i ( err_i / (atol + rtol * max(|y_i|, |y_new_i|)) )^2 )
//! ```
//!
//! is at most 1, and proposes `h_new = h * clamp(0.9 * errn^(-1/5), 0.2, 5)`
//! (safety 0.9, growth limited to [0.2, 5]); steps below `h_min` or an attempt
//! budget beyond `max_steps` are errors. The last step of an integration is
//! shortened so that the integration lands exactly on `t1`.
//!
//! Determinism: the controller factor `errn^(-1/5)` uses `libm::pow`, which
//! gives the same result on every platform; all other arithmetic is IEEE
//! `+ - * /` and [`f64::sqrt`].
//!
//! All scratch buffers live in [`DormandPrince`]; [`DormandPrince::step_fixed`]
//! and [`DormandPrince::integrate`] perform no heap allocation in their loops.

use crate::error::SolveError;
use crate::ode::OdeSystem;

/// Stage nodes of the DOPRI5 tableau (stage 7 shares the node of stage 6,
/// `c = 1`; it is the FSAL stage).
const C: [f64; 7] = [0.0, 1.0 / 5.0, 3.0 / 10.0, 4.0 / 5.0, 8.0 / 9.0, 1.0, 1.0];

/// Strictly lower-triangular part of the DOPRI5 tableau, row-major 6x6
/// (row 0 unused: the first stage is explicit at `t`).
const A: [[f64; 6]; 6] = [
    [0.0; 6],
    [1.0 / 5.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.0 / 40.0, 9.0 / 40.0, 0.0, 0.0, 0.0, 0.0],
    [44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0, 0.0, 0.0, 0.0],
    [
        19372.0 / 6561.0,
        -25360.0 / 2187.0,
        64448.0 / 6561.0,
        -212.0 / 729.0,
        0.0,
        0.0,
    ],
    [
        9017.0 / 3168.0,
        -355.0 / 33.0,
        46732.0 / 5247.0,
        49.0 / 176.0,
        -5103.0 / 18656.0,
        0.0,
    ],
];

/// Fifth-order weights (solution continued across steps; last entry is the
/// FSAL stage, weight 0 in the solution but evaluated for the next step).
const B5: [f64; 7] = [
    35.0 / 384.0,
    0.0,
    500.0 / 1113.0,
    125.0 / 192.0,
    -2187.0 / 6784.0,
    11.0 / 84.0,
    0.0,
];

/// Embedded fourth-order weights (error estimate).
const B4: [f64; 7] = [
    5179.0 / 57600.0,
    0.0,
    7571.0 / 16695.0,
    393.0 / 640.0,
    -92097.0 / 339200.0,
    187.0 / 2100.0,
    1.0 / 40.0,
];

/// Safety factor of the step-size controller.
const SAFETY: f64 = 0.9;
/// Lower bound of the per-step growth factor.
const MIN_GROWTH: f64 = 0.2;
/// Upper bound of the per-step growth factor.
const MAX_GROWTH: f64 = 5.0;

/// Tolerances and step limits for [`DormandPrince::integrate`].
#[derive(Debug, Clone, Copy)]
pub struct Tolerances {
    /// Relative tolerance in the error norm `atol + rtol * max(|y_i|, |y_new_i|)`.
    /// Must be non-negative.
    pub rtol: f64,
    /// Absolute tolerance in the error norm. Must be non-negative.
    pub atol: f64,
    /// Initial step magnitude. `None` selects `(t1 - t0) / 10`. The value is
    /// clamped into `[h_min, h_max]` and given the direction of integration.
    pub h_init: Option<f64>,
    /// Minimum step magnitude. A controller proposal below this is
    /// [`SolveError::StepSizeBelowMinimum`]. Must be non-negative.
    pub h_min: f64,
    /// Maximum step magnitude. Must be at least `h_min`.
    pub h_max: f64,
    /// Maximum number of step attempts (accepted or rejected) before
    /// [`SolveError::StepLimitExceeded`].
    pub max_steps: usize,
}

/// Statistics of one [`DormandPrince::integrate`] call.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IntegrationStats {
    /// Number of accepted steps.
    pub steps: usize,
    /// Number of right-hand-side evaluations (FSAL: six per step after the
    /// first, plus rejections).
    pub rhs_evaluations: usize,
    /// Time reached; equals the requested `t1` exactly, or `t0` when no step
    /// was taken.
    pub t_end: f64,
    /// Magnitude of the step size of the last accepted step (0.0 if none).
    pub h_last: f64,
}

/// Adaptive Dormand-Prince 5(4) integrator with first-same-as-last reuse.
pub struct DormandPrince {
    n: usize,
    /// Stage derivatives k1..k7, row-major (7n entries).
    k: Vec<f64>,
    ytmp: Vec<f64>,
    y5: Vec<f64>,
    err: Vec<f64>,
    /// True when `k[0..n]` holds `f(t, y)` for the next step (FSAL).
    fsal: bool,
    tol: Tolerances,
}

impl DormandPrince {
    /// Create a Dormand-Prince solver for systems of dimension `n` with the
    /// given tolerances. Allocates all buffers up front.
    ///
    /// # Domain
    ///
    /// `tol.rtol` and `tol.atol` must be non-negative, `tol.h_min` must be
    /// non-negative and `tol.h_max >= tol.h_min`.
    pub fn new(n: usize, tol: Tolerances) -> DormandPrince {
        debug_assert!(tol.rtol.is_finite() && tol.rtol >= 0.0);
        debug_assert!(tol.atol.is_finite() && tol.atol >= 0.0);
        debug_assert!(tol.h_min.is_finite() && tol.h_min >= 0.0);
        debug_assert!(tol.h_max.is_finite() && tol.h_max >= tol.h_min);
        DormandPrince {
            n,
            k: vec![0.0; 7 * n],
            ytmp: vec![0.0; n],
            y5: vec![0.0; n],
            err: vec![0.0; n],
            fsal: false,
            tol,
        }
    }

    /// Compute the seven stage derivatives for the step `(t, y, h)` into
    /// `self.k`. Returns the number of right-hand-side evaluations performed.
    /// With `use_fsal`, `k[0..n]` already holds `f(t, y)` and is not
    /// re-evaluated.
    fn stages(
        &mut self,
        sys: &mut impl OdeSystem,
        t: f64,
        y: &[f64],
        h: f64,
        use_fsal: bool,
    ) -> usize {
        let n = self.n;
        let mut evals = 0;
        if !use_fsal {
            sys.rhs(t, y, &mut self.k[0..n]);
            evals += 1;
        }
        for i in 1..6 {
            self.ytmp.copy_from_slice(y);
            for (j, &aij) in A[i].iter().enumerate().take(i) {
                for m in 0..n {
                    self.ytmp[m] += h * aij * self.k[j * n + m];
                }
            }
            sys.rhs(t + C[i] * h, &self.ytmp, &mut self.k[i * n..(i + 1) * n]);
            evals += 1;
        }
        // Stage 7 (FSAL candidate): k7 = f(t + h, y + h * sum B5_i k_i).
        self.ytmp.copy_from_slice(y);
        for (i, &bi) in B5.iter().enumerate().take(6) {
            for m in 0..n {
                self.ytmp[m] += h * bi * self.k[i * n + m];
            }
        }
        sys.rhs(t + h, &self.ytmp, &mut self.k[6 * n..7 * n]);
        evals += 1;
        evals
    }

    /// Form the fifth-order solution `y5` and the embedded error estimate
    /// `err = y5 - y4` from the stage derivatives.
    fn y5_and_err(&mut self, y: &[f64], h: f64) {
        let n = self.n;
        for (m, ((&yv, y5v), errv)) in y
            .iter()
            .zip(self.y5.iter_mut())
            .zip(self.err.iter_mut())
            .enumerate()
        {
            let mut s5 = 0.0;
            let mut s4 = 0.0;
            for i in 0..7 {
                s5 += B5[i] * self.k[i * n + m];
                s4 += B4[i] * self.k[i * n + m];
            }
            *y5v = yv + h * s5;
            *errv = h * (s5 - s4);
        }
    }

    /// One fixed step of the fifth-order solution, for convergence tests and
    /// fixed-step use. All seven stages are evaluated fresh (no FSAL reuse),
    /// so the result depends only on `(t, y, h)`.
    ///
    /// # Domain
    ///
    /// `y` must have length `self.dim()`; `t` and `h` must be finite.
    /// Non-finite right-hand sides propagate into `y` silently: this method
    /// has no error channel by design ([`DormandPrince::integrate`] reports
    /// them instead).
    pub fn step_fixed(&mut self, sys: &mut impl OdeSystem, t: f64, y: &mut [f64], h: f64) {
        debug_assert_eq!(y.len(), self.n);
        debug_assert!(t.is_finite() && h.is_finite());
        self.stages(sys, t, y, h, false);
        self.y5_and_err(y, h);
        y.copy_from_slice(&self.y5);
        self.fsal = false;
    }

    /// Integrate from `t0` to `t1`, overwriting `y` with the solution at
    /// `t1`. `t1` may be smaller than `t0` (backward integration).
    ///
    /// Adaptive Dormand-Prince 5(4): steps are accepted when the RMS error
    /// norm is at most 1, the controller proposes
    /// `h * clamp(0.9 * errn^(-1/5), 0.2, 5)` clamped into `[h_min, h_max]`,
    /// and the final step is shortened so that `t_end == t1` exactly.
    /// First-same-as-last: the FSAL stage of an accepted step becomes the
    /// first stage of the next, giving six right-hand-side evaluations per
    /// step after the first.
    ///
    /// # Domain
    ///
    /// `y` must have length `self.dim()`; `t0` and `t1` must be finite.
    ///
    /// # Errors
    ///
    /// [`SolveError::NonFinite`] on any non-finite evaluation, stage value or
    /// error norm; [`SolveError::StepSizeBelowMinimum`] when the controller
    /// proposes `|h| < h_min`; [`SolveError::StepLimitExceeded`] when more
    /// than `tol.max_steps` step attempts are needed.
    pub fn integrate(
        &mut self,
        sys: &mut impl OdeSystem,
        t0: f64,
        y: &mut [f64],
        t1: f64,
    ) -> Result<IntegrationStats, SolveError> {
        let n = self.n;
        let tol = self.tol;
        debug_assert_eq!(y.len(), n);
        if !(t0.is_finite() && t1.is_finite()) {
            return Err(SolveError::NonFinite);
        }
        if t1 == t0 {
            return Ok(IntegrationStats {
                steps: 0,
                rhs_evaluations: 0,
                t_end: t0,
                h_last: 0.0,
            });
        }
        let dir = if t1 > t0 { 1.0 } else { -1.0 };
        let mut h = match tol.h_init {
            Some(v) => v.abs(),
            None => (t1 - t0).abs() / 10.0,
        };
        // Manual clamp: f64::clamp would panic on an inverted range.
        h = h.max(tol.h_min).min(tol.h_max) * dir;
        if h == 0.0 || !h.is_finite() {
            return Err(SolveError::StepSizeBelowMinimum {
                t: t0,
                h,
                h_min: tol.h_min,
            });
        }
        let mut t = t0;
        let mut steps = 0usize;
        let mut attempts = 0usize;
        let mut rhs_count = 0usize;
        let mut h_last = 0.0_f64;
        self.fsal = false;
        loop {
            attempts += 1;
            if attempts > tol.max_steps {
                return Err(SolveError::StepLimitExceeded {
                    t,
                    h,
                    steps: attempts,
                    max_steps: tol.max_steps,
                });
            }
            let remaining = t1 - t;
            let last = remaining.abs() <= h.abs();
            let hh = if last { remaining } else { h };
            let evals = self.stages(sys, t, y, hh, self.fsal);
            rhs_count += evals;
            self.y5_and_err(y, hh);
            if !self.k[..7 * n].iter().all(|v| v.is_finite()) {
                return Err(SolveError::NonFinite);
            }
            if !self.y5.iter().all(|v| v.is_finite()) {
                return Err(SolveError::NonFinite);
            }
            // RMS error norm over the components.
            let mut ss = 0.0;
            for ((&yv, y5v), ev) in y.iter().zip(self.y5.iter()).zip(self.err.iter()) {
                let scale = tol.atol + tol.rtol * yv.abs().max(y5v.abs());
                let r = if scale == 0.0 {
                    if *ev == 0.0 { 0.0 } else { f64::INFINITY }
                } else {
                    *ev / scale
                };
                ss += r * r;
            }
            let errn = if n == 0 { 0.0 } else { (ss / n as f64).sqrt() };
            if !errn.is_finite() {
                return Err(SolveError::NonFinite);
            }
            // Controller proposal based on the actual step size `hh`; growth clamped to [0.2, 5].
            let factor = (SAFETY * libm::pow(errn, -0.2)).clamp(MIN_GROWTH, MAX_GROWTH);
            let h_raw = hh * factor;
            let sgn = if h < 0.0 { -1.0 } else { 1.0 };
            if errn <= 1.0 {
                // Accept: y <- y5, advance (exactly onto t1 for the last step).
                y.copy_from_slice(&self.y5);
                steps += 1;
                h_last = hh.abs();
                if last {
                    return Ok(IntegrationStats {
                        steps,
                        rhs_evaluations: rhs_count,
                        t_end: t1,
                        h_last,
                    });
                }
                let t_next = t + hh;
                if t_next == t {
                    return Err(SolveError::StepSizeBelowMinimum {
                        t,
                        h: hh,
                        h_min: tol.h_min,
                    });
                }
                t = t_next;
                h = h_raw.abs().max(tol.h_min).min(tol.h_max) * sgn;
                // FSAL: the seventh stage becomes the first stage of the next step.
                self.k.copy_within(6 * n..7 * n, 0);
                self.fsal = true;
            } else {
                // Reject: keep t, y and the FSAL first stage; retry smaller.
                if h_raw.abs() < tol.h_min || h_raw == 0.0 {
                    return Err(SolveError::StepSizeBelowMinimum {
                        t,
                        h: h_raw,
                        h_min: tol.h_min,
                    });
                }
                h = h_raw.abs().min(tol.h_max) * sgn;
            }
            if t == t1 {
                return Ok(IntegrationStats {
                    steps,
                    rhs_evaluations: rhs_count,
                    t_end: t,
                    h_last,
                });
            }
        }
    }

    /// Dimension of the systems this solver was built for.
    pub fn dim(&self) -> usize {
        self.n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tableau is consistent: row sums equal the nodes, both weight
    /// vectors sum to 1, and their difference sums to 0 (the error estimate
    /// must vanish for constant solutions). These are the defining
    /// properties of a consistent embedded pair (Hairer, Norsett and Wanner,
    /// Solving ODEs I, section II.2).
    #[test]
    fn tableau_consistency() {
        for i in 1..6 {
            let row_sum: f64 = A[i].iter().sum();
            assert!(
                (row_sum - C[i]).abs() < 1.0e-15,
                "row {i}: sum = {row_sum}, c = {}",
                C[i]
            );
        }
        let sum5: f64 = B5.iter().sum();
        let sum4: f64 = B4.iter().sum();
        assert!((sum5 - 1.0).abs() < 1.0e-15, "sum b5 = {sum5}");
        assert!((sum4 - 1.0).abs() < 1.0e-15, "sum b4 = {sum4}");
        let diff: f64 = B5.iter().zip(B4.iter()).map(|(x, y)| x - y).sum();
        assert!(diff.abs() < 1.0e-15, "sum (b5 - b4) = {diff}");
    }

    struct Decay;
    impl OdeSystem for Decay {
        fn dim(&self) -> usize {
            1
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            dydt[0] = -y[0];
        }
    }

    /// step_fixed on y' = -y with h = 0.1 tracks e^-0.1 to O(h^5) ~ 1e-7.
    #[test]
    fn fixed_step_tracks_analytic_decay() {
        let mut sys = Decay;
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
        let mut y = [1.0];
        dp.step_fixed(&mut sys, 0.0, &mut y, 0.1);
        let exact = (-0.1_f64).exp();
        assert!((y[0] - exact).abs() < 1.0e-7, "y = {}", y[0]);
    }

    /// integrate lands exactly on an awkward t1 and reports consistent stats.
    #[test]
    fn integrate_lands_exactly() {
        let t1 = 7.325_f64;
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
        let mut y = [1.0];
        let stats = dp.integrate(&mut sys, 0.5, &mut y, t1).expect("integrate");
        assert_eq!(stats.t_end, t1);
        assert!(stats.steps > 0);
        assert!(stats.rhs_evaluations >= stats.steps);
        let exact = (-(t1 - 0.5)).exp();
        assert!((y[0] - exact).abs() / exact < 1.0e-7);
    }

    /// A step budget of 1 is exceeded by any nontrivial integration.
    #[test]
    fn step_limit_is_an_error() {
        let mut sys = Decay;
        let mut dp = DormandPrince::new(
            1,
            Tolerances {
                rtol: 1.0e-8,
                atol: 1.0e-12,
                h_init: None,
                h_min: 1.0e-12,
                h_max: 10.0,
                max_steps: 1,
            },
        );
        let mut y = [1.0];
        assert!(matches!(
            dp.integrate(&mut sys, 0.0, &mut y, 1.0),
            Err(SolveError::StepLimitExceeded { .. })
        ));
    }

    /// An unrealistically large h_min makes the controller's first proposal
    /// fail with StepSizeBelowMinimum.
    #[test]
    fn tiny_step_floor_is_an_error() {
        let mut sys = Decay;
        let mut dp = DormandPrince::new(
            1,
            Tolerances {
                rtol: 1.0e-12,
                atol: 1.0e-14,
                h_init: None,
                h_min: 1.0e300,
                h_max: 1.0e301,
                max_steps: 1000,
            },
        );
        let mut y = [1.0];
        // h starts at h_min; the first step is shortened to the remaining
        // distance, rejected (tight tolerance), and the proposal h*0.2 < h_min.
        assert!(matches!(
            dp.integrate(&mut sys, 0.0, &mut y, 1.0),
            Err(SolveError::StepSizeBelowMinimum { .. })
        ));
    }

    struct Nonsense;
    impl OdeSystem for Nonsense {
        fn dim(&self) -> usize {
            1
        }
        fn rhs(&mut self, _t: f64, _y: &[f64], dydt: &mut [f64]) {
            dydt[0] = f64::NAN;
        }
    }

    /// A NaN-producing right-hand side yields Err, never a panic.
    #[test]
    fn nan_rhs_is_an_error() {
        let mut sys = Nonsense;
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
        let mut y = [1.0];
        assert!(matches!(
            dp.integrate(&mut sys, 0.0, &mut y, 1.0),
            Err(SolveError::NonFinite)
        ));
    }
}
