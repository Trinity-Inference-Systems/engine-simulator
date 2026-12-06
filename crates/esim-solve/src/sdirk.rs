//! Singly diagonally implicit Runge-Kutta (SDIRK) methods for stiff systems.
//!
//! Both methods implemented here are L-stable and stiffly accurate members of
//! the Alexander (1977) family ("Diagonally implicit Runge-Kutta methods for
//! stiff ordinary differential equations", SIAM J. Numer. Anal. 14):
//!
//! **Two** (order 2), `g = 1 - sqrt(2)/2`:
//!
//! ```text
//! A = [[g, 0], [1-g, g]],  b = [1-g, g],  c = [g, 1]
//! ```
//!
//! **Three** (order 3), `g` the root in (0, 1) of `6 g^3 - 18 g^2 + 9 g - 1 = 0`
//! (computed once at construction by Newton iteration, residual checked):
//!
//! ```text
//! c = [g, (1+g)/2, 1]
//! A = [[g, 0, 0], [(1-g)/2, g, 0], [b1, b2, g]]
//! b = [b1, b2, g],  b1 = -(6 g^2 - 16 g + 1)/4,  b2 = (6 g^2 - 20 g + 5)/4
//! ```
//!
//! Because the last row of `A` equals `b` and the last node is `c_s = 1`,
//! both methods are stiffly accurate: the numerical solution at `t + h` is
//! the last stage value, which keeps stiff components bounded (L-stability).
//!
//! The stage equations
//!
//! ```text
//! K_i = h * sum_{j <= i} a_ij f(t + c_j h, y + K_j),   i = 1..s
//! ```
//!
//! are solved by simplified Newton: the Jacobian `J = df/dy` at `(t, y)` is
//! formed by forward differences with perturbation `sqrt(eps) * max(|y_j|, scale_j)`
//! (`scale_j = state_scale(j).max(1e-30)`, from [`OdeSystem::state_scale`]) and frozen;
//! the columns of the system's [`OdeSystem::passive_tail`] states, which no derivative
//! reads, are exactly zero and are not formed; the iteration matrix `I - h g J` is
//! factored once per attempt by LU with partial pivoting ([`crate::linalg::LuFactors`]);
//! each iteration evaluates the stage derivatives at the current stage values, solves
//! `(I - h g J) dK_i = h sum_{j <= i} a_ij F_j - K_i` and updates
//! `K_i += dK_i`. Convergence is declared when the componentwise scaled Newton
//! update satisfies `max_{i,m} |dK_{i,m}| / (scale_m + |K_{i,m}|) <= tol`.
//!
//! # Recovery by step halving
//!
//! A frozen Jacobian only contracts while the local stiffness inside the step
//! stays close to the stiffness at its start: for a linear mode `y' = l y`
//! frozen at `l0`, the simplified Newton error of a stage is multiplied by
//! `1 - (1 - h g l) / (1 - h g l0)` per iteration, which exceeds 1 in
//! magnitude once `1 - h g l` grows past twice `1 - h g l0` within the step.
//! When a step leaves a mild region for a much stiffer one (a compressor flow
//! state entering the steep reverse-flow branch, for example) the iteration
//! diverges although the step size is well within the method's stability.
//!
//! [`Sdirk::step`] therefore treats a failed Newton attempt as a signal to
//! halve: the attempt's interval is replaced by two halves, each solved as a
//! full SDIRK step with its own Jacobian formed at its own start, so the
//! Jacobian is refreshed at the midpoint where the stiffness changed. Halving
//! recurses depth-first on the half that fails, up to
//! [`Sdirk::max_halvings`] levels below `h`; after a half succeeds, the next
//! interval is tried at the largest size aligned with the bisection, so only
//! the part of the step that needs small substeps gets them. An attempt fails,
//! after the Jacobian refresh below, when
//!
//! * the Newton update stops shrinking: at two consecutive iterations the
//!   componentwise scaled update norm is not smaller than at the iteration
//!   before (single such iterations occur in iterations that still converge,
//!   for example when the iterates cross a kink of the right-hand side).
//!   Checked only while a halving is still available, so a step that cannot
//!   be halved further keeps the full budget;
//! * the iteration exceeds [`NewtonOptions::max_iter`] iterations;
//! * a stage value produces a non-finite derivative (a diverging iterate left
//!   the domain of the right-hand side) or the update is non-finite;
//! * the iteration matrix `I - h g J` is singular (halving `h` moves it
//!   towards the identity).
//!
//! # Jacobian refresh at the iterate
//!
//! Halving cannot cure a Jacobian that is wrong at the start of the step
//! itself: the first half starts at the same state and forms the same
//! Jacobian. This happens when the start state sits on a kink of the
//! right-hand side, for example a restriction at exactly zero pressure
//! difference, where the upstream side, and with it the slope of the flow
//! and of the enthalpy it carries, switches. The forward differences then
//! take each column's slope from whichever side its perturbation lands on,
//! the stiff mode's frozen slope is off by a fixed fraction, and the
//! simplified Newton error contracts only by that fraction per iteration
//! however small the step. Before an attempt fails, therefore, it forms the
//! Jacobian once more at its current iterate (the first stage value, which
//! the iteration has moved to the side the solution lies on), refactors the
//! iteration matrix and continues from the current stage increments with a
//! fresh budget, as stiff solvers re-linearize when the contraction is poor
//! (Hairer and Wanner, *Solving Ordinary Differential Equations II*,
//! section IV.8). This happens once per attempt and only after at least two
//! iterations; an iteration that fails again is cured by halving as before.
//! The stall test cannot tell a slow contraction from a divergence early on:
//! with three stages the later stages' updates grow for a few iterations
//! while the first stage already contracts. After the refresh, a refresh
//! point outside the domain of the right-hand side, a singular matrix or a
//! non-finite stage derivative ends the attempt with its convergence
//! failure, since that is how it failed first. With
//! [`Sdirk::set_max_halvings`] at 0 there is no refresh either.
//!
//! Every decision depends only on computed values, so the result is
//! deterministic and bit-identical across runs. A step whose first attempt
//! converges within its budget is exactly the step without recovery. The
//! counts appear in [`StepStats`]. When an attempt fails at the deepest
//! level, [`Sdirk::step`] restores `y` to its value at entry and returns that
//! attempt's error ([`SolveError::NewtonDidNotConverge`] carries its time and
//! substep size). A non-finite derivative at the start of an attempt (the
//! accepted state or a Jacobian perturbation of it) is not a Newton failure
//! and is returned as [`SolveError::NonFinite`] at once; nothing panics.
//!
//! # Passive tail
//!
//! A system may declare trailing states that no derivative reads
//! ([`OdeSystem::passive_tail`], quadrature states such as integrated losses).
//! Their Jacobian columns are exactly zero, so they are not formed, and the
//! iteration matrix is block lower-triangular, `[[M_aa, 0], [M_ta, I]]`: only
//! `M_aa` is factored, and the tail rows of a Newton update follow by
//! substitution. The update is the same in exact arithmetic; the rounding
//! differs from a factorization of the whole matrix only through the pivots
//! partial pivoting would have taken from the tail rows.
//!
//! # Jacobian reuse
//!
//! Simplified Newton converges to the stage solution for any iteration
//! matrix close enough to `I - h g J` (Hairer and Wanner, *Solving Ordinary
//! Differential Equations II*, section IV.8): the Jacobian only sets the
//! contraction rate, and the converged stages differ only within the Newton
//! tolerance. With [`Sdirk::set_jacobian_reuse`] the Jacobian of an attempt
//! whose final Newton update contracted by at most the given factor is kept
//! for the next attempt, whose stage increments then start from the converged
//! increments of the previous attempt of the same size instead of zero. An
//! attempt on a kept Jacobian that fails in any way (no convergence within
//! the budget, a stalled update, a non-finite stage) is repeated from its
//! start on a fresh Jacobian as described above, so reuse never adds a
//! halving or an error. [`Sdirk::save_carry`] and [`Sdirk::restore_carry`]
//! save and restore what carries over, for a bit-identical repetition of a
//! step.
//!
//! All buffers live in [`Sdirk`]; [`Sdirk::step`] performs no heap allocation.

use crate::error::SolveError;
use crate::linalg::LuFactors;
use crate::ode::OdeSystem;

/// Default number of times [`Sdirk::step`] may halve a step whose Newton
/// iteration fails: the smallest substep is `h / 2^10 = h / 1024`.
pub const DEFAULT_MAX_HALVINGS: u32 = 10;

/// Largest accepted value of [`Sdirk::set_max_halvings`]; larger requests are
/// clamped to it (a substep of `h / 2^52` is below the resolution of `t`).
const MAX_HALVINGS_LIMIT: u32 = 52;

/// Stiffly accurate, L-stable SDIRK method (Alexander 1977).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SdirkMethod {
    /// Two-stage, second-order method with `g = 1 - sqrt(2)/2`.
    Two,
    /// Three-stage, third-order method with `g` the root in (0, 1) of
    /// `6 g^3 - 18 g^2 + 9 g - 1 = 0` near `0.435866521508459`.
    Three,
}

/// Options controlling the simplified Newton iteration of [`Sdirk`].
#[derive(Debug, Clone, Copy)]
pub struct NewtonOptions {
    /// Convergence tolerance: the iteration stops when the componentwise
    /// scaled Newton update `max_{i,m} |dK_{i,m}| / (scale_m + |K_{i,m}|)`
    /// (with `scale_m = state_scale(m).max(1e-30)`) is at most `tol`.
    /// Must be positive.
    pub tol: f64,
    /// Maximum number of simplified Newton iterations per attempt. Exceeding
    /// it fails the attempt; see the module documentation for the halving
    /// that follows and [`SolveError::NewtonDidNotConverge`] for the error
    /// at the deepest level.
    pub max_iter: usize,
}

/// Statistics of one [`Sdirk::step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepStats {
    /// Simplified Newton iterations performed, summed over every attempt of
    /// the step including failed ones (at least 1 for a successful step).
    pub iterations: usize,
    /// Right-hand-side evaluations: per freshly formed Jacobian `1 + active`
    /// (`active = n - passive_tail`), the same again per Jacobian refresh,
    /// plus `s` per Newton iteration.
    pub rhs_evaluations: usize,
    /// Jacobians formed (and iteration matrices factored): one per fresh
    /// attempt plus one per refresh (`1 + 2 * subdivisions + jacobian_refreshes - stale_reuses`).
    pub jacobian_evaluations: usize,
    /// Jacobians re-formed at a Newton iterate because the iteration on the
    /// attempt's first Jacobian failed (module documentation, "Jacobian
    /// refresh at the iterate"); 0 when every attempt converged on its first.
    pub jacobian_refreshes: usize,
    /// Attempts whose Newton iteration failed and whose interval was replaced
    /// by two halves; 0 when the step converged at its full size. The step
    /// consists of `1 + subdivisions` accepted substeps.
    pub subdivisions: usize,
    /// Attempts made on a kept Jacobian (module documentation, "Jacobian reuse")
    /// that converged.
    pub stale_reuses: usize,
    /// Attempts made on a kept Jacobian that failed and were repeated on a fresh one.
    pub stale_failures: usize,
    /// Smallest substep size taken (s); equals `h` without subdivision.
    pub smallest_substep: f64,
    /// Time at the start of the step (s).
    pub t: f64,
    /// Step size requested and covered (s).
    pub h: f64,
    /// Componentwise scaled max-norm of the final Newton update of the last accepted substep.
    pub final_update_norm: f64,
}

/// What an [`Sdirk`] carries from one step to the next with Jacobian reuse on: the kept
/// Jacobian, whether the next attempt may use it, and the stage increments it starts
/// from. Saved by [`Sdirk::save_carry`] and restored by [`Sdirk::restore_carry`], so a
/// step can be repeated bit for bit on another solver of the same system.
#[derive(Clone, Debug, PartialEq)]
pub struct SdirkCarry {
    jacob: Vec<f64>,
    k: Vec<f64>,
    reusable: bool,
    lu_h: f64,
    k_from_h: f64,
    active: usize,
}

/// Why an attempt over one (sub)interval failed.
enum AttemptError {
    /// Not curable by a smaller step: the state at the start of the attempt
    /// or a Jacobian perturbation of it has a non-finite derivative.
    Fatal(SolveError),
    /// The Newton iteration failed; a smaller step may succeed.
    Newton(SolveError),
}

/// Fixed-step SDIRK integrator with simplified Newton stage solves and
/// deterministic step halving when the Newton iteration fails.
pub struct Sdirk {
    n: usize,
    s: usize,
    g: f64,
    a: Vec<f64>,
    c: Vec<f64>,
    newton: NewtonOptions,
    max_halvings: u32,
    y0: Vec<f64>,
    f0: Vec<f64>,
    ytmp: Vec<f64>,
    fpert: Vec<f64>,
    /// The linearization point of a Jacobian refresh.
    yj: Vec<f64>,
    jacob: Vec<f64>,
    mmat: Vec<f64>,
    /// The active block of `mmat`, packed for the factorization.
    mact: Vec<f64>,
    /// Number of leading states whose Jacobian columns are formed: the dimension less
    /// the system's passive tail.
    active: usize,
    lu: LuFactors,
    k: Vec<f64>,
    fstage: Vec<f64>,
    r: Vec<f64>,
    /// Largest final Newton contraction after which the Jacobian is kept for the
    /// next attempt; `None` forms a fresh Jacobian for every attempt.
    reuse_theta: Option<f64>,
    /// `jacob` holds a Jacobian the last attempt allowed the next one to reuse.
    reusable: bool,
    /// The step size `lu` factors `I - h g J` for.
    lu_h: f64,
    /// The step size of the attempt whose converged stage increments `k` holds (NaN
    /// when `k` holds none).
    k_from_h: f64,
}

/// Root in (0, 1) of `p(g) = 6 g^3 - 18 g^2 + 9 g - 1` (the gamma of the
/// three-stage Alexander SDIRK), found by Newton iteration from `g0 = 1/2`
/// and verified by its residual. Deterministic: pure IEEE arithmetic, no
/// transcendental functions.
fn sdirk_three_gamma() -> f64 {
    let mut g = 0.5_f64;
    for _ in 0..64 {
        let p = ((6.0 * g - 18.0) * g + 9.0) * g - 1.0;
        let dp = (18.0 * g - 36.0) * g + 9.0;
        let step = p / dp;
        g -= step;
        if step.abs() <= f64::EPSILON * g.abs() {
            break;
        }
    }
    let residual = ((6.0 * g - 18.0) * g + 9.0) * g - 1.0;
    debug_assert!(
        residual.abs() <= 1.0e-14,
        "gamma Newton residual {residual:e} too large"
    );
    g
}

impl Sdirk {
    /// Create an SDIRK solver for systems of dimension `n` using `method`,
    /// with simplified Newton controlled by `newton` and at most
    /// [`DEFAULT_MAX_HALVINGS`] halvings per step.
    ///
    /// Allocates all buffers up front; [`Sdirk::step`] never allocates.
    ///
    /// # Domain
    ///
    /// `newton.tol` must be positive and finite; `newton.max_iter` may be any
    /// value (0 makes every step fail with [`SolveError::NewtonDidNotConverge`]).
    pub fn new(n: usize, method: SdirkMethod, newton: NewtonOptions) -> Sdirk {
        debug_assert!(newton.tol.is_finite() && newton.tol > 0.0);
        let (g, a, c) = match method {
            SdirkMethod::Two => {
                let g = 1.0 - 2.0_f64.sqrt() / 2.0;
                let a = vec![g, 0.0, 1.0 - g, g];
                let c = vec![g, 1.0];
                (g, a, c)
            }
            SdirkMethod::Three => {
                let g = sdirk_three_gamma();
                let b1 = -((6.0 * g * g - 16.0 * g + 1.0) / 4.0);
                let b2 = (6.0 * g * g - 20.0 * g + 5.0) / 4.0;
                let a = vec![g, 0.0, 0.0, (1.0 - g) / 2.0, g, 0.0, b1, b2, g];
                let c = vec![g, (1.0 + g) / 2.0, 1.0];
                (g, a, c)
            }
        };
        let s = c.len();
        Sdirk {
            n,
            s,
            g,
            a,
            c,
            newton,
            max_halvings: DEFAULT_MAX_HALVINGS,
            y0: vec![0.0; n],
            f0: vec![0.0; n],
            ytmp: vec![0.0; n],
            fpert: vec![0.0; n],
            yj: vec![0.0; n],
            jacob: vec![0.0; n * n],
            mmat: vec![0.0; n * n],
            mact: vec![0.0; n * n],
            active: n,
            lu: LuFactors::new(n),
            k: vec![0.0; s * n],
            fstage: vec![0.0; s * n],
            r: vec![0.0; n],
            reuse_theta: None,
            reusable: false,
            lu_h: f64::NAN,
            k_from_h: f64::NAN,
        }
    }

    /// Set how many times [`Sdirk::step`] may halve a step whose Newton
    /// iteration fails (the smallest substep is `h / 2^halvings`). 0 disables
    /// recovery, the Jacobian refresh included: a failed attempt is returned
    /// as an error, as is the full [`NewtonOptions::max_iter`] budget spent before it. Values above
    /// 52 are clamped to 52.
    pub fn set_max_halvings(&mut self, halvings: u32) {
        self.max_halvings = halvings.min(MAX_HALVINGS_LIMIT);
    }

    /// Maximum number of halvings per step (see [`Sdirk::set_max_halvings`]).
    pub fn max_halvings(&self) -> u32 {
        self.max_halvings
    }

    /// Advance `y` by one step of size `h` from time `t`, overwriting `y`
    /// with the SDIRK solution at `t + h`.
    ///
    /// The step is taken whole if its Newton iteration converges, otherwise
    /// as a deterministic bisection into substeps (module documentation,
    /// "Recovery by step halving").
    ///
    /// # Domain
    ///
    /// `y` must have length `self.dim()`; `t` and `h` must be finite.
    ///
    /// # Errors
    ///
    /// On error `y` keeps its value at entry.
    /// [`SolveError::NonFinite`] if `t` or `h` is non-finite, if the
    /// derivative at the start of an attempt or at a Jacobian perturbation is
    /// non-finite, or if a stage value or the solution is non-finite at the
    /// deepest halving level; [`SolveError::Singular`] if the iteration
    /// matrix `I - h g J` is singular at the deepest level;
    /// [`SolveError::NewtonDidNotConverge`] if the simplified Newton loop
    /// fails at the deepest level (with [`Sdirk::max_halvings`] 0: exceeds
    /// [`NewtonOptions::max_iter`] iterations).
    pub fn step(
        &mut self,
        sys: &mut impl OdeSystem,
        t: f64,
        y: &mut [f64],
        h: f64,
    ) -> Result<StepStats, SolveError> {
        debug_assert_eq!(y.len(), self.n);
        if !(t.is_finite() && h.is_finite() && y.iter().all(|v| v.is_finite())) {
            return Err(SolveError::NonFinite);
        }
        self.y0.copy_from_slice(y);
        let mut stats = StepStats {
            iterations: 0,
            rhs_evaluations: 0,
            jacobian_evaluations: 0,
            jacobian_refreshes: 0,
            subdivisions: 0,
            stale_reuses: 0,
            stale_failures: 0,
            smallest_substep: h,
            t,
            h,
            final_update_norm: 0.0,
        };
        // Bisection bookkeeping in units of h / 2^max: the attempt at `level`
        // covers [done, done + 2^(max - level)) of 2^max units.
        let max = self.max_halvings;
        let total: u64 = 1 << max;
        let mut done: u64 = 0;
        let mut level: u32 = 0;
        while done < total {
            // Both divisions are exact: powers of two and integers below 2^53.
            let h_sub = h / (1_u64 << level) as f64;
            let t_sub = t + h * (done as f64 / total as f64);
            let can_halve = level < max;
            match self.attempt(sys, t_sub, y, h_sub, can_halve, &mut stats) {
                Ok(()) => {
                    done += 1 << (max - level);
                    // A completed right half finishes its parent: continue
                    // with the next interval at the parent's size.
                    while level > 0 && done.is_multiple_of(1 << (max - level + 1)) {
                        level -= 1;
                    }
                }
                Err(AttemptError::Newton(_)) if can_halve => {
                    level += 1;
                    stats.subdivisions += 1;
                    let sub = h / (1_u64 << level) as f64;
                    if sub.abs() < stats.smallest_substep.abs() {
                        stats.smallest_substep = sub;
                    }
                }
                Err(AttemptError::Newton(e) | AttemptError::Fatal(e)) => {
                    y.copy_from_slice(&self.y0);
                    return Err(e);
                }
            }
        }
        Ok(stats)
    }

    /// Forms the forward-difference Jacobian at `(t, at)` and factors the
    /// iteration matrix `I - h g J`; the base derivative goes to `self.f0`.
    ///
    /// `Err(None)` when a derivative at `at` or at a perturbation of it is
    /// non-finite, `Err(Some(e))` when the iteration matrix is singular.
    fn form_iteration_matrix(
        &mut self,
        sys: &mut impl OdeSystem,
        t: f64,
        at: &[f64],
        h: f64,
        stats: &mut StepStats,
    ) -> Result<(), Option<SolveError>> {
        let n = self.n;
        sys.rhs(t, at, &mut self.f0);
        if !self.f0.iter().all(|v| v.is_finite()) {
            return Err(None);
        }
        // Jacobian by forward differences, perturbation sqrt(eps) * max(|y_j|, scale_j). The
        // passive tail's columns stay at the zero they were allocated with.
        let eps = f64::EPSILON.sqrt();
        let active = n - sys.passive_tail().min(n);
        self.active = active;
        self.ytmp.copy_from_slice(at);
        for (j, &aj) in at.iter().enumerate().take(active) {
            let scale = sys.state_scale(j).max(1.0e-30);
            let d = eps * aj.abs().max(scale);
            self.ytmp[j] = aj + d;
            sys.rhs(t, &self.ytmp, &mut self.fpert);
            self.ytmp[j] = aj;
            if !self.fpert.iter().all(|v| v.is_finite()) {
                return Err(None);
            }
            for i in 0..n {
                self.jacob[i * n + j] = (self.fpert[i] - self.f0[i]) / d;
            }
        }
        stats.rhs_evaluations += active + 1;
        stats.jacobian_evaluations += 1;
        self.factor_iteration_matrix(h).map_err(Some)
    }

    /// Factors the iteration matrix `M = I - h g J` of the Jacobian in `self.jacob`.
    ///
    /// With a passive tail the matrix is block lower-triangular,
    /// `M = [[M_aa, 0], [M_ta, I]]`: only the active block `M_aa` is factored, and
    /// a solve takes `x_a = M_aa⁻¹ r_a`, then `x_t = r_t − M_ta x_a` by substitution
    /// ([`Sdirk::solve_iteration_matrix`]). Without a tail this is the plain LU of `M`.
    fn factor_iteration_matrix(&mut self, h: f64) -> Result<(), SolveError> {
        let n = self.n;
        let na = self.active;
        self.lu_h = f64::NAN;
        let hg = h * self.g;
        for i in 0..n {
            for j in 0..na {
                let v = -hg * self.jacob[i * n + j];
                self.mmat[i * n + j] = if i == j { v + 1.0 } else { v };
            }
        }
        for i in 0..na {
            self.mact[i * na..(i + 1) * na].copy_from_slice(&self.mmat[i * n..i * n + na]);
        }
        self.lu.factor_in_place(&self.mact, na)?;
        self.lu_h = h;
        Ok(())
    }

    /// Overwrites `self.r` with `M⁻¹ r` for the factored iteration matrix `M`
    /// ([`Sdirk::factor_iteration_matrix`]).
    fn solve_iteration_matrix(&mut self) {
        let (n, na) = (self.n, self.active);
        self.lu.solve(&mut self.r[..na]);
        for i in na..n {
            let mut acc = self.r[i];
            for j in 0..na {
                acc -= self.mmat[i * n + j] * self.r[j];
            }
            self.r[i] = acc;
        }
    }

    /// One SDIRK step of size `h` from `(t, y)`: on the kept Jacobian of an earlier
    /// attempt when reuse is on and the last attempt allowed it (module documentation,
    /// "Jacobian reuse"), and, when that fails or there is none, as
    /// [`Sdirk::attempt_with`] on a fresh Jacobian.
    fn attempt(
        &mut self,
        sys: &mut impl OdeSystem,
        t: f64,
        y: &mut [f64],
        h: f64,
        abort_on_stall: bool,
        stats: &mut StepStats,
    ) -> Result<(), AttemptError> {
        if self.reusable {
            self.reusable = false;
            match self.attempt_with(sys, t, y, h, true, stats, true) {
                Ok(()) => return Ok(()),
                Err(AttemptError::Fatal(e)) => return Err(AttemptError::Fatal(e)),
                Err(AttemptError::Newton(_)) => stats.stale_failures += 1,
            }
        }
        self.attempt_with(sys, t, y, h, abort_on_stall, stats, false)
    }

    /// One SDIRK step of size `h` from `(t, y)` with a Jacobian formed at
    /// `(t, y)`, re-formed once at the current iterate when the iteration on
    /// it fails (module documentation). On success `y` holds the
    /// solution at `t + h`; on failure `y` is unchanged. `abort_on_stall`
    /// stops the iteration once the update norm has failed to shrink at two
    /// consecutive iterations.
    #[allow(clippy::too_many_arguments)]
    fn attempt_with(
        &mut self,
        sys: &mut impl OdeSystem,
        t: f64,
        y: &mut [f64],
        h: f64,
        abort_on_stall: bool,
        stats: &mut StepStats,
        stale: bool,
    ) -> Result<(), AttemptError> {
        let n = self.n;
        let s = self.s;
        if stale {
            // The kept Jacobian, refactored only for a different step size.
            if h.to_bits() != self.lu_h.to_bits()
                && let Err(e) = self.factor_iteration_matrix(h)
            {
                return Err(AttemptError::Newton(e));
            }
        } else {
            // A non-finite derivative at the start is not curable by a smaller step.
            match self.form_iteration_matrix(sys, t, y, h, stats) {
                Ok(()) => {}
                Err(None) => return Err(AttemptError::Fatal(SolveError::NonFinite)),
                Err(Some(e)) => return Err(AttemptError::Newton(e)),
            }
        }
        // Simplified Newton iterations. The stage increments K start at zero, or, on a
        // kept Jacobian, at the increments of the last accepted attempt when it had the
        // same step size (module documentation, "Jacobian reuse").
        let predicted = stale && self.k_from_h.to_bits() == h.to_bits();
        self.k_from_h = f64::NAN;
        if !predicted {
            self.k.fill(0.0);
        }
        let mut iterations = 0usize;
        let mut update_norm = f64::INFINITY;
        let mut converged = false;
        let mut refreshed = false;
        let mut contraction = 0.0_f64;
        loop {
            // One budget of iterations on the current iteration matrix.
            let mut budget_used = 0usize;
            let mut last_norm = f64::INFINITY;
            let mut previous_not_shrinking = false;
            'budget: while budget_used < self.newton.max_iter {
                budget_used += 1;
                iterations += 1;
                stats.iterations += 1;
                stats.rhs_evaluations += s;
                // Stage derivatives F_j = f(t + c_j h, y + K_j) at the current K.
                for j in 0..s {
                    for (dst, (yv, kv)) in self
                        .ytmp
                        .iter_mut()
                        .zip(y.iter().zip(&self.k[j * n..j * n + n]))
                    {
                        *dst = yv + kv;
                    }
                    sys.rhs(
                        t + self.c[j] * h,
                        &self.ytmp,
                        &mut self.fstage[j * n..j * n + n],
                    );
                    if !self.fstage[j * n..j * n + n].iter().all(|v| v.is_finite()) {
                        // After a refresh the attempt has already failed to
                        // converge; that is the failure it reports.
                        if refreshed {
                            break 'budget;
                        }
                        return Err(AttemptError::Newton(SolveError::NonFinite));
                    }
                }
                // Residuals r_i = h sum_{j<=i} a_ij F_j - K_i and componentwise scaled Newton updates.
                let mut dmax = 0.0_f64;
                for i in 0..s {
                    for m in 0..n {
                        let mut acc = 0.0;
                        for j in 0..=i {
                            acc += self.a[i * s + j] * self.fstage[j * n + m];
                        }
                        self.r[m] = h * acc - self.k[i * n + m];
                    }
                    self.solve_iteration_matrix();
                    for m in 0..n {
                        let d = self.r[m];
                        if !d.is_finite() {
                            if refreshed {
                                break 'budget;
                            }
                            return Err(AttemptError::Newton(SolveError::NonFinite));
                        }
                        let nk = self.k[i * n + m] + d;
                        self.k[i * n + m] = nk;
                        let scale = sys.state_scale(m).max(1.0e-30);
                        dmax = dmax.max(d.abs() / (scale + nk.abs()));
                    }
                }
                update_norm = dmax;
                if dmax <= self.newton.tol {
                    converged = true;
                    // The contraction of the last iteration; the first update is
                    // the stage value itself and measures none.
                    contraction = if last_norm.is_finite() {
                        dmax / last_norm
                    } else {
                        0.0
                    };
                    break;
                }
                // Two consecutive updates that fail to shrink mark an iteration
                // that is not contracting.
                let not_shrinking = dmax >= last_norm;
                let stalled = not_shrinking && previous_not_shrinking;
                previous_not_shrinking = not_shrinking;
                last_norm = dmax;
                if abort_on_stall && stalled {
                    break;
                }
            }
            // One refresh per attempt, at an iterate the iteration has informed;
            // none when recovery is disabled or on a kept Jacobian, whose failure is
            // retried on a fresh one.
            if converged || refreshed || stale || budget_used < 2 || self.max_halvings == 0 {
                break;
            }
            // Re-linearize at the first stage value: its equation does not
            // involve the other stages, so its iterate is the one the
            // iteration has moved furthest towards the solution. Continue
            // from the current K with a fresh budget.
            for (dst, (yv, kv)) in self.yj.iter_mut().zip(y.iter().zip(&self.k[..n])) {
                *dst = yv + kv;
            }
            // Moving the buffer out and back does not allocate.
            let yj = std::mem::take(&mut self.yj);
            let formed = self.form_iteration_matrix(sys, t + self.c[0] * h, &yj, h, stats);
            self.yj = yj;
            if formed.is_err() {
                // The refresh point is outside the domain or singular: report
                // the failed iteration.
                break;
            }
            refreshed = true;
            stats.jacobian_refreshes += 1;
        }
        if !converged {
            return Err(AttemptError::Newton(SolveError::NewtonDidNotConverge {
                iterations,
                update_norm: if iterations == 0 { 0.0 } else { update_norm },
                tolerance: self.newton.tol,
                t,
                h,
            }));
        }
        // Solution y + h sum_j b_j F_j using the last row of A (Alexander SDIRK2/3 are
        // stiffly accurate: b_j == a_{s-1, j}). Summing the stage RHS evaluations with the
        // exact same quadrature weights b_j preserves linear conservation laws (mass, burned
        // mass, energy vs. integrated ledger fluxes) to machine epsilon regardless of Newton
        // stopping tolerance or near-zero species decay.
        let b = &self.a[(s - 1) * s..s * s];
        for (m, dst) in self.ytmp.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (j, &bv) in b.iter().enumerate() {
                acc += bv * self.fstage[j * n + m];
            }
            *dst = y[m] + h * acc;
        }
        if !self.ytmp.iter().all(|v| v.is_finite()) {
            return Err(AttemptError::Newton(SolveError::NonFinite));
        }
        y.copy_from_slice(&self.ytmp);
        stats.final_update_norm = update_norm;
        if stale {
            stats.stale_reuses += 1;
        }
        self.reusable = self.reuse_theta.is_some_and(|m| contraction <= m);
        self.k_from_h = h;
        Ok(())
    }

    /// Keeps the Jacobian of an attempt whose last Newton update contracted by at most
    /// `max_contraction` for the next attempt (module documentation, "Jacobian
    /// reuse"); `None`, the default, forms a fresh Jacobian for every attempt.
    ///
    /// # Domain
    ///
    /// `max_contraction` in `(0, 1)`.
    pub fn set_jacobian_reuse(&mut self, max_contraction: Option<f64>) {
        self.reuse_theta = max_contraction;
        self.reusable = false;
    }

    /// Drops a kept Jacobian, so that the next step forms a fresh one.
    pub fn forget_jacobian(&mut self) {
        self.reusable = false;
    }

    /// Copies into `carry` what this solver carries from one step to the next with
    /// Jacobian reuse on, so that [`Sdirk::restore_carry`] can repeat the following
    /// steps bit for bit. Copies the Jacobian whenever it is reusable; never allocates
    /// (`carry` comes from [`Sdirk::new_carry`]).
    pub fn save_carry(&self, carry: &mut SdirkCarry) {
        carry.reusable = self.reusable;
        carry.lu_h = self.lu_h;
        carry.k_from_h = self.k_from_h;
        carry.active = self.active;
        carry.k.copy_from_slice(&self.k);
        if self.reusable {
            carry.jacob.copy_from_slice(&self.jacob);
        }
    }

    /// Restores the state `carry` saved, refactoring the iteration matrix of a kept
    /// Jacobian (the same operations on the same values as when it was saved).
    ///
    /// # Domain
    ///
    /// `carry` was saved from a solver of the same dimension and method.
    pub fn restore_carry(&mut self, carry: &SdirkCarry) {
        self.reusable = carry.reusable;
        self.k_from_h = carry.k_from_h;
        self.active = carry.active;
        self.k.copy_from_slice(&carry.k);
        self.lu_h = f64::NAN;
        if carry.reusable {
            self.jacob.copy_from_slice(&carry.jacob);
            if self.factor_iteration_matrix(carry.lu_h).is_err() {
                self.reusable = false;
            }
        }
    }

    /// A buffer for [`Sdirk::save_carry`], sized for this solver.
    pub fn new_carry(&self) -> SdirkCarry {
        SdirkCarry {
            jacob: vec![0.0; self.jacob.len()],
            k: vec![0.0; self.k.len()],
            reusable: false,
            lu_h: f64::NAN,
            k_from_h: f64::NAN,
            active: self.active,
        }
    }

    /// Dimension of the systems this solver was built for.
    pub fn dim(&self) -> usize {
        self.n
    }

    /// Number of stages of the selected method (2 or 3).
    pub fn stages(&self) -> usize {
        self.s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The gamma of the three-stage method is the root in (0, 1) of
    /// 6g^3 - 18g^2 + 9g - 1 near 0.435866521508459, and its Newton residual
    /// vanishes to roundoff.
    #[test]
    fn three_gamma_root_and_residual() {
        let g = sdirk_three_gamma();
        assert!((0.4..0.5).contains(&g), "g = {g}");
        assert!(
            (g - 0.435866521508459).abs() < 1.0e-14,
            "g = {g:?} differs from the published value"
        );
        let p = ((6.0 * g - 18.0) * g + 9.0) * g - 1.0;
        assert!(p.abs() < 1.0e-14, "residual = {p:e}");
    }

    /// Both methods satisfy the order-2 conditions (sum b = 1, sum b c = 1/2)
    /// and stiff accuracy (last row of A equals b); the three-stage method
    /// additionally satisfies the order-3 conditions (sum b c^2 = 1/3,
    /// sum b a c = 1/6). These are the classical RK order conditions
    /// (Hairer, Norsett and Wanner, Solving ODEs I, section II.2).
    #[test]
    fn order_conditions_and_stiff_accuracy() {
        for (method, expect_order3) in [(SdirkMethod::Two, false), (SdirkMethod::Three, true)] {
            let sd = Sdirk::new(
                1,
                method,
                NewtonOptions {
                    tol: 1.0e-12,
                    max_iter: 10,
                },
            );
            let s = sd.s;
            // Stiffly accurate: b equals the last row of A (c[s - 1] == 1).
            assert!(
                (sd.c[s - 1] - 1.0).abs() < 1.0e-15,
                "{method:?}: c_last != 1"
            );
            let b = &sd.a[(s - 1) * s..s * s];
            // sum b = 1
            let sum_b: f64 = b.iter().sum();
            assert!((sum_b - 1.0).abs() < 1.0e-14, "{method:?}: sum b = {sum_b}");
            // sum b c = 1/2
            let sum_bc: f64 = b.iter().zip(sd.c.iter()).map(|(bi, ci)| bi * ci).sum();
            assert!(
                (sum_bc - 0.5).abs() < 1.0e-14,
                "{method:?}: sum bc = {sum_bc}"
            );
            if expect_order3 {
                // sum b c^2 = 1/3
                let sum_bc2: f64 = b.iter().zip(sd.c.iter()).map(|(bi, ci)| bi * ci * ci).sum();
                assert!((sum_bc2 - 1.0 / 3.0).abs() < 1.0e-14, "sum bc2 = {sum_bc2}");
                // sum_{ij} b_i a_ij c_j = 1/6
                let mut sum_bac = 0.0;
                for (i, &bi) in b.iter().enumerate() {
                    for (j, &cj) in sd.c.iter().enumerate() {
                        sum_bac += bi * sd.a[i * s + j] * cj;
                    }
                }
                assert!((sum_bac - 1.0 / 6.0).abs() < 1.0e-14, "sum bac = {sum_bac}");
            }
        }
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

    /// One step of each method on y' = -y with h = 0.1 stays close to the
    /// analytic e^-0.1 (order 2 and 3 methods: errors O(h^2), O(h^3)).
    #[test]
    fn steps_track_analytic_decay() {
        let exact = (-0.1_f64).exp();
        for (method, bound) in [(SdirkMethod::Two, 1.0e-3_f64), (SdirkMethod::Three, 1.0e-4)] {
            let mut sys = Decay;
            let mut sd = Sdirk::new(
                1,
                method,
                NewtonOptions {
                    tol: 1.0e-12,
                    max_iter: 50,
                },
            );
            let mut y = [1.0];
            let stats = sd.step(&mut sys, 0.0, &mut y, 0.1).expect("step");
            assert!(stats.iterations >= 1);
            assert!((y[0] - exact).abs() < bound, "{method:?}: y = {}", y[0]);
        }
    }

    /// max_iter = 0 makes the Newton loop fail immediately, deterministically.
    #[test]
    fn newton_budget_zero_fails() {
        let mut sys = Decay;
        let mut sd = Sdirk::new(
            1,
            SdirkMethod::Two,
            NewtonOptions {
                tol: 1.0e-12,
                max_iter: 0,
            },
        );
        let mut y = [1.0];
        assert!(matches!(
            sd.step(&mut sys, 0.0, &mut y, 0.1),
            Err(SolveError::NewtonDidNotConverge { iterations: 0, .. })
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
        let mut sd = Sdirk::new(
            1,
            SdirkMethod::Three,
            NewtonOptions {
                tol: 1.0e-12,
                max_iter: 50,
            },
        );
        let mut y = [1.0];
        assert!(matches!(
            sd.step(&mut sys, 0.0, &mut y, 0.1),
            Err(SolveError::NonFinite)
        ));
    }
}
