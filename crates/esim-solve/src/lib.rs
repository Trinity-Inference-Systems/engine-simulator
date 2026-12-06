//! Deterministic ODE integrators and dense linear algebra for small systems.
//!
//! This crate provides fixed-step and adaptive integrators for small dense
//! systems of ordinary differential equations `dy/dt = f(t, y)` (n up to a
//! few hundred), plus the LU machinery the implicit integrators need:
//!
//! * [`Rk4`] — classical fourth-order Runge-Kutta (non-stiff).
//! * [`DormandPrince`] — Dormand-Prince 5(4) embedded pair with adaptive step
//!   control and first-same-as-last reuse (Dormand and Prince 1980).
//! * [`Sdirk`] — two and three-stage singly diagonally implicit Runge-Kutta
//!   methods of Alexander (1977): L-stable, stiffly accurate, stage equations
//!   solved by simplified Newton with a frozen forward-difference Jacobian;
//!   a step whose Newton iteration fails is halved deterministically, each
//!   half with a Jacobian of its own.
//! * [`linalg::LuFactors`] — dense LU factorization with partial pivoting.
//!
//! # Determinism
//!
//! Results are bit-identical across runs and platforms: no randomness, no
//! threads, no `mul_add`, and every operation is IEEE `+ - * /`,
//! [`f64::sqrt`] (correctly rounded) or, for the adaptive controller's
//! fractional power, `libm::pow`, a pure-Rust implementation that gives the
//! same result on every platform.
//!
//! # Allocation
//!
//! Every solver allocates its scratch buffers at construction. The step and
//! integration loops perform no heap allocation: [`Sdirk::step`] reuses one
//! [`linalg::LuFactors`] via [`linalg::LuFactors::factor_in_place`], and the
//! Dormand-Prince FSAL stage is kept in the solver's stage buffer.
//!
//! ```
//! use esim_solve::{OdeSystem, Rk4};
//!
//! struct Decay;
//! impl OdeSystem for Decay {
//!     fn dim(&self) -> usize {
//!         1
//!     }
//!     fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
//!         dydt[0] = -y[0];
//!     }
//! }
//!
//! let mut sys = Decay;
//! let mut rk = Rk4::new(1);
//! let mut y = [1.0_f64];
//! let mut t = 0.0_f64;
//! for _ in 0..10 {
//!     rk.step(&mut sys, t, &mut y, 0.1);
//!     t += 0.1;
//! }
//! // RK4 error at h = 0.1 over one time unit is O(h^4) ~ 1e-5.
//! assert!((y[0] - (-1.0_f64).exp()).abs() < 1.0e-5);
//! ```
//!
//! # References
//!
//! * J. R. Dormand and P. J. Prince, "A family of embedded Runge-Kutta
//!   formulae", *Journal of Computational and Applied Mathematics* 6 (1980)
//!   19–26.
//! * R. Alexander, "Diagonally implicit Runge-Kutta methods for stiff
//!   ordinary differential equations", *SIAM Journal on Numerical Analysis*
//!   14 (1977) 1006–1021.
//! * E. Hairer, S. P. Nørsett and G. Wanner, *Solving Ordinary Differential
//!   Equations I: Nonstiff Problems*, 2nd edition, Springer (1993), sections
//!   II.1–II.2 (Runge-Kutta theory) and II.5 (embedded pairs).
//! * G. H. Golub and C. F. Van Loan, *Matrix Computations*, 4th edition,
//!   Johns Hopkins (2013), section 4.3 (LU with partial pivoting).
//! * A. Prothero and A. Robinson, "On the stability and accuracy of one-step
//!   methods for solving slightly stiff systems of ordinary differential
//!   equations", *The Computer Journal* 17 (1974) 317–320.

mod dopri5;
mod error;
mod ode;
mod rk4;
mod sdirk;

pub mod linalg;

pub use crate::dopri5::{DormandPrince, IntegrationStats, Tolerances};
pub use crate::error::SolveError;
pub use crate::ode::OdeSystem;
pub use crate::rk4::Rk4;
pub use crate::sdirk::{
    DEFAULT_MAX_HALVINGS, NewtonOptions, Sdirk, SdirkCarry, SdirkMethod, StepStats,
};
