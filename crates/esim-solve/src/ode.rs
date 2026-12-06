//! The [`OdeSystem`] trait: the interface every integrator in this crate consumes.

/// A system of ordinary differential equations
///
/// ```text
/// dy/dt = f(t, y),   y : [0, n) -> R
/// ```
///
/// Implementations must be pure functions of `(t, y)`: the same inputs must
/// always produce the same `dydt`, because the integrators rely on repeated
/// evaluations at identical arguments (first-same-as-last reuse, Newton
/// iterations) being consistent.
pub trait OdeSystem {
    /// Dimension `n` of the state vector `y`.
    fn dim(&self) -> usize;

    /// Evaluate the right-hand side `f(t, y)` and write the result into `dydt`.
    ///
    /// # Domain
    ///
    /// `y` and `dydt` must both have length [`OdeSystem::dim`]. `t` and every
    /// entry of `y` passed by the integrators are finite; `dydt` may be
    /// filled with non-finite values, which the adaptive integrators turn
    /// into [`crate::SolveError::NonFinite`] rather than a panic.
    fn rhs(&mut self, t: f64, y: &[f64], dydt: &mut [f64]);

    /// Number of trailing states that no derivative depends on (quadrature states, such
    /// as integrated losses). Their Jacobian columns are exactly zero, so
    /// [`crate::Sdirk`] does not form them by finite differences; the result is
    /// bit-identical to forming them. Default 0.
    ///
    /// # Domain
    ///
    /// At most [`OdeSystem::dim`]. Declaring a tail state that some derivative does read
    /// silently freezes that dependence out of the Newton matrix.
    fn passive_tail(&self) -> usize {
        0
    }

    /// Characteristic scale (> 0) for state component `i`, used by [`crate::Sdirk`] for
    /// componentwise Newton convergence and finite-difference Jacobian perturbations.
    /// Default 1.0.
    fn state_scale(&self, _i: usize) -> f64 {
        1.0
    }
}
