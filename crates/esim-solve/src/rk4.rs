//! Classic fourth-order Runge-Kutta (RK4) for small dense systems.

use crate::ode::OdeSystem;

/// Fixed-step classical fourth-order Runge-Kutta integrator.
///
/// One step implements the classical RK4 scheme (Butcher 1964; Hairer, Nørsett
/// and Wanner, *Solving Ordinary Differential Equations I*, section II.1):
///
/// ```text
/// k1 = f(t,       y)
/// k2 = f(t + h/2, y + (h/2) k1)
/// k3 = f(t + h/2, y + (h/2) k2)
/// k4 = f(t + h,   y + h k3)
/// y_new = y + (h/6) (k1 + 2 k2 + 2 k3 + k4)
/// ```
///
/// All scratch buffers are allocated by [`Rk4::new`]; [`Rk4::step`] performs
/// no heap allocation. Results are deterministic: the same inputs always
/// produce bit-identical outputs (only IEEE `+ - * /` are used).
pub struct Rk4 {
    n: usize,
    k1: Vec<f64>,
    k2: Vec<f64>,
    k3: Vec<f64>,
    k4: Vec<f64>,
    ytmp: Vec<f64>,
}

impl Rk4 {
    /// Create an RK4 solver for a system of dimension `n`.
    ///
    /// Allocates all scratch buffers up front; [`Rk4::step`] never allocates.
    /// `n = 0` is accepted (a degenerate, empty system).
    pub fn new(n: usize) -> Rk4 {
        Rk4 {
            n,
            k1: vec![0.0; n],
            k2: vec![0.0; n],
            k3: vec![0.0; n],
            k4: vec![0.0; n],
            ytmp: vec![0.0; n],
        }
    }

    /// Advance `y` by one step of size `h`: `y` is overwritten with the
    /// RK4 approximation of the solution at `t + h`.
    ///
    /// # Domain
    ///
    /// `y` must have length `self.dim()` and `h`, `t` must be finite.
    /// Non-finite right-hand sides propagate into `y` silently: RK4 has no
    /// error channel by design (the adaptive integrators report them instead).
    pub fn step(&mut self, sys: &mut impl OdeSystem, t: f64, y: &mut [f64], h: f64) {
        debug_assert_eq!(y.len(), self.n);
        debug_assert!(h.is_finite() && t.is_finite());
        let half = 0.5 * h;
        sys.rhs(t, y, &mut self.k1);
        for (i, &yv) in y.iter().enumerate() {
            self.ytmp[i] = yv + half * self.k1[i];
        }
        sys.rhs(t + half, &self.ytmp, &mut self.k2);
        for (i, &yv) in y.iter().enumerate() {
            self.ytmp[i] = yv + half * self.k2[i];
        }
        sys.rhs(t + half, &self.ytmp, &mut self.k3);
        for (i, &yv) in y.iter().enumerate() {
            self.ytmp[i] = yv + h * self.k3[i];
        }
        sys.rhs(t + h, &self.ytmp, &mut self.k4);
        let sixth = h / 6.0;
        for (i, yv) in y.iter_mut().enumerate() {
            *yv += sixth * (self.k1[i] + 2.0 * self.k2[i] + 2.0 * self.k3[i] + self.k4[i]);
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

    /// Scalar decay y' = -y; RK4 with h = 0.1 from 0 to 1 must agree with
    /// e^-1 = 0.36787944117144233 to O(h^4) ~ 1e-5 (independent reference:
    /// the analytic solution).
    struct Decay;
    impl OdeSystem for Decay {
        fn dim(&self) -> usize {
            1
        }
        fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
            dydt[0] = -y[0];
        }
    }

    #[test]
    fn rk4_matches_analytic_decay() {
        let mut sys = Decay;
        let mut rk = Rk4::new(1);
        let mut y = [1.0f64];
        let mut t = 0.0f64;
        for _ in 0..10 {
            rk.step(&mut sys, t, &mut y, 0.1);
            t += 0.1;
        }
        let exact = (-1.0f64).exp();
        assert!(
            (y[0] - exact).abs() < 1.0e-5,
            "y = {} exact = {}",
            y[0],
            exact
        );
    }

    /// dim() reports the construction dimension.
    #[test]
    fn dim_reported() {
        assert_eq!(Rk4::new(5).dim(), 5);
        assert_eq!(Rk4::new(0).dim(), 0);
    }
}
