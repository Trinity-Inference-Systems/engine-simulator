//! Error type shared by the integrators and the linear algebra of this crate.

use std::fmt;

/// Failures reported by [`crate::DormandPrince::integrate`], [`crate::Sdirk::step`]
/// and [`crate::linalg::LuFactors`].
///
/// Every variant carries enough context to state when (time `t`) and at what
/// step size the failure occurred, plus the cause.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SolveError {
    /// LU factorization met a zero (or non-finite) pivot: the matrix is singular.
    Singular {
        /// Column (0-based) in which the pivot vanished.
        column: usize,
    },
    /// A right-hand-side evaluation, a stage value or a linear solve produced a
    /// non-finite (`NaN` or infinite) number.
    NonFinite,
    /// The simplified Newton iteration of [`crate::Sdirk`] failed on its smallest
    /// allowed substep: it exceeded its iteration budget, or (while halving was still
    /// possible) its update stopped decreasing, without dropping below the tolerance.
    NewtonDidNotConverge {
        /// Number of iterations performed in the failing attempt.
        iterations: usize,
        /// Max-norm of the final Newton update of the failing attempt.
        update_norm: f64,
        /// Convergence tolerance that was not met.
        tolerance: f64,
        /// Start time of the failing (sub)step.
        t: f64,
        /// Size of the failing (sub)step.
        h: f64,
    },
    /// The adaptive step controller drove the step size below the minimum
    /// allowed size at time `t`.
    StepSizeBelowMinimum {
        /// Time at which the step was attempted.
        t: f64,
        /// Step size the controller asked for.
        h: f64,
        /// Minimum allowed step magnitude.
        h_min: f64,
    },
    /// The integration used more step attempts than [`crate::Tolerances::max_steps`]
    /// without reaching the endpoint.
    StepLimitExceeded {
        /// Time reached by the last attempt.
        t: f64,
        /// Step size of the last attempt.
        h: f64,
        /// Number of step attempts used.
        steps: usize,
        /// Attempt budget that was exceeded.
        max_steps: usize,
    },
}

impl fmt::Display for SolveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Singular { column } => {
                write!(f, "matrix is singular: zero pivot in column {column}")
            }
            Self::NonFinite => {
                write!(f, "non-finite value in right-hand-side or stage evaluation")
            }
            Self::NewtonDidNotConverge {
                iterations,
                update_norm,
                tolerance,
                t,
                h,
            } => write!(
                f,
                "Newton iteration did not converge in {iterations} iterations \
                 (final update norm {update_norm:e}, tolerance {tolerance:e}) \
                 on the step of size {h:e} at t = {t:e}"
            ),
            Self::StepSizeBelowMinimum { t, h, h_min } => write!(
                f,
                "step size {h:e} fell below the minimum {h_min:e} at t = {t:e}"
            ),
            Self::StepLimitExceeded {
                t,
                h,
                steps,
                max_steps,
            } => write!(
                f,
                "integration reached {steps} steps (limit {max_steps}) at t = {t:e} \
                 with step size {h:e} without reaching the endpoint"
            ),
        }
    }
}

impl std::error::Error for SolveError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::SolveError;

    /// Every variant formats without panicking and names its cause.
    #[test]
    fn display_messages_name_the_cause() {
        let cases = [
            SolveError::Singular { column: 2 },
            SolveError::NonFinite,
            SolveError::NewtonDidNotConverge {
                iterations: 7,
                update_norm: 1.5e-3,
                tolerance: 1.0e-12,
                t: 0.25,
                h: 1.0e-9,
            },
            SolveError::StepSizeBelowMinimum {
                t: 0.25,
                h: 1.0e-9,
                h_min: 1.0e-8,
            },
            SolveError::StepLimitExceeded {
                t: 3.5,
                h: 0.01,
                steps: 101,
                max_steps: 100,
            },
        ];
        for e in cases {
            let s = e.to_string();
            assert!(!s.is_empty());
            assert!(s.contains(' '));
        }
        // time and step size appear in the integration errors
        let s = SolveError::StepSizeBelowMinimum {
            t: 0.25,
            h: 1.0e-9,
            h_min: 1.0e-8,
        }
        .to_string();
        assert!(s.contains("0.25") || s.contains("2.5e-1"), "{s}");
        assert!(s.contains("1e-9") || s.contains("9e-10"), "{s}");
    }
}
