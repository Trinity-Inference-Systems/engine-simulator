//! Scaling a map to another engine (design document section 10).
//!
//! Scale factors in the style of NASA's map scaling: one factor for corrected flow, one for
//! pressure ratio minus one, one for efficiency. A scaled compressor evaluates the base model
//! at transformed arguments and maps the result back:
//!
//! ```text
//! W̄_b = W̄ / s_W,     n_b = n (Ω̄_max scaled by s_N)
//! Π   = 1 + s_Π (Π_b − 1)     for Π_b ≥ 1
//! Π   = Π_b^s_Π               for Π_b < 1      (C¹ at Π_b = 1, stays positive)
//! Δh̄  = Δh̄_b · r(Π_b) / s_η
//! r(Π_b) = (Π^k − 1) / (Π_b^k − 1),  r(1) = s_Π,  k = 0.2857
//! ```
//!
//! The turbine scales `Ψ` by `s_W,t`, `(1/π_t − 1)` by `s_Π,t` (NASA's turbine pressure-ratio
//! factor) and `η` by `s_η,t`. With all factors 1 the scaled model reproduces the unscaled
//! model bitwise: the transformation is bypassed entirely.

use libm::pow;

use crate::turbo::{CharPoint, TurboError};

/// Exponent of the work-ratio function `r(Π_b) = (Π^k − 1)/(Π_b^k − 1)` (dimensionless).
pub const WORK_RATIO_K: f64 = 0.2857;

/// Width of the neighbourhood of `Π_b = 1` in which [`CompressorScale::work_ratio`] uses the
/// series instead of the difference quotient (dimensionless).
pub const WORK_RATIO_SERIES_WIDTH: f64 = 1.0e-6;

/// Compressor scale factors of design document section 10: corrected flow `s_w`, pressure
/// ratio minus one `s_pi`, efficiency `s_eta` and corrected speed `s_n` (all dimensionless,
/// all positive). Plain data built by the parameter build from rated-point facts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompressorScale {
    /// Corrected-flow factor `s_W` (dimensionless); positive.
    pub s_w: f64,
    /// Pressure-ratio factor `s_Π` (dimensionless); positive.
    pub s_pi: f64,
    /// Efficiency factor `s_η` (dimensionless); positive.
    pub s_eta: f64,
    /// Corrected-speed factor `s_N` (dimensionless); positive. Geometric similarity S1 gives
    /// `s_N = 1/sqrt(s_W)`.
    pub s_n: f64,
}

impl CompressorScale {
    /// The unscaled model: all factors 1, which reproduces the base map bitwise.
    #[must_use]
    pub fn unity() -> Self {
        Self {
            s_w: 1.0,
            s_pi: 1.0,
            s_eta: 1.0,
            s_n: 1.0,
        }
    }

    /// True when all factors are exactly 1, so the base model can be called directly.
    #[must_use]
    pub fn is_unity(&self) -> bool {
        self.s_w == 1.0 && self.s_pi == 1.0 && self.s_eta == 1.0 && self.s_n == 1.0
    }

    pub(crate) fn validate(&self) -> Result<(), TurboError> {
        for (name, v) in [
            ("s_w", self.s_w),
            ("s_pi", self.s_pi),
            ("s_eta", self.s_eta),
            ("s_n", self.s_n),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(TurboError::InvalidParameter { name, value: v });
            }
        }
        Ok(())
    }

    /// Scaled pressure ratio from a base pressure ratio `pi_b` (dimensionless):
    /// `1 + s_Π (Π_b − 1)` for `Π_b ≥ 1`, `Π_b^s_Π` for `Π_b < 1`. Continuous with
    /// continuous slope at `Π_b = 1`, and positive for every `Π_b > 0`.
    #[must_use]
    pub fn scale_pi(&self, pi_b: f64) -> f64 {
        if pi_b >= 1.0 {
            1.0 + self.s_pi * (pi_b - 1.0)
        } else {
            pow(pi_b, self.s_pi)
        }
    }

    /// Base pressure ratio from a scaled pressure ratio `pi` (dimensionless): the inverse of
    /// [`CompressorScale::scale_pi`].
    #[must_use]
    pub fn unscale_pi(&self, pi: f64) -> f64 {
        if pi >= 1.0 {
            1.0 + (pi - 1.0) / self.s_pi
        } else {
            pow(pi, 1.0 / self.s_pi)
        }
    }

    /// Work-ratio factor `r(Π_b) = (Π^k − 1)/(Π_b^k − 1)` that converts the base corrected
    /// work so that the efficiency becomes `s_η η_b` at the scaled pressure ratio, with
    /// `r(1) = s_Π` and a first-order series for `|Π_b − 1| < 1e-6` (design document
    /// section 10).
    #[must_use]
    pub fn work_ratio(&self, pi: f64, pi_b: f64) -> f64 {
        let eps = pi_b - 1.0;
        if eps.abs() < WORK_RATIO_SERIES_WIDTH {
            // r ≈ s_Π (1 + c ε): for Π_b ≥ 1, c = (k−1)(s_Π−1)/2; for Π_b < 1,
            // c = k (s_Π−1)/2 (both from expanding Π^k − 1 to first order in ε).
            let c = if pi_b >= 1.0 {
                (WORK_RATIO_K - 1.0) * (self.s_pi - 1.0) / 2.0
            } else {
                WORK_RATIO_K * (self.s_pi - 1.0) / 2.0
            };
            return self.s_pi * (1.0 + c * eps);
        }
        (pow(pi, WORK_RATIO_K) - 1.0) / (pow(pi_b, WORK_RATIO_K) - 1.0)
    }

    /// Applies the scale to a backward-mode base characteristic evaluated at base arguments
    /// `(w_corr / s_w, omega_corr / s_n)`: the corrected flow input is the scaled machine's,
    /// the pressure ratio and the work are transformed back, and the slope follows by the
    /// chain rule.
    pub(crate) fn apply_backward(
        &self,
        base: &CharPoint,
        w_corr_kg_per_s: f64,
        _omega_corr_rad_per_s: f64,
    ) -> CharPoint {
        if self.is_unity() {
            return *base;
        }
        let pi = self.scale_pi(base.pi);
        let r = self.work_ratio(pi, base.pi);
        let dpi_dw = if base.pi >= 1.0 {
            self.s_pi * base.dpi_dw_s_per_kg / self.s_w
        } else {
            self.s_pi * pow(base.pi, self.s_pi - 1.0) * base.dpi_dw_s_per_kg / self.s_w
        };
        CharPoint {
            pi,
            w_corr_kg_per_s,
            dpi_dw_s_per_kg: dpi_dw,
            e_j_per_kg: base.e_j_per_kg * r / self.s_eta,
            e_per_speed: base.e_per_speed * r / (self.s_eta * self.s_n),
            region: base.region,
        }
    }

    /// Applies the scale to a forward-mode base characteristic evaluated at base pressure
    /// ratio `unscale_pi(pi)`: the corrected flow output is scaled by `s_w`, the work by
    /// `r/s_η`, and the slope follows by the chain rule.
    pub(crate) fn apply_forward(
        &self,
        base: &CharPoint,
        pi: f64,
        _omega_corr_rad_per_s: f64,
    ) -> CharPoint {
        if self.is_unity() {
            return *base;
        }
        let r = self.work_ratio(pi, base.pi);
        // dΠ/dW̄ of the scaled machine: (dΠ/dΠ_b) · base slope / s_w.
        let dpi_dw = if base.pi >= 1.0 {
            self.s_pi * base.dpi_dw_s_per_kg / self.s_w
        } else {
            self.s_pi * pow(base.pi, self.s_pi - 1.0) * base.dpi_dw_s_per_kg / self.s_w
        };
        CharPoint {
            pi,
            w_corr_kg_per_s: self.s_w * base.w_corr_kg_per_s,
            dpi_dw_s_per_kg: dpi_dw,
            e_j_per_kg: base.e_j_per_kg * r / self.s_eta,
            e_per_speed: base.e_per_speed * r / (self.s_eta * self.s_n),
            region: base.region,
        }
    }
}

/// Turbine scale factors of design document section 10: reduced flow `s_w_t`, turbine
/// pressure-ratio factor `s_pi_t` acting on `(1/π_t − 1)`, efficiency `s_eta_t` and reduced
/// speed `s_n_t` (all dimensionless, all positive).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurbineScale {
    /// Reduced-flow factor `s_W,t` (dimensionless); positive.
    pub s_w_t: f64,
    /// Pressure-ratio factor `s_Π,t` acting on `(1/π_t − 1)` (dimensionless); positive.
    pub s_pi_t: f64,
    /// Efficiency factor `s_η,t` (dimensionless); positive.
    pub s_eta_t: f64,
    /// Reduced-speed factor `s_N,t` (dimensionless); positive. The base map's speed
    /// functions are evaluated at `Ω_t / s_N,t`. Geometric similarity S1 gives the
    /// compressor's `s_N` on the common shaft, with the tip radius `r_t = r_t,b / s_N`, so
    /// the blade speed ratio at a scaled point equals the base one.
    pub s_n_t: f64,
}

impl TurbineScale {
    /// The unscaled model: all factors 1.
    #[must_use]
    pub fn unity() -> Self {
        Self {
            s_w_t: 1.0,
            s_pi_t: 1.0,
            s_eta_t: 1.0,
            s_n_t: 1.0,
        }
    }

    /// True when all factors are exactly 1.
    #[must_use]
    pub fn is_unity(&self) -> bool {
        self.s_w_t == 1.0 && self.s_pi_t == 1.0 && self.s_eta_t == 1.0 && self.s_n_t == 1.0
    }

    pub(crate) fn validate(&self) -> Result<(), TurboError> {
        for (name, v) in [
            ("s_w_t", self.s_w_t),
            ("s_pi_t", self.s_pi_t),
            ("s_eta_t", self.s_eta_t),
            ("s_n_t", self.s_n_t),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(TurboError::InvalidParameter { name, value: v });
            }
        }
        Ok(())
    }

    /// Base expansion ratio from the actual `pi_t = p4/p3` (dimensionless, in (0, 1]):
    /// `(1/π_t − 1) = s_Π,t (1/π_t,b − 1)`.
    #[must_use]
    pub fn unscale_pi_t(&self, pi_t: f64) -> f64 {
        1.0 / (1.0 + (1.0 / pi_t - 1.0) / self.s_pi_t)
    }
}
