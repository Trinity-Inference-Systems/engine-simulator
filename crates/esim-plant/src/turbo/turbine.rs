//! Turbine, wastegate and turbine table map (design document section 6).
//!
//! Flow: nozzle-type law with speed-dependent coefficients,
//!
//! ```text
//! Ñ   = Ω_t / Ω_flow                       Ω_t = ω / sqrt(T3 · ρR)
//! Ψ0  = c00 + c02 Ñ²
//! k1  = c10 + c11 Ñ
//! k2  = c20 + c21 Ñ + c22 Ñ²
//! Ψ   = Ψ0 · f_vgt(u_vgt) · F(π_t)
//! F   = (1 − π_t^k1)^k2                     for π_t ≤ π_lin
//! F   = A x + B x³,  x = 1 − π_t            for π_lin < π_t ≤ 1
//! W   = Ψ · p3 / sqrt(T3 · ρR)
//! ```
//!
//! The cubic replaces the infinite slope of `(1 − π^k1)^k2` at `π = 1` by a finite one,
//! exactly as `esim_flow::Orifice::regularized_flow_function` does for the orifice.
//!
//! Efficiency: two forms in the blade speed ratio `BSR = r_t ω / c_s`, `c_s = sqrt(2 Δh_is)`:
//! the LiU quadratic (reference reproduction) and a cubic through zero (default for new
//! parameter sets, needed for start from rest).

use libm::{pow, sqrt};

use crate::turbo::{
    IsentropicModel, TurbineScale, TurboError, hermite_eval, monotone_slopes, speed_line_window,
    validate_turbo_point, window_hermite_slopes,
};
use crate::volume::{GasPoint, Stream, VolumeRate};
use esim_flow::Orifice;
use esim_thermo::WorkingGas;

/// Flow-map speed normalization `Ω_flow = 1000 rpm/K^0.5` in rad/(s K^0.5):
/// 1000 · 2π/60 (design document section 6.1).
pub const OMEGA_FLOW_RAD_PER_S_K05: f64 = 104.71975511965977;

/// Efficiency-map speed normalization `Ω_eta = 10 000 rpm/K^0.5` in rad/(s K^0.5):
/// 10 000 · 2π/60 (design document section 6.3).
pub const OMEGA_ETA_RAD_PER_S_K05: f64 = 1047.1975511965977;

/// Nozzle-type turbine flow law with speed-dependent coefficients (design document section
/// 6.1). Plain data built by the parameter build; the coefficient names follow the design
/// document. The reduced-flow coefficients `c00`, `c02` are in kg K^0.5/(s Pa); for LiU
/// Diesel 2 reproduction divide the released `k0` values (kg/s K^0.5/kPa) by 1000.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NozzleTurbine {
    /// Constant term of `Ψ0` (kg K^0.5/(s Pa)).
    pub c00: f64,
    /// Quadratic coefficient of `Ψ0` in `Ñ` (kg K^0.5/(s Pa)).
    pub c02: f64,
    /// Constant term of `k1` (dimensionless).
    pub c10: f64,
    /// Linear coefficient of `k1` in `Ñ` (dimensionless).
    pub c11: f64,
    /// Constant term of `k2` (dimensionless).
    pub c20: f64,
    /// Linear coefficient of `k2` in `Ñ` (dimensionless).
    pub c21: f64,
    /// Quadratic coefficient of `k2` in `Ñ` (dimensionless).
    pub c22: f64,
    /// Pressure ratio `π_lin` where the cubic replaces `(1 − π^k1)^k2` (dimensionless, in
    /// (0, 1)); design default 0.99. Every LiU reference point has `π_t < 0.75`, where the
    /// law is unchanged.
    pub pi_lin: f64,
}

impl NozzleTurbine {
    /// Validates the coefficients.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for a non-finite coefficient or `pi_lin` outside
    /// (0, 1).
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        c00: f64,
        c02: f64,
        c10: f64,
        c11: f64,
        c20: f64,
        c21: f64,
        c22: f64,
        pi_lin: f64,
    ) -> Result<Self, TurboError> {
        let t = Self {
            c00,
            c02,
            c10,
            c11,
            c20,
            c21,
            c22,
            pi_lin,
        };
        for (name, v) in [
            ("c00", t.c00),
            ("c02", t.c02),
            ("c10", t.c10),
            ("c11", t.c11),
            ("c20", t.c20),
            ("c21", t.c21),
            ("c22", t.c22),
        ] {
            if !v.is_finite() {
                return Err(TurboError::InvalidParameter { name, value: v });
            }
        }
        if !(pi_lin.is_finite() && pi_lin > 0.0 && pi_lin < 1.0) {
            return Err(TurboError::InvalidParameter {
                name: "pi_lin",
                value: pi_lin,
            });
        }
        Ok(t)
    }

    /// `Ψ0 = c00 + c02 Ñ²` (kg K^0.5/(s Pa)) at flow speed parameter `Ñ` (dimensionless).
    #[must_use]
    pub fn psi0(&self, n_tilde: f64) -> f64 {
        self.c00 + self.c02 * n_tilde * n_tilde
    }

    /// `k1 = c10 + c11 Ñ` (dimensionless).
    #[must_use]
    pub fn k1(&self, n_tilde: f64) -> f64 {
        self.c10 + self.c11 * n_tilde
    }

    /// `k2 = c20 + c21 Ñ + c22 Ñ²` (dimensionless).
    #[must_use]
    pub fn k2(&self, n_tilde: f64) -> f64 {
        self.c20 + self.c21 * n_tilde + self.c22 * n_tilde * n_tilde
    }

    /// Flow factor `F(π_t)` at expansion ratio `pi_t = p4/p3` (dimensionless) and flow speed
    /// parameter `Ñ` (dimensionless): `(1 − π_t^k1)^k2` up to `pi_lin`, the matching cubic
    /// `A x + B x³` in `x = 1 − π_t` above it.
    #[must_use]
    pub fn flow_factor(&self, pi_t: f64, n_tilde: f64) -> f64 {
        if pi_t <= self.pi_lin {
            pow(1.0 - pow(pi_t, self.k1(n_tilde)), self.k2(n_tilde))
        } else {
            let (a, b) = self.cubic_coefficients(n_tilde);
            let x = 1.0 - pi_t;
            a * x + b * x * x * x
        }
    }

    /// Derivative `dF/dπ_t` of [`NozzleTurbine::flow_factor`] (dimensionless).
    #[must_use]
    pub fn flow_factor_dpi(&self, pi_t: f64, n_tilde: f64) -> f64 {
        let k1 = self.k1(n_tilde);
        let k2 = self.k2(n_tilde);
        if pi_t <= self.pi_lin {
            -k1 * k2 * pow(pi_t, k1 - 1.0) * pow(1.0 - pow(pi_t, k1), k2 - 1.0)
        } else {
            let (a, b) = self.cubic_coefficients(n_tilde);
            let x = 1.0 - pi_t;
            -(a + 3.0 * b * x * x)
        }
    }

    /// Cubic matching coefficients `A`, `B` of the flow factor above `pi_lin`:
    /// `A = (3 F_l − x_l F'_l)/(2 x_l)`, `B = (x_l F'_l − F_l)/(2 x_l³)`, with
    /// `x_l = 1 − π_lin` and `F'_l = dF/dx` at `x_l` `= k1 k2 π_lin^(k1−1) (1 − π_lin^k1)^(k2−1)`.
    /// The cubic `A x + B x³` matches `F` and `dF/dx` at `x_l`, so `F` and `dF/dπ` are
    /// continuous across `pi_lin`; exposed for the regularization continuity check.
    #[must_use]
    pub fn cubic_coefficients(&self, n_tilde: f64) -> (f64, f64) {
        let k1 = self.k1(n_tilde);
        let k2 = self.k2(n_tilde);
        let pi_lin = self.pi_lin;
        let x_l = 1.0 - pi_lin;
        let f_l = pow(1.0 - pow(pi_lin, k1), k2);
        let f_pl = k1 * k2 * pow(pi_lin, k1 - 1.0) * pow(1.0 - pow(pi_lin, k1), k2 - 1.0);
        let a = (3.0 * f_l - x_l * f_pl) / (2.0 * x_l);
        let b = (x_l * f_pl - f_l) / (2.0 * x_l * x_l * x_l);
        (a, b)
    }
}

/// LiU Diesel 2 / Wahlström quadratic efficiency in the blade speed ratio (design document
/// section 6.3, Form Q):
///
/// ```text
/// η_t = η_max(Ñ₂) − k_η(Ñ₂) · (BSR − BSR_opt(Ñ₂))²
/// η_max = c_eta0 + c_eta1 Ñ₂ + c_eta2 Ñ₂²
/// k_η   = −(c_max0 + c_max1 Ñ₂)
/// BSR_opt = c_bsr0 + c_bsr1 Ñ₂ + c_bsr2 Ñ₂²
/// ```
///
/// Form Q does not vanish at `BSR = 0` and is negative at low speed for the LiU parameters,
/// so the turbine would brake a shaft at rest; it is kept for reproduction of LiU and
/// Wahlström, and its torque is evaluated as `P_t / max(ω, ω_floor)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuadraticEfficiency {
    /// Peak-efficiency constant term (dimensionless).
    pub c_eta0: f64,
    /// Peak-efficiency linear coefficient (dimensionless).
    pub c_eta1: f64,
    /// Peak-efficiency quadratic coefficient (dimensionless).
    pub c_eta2: f64,
    /// Curvature constant term (dimensionless); `k_η = −(c_max0 + c_max1 Ñ₂)`.
    pub c_max0: f64,
    /// Curvature linear coefficient (dimensionless).
    pub c_max1: f64,
    /// Optimal-BSR constant term (dimensionless).
    pub c_bsr0: f64,
    /// Optimal-BSR linear coefficient (dimensionless).
    pub c_bsr1: f64,
    /// Optimal-BSR quadratic coefficient (dimensionless).
    pub c_bsr2: f64,
    /// Speed floor for the torque `P_t / max(ω, ω_floor)` (rad/s); the design document
    /// fixes it at `0.01 Ω̄_max` of the matched compressor map.
    pub omega_floor_rad_per_s: f64,
}

impl QuadraticEfficiency {
    /// Validates the coefficients.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for a non-finite coefficient or a non-positive speed
    /// floor.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        c_eta0: f64,
        c_eta1: f64,
        c_eta2: f64,
        c_max0: f64,
        c_max1: f64,
        c_bsr0: f64,
        c_bsr1: f64,
        c_bsr2: f64,
        omega_floor_rad_per_s: f64,
    ) -> Result<Self, TurboError> {
        let q = Self {
            c_eta0,
            c_eta1,
            c_eta2,
            c_max0,
            c_max1,
            c_bsr0,
            c_bsr1,
            c_bsr2,
            omega_floor_rad_per_s,
        };
        for (name, v) in [
            ("c_eta0", q.c_eta0),
            ("c_eta1", q.c_eta1),
            ("c_eta2", q.c_eta2),
            ("c_max0", q.c_max0),
            ("c_max1", q.c_max1),
            ("c_bsr0", q.c_bsr0),
            ("c_bsr1", q.c_bsr1),
            ("c_bsr2", q.c_bsr2),
            ("omega_floor_rad_per_s", q.omega_floor_rad_per_s),
        ] {
            if !v.is_finite() || (name == "omega_floor_rad_per_s" && v <= 0.0) {
                return Err(TurboError::InvalidParameter { name, value: v });
            }
        }
        Ok(q)
    }

    /// Peak efficiency `η_max(Ñ₂)` (dimensionless) at efficiency speed parameter
    /// `n2 = Ω_t / Ω_eta` (dimensionless).
    #[must_use]
    pub fn eta_max(&self, n2: f64) -> f64 {
        self.c_eta0 + self.c_eta1 * n2 + self.c_eta2 * n2 * n2
    }

    /// Curvature `k_η(Ñ₂) = −(c_max0 + c_max1 Ñ₂)` (dimensionless).
    #[must_use]
    pub fn k_eta(&self, n2: f64) -> f64 {
        -(self.c_max0 + self.c_max1 * n2)
    }

    /// Optimal blade speed ratio `BSR_opt(Ñ₂)` (dimensionless).
    #[must_use]
    pub fn bsr_opt(&self, n2: f64) -> f64 {
        self.c_bsr0 + self.c_bsr1 * n2 + self.c_bsr2 * n2 * n2
    }

    /// Efficiency (dimensionless) at efficiency speed parameter `n2` and blade speed ratio
    /// `bsr` (dimensionless).
    #[must_use]
    pub fn eta(&self, n2: f64, bsr: f64) -> f64 {
        let d = bsr - self.bsr_opt(n2);
        self.eta_max(n2) - self.k_eta(n2) * d * d
    }
}

/// Cubic-through-zero efficiency (design document section 6.3, Form Z), the default for new
/// parameter sets:
///
/// ```text
/// r   = BSR / BSR_opt(Ñ₂)
/// g(r) = A r + B r² + C r³,   C = (r0 − 2)/(r0 − 1)²,  B = −1 − 2C,  A = 2 + C
/// η_t = η_max(Ñ₂) · g(r)
/// ```
///
/// `g(0) = 0`, `g(1) = 1`, `g'(1) = 0`, `g(r0) = 0`, where `r0 = BSR_0/BSR_opt` places the
/// upper zero `BSR_0`; `r0` must lie in `(1.5, 2]`. `η_max` and `BSR_opt` are quadratic
/// polynomials in `Ñ₂`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CubicEfficiency {
    /// `η_max` constant term (dimensionless).
    pub eta_max0: f64,
    /// `η_max` linear coefficient in `Ñ₂` (dimensionless).
    pub eta_max1: f64,
    /// `η_max` quadratic coefficient in `Ñ₂` (dimensionless).
    pub eta_max2: f64,
    /// `BSR_opt` constant term (dimensionless).
    pub bsr_opt0: f64,
    /// `BSR_opt` linear coefficient in `Ñ₂` (dimensionless).
    pub bsr_opt1: f64,
    /// `BSR_opt` quadratic coefficient in `Ñ₂` (dimensionless).
    pub bsr_opt2: f64,
    /// Upper-zero placement `r0 = BSR_0/BSR_opt` (dimensionless), in (1.5, 2].
    pub r0: f64,
}

impl CubicEfficiency {
    /// Validates the coefficients; `r0` must lie in (1.5, 2] — at `r0 = 1.5` the slope `A` at
    /// the origin reaches zero (no stall torque), and below it `g` turns negative near the
    /// origin.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for a non-finite coefficient or `r0` outside
    /// (1.5, 2].
    pub fn new(
        eta_max0: f64,
        eta_max1: f64,
        eta_max2: f64,
        bsr_opt0: f64,
        bsr_opt1: f64,
        bsr_opt2: f64,
        r0: f64,
    ) -> Result<Self, TurboError> {
        let z = Self {
            eta_max0,
            eta_max1,
            eta_max2,
            bsr_opt0,
            bsr_opt1,
            bsr_opt2,
            r0,
        };
        for (name, v) in [
            ("eta_max0", z.eta_max0),
            ("eta_max1", z.eta_max1),
            ("eta_max2", z.eta_max2),
            ("bsr_opt0", z.bsr_opt0),
            ("bsr_opt1", z.bsr_opt1),
            ("bsr_opt2", z.bsr_opt2),
        ] {
            if !v.is_finite() {
                return Err(TurboError::InvalidParameter { name, value: v });
            }
        }
        if !(r0.is_finite() && r0 > 1.5 && r0 <= 2.0) {
            return Err(TurboError::InvalidParameter {
                name: "r0",
                value: r0,
            });
        }
        Ok(z)
    }

    /// Cubic coefficients `(A, B, C)` of `g(r) = A r + B r² + C r³`.
    #[must_use]
    pub fn coefficients(&self) -> (f64, f64, f64) {
        let c = (self.r0 - 2.0) / ((self.r0 - 1.0) * (self.r0 - 1.0));
        let b = -1.0 - 2.0 * c;
        let a = 2.0 + c;
        (a, b, c)
    }

    /// `g(r) = A r + B r² + C r³` at `r = BSR / BSR_opt` (dimensionless) up to the upper
    /// zero `r0`; beyond it the quadratic with the cubic's value and first two derivatives
    /// at `r0`, `g'(r0) (r − r0) + ½ g''(r0) (r − r0)²` (identical for `r0 = 2`, where
    /// `C = 0`). The specific work `η Δh_is = η_max g(r) U² / (2 BSR_opt² r²)` then stays
    /// bounded as the pressure drop vanishes at a spinning rotor (`r → ∞`), where the cubic
    /// with `C < 0` would grow as `r`.
    #[must_use]
    pub fn g(&self, r: f64) -> f64 {
        r * self.g_over_r(r)
    }

    /// `g(r)/r` (dimensionless), finite at `r = 0` where it is the slope `A`; the torque
    /// of Form Z uses it.
    #[must_use]
    pub fn g_over_r(&self, r: f64) -> f64 {
        let (a, b, c) = self.coefficients();
        if r <= self.r0 {
            return a + r * (b + c * r);
        }
        let r0 = self.r0;
        let d1 = a + r0 * (2.0 * b + 3.0 * c * r0);
        let d2 = 2.0 * b + 6.0 * c * r0;
        let x = r - r0;
        x * (d1 + 0.5 * d2 * x) / r
    }

    /// Peak efficiency `η_max(Ñ₂)` (dimensionless).
    #[must_use]
    pub fn eta_max(&self, n2: f64) -> f64 {
        self.eta_max0 + self.eta_max1 * n2 + self.eta_max2 * n2 * n2
    }

    /// Optimal blade speed ratio `BSR_opt(Ñ₂)` (dimensionless).
    #[must_use]
    pub fn bsr_opt(&self, n2: f64) -> f64 {
        self.bsr_opt0 + self.bsr_opt1 * n2 + self.bsr_opt2 * n2 * n2
    }

    /// Efficiency (dimensionless) at efficiency speed parameter `n2` and blade speed ratio
    /// `bsr` (dimensionless).
    #[must_use]
    pub fn eta(&self, n2: f64, bsr: f64) -> f64 {
        let bsr_opt = self.bsr_opt(n2);
        self.eta_max(n2) * self.g(bsr / bsr_opt)
    }
}

/// Turbine efficiency form (design document section 12).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TurbineEfficiency {
    /// LiU Diesel 2 / Wahlström quadratic in BSR.
    Quadratic(QuadraticEfficiency),
    /// Cubic through zero (section 6.3).
    ZeroEndCubic(CubicEfficiency),
}

/// Wahlström's VGT effective-area function of the actuator position (design document section
/// 6.1):
///
/// ```text
/// f_vgt(ũ) = c_f2 + c_f1 · sqrt(max(0, 1 − ((ũ − c_vgt2)/c_vgt1)²))
/// ```
///
/// Its value is continuous; its slope jumps where the root argument reaches zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VgtArea {
    /// Peak height above the closed value `c_f2` (dimensionless); non-negative.
    pub c_f1: f64,
    /// Value at and beyond the ends of the ellipse (dimensionless); negative only when the
    /// ellipse spans the whole actuator range `[0, 1]` with `f > 0` there, as in
    /// Wahlström's fit (`c_f2 = −0.776`).
    pub c_f2: f64,
    /// Half-width of the open region in actuator position (dimensionless); positive.
    pub c_vgt1: f64,
    /// Actuator position at maximum area (dimensionless).
    pub c_vgt2: f64,
    /// Efficiency loss of the closed vanes (dimensionless, in [0, 1)): the turbine
    /// efficiency is multiplied by `1 − k (1 − ũ)²`, full at open vanes (`ũ = 1`); 0 by
    /// default (design document section 6.3: the efficiency peak depends on the vane
    /// position [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45]).
    pub eta_loss_closed: f64,
}

impl VgtArea {
    /// Validates the coefficients.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for a non-finite coefficient, a non-positive
    /// `c_vgt1`, a negative `c_f1`, or a negative `c_f2` with `f ≤ 0` at an end of the
    /// actuator range `[0, 1]` (where `f` is concave on the ellipse, so positive ends
    /// make it positive over the range).
    pub fn new(c_f1: f64, c_f2: f64, c_vgt1: f64, c_vgt2: f64) -> Result<Self, TurboError> {
        let v = Self {
            c_f1,
            c_f2,
            c_vgt1,
            c_vgt2,
            eta_loss_closed: 0.0,
        };
        if !(c_vgt1.is_finite() && c_vgt1 > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "c_vgt1",
                value: c_vgt1,
            });
        }
        if !(c_f1.is_finite() && c_f1 >= 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "c_f1",
                value: c_f1,
            });
        }
        if !c_f2.is_finite() {
            return Err(TurboError::InvalidParameter {
                name: "c_f2",
                value: c_f2,
            });
        }
        if !c_vgt2.is_finite() {
            return Err(TurboError::InvalidParameter {
                name: "c_vgt2",
                value: c_vgt2,
            });
        }
        if c_f2 < 0.0 && !(v.f(0.0) > 0.0 && v.f(1.0) > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "c_f2",
                value: c_f2,
            });
        }
        Ok(v)
    }

    /// Effective-area factor at actuator position `u_vgt` (dimensionless, 0..1 after the
    /// first-order actuator lag the plant models separately).
    #[must_use]
    pub fn f(&self, u_vgt: f64) -> f64 {
        let d = (u_vgt - self.c_vgt2) / self.c_vgt1;
        self.c_f2 + self.c_f1 * sqrt((1.0 - d * d).max(0.0))
    }

    /// The area function with closed-vane efficiency loss `k`.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for `k` outside [0, 1).
    pub fn with_eta_loss(self, k: f64) -> Result<Self, TurboError> {
        if !(k.is_finite() && (0.0..1.0).contains(&k)) {
            return Err(TurboError::InvalidParameter {
                name: "eta_loss_closed",
                value: k,
            });
        }
        Ok(Self {
            eta_loss_closed: k,
            ..self
        })
    }

    /// Efficiency factor at actuator position `u_vgt`: `1 − k (1 − ũ)²` with `ũ` clamped
    /// to [0, 1].
    #[must_use]
    pub fn eta_factor(&self, u_vgt: f64) -> f64 {
        let c = 1.0 - u_vgt.clamp(0.0, 1.0);
        1.0 - self.eta_loss_closed * c * c
    }
}

/// Wastegate: a compressible restriction between the turbine inlet and outlet volumes
/// (design document section 6.5), `Orifice::new(A_wg,max · ũ_wg, C_d)` with
/// `restriction_stream`, skipped when `ũ_wg = 0`. LiU Diesel 2 uses
/// `A_wg,max = 9.4248·10⁻⁴ m²`, `C_d = 1`, but with the Ohata flow function instead of the
/// isentropic function `esim-flow` uses, so wastegate flows differ from LiU's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wastegate {
    /// Maximum wastegate area `A_wg,max` (m^2); positive.
    pub a_wg_max_m2: f64,
    /// Discharge coefficient `C_d` (dimensionless), in (0, 1].
    pub cd: f64,
}

impl Wastegate {
    /// Validates the parameters.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for a non-positive area or a `C_d` outside (0, 1].
    pub fn new(a_wg_max_m2: f64, cd: f64) -> Result<Self, TurboError> {
        if !(a_wg_max_m2.is_finite() && a_wg_max_m2 > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "a_wg_max_m2",
                value: a_wg_max_m2,
            });
        }
        if !(cd.is_finite() && cd > 0.0 && cd <= 1.0) {
            return Err(TurboError::InvalidParameter {
                name: "cd",
                value: cd,
            });
        }
        Ok(Self { a_wg_max_m2, cd })
    }

    /// Wastegate stream from the turbine inlet volume toward the outlet volume at actuator
    /// position `u_wg` (dimensionless, 0..1); `None` when `u_wg = 0` (the wastegate is
    /// closed and the orifice is skipped, since `Orifice::new` rejects zero area).
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for `u_wg` outside [0, 1] or non-finite.
    pub fn stream(
        &self,
        u_wg: f64,
        inlet: &GasPoint,
        outlet: &GasPoint,
    ) -> Result<Option<Stream>, TurboError> {
        validate_turbo_point("inlet", inlet)?;
        validate_turbo_point("outlet", outlet)?;
        if !(u_wg.is_finite() && (0.0..=1.0).contains(&u_wg)) {
            return Err(TurboError::InvalidParameter {
                name: "u_wg",
                value: u_wg,
            });
        }
        if u_wg == 0.0 {
            return Ok(None);
        }
        // Wastegate::new already guarantees a positive finite area and a valid Cd, so this
        // cannot fail for u_wg in (0, 1]; the mapping keeps the public API panic-free.
        let orifice = Orifice::new(self.a_wg_max_m2 * u_wg, self.cd).map_err(|e| {
            let value = match e {
                esim_flow::FlowError::InvalidArea(v)
                | esim_flow::FlowError::InvalidDischargeCoefficient(v)
                | esim_flow::FlowError::InvalidPiLin(v)
                | esim_flow::FlowError::InvalidLinearPressurePa(v) => v,
            };
            TurboError::InvalidParameter {
                name: "wastegate_area",
                value,
            }
        })?;
        Ok(Some(crate::volume::restriction_stream(
            &orifice, inlet, outlet,
        )))
    }
}

/// Turbine characteristic: the nozzle-type parametric model or a table map (design document
/// sections 6.1 and 6.6).
#[derive(Clone, Debug, PartialEq)]
pub enum TurbineMap {
    /// Nozzle-type flow with speed-dependent coefficients.
    Nozzle(NozzleTurbine),
    /// Grid `(Ω_t,i, π_t,j)` with `Ψ_ij`, `η_ij`.
    Table(TableTurbine),
}

/// The turbine component (design document section 12).
#[derive(Clone, Debug, PartialEq)]
pub struct Turbine {
    /// Flow characteristic.
    pub map: TurbineMap,
    /// Efficiency form; used with [`TurbineMap::Nozzle`], ignored for a table map, which
    /// carries its own efficiency grid.
    pub efficiency: TurbineEfficiency,
    /// VGT effective-area factor; `None` for fixed geometry (`f_vgt = 1`).
    pub vgt: Option<VgtArea>,
    /// Specific gas constant of the map gas (J/(kg K)); `None` disables the gas correction
    /// (`ρR = 1`).
    pub r_map_j_per_kg_k: Option<f64>,
    /// Blade tip radius (m); positive. LiU: 0.0435.
    pub r_t_m: f64,
    /// Scaling factors of the map to another engine.
    pub scale: TurbineScale,
    /// How isentropic enthalpy differences are computed.
    pub isentropic: IsentropicModel,
}

/// Everything one evaluation of a turbine returns (design document section 12).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurbineOutput {
    /// Stream from inlet side to outlet side; a negative (reverse) flow carries the outlet
    /// point's enthalpy and burned fraction.
    pub stream: Stream,
    /// Shaft power delivered (W); zero for reverse flow.
    pub power_w: f64,
    /// Torque on the shaft (N m), positive driving.
    pub torque_n_m: f64,
    /// Isentropic efficiency (dimensionless); zero for reverse flow.
    pub eta: f64,
    /// Blade speed ratio (dimensionless); zero at standstill and for reverse flow.
    pub bsr: f64,
    /// Steady-flow outlet temperature (K); for reverse flow the temperature of the gas the
    /// stream carries.
    pub t_out_k: f64,
}

impl TurbineOutput {
    /// Adds the stream and the shaft power to the rates of the two volumes: the stream
    /// leaves the inlet volume and enters the outlet volume, and the shaft power leaves the
    /// outlet volume (`rate_outlet.add_heat(−P_t)`). In steady forward flow the outlet
    /// receives `W h3 − P_t = W h4`.
    pub fn apply(&self, inlet: &mut VolumeRate, outlet: &mut VolumeRate) {
        inlet.add_outflow(&self.stream);
        outlet.add_inflow(&self.stream);
        outlet.add_heat(-self.power_w);
    }
}

impl Turbine {
    /// Evaluates the turbine between `inlet` (3) and `outlet` (4) at shaft speed
    /// `omega_rad_per_s` (rad/s) and VGT position `u_vgt` (dimensionless, ignored without a
    /// VGT).
    ///
    /// Forward flow (`p4 < p3`) follows section 6.1 to 6.4. A reverse pressure difference
    /// (`p4 > p3`) runs the same law with the roles of the two sides swapped (inlet state
    /// taken from the outlet volume), negative flow, and no shaft work; that region exists
    /// only in transients and no data back it. The speed functions are evaluated at
    /// `max(ω, 0)`.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidState`] for a non-positive or non-finite pressure, temperature or
    /// burned fraction at either point, or a non-finite speed or VGT position;
    /// [`TurboError::InvalidParameter`] for a non-positive blade radius or scale factor;
    /// [`TurboError::Thermo`] when an isentropic state or temperature inversion fails.
    pub fn evaluate(
        &self,
        gas: &WorkingGas,
        inlet: &GasPoint,
        outlet: &GasPoint,
        omega_rad_per_s: f64,
        u_vgt: f64,
    ) -> Result<TurbineOutput, TurboError> {
        validate_turbo_point("inlet", inlet)?;
        validate_turbo_point("outlet", outlet)?;
        if !omega_rad_per_s.is_finite() {
            return Err(TurboError::InvalidState {
                name: "omega_rad_per_s",
                value: omega_rad_per_s,
            });
        }
        if !(self.r_t_m.is_finite() && self.r_t_m > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "r_t_m",
                value: self.r_t_m,
            });
        }
        if let Some(r_map) = self.r_map_j_per_kg_k
            && !(r_map.is_finite() && r_map > 0.0)
        {
            return Err(TurboError::InvalidParameter {
                name: "r_map_j_per_kg_k",
                value: r_map,
            });
        }
        if !u_vgt.is_finite() {
            return Err(TurboError::InvalidState {
                name: "u_vgt",
                value: u_vgt,
            });
        }
        self.scale.validate()?;

        let omega_safe = omega_rad_per_s.max(0.0);
        let (f_vgt, s_eta_t) = match &self.vgt {
            Some(v) => (v.f(u_vgt), self.scale.s_eta_t * v.eta_factor(u_vgt)),
            None => (1.0, self.scale.s_eta_t),
        };

        // Forward flow: p4 < p3. Reverse: p4 > p3, upstream state taken from the outlet.
        let (upstream, downstream, reverse) = if outlet.p_pa <= inlet.p_pa {
            (inlet, outlet, false)
        } else {
            (outlet, inlet, true)
        };
        let rho_r = match self.r_map_j_per_kg_k {
            None => 1.0,
            Some(r_map) => upstream.r_j_per_kg_k / r_map,
        };
        let t_up = upstream.t_k;
        let p_up = upstream.p_pa;
        let pi_t = downstream.p_pa / p_up;
        let sqrt_t_rho = sqrt(t_up * rho_r);
        let omega_t = omega_safe / sqrt_t_rho;
        // The base map's speed argument: Ω_t / s_N,t (design document section 10, S1).
        let omega_t_b = if self.scale.s_n_t == 1.0 {
            omega_t
        } else {
            omega_t / self.scale.s_n_t
        };
        let n_tilde = omega_t_b / OMEGA_FLOW_RAD_PER_S_K05;
        let n2 = omega_t_b / OMEGA_ETA_RAD_PER_S_K05;

        // The map's pressure-ratio argument: the scale transforms (1/π_t − 1) by s_Π,t
        // (design document section 10); with all factors 1 the base model is called at the
        // actual ratio directly. Both map kinds take the same mapped argument.
        let pi_b = if self.scale.is_unity() {
            pi_t
        } else {
            self.scale.unscale_pi_t(pi_t)
        };

        // Flow parameter, and the table's own efficiency when the map is a table.
        let (psi, eta_table) = match &self.map {
            TurbineMap::Nozzle(nt) => {
                let psi =
                    self.scale.s_w_t * nt.psi0(n_tilde) * f_vgt * nt.flow_factor(pi_b, n_tilde);
                (psi, None)
            }
            TurbineMap::Table(tt) => {
                let (psi_t, eta_t) = tt.psi_eta(omega_t_b, pi_b);
                (self.scale.s_w_t * psi_t, Some(eta_t))
            }
        };

        let w = psi * p_up / sqrt_t_rho;
        let w = if reverse { -w } else { w };

        // Isentropic expansion, efficiency (section 6.3), power, torque and outlet state
        // (section 6.4). Reverse flow carries no shaft work and skips isentropic expansion
        // so reverse pressure drops cannot fail enthalpy inversion below T_MIN_K.
        let (bsr, eta, power_w, torque_n_m, t_out_k) = if reverse {
            (0.0, 0.0, 0.0, 0.0, outlet.t_k)
        } else {
            let dh_is = match &self.isentropic {
                IsentropicModel::ConstantProperties {
                    cp_j_per_kg_k,
                    gamma,
                } => {
                    let k = (gamma - 1.0) / gamma;
                    cp_j_per_kg_k * t_up * (1.0 - pow(pi_t, k))
                }
                IsentropicModel::VariableProperties => {
                    let mixture = gas.mixture(upstream.f)?;
                    let t4s = mixture.temperature_after_isentropic(t_up, pi_t)?;
                    gas.h_j_per_kg(t_up, upstream.f) - gas.h_j_per_kg(t4s, upstream.f)
                }
            };
            if dh_is <= 0.0 {
                (0.0, 0.0, 0.0, 0.0, upstream.t_k)
            } else {
                let c_s = sqrt(2.0 * dh_is);
                let bsr = self.r_t_m * omega_safe / c_s;
                let eta = match eta_table {
                    Some(eta_t) => eta_t * s_eta_t,
                    None => {
                        let eta_form = match &self.efficiency {
                            TurbineEfficiency::Quadratic(q) => q.eta(n2, bsr),
                            TurbineEfficiency::ZeroEndCubic(z) => z.eta(n2, bsr),
                        };
                        eta_form * s_eta_t
                    }
                };
                let power_w = w * eta * dh_is;
                let torque_n_m = match (&self.map, &self.efficiency) {
                    (TurbineMap::Nozzle(_), TurbineEfficiency::Quadratic(q)) => {
                        power_w / omega_safe.max(q.omega_floor_rad_per_s)
                    }
                    (TurbineMap::Nozzle(_), TurbineEfficiency::ZeroEndCubic(z)) => {
                        // Finite at ω = 0: Tq_t = W s_η,t η_max Δh_is (g(r)/r) r_t/(BSR_opt c_s),
                        // the efficiency scale (with the vane factor) entering as it enters the
                        // power.
                        let bsr_opt = z.bsr_opt(n2);
                        let r = bsr / bsr_opt;
                        w * z.eta_max(n2) * s_eta_t * dh_is * z.g_over_r(r) * self.r_t_m
                            / (bsr_opt * c_s)
                    }
                    (TurbineMap::Table(_), _) => {
                        // A table map has no efficiency form fitted at standstill; the torque is
                        // zero there and P_t/ω otherwise.
                        if omega_safe > 0.0 {
                            power_w / omega_safe
                        } else {
                            0.0
                        }
                    }
                };
                // Outlet temperature: with constant properties the enthalpy relation h4 = h3 −
                // η Δh_is reads T4 = T3 − η Δh_is / cp directly (reproduces LiU's T_t); with
                // variable properties it inverts the real-gas enthalpy.
                let t_out_k = match &self.isentropic {
                    IsentropicModel::ConstantProperties { cp_j_per_kg_k, .. } => {
                        t_up - eta * dh_is / cp_j_per_kg_k
                    }
                    IsentropicModel::VariableProperties => {
                        let h4 = upstream.h_j_per_kg - eta * dh_is;
                        gas.temperature_from_h(h4, upstream.f, t_up)?
                    }
                };
                (bsr, eta, power_w, torque_n_m, t_out_k)
            }
        };

        let stream = if w >= 0.0 {
            Stream::from_point(w, inlet)
        } else {
            Stream::from_point(w, outlet)
        };

        Ok(TurbineOutput {
            stream,
            power_w,
            torque_n_m,
            eta,
            bsr,
            t_out_k,
        })
    }
}

/// Raw grid data of a turbine table map, plain data built offline and recorded as a
/// calibration procedure (design document section 6.6).
#[derive(Clone, Debug, PartialEq)]
pub struct TableTurbineData {
    /// Reduced speeds `Ω_t,i = ω / sqrt(T3 ρR)` (rad/(s K^0.5)), strictly increasing.
    pub omega_t_lines: Vec<f64>,
    /// Expansion-ratio nodes `π_t,j = p4/p3` (dimensionless), strictly increasing in (0, 1).
    pub pi_t: Vec<f64>,
    /// Reduced flow `Ψ_ij` (kg K^0.5/(s Pa)), indexed `[speed_line][pi_t node]`.
    pub psi: Vec<Vec<f64>>,
    /// Efficiency `η_ij` (dimensionless), indexed `[speed_line][pi_t node]`.
    pub eta: Vec<Vec<f64>>,
}

/// Turbine table map: grid `(Ω_t,i, π_t,j)` with `Ψ_ij`, `η_ij`, interpolated as in section
/// 5 with `π_t` in place of `β` (design document section 6.6).
///
/// Outside the measured `π_t` range the flow continues with the law of section 6.1 fitted to
/// the two outermost points of the speed line; the fit fixes `k2 = 1/2` (Wahlström's value)
/// and solves `k1` by bisection — a documented choice, the design document leaves the fit
/// underdetermined. Efficiency outside the measured range continues at the edge value: the
/// `(Ω_t, π_t)` grid carries no blade-speed-ratio data to fit Form Z per speed line. Reduced
/// speed outside the line range is clamped to the nearest line, and a VGT is not supported
/// with the table map (the parametric model's [`VgtArea`] covers the VGT engines).
#[derive(Clone, Debug, PartialEq)]
pub struct TableTurbine {
    omega_t_lines: Vec<f64>,
    pi_t: Vec<f64>,
    psi: Vec<Vec<f64>>,
    eta: Vec<Vec<f64>>,
    // Fritsch-Carlson slopes in pi_t, [speed_line][pi_t node].
    slope_psi: Vec<Vec<f64>>,
    slope_eta: Vec<Vec<f64>>,
}

/// Which stored quantity a [`TableTurbine::interp`] call interpolates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TQty {
    Psi,
    Eta,
}

impl TableTurbine {
    /// Validates `data` and precomputes the `π_t`-direction Fritsch-Carlson slopes.
    ///
    /// # Errors
    /// [`TurboError::InvalidParameter`] for a non-finite value, fewer than two speed lines or
    /// `π_t` nodes, a non-monotone grid, a grid of inconsistent shape, a non-positive `Ψ` or
    /// a `π_t` node outside (0, 1).
    pub fn new(data: &TableTurbineData) -> Result<Self, TurboError> {
        let lines = &data.omega_t_lines;
        let pi = &data.pi_t;
        if lines.len() < 2 || pi.len() < 2 {
            return Err(TurboError::InvalidParameter {
                name: "grid_size",
                value: lines.len() as f64,
            });
        }
        for w in lines.windows(2) {
            if !(w[0].is_finite() && w[1].is_finite() && w[1] > w[0]) {
                return Err(TurboError::InvalidParameter {
                    name: "omega_t_lines",
                    value: w[0],
                });
            }
        }
        for w in pi.windows(2) {
            if !(w[0] > 0.0 && w[1] < 1.0 && w[1] > w[0]) {
                return Err(TurboError::InvalidParameter {
                    name: "pi_t",
                    value: w[0],
                });
            }
        }
        let i = lines.len();
        let j = pi.len();
        for (name, grid) in [("psi", &data.psi), ("eta", &data.eta)] {
            if grid.len() != i {
                return Err(TurboError::InvalidParameter {
                    name: "grid_shape",
                    value: grid.len() as f64,
                });
            }
            for row in grid {
                if row.len() != j {
                    return Err(TurboError::InvalidParameter {
                        name: "grid_shape",
                        value: row.len() as f64,
                    });
                }
                if !row.iter().all(|v| v.is_finite()) {
                    return Err(TurboError::InvalidParameter {
                        name,
                        value: row[0],
                    });
                }
            }
        }
        if data.psi.iter().flatten().any(|&v| v <= 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "psi",
                value: data.psi[0][0],
            });
        }

        let mut slope_psi = vec![vec![0.0; j]; i];
        let mut slope_eta = vec![vec![0.0; j]; i];
        for row in 0..i {
            monotone_slopes(pi, &data.psi[row], &mut slope_psi[row]);
            monotone_slopes(pi, &data.eta[row], &mut slope_eta[row]);
        }
        Ok(Self {
            omega_t_lines: lines.clone(),
            pi_t: pi.clone(),
            psi: data.psi.clone(),
            eta: data.eta.clone(),
            slope_psi,
            slope_eta,
        })
    }

    /// The `π_t` cell `[b0, b1]` and node index containing `pi_t`.
    fn pi_cell(&self, pi_t: f64) -> (f64, f64, usize) {
        let last = self.pi_t.len() - 1;
        if pi_t >= self.pi_t[last] {
            (self.pi_t[last - 1], self.pi_t[last], last - 1)
        } else if pi_t <= self.pi_t[0] {
            (self.pi_t[0], self.pi_t[1], 0)
        } else {
            let mut k = 0;
            while k < last && self.pi_t[k + 1] < pi_t {
                k += 1;
            }
            (self.pi_t[k], self.pi_t[k + 1], k)
        }
    }

    /// Interpolates a per-speed-line value `val_of(row)` across speed lines at reduced
    /// speed `omega_t`, clamped to `[omega_t_lines[0], omega_t_lines[last]]`.
    fn interp_speed(&self, omega_t: f64, val_of: impl Fn(usize) -> f64) -> f64 {
        let i = self.omega_t_lines.len() - 1;
        let omega_c = omega_t.clamp(self.omega_t_lines[0], self.omega_t_lines[i]);
        let (j, a, n_lines) = speed_line_window(&self.omega_t_lines, omega_c);

        let mut v = [0.0f64; 4];
        for (k, slot) in v.iter_mut().enumerate().take(n_lines) {
            *slot = val_of(a + k);
        }
        let xs = &self.omega_t_lines[a..a + n_lines];
        let jl = j - a;
        let (mj, mj1) = window_hermite_slopes(xs, &v, n_lines, jl);
        hermite_eval(xs[jl], xs[jl + 1], v[jl], v[jl + 1], mj, mj1, omega_c)
    }

    /// Interpolated `Ψ` or `η` at reduced speed `omega_t` (rad/(s K^0.5)) and expansion
    /// ratio `pi_t` (dimensionless).
    fn interp(&self, omega_t: f64, pi_t: f64, qty: TQty) -> f64 {
        let (b0, b1, cell) = self.pi_cell(pi_t);
        self.interp_speed(omega_t, |row| {
            let (y0, y1, m0, m1) = match qty {
                TQty::Psi => (
                    self.psi[row][cell],
                    self.psi[row][cell + 1],
                    self.slope_psi[row][cell],
                    self.slope_psi[row][cell + 1],
                ),
                TQty::Eta => (
                    self.eta[row][cell],
                    self.eta[row][cell + 1],
                    self.slope_eta[row][cell],
                    self.slope_eta[row][cell + 1],
                ),
            };
            hermite_eval(b0, b1, y0, y1, m0, m1, pi_t)
        })
    }

    /// `Ψ` and `η` of the table at reduced speed `omega_t` (rad/(s K^0.5)) and expansion
    /// ratio `pi_t` (dimensionless).
    #[must_use]
    pub fn psi_eta(&self, omega_t: f64, pi_t: f64) -> (f64, f64) {
        let last = self.pi_t.len() - 1;
        if pi_t < self.pi_t[0] || pi_t > self.pi_t[last] {
            // Outside the measured π_t range: apply the section 6.1 law per speed line
            // and interpolate across speed lines with the same clamped Hermite window,
            // keeping Ψ and η continuous across both π_t edges and speed lines.
            let psi = self.interp_speed(omega_t, |row| self.fitted_psi(row, pi_t));
            let eta = if pi_t <= self.pi_t[0] {
                self.interp_speed(omega_t, |row| self.eta[row][0])
            } else {
                self.interp_speed(omega_t, |row| self.eta[row][last])
            };
            return (psi, eta);
        }
        (
            self.interp(omega_t, pi_t, TQty::Psi),
            self.interp(omega_t, pi_t, TQty::Eta),
        )
    }

    /// The law of section 6.1 with `k2 = 1/2` fitted to the two outermost `π_t` points of
    /// speed line `row`: `Ψ = Ψ0 sqrt(1 − π_t^k1)` with `k1` from the ratio of the outer
    /// points by bisection and `Ψ0` from the first point.
    fn fitted_psi(&self, row: usize, pi_t: f64) -> f64 {
        let last = self.pi_t.len() - 1;
        let p0 = self.pi_t[0];
        let pl = self.pi_t[last];
        let y0 = self.psi[row][0];
        let yl = self.psi[row][last];
        let target = (y0 / yl) * (y0 / yl);
        // g(k) = (1 − p0^k)/(1 − pl^k) decreases from ln p0 / ln pl (k → 0) to 1 (k → ∞);
        // solve g(k1) = target by bisection on (0, 64].
        let mut lo = 0.0f64;
        let mut hi = 64.0f64;
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            let g = (1.0 - pow(p0, mid)) / (1.0 - pow(pl, mid));
            if g > target {
                lo = mid;
            } else {
                hi = mid;
            }
            if hi - lo < 1.0e-12 {
                break;
            }
        }
        let k1 = 0.5 * (lo + hi);
        let psi0 = y0 / sqrt(1.0 - pow(p0, k1));
        psi0 * sqrt((1.0 - pow(pi_t, k1)).max(0.0))
    }
}
