//! Flow through restrictions: compressible orifices and liquid restrictions.
//!
//! # Compressible flow through a restriction
//!
//! Steady isentropic flow of an ideal gas through an orifice, throttle or valve is
//! described by the classical nozzle relations. With upstream state `(p, T)`, specific
//! gas constant `R`, isentropic exponent `gamma`, discharge coefficient `Cd` and area
//! `A`, and pressure ratio `pi = p_down / p_up` in `[0, 1]`, the mass flow is
//!
//! `mdot = Cd * A * p_up / sqrt(R * T_up) * Psi(pi, gamma)`
//!
//! where `Psi` is the isentropic flow function (Heywood, *Internal Combustion Engine
//! Fundamentals*, appendix C; Eriksson & Nielsen, *Modeling and Control of Engines and
//! Drivelines*, ch. 7):
//!
//! ```text
//! Psi(pi, gamma) =
//!     sqrt(gamma) * (2 / (gamma + 1))^((gamma + 1) / (2 * (gamma - 1)))
//!         if pi <= pi_crit                       (choked)
//!     sqrt(2 * gamma / (gamma - 1)
//!          * (pi^(2 / gamma) - pi^((gamma + 1) / gamma)))
//!         otherwise                              (subsonic)
//! ```
//!
//! with critical pressure ratio `pi_crit = (2 / (gamma + 1))^(gamma / (gamma - 1))`.
//!
//! # Regularization at zero pressure difference
//!
//! `Psi` has infinite slope at `pi = 1`, and the incompressible orifice law
//! `mdot = Cd * A * sign(dp) * sqrt(2 * rho * |dp|)` has infinite slope at `dp = 0`;
//! both are awkward for time-domain solvers. [`Orifice::regularized_flow_function`] and
//! [`LiquidRestriction::mass_flow_kg_per_s`] replace the law near zero pressure
//! difference by an odd cubic that matches value and slope at a small threshold, so the
//! model stays continuous and continuously differentiable while acquiring a finite,
//! non-zero slope exactly at zero pressure difference.
//!
//! All transcendental functions go through `libm` so results are bit-identical across
//! platforms; `f64::sqrt` is IEEE-correctly-rounded and needs no such treatment.

use core::fmt;
use libm::{pow, sqrt};

/// Thermodynamic state of the gas on one side of a restriction.
///
/// SI units throughout; `gamma` (the isentropic exponent, ratio of specific heats) is
/// dimensionless and typically 1.3 to 1.4 for combustion gases.
#[derive(Clone, Copy, Debug)]
pub struct GasState {
    /// Absolute static pressure (Pa).
    pub p_pa: f64,
    /// Absolute static temperature (K).
    pub t_k: f64,
    /// Specific gas constant (J/(kg K)).
    pub r_j_per_kg_k: f64,
    /// Isentropic exponent (dimensionless).
    pub gamma: f64,
}

/// Critical pressure ratio `pi_crit = (2 / (gamma + 1))^(gamma / (gamma - 1))`.
///
/// Flow through a restriction chokes once the downstream/upstream pressure ratio drops
/// to `pi_crit`. Reference: Heywood, *Internal Combustion Engine Fundamentals*,
/// appendix C; for gamma = 1.4 the tabulated value is 0.5283.
///
/// # Domain
///
/// `gamma > 1` (checked with `debug_assert!`).
pub fn critical_pressure_ratio(gamma: f64) -> f64 {
    debug_assert!(gamma > 1.0, "gamma must exceed 1");
    pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0))
}

/// Strict upper bound on [`critical_pressure_ratio`] over all `gamma > 1`:
/// `lim_{gamma -> 1+} (2 / (gamma + 1))^(gamma / (gamma - 1)) = exp(-1/2) ≈ 0.60653066`,
/// strictly decreasing in `gamma`. Any `pi > PI_CRIT_UPPER` is guaranteed subsonic.
const PI_CRIT_UPPER: f64 = 0.6066;

/// Isentropic flow function `Psi(pi, gamma)` for pressure ratio `pi` in `[0, 1]`.
///
/// Choked branch (`pi <= pi_crit`), where `Psi` is constant:
///
/// `Psi = sqrt(gamma) * (2 / (gamma + 1))^((gamma + 1) / (2 * (gamma - 1)))`
///
/// Subsonic branch:
///
/// `Psi = sqrt(2 * gamma / (gamma - 1) * (pi^(2 / gamma) - pi^((gamma + 1) / gamma)))`
///
/// `Psi` is continuous at `pi_crit` and its subsonic-side slope vanishes there. For
/// gamma = 1.4 the choked value is the tabulated 0.6847 (isentropic nozzle tables;
/// Heywood, *Internal Combustion Engine Fundamentals*, appendix C).
///
/// # Domain
///
/// `pi` in `[0, 1]`, `gamma > 1` (checked with `debug_assert!`).
pub fn flow_function(pi: f64, gamma: f64) -> f64 {
    debug_assert!((0.0..=1.0).contains(&pi), "pi must lie in [0, 1]");
    debug_assert!(gamma > 1.0, "gamma must exceed 1");
    if pi <= PI_CRIT_UPPER && pi <= critical_pressure_ratio(gamma) {
        sqrt(gamma) * pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)))
    } else {
        // Rounding can make the difference marginally negative as pi approaches 1.
        let u = (pow(pi, 2.0 / gamma) - pow(pi, (gamma + 1.0) / gamma)).max(0.0);
        sqrt(2.0 * gamma / (gamma - 1.0) * u)
    }
}

/// Derivative `dPsi/dpi` of [`flow_function`] with respect to the pressure ratio.
///
/// Zero on the choked branch (`pi <= pi_crit`). On the subsonic branch, with
/// `u = pi^(2 / gamma) - pi^((gamma + 1) / gamma)`:
///
/// `dPsi/dpi = sqrt(2 * gamma / (gamma - 1))
///            * ((2 / gamma) * pi^(2 / gamma - 1) - ((gamma + 1) / gamma) * pi^((gamma + 1) / gamma - 1))
///            / (2 * sqrt(u))`
///
/// which vanishes at `pi = pi_crit` and diverges to `-inf` as `pi -> 1`; the
/// singularity is removed by [`Orifice::regularized_flow_function`].
///
/// # Domain
///
/// `pi` in `[0, 1]`, `gamma > 1` (checked with `debug_assert!`).
pub fn flow_function_derivative(pi: f64, gamma: f64) -> f64 {
    debug_assert!((0.0..=1.0).contains(&pi), "pi must lie in [0, 1]");
    debug_assert!(gamma > 1.0, "gamma must exceed 1");
    if pi <= PI_CRIT_UPPER && pi <= critical_pressure_ratio(gamma) {
        return 0.0;
    }
    let e_lo = 2.0 / gamma;
    let e_hi = (gamma + 1.0) / gamma;
    let u = (pow(pi, e_lo) - pow(pi, e_hi)).max(0.0);
    let du = e_lo * pow(pi, e_lo - 1.0) - e_hi * pow(pi, e_hi - 1.0);
    sqrt(2.0 * gamma / (gamma - 1.0)) * du / (2.0 * sqrt(u))
}

/// The flow law of a compressible restriction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FlowLaw {
    /// The isentropic nozzle flow function [`flow_function`], the default.
    #[default]
    Isentropic,
    /// Ohata's approximation [`ohata_flow_function`], the flow function of LiU Diesel 2's
    /// throttle and wastegate, whose discharge coefficients are fitted with it.
    Ohata,
}

/// Ohata's flow function for pressure ratio `pi` in `[0, 1]`, as LiU Diesel 2 uses it
/// for throttle and wastegate [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3, p.6]:
///
/// ```text
/// Psi_O = sqrt((gamma + 1) / (2 gamma) * (1 - pi) * (pi + (gamma - 1) / (gamma + 1)))
///             for pi > pi_O = 1 / (gamma + 1)
/// Psi_O = Psi_O(pi_O)                                   otherwise (choked)
/// ```
///
/// The subsonic branch has zero slope at `pi_O`, so `Psi_O` is continuously
/// differentiable there; LiU blends the branches with a logistic weight of slope 80
/// instead, which differs from this switch by less than 1e-4 in `Psi_O`. Near
/// `pi = 1`, `Psi_O ≈ sqrt(1 - pi)`, a factor `1/sqrt(2)` below the isentropic
/// [`flow_function`]; choked, it is 0.540 against 0.685 at `gamma = 1.4`. A discharge
/// coefficient fitted with one law therefore does not carry over to the other.
///
/// # Domain
///
/// `pi` in `[0, 1]`, `gamma > 1` (checked with `debug_assert!`).
pub fn ohata_flow_function(pi: f64, gamma: f64) -> f64 {
    debug_assert!((0.0..=1.0).contains(&pi), "pi must lie in [0, 1]");
    debug_assert!(gamma > 1.0, "gamma must exceed 1");
    let pi = pi.max(1.0 / (gamma + 1.0));
    sqrt(
        ((gamma + 1.0) / (2.0 * gamma) * (1.0 - pi) * (pi + (gamma - 1.0) / (gamma + 1.0)))
            .max(0.0),
    )
}

/// Derivative `dPsi_O/dpi` of [`ohata_flow_function`]: zero on the choked branch, and
/// on the subsonic branch
/// `(gamma + 1) / (2 gamma) * (1 - 2 pi - (gamma - 1) / (gamma + 1)) / (2 Psi_O)`, which
/// diverges to `-inf` as `pi -> 1`.
///
/// # Domain
///
/// `pi` in `[0, 1]`, `gamma > 1` (checked with `debug_assert!`).
pub fn ohata_flow_function_derivative(pi: f64, gamma: f64) -> f64 {
    debug_assert!((0.0..=1.0).contains(&pi), "pi must lie in [0, 1]");
    debug_assert!(gamma > 1.0, "gamma must exceed 1");
    if pi <= 1.0 / (gamma + 1.0) {
        return 0.0;
    }
    let c = (gamma + 1.0) / (2.0 * gamma);
    c * (1.0 - 2.0 * pi - (gamma - 1.0) / (gamma + 1.0)) / (2.0 * ohata_flow_function(pi, gamma))
}

/// Errors returned by restriction constructors when an input lies outside its valid
/// range. Each variant carries the rejected value; the [`fmt::Display`] message names
/// the offending field.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlowError {
    /// Area must be positive and finite (m^2).
    InvalidArea(f64),
    /// Discharge coefficient must lie in `(0, 1]` (dimensionless).
    InvalidDischargeCoefficient(f64),
    /// Pressure-ratio linearization threshold `pi_lin` must lie in `[0.9, 1)`.
    InvalidPiLin(f64),
    /// Pressure-difference linearization threshold `dp_lin_pa` must be positive and
    /// finite (Pa).
    InvalidLinearPressurePa(f64),
}

impl fmt::Display for FlowError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidArea(v) => write!(f, "area_m2 must be positive and finite, got {v}"),
            Self::InvalidDischargeCoefficient(v) => {
                write!(f, "discharge_coefficient must lie in (0, 1], got {v}")
            }
            Self::InvalidPiLin(v) => write!(f, "pi_lin must lie in [0.9, 1), got {v}"),
            Self::InvalidLinearPressurePa(v) => {
                write!(f, "dp_lin_pa must be positive and finite, got {v}")
            }
        }
    }
}

impl std::error::Error for FlowError {}

/// Compressible-flow restriction (orifice, throttle, valve) with a flow function
/// regularized near zero pressure difference.
///
/// The effective flow area is `Cd * A`; `pi_lin` is the pressure ratio below which the
/// exact flow function of the [`FlowLaw`] is used and above which the regularizing
/// cubic takes over.
#[derive(Clone, Copy, Debug)]
pub struct Orifice {
    area_m2: f64,
    discharge_coefficient: f64,
    pi_lin: f64,
    law: FlowLaw,
}

impl Orifice {
    /// Creates an orifice of given area and discharge coefficient, with the default
    /// linearization threshold `pi_lin = 0.99`.
    ///
    /// # Errors
    ///
    /// [`FlowError::InvalidArea`] if `area_m2` is not positive and finite;
    /// [`FlowError::InvalidDischargeCoefficient`] if `discharge_coefficient` is not in
    /// `(0, 1]`.
    pub fn new(area_m2: f64, discharge_coefficient: f64) -> Result<Self, FlowError> {
        if !(area_m2.is_finite() && area_m2 > 0.0) {
            return Err(FlowError::InvalidArea(area_m2));
        }
        if !(discharge_coefficient.is_finite()
            && discharge_coefficient > 0.0
            && discharge_coefficient <= 1.0)
        {
            return Err(FlowError::InvalidDischargeCoefficient(
                discharge_coefficient,
            ));
        }
        Ok(Self {
            area_m2,
            discharge_coefficient,
            pi_lin: 0.99,
            law: FlowLaw::Isentropic,
        })
    }

    /// Sets the flow law, replacing the default [`FlowLaw::Isentropic`].
    #[must_use]
    pub fn with_flow_law(mut self, law: FlowLaw) -> Self {
        self.law = law;
        self
    }

    /// Sets the pressure-ratio linearization threshold, replacing the default 0.99.
    ///
    /// # Errors
    ///
    /// [`FlowError::InvalidPiLin`] if `pi_lin` is not in `[0.9, 1)`.
    pub fn with_pi_lin(mut self, pi_lin: f64) -> Result<Self, FlowError> {
        if !(0.9..1.0).contains(&pi_lin) {
            return Err(FlowError::InvalidPiLin(pi_lin));
        }
        self.pi_lin = pi_lin;
        Ok(self)
    }

    /// Regularized flow function of the orifice's [`FlowLaw`] for pressure ratio `pi`
    /// in `[0, 1]`.
    ///
    /// For `pi <= pi_lin` this is the exact flow function `Psi` ([`flow_function`] or
    /// [`ohata_flow_function`]). For `pi` in `(pi_lin, 1]` it is an odd cubic in
    /// `x = 1 - pi` matching value and slope of `Psi` at `x_lin = 1 - pi_lin`:
    ///
    /// `Psi_reg = a * x + b * x^3` with
    /// `a = (3 * Psi_l - x_lin * Psi'_l) / (2 * x_lin)` and
    /// `b = (x_lin * Psi'_l - Psi_l) / (2 * x_lin^3)`,
    ///
    /// where `Psi_l = Psi(pi_lin)` and `Psi'_l = dPsi/dx` at `x_lin` (the negative of
    /// the law's derivative in `pi`). The cubic vanishes at `x = 0` (`pi = 1`) with the
    /// finite slope `a`, removing the infinite-slope singularity of the exact flow
    /// function at zero pressure difference.
    ///
    /// # Domain
    ///
    /// `pi` in `[0, 1]`, `gamma > 1` (checked with `debug_assert!`).
    pub fn regularized_flow_function(&self, pi: f64, gamma: f64) -> f64 {
        debug_assert!((0.0..=1.0).contains(&pi), "pi must lie in [0, 1]");
        debug_assert!(gamma > 1.0, "gamma must exceed 1");
        let psi = match self.law {
            FlowLaw::Isentropic => flow_function,
            FlowLaw::Ohata => ohata_flow_function,
        };
        let dpsi = match self.law {
            FlowLaw::Isentropic => flow_function_derivative,
            FlowLaw::Ohata => ohata_flow_function_derivative,
        };
        if pi <= self.pi_lin {
            return psi(pi, gamma);
        }
        let x = 1.0 - pi;
        let x_lin = 1.0 - self.pi_lin;
        let psi_lin = psi(self.pi_lin, gamma);
        let dpsi_dx_lin = -dpsi(self.pi_lin, gamma);
        let a = (3.0 * psi_lin - x_lin * dpsi_dx_lin) / (2.0 * x_lin);
        let b = (x_lin * dpsi_dx_lin - psi_lin) / (2.0 * x_lin * x_lin * x_lin);
        a * x + b * x * x * x
    }

    /// Mass flow (kg/s) through the orifice, positive from state `a` to state `b`.
    ///
    /// With the high-pressure side taken as upstream (properties `p_up`, `T_up`, `R`,
    /// `gamma` from that side) and `pi = p_down / p_up`:
    ///
    /// `mdot = Cd * A * p_up / sqrt(R * T_up) * Psi_reg(pi, gamma_up)`
    ///
    /// with sign positive when `a` is the higher-pressure side. Equal pressures give
    /// exactly zero; the regularized flow function keeps the derivative finite there.
    ///
    /// # Domain
    ///
    /// Both pressures and both temperatures strictly positive (checked with
    /// `debug_assert!`).
    pub fn mass_flow_kg_per_s(&self, a: &GasState, b: &GasState) -> f64 {
        debug_assert!(a.p_pa > 0.0 && b.p_pa > 0.0, "pressures must be positive");
        debug_assert!(a.t_k > 0.0 && b.t_k > 0.0, "temperatures must be positive");
        if a.p_pa == b.p_pa {
            return 0.0;
        }
        let (up, down) = if a.p_pa > b.p_pa { (a, b) } else { (b, a) };
        let mdot = self.discharge_coefficient * self.area_m2 * up.p_pa
            / sqrt(up.r_j_per_kg_k * up.t_k)
            * self.regularized_flow_function(down.p_pa / up.p_pa, up.gamma);
        if a.p_pa > b.p_pa { mdot } else { -mdot }
    }
}

/// Incompressible-flow restriction (orifice in a liquid line) with a cubic
/// regularization near zero pressure difference.
///
/// The effective flow area is `Cd * A`; `dp_lin_pa` is the pressure difference below
/// which the regularizing cubic replaces the square-root law.
#[derive(Clone, Copy, Debug)]
pub struct LiquidRestriction {
    area_m2: f64,
    discharge_coefficient: f64,
    dp_lin_pa: f64,
}

impl LiquidRestriction {
    /// Creates a liquid restriction of given area, discharge coefficient and
    /// linearization threshold.
    ///
    /// # Errors
    ///
    /// [`FlowError::InvalidArea`] if `area_m2` is not positive and finite;
    /// [`FlowError::InvalidDischargeCoefficient`] if `discharge_coefficient` is not in
    /// `(0, 1]`; [`FlowError::InvalidLinearPressurePa`] if `dp_lin_pa` is not positive
    /// and finite.
    pub fn new(
        area_m2: f64,
        discharge_coefficient: f64,
        dp_lin_pa: f64,
    ) -> Result<Self, FlowError> {
        if !(area_m2.is_finite() && area_m2 > 0.0) {
            return Err(FlowError::InvalidArea(area_m2));
        }
        if !(discharge_coefficient.is_finite()
            && discharge_coefficient > 0.0
            && discharge_coefficient <= 1.0)
        {
            return Err(FlowError::InvalidDischargeCoefficient(
                discharge_coefficient,
            ));
        }
        if !(dp_lin_pa.is_finite() && dp_lin_pa > 0.0) {
            return Err(FlowError::InvalidLinearPressurePa(dp_lin_pa));
        }
        Ok(Self {
            area_m2,
            discharge_coefficient,
            dp_lin_pa,
        })
    }

    /// Mass flow (kg/s) from pressure `p_a_pa` to pressure `p_b_pa` through a liquid of
    /// density `rho_kg_per_m3`, positive from `a` to `b`.
    ///
    /// With `s = Cd * A * sqrt(2 * rho)` and `dp = p_a - p_b`, `d = |dp|`:
    ///
    /// - `d >= dp_lin_pa`: the orifice equation `mdot = sign(dp) * s * sqrt(d)`;
    /// - `d < dp_lin_pa`: the odd cubic `mdot = c1 * dp + c3 * dp^3` matching value and
    ///   slope of `s * sqrt(dp)` at `dp_lin_pa`, with `f = s * sqrt(dp_lin_pa)` and
    ///   `f' = s / (2 * sqrt(dp_lin_pa))`:
    ///   `c1 = (3 * f - dp_lin_pa * f') / (2 * dp_lin_pa)`,
    ///   `c3 = (dp_lin_pa * f' - f) / (2 * dp_lin_pa^3)`.
    ///
    /// The cubic gives a finite, non-zero slope at zero pressure difference, where the
    /// square-root law has an infinite one (orifice equation: e.g. White, *Fluid
    /// Mechanics*, ch. 10; Eriksson & Nielsen, *Modeling and Control of Engines and
    /// Drivelines*, ch. 7).
    ///
    /// # Domain
    ///
    /// `rho_kg_per_m3 > 0` (checked with `debug_assert!`).
    pub fn mass_flow_kg_per_s(&self, p_a_pa: f64, p_b_pa: f64, rho_kg_per_m3: f64) -> f64 {
        debug_assert!(rho_kg_per_m3 > 0.0, "density must be positive");
        let s = self.discharge_coefficient * self.area_m2 * sqrt(2.0 * rho_kg_per_m3);
        let dp = p_a_pa - p_b_pa;
        let d = dp.abs();
        if d >= self.dp_lin_pa {
            dp.signum() * s * sqrt(d)
        } else {
            let f_lin = s * sqrt(self.dp_lin_pa);
            let u = dp / self.dp_lin_pa;
            f_lin * (1.25 * u - 0.25 * u * u * u)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(p_pa: f64, t_k: f64, r_j_per_kg_k: f64, gamma: f64) -> GasState {
        GasState {
            p_pa,
            t_k,
            r_j_per_kg_k,
            gamma,
        }
    }

    /// Isentropic nozzle tables (Heywood, *Internal Combustion Engine Fundamentals*,
    /// appendix C; the same values appear in any standard compressible-flow table)
    /// give, for gamma = 1.4: critical pressure ratio 0.5283 and choked flow function
    /// 0.6847.
    #[test]
    fn matches_isentropic_table_values() {
        assert!((critical_pressure_ratio(1.4) - 0.5283).abs() < 1e-4);
        // pi = 0.3 < pi_crit = 0.5283, so the choked branch applies.
        assert!((flow_function(0.3, 1.4) - 0.6847).abs() < 1e-4);
        // The choked value is independent of pi below the critical ratio.
        assert_eq!(flow_function(0.05, 1.4), flow_function(0.3, 1.4));
    }

    /// At the critical ratio the two branches of Psi meet (continuity), and the
    /// subsonic-side slope vanishes there: analytically, d/dpi of
    /// `pi^(2/g) - pi^((g+1)/g)` is zero at pi_crit because
    /// `pi_crit^((g-1)/g) = 2/(g+1)`. Checked by finite differences for three gamma
    /// values.
    #[test]
    fn flow_function_is_continuous_and_flat_at_critical_ratio() {
        for &gamma in &[1.30, 1.35, 1.40] {
            let rc = critical_pressure_ratio(gamma);
            // Value continuity: straddling the critical ratio.
            let h = 1e-7;
            let jump = (flow_function(rc + h, gamma) - flow_function(rc - h, gamma)).abs();
            assert!(jump < 1e-12, "gamma {gamma}: branch jump {jump}");
            // Subsonic-side (right-sided) derivative at rc vanishes; with h = 1e-8 the
            // estimate is O(h) with coefficient Psi''/2 ~ 1.5, i.e. ~1e-8.
            let h2 = 1e-8;
            let slope = (flow_function(rc + h2, gamma) - flow_function(rc, gamma)) / h2;
            assert!(slope.abs() < 1e-6, "gamma {gamma}: subsonic slope {slope}");
            // The derivative function itself is zero on the choked branch.
            assert_eq!(flow_function_derivative(rc, gamma), 0.0);
            assert_eq!(flow_function_derivative(0.1, gamma), 0.0);
        }
    }

    /// Properties of the regularized flow function (default pi_lin = 0.99, gamma = 1.4):
    /// zero at pi = 1, non-increasing on [0, 1], continuous and C1 at pi_lin (one-sided
    /// finite differences with step 1e-7 agree within 1e-4 relative), and a finite
    /// slope at pi = 1.
    #[test]
    fn regularized_flow_function_properties() {
        let orifice = Orifice::new(1e-4, 0.85).unwrap();
        let gamma = 1.4;
        let psi = |pi: f64| orifice.regularized_flow_function(pi, gamma);

        // No pressure difference, no flow.
        assert_eq!(psi(1.0), 0.0);

        // Non-increasing on [0, 1], sampled at 10_001 points.
        let n = 10_000;
        let mut prev = psi(0.0);
        for i in 1..=n {
            let cur = psi(i as f64 / n as f64);
            assert!(
                cur <= prev,
                "psi rose between pi = {} and pi = {}",
                (i - 1) as f64 / n as f64,
                i as f64 / n as f64
            );
            prev = cur;
        }

        // Continuity and C1 at pi_lin = 0.99 (the default).
        let pi_lin = 0.99;
        let h = 1e-7;
        let left_slope = (psi(pi_lin) - psi(pi_lin - h)) / h;
        let right_slope = (psi(pi_lin + h) - psi(pi_lin)) / h;
        assert!(
            (left_slope - right_slope).abs() / right_slope.abs() < 1e-4,
            "slope jump at pi_lin: {left_slope} vs {right_slope}"
        );
        // Value continuity across pi_lin.
        assert!((psi(pi_lin + h) - psi(pi_lin - h)).abs() / psi(pi_lin) < 1e-4);

        // Finite slope at pi = 1: one-sided slope estimates converge as h -> 0.
        let s1 = (psi(1.0) - psi(1.0 - 1e-7)) / 1e-7;
        let s2 = (psi(1.0) - psi(1.0 - 1e-8)) / 1e-8;
        assert!(s1.is_finite() && s1.abs() < 1e3, "slope at pi = 1 is {s1}");
        assert!((s1 - s2).abs() / s2.abs() < 1e-4);
    }

    /// The mass flow is exactly antisymmetric: flow from a to b is the negative of flow
    /// from b to a, bit for bit (the same expression is evaluated with the
    /// high-pressure side as upstream, so only the sign flips), over a grid of states
    /// spanning choked, subsonic and regularized pressure ratios. Equal pressures give
    /// exactly zero.
    #[test]
    fn mass_flow_is_exactly_antisymmetric() {
        let orifice = Orifice::new(2e-4, 0.7).unwrap();
        let gammas = [1.3, 1.333, 1.4];
        let pressures = [5e4, 1.2e5, 3e5, 8e5, 1.99e6, 2e6];
        let temps = [300.0, 550.0, 900.0];
        let rs = [287.0, 296.4];
        for &g in &gammas {
            for &p1 in &pressures {
                for &p2 in &pressures {
                    for &t1 in &temps {
                        for &t2 in &temps {
                            for &r in &rs {
                                let a = state(p1, t1, r, g);
                                let b = state(p2, t2, r, g);
                                assert_eq!(
                                    orifice.mass_flow_kg_per_s(&a, &b),
                                    -orifice.mass_flow_kg_per_s(&b, &a)
                                );
                            }
                        }
                    }
                }
            }
        }
        let s = state(1e5, 400.0, 287.0, 1.4);
        assert_eq!(orifice.mass_flow_kg_per_s(&s, &s), 0.0);
    }

    /// Scaling laws of the orifice equation `mdot = Cd * A * p_up / sqrt(R * T_up) *
    /// Psi(pi)`: linear in area, linear in Cd, linear in upstream pressure at fixed
    /// pressure ratio, inverse square root of upstream temperature.
    #[test]
    fn mass_flow_scales_as_law_predicts() {
        // pi = 0.5 < pi_crit(1.4) = 0.5283: choked, so Psi is constant and the
        // pressure scaling is exact.
        let a = state(3e5, 500.0, 287.0, 1.4);
        let b = state(1.5e5, 450.0, 287.0, 1.4);
        let base = Orifice::new(1e-4, 0.8).unwrap();
        let m = base.mass_flow_kg_per_s(&a, &b);
        assert!(m > 0.0);

        // Linear in area.
        let big = Orifice::new(3e-4, 0.8).unwrap();
        assert!((big.mass_flow_kg_per_s(&a, &b) / m - 3.0).abs() < 1e-12);
        // Linear in discharge coefficient.
        let half = Orifice::new(1e-4, 0.4).unwrap();
        assert!((half.mass_flow_kg_per_s(&a, &b) / m - 0.5).abs() < 1e-12);
        // Linear in upstream pressure at fixed pressure ratio (both sides x3).
        let a3 = state(9e5, 500.0, 287.0, 1.4);
        let b3 = state(4.5e5, 450.0, 287.0, 1.4);
        assert!((base.mass_flow_kg_per_s(&a3, &b3) / m - 3.0).abs() < 1e-12);
        // Inverse square root of upstream temperature (x4 -> x 1/2).
        let a_hot = state(3e5, 2000.0, 287.0, 1.4);
        assert!((base.mass_flow_kg_per_s(&a_hot, &b) / m - 0.5).abs() < 1e-12);
    }

    /// Incompressible orifice equation `mdot = Cd * A * sqrt(2 * rho * dp)`. Reference
    /// value computed by hand: with Cd * A = 1e-6 m^2, rho = 850 kg/m^3 (diesel fuel)
    /// and dp = 1e5 Pa, sqrt(2 * 850 * 1e5) = sqrt(1.7e8) = 13038.404810..., hence
    /// mdot = 0.0130384... kg/s.
    #[test]
    fn liquid_mass_flow_matches_orifice_equation() {
        let lr = LiquidRestriction::new(1e-6, 1.0, 100.0).unwrap();
        let mdot = lr.mass_flow_kg_per_s(2e5, 1e5, 850.0); // dp = 1e5 Pa >= dp_lin
        assert!((mdot - 0.0130384).abs() / 0.0130384 < 1e-6);
        // Same value from the analytic formula written independently of the
        // implementation's factorization.
        let exact = 1e-6 * f64::sqrt(2.0 * 850.0 * 1e5);
        assert!((mdot - exact).abs() / exact < 1e-12);
    }

    /// The liquid restriction is odd (mdot(a, b) = -mdot(b, a), bit-exact) and its
    /// value and slope are continuous at +-dp_lin, where the cubic meets the
    /// square-root law. For the square-root law the slope at dp_lin anchors to
    /// `f(dp_lin) / (2 * dp_lin)`, independent of the implementation.
    #[test]
    fn liquid_restriction_is_odd_and_smooth_at_dp_lin() {
        let lr = LiquidRestriction::new(1e-5, 0.8, 1000.0).unwrap();
        let rho = 850.0;
        // Odd symmetry across both branches (|dp| above and below dp_lin).
        for &(pa, pb) in &[
            (2e5, 1e5),
            (1e5, 2e5),
            (1e3, 0.0),
            (0.0, 1e3),
            (500.0, -500.0),
            (1000.0, 0.0),
            (600.0, 0.0),
        ] {
            assert_eq!(
                lr.mass_flow_kg_per_s(pa, pb, rho),
                -lr.mass_flow_kg_per_s(pb, pa, rho)
            );
        }

        // Value and slope continuity at dp = +dp_lin and dp = -dp_lin.
        let dp_lin = 1000.0;
        let h = 1e-7 * dp_lin;
        for s in [1.0, -1.0] {
            let d = s * dp_lin;
            let f = |dp: f64| lr.mass_flow_kg_per_s(dp, 0.0, rho);
            let fc = f(d);
            let fl = f(d - s * h); // just inside the linear region
            let fr = f(d + s * h); // just across into the square-root branch
            // Value continuity.
            assert!((fr - fl).abs() / fc.abs() < 1e-4);
            // Slope continuity: one-sided differences agree.
            let slope_in = (fc - fl) / (s * h);
            let slope_out = (fr - fc) / (s * h);
            assert!(
                (slope_in - slope_out).abs() / slope_out.abs() < 1e-4,
                "slope jump at dp = {d}: {slope_in} vs {slope_out}"
            );
            // Analytic anchor: f'(dp_lin) = f(dp_lin) / (2 * dp_lin) > 0 for the
            // square-root law (the derivative of an odd, increasing sqrt law is even
            // and positive on both sides).
            let expected = fc.abs() / (2.0 * dp_lin);
            assert!((slope_out - expected).abs() / expected < 1e-4);
        }
    }

    /// Every constructor rejects each class of invalid input, and the error message
    /// names the offending field and carries the rejected value.
    #[test]
    fn constructors_reject_invalid_inputs() {
        // Orifice::new: area must be positive and finite.
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(Orifice::new(bad, 0.5).is_err(), "area {bad} accepted");
        }
        // Discharge coefficient must lie in (0, 1].
        for bad in [0.0, -0.5, 1.0 + f64::EPSILON, 2.0, f64::NAN] {
            assert!(Orifice::new(1e-3, bad).is_err(), "Cd {bad} accepted");
        }
        assert!(Orifice::new(1e-3, 1.0).is_ok());
        assert!(Orifice::new(f64::MIN_POSITIVE, f64::MIN_POSITIVE).is_ok());

        // with_pi_lin: [0.9, 1).
        let o = Orifice::new(1e-3, 0.8).unwrap();
        for bad in [0.899_999, 1.0, 1.000_000_1, f64::NAN, f64::INFINITY] {
            assert!(o.with_pi_lin(bad).is_err(), "pi_lin {bad} accepted");
        }
        assert!(o.with_pi_lin(0.9).is_ok());
        assert!(o.with_pi_lin(0.999_999).is_ok());

        // LiquidRestriction::new: area, Cd as above; dp_lin must be positive and finite.
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(LiquidRestriction::new(bad, 0.8, 100.0).is_err());
        }
        for bad in [0.0, -0.1, 1.5, f64::NAN] {
            assert!(LiquidRestriction::new(1e-5, bad, 100.0).is_err());
        }
        for bad in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            assert!(LiquidRestriction::new(1e-5, 0.8, bad).is_err());
        }
        assert!(LiquidRestriction::new(1e-5, 0.8, 100.0).is_ok());

        // Error messages name the field and the value.
        let msg = Orifice::new(-2.5, 0.5).unwrap_err().to_string();
        assert!(msg.contains("area_m2") && msg.contains("-2.5"), "{msg}");
        let msg = Orifice::new(1e-3, 1.25).unwrap_err().to_string();
        assert!(
            msg.contains("discharge_coefficient") && msg.contains("1.25"),
            "{msg}"
        );
        let msg = o.with_pi_lin(1.5).unwrap_err().to_string();
        assert!(msg.contains("pi_lin") && msg.contains("1.5"), "{msg}");
        let msg = LiquidRestriction::new(1e-5, 0.8, -3.0)
            .unwrap_err()
            .to_string();
        assert!(msg.contains("dp_lin_pa") && msg.contains("-3"), "{msg}");
    }

    /// Ohata's flow function: choked value `sqrt((g+1)/(2g) (g/(g+1))^2)`, 0.540062 at
    /// gamma = 1.4 against the isentropic 0.6847; near `pi = 1` it tends to `1/sqrt(2)`
    /// of the isentropic function; within 1e-4 of LiU Diesel 2's logistic blend
    /// (slope 80 around `1/(g+1)`) for `pi` in [0, 0.995] at LiU's two exponents; its
    /// derivative matches central differences to 1e-6 relative.
    #[test]
    fn ohata_flow_function_properties() {
        assert!((ohata_flow_function(0.2, 1.4) - 0.540_062).abs() < 1e-6);
        assert_eq!(ohata_flow_function(0.0, 1.4), ohata_flow_function(0.3, 1.4));
        let ratio = ohata_flow_function(0.9999, 1.4) / flow_function(0.9999, 1.4);
        assert!((ratio - 1.0 / 2.0_f64.sqrt()).abs() < 1e-3, "ratio {ratio}");
        for gamma in [1.401, 1.2734] {
            let pi_ch = 1.0 / (gamma + 1.0);
            let nonsat = |pi: f64| {
                sqrt(
                    (gamma + 1.0) / (2.0 * gamma)
                        * (1.0 - pi)
                        * (pi + (gamma - 1.0) / (gamma + 1.0)),
                )
            };
            let liu = |pi: f64| {
                let sp = 1.0 / (1.0 + libm::exp(-80.0 * (pi - pi_ch)));
                nonsat(pi_ch) + sp * (nonsat(pi) - nonsat(pi_ch))
            };
            for k in 0..=199 {
                let pi = 0.005 * f64::from(k);
                let d = (ohata_flow_function(pi, gamma) - liu(pi)).abs();
                assert!(d < 1e-4, "gamma {gamma}, pi {pi}: {d}");
            }
            for pi in [0.5, 0.8, 0.95] {
                let h = 1e-6;
                let fd = (ohata_flow_function(pi + h, gamma) - ohata_flow_function(pi - h, gamma))
                    / (2.0 * h);
                let an = ohata_flow_function_derivative(pi, gamma);
                assert!((fd - an).abs() < 1e-6 * an.abs(), "pi {pi}: {fd} vs {an}");
            }
            assert_eq!(ohata_flow_function_derivative(0.2, gamma), 0.0);
        }
    }

    /// An orifice with the Ohata law uses Ohata's function up to `pi_lin` and the
    /// regularizing cubic above it: continuous and C1 at `pi_lin` (one-sided
    /// differences agree within 1e-4 relative), zero at `pi = 1`, and the mass flow is
    /// `Cd A p / sqrt(R T)` times the function.
    #[test]
    fn ohata_orifice_regularization() {
        let o = Orifice::new(1e-3, 0.5)
            .unwrap()
            .with_flow_law(FlowLaw::Ohata);
        let gamma = 1.4;
        let psi = |pi: f64| o.regularized_flow_function(pi, gamma);
        assert_eq!(psi(0.7), ohata_flow_function(0.7, gamma));
        assert_eq!(psi(1.0), 0.0);
        let (pl, h) = (0.99, 1e-7);
        assert!((psi(pl + h) - psi(pl - h)).abs() < 1e-6);
        let s1 = (psi(pl) - psi(pl - h)) / h;
        let s2 = (psi(pl + h) - psi(pl)) / h;
        assert!((s1 - s2).abs() / s2.abs() < 1e-4);
        let up = state(2.0e5, 300.0, 287.0, gamma);
        let down = state(1.4e5, 300.0, 287.0, gamma);
        let w = o.mass_flow_kg_per_s(&up, &down);
        let expected = 0.5 * 1e-3 * 2.0e5 / sqrt(287.0 * 300.0) * ohata_flow_function(0.7, gamma);
        assert!((w - expected).abs() < 1e-15);
    }
}
