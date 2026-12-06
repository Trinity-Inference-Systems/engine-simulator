//! The cylinder gas: the project's working gas, or a constant-property ideal gas for the
//! analytic verification cases (crank-angle design, Section 9).
//!
//! Both use the energy reference of `esim-thermo`: `u = 0` at `T_REF`, `h = u + R T`.

use esim_thermo::{T_REF_K, WorkingGas};

use crate::error::CycleError;

/// Gas property model of the cylinder charge. One per bank, copied with its parameters;
/// the working gas's size is not worth a box.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GasModel {
    /// Blends of air and stoichiometric products with NASA-polynomial properties.
    Thermo(WorkingGas),
    /// Constant specific heats and gas constant, independent of composition.
    Ideal {
        /// Gas constant (J/(kg K)).
        r_j_per_kg_k: f64,
        /// Specific heat at constant volume (J/(kg K)).
        cv_j_per_kg_k: f64,
    },
}

impl GasModel {
    /// Gas constant (J/(kg K)) at burned fraction `f`.
    #[must_use]
    pub fn r(&self, f: f64) -> f64 {
        match self {
            Self::Thermo(g) => g.r_j_per_kg_k(f),
            Self::Ideal { r_j_per_kg_k, .. } => *r_j_per_kg_k,
        }
    }

    /// Specific internal energy (J/kg).
    #[must_use]
    pub fn u(&self, t_k: f64, f: f64) -> f64 {
        match self {
            Self::Thermo(g) => g.u_j_per_kg(t_k, f),
            Self::Ideal { cv_j_per_kg_k, .. } => cv_j_per_kg_k * (t_k - T_REF_K),
        }
    }

    /// Specific enthalpy (J/kg), `u + R T`.
    #[must_use]
    pub fn h(&self, t_k: f64, f: f64) -> f64 {
        match self {
            Self::Thermo(g) => g.h_j_per_kg(t_k, f),
            Self::Ideal { .. } => self.u(t_k, f) + self.r(f) * t_k,
        }
    }

    /// Ratio of specific heats.
    #[must_use]
    pub fn gamma(&self, t_k: f64, f: f64) -> f64 {
        match self {
            Self::Thermo(g) => g.gamma(t_k, f),
            Self::Ideal {
                r_j_per_kg_k,
                cv_j_per_kg_k,
            } => (cv_j_per_kg_k + r_j_per_kg_k) / cv_j_per_kg_k,
        }
    }

    /// Temperature (K) of specific internal energy `u` at burned fraction `f`, Newton
    /// from `t_guess_k` for the working gas.
    ///
    /// # Errors
    ///
    /// [`CycleError::Thermo`] when the working gas cannot reach `u`.
    pub fn t_from_u(&self, u: f64, f: f64, t_guess_k: f64) -> Result<f64, CycleError> {
        match self {
            Self::Thermo(g) => Ok(g.temperature_from_u(u, f, t_guess_k)?),
            Self::Ideal { cv_j_per_kg_k, .. } => Ok(T_REF_K + u / cv_j_per_kg_k),
        }
    }

    /// Stoichiometric air-fuel ratio, 1 for the ideal gas (unused there).
    #[must_use]
    pub fn afr_stoich(&self) -> f64 {
        match self {
            Self::Thermo(g) => g.afr_stoich(),
            Self::Ideal { .. } => 1.0,
        }
    }
}
