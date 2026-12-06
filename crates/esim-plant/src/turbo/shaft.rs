//! Turbocharger shaft (design document section 7).
//!
//! Newton's second law for the shaft with turbine, compressor and friction torques:
//!
//! ```text
//! J dω/dt = Tq_t − Tq_c − Tq_f
//! Tq_f    = c_v · (μ_oil / μ_ref) · ω
//! P_f     = Tq_f · ω                              to the oil (thermal model)
//! ```
//!
//! LiU Diesel 2 writes the balance in power form `dω/dt = (P_t η_m − P_c)/(ω J)`, which
//! divides by `ω`; the torque form here stays finite at `ω = 0`. The bearing friction is the
//! viscous journal-bearing friction of Petroff's equation, proportional to oil viscosity and
//! speed; thrust-bearing and oil-pressure terms are not modelled (open risk R7 of the design
//! document).
//!
//! Standstill: the speed state may not go negative. When `ω ≤ 0` and the net torque is
//! negative, `dω/dt = 0`.

use crate::turbo::TurboError;

/// Turbocharger shaft: polar moment of inertia and viscous friction coefficient.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaft {
    /// Polar moment of inertia (kg m^2); positive. LiU Diesel 2: 3.5·10⁻⁴.
    pub inertia_kg_m2: f64,
    /// Viscous friction coefficient at reference oil viscosity (N m s); non-negative. LiU
    /// Diesel 2: 0 (friction inside `η_tm` and the compressor loss term). A new engine scales
    /// it with `D³` from the GT1749MV value 3.23·10⁻⁶ kg m²/s.
    pub c_visc_n_m_s: f64,
}

/// Result of one shaft evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftRate {
    /// Shaft acceleration `dω/dt` (rad/s^2); zero at standstill when the net torque is
    /// negative.
    pub domega_dt_rad_per_s2: f64,
    /// Friction power `Tq_f · ω` (W), delivered to the oil (thermal model).
    pub friction_power_w: f64,
}

impl Shaft {
    /// Shaft of inertia `inertia_kg_m2` (kg m^2) and viscous friction coefficient
    /// `c_visc_n_m_s` (N m s).
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] unless the inertia is positive and finite and the
    /// friction coefficient is non-negative and finite.
    pub fn new(inertia_kg_m2: f64, c_visc_n_m_s: f64) -> Result<Self, TurboError> {
        if !(inertia_kg_m2.is_finite() && inertia_kg_m2 > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "inertia_kg_m2",
                value: inertia_kg_m2,
            });
        }
        if !(c_visc_n_m_s.is_finite() && c_visc_n_m_s >= 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "c_visc_n_m_s",
                value: c_visc_n_m_s,
            });
        }
        Ok(Self {
            inertia_kg_m2,
            c_visc_n_m_s,
        })
    }

    /// Shaft acceleration (rad/s^2) and friction power to the oil (W) at shaft speed
    /// `omega_rad_per_s` (rad/s) with turbine torque `tq_turbine_n_m` (N m, positive driving),
    /// compressor torque `tq_compressor_n_m` (N m, positive braking) and oil viscosity ratio
    /// `oil_viscosity_ratio` (dimensionless, `μ_oil / μ_ref`, 1 when absent).
    ///
    /// The friction torque is `Tq_f = c_v · ratio · ω`; the acceleration is
    /// `(Tq_t − Tq_c − Tq_f) / J`, except that at `ω ≤ 0` with a negative net torque the
    /// acceleration is zero (the speed state may not go negative).
    #[must_use]
    pub fn rate(
        &self,
        omega_rad_per_s: f64,
        tq_turbine_n_m: f64,
        tq_compressor_n_m: f64,
        oil_viscosity_ratio: f64,
    ) -> ShaftRate {
        let tq_fric = self.c_visc_n_m_s * oil_viscosity_ratio * omega_rad_per_s;
        let net = tq_turbine_n_m - tq_compressor_n_m - tq_fric;
        let domega_dt = if omega_rad_per_s <= 0.0 && net < 0.0 {
            0.0
        } else {
            net / self.inertia_kg_m2
        };
        ShaftRate {
            domega_dt_rad_per_s2: domega_dt,
            friction_power_w: tq_fric * omega_rad_per_s,
        }
    }
}
