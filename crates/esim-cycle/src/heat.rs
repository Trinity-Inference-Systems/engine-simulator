//! Woschni wall heat transfer (crank-angle design, Section 5), with the constants of
//! Woschni (1967) as restated in [src:libicepost-woschni-heat-transfer-model p.1]:
//!
//! ```text
//! h     = C1 (p/1000)^0.8 T^−0.53 B^−0.2 w^0.8          (W/(m² K), p in Pa, B in m)
//! w     = C2 S_p + C3 V_s T_r / (p_r V_r) (p − p_mot)    (m/s)
//! p_mot = p_r (V_r / V)^n_mot
//! ```
//!
//! `C1` = 3.26, `C2` = 6.18 during gas exchange and 2.28 with the valves closed, `C3` =
//! 3.24·10⁻³ m/(s K) during combustion and expansion, `n_mot` = 1.32, reference state at
//! intake valve closing. Two numerical roundings keep the right-hand side continuous:
//! the change of `C2` follows the larger valve lift over its first `L_g` of travel, and
//! the combustion term uses a smooth positive part of `p − p_mot` with width `ε_p`.

use libm::{pow, sqrt};

/// The Woschni correlation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Woschni {
    /// Leading constant `C1` with pressure in kPa (3.26).
    pub c1: f64,
    /// Gas-velocity factor during gas exchange (6.18).
    pub c2_gas_exchange: f64,
    /// Gas-velocity factor with the valves closed (2.28).
    pub c2_closed: f64,
    /// Combustion term `C3` (m/(s K)), 3.24e-3.
    pub c3_m_per_s_k: f64,
    /// Exponent of the motored pressure (1.32).
    pub n_motored: f64,
    /// Lift over which `C2` changes from its closed to its gas-exchange value (m).
    pub lift_blend_m: f64,
    /// Width of the smooth positive part of `p − p_mot` (Pa).
    pub eps_p_pa: f64,
    /// Scale on `h` (1 for the published correlation).
    pub scale: f64,
}

impl Woschni {
    /// The gas-exchange weight in [0, 1] from the larger of the two valve lifts: a
    /// smoothstep over `[0, L_g]`.
    #[must_use]
    pub fn gas_exchange_weight(&self, lift_m: f64) -> f64 {
        let x = (lift_m / self.lift_blend_m).clamp(0.0, 1.0);
        x * x * (3.0 - 2.0 * x)
    }

    /// Characteristic gas velocity `w` (m/s) at mean piston speed `sp`, gas-exchange
    /// weight `g`, pressure `p` and motored pressure `p_mot` (Pa), with the reference
    /// factor `V_s T_r / (p_r V_r)` (m^3 K/(Pa m^3) = K/Pa).
    #[must_use]
    pub fn velocity_m_per_s(
        &self,
        sp: f64,
        g: f64,
        p_pa: f64,
        p_mot_pa: f64,
        ref_k_per_pa: f64,
    ) -> f64 {
        let c2 = self.c2_closed + (self.c2_gas_exchange - self.c2_closed) * g;
        let d = p_pa - p_mot_pa;
        let pos = 0.5 * (d + sqrt(d * d + self.eps_p_pa * self.eps_p_pa));
        c2 * sp + (1.0 - g) * self.c3_m_per_s_k * ref_k_per_pa * pos
    }

    /// Heat-transfer coefficient (W/(m^2 K)) at pressure `p_pa`, gas temperature `t_k`,
    /// bore `bore_m` and gas velocity `w`.
    #[must_use]
    pub fn h_w_per_m2_k(&self, p_pa: f64, t_k: f64, bore_m: f64, w: f64) -> f64 {
        self.h_with_bore_factor(p_pa, t_k, pow(bore_m, -0.2), w)
    }

    /// As [`Self::h_w_per_m2_k`], taking precomputed `bore_m^(-0.2)` so the hot loop
    /// avoids repeating `pow(bore_m, -0.2)` on a constant cylinder bore.
    #[must_use]
    #[inline]
    pub fn h_with_bore_factor(&self, p_pa: f64, t_k: f64, inv_bore_02: f64, w: f64) -> f64 {
        self.scale
            * self.c1
            * pow(p_pa / 1000.0, 0.8)
            * pow(t_k, -0.53)
            * inv_bore_02
            * pow(w.max(0.0), 0.8)
    }
}
