//! Species of the working gas: NASA 7-coefficient polynomials and molar masses.

use crate::R_UNIVERSAL_J_PER_MOL_K;
use crate::nasa7_data;

/// Number of species in the working gas.
pub const N_SPECIES: usize = 5;

// Standard atomic weights [kg/mol], abridged values [src:ciaaw-abridged-atomic-weights-2024].
const M_C_KG_PER_MOL: f64 = 12.011e-3;
const M_H_KG_PER_MOL: f64 = 1.0080e-3;
const M_O_KG_PER_MOL: f64 = 15.999e-3;
const M_N_KG_PER_MOL: f64 = 14.007e-3;
const M_AR_KG_PER_MOL: f64 = 39.95e-3;

/// Atoms per molecule, or per unit of a fuel's mean formula.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Atoms {
    /// Carbon.
    pub c: u32,
    /// Hydrogen.
    pub h: u32,
    /// Oxygen.
    pub o: u32,
    /// Nitrogen.
    pub n: u32,
    /// Argon.
    pub ar: u32,
}

impl Atoms {
    /// Molar mass (kg/mol) from the standard atomic weights.
    pub fn molar_mass_kg_per_mol(&self) -> f64 {
        f64::from(self.c) * M_C_KG_PER_MOL
            + f64::from(self.h) * M_H_KG_PER_MOL
            + f64::from(self.o) * M_O_KG_PER_MOL
            + f64::from(self.n) * M_N_KG_PER_MOL
            + f64::from(self.ar) * M_AR_KG_PER_MOL
    }
}

/// Molar mass (kg/mol) of C H_y O_z, per carbon atom, from the standard atomic weights.
pub(crate) fn fuel_molar_mass_per_carbon_kg_per_mol(h_per_c: f64, o_per_c: f64) -> f64 {
    M_C_KG_PER_MOL + h_per_c * M_H_KG_PER_MOL + o_per_c * M_O_KG_PER_MOL
}

/// NASA 7-coefficient polynomials of one species: two temperature ranges joined at
/// `t_mid_k` (McBride, Gordon and Reno, NASA TM-4513, 1993). With `a` the coefficients
/// of the range containing `T`:
///
/// ```text
/// cp/R   = a0 + a1 T + a2 T^2 + a3 T^3 + a4 T^4
/// h/(RT) = a0 + a1 T/2 + a2 T^2/3 + a3 T^3/4 + a4 T^4/5 + a5/T
/// s0/R   = a0 ln T + a1 T + a2 T^2/2 + a3 T^3/3 + a4 T^4/4 + a6
/// ```
///
/// `h` includes the enthalpy of formation; `s0` is the entropy at the reference pressure
/// `p_ref_pa`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nasa7 {
    /// Lower limit of the low range (K).
    pub t_low_k: f64,
    /// Temperature joining the two ranges (K); the low range includes it.
    pub t_mid_k: f64,
    /// Upper limit of the high range (K).
    pub t_high_k: f64,
    /// Reference pressure of the entropy (Pa).
    pub p_ref_pa: f64,
    /// Coefficients of the low range.
    pub low: [f64; 7],
    /// Coefficients of the high range.
    pub high: [f64; 7],
}

impl Nasa7 {
    /// Coefficients of the range containing `t_k`. The low range includes `t_mid_k`, as in
    /// Cantera.
    pub fn coefficients(&self, t_k: f64) -> &[f64; 7] {
        if t_k <= self.t_mid_k {
            &self.low
        } else {
            &self.high
        }
    }

    /// Dimensionless heat capacity `cp/R`.
    pub fn cp_over_r(&self, t_k: f64) -> f64 {
        cp_poly(self.coefficients(t_k), t_k)
    }

    /// Dimensionless enthalpy `h/(R T)`, including the enthalpy of formation.
    pub fn h_over_rt(&self, t_k: f64) -> f64 {
        h_poly(self.coefficients(t_k), t_k) / t_k
    }

    /// Dimensionless standard-state entropy `s0/R`.
    pub fn s_over_r(&self, t_k: f64) -> f64 {
        s_poly(self.coefficients(t_k), t_k)
    }
}

/// `sum_k a_k T^k` for k = 0..4.
pub(crate) fn cp_poly(a: &[f64; 7], t: f64) -> f64 {
    a[0] + t * (a[1] + t * (a[2] + t * (a[3] + t * a[4])))
}

/// `T * (h/(RT))`: `a0 T + a1 T^2/2 + a2 T^3/3 + a3 T^4/4 + a4 T^5/5 + a5`.
pub(crate) fn h_poly(a: &[f64; 7], t: f64) -> f64 {
    a[5] + t * (a[0] + t * (a[1] / 2.0 + t * (a[2] / 3.0 + t * (a[3] / 4.0 + t * a[4] / 5.0))))
}

/// `a0 ln T + a1 T + a2 T^2/2 + a3 T^3/3 + a4 T^4/4 + a6`.
pub(crate) fn s_poly(a: &[f64; 7], t: f64) -> f64 {
    a[0] * libm::log(t) + t * (a[1] + t * (a[2] / 2.0 + t * (a[3] / 3.0 + t * a[4] / 4.0))) + a[6]
}

/// A species of the working gas.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Species {
    /// Nitrogen.
    N2,
    /// Oxygen.
    O2,
    /// Argon.
    Ar,
    /// Carbon dioxide.
    CO2,
    /// Water vapour.
    H2O,
}

impl Species {
    /// All species, in index order.
    pub const ALL: [Species; N_SPECIES] = [
        Species::N2,
        Species::O2,
        Species::Ar,
        Species::CO2,
        Species::H2O,
    ];

    /// Position of the species in composition arrays.
    pub const fn index(self) -> usize {
        self as usize
    }

    /// Chemical formula.
    pub const fn name(self) -> &'static str {
        match self {
            Species::N2 => "N2",
            Species::O2 => "O2",
            Species::Ar => "Ar",
            Species::CO2 => "CO2",
            Species::H2O => "H2O",
        }
    }

    /// NASA 7-coefficient polynomials.
    pub const fn polynomials(self) -> &'static Nasa7 {
        match self {
            Species::N2 => &nasa7_data::N2,
            Species::O2 => &nasa7_data::O2,
            Species::Ar => &nasa7_data::AR,
            Species::CO2 => &nasa7_data::CO2,
            Species::H2O => &nasa7_data::H2O,
        }
    }

    /// Atoms per molecule.
    pub const fn atoms(self) -> Atoms {
        match self {
            Species::N2 => nasa7_data::N2_ATOMS,
            Species::O2 => nasa7_data::O2_ATOMS,
            Species::Ar => nasa7_data::AR_ATOMS,
            Species::CO2 => nasa7_data::CO2_ATOMS,
            Species::H2O => nasa7_data::H2O_ATOMS,
        }
    }

    /// Molar mass (kg/mol).
    pub fn molar_mass_kg_per_mol(self) -> f64 {
        self.atoms().molar_mass_kg_per_mol()
    }

    /// Specific gas constant (J/(kg K)).
    pub fn r_j_per_kg_k(self) -> f64 {
        R_UNIVERSAL_J_PER_MOL_K / self.molar_mass_kg_per_mol()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Mixture polynomials combine the species coefficients range by range, which is valid
    /// only while every species switches range at the same temperature and shares one
    /// reference pressure.
    #[test]
    fn species_share_range_boundary_and_reference_pressure() {
        let first = Species::N2.polynomials();
        for species in Species::ALL {
            let p = species.polynomials();
            assert_eq!(p.t_mid_k, first.t_mid_k, "{}", species.name());
            assert_eq!(p.p_ref_pa, first.p_ref_pa, "{}", species.name());
            assert!(
                p.t_low_k <= 300.0 && p.t_high_k >= crate::T_MAX_K,
                "{}",
                species.name()
            );
        }
    }

    /// Molar masses from the abridged standard atomic weights: N2 28.014, O2 31.998,
    /// Ar 39.95, CO2 44.009, H2O 18.015 g/mol.
    #[test]
    fn molar_masses_follow_atomic_weights() {
        let expected = [28.014e-3, 31.998e-3, 39.95e-3, 44.009e-3, 18.015e-3];
        for (species, m) in Species::ALL.iter().zip(expected) {
            let got = species.molar_mass_kg_per_mol();
            assert!((got - m).abs() < 1e-9, "{}: {got}", species.name());
        }
    }
}
