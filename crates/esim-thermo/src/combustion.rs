//! Fuel, complete combustion, and the working gas of the engine.

use crate::mixture::invert_increasing_within;
use crate::species::{N_SPECIES, Species, fuel_molar_mass_per_carbon_kg_per_mol};
use crate::{Mixture, T_MAX_K, T_MIN_K, ThermoError};

/// A fuel by the mean atom ratios of its formula per carbon atom, C H_y O_z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fuel {
    h_per_c: f64,
    o_per_c: f64,
}

impl Fuel {
    /// Fuel C H_y O_z with `y = h_per_c` and `z = o_per_c`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidFuel`] for negative or non-finite ratios, or for a fuel that
    /// carries all the oxygen its combustion needs.
    pub fn new(h_per_c: f64, o_per_c: f64) -> Result<Self, ThermoError> {
        for (field, value) in [("h_per_c", h_per_c), ("o_per_c", o_per_c)] {
            if !(value.is_finite() && value >= 0.0) {
                return Err(ThermoError::InvalidFuel { field, value });
            }
        }
        if 1.0 + h_per_c / 4.0 - o_per_c / 2.0 <= 0.0 {
            return Err(ThermoError::InvalidFuel {
                field: "o_per_c",
                value: o_per_c,
            });
        }
        Ok(Self { h_per_c, o_per_c })
    }

    /// Hydrogen atoms per carbon atom.
    pub fn h_per_c(&self) -> f64 {
        self.h_per_c
    }

    /// Oxygen atoms per carbon atom.
    pub fn o_per_c(&self) -> f64 {
        self.o_per_c
    }

    /// Molar mass of C H_y O_z (kg per mole of carbon).
    pub fn molar_mass_per_carbon_kg_per_mol(&self) -> f64 {
        fuel_molar_mass_per_carbon_kg_per_mol(self.h_per_c, self.o_per_c)
    }

    /// Moles of O2 that burn one mole of carbon completely: `1 + y/4 - z/2`.
    fn oxygen_demand(&self) -> f64 {
        1.0 + self.h_per_c / 4.0 - self.o_per_c / 2.0
    }
}

/// Complete combustion at the stoichiometric oxidizer-fuel ratio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stoichiometry {
    /// Stoichiometric oxidizer-fuel mass ratio. With humid air as oxidizer, the water
    /// vapour counts as part of the air.
    pub afr: f64,
    /// Products of complete combustion: carbon to CO2 and hydrogen to H2O, with the
    /// oxidizer's N2, Ar, CO2 and H2O carried through and its O2 consumed.
    pub products: Mixture,
}

impl Stoichiometry {
    /// Complete combustion of `fuel` with `oxidizer`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::NoOxygen`] when the oxidizer contains no O2.
    pub fn new(oxidizer: &Mixture, fuel: &Fuel) -> Result<Self, ThermoError> {
        let x = oxidizer.mole_fractions();
        let x_o2 = x[Species::O2.index()];
        if x_o2 <= 0.0 {
            return Err(ThermoError::NoOxygen);
        }
        // Moles of oxidizer per mole of fuel carbon.
        let oxidizer_moles = fuel.oxygen_demand() / x_o2;
        if !oxidizer_moles.is_finite() {
            return Err(ThermoError::NoOxygen);
        }
        let mut moles: [f64; N_SPECIES] = x.map(|xi| oxidizer_moles * xi);
        moles[Species::O2.index()] = 0.0;
        moles[Species::CO2.index()] += 1.0;
        moles[Species::H2O.index()] += fuel.h_per_c / 2.0;
        let total: f64 = moles.iter().sum();
        if !total.is_finite() || total <= 0.0 {
            return Err(ThermoError::NoOxygen);
        }
        let products = Mixture::from_mole_fractions(moles.map(|n| n / total))?;
        let afr = oxidizer_moles * oxidizer.molar_mass_kg_per_mol()
            / fuel.molar_mass_per_carbon_kg_per_mol();
        if !afr.is_finite() {
            return Err(ThermoError::NoOxygen);
        }
        Ok(Self { afr, products })
    }
}

/// Burned-gas mass fraction of the exhaust of lean complete combustion at air-fuel
/// equivalence ratio `lambda`: per unit mass of fuel, `1 + afr_stoich` of stoichiometric
/// products diluted by `(lambda - 1) afr_stoich` of excess air, so
/// `F = (1 + afr_stoich) / (1 + lambda afr_stoich)`.
///
/// # Errors
///
/// [`ThermoError::RichMixture`] for `lambda < 1` or non-finite `lambda`;
/// [`ThermoError::InvalidFuel`] for a non-positive `afr_stoich`.
pub fn burned_fraction(afr_stoich: f64, lambda: f64) -> Result<f64, ThermoError> {
    if !(afr_stoich.is_finite() && afr_stoich > 0.0) {
        return Err(ThermoError::InvalidFuel {
            field: "afr_stoich",
            value: afr_stoich,
        });
    }
    if !(lambda.is_finite() && lambda >= 1.0) {
        return Err(ThermoError::RichMixture(lambda));
    }
    Ok((1.0 + afr_stoich) / (1.0 + lambda * afr_stoich))
}

/// The engine's working gas: blends of fresh air and its stoichiometric combustion
/// products, by burned-gas mass fraction `f` in [0, 1]. Exhaust gas recirculation and lean
/// combustion are both such blends.
///
/// Mass-specific properties are linear in the mass fractions, so every property is the
/// same blend of the air and product values; no mixture is built per evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorkingGas {
    air: Mixture,
    products: Mixture,
    afr_stoich: f64,
    /// Air and product enthalpies (J/kg) at [`T_MIN_K`] and [`T_MAX_K`], the ends of every
    /// temperature inversion's bracket.
    h_ends: [[f64; 2]; 2],
}

impl WorkingGas {
    /// Working gas of `air` burning `fuel`.
    ///
    /// # Errors
    ///
    /// As [`Stoichiometry::new`].
    pub fn new(air: Mixture, fuel: &Fuel) -> Result<Self, ThermoError> {
        let stoichiometry = Stoichiometry::new(&air, fuel)?;
        let products = stoichiometry.products;
        Ok(Self {
            air,
            products,
            afr_stoich: stoichiometry.afr,
            h_ends: [T_MIN_K, T_MAX_K].map(|t| [air.h_j_per_kg(t), products.h_j_per_kg(t)]),
        })
    }

    /// Enthalpy (J/kg) at the bracket end `i` (0: [`T_MIN_K`], 1: [`T_MAX_K`]); bit for
    /// bit [`WorkingGas::h_j_per_kg`] there.
    fn h_end(&self, i: usize, f: f64) -> f64 {
        Self::lerp(f, self.h_ends[i][0], self.h_ends[i][1])
    }

    /// Fresh air.
    pub fn air(&self) -> &Mixture {
        &self.air
    }

    /// Stoichiometric combustion products.
    pub fn products(&self) -> &Mixture {
        &self.products
    }

    /// Stoichiometric air-fuel mass ratio.
    pub fn afr_stoich(&self) -> f64 {
        self.afr_stoich
    }

    /// The blend with burned-gas fraction `f` as a [`Mixture`].
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidBlendFraction`] unless `f` lies in [0, 1].
    pub fn mixture(&self, f: f64) -> Result<Mixture, ThermoError> {
        self.air.blend(&self.products, f)
    }

    fn lerp(f: f64, air: f64, products: f64) -> f64 {
        air + f * (products - air)
    }

    /// Specific gas constant (J/(kg K)) at burned-gas fraction `f`.
    pub fn r_j_per_kg_k(&self, f: f64) -> f64 {
        Self::lerp(f, self.air.r_j_per_kg_k(), self.products.r_j_per_kg_k())
    }

    /// Specific heat at constant pressure (J/(kg K)).
    pub fn cp_j_per_kg_k(&self, t_k: f64, f: f64) -> f64 {
        Self::lerp(
            f,
            self.air.cp_j_per_kg_k(t_k),
            self.products.cp_j_per_kg_k(t_k),
        )
    }

    /// Specific heat at constant volume (J/(kg K)).
    pub fn cv_j_per_kg_k(&self, t_k: f64, f: f64) -> f64 {
        self.cp_j_per_kg_k(t_k, f) - self.r_j_per_kg_k(f)
    }

    /// Ratio of specific heats.
    pub fn gamma(&self, t_k: f64, f: f64) -> f64 {
        let cp = self.cp_j_per_kg_k(t_k, f);
        cp / (cp - self.r_j_per_kg_k(f))
    }

    /// Specific enthalpy `h = u + R T` (J/kg).
    pub fn h_j_per_kg(&self, t_k: f64, f: f64) -> f64 {
        Self::lerp(f, self.air.h_j_per_kg(t_k), self.products.h_j_per_kg(t_k))
    }

    /// Specific internal energy (J/kg), zero at [`T_REF_K`](crate::T_REF_K).
    pub fn u_j_per_kg(&self, t_k: f64, f: f64) -> f64 {
        self.h_j_per_kg(t_k, f) - self.r_j_per_kg_k(f) * t_k
    }

    /// Temperature (K) with enthalpy `h_j_per_kg` at burned-gas fraction `f`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidBlendFraction`] when `f` is outside `[0, 1]` or non-finite;
    /// [`ThermoError::TargetOutOfRange`] when no supported temperature has that enthalpy.
    pub fn temperature_from_h(
        &self,
        h_j_per_kg: f64,
        f: f64,
        t_guess_k: f64,
    ) -> Result<f64, ThermoError> {
        if !(0.0..=1.0).contains(&f) {
            return Err(ThermoError::InvalidBlendFraction(f));
        }
        let ends = (self.h_end(0, f), self.h_end(1, f));
        invert_increasing_within("enthalpy", h_j_per_kg, t_guess_k, ends, |t| {
            (self.h_j_per_kg(t, f), self.cp_j_per_kg_k(t, f))
        })
    }

    /// Temperature (K) with internal energy `u_j_per_kg` at burned-gas fraction
    /// `f`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidBlendFraction`] when `f` is outside `[0, 1]` or non-finite;
    /// [`ThermoError::TargetOutOfRange`] when no supported temperature has that internal
    /// energy.
    pub fn temperature_from_u(
        &self,
        u_j_per_kg: f64,
        f: f64,
        t_guess_k: f64,
    ) -> Result<f64, ThermoError> {
        if !(0.0..=1.0).contains(&f) {
            return Err(ThermoError::InvalidBlendFraction(f));
        }
        let r = self.r_j_per_kg_k(f);
        let ends = (
            self.h_end(0, f) - r * T_MIN_K,
            self.h_end(1, f) - r * T_MAX_K,
        );
        invert_increasing_within("internal energy", u_j_per_kg, t_guess_k, ends, |t| {
            (self.u_j_per_kg(t, f), self.cv_j_per_kg_k(t, f))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DryAir, humid_air};

    /// Heywood (Internal Combustion Engine Fundamentals, ch. 3) gives the stoichiometric
    /// air-fuel ratio of C H_y in dry air as 34.56 (4 + y) / (12.011 + 1.008 y), which is
    /// 14.50 for y = 1.8.
    #[test]
    fn stoichiometric_air_fuel_ratio_matches_heywood() {
        let air = DryAir::standard().mixture();
        let afr = Stoichiometry::new(&air, &Fuel::new(1.8, 0.0).unwrap())
            .unwrap()
            .afr;
        assert!((afr - 14.50).abs() / 14.50 < 3e-3, "afr = {afr}");
    }

    /// Complete combustion leaves no O2 and conserves every element.
    #[test]
    fn combustion_conserves_elements() {
        let air = humid_air(&DryAir::standard(), 0.008).unwrap();
        let fuel = Fuel::new(1.85, 0.02).unwrap();
        let stoichiometry = Stoichiometry::new(&air, &fuel).unwrap();
        let y = stoichiometry.products.mass_fractions();
        assert_eq!(y[Species::O2.index()], 0.0);
        // Element masses per kg of fuel, before and after.
        let element = |mixture: &Mixture, mass: f64, pick: fn(&crate::Atoms) -> u32| -> f64 {
            let y = mixture.mass_fractions();
            Species::ALL
                .iter()
                .map(|s| {
                    mass * y[s.index()] / s.molar_mass_kg_per_mol() * f64::from(pick(&s.atoms()))
                })
                .sum::<f64>()
        };
        let fuel_mol_c = 1.0 / fuel.molar_mass_per_carbon_kg_per_mol();
        let afr = stoichiometry.afr;
        let products = &stoichiometry.products;
        let n_in = element(&air, afr, |a| a.n);
        let n_out = element(products, 1.0 + afr, |a| a.n);
        let c_in = element(&air, afr, |a| a.c) + fuel_mol_c;
        let c_out = element(products, 1.0 + afr, |a| a.c);
        let h_in = element(&air, afr, |a| a.h) + fuel_mol_c * fuel.h_per_c();
        let h_out = element(products, 1.0 + afr, |a| a.h);
        let o_in = element(&air, afr, |a| a.o) + fuel_mol_c * fuel.o_per_c();
        let o_out = element(products, 1.0 + afr, |a| a.o);
        for (name, a, b) in [
            ("N", n_in, n_out),
            ("C", c_in, c_out),
            ("H", h_in, h_out),
            ("O", o_in, o_out),
        ] {
            assert!((a - b).abs() / a < 1e-13, "{name}: {a} in, {b} out");
        }
    }

    #[test]
    fn burned_fraction_limits() {
        assert_eq!(burned_fraction(14.5, 1.0).unwrap(), 1.0);
        assert!((burned_fraction(14.5, 2.0).unwrap() - 15.5 / 30.0).abs() < 1e-15);
        assert!(burned_fraction(14.5, 1e9).unwrap() < 1e-8);
        assert!(burned_fraction(14.5, 0.9).is_err());
        assert!(burned_fraction(0.0, 1.5).is_err());
    }

    /// The linear blend of air and product properties equals the properties of the blended
    /// mixture.
    #[test]
    fn working_gas_blend_matches_mixture() {
        let gas =
            WorkingGas::new(DryAir::standard().mixture(), &Fuel::new(1.8, 0.0).unwrap()).unwrap();
        for f in [0.0, 0.3, 1.0] {
            let mixture = gas.mixture(f).unwrap();
            for t in [300.0, 900.0, 1800.0] {
                let rel = |a: f64, b: f64| (a - b).abs() / b.abs().max(1.0);
                assert!(rel(gas.cp_j_per_kg_k(t, f), mixture.cp_j_per_kg_k(t)) < 1e-13);
                assert!(rel(gas.h_j_per_kg(t, f), mixture.h_j_per_kg(t)) < 1e-12);
                assert!(rel(gas.u_j_per_kg(t, f), mixture.u_j_per_kg(t)) < 1e-12);
                assert!(rel(gas.r_j_per_kg_k(f), mixture.r_j_per_kg_k()) < 1e-14);
            }
            let t = gas.temperature_from_u(gas.u_j_per_kg(1234.5, f), f, 600.0);
            assert!((t.unwrap() - 1234.5).abs() < 1e-9);
        }
        assert!(gas.mixture(1.2).is_err());
    }

    #[test]
    fn invalid_fuels_are_rejected() {
        assert!(Fuel::new(-1.0, 0.0).is_err());
        assert!(Fuel::new(f64::NAN, 0.0).is_err());
        assert!(Fuel::new(0.0, 2.0).is_err());
        let no_oxygen = Mixture::pure(Species::N2);
        assert_eq!(
            Stoichiometry::new(&no_oxygen, &Fuel::new(1.8, 0.0).unwrap()),
            Err(ThermoError::NoOxygen)
        );
    }
}
