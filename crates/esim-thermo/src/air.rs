//! Dry and humid air.

use crate::species::{N_SPECIES, Species};
use crate::{Mixture, ThermoError};

/// Dry air as mole fractions of N2, O2, Ar and CO2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DryAir {
    /// Mole fractions in [`Species`] index order; the H2O entry is zero.
    x: [f64; N_SPECIES],
}

impl DryAir {
    /// Dry air by volume: 78.08 % N2, 20.95 % O2, 9340 ppm Ar and 420 ppm CO2, normalized to
    /// sum to one; the remaining constituents (Ne, He, CH4, Kr, H2: 27 ppm together) are
    /// omitted [src:nasa-earth-fact-sheet].
    pub fn standard() -> Self {
        Self::normalized(0.7808, 0.2095, 0.00934, 0.00042)
    }

    fn normalized(n2: f64, o2: f64, ar: f64, co2: f64) -> Self {
        let sum = n2 + o2 + ar + co2;
        let mut x = [0.0; N_SPECIES];
        x[Species::N2.index()] = n2 / sum;
        x[Species::O2.index()] = o2 / sum;
        x[Species::Ar.index()] = ar / sum;
        x[Species::CO2.index()] = co2 / sum;
        Self { x }
    }

    /// The same air with CO2 mole fraction `x_co2`; the other constituents keep their
    /// proportions.
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidFraction`] unless `x_co2` lies in [0, 1).
    pub fn with_co2_mole_fraction(&self, x_co2: f64) -> Result<Self, ThermoError> {
        if !(0.0..1.0).contains(&x_co2) {
            return Err(ThermoError::InvalidFraction {
                species: Species::CO2.name(),
                value: x_co2,
            });
        }
        let scale = (1.0 - x_co2) / (1.0 - self.x[Species::CO2.index()]);
        let x = |s: Species| self.x[s.index()] * scale;
        Ok(Self::normalized(
            x(Species::N2),
            x(Species::O2),
            x(Species::Ar),
            x_co2,
        ))
    }

    /// Mole fractions in [`Species`] index order.
    pub fn mole_fractions(&self) -> [f64; N_SPECIES] {
        self.x
    }

    /// The dry air as a [`Mixture`].
    pub fn mixture(&self) -> Mixture {
        Mixture::from_normalized_mole_fractions(self.x)
    }

    /// Molar mass of the dry air (kg/mol).
    pub fn molar_mass_kg_per_mol(&self) -> f64 {
        Species::ALL
            .iter()
            .map(|s| self.x[s.index()] * s.molar_mass_kg_per_mol())
            .sum()
    }
}

/// Humid air: `dry` air plus water vapour at `humidity_ratio` kilograms of water per
/// kilogram of dry air.
///
/// # Errors
///
/// [`ThermoError::InvalidHumidityRatio`] for a negative or non-finite humidity ratio.
pub fn humid_air(dry: &DryAir, humidity_ratio: f64) -> Result<Mixture, ThermoError> {
    if !(humidity_ratio.is_finite() && humidity_ratio >= 0.0) {
        return Err(ThermoError::InvalidHumidityRatio(humidity_ratio));
    }
    // Moles of water per mole of dry air; avoid overflow at extreme humidity ratios
    // where water/(1+water) == 1.0 in f64.
    let water = humidity_ratio * dry.molar_mass_kg_per_mol() / Species::H2O.molar_mass_kg_per_mol();
    if !water.is_finite() || water > 1.0e100 {
        return Ok(Mixture::pure(Species::H2O));
    }
    let mut x = dry.mole_fractions();
    x[Species::H2O.index()] = water;
    Mixture::from_mole_fractions(x.map(|xi| xi / (1.0 + water)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn standard_dry_air_is_normalized() {
        let x = DryAir::standard().mole_fractions();
        assert!((x.iter().sum::<f64>() - 1.0).abs() < 1e-15);
        assert_eq!(x[Species::H2O.index()], 0.0);
    }

    /// The fact sheet lists a mean molecular weight of 28.97 for dry air.
    #[test]
    fn dry_air_molar_mass_matches_fact_sheet() {
        let m = DryAir::standard().molar_mass_kg_per_mol();
        assert!((m - 28.97e-3).abs() < 0.01e-3, "M = {m}");
    }

    #[test]
    fn humidity_ratio_is_recovered_from_the_mixture() {
        let w = 0.012;
        let y = humid_air(&DryAir::standard(), w).unwrap().mass_fractions();
        let water = y[Species::H2O.index()];
        assert!((water / (1.0 - water) - w).abs() < 1e-15);
    }

    #[test]
    fn co2_replacement_keeps_proportions() {
        let air = DryAir::standard().with_co2_mole_fraction(0.001).unwrap();
        let x = air.mole_fractions();
        let base = DryAir::standard().mole_fractions();
        assert!((x[Species::CO2.index()] - 0.001).abs() < 1e-15);
        let ratio = x[Species::N2.index()] / x[Species::O2.index()];
        assert!((ratio - base[Species::N2.index()] / base[Species::O2.index()]).abs() < 1e-14);
        assert!(DryAir::standard().with_co2_mole_fraction(1.0).is_err());
        assert!(humid_air(&DryAir::standard(), -0.01).is_err());
    }
}
