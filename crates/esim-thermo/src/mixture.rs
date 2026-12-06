//! Ideal-gas mixtures of the working-gas species at fixed composition.

use crate::species::{N_SPECIES, Species, cp_poly, h_poly, s_poly};
use crate::{T_MAX_K, T_MIN_K, T_REF_K, ThermoError};

/// Ideal-gas mixture of the working-gas species at fixed composition.
///
/// The NASA polynomials of all species switch range at the same temperature, so the
/// mixture's mass-specific properties are themselves NASA polynomials whose coefficients
/// are `sum_i y_i R_i a_ik`, computed once at construction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mixture {
    y: [f64; N_SPECIES],
    r_j_per_kg_k: f64,
    t_mid_k: f64,
    p_ref_pa: f64,
    low: [f64; 7],
    high: [f64; 7],
    /// `low` and `high` with the constant divisions of [`h_poly`] done once:
    /// `[a0, a1/2, a2/3, a3/4, a4, a5]` (see [`h_poly_divided`]).
    h_divided: [[f64; 6]; 2],
    /// Offset that makes the internal energy zero at [`T_REF_K`]: the absolute enthalpy
    /// there minus `R T_REF` (J/kg).
    h_offset_j_per_kg: f64,
    /// Ideal mixing entropy `-sum_i y_i R_i ln x_i` (J/(kg K)).
    s_mix_j_per_kg_k: f64,
}

/// Rejects negative or non-finite fractions and sums away from one; returns the fractions
/// divided by their sum.
fn normalized(fractions: [f64; N_SPECIES]) -> Result<[f64; N_SPECIES], ThermoError> {
    for (species, &value) in Species::ALL.iter().zip(&fractions) {
        if !(value.is_finite() && value >= 0.0) {
            return Err(ThermoError::InvalidFraction {
                species: species.name(),
                value,
            });
        }
    }
    let sum: f64 = fractions.iter().sum();
    if (sum - 1.0).abs() > 1e-9 {
        return Err(ThermoError::FractionsDoNotSumToOne { sum });
    }
    Ok(fractions.map(|v| v / sum))
}

impl Mixture {
    /// Mixture of the given mass fractions, in [`Species`] index order.
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidFraction`] for a negative or non-finite fraction;
    /// [`ThermoError::FractionsDoNotSumToOne`] when the sum differs from one by more than
    /// 1e-9.
    pub fn from_mass_fractions(y: [f64; N_SPECIES]) -> Result<Self, ThermoError> {
        Ok(Self::build(normalized(y)?))
    }

    /// Mixture of the given mole fractions, in [`Species`] index order.
    ///
    /// # Errors
    ///
    /// As [`Mixture::from_mass_fractions`].
    pub fn from_mole_fractions(x: [f64; N_SPECIES]) -> Result<Self, ThermoError> {
        let x = normalized(x)?;
        Ok(Self::from_normalized_mole_fractions(x))
    }

    pub(crate) fn from_normalized_mole_fractions(x: [f64; N_SPECIES]) -> Self {
        let sum: f64 = x.iter().sum();
        let x = x.map(|v| v / sum);
        let mass: [f64; N_SPECIES] =
            std::array::from_fn(|i| x[i] * Species::ALL[i].molar_mass_kg_per_mol());
        let total: f64 = mass.iter().sum();
        Self::build(mass.map(|m| m / total))
    }

    /// A single species.
    pub fn pure(species: Species) -> Self {
        let mut y = [0.0; N_SPECIES];
        y[species.index()] = 1.0;
        Self::build(y)
    }

    fn build(y: [f64; N_SPECIES]) -> Self {
        let mut low = [0.0; 7];
        let mut high = [0.0; 7];
        let mut r_j_per_kg_k = 0.0;
        let mut mol_per_kg = 0.0;
        for species in Species::ALL {
            let yi = y[species.index()];
            let ri = species.r_j_per_kg_k();
            let poly = species.polynomials();
            for k in 0..7 {
                low[k] += yi * ri * poly.low[k];
                high[k] += yi * ri * poly.high[k];
            }
            r_j_per_kg_k += yi * ri;
            mol_per_kg += yi / species.molar_mass_kg_per_mol();
        }
        let mut s_mix_j_per_kg_k = 0.0;
        for species in Species::ALL {
            let yi = y[species.index()];
            if yi > 0.0 {
                let xi = yi / species.molar_mass_kg_per_mol() / mol_per_kg;
                if xi > 0.0 {
                    s_mix_j_per_kg_k -= yi * species.r_j_per_kg_k() * libm::log(xi);
                }
            }
        }
        let reference = Species::N2.polynomials();
        let mut mixture = Self {
            y,
            r_j_per_kg_k,
            t_mid_k: reference.t_mid_k,
            p_ref_pa: reference.p_ref_pa,
            low,
            high,
            h_divided: [low, high].map(|a| [a[0], a[1] / 2.0, a[2] / 3.0, a[3] / 4.0, a[4], a[5]]),
            h_offset_j_per_kg: 0.0,
            s_mix_j_per_kg_k,
        };
        mixture.h_offset_j_per_kg =
            h_poly(mixture.coefficients(T_REF_K), T_REF_K) - mixture.r_j_per_kg_k * T_REF_K;
        mixture
    }

    fn coefficients(&self, t_k: f64) -> &[f64; 7] {
        if t_k <= self.t_mid_k {
            &self.low
        } else {
            &self.high
        }
    }

    /// Blend of `self` and `other` with mass fraction `fraction_other` of `other`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::InvalidBlendFraction`] unless `fraction_other` lies in [0, 1].
    pub fn blend(&self, other: &Mixture, fraction_other: f64) -> Result<Self, ThermoError> {
        if !(0.0..=1.0).contains(&fraction_other) {
            return Err(ThermoError::InvalidBlendFraction(fraction_other));
        }
        Ok(Self::build(std::array::from_fn(|i| {
            (1.0 - fraction_other) * self.y[i] + fraction_other * other.y[i]
        })))
    }

    /// Mass fractions in [`Species`] index order.
    pub fn mass_fractions(&self) -> [f64; N_SPECIES] {
        self.y
    }

    /// Mole fractions in [`Species`] index order.
    pub fn mole_fractions(&self) -> [f64; N_SPECIES] {
        let mol: [f64; N_SPECIES] =
            std::array::from_fn(|i| self.y[i] / Species::ALL[i].molar_mass_kg_per_mol());
        let total: f64 = mol.iter().sum();
        mol.map(|n| n / total)
    }

    /// Mean molar mass (kg/mol).
    pub fn molar_mass_kg_per_mol(&self) -> f64 {
        crate::R_UNIVERSAL_J_PER_MOL_K / self.r_j_per_kg_k
    }

    /// Specific gas constant (J/(kg K)).
    pub fn r_j_per_kg_k(&self) -> f64 {
        self.r_j_per_kg_k
    }

    /// Specific heat at constant pressure (J/(kg K)).
    pub fn cp_j_per_kg_k(&self, t_k: f64) -> f64 {
        cp_poly(self.coefficients(t_k), t_k)
    }

    /// Specific heat at constant volume (J/(kg K)).
    pub fn cv_j_per_kg_k(&self, t_k: f64) -> f64 {
        self.cp_j_per_kg_k(t_k) - self.r_j_per_kg_k
    }

    /// Ratio of specific heats `cp/cv`.
    pub fn gamma(&self, t_k: f64) -> f64 {
        let cp = self.cp_j_per_kg_k(t_k);
        cp / (cp - self.r_j_per_kg_k)
    }

    /// Specific enthalpy `h = u + R T` (J/kg); `R T_REF` at [`T_REF_K`].
    pub fn h_j_per_kg(&self, t_k: f64) -> f64 {
        let c = &self.h_divided[if t_k <= self.t_mid_k { 0 } else { 1 }];
        h_poly_divided(c, t_k) - self.h_offset_j_per_kg
    }

    /// Specific internal energy (J/kg), zero at [`T_REF_K`].
    pub fn u_j_per_kg(&self, t_k: f64) -> f64 {
        self.h_j_per_kg(t_k) - self.r_j_per_kg_k * t_k
    }

    /// Mass-specific entropy of the unmixed species at the reference pressure,
    /// `sum_i y_i s0_i(T)` (J/(kg K)). Differences at fixed composition give isentropic
    /// states, because the mixing term cancels.
    pub fn s0_j_per_kg_k(&self, t_k: f64) -> f64 {
        s_poly(self.coefficients(t_k), t_k)
    }

    /// Mass-specific entropy of the mixture at temperature `t_k` and pressure `p_pa`,
    /// including the ideal mixing term (J/(kg K)):
    /// `s0(T) - sum_i y_i R_i ln x_i - R ln(p / p_ref)`.
    pub fn s_j_per_kg_k(&self, t_k: f64, p_pa: f64) -> f64 {
        self.s0_j_per_kg_k(t_k) + self.s_mix_j_per_kg_k
            - self.r_j_per_kg_k * libm::log(p_pa / self.p_ref_pa)
    }

    /// Temperature (K) at which the enthalpy equals `h_j_per_kg`, starting the
    /// search at `t_guess_k`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::TargetOutOfRange`] when no temperature in the supported range has
    /// that enthalpy.
    pub fn temperature_from_h(&self, h_j_per_kg: f64, t_guess_k: f64) -> Result<f64, ThermoError> {
        invert_increasing("enthalpy", h_j_per_kg, t_guess_k, |t| {
            (self.h_j_per_kg(t), self.cp_j_per_kg_k(t))
        })
    }

    /// Temperature (K) at which the internal energy equals `u_j_per_kg`, starting
    /// the search at `t_guess_k`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::TargetOutOfRange`] when no temperature in the supported range has
    /// that internal energy.
    pub fn temperature_from_u(&self, u_j_per_kg: f64, t_guess_k: f64) -> Result<f64, ThermoError> {
        invert_increasing("internal energy", u_j_per_kg, t_guess_k, |t| {
            (self.u_j_per_kg(t), self.cv_j_per_kg_k(t))
        })
    }

    /// Temperature (K) reached by isentropic compression or expansion from `t1_k` by the
    /// pressure ratio `p2/p1`, solving `s0(T2) = s0(T1) + R ln(p2/p1)`.
    ///
    /// # Errors
    ///
    /// [`ThermoError::TemperatureOutOfRange`] for `t1_k` outside the supported range;
    /// [`ThermoError::TargetOutOfRange`] for a non-positive pressure ratio or one whose
    /// end state lies outside the supported range.
    pub fn temperature_after_isentropic(
        &self,
        t1_k: f64,
        pressure_ratio: f64,
    ) -> Result<f64, ThermoError> {
        if !(T_MIN_K..=T_MAX_K).contains(&t1_k) {
            return Err(ThermoError::TemperatureOutOfRange(t1_k));
        }
        if !(pressure_ratio.is_finite() && pressure_ratio > 0.0) {
            return Err(ThermoError::TargetOutOfRange {
                property: "pressure ratio",
                target: pressure_ratio,
            });
        }
        let target = self.s0_j_per_kg_k(t1_k) + self.r_j_per_kg_k * libm::log(pressure_ratio);
        invert_increasing("entropy", target, t1_k, |t| {
            (self.s0_j_per_kg_k(t), self.cp_j_per_kg_k(t) / t)
        })
    }
}

/// [`h_poly`] on coefficients whose constant divisions are already done
/// (`[a0, a1/2, a2/3, a3/4, a4, a5]`): the same operations on the same values, so bit for
/// bit the same result, without three of its four divisions.
fn h_poly_divided(c: &[f64; 6], t: f64) -> f64 {
    c[5] + t * (c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * c[4] / 5.0))))
}

/// Temperature in [`T_MIN_K`, `T_MAX_K`] at which the increasing function `f` (returning
/// value and derivative) equals `target`: Newton steps, replaced by bisection whenever a
/// step would leave the current bracket.
pub(crate) fn invert_increasing(
    property: &'static str,
    target: f64,
    guess_k: f64,
    f: impl Fn(f64) -> (f64, f64),
) -> Result<f64, ThermoError> {
    let ends = (f(T_MIN_K).0, f(T_MAX_K).0);
    invert_increasing_within(property, target, guess_k, ends, f)
}

/// [`invert_increasing`] given `ends`, the values of `f` at [`T_MIN_K`] and [`T_MAX_K`]
/// (bit for bit what `f` returns there), so that a caller holding them saves the two
/// evaluations.
pub(crate) fn invert_increasing_within(
    property: &'static str,
    target: f64,
    guess_k: f64,
    ends: (f64, f64),
    f: impl Fn(f64) -> (f64, f64),
) -> Result<f64, ThermoError> {
    let out_of_range = ThermoError::TargetOutOfRange { property, target };
    if !target.is_finite() {
        return Err(out_of_range);
    }
    let (mut lo, mut hi) = (T_MIN_K, T_MAX_K);
    let below = ends.0 - target;
    let above = ends.1 - target;
    if !(below <= 0.0 && above >= 0.0) {
        return Err(out_of_range);
    }
    if below == 0.0 {
        return Ok(lo);
    }
    if above == 0.0 {
        return Ok(hi);
    }
    let mut t = if guess_k > lo && guess_k < hi {
        guess_k
    } else {
        0.5 * (lo + hi)
    };
    for _ in 0..200 {
        let (value, slope) = f(t);
        let residual = value - target;
        if residual == 0.0 {
            return Ok(t);
        }
        if residual > 0.0 {
            hi = t;
        } else {
            lo = t;
        }
        let mut next = t - residual / slope;
        if !(next > lo && next < hi) {
            next = 0.5 * (lo + hi);
        }
        if (next - t).abs() <= 4.0 * f64::EPSILON * t {
            return Ok(next);
        }
        t = next;
    }
    // The bracket has been halved or Newton-narrowed 200 times: it is at the resolution
    // of the floating-point numbers around the root.
    Ok(t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DryAir, Fuel, Stoichiometry, humid_air};

    fn air() -> Mixture {
        DryAir::standard().mixture()
    }

    /// Ideal-gas tables of air give cp = 1.005 kJ/(kg K) and k = 1.400 at 300 K
    /// (Cengel and Boles, Thermodynamics: An Engineering Approach, Table A-2).
    #[test]
    fn dry_air_matches_ideal_gas_tables_at_300_k() {
        let air = air();
        let cp = air.cp_j_per_kg_k(300.0);
        assert!((cp - 1005.0).abs() / 1005.0 < 2e-3, "cp = {cp}");
        assert!(
            (air.gamma(300.0) - 1.400).abs() < 1e-3,
            "gamma = {}",
            air.gamma(300.0)
        );
    }

    #[test]
    fn internal_energy_vanishes_at_reference_temperature() {
        let air = air();
        assert!(air.u_j_per_kg(T_REF_K).abs() < 1e-9);
        let rt = air.r_j_per_kg_k() * T_REF_K;
        assert!((air.h_j_per_kg(T_REF_K) - rt).abs() < 1e-9);
    }

    /// Adiabatic filling of an evacuated rigid vessel from a reservoir at `T0` ends where
    /// `u(Tf) = h(T0)`, that is `integral of cv from T0 to Tf = R T0`: about `gamma T0` for a
    /// gas with constant heat capacity. An energy reference that does not pair `u` and `h`
    /// as `h = u + R T` misses the flow work and leaves the gas near `T0`. The integral is
    /// taken independently with Simpson's rule over `cv`.
    #[test]
    fn filling_an_evacuated_vessel_matches_the_flow_work() {
        let air = air();
        let t0 = 300.0;
        let tf = air.temperature_from_u(air.h_j_per_kg(t0), t0).unwrap();
        assert!((418.0..421.0).contains(&tf), "Tf = {tf}");
        let n = 2000;
        let dt = (tf - t0) / f64::from(n);
        let mut integral = air.cv_j_per_kg_k(t0) + air.cv_j_per_kg_k(tf);
        for i in 1..n {
            let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
            integral += weight * air.cv_j_per_kg_k(t0 + f64::from(i) * dt);
        }
        integral *= dt / 3.0;
        let rt0 = air.r_j_per_kg_k() * t0;
        assert!((integral - rt0).abs() < 1e-9 * rt0, "{integral} vs {rt0}");
    }

    #[test]
    fn temperature_inversions_round_trip() {
        let air = humid_air(&DryAir::standard(), 0.01).unwrap();
        let products = Stoichiometry::new(&air, &Fuel::new(1.8, 0.0).unwrap())
            .unwrap()
            .products;
        for mixture in [air, products] {
            let mut t = 210.0;
            while t < 3490.0 {
                let h = mixture.h_j_per_kg(t);
                let u = mixture.u_j_per_kg(t);
                let from_h = mixture.temperature_from_h(h, 1000.0).unwrap();
                let from_u = mixture.temperature_from_u(u, 500.0).unwrap();
                assert!((from_h - t).abs() < 1e-9, "T = {t}: from h {from_h}");
                assert!((from_u - t).abs() < 1e-9, "T = {t}: from u {from_u}");
                t += 37.0;
            }
        }
    }

    /// With constant gamma = 1.4, compression of air from 300 K by a pressure ratio of 2.5
    /// ends at 300 * 2.5^(0.4/1.4) = 389.8 K. Variable heat capacity lowers this slightly;
    /// the exact condition is equal entropy at the two states.
    #[test]
    fn isentropic_compression_conserves_entropy() {
        let air = air();
        let t2 = air.temperature_after_isentropic(300.0, 2.5).unwrap();
        let s1 = air.s_j_per_kg_k(300.0, 1.0e5);
        let s2 = air.s_j_per_kg_k(t2, 2.5e5);
        assert!((s2 - s1).abs() < 1e-9, "entropy changed by {}", s2 - s1);
        assert!((t2 - 389.8).abs() < 1.0, "T2 = {t2}");
    }

    #[test]
    fn invalid_compositions_and_targets_are_rejected() {
        assert!(matches!(
            Mixture::from_mass_fractions([1.1, -0.1, 0.0, 0.0, 0.0]),
            Err(ThermoError::InvalidFraction { species: "O2", .. })
        ));
        assert!(matches!(
            Mixture::from_mole_fractions([0.5, 0.4, 0.0, 0.0, 0.0]),
            Err(ThermoError::FractionsDoNotSumToOne { .. })
        ));
        assert!(Mixture::from_mass_fractions([f64::NAN, 1.0, 0.0, 0.0, 0.0]).is_err());
        let air = air();
        assert!(air.temperature_from_h(1e9, 300.0).is_err());
        assert!(air.temperature_from_u(f64::NAN, 300.0).is_err());
        assert!(air.temperature_after_isentropic(100.0, 2.0).is_err());
        assert!(air.temperature_after_isentropic(300.0, 0.0).is_err());
        assert!(air.blend(&air, 1.5).is_err());
    }
}
