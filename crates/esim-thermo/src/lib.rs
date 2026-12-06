//! Ideal-gas properties of air, fuel and combustion products.
//!
//! The engine's working gas is a mixture of five species: N2, O2, Ar, CO2 and H2O. Their
//! properties come from NASA 7-coefficient polynomials, GRI-Mech 3.0 data as distributed
//! with Cantera (source record `cantera-gri30-yaml`), compiled into `src/nasa7_data.rs` by
//! `uv run esim-ref thermo`. Fresh air, the products of complete combustion, and every
//! blend of the two are such mixtures; blends represent exhaust gas recirculation and lean
//! combustion ([`WorkingGas`]).
//!
//! Energies use one reference: internal energy is zero at [`T_REF_K`], and enthalpy is
//! `h = u + R T`, so `h(T_REF) = R T_REF`. With this pairing the energy balance of an open
//! system, `d(m u)/dt = sum(mdot h) + Q`, holds without correction terms, and enthalpy
//! differences at fixed composition (compressor and turbine work) are exact. Formation
//! enthalpies are left out: chemical energy enters the engine model through the fuel's
//! heating value, so the two cannot be counted twice.
//!
//! Properties are supported from [`T_MIN_K`] to [`T_MAX_K`]. The N2 and Ar polynomials
//! start at 300 K and are extrapolated below it, which matters only for cold intake air.

mod air;
mod combustion;
mod error;
mod mixture;
mod nasa7_data;
mod species;

pub use air::{DryAir, humid_air};
pub use combustion::{Fuel, Stoichiometry, WorkingGas, burned_fraction};
pub use error::ThermoError;
pub use mixture::Mixture;
pub use species::{Atoms, N_SPECIES, Nasa7, Species};

/// Molar gas constant (J/(mol K)): the product of the Avogadro and Boltzmann constants,
/// both exact since the 2019 SI revision [src:codata-molar-gas-constant].
pub const R_UNIVERSAL_J_PER_MOL_K: f64 = 8.314_462_618_153_24;

/// Reference temperature of sensible enthalpy and internal energy (K).
pub const T_REF_K: f64 = 298.15;

/// Lowest temperature at which properties are supported (K).
pub const T_MIN_K: f64 = 200.0;

/// Highest temperature at which properties are supported (K): the upper limit of the
/// O2, CO2 and H2O polynomials.
pub const T_MAX_K: f64 = 3500.0;
