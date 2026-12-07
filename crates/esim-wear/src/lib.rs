//! Degradation and maintenance of the simulated engines (M8, degradation design
//! `docs/design/degradation-and-maintenance.md`).
//!
//! - [`model`]: the degradation states of engine 1 (oil soot, fuel, TBN and viscosity; air
//!   cleaner loading; charge air cooler, compressor, turbine and injector fouling; ring and
//!   liner wear with blow-by; bearing wear; valve seat recession and lash; coolant
//!   inhibitor), their rates from operating stress, the plant hooks they drive and their
//!   observable signatures.
//! - [`params`]: the wear parameter set and its calibration overlay.
//! - [`sim`]: the slow clock, mode-averaged rates and the stress models that couple the
//!   states back to engine performance.
//! - [`fleet`]: maintenance actions, policies and the fleet Monte Carlo.
//! - [`optimise`]: interval sweeps, the age-replacement criterion and the manufacturer's
//!   interval rule.
//!
//! The plant side (operating stress from steady solves and transient runs, the wear
//! calibration, the multi-rate check against brute force) is in `esim-maint`.

#![forbid(unsafe_code)]

pub mod dpf;
pub mod error;
pub mod fleet;
pub mod model;
pub mod optimise;
pub mod params;
pub mod sim;

pub use error::WearError;
pub use fleet::{
    CoolantPolicy, FilterPolicy, FleetDuty, FleetResult, Ledger, OilPolicy, OverhaulPolicy, Policy,
    Unit, draw_unit, simulate_fleet, simulate_unit,
};
pub use model::{Environment, Hooks, Observation, Stress, UnitFactors, WearState};
pub use params::{Duty, WearParams};
pub use sim::{LinearStress, StressModel};
