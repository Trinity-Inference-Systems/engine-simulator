//! The engine kernel core: the component graph, the assembled right-hand side, the
//! tick loop, the invariant monitor and the steady-state solve.
//!
//! This crate is the kernel core of the plant-assembly design
//! (`docs/design/plant-assembly.md`). [`build_plant`] reads the TOML engine description
//! (a topology and a [`ParameterSet`]) into the Rust builder API, where a [`PlantSpec`]
//! collects the engine description — volumes, boundaries, restrictions with optional
//! actuator and cooler, compressors, turbines, cylinder banks, shafts, crank, actuators
//! and the thermal network — in declaration order; [`PlantSpec::build`] validates the
//! graph, computes the fixed state layout, the ledger slots and the signal table, and
//! compiles the [`AirPath`]. [`Simulation`] runs the assembled plant on the controller's
//! single clock: the air path with [`esim_solve::Sdirk`] (or [`esim_solve::Rk4`] as the
//! cross-check), the thermal network with one [`esim_solve::Rk4`] step per tick fed by
//! the heat ledger, commands applied one tick late, and the invariant monitor checking
//! every tick. [`steady_state`] solves steady operating points by pseudo-transient
//! continuation, with time marching as the check.
//!
//! The parameter sets come from the Python parameter build (`tools/params`) and the
//! calibration overlays; Parquet log writers live in `esim-log`, composed scenario runs in
//! `esim-run`, and Python bindings in `esim-py`.

pub mod airpath;
pub mod description;
pub mod error;
pub mod held;
pub mod layout;
pub mod ledger;
pub mod log;
pub mod monitor;
pub mod spec;
pub mod steady;
pub mod tick;

// The shared test rigs are written against the public API under the crate name; the
// unit tests that need crate-internal hooks (A9) include them through this alias.
#[cfg(test)]
extern crate self as esim_engine;
#[cfg(test)]
#[path = "../tests/common/mod.rs"]
mod common;
#[cfg(test)]
mod ledger_tests;

pub use airpath::{AREA_CURVE_MAX, AirPath, AreaLaw, CrankMode, PlantHook};
pub use description::{BuildOptions, DescriptionError, ParameterSet, build_plant};
pub use error::{BuildError, EngineError};
pub use held::{ColdSide, CoolerHold, CylinderTick, HeldInputs};
pub use layout::{Layout, SignalTable, StateName};
pub use ledger::{Node, SlotDef, SlotRole, SlotTrio};
pub use log::{LogColumn, TruthLog};
pub use monitor::{
    CrankCheck, InvariantMonitor, Margins, ShaftCheck, ThermalCheck, TickContext, ViolationKind,
    ViolationReport,
};
pub use spec::{BoundaryKind, IntegrationSettings, Integrator, Plant, PlantSpec, SensorLocation};
pub use steady::{SteadyGuess, SteadyResult, steady_state};
pub use tick::{AftertreatmentDosing, InitialState, Simulation};
