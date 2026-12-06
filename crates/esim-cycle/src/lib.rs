//! The crank-angle level of the plant (ADR 0002, `docs/design/crank-angle.md`).
//!
//! Single-zone cylinders resolved in crank angle: compression and expansion with the
//! `esim-thermo` working gas and the project's energy reference, a double Wiebe heat
//! release started by the Hardenberg–Hase ignition delay, Woschni wall heat, and valve
//! flows through lift profiles and discharge coefficients ([`Bank`]). The cylinders of a
//! bank run on one crankshaft with its firing order and the varying inertia of the
//! reciprocating masses ([`CaEngine`]), over the controller's tick with fixed substeps,
//! with per-cylinder faults (misfire, injector flow, compression loss). The tick returns
//! the integrals of every flow across the bank's boundary, so the mean-value air path
//! carries them as held streams and its conservation checks still close.
//!
//! [`steady_cycle`] runs one cylinder at imposed speed and fixed manifold states until
//! its cycle is periodic: the cycle averages the mean-value level is compared with, and
//! from which its wall-heat map is generated.

#![forbid(unsafe_code)]

pub mod combustion;
pub mod cylinder;
pub mod engine;
pub mod error;
pub mod gas;
pub mod heat;
pub mod kinematics;
pub mod rk4;
pub mod steady;
pub mod valve;

pub use combustion::{
    AUTOIGNITION_P_MIN_PA, AUTOIGNITION_T_MIN_K, HeatRelease, WIEBE_A, Wiebe,
    try_ignition_delay_deg,
};
pub use cylinder::{
    Bank, BankParams, CylPoint, CylinderFaults, Env, Ignition, Latch, NS, ReleaseSpec, Source,
};
pub use engine::{
    CaEngine, CrankMode, CylinderCycle, EngineParams, Flux, KNOT_CAPACITY, TickInputs, TickTotals,
};
pub use error::CycleError;
pub use gas::GasModel;
pub use heat::Woschni;
pub use kinematics::{SliderCrank, Travel};
pub use steady::{CycleStats, SteadyCycle, SteadySpec, steady_cycle};
pub use valve::{
    CYCLE_RAD, LIFT_SHAPE_MAX_POINTS, LiftLaw, LiftShape, Valve, ValveSpec, wrap_cycle,
};

/// Crank angles of firing top dead centre (deg) by cylinder number for a firing order
/// given as cylinder numbers (`[1, 3, 4, 2]`) at equal intervals of `720 / z` degrees.
///
/// # Errors
///
/// [`CycleError::InvalidParameter`] unless the order is a permutation of `1..=z`.
pub fn tdc_from_firing_order(order: &[usize]) -> Result<Vec<f64>, CycleError> {
    let z = order.len();
    let mut tdc = vec![f64::NAN; z];
    for (k, &c) in order.iter().enumerate() {
        if c == 0 || c > z || !tdc[c - 1].is_nan() {
            return Err(CycleError::InvalidParameter {
                name: "firing_order",
                value: c as f64,
            });
        }
        tdc[c - 1] = k as f64 * 720.0 / z as f64;
    }
    Ok(tdc)
}
