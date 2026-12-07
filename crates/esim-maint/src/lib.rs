//! Degradation coupled to the plant of engine 1 (M8, degradation design
//! `docs/design/degradation-and-maintenance.md`).
//!
//! - [`plant`]: operating stress of duty modes from steady solves with the degradation
//!   hooks applied, and the linear stress model of the fleet runs.
//! - [`calibrate`]: the wear calibration and its overlay.
//! - [`transient`]: the transient coupling on the test bench: brute force (states
//!   integrated every tick) and the multi-rate scheme (segments with frozen hooks, slow
//!   steps between them), for the check on short horizons.
//!
//! The `esim-maint` binary runs the calibration, the multi-rate check, the OEM interval
//! recovery and the fleet optimisation, and prints the tables of the M8 report.

#![forbid(unsafe_code)]

pub mod calibrate;
pub mod dpf;
pub mod error;
pub mod optimise;
pub mod plant;
pub mod report;
pub mod transient;

use std::path::Path;

use esim_engine::ParameterSet;
use esim_wear::WearParams;

pub use error::MaintError;

fn read(path: &Path) -> Result<String, MaintError> {
    std::fs::read_to_string(path).map_err(|e| MaintError::Io(format!("{}: {e}", path.display())))
}

/// The wear parameter set `<variant>.wear.toml` in `dir`, without its calibration.
///
/// # Errors
///
/// [`MaintError::Io`] or a parse error.
pub fn wear_base(dir: &Path, variant: &str) -> Result<ParameterSet, MaintError> {
    Ok(ParameterSet::from_toml(&read(
        &dir.join(format!("{variant}.wear.toml")),
    )?)?)
}

/// The wear parameter set with its calibration overlay `<variant>.wear-calibration.toml`.
///
/// # Errors
///
/// As [`wear_base`]; a missing overlay is [`MaintError::Io`].
pub fn wear_set(dir: &Path, variant: &str) -> Result<ParameterSet, MaintError> {
    let mut p = wear_base(dir, variant)?;
    p.merge_overlay(&read(
        &dir.join(format!("{variant}.wear-calibration.toml")),
    )?)?;
    Ok(p)
}

/// The calibrated wear parameters of `variant` in `dir`.
///
/// # Errors
///
/// As [`wear_set`], and the parameter checks of [`WearParams::from_params`].
pub fn wear_params(dir: &Path, variant: &str) -> Result<WearParams, MaintError> {
    Ok(WearParams::from_params(&wear_set(dir, variant)?)?)
}
