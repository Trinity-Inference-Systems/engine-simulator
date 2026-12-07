//! The bench's construction of the controller parameters from an engine model; the
//! control law itself is `esim_ecu::control`.

use std::f64::consts::PI;

use esim_ecu::control::ControllerParams;

use crate::derive::{fuel_per_cycle_kg, full_load};
use crate::error::BenchError;
use crate::model::EngineModel;

/// The parameters of `model` at tick `dt_s` (s).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing parameter.
pub fn controller_params(model: &EngineModel, dt_s: f64) -> Result<ControllerParams, BenchError> {
    let n_cyl = model.s("cyl", "n_cyl")?;
    let mut curve: Vec<(f64, f64)> = full_load(model)?
        .iter()
        .map(|&(w, t, b, _)| (w, fuel_per_cycle_kg(b, t, n_cyl)))
        .collect();
    curve.push((
        model.s("controller", "low_omega_rad_per_s")?,
        fuel_per_cycle_kg(
            model.s("controller", "low_bsfc_kg_per_j")?,
            model.s("controller", "low_torque_n_m")?,
            n_cyl,
        ),
    ));
    curve.sort_by(|a, b| a.0.total_cmp(&b.0));
    let bore = model.s("cyl", "bore_m")?;
    let stroke = model.s("cyl", "stroke_m")?;
    Ok(ControllerParams {
        kp: model.s("controller", "kp_kg_s_per_rad")?,
        ki: model.s("controller", "ki_per_s")?,
        omega_low_idle: model.s("controller", "omega_low_idle_rad_per_s")?,
        omega_high_idle: model.s("controller", "omega_high_idle_rad_per_s")?,
        full_load: curve,
        lambda_smoke: model.s("controller", "lambda_smoke")?,
        afr_s: model.gas.afr_stoich(),
        c_v: [
            model.s("cyl", "c_v0")?,
            model.s("cyl", "c_v1")?,
            model.s("cyl", "c_v2")?,
        ],
        v_d_m3: n_cyl * PI / 4.0 * bore * bore * stroke,
        n_cyl,
        r_air: model.gas.r_j_per_kg_k(0.0),
        dt_s,
    })
}
