//! Turbocharger turbine, wastegate and mixing models from the Matlab
//! `turbine/` directory.
//!
//! Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson. These
//! files are part of LiU Diesel 2, free software under the GNU Lesser General
//! License, version 3 or later (LGPL-3.0-or-later).

use crate::misc::{psi_ohata, rad2rpm};
use crate::params::Params;

/// `turbine/correctedTurbineSpeed.m`: corrected turbine speed (rpm/K^0.5).
fn corrected_turbine_speed(w_tc: f64, t_em: f64) -> f64 {
    let n_tc = rad2rpm(w_tc);
    n_tc / libm::sqrt(t_em)
}

/// `turbine/turbinePressureRatio.m`: turbine pressure ratio `p_ats / p_em`
/// (-) (note the orientation: ambient over manifold).
fn turbine_pressure_ratio(p_ats: f64, p_em: f64) -> f64 {
    p_ats / p_em
}

/// `turbine/turbineBSR.m`: blade-speed ratio (-).
fn turbine_bsr(pi_t: f64, w_tc: f64, t_em: f64, param: &Params) -> f64 {
    param.turb.r_t * w_tc
        / libm::sqrt(2.0 * param.c_pe * t_em * (1.0 - libm::pow(pi_t, 1.0 - 1.0 / param.gamma_e)))
}

/// `turbine/correctedTurbineMassflow.m`: corrected turbine mass flow
/// (kg/s * kPa * K^-0.5) from the speed-dependent polynomial map.
fn corrected_turbine_massflow(pi_t: f64, n_t_corr: f64, param: &Params) -> f64 {
    let n_t_norm = n_t_corr / 1000.0;

    let k0 = param.turb.k0[1] * libm::pow(n_t_norm, 2.0) + param.turb.k0[0];
    let k1 = param.turb.k1[1] * n_t_norm + param.turb.k1[0];
    let k2 = param.turb.k2[2] * libm::pow(n_t_norm, 2.0)
        + param.turb.k2[1] * n_t_norm
        + param.turb.k2[0];

    k0 * libm::pow(1.0 - libm::pow(pi_t, k1), k2)
}

/// `turbine/turbineEfficiency.m`: turbine efficiency `eta_tm` (-) from the
/// blade-speed ratio, peaked at the speed-dependent optimal BSR.
fn turbine_efficiency(bsr: f64, n_tc_corr: f64, param: &Params) -> f64 {
    let n_tc_norm = n_tc_corr * 1.0e-4;
    let eta_t_max = param.turb.c_eta0
        + param.turb.c_eta1 * n_tc_norm
        + param.turb.c_eta2 * libm::pow(n_tc_norm, 2.0);
    let k_eta = param.turb.c_max0 + param.turb.c_max1 * n_tc_norm;
    let bsr_opt = param.turb.c_bsr0
        + param.turb.c_bsr1 * n_tc_norm
        + param.turb.c_bsr2 * libm::pow(n_tc_norm, 2.0);
    eta_t_max + k_eta * libm::pow(bsr - bsr_opt, 2.0)
}

/// `turbine/turbinePower.m`: turbine power times efficiency `P_t_eta_tm` (W).
fn turbine_power(w_t: f64, t_em: f64, pi_t: f64, eta_tm: f64, param: &Params) -> f64 {
    w_t * param.c_pe * t_em * eta_tm * (1.0 - libm::pow(pi_t, 1.0 - 1.0 / param.gamma_e))
}

/// `turbine/turbineOutletTemperature.m`: turbine outlet temperature `T_t` (K).
fn turbine_outlet_temperature(t_em: f64, eta_tm: f64, pi_t: f64, param: &Params) -> f64 {
    t_em - t_em * eta_tm * (1.0 - libm::pow(pi_t, (param.gamma_e - 1.0) / param.gamma_e))
}

/// The four outputs of `turbine/turbine.m`.
pub(crate) struct TurbineOutput {
    /// Turbine mass flow `W_t` (kg/s).
    pub w_t: f64,
    /// Product of turbine power and efficiency `P_t_eta_tm` (W).
    pub p_t_eta_tm: f64,
    /// Turbine efficiency `eta_tm` (-).
    pub eta_tm: f64,
    /// Turbine outlet temperature `T_t` (K).
    pub t_t: f64,
}

/// `turbine/turbine.m`: steady turbocharger turbine model.
///
/// The corrected mass-flow map takes fractional powers; for pressure ratios
/// outside its valid region Matlab produces complex values, this port NaN
/// (see [`crate::evaluate`]).
pub(crate) fn turbine(
    w_tc: f64,
    p_em: f64,
    p_ats: f64,
    t_em: f64,
    param: &Params,
) -> TurbineOutput {
    let n_t_corr = corrected_turbine_speed(w_tc, t_em);
    let pi_t = turbine_pressure_ratio(p_ats, p_em);
    let bsr = turbine_bsr(pi_t, w_tc, t_em, param);
    let w_t_corr = corrected_turbine_massflow(pi_t, n_t_corr, param);
    let w_t = crate::cylinder::decorrect_turbine_massflow(w_t_corr, p_em, t_em);
    let eta_tm = turbine_efficiency(bsr, n_t_corr, param);
    let p_t_eta_tm = turbine_power(w_t, t_em, pi_t, eta_tm, param);
    let t_t = turbine_outlet_temperature(t_em, eta_tm, pi_t, param);

    TurbineOutput {
        w_t,
        p_t_eta_tm,
        eta_tm,
        t_t,
    }
}

/// `turbine/wastegateMassflow.m`: wastegate mass flow (kg/s) (returns only
/// `W_wg`; the Matlab function also returns `Psi` and `Pi`, which the model
/// does not use).
///
/// For `Pi > 1` the Ohata function takes a square root of a negative number;
/// Matlab yields a complex value there, this port yields NaN (see
/// [`crate::evaluate`]).
pub(crate) fn wastegate_massflow(
    p_us: f64,
    p_ds: f64,
    t_em: f64,
    u_wg: f64,
    param: &Params,
) -> f64 {
    let pi = p_ds / p_us;
    let psi = psi_ohata(pi, param.gamma_e);
    p_us / libm::sqrt(param.r_e * t_em) * param.wastegate.a * param.wastegate.cd * u_wg * psi
}

/// `turbine/wastegateTurbineGasTemperatureMix.m`: temperature (K) after
/// mixing turbine-out and wastegate flows into the aftertreatment system.
pub(crate) fn wastegate_turbine_gas_temperature_mix(
    t_t: f64,
    t_em: f64,
    w_t: f64,
    w_wg: f64,
) -> f64 {
    (t_em * w_wg + t_t * w_t) / (w_t + w_wg)
}
