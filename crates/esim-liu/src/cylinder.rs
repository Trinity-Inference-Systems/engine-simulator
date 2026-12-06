//! Cylinder, fuel-system and engine-torque models from the Matlab `cylinder/`
//! directory.
//!
//! Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson. These
//! files are part of LiU Diesel 2, free software under the GNU Lesser General
//! License, version 3 or later (LGPL-3.0-or-later).

use crate::params::Params;

/// `cylinder/cylinderMassflow.m`: in-cylinder trapped-air mass flow from the
/// volumetric-efficiency speed-density relation.
pub(crate) fn cylinder_massflow(p_im: f64, t_im: f64, n_ice: f64, param: &Params) -> f64 {
    param.eta_vol * param.v_d * p_im * n_ice / (param.n_r * param.r_a * t_im * 60.0)
}

/// `cylinder/fuelMassflow.m`: fuel mass flow (kg/s) from the injected fuel
/// mass per cycle `u_f` (mg/cycle) and engine speed (rpm).
pub(crate) fn fuel_massflow(u_f: f64, n_ice: f64, param: &Params) -> f64 {
    (1.0e-6 / 60.0) * u_f * n_ice * param.n_cyl / param.n_r
}

/// `cylinder/fuelToAirEqRatio.m`: equivalence ratio `phi`.
pub(crate) fn fuel_to_air_eq_ratio(w_f: f64, w_cyl: f64, param: &Params) -> f64 {
    param.a_fs * w_f / w_cyl
}

/// The four outputs of `cylinder/indicatedEfficiency.m`.
pub(crate) struct IndicatedEfficiency {
    /// Indicated efficiency `eta_ig` (-).
    pub eta_ig: f64,
    /// Otto-cycle efficiency `eta_otto` (-).
    pub eta_otto: f64,
    /// Cylinder specific-heat ratio `gamma` (`gamma_cyl`) (-).
    pub gamma: f64,
    /// Injection-calibration efficiency `eta_cal` (signal `eta_inj`) (-).
    pub eta_cal: f64,
}

/// `cylinder/indicatedEfficiency.m`: equivalence- and speed-dependent
/// indicated efficiency.
pub(crate) fn indicated_efficiency(
    phi: f64,
    n_ice: f64,
    u_f: f64,
    param: &Params,
) -> IndicatedEfficiency {
    let gamma_cyl =
        param.c_gamma[0] + param.c_gamma[1] * phi + param.c_gamma[2] * libm::pow(phi, 2.0);

    let c_cal_1 = param.c_inj[1] + param.c_inj[2] * (n_ice / 1000.0);
    let c_cal_2 = param.c_inj[3]
        + param.c_inj[4] * (n_ice / 1000.0)
        + param.c_inj[5] * libm::pow(n_ice / 1000.0, 2.0);

    let eta_cal = c_cal_2 * libm::pow(u_f / 100.0 - c_cal_1, 2.0) + param.c_inj[0];

    let eta_otto = 1.0 - 1.0 / libm::pow(param.r_c, gamma_cyl - 1.0);
    let eta_ig = eta_cal * eta_otto;

    IndicatedEfficiency {
        eta_ig,
        eta_otto,
        gamma: gamma_cyl,
        eta_cal,
    }
}

/// `cylinder/frictionMeanEffectivePressure.m`: friction mean effective
/// pressure (Pa), bilinear in speed and fuel per cycle.
pub(crate) fn friction_mean_effective_pressure(n_ice: f64, u_f: f64, param: &Params) -> f64 {
    param.c_fric[3] * n_ice * u_f
        + param.c_fric[2] * u_f
        + param.c_fric[1] * n_ice
        + param.c_fric[0]
}

/// `cylinder/pumpMeanEffectivePressure.m`: pumping mean effective pressure
/// (Pa), linear in the manifold pressure difference.
pub(crate) fn pump_mean_effective_pressure(p_em: f64, p_im: f64, param: &Params) -> f64 {
    param.c_pmep[0] + param.c_pmep[1] * (p_em - p_im)
}

/// The submodel signals of `cylinder/engineTorque.m`.
pub(crate) struct CylinderSignals {
    /// Friction torque `M_fric` (Nm).
    pub m_fric: f64,
    /// Pumping torque `M_pump` (Nm).
    pub m_pump: f64,
    /// Indicated torque `M_ig` (Nm).
    pub m_ig: f64,
    /// Brake mean effective pressure `BMEP` (Pa).
    pub bmep: f64,
    /// Indicated mean effective pressure `IMEP` (Pa).
    pub imep: f64,
    /// Pumping mean effective pressure `PMEP` (Pa).
    pub pmep: f64,
    /// Friction mean effective pressure `FMEP` (Pa).
    pub fmep: f64,
    /// Cylinder specific-heat ratio `gamma` (-).
    pub gamma: f64,
    /// Otto-cycle efficiency `eta_otto` (-).
    pub eta_otto: f64,
    /// Injection-calibration efficiency `eta_cal` (-).
    pub eta_cal: f64,
    /// Indicated efficiency `eta_ig` (-).
    pub eta_ig: f64,
}

/// `cylinder/engineTorque.m`: engine torque (Nm) and the cylinder submodel
/// signals, from indicated, pumping and friction work.
pub(crate) fn engine_torque(
    n_ice: f64,
    p_im: f64,
    p_em: f64,
    u_f: f64,
    phi: f64,
    param: &Params,
) -> (f64, CylinderSignals) {
    let ind = indicated_efficiency(phi, n_ice, u_f, param);
    let w_ig = param.q_hv * ind.eta_ig * u_f * 1.0e-6 * param.n_cyl;
    let imep = w_ig / param.v_d;

    let fmep = friction_mean_effective_pressure(n_ice, u_f, param);
    let w_fric = param.v_d * fmep;

    let pmep = pump_mean_effective_pressure(p_em, p_im, param);
    let w_pump = param.v_d * pmep;

    let m_ice = (w_ig - w_pump - w_fric) / (4.0 * std::f64::consts::PI);
    let bmep = m_ice * 2.0 * std::f64::consts::PI * param.n_r / param.v_d;

    let signals = CylinderSignals {
        m_fric: w_fric / 4.0 / std::f64::consts::PI,
        m_pump: w_pump / 4.0 / std::f64::consts::PI,
        m_ig: w_ig / 4.0 / std::f64::consts::PI,
        bmep,
        imep,
        pmep,
        fmep,
        gamma: ind.gamma,
        eta_otto: ind.eta_otto,
        eta_cal: ind.eta_cal,
        eta_ig: ind.eta_ig,
    };

    (m_ice, signals)
}

/// `cylinder/cylinderExhaustTemperature.m`: cylinder-out gas temperature (K).
///
/// The fractional powers of positive bases are unproblematic; a negative
/// pressure ratio would make Matlab produce complex values, this port NaN.
pub(crate) fn cylinder_exhaust_temperature(
    p_im: f64,
    p_em: f64,
    t_im: f64,
    w_f: f64,
    w_a: f64,
    param: &Params,
) -> f64 {
    let q_in = w_f * param.q_hv / (w_f + w_a);
    param.eta_sc
        * libm::pow(p_em / p_im, 1.0 - 1.0 / param.gamma_air)
        * libm::pow(param.r_c, 1.0 - param.gamma_air)
        * (q_in / param.c_pa + t_im * libm::pow(param.r_c, param.gamma_air - 1.0))
}

/// `cylinder/exhaustManifoldTemperature.m`: exhaust-manifold gas temperature
/// (K), relaxing cylinder-out temperature towards ambient along the manifold.
pub(crate) fn exhaust_manifold_temperature(t_e: f64, w_f: f64, w_cyl: f64, param: &Params) -> f64 {
    param.t_amb + (t_e - param.t_amb) * libm::exp(-param.c_emh / (param.c_pe * (w_f + w_cyl)))
}

/// `cylinder/exhaustGasTemperature.m`: cylinder-out (`T_e`) and
/// exhaust-manifold (`T_em`) gas temperatures (K).
pub(crate) fn exhaust_gas_temperature(
    p_im: f64,
    p_em: f64,
    t_im: f64,
    w_f: f64,
    w_cyl: f64,
    param: &Params,
) -> (f64, f64) {
    let t_e = cylinder_exhaust_temperature(p_im, p_em, t_im, w_f, w_cyl, param);
    let t_em = exhaust_manifold_temperature(t_e, w_f, w_cyl, param);
    (t_em, t_e)
}

/// `cylinder/decorrectTurbineMassflow.m` (lives in the Matlab `cylinder/`
/// directory): scale the corrected turbine mass flow back to (kg/s).
pub(crate) fn decorrect_turbine_massflow(w_t_corr: f64, p_em: f64, t_em: f64) -> f64 {
    w_t_corr * p_em / 1.0e3 / libm::sqrt(t_em)
}
