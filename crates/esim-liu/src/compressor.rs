//! Centrifugal compressor map model, `compressor/compressor.m`.
//!
//! Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson (LiU
//! Diesel 2) and Copyright 2017 Xavier Llamas (LiU_CPgui, version 1.2,
//! 2017-12-20). Both are free software under the GNU Lesser General Public
//! License, version 3 (LGPL-3.0-or-later).
//!
//! The map interpolates between a surge line, a choke line and a speed
//! maximum with an elliptical blend; the efficiency model is the isentropic
//! enthalpy rise over the actual enthalpy rise including bearing and windage
//! losses.

use crate::params::Comp;

/// Everything [`compressor`] returns: the Matlab outputs `Wc`, `eta_c`,
/// `T_out`, `Pc` and the constraint stack `h`.
pub(crate) struct CompressorOutput {
    /// Compressed-air mass flow `Wc` (kg/s).
    pub w_c: f64,
    /// Compressor efficiency `eta_c` (-).
    pub eta_c: f64,
    /// Compressor outlet temperature `T_out` (`T_c`) (K).
    pub t_out: f64,
    /// Compressor consumed power `Pc` (`P_c`) (W).
    pub p_c: f64,
    /// Compressor constraints `h` (7 entries, feeding constraints 7-13 of the
    /// model): choke-line margin, surge-line margin, negative actual enthalpy
    /// rise, negative isentropic enthalpy rise, `eta_c - 1`, `-eta_c`,
    /// `1 - PiC`.
    pub constraints: [f64; 7],
}

/// `compressor/compressor.m`: steady-state map of a centrifugal compressor.
///
/// `p_in`, `p_out` (Pa), `t_in` (K), `omega_c` (rad/s).
///
/// Outside the valid region of the map the Matlab code silently produces
/// complex numbers (fractional powers of negative bases, square roots of
/// negative numbers); this port produces NaN for those entries instead, and
/// the NaN propagates into the returned values.
pub(crate) fn compressor(
    p_in: f64,
    p_out: f64,
    t_in: f64,
    omega_c: f64,
    param: &Comp,
) -> CompressorOutput {
    let pi_c = p_out / p_in;
    let nc_corr = (omega_c * (30.0 / std::f64::consts::PI)) / libm::sqrt(t_in / param.t_ref);
    let nc_corr_n = nc_corr / param.nc_max_map;

    // Map base functions.
    let wch_spl = param.wc_max_map
        * (param.c_wch[0]
            + param.c_wch[1] * libm::atan(param.c_wch[2] * nc_corr_n - param.c_wch[3]));
    let pich_spl = param.pi_max_map
        * (param.c_pich[0] + param.c_pich[1] * libm::pow(nc_corr_n, param.c_pich[2]));
    let wzsl_spl = param.wc_max_map * (param.c_wzs[0] * libm::pow(nc_corr_n, param.c_wzs[1]));
    let pizsl_spl =
        1.0 + (param.pi_max_map - 1.0) * (param.c_pizs[0] * libm::pow(nc_corr_n, param.c_pizs[1]));
    let cur_spl = param.c_cur[0] + param.c_cur[1] * libm::pow(nc_corr_n, param.c_cur[2]);

    // Ellipse blend between surge and choke lines.
    let wcorr = wzsl_spl
        + (wch_spl - wzsl_spl)
            * libm::pow(
                1.0 - libm::pow((pi_c - pich_spl) / (pizsl_spl - pich_spl), cur_spl),
                1.0 / cur_spl,
            );

    // Uncorrect the mass flow back to inlet conditions.
    let w_c = wcorr * (p_in / param.p_ref) / libm::sqrt(t_in / param.t_ref);

    // Efficiency model.
    let b_model = param.delta_h_max
        * (param.c_b[0] * libm::pow(nc_corr_n, 2.0) + param.c_b[1] * libm::pow(nc_corr_n, 3.0));
    let a_model = -((param.delta_h_max / param.wc_max_map)
        * (param.c_a[0] * nc_corr_n
            / libm::pow(1.0 + param.c_a[1] * libm::pow(nc_corr_n, 2.0), param.c_a[2])));
    let k_fric = 1.0
        + param.c_loss
            * (param.rho1 * libm::pow(param.d_2, 3.0) * std::f64::consts::PI / 60.0)
            * (nc_corr / wcorr);

    let d_h_act = k_fric * (b_model + a_model * wcorr);
    let delta_h_is = param.cp_air
        * param.t_ref
        * (libm::pow(pi_c, (param.gamma_air - 1.0) / param.gamma_air) - 1.0);
    let eta_c = delta_h_is / d_h_act;

    // Outlet temperature and consumed power.
    let t_out =
        t_in + (t_in / eta_c) * (libm::pow(pi_c, (param.gamma_air - 1.0) / param.gamma_air) - 1.0);
    let p_c = param.cp_air * w_c * (t_out - t_in);

    let constraints = [
        pich_spl - pi_c,
        pi_c - pizsl_spl,
        -d_h_act,
        -delta_h_is,
        eta_c - 1.0,
        -eta_c,
        1.0 - pi_c,
    ];

    CompressorOutput {
        w_c,
        eta_c,
        t_out,
        p_c,
        constraints,
    }
}
