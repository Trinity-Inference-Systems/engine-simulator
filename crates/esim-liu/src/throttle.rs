//! Throttle mass-flow model, `throttle/throttleMassflow.m`.
//!
//! Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson. This file
//! is part of LiU Diesel 2, free software under the GNU Lesser General Public
//! License, version 3 or later (LGPL-3.0-or-later).

use crate::misc::psi_ohata;
use crate::params::Params;

/// `throttle/throttleMassflow.m`: compressible flow through the throttle
/// plate using the Ohata discharge function.
///
/// Returns `(W_thr, Pi)` where `Pi = p_ds / p_us`.
///
/// For `Pi > 1` the Ohata function takes a square root of a negative number;
/// Matlab yields a complex value there, this port yields NaN (see
/// [`crate::evaluate`]).
pub(crate) fn throttle_massflow(
    p_us: f64,
    p_ds: f64,
    t_c: f64,
    u_thr: f64,
    param: &Params,
) -> (f64, f64) {
    let pi = p_ds / p_us;
    let psi = psi_ohata(pi, param.gamma_air);
    let w_thr =
        p_us / libm::sqrt(param.r_a * t_c) * param.throttle.cd * param.throttle.a * u_thr * psi;
    (w_thr, pi)
}
