//! Small helper functions from the Matlab `misc/` directory.
//!
//! Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson. This file
//! is part of LiU Diesel 2, free software under the GNU Lesser General Public
//! License, version 3 or later (LGPL-3.0-or-later).

use std::f64::consts::PI;

/// `misc/logisticFunction.m`: `y = L / (1 + exp(-k (x - x0)))`.
fn logistic_function(x: f64, x0: f64, l: f64, k: f64) -> f64 {
    l / (1.0 + libm::exp(-k * (x - x0)))
}

/// `misc/PsiOhata.m`: the Ohata discharge function used by both the throttle
/// and the wastegate.
///
/// For `Pi > 1` the square root of a negative number is taken; Matlab yields a
/// complex value there, this port yields NaN (see [`crate::evaluate`]).
pub(crate) fn psi_ohata(pi: f64, gamma: f64) -> f64 {
    let pi_choke = 1.0 / (gamma + 1.0);
    let psi_choke = libm::sqrt(
        (gamma + 1.0) / (2.0 * gamma)
            * (1.0 - pi_choke)
            * (pi_choke + (gamma - 1.0) / (gamma + 1.0)),
    );
    let psi_nonsat = libm::sqrt(
        (gamma + 1.0) / (2.0 * gamma) * (1.0 - pi) * (pi + (gamma - 1.0) / (gamma + 1.0)),
    );
    let sp = logistic_function(pi, pi_choke, 1.0, 80.0);
    psi_choke + sp * (psi_nonsat - psi_choke)
}

/// `misc/rad2rpm.m`: angular velocity (rad/s) to speed (rpm).
pub(crate) fn rad2rpm(rad: f64) -> f64 {
    rad * 30.0 / PI
}
