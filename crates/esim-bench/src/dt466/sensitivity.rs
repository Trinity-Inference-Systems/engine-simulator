//! Sensitivity of engine 3's validation to the entries of the assumptions file that the
//! calibration cannot fix from published data: each variation recalibrates the variant
//! with one leaf at a bound of its range and validates the result against the held-out
//! ratings (torque at the published fuel and boost).
//!
//! A variation is reached by parameter continuation from the nominal calibration: the
//! leaf moves toward its bound in steps (a quarter of the way at first, halved after a
//! step whose calibration fails, down to [`MIN_STEP_FRACTION`] of the way), each
//! calibration starting from the previous one's overlay and point states. A cold start
//! at the bound can miss the solution branch that the continuation follows; when the
//! continuation itself stops, the last value reached bounds the range where the
//! calibration has a solution.

use std::fmt::Write as _;

use crate::error::BenchError;
use crate::model::EngineModel;

use super::calibrate::{Options, WarmStart, calibrate_from};
use super::validate::{Validation, validate_from};

/// Fraction of the way from the nominal value to the bound of the first continuation
/// step.
const FIRST_STEP_FRACTION: f64 = 0.25;
/// Smallest continuation step, as a fraction of the way.
pub const MIN_STEP_FRACTION: f64 = 1.0 / 64.0;

/// One variation: an assumption's leaf set to a value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Variation {
    /// Assumption id.
    pub id: &'static str,
    /// Parameter group.
    pub group: &'static str,
    /// Leaf key.
    pub key: &'static str,
    /// The value, or the factor on the leaf's nominal value when `relative`.
    pub value: f64,
    /// `value` scales the nominal value of the leaf (a range given as a factor).
    pub relative: bool,
}

/// The variations, each at the ends of the entry's range in the assumptions file: N32
/// (full-load EGR fraction at rated and at peak torque, 0 to 0.25), N30 (rated vane
/// position), N33 (compressor flow matching), N34 (bound of the closed-vane loss), N35
/// (band of the EGR pressure-difference check), and the entries whose range the audit of
/// the assumptions changed or that the published fuel now tests: C8 (start of injection),
/// C7 (premixed fraction), K12 (exhaust valve discharge coefficient), C1 (intake valve
/// closing, 25 to 60 deg after bottom dead centre), S3 (turbine efficiency factor), A17
/// (EGR cooler effectiveness) and A44 (friction transfer, as a factor).
pub const VARIATIONS: [Variation; 27] = [
    v("N32", "controller", "egr_fraction_rated", 0.0),
    v("N32", "controller", "egr_fraction_rated", 0.25),
    v("N32", "controller", "egr_fraction_peak", 0.0),
    v("N32", "controller", "egr_fraction_peak", 0.25),
    v("N30", "turbo_base", "x_vgt_rated", 0.4),
    v("N30", "turbo_base", "x_vgt_rated", 0.6),
    v("N33", "turbo_base", "flow_match", 1.1),
    v("N33", "turbo_base", "flow_match", 1.4),
    v("N34", "turbo_base", "vgt_eta_loss_max", 0.4),
    v("N34", "turbo_base", "vgt_eta_loss_max", 0.8),
    v("N35", "controller", "egr_dp_band_pa", 1000.0),
    v("N35", "controller", "egr_dp_band_pa", 4000.0),
    v("C8", "ca", "soi_deg", -9.0),
    v("C8", "ca", "soi_deg", 2.0),
    v("C7", "ca", "wiebe_beta", 0.06),
    v("C7", "ca", "wiebe_beta", 0.15),
    v("K12", "ca", "cd_ev", 0.58),
    v("K12", "ca", "cd_ev", 0.72),
    v("C1", "ca", "ivc_deg", 565.0),
    v("C1", "ca", "ivc_deg", 600.0),
    v("S3", "turb", "s_eta_t", 1.3),
    v("A17", "egr_design", "eps", 0.7),
    v("A17", "egr_design", "eps", 0.95),
    f("A44", "crank", "a0_pa", 0.7),
    f("A44", "crank", "a0_pa", 1.3),
    f("N3", "ca", "d_iv_m", 0.97),
    f("N3", "ca", "d_ev_m", 0.97),
];

const fn v(id: &'static str, group: &'static str, key: &'static str, value: f64) -> Variation {
    Variation {
        id,
        group,
        key,
        value,
        relative: false,
    }
}

const fn f(id: &'static str, group: &'static str, key: &'static str, value: f64) -> Variation {
    Variation {
        id,
        group,
        key,
        value,
        relative: true,
    }
}

/// The outcome of one variation.
#[derive(Clone, Debug)]
pub struct Outcome {
    /// The variation.
    pub variation: Variation,
    /// The value the continuation reached: the variation's own value, or the last one
    /// whose calibration converged.
    pub reached: f64,
    /// The validation, or why the calibration or a point failed.
    pub result: Result<Validation, String>,
}

/// Recalibrates and validates `base` (parameter set without overlay) under `var` by
/// continuation from `nominal`, the calibration of `base`; each calibration runs with
/// `opts`.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf; calibration and validation errors go
/// into the outcome.
pub fn run_variation(
    base: &EngineModel,
    var: Variation,
    opts: &Options,
    nominal: &WarmStart,
) -> Result<Outcome, BenchError> {
    let mut m = base.clone();
    let v0 = m.s(var.group, var.key)?;
    let target = if var.relative {
        var.value * v0
    } else {
        var.value
    };
    let way = target - v0;
    let mut reached = v0;
    let mut step = FIRST_STEP_FRACTION * way;
    let mut warm = nominal.clone();
    let mut last = None;
    let mut failure = None;
    while reached != target {
        let next = if (target - reached).abs() <= step.abs() {
            target
        } else {
            reached + step
        };
        m.params.set_scalar(var.group, var.key, next)?;
        match calibrate_from(&m, opts, Some(&warm)) {
            Ok(cal) => {
                warm = cal.warm.clone();
                reached = next;
                last = Some(cal);
                // Lengthen the step again after a success, up to the first one.
                if (2.0 * step).abs() <= (FIRST_STEP_FRACTION * way).abs() {
                    step *= 2.0;
                }
            }
            Err(e) if (0.5 * step).abs() >= MIN_STEP_FRACTION * way.abs() => {
                step *= 0.5;
                failure = Some(e.to_string());
            }
            Err(e) => {
                failure = Some(e.to_string());
                break;
            }
        }
    }
    let result = match last {
        Some(cal) if reached == target => {
            validate_from(&m.with_overlay(&cal.overlay)?, Some(&cal.warm))
                .map_err(|e| format!("validation: {e}"))
        }
        _ => Err(format!(
            "calibration: {}",
            failure.unwrap_or_else(|| "no step converged".into())
        )),
    };
    Ok(Outcome {
        variation: var,
        reached,
        result,
    })
}

/// A Markdown table of `outcomes` against the nominal validation `nominal`: per row the
/// largest held-out deviations of torque at the published fuel and of boost with the
/// number of held-out points within each threshold, and the largest calibration
/// deviations.
#[must_use]
pub fn report(nominal: &Validation, outcomes: &[Outcome]) -> String {
    let mut s = String::new();
    let _ = writeln!(
        s,
        "| Variation | held-out max abs torque dev. (%) | held-out torque pass | held-out max abs boost dev. (%) | held-out boost pass | calibration max abs torque dev. (%) | calibration max abs boost dev. (%) |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|");
    let row = |s: &mut String, name: &str, v: &Validation| {
        let max = |cal: bool, f: &dyn Fn(&super::validate::Row) -> f64| {
            v.rows
                .iter()
                .filter(|r| r.rating.calibration == cal)
                .map(|r| f(r).abs())
                .fold(0.0, f64::max)
        };
        let held = v.rows.iter().filter(|r| !r.rating.calibration).count();
        let pass = |f: &dyn Fn(&super::validate::Row) -> bool| {
            v.rows
                .iter()
                .filter(|r| !r.rating.calibration && f(r))
                .count()
        };
        let _ = writeln!(
            s,
            "| {name} | {:.1} | {}/{held} | {:.1} | {}/{held} | {:.1} | {:.1} |",
            100.0 * max(false, &|r| r.torque_dev()),
            pass(&|r| r.torque_pass()),
            100.0 * max(false, &|r| r.boost_dev()),
            pass(&|r| r.boost_pass()),
            100.0 * max(true, &|r| r.torque_dev()),
            100.0 * max(true, &|r| r.boost_dev()),
        );
    };
    row(&mut s, "nominal", nominal);
    for o in outcomes {
        let name = format!(
            "{} {}.{} {} {}",
            o.variation.id,
            o.variation.group,
            o.variation.key,
            if o.variation.relative { "x" } else { "=" },
            o.variation.value
        );
        match &o.result {
            Ok(v) => row(&mut s, &name, v),
            Err(e) => {
                let _ = writeln!(
                    s,
                    "| {name} | no result (continuation reached {:.4}): {e} | | | | | |",
                    o.reached
                );
            }
        }
    }
    s
}
