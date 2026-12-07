//! Validation of an engine against published points of several ratings (engine 2, the
//! Series 60 12.7 L: the 2000 MY CARB summary gives, per rating code, the fuel rate at peak
//! power and at peak torque). Each published point is solved at its speed with its
//! published fuel per cycle; the model's brake torque is compared with the published torque
//! (±3 %) and the BSFC, published fuel over the model's power, with the published BSFC
//! (±4 %), the thresholds of `docs/validation.md`. The role of every point (calibration,
//! held out, reported only) comes from the parameter set's `ratings` table, fixed before
//! fitting.

use esim_engine::{CrankMode, SteadyGuess};

use crate::calibrate::rated_guess;
use crate::derive::fuel_per_cycle_kg;
use crate::error::BenchError;
use crate::model::{EngineModel, Overlay};
use crate::point::{Point, PointSpec, solve_continued_or_relaxed};
use crate::validate::Role;

/// Torque threshold (fraction) of `docs/validation.md`.
pub const TORQUE_THRESHOLD: f64 = 0.03;
/// BSFC threshold (fraction) of `docs/validation.md`.
pub const BSFC_THRESHOLD: f64 = 0.04;

/// Which published point of a rating.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Rated (peak) power at its speed.
    PeakPower,
    /// Peak torque at its speed.
    PeakTorque,
}

/// One published point of one rating code and the model's result there.
#[derive(Clone, Debug, PartialEq)]
pub struct RatingRow {
    /// Engine code of the certification summary.
    pub code: u32,
    /// Peak power or peak torque.
    pub kind: Kind,
    /// Group as the summary heads it: 0 low power, 1 standard, 2 premium.
    pub group: u8,
    /// Calibration, held out or reported only.
    pub role: Role,
    /// Speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Published torque (N m).
    pub torque_pub_n_m: f64,
    /// Model torque (N m).
    pub torque_model_n_m: f64,
    /// Published BSFC (kg/J).
    pub bsfc_pub_kg_per_j: f64,
    /// Model BSFC: published fuel over the model's brake power (kg/J).
    pub bsfc_model_kg_per_j: f64,
    /// Equivalence ratio of the solved point.
    pub phi: f64,
    /// Intake manifold pressure of the solved point (Pa).
    pub p_im_pa: f64,
    /// The solved steady point.
    pub state: Point,
}

impl RatingRow {
    /// Relative torque deviation.
    #[must_use]
    pub fn torque_dev(&self) -> f64 {
        self.torque_model_n_m / self.torque_pub_n_m - 1.0
    }

    /// Relative BSFC deviation.
    #[must_use]
    pub fn bsfc_dev(&self) -> f64 {
        self.bsfc_model_kg_per_j / self.bsfc_pub_kg_per_j - 1.0
    }

    /// True when both deviations are within their thresholds.
    #[must_use]
    pub fn passes(&self) -> bool {
        self.torque_dev().abs() <= TORQUE_THRESHOLD && self.bsfc_dev().abs() <= BSFC_THRESHOLD
    }
}

/// Solves every point of the `ratings` table of `model` (calibrated) and compares it.
///
/// # Errors
///
/// [`BenchError`] for a missing table or a steady point that does not converge.
pub fn validate_ratings(model: &EngineModel) -> Result<Vec<RatingRow>, BenchError> {
    let code = model.v("ratings", "code")?;
    let kind = model.v("ratings", "kind")?;
    let group = model.v("ratings", "group")?;
    let role = model.v("ratings", "role")?;
    let w = model.v("ratings", "omega_rad_per_s")?;
    let t = model.v("ratings", "torque_n_m")?;
    let b = model.v("ratings", "bsfc_kg_per_j")?;
    let n_cyl = model.s("cyl", "n_cyl")?;
    let cond = model.conditions()?;
    let mut plant = model.plant(CrankMode::Speed, &cond)?;
    let q: Vec<f64> = (0..w.len())
        .map(|i| fuel_per_cycle_kg(b[i], t[i], n_cyl))
        .collect();
    // Distinct operating points, fastest and most fuelled first, each from its neighbour.
    let mut order: Vec<usize> = (0..w.len()).collect();
    order.sort_by(|&i, &j| w[j].total_cmp(&w[i]).then(q[j].total_cmp(&q[i])));
    let mut ov = Overlay::default();
    ov.set("comp", "s_n", model.s("comp", "s_n")?, "derived", "");
    let mut guess: Option<SteadyGuess> = Some(rated_guess(model, &ov)?);
    let mut last: Option<PointSpec> = None;
    let mut solved: Vec<(f64, f64, Point)> = Vec::new();
    let mut point_of = vec![usize::MAX; w.len()];
    for &i in &order {
        if let Some(k) = solved
            .iter()
            .position(|(ws, qs, _)| *ws == w[i] && (qs - q[i]).abs() <= 1e-12 * q[i])
        {
            point_of[i] = k;
            continue;
        }
        let spec = PointSpec {
            omega_rad_per_s: w[i],
            q_fuel_kg: q[i],
            fan_on_crank: false,
        };
        let from = last.zip(guess.clone());
        let (p, next) = solve_continued_or_relaxed(
            &mut plant,
            &spec,
            guess.as_ref(),
            from.as_ref().map(|(s, g)| (s, g)),
        )?;
        guess = Some(next);
        last = Some(spec);
        point_of[i] = solved.len();
        solved.push((w[i], q[i], p));
    }
    Ok((0..w.len())
        .map(|i| {
            let p = &solved[point_of[i]].2;
            let power = p.torque_n_m * w[i];
            RatingRow {
                code: code[i] as u32,
                kind: if kind[i] > 0.5 {
                    Kind::PeakTorque
                } else {
                    Kind::PeakPower
                },
                group: group[i] as u8,
                role: match role[i] {
                    r if r > 1.5 => Role::Reported,
                    r if r > 0.5 => Role::Calibration,
                    _ => Role::HeldOut,
                },
                omega_rad_per_s: w[i],
                torque_pub_n_m: t[i],
                torque_model_n_m: p.torque_n_m,
                bsfc_pub_kg_per_j: b[i],
                bsfc_model_kg_per_j: b[i] * t[i] * w[i] / power,
                phi: p.phi,
                p_im_pa: p.p_im_pa,
                state: p.clone(),
            }
        })
        .collect())
}

/// What one variation of the rating-point sensitivity study gives.
#[derive(Clone, Debug, PartialEq)]
pub struct RatingSensitivity {
    /// Assumption id.
    pub id: &'static str,
    /// What changes.
    pub label: &'static str,
    /// Largest held-out torque deviation of the standard-power group (fraction, signed).
    pub worst_standard: f64,
    /// Largest held-out torque deviation of the premium group (fraction, signed).
    pub worst_premium: f64,
    /// Held-out rows outside a threshold.
    pub failing: usize,
    /// Largest efficiency factor over 1200–2100 rpm.
    pub eta_cal_max: f64,
    /// Fired friction over brake plus friction power at the reference rated point.
    pub friction_share: f64,
}

/// A variation of the study: its id, label and change to the base parameters.
pub type RatingVariation = (
    &'static str,
    &'static str,
    fn(&mut esim_engine::ParameterSet) -> Result<(), BenchError>,
);

/// The variations of engine 2's study, nominal first: both ends of every range the
/// assumption audit set or changed on a quantity that enters the rating points, and the
/// transfer ranges of the maker's turbocharger map (D10, D16-D18, S3).
#[must_use]
pub fn rating_variations() -> Vec<RatingVariation> {
    vec![
        ("nominal", "as calibrated", |_| Ok(())),
        ("D3", "compression ratio 15.0", |p| {
            Ok(p.set_scalar("cyl", "r_c", 15.0)?)
        }),
        ("E9", "turbine optimal BSR 0.60", |p| {
            Ok(p.set_scalar("turb", "bsr_opt0", 0.60)?)
        }),
        ("D6", "friction constant a0 -160 kPa", |p| {
            Ok(p.set_scalar("crank", "a0_pa", -160.0e3)?)
        }),
        ("D6", "friction constant a0 -100 kPa", |p| {
            Ok(p.set_scalar("crank", "a0_pa", -100.0e3)?)
        }),
        ("D9", "design air flow x0.9", |p| {
            let v = p.scalar("rated", "vdot_air_m3_per_s")?;
            p.set_scalar("rated", "vdot_air_m3_per_s", 0.9 * v)?;
            if let Ok(q) = p.scalar("rated", "q_cac_w") {
                p.set_scalar("rated", "q_cac_w", 0.9 * q)?;
            }
            Ok(())
        }),
        ("D16", "compressor flow factor 0.97", |p| {
            Ok(p.set_scalar("comp", "s_w", 0.97)?)
        }),
        ("D16", "compressor flow factor 1.03", |p| {
            Ok(p.set_scalar("comp", "s_w", 1.03)?)
        }),
        ("D17", "compressor pressure-ratio factor 0.98", |p| {
            Ok(p.set_scalar("comp", "s_pi", 0.98)?)
        }),
        ("D17", "compressor pressure-ratio factor 1.02", |p| {
            Ok(p.set_scalar("comp", "s_pi", 1.02)?)
        }),
        ("D10", "compressor efficiency factor 0.96", |p| {
            Ok(p.set_scalar("comp", "s_eta", 0.96)?)
        }),
        ("D10", "compressor efficiency factor 1.02", |p| {
            Ok(p.set_scalar("comp", "s_eta", 1.02)?)
        }),
        ("D18", "turbine flow factor 0.95", |p| {
            Ok(p.set_scalar("turb", "s_w_t", 0.95)?)
        }),
        ("D18", "turbine flow factor 1.06", |p| {
            Ok(p.set_scalar("turb", "s_w_t", 1.06)?)
        }),
        ("S3", "turbine efficiency factor 0.93 (69 % peak)", |p| {
            Ok(p.set_scalar("turb", "s_eta_t", 0.93)?)
        }),
        ("E14", "wastegate area factor 0.5", |p| {
            Ok(p.set_scalar("turbo_base", "wg_area_factor", 0.5)?)
        }),
        ("E14", "wastegate area factor 2.0", |p| {
            Ok(p.set_scalar("turbo_base", "wg_area_factor", 2.0)?)
        }),
        ("E15", "wastegate actuator span 10 kPa", |p| {
            Ok(p.set_scalar("wg_reg", "p_span_pa", 10.0e3)?)
        }),
        ("E15", "wastegate actuator span 40 kPa", |p| {
            Ok(p.set_scalar("wg_reg", "p_span_pa", 40.0e3)?)
        }),
        ("D2", "no test intake restriction or back pressure", |p| {
            p.set_scalar("conditions", "dp_intake_pa", 0.0)?;
            Ok(p.set_scalar("conditions", "dp_exhaust_pa", 0.0)?)
        }),
        ("C8", "start of injection 9 deg before TDC", |p| {
            Ok(p.set_scalar("ca", "soi_deg", -9.0)?)
        }),
        ("C8", "start of injection at TDC", |p| {
            Ok(p.set_scalar("ca", "soi_deg", 0.0)?)
        }),
        ("C7", "premixed fraction 0.06", |p| {
            Ok(p.set_scalar("ca", "wiebe_beta", 0.06)?)
        }),
        ("C7", "premixed fraction 0.15", |p| {
            Ok(p.set_scalar("ca", "wiebe_beta", 0.15)?)
        }),
        ("C9", "cetane number 43", |p| {
            Ok(p.set_scalar("ca", "cetane", 43.0)?)
        }),
        ("C9", "cetane number 49", |p| {
            Ok(p.set_scalar("ca", "cetane", 49.0)?)
        }),
        ("K12", "exhaust valve discharge coefficient 0.58", |p| {
            Ok(p.set_scalar("ca", "cd_ev", 0.58)?)
        }),
        ("K12", "exhaust valve discharge coefficient 0.72", |p| {
            Ok(p.set_scalar("ca", "cd_ev", 0.72)?)
        }),
        (
            "C1",
            "intake closing and exhaust opening 25 deg from BDC",
            |p| {
                p.set_scalar("ca", "ivc_deg", 540.0 + 25.0)?;
                Ok(p.set_scalar("ca", "evo_deg", 180.0 - 25.0)?)
            },
        ),
        (
            "C1",
            "intake closing and exhaust opening 60 deg from BDC",
            |p| {
                p.set_scalar("ca", "ivc_deg", 540.0 + 60.0)?;
                Ok(p.set_scalar("ca", "evo_deg", 180.0 - 60.0)?)
            },
        ),
        ("K2", "lower heating value 42.4 MJ/kg", |p| {
            Ok(p.set_scalar("cyl", "lhv_j_per_kg", 42.4e6)?)
        }),
        ("K2", "lower heating value 43.0 MJ/kg", |p| {
            Ok(p.set_scalar("cyl", "lhv_j_per_kg", 43.0e6)?)
        }),
        ("A39", "friction viscosity exponent 0.24", |p| {
            Ok(p.set_scalar("crank", "n_v", 0.24)?)
        }),
        ("A39", "friction viscosity exponent 0.5", |p| {
            Ok(p.set_scalar("crank", "n_v", 0.5)?)
        }),
        ("D7", "oil viscosity 95 and 12.5 cSt", |p| {
            p.set_scalar("crank", "nu_a_m2_per_s", 95.0e-6)?;
            Ok(p.set_scalar("crank", "nu_b_m2_per_s", 12.5e-6)?)
        }),
        ("D7", "oil viscosity 115 and 16.3 cSt", |p| {
            p.set_scalar("crank", "nu_a_m2_per_s", 115.0e-6)?;
            Ok(p.set_scalar("crank", "nu_b_m2_per_s", 16.3e-6)?)
        }),
    ]
}

/// Applies `v` to `base` (no overlay), recalibrates and validates the rating points.
///
/// # Errors
///
/// [`BenchError`] when the calibration or a steady point fails.
pub fn rating_sensitivity(
    base: &EngineModel,
    v: &RatingVariation,
) -> Result<RatingSensitivity, BenchError> {
    use crate::calibrate::{CalibrationOptions, calibrate};
    let mut m = base.clone();
    (v.2)(&mut m.params)?;
    let cal = calibrate(&m, &CalibrationOptions::default())?;
    let model = m.with_overlay(&cal.overlay)?;
    let rows = validate_ratings(&model)?;
    let worst = |g: u8| {
        rows.iter()
            .filter(|r| r.group == g && (g != 1 || r.role == Role::HeldOut))
            .map(RatingRow::torque_dev)
            .fold(0.0, |a: f64, b| if b.abs() > a.abs() { b } else { a })
    };
    let c = [
        model.s("cyl", "c_0")?,
        model.s("cyl", "c_n1")?,
        model.s("cyl", "c_n2")?,
    ];
    let eta_cal_max = (12..=21)
        .map(|i| {
            let x = f64::from(i) / 10.0;
            c[0] + c[1] * x + c[2] * x * x
        })
        .fold(f64::NEG_INFINITY, f64::max);
    let rated = rows
        .iter()
        .find(|r| r.code == 1167 && r.kind == Kind::PeakPower)
        .ok_or_else(|| BenchError::Derivation("no reference rated point".into()))?;
    let p = &rated.state;
    Ok(RatingSensitivity {
        id: v.0,
        label: v.1,
        worst_standard: worst(1),
        worst_premium: worst(2),
        failing: rows
            .iter()
            .filter(|r| r.role == Role::HeldOut && !r.passes())
            .count(),
        eta_cal_max,
        friction_share: p.p_fric_w / (p.power_w + p.p_fric_w),
    })
}
