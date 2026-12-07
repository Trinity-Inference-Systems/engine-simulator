//! The Interim Tier 4 PWX variant (`deere-4045-it4-below-130kw`): engine 1's air path with
//! cooled EGR, an exhaust throttle and the exhaust filter (DOC and DPF), calibrated by
//! engine 1's procedure ([`crate::calibrate()`]) on curve 4045HFC92_C and validated at the
//! rated points of the eleven held-out curves of the same engine (`ratings` group).
//!
//! Every steady point here holds the actuator commands it names: EGR valve (0 closed, 1
//! open) and exhaust throttle (0 open, 1 at its most closed position), with the EGR
//! cooler's coolant flow the stated fraction of the pump flow.

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::path::PathBuf;

use esim_engine::description::LeafValue;
use esim_engine::{CrankMode, Plant, SteadyGuess};

use crate::derive::fuel_per_cycle_kg;
use crate::error::BenchError;
use crate::model::{EngineModel, Overlay, engine_dir};
use crate::point::{Point, PointSpec, solve_continued, solve_continued_or_relaxed};

/// Variant id of the IT4 PWX model.
pub const VARIANT: &str = "deere-4045-it4-below-130kw";

/// Curve letters of the `ratings` group, in order.
pub const CURVES: [char; 12] = ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L'];

/// Thresholds of `docs/validation.md`: boost and intake air flow (relative), torque
/// (relative), exhaust temperature (K), heat rejection (relative).
pub const THRESHOLDS: Thresholds = Thresholds {
    boost: 0.05,
    air: 0.05,
    torque: 0.03,
    t_exh_k: 40.0,
    q_rej: 0.10,
};

/// Acceptance thresholds of one rated-point comparison.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thresholds {
    /// Boost (absolute intake manifold pressure), relative.
    pub boost: f64,
    /// Intake air flow, relative.
    pub air: f64,
    /// Torque at the published fuel, relative.
    pub torque: f64,
    /// Exhaust (turbine outlet) temperature (K).
    pub t_exh_k: f64,
    /// Heat rejection to coolant, relative.
    pub q_rej: f64,
}

/// The model directory of the IT4 variant.
#[must_use]
pub fn dir() -> PathBuf {
    engine_dir("deere-4045")
}

/// The calibrated IT4 model.
///
/// # Errors
///
/// As [`EngineModel::load`].
pub fn model() -> Result<EngineModel, BenchError> {
    EngineModel::load(&dir(), VARIANT)
}

/// One published rated point (`ratings` group), SI.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rating {
    /// Curve letter (4045HFC92_A to _L).
    pub curve: char,
    /// Rated speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Rated torque (N m).
    pub torque_n_m: f64,
    /// Rated BSFC (kg/J).
    pub bsfc_kg_per_j: f64,
    /// Intake manifold pressure, absolute (Pa).
    pub p_im_pa: f64,
    /// Air mass flow (kg/s).
    pub w_air_kg_per_s: f64,
    /// Fuel consumption (kg/s).
    pub w_fuel_kg_per_s: f64,
    /// Exhaust temperature (K).
    pub t_exh_k: f64,
    /// Compressor outlet temperature at 25 degC ambient (K).
    pub t_co_k: f64,
    /// Clean exhaust filter pressure drop (Pa).
    pub dp_filter_pa: f64,
    /// Exhaust filter size code.
    pub filter_size: f64,
    /// Heat rejection to coolant (W).
    pub q_rej_w: f64,
    /// True for the calibration curve.
    pub calibration: bool,
}

/// The twelve rated points of the parameter set.
///
/// # Errors
///
/// [`BenchError`] for a missing or short `ratings` leaf.
pub fn ratings(m: &EngineModel) -> Result<Vec<Rating>, BenchError> {
    let col = |k: &str| -> Result<Vec<f64>, BenchError> {
        let v = m.v("ratings", k)?;
        if v.len() == CURVES.len() {
            Ok(v)
        } else {
            Err(BenchError::Derivation(format!(
                "ratings.{k}: {} values, not {}",
                v.len(),
                CURVES.len()
            )))
        }
    };
    let (w, tq, b, p, wa, wf) = (
        col("omega_rad_per_s")?,
        col("torque_n_m")?,
        col("bsfc_kg_per_j")?,
        col("p_im_pa")?,
        col("w_air_kg_per_s")?,
        col("w_fuel_kg_per_s")?,
    );
    let (te, tc, dp, sz, q, cal) = (
        col("t_exh_k")?,
        col("t_co_k")?,
        col("dp_filter_pa")?,
        col("filter_size")?,
        col("q_rej_w")?,
        col("calibration")?,
    );
    Ok((0..CURVES.len())
        .map(|i| Rating {
            curve: CURVES[i],
            omega_rad_per_s: w[i],
            torque_n_m: tq[i],
            bsfc_kg_per_j: b[i],
            p_im_pa: p[i],
            w_air_kg_per_s: wa[i],
            w_fuel_kg_per_s: wf[i],
            t_exh_k: te[i],
            t_co_k: tc[i],
            dp_filter_pa: dp[i],
            filter_size: sz[i],
            q_rej_w: q[i],
            calibration: cal[i] > 0.5,
        })
        .collect())
}

/// The plant in speed mode at the test conditions.
///
/// # Errors
///
/// As [`EngineModel::plant`].
pub fn plant(m: &EngineModel) -> Result<Plant, BenchError> {
    m.plant(CrankMode::Speed, &m.conditions()?)
}

/// A steady point with the IT4 quantities engine 1's [`Point`] does not carry.
#[derive(Clone, Debug, PartialEq)]
pub struct It4Point {
    /// Engine 1's quantities.
    pub point: Point,
    /// EGR flow (kg/s); negative when reversed.
    pub w_egr_kg_per_s: f64,
    /// EGR fraction of the cylinder charge: EGR flow over air plus EGR flow.
    pub egr_fraction: f64,
    /// Exhaust filter inlet pressure (Pa).
    pub p_tt_pa: f64,
    /// Exhaust filter outlet pressure (Pa).
    pub p_fo_pa: f64,
    /// Exhaust filter inlet temperature (K).
    pub t_tt_k: f64,
    /// EGR cooler duty (W), part of the heat rejection to coolant.
    pub q_egr_w: f64,
    /// EGR valve and exhaust throttle commands held.
    pub commands: [f64; 2],
}

impl It4Point {
    /// Exhaust filter pressure drop (Pa).
    #[must_use]
    pub fn dp_filter_pa(&self) -> f64 {
        self.p_tt_pa - self.p_fo_pa
    }
}

fn sig(plant: &Plant, name: &str) -> Result<f64, BenchError> {
    plant
        .air
        .signal_index(name)
        .map(|i| plant.air.signals()[i])
        .ok_or_else(|| BenchError::Derivation(format!("no signal {name}")))
}

/// Holds the actuator commands and the EGR cooler's coolant flow of `plant` for speed
/// `omega` (rad/s).
///
/// # Errors
///
/// [`BenchError`] for a plant without a thermal network or a missing leaf.
pub fn hold(
    m: &EngineModel,
    plant: &mut Plant,
    omega: f64,
    commands: [f64; 2],
) -> Result<(), BenchError> {
    let thermal = plant
        .thermal_params
        .ok_or_else(|| BenchError::Derivation("the bench needs a thermal network".into()))?;
    plant.air.held_mut().commands.copy_from_slice(&commands);
    let n_rpm = omega.max(0.0) * 30.0 / PI;
    let mdot_c = m.s("egr_design", "coolant_fraction")? * thermal.pump.mdot_kg_per_s(n_rpm);
    let cp_c = thermal.coolant.cp_j_per_kg_k(thermal.thermostat.t_full_k);
    for i in 0..plant.air.coolant_cooler_holds().len() {
        let h = plant.air.coolant_cooler_holds()[i];
        let c = &mut plant.air.held_mut().coolers[h];
        c.mdot_kg_per_s = mdot_c;
        c.cp_j_per_kg_k = cp_c;
    }
    Ok(())
}

/// Solves the steady point `spec` with `commands` held, from `guess`, walking from `from`
/// when the direct solve fails.
///
/// # Errors
///
/// As [`solve_continued`].
pub fn solve(
    m: &EngineModel,
    plant: &mut Plant,
    spec: &PointSpec,
    commands: [f64; 2],
    guess: Option<&SteadyGuess>,
    from: Option<(&PointSpec, &SteadyGuess)>,
) -> Result<(It4Point, SteadyGuess), BenchError> {
    hold(m, plant, spec.omega_rad_per_s, commands)?;
    let (point, next) = solve_continued(plant, spec, guess, from)?;
    Ok((it4_point(plant, point, commands)?, next))
}

/// The IT4 quantities of the plant's current solution `point`.
fn it4_point(plant: &Plant, point: Point, commands: [f64; 2]) -> Result<It4Point, BenchError> {
    let w_egr = sig(plant, "egr.mdot_kg_per_s")?;
    Ok(It4Point {
        egr_fraction: w_egr / (point.w_air_kg_per_s + w_egr),
        w_egr_kg_per_s: w_egr,
        p_tt_pa: sig(plant, "tt.p_pa")?,
        p_fo_pa: sig(plant, "fo.p_pa")?,
        t_tt_k: sig(plant, "tt.t_k")?,
        q_egr_w: sig(plant, "egr.q_w")?,
        commands,
        point,
    })
}

/// One rated-point comparison.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    /// The published point.
    pub rating: Rating,
    /// The model at the published speed and fuel.
    pub model: It4Point,
}

impl Row {
    /// Relative deviation of `model` from `published`.
    fn rel(model: f64, published: f64) -> f64 {
        (model - published) / published
    }

    /// Boost (absolute manifold pressure) deviation, relative.
    #[must_use]
    pub fn boost_dev(&self) -> f64 {
        Self::rel(self.model.point.p_im_pa, self.rating.p_im_pa)
    }

    /// Air flow deviation, relative.
    #[must_use]
    pub fn air_dev(&self) -> f64 {
        Self::rel(self.model.point.w_air_kg_per_s, self.rating.w_air_kg_per_s)
    }

    /// Torque deviation at the published fuel, relative.
    #[must_use]
    pub fn torque_dev(&self) -> f64 {
        Self::rel(self.model.point.torque_n_m, self.rating.torque_n_m)
    }

    /// Exhaust temperature deviation (K): the turbine outlet against the published value.
    #[must_use]
    pub fn t_exh_dev_k(&self) -> f64 {
        self.model.point.t_to_k - self.rating.t_exh_k
    }

    /// Compressor outlet temperature deviation (K).
    #[must_use]
    pub fn t_co_dev_k(&self) -> f64 {
        self.model.point.t_co_k - self.rating.t_co_k
    }

    /// Heat rejection deviation (engine and EGR cooler), relative.
    #[must_use]
    pub fn q_rej_dev(&self) -> f64 {
        Self::rel(self.model.point.q_rej_w, self.rating.q_rej_w)
    }

    /// Exhaust filter drop deviation, relative.
    #[must_use]
    pub fn dp_filter_dev(&self) -> f64 {
        Self::rel(self.model.dp_filter_pa(), self.rating.dp_filter_pa)
    }

    /// Whether boost, air flow, torque, exhaust temperature and heat rejection are inside `t`.
    #[must_use]
    pub fn passes(&self, t: &Thresholds) -> bool {
        self.boost_dev().abs() <= t.boost
            && self.air_dev().abs() <= t.air
            && self.torque_dev().abs() <= t.torque
            && self.t_exh_dev_k().abs() <= t.t_exh_k
            && self.q_rej_dev().abs() <= t.q_rej
    }
}

/// Tolerance (K) on the dyno test-cell charge-air cooler outlet temperature regulation.
const DYNO_CAC_TOL_K: f64 = 0.05;
/// Maximum outer iterations adjusting the test-cell CAC effectiveness to hold
/// `rated.t_cac_out_max_k` (Deere test-cell rating condition, Intro p.10).
const DYNO_CAC_ITER: usize = 10;

/// Solves `spec` at target EGR fraction `target_egr` with the dyno test-cell charge-air
/// cooler regulated to the calibration sheet's standard outlet temperature
/// `rated.t_cac_out_max_k` (56 degC at 25 degC ambient, `deere-engine-performance-curves-intro-2015`
/// p.10). Uses only the model's own predicted compressor and cooler outlet temperatures (no
/// held-out data).
fn solve_at_dyno_cac(
    m: &EngineModel,
    spec: &PointSpec,
    guess0: Option<&SteadyGuess>,
    from: Option<(&PointSpec, &SteadyGuess)>,
    target_egr: f64,
    s_init: f64,
    t_cac_target_k: f64,
) -> Result<(It4Point, SteadyGuess), BenchError> {
    let t_amb_k = m.conditions()?.t_amb_k;
    let mut mr = m.clone();
    let mut eps = m.s("cac_hx", "eps")?;
    let mut g = guess0.cloned();
    let mut s = s_init;
    let mut first = true;
    for _ in 0..DYNO_CAC_ITER {
        if let Some(leaf) = mr
            .params
            .groups
            .get_mut("cac_hx")
            .and_then(|grp| grp.leaves.get_mut("eps"))
        {
            leaf.value = LeafValue::Scalar(eps);
        }
        let mut pl = plant(&mr)?;
        let e = solve_egr(
            &mr,
            &mut pl,
            spec,
            g.as_ref(),
            if first { from } else { None },
            target_egr,
            s,
        )?;
        first = false;
        let err_k = e.point.t_cac_out_k - t_cac_target_k;
        s = e.u + e.u_thr;
        let dt_avail = (e.point.t_co_k - t_amb_k).max(10.0);
        let p = it4_point(&pl, e.point, [e.u, e.u_thr])?;
        g = Some(e.guess);
        if err_k.abs() <= DYNO_CAC_TOL_K {
            return Ok((p, g.unwrap_or_default()));
        }
        let next_eps = (eps + 0.85 * err_k / dt_avail).clamp(0.25, 0.96);
        if (next_eps - eps).abs() < 1e-6 {
            return Err(BenchError::Derivation(format!(
                "IT4 dyno CAC regulation clamped at eps={eps:.4} with residual {err_k:+.2} K \
                 (target {t_cac_target_k:.2} K, tol {DYNO_CAC_TOL_K:.2} K)"
            )));
        }
        eps = next_eps;
    }
    if let Some(leaf) = mr
        .params
        .groups
        .get_mut("cac_hx")
        .and_then(|grp| grp.leaves.get_mut("eps"))
    {
        leaf.value = LeafValue::Scalar(eps);
    }
    let mut pl = plant(&mr)?;
    let e = solve_egr(&mr, &mut pl, spec, g.as_ref(), None, target_egr, s)?;
    let err_k = e.point.t_cac_out_k - t_cac_target_k;
    if err_k.abs() > DYNO_CAC_TOL_K {
        return Err(BenchError::Derivation(format!(
            "IT4 dyno CAC regulation did not converge after {DYNO_CAC_ITER} iterations \
             (eps={eps:.4}, residual {err_k:+.2} K, target {t_cac_target_k:.2} K, tol {DYNO_CAC_TOL_K:.2} K)"
        )));
    }
    let p = it4_point(&pl, e.point, [e.u, e.u_thr])?;
    Ok((p, e.guess))
}

/// The model at every rated point: published speed, fuel per cycle from the published
/// BSFC and torque, split-range EGR valve and exhaust throttle holding the full-load EGR
/// fraction of I6 at that speed scaled by `egr_scale` (1 nominal, 0 without EGR; with no
/// targets in the set, the valve stays closed), and the dyno test-cell charge-air cooler
/// regulated to the calibration sheet's standard outlet temperature `rated.t_cac_out_max_k`
/// (56 degC at 25 degC ambient, `deere-engine-performance-curves-intro-2015` p.10).
///
/// # Errors
///
/// [`BenchError`] for a steady point that does not converge.
pub fn validate_with(m: &EngineModel, egr_scale: f64) -> Result<Vec<Row>, BenchError> {
    let rs = ratings(m)?;
    let n_cyl = m.s("cyl", "n_cyl")?;
    let egr = EgrTargets::of(m)?;
    let t_cac_target_k = m.s("rated", "t_cac_out_max_k").ok();
    let mut pl = plant(m)?;
    let cal = rs
        .iter()
        .position(|r| r.calibration)
        .ok_or_else(|| BenchError::Derivation("no calibration curve".into()))?;
    let spec_of = |r: &Rating| PointSpec {
        omega_rad_per_s: r.omega_rad_per_s,
        q_fuel_kg: fuel_per_cycle_kg(r.bsfc_kg_per_j, r.torque_n_m, n_cyl),
        fan_on_crank: false,
    };
    let target = |w: f64| egr.map_or(0.0, |e| egr_scale * e.fraction(w));
    let guess0 = crate::calibrate::rated_guess(m, &Overlay::default())?;
    let s0 = spec_of(&rs[cal]);
    let mut sol = |s: &PointSpec,
                   g: Option<&SteadyGuess>,
                   from: Option<(&PointSpec, &SteadyGuess)>,
                   s_init: f64|
     -> Result<(It4Point, SteadyGuess), BenchError> {
        if let Some(t_cac) = t_cac_target_k {
            solve_at_dyno_cac(m, s, g, from, target(s.omega_rad_per_s), s_init, t_cac)
        } else {
            let e = solve_egr(m, &mut pl, s, g, from, target(s.omega_rad_per_s), s_init)?;
            let p = it4_point(&pl, e.point, [e.u, e.u_thr])?;
            Ok((p, e.guess))
        }
    };
    let (p0, g0) = sol(&s0, Some(&guess0), None, 0.0)?;
    let s_cal = p0.commands[0] + p0.commands[1];
    let mut rows = Vec::with_capacity(rs.len());
    for r in &rs {
        let model = if r.calibration {
            p0.clone()
        } else {
            let s = spec_of(r);
            sol(&s, Some(&g0), Some((&s0, &g0)), s_cal)?.0
        };
        rows.push(Row { rating: *r, model });
    }
    Ok(rows)
}

/// [`validate_with`] at the nominal EGR targets.
///
/// # Errors
///
/// As [`validate_with`].
pub fn validate(m: &EngineModel) -> Result<Vec<Row>, BenchError> {
    validate_with(m, 1.0)
}

/// The rated-point table in Markdown.
#[must_use]
pub fn report(rows: &[Row]) -> String {
    let mut s = String::from(
        "| Curve | Role | Speed rpm | Torque pub / model N m | Boost pub / model kPa abs | Air pub / model kg/h | T exh pub / model degC | T co pub / model degC | Heat to coolant pub / model kW | Filter drop pub / model kPa (size) | Pass |\n\
         |---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    for r in rows {
        let a = &r.rating;
        let p = &r.model.point;
        let _ = writeln!(
            s,
            "| {} | {} | {:.0} | {:.0} / {:.1} ({:+.1} %) | {:.0} / {:.1} ({:+.1} %) | {:.0} / {:.1} ({:+.1} %) | {:.0} / {:.0} ({:+.0} K) | {:.0} / {:.0} ({:+.0} K) | {:.0} / {:.1} ({:+.0} %) | {:.1} / {:.2} ({}) | {} |",
            a.curve,
            if a.calibration {
                "calibration"
            } else {
                "held out"
            },
            a.omega_rad_per_s * 30.0 / PI,
            a.torque_n_m,
            p.torque_n_m,
            100.0 * r.torque_dev(),
            a.p_im_pa / 1e3,
            p.p_im_pa / 1e3,
            100.0 * r.boost_dev(),
            a.w_air_kg_per_s * 3600.0,
            p.w_air_kg_per_s * 3600.0,
            100.0 * r.air_dev(),
            a.t_exh_k - 273.15,
            p.t_to_k - 273.15,
            r.t_exh_dev_k(),
            a.t_co_k - 273.15,
            p.t_co_k - 273.15,
            r.t_co_dev_k(),
            a.q_rej_w / 1e3,
            r.model.point.q_rej_w / 1e3,
            100.0 * r.q_rej_dev(),
            a.dp_filter_pa / 1e3,
            r.model.dp_filter_pa() / 1e3,
            a.filter_size,
            if r.passes(&THRESHOLDS) {
                "pass"
            } else {
                "fail"
            },
        );
    }
    s
}

/// One point of an exhaust-throttle sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepPoint {
    /// Exhaust throttle command.
    pub throttle: f64,
    /// The steady point.
    pub point: It4Point,
}

/// Steady points at speed `omega` (rad/s) and fuel `q` (kg per cylinder and cycle) with
/// the EGR valve at `u_egr` and the exhaust throttle at each command of `throttle`, each
/// walked from the previous one.
///
/// # Errors
///
/// [`BenchError`] for a steady point that does not converge.
pub fn throttle_sweep(
    m: &EngineModel,
    omega: f64,
    q: f64,
    u_egr: f64,
    throttle: &[f64],
) -> Result<Vec<SweepPoint>, BenchError> {
    let mut plant = plant(m)?;
    let rs = ratings(m)?;
    let n_cyl = m.s("cyl", "n_cyl")?;
    let cal = rs
        .iter()
        .find(|r| r.calibration)
        .ok_or_else(|| BenchError::Derivation("no calibration curve".into()))?;
    let s0 = PointSpec {
        omega_rad_per_s: cal.omega_rad_per_s,
        q_fuel_kg: fuel_per_cycle_kg(cal.bsfc_kg_per_j, cal.torque_n_m, n_cyl),
        fan_on_crank: false,
    };
    let guess0 = crate::calibrate::rated_guess(m, &Overlay::default())?;
    let (_, mut g) = solve(m, &mut plant, &s0, [0.0, 0.0], Some(&guess0), None)?;
    let spec = PointSpec {
        omega_rad_per_s: omega,
        q_fuel_kg: q,
        fan_on_crank: false,
    };
    let (_, g1) = solve(m, &mut plant, &spec, [0.0, 0.0], Some(&g), Some((&s0, &g)))?;
    g = g1;
    let mut out = Vec::with_capacity(throttle.len());
    for &u in throttle {
        let (p, next) = solve(m, &mut plant, &spec, [u_egr, u], Some(&g), None)?;
        g = next;
        out.push(SweepPoint {
            throttle: u,
            point: p,
        });
    }
    Ok(out)
}

/// The full-load EGR targets of a parameter set (`egr_design`, assumption I6): the EGR
/// fraction at rated speed and at 1000 rpm, linear in speed between them and constant
/// outside, and the reference EGR valve opening at rated that the turbine flow factor is
/// fitted to (the valve keeps authority, the exhaust manifold stays above the intake
/// manifold). `None` for a parameter set without them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EgrTargets {
    /// Rated speed (rad/s).
    pub omega_rated_rad_per_s: f64,
    /// Low speed of the second target (rad/s).
    pub omega_low_rad_per_s: f64,
    /// EGR fraction at rated speed.
    pub fraction_rated: f64,
    /// EGR fraction at the low speed.
    pub fraction_low: f64,
    /// EGR valve opening at rated the turbine is sized for.
    pub u_ref: f64,
}

impl EgrTargets {
    /// The targets of `m`, if it has them.
    ///
    /// # Errors
    ///
    /// [`BenchError`] for a partly missing set.
    pub fn of(m: &EngineModel) -> Result<Option<Self>, BenchError> {
        let has = m
            .params
            .groups
            .get("egr_design")
            .is_some_and(|g| g.leaves.contains_key("fraction_rated"));
        if !has {
            return Ok(None);
        }
        Ok(Some(Self {
            omega_rated_rad_per_s: m.s("rated", "omega_rad_per_s")?,
            omega_low_rad_per_s: m.s("egr_design", "omega_low_rad_per_s")?,
            fraction_rated: m.s("egr_design", "fraction_rated")?,
            fraction_low: m.s("egr_design", "fraction_low")?,
            u_ref: m.s("egr_design", "u_ref_rated")?,
        }))
    }

    /// The target EGR fraction at speed `omega` (rad/s).
    #[must_use]
    pub fn fraction(&self, omega: f64) -> f64 {
        let s = ((omega - self.omega_low_rad_per_s)
            / (self.omega_rated_rad_per_s - self.omega_low_rad_per_s))
            .clamp(0.0, 1.0);
        self.fraction_low + s * (self.fraction_rated - self.fraction_low)
    }
}

/// A full-load point solved for an EGR fraction.
#[derive(Clone, Debug)]
pub struct EgrSolved {
    /// The steady point.
    pub point: Point,
    /// Its guess for the next solve.
    pub guess: SteadyGuess,
    /// EGR valve command (`0` closed, `1` open).
    pub u: f64,
    /// Exhaust throttle command (`0` open, `1` most closed; CTM114619 p.504).
    pub u_thr: f64,
    /// EGR flow (kg/s).
    pub w_egr_kg_per_s: f64,
    /// Split-range authority coordinate `u + u_thr` (`0..=1` EGR valve, `1..=2` exhaust
    /// throttle), or above 2 when even full throttle closure falls short.
    pub u_needed: f64,
}

/// Iterations of the EGR actuator solver of [`solve_egr`].
const EGR_SECANT_ITER: usize = 32;
/// Largest split-range command `u_egr + u_thr`: caps exhaust throttle closure at 0.65 so
/// the butterfly cannot dead-head the exhaust pipe on low-speed full-load solves.
const SPLIT_MAX: f64 = 1.65;

/// Maps split-range authority `s` in `[0, SPLIT_MAX]` to `[u_egr, u_thr]`: the EGR valve
/// opens first (`0..=1`, throttle open), then the exhaust throttle closes (`1..=SPLIT_MAX`,
/// EGR valve open) to raise exhaust back pressure for EGR flow (CTM114619 p.504).
fn split_range(s: f64) -> [f64; 2] {
    let s = s.clamp(0.0, SPLIT_MAX);
    [s.min(1.0), (s - 1.0).max(0.0)]
}

/// Solves `spec` for EGR fraction `target` using split-range EGR valve + exhaust throttle
/// (`s0` is the starting split-range coordinate `u_egr + u_thr` in `[0, 2]`).
///
/// # Errors
///
/// [`BenchError`] for a steady point that does not converge.
pub fn solve_egr(
    m: &EngineModel,
    plant: &mut Plant,
    spec: &PointSpec,
    guess: Option<&SteadyGuess>,
    from: Option<(&PointSpec, &SteadyGuess)>,
    target: f64,
    u0: f64,
) -> Result<EgrSolved, BenchError> {
    solve_egr_with(m, plant, spec, guess, from, target, u0, false)
}

/// [`solve_egr`], with `last_resort` set: a steady solve with the actuators held that
/// fails every path of [`solve_continued`] tries the relaxed guess of
/// [`solve_continued_or_relaxed`] before the error is returned. For a caller whose own
/// fallback is spent (the calibration once its step halving is used up).
///
/// # Errors
///
/// As [`solve_egr`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_egr_with(
    m: &EngineModel,
    plant: &mut Plant,
    spec: &PointSpec,
    guess: Option<&SteadyGuess>,
    from: Option<(&PointSpec, &SteadyGuess)>,
    target: f64,
    s0: f64,
    last_resort: bool,
) -> Result<EgrSolved, BenchError> {
    let terminal = |plant: &mut Plant,
                    guess: Option<&SteadyGuess>,
                    from: Option<(&PointSpec, &SteadyGuess)>| {
        if last_resort {
            solve_continued_or_relaxed(plant, spec, guess, from)
        } else {
            solve_continued(plant, spec, guess, from)
        }
    };
    let frac = |plant: &Plant, p: &Point| -> Result<(f64, f64), BenchError> {
        let w = sig(plant, "egr.mdot_kg_per_s")?;
        Ok((w / (p.w_air_kg_per_s + w), w))
    };
    if target <= 0.0 {
        hold(m, plant, spec.omega_rad_per_s, [0.0, 0.0])?;
        let (p, g) = terminal(plant, guess, from)?;
        let (_, w) = frac(plant, &p)?;
        return Ok(EgrSolved {
            point: p,
            guess: g,
            u: 0.0,
            u_thr: 0.0,
            w_egr_kg_per_s: w,
            u_needed: 0.0,
        });
    }
    let mut s = s0.clamp(0.0, SPLIT_MAX);
    hold(m, plant, spec.omega_rad_per_s, split_range(s))?;
    let (mut p, mut g) = match terminal(plant, guess, from) {
        Ok(sol) => sol,
        Err(_) if s > 0.0 => {
            // Warm start had the EGR valve / exhaust throttle engaged for a prior fit;
            // restart cleanly from closed EGR, open exhaust throttle.
            s = 0.0;
            hold(m, plant, spec.omega_rad_per_s, [0.0, 0.0])?;
            terminal(plant, guess, from)?
        }
        Err(e) => return Err(e),
    };
    let (mut f, _) = frac(plant, &p)?;
    // Walk `s` smoothly from its starting point to bracket `f == target`.
    struct EgrStep {
        s: f64,
        point: Point,
        guess: SteadyGuess,
        frac: f64,
    }
    let eval_step = |plant: &mut Plant,
                     s_cur: f64,
                     s_dst: f64,
                     g_cur: &SteadyGuess|
     -> Result<Option<EgrStep>, BenchError> {
        let mut step = s_dst - s_cur;
        loop {
            let s_try = (s_cur + step).clamp(0.0, SPLIT_MAX);
            hold(m, plant, spec.omega_rad_per_s, split_range(s_try))?;
            match solve_continued(plant, spec, Some(g_cur), None) {
                Ok((p1, g1)) => {
                    let (f1, _) = frac(plant, &p1)?;
                    return Ok(Some(EgrStep {
                        s: s_try,
                        point: p1,
                        guess: g1,
                        frac: f1,
                    }));
                }
                Err(_) if step.abs() > 5.0e-3 => step *= 0.5,
                Err(_) => return Ok(None),
            }
        }
    };
    // First establish a bracket [lo, hi] around `target` by stepping along the split range.
    let (mut lo_s, mut lo_f) = (f64::NAN, f64::NAN);
    let (mut hi_s, mut hi_f) = (f64::NAN, f64::NAN);
    if f < target {
        (lo_s, lo_f) = (s, f);
    } else {
        (hi_s, hi_f) = (s, f);
    }
    let (mut s_prev, mut f_prev) = (f64::NAN, f64::NAN);
    for _ in 0..EGR_SECANT_ITER {
        if (f - target).abs() < 1.0e-8 {
            break;
        }
        let s_next = if lo_s.is_finite() && hi_s.is_finite() {
            // Bracketed: secant inside [lo_s, hi_s], falling back to midpoint.
            let sec = if (hi_f - lo_f).abs() > 1e-12 {
                lo_s + (target - lo_f) * (hi_s - lo_s) / (hi_f - lo_f)
            } else {
                0.5 * (lo_s + hi_s)
            };
            let pad = 0.02 * (hi_s - lo_s);
            if sec > lo_s + pad && sec < hi_s - pad {
                sec
            } else {
                0.5 * (lo_s + hi_s)
            }
        } else if f < target {
            // Need more EGR: if exhaust pressure is below intake pressure while the
            // throttle is open, jump straight into exhaust-throttle closure (CTM114619
            // p.504) instead of stepping through reversed flow. Also step past the
            // exhaust throttle's flat open dead band (area_curve_scale == 1 on 0..0.0645).
            if s < 1.0 && p.p_em_pa <= p.p_im_pa {
                1.30
            } else if (1.0..1.07).contains(&s) {
                1.14
            } else if s_prev.is_finite() && (f - f_prev) > 1e-5 && s > s_prev {
                let raw = s + ((target - f) * (s - s_prev) / (f - f_prev)).clamp(0.05, 0.35);
                if s < 1.0 && raw > 1.0 && raw < 1.13 {
                    1.14
                } else {
                    raw.clamp(0.0, SPLIT_MAX)
                }
            } else if s < 1.0 {
                1.0
            } else if s < 1.55 {
                (s + 0.20).min(SPLIT_MAX)
            } else {
                (s + 0.10).min(SPLIT_MAX)
            }
        } else {
            // Too much EGR: back down the split range.
            let sec = if s_prev.is_finite() && (f_prev - f).abs() > 1e-5 {
                s - ((f - target) * (s - s_prev) / (f - f_prev)).clamp(0.05, 0.35)
            } else if s > 1.0 {
                (s - 0.20).max(0.0)
            } else {
                (s - 0.35).max(0.0)
            };
            sec.clamp(0.0, SPLIT_MAX)
        };
        if (s_next - s).abs() < 1.0e-9 {
            break;
        }
        let Some(EgrStep {
            s: s1,
            point: p1,
            guess: g1,
            frac: f1,
        }) = eval_step(plant, s, s_next, &g)?
        else {
            break;
        };
        // Closing the downstream exhaust throttle past peak back-pressure margin can
        // stall the turbocharger and reduce EGR flow; stop advancing if it reverses.
        if s1 > s && s1 > 1.35 && f < target && f1 < f - 1e-4 && !hi_s.is_finite() {
            break;
        }
        (s_prev, f_prev) = (s, f);
        (s, p, g, f) = (s1, p1, g1, f1);
        if f < target {
            if !lo_s.is_finite() || s > lo_s || hi_s.is_finite() {
                (lo_s, lo_f) = (s, f);
            }
        } else if !hi_s.is_finite() || s < hi_s || lo_s.is_finite() {
            (hi_s, hi_f) = (s, f);
        }
        if lo_s.is_finite() && hi_s.is_finite() && (hi_s - lo_s).abs() < 1.0e-8 {
            break;
        }
    }
    // Reversed flow even after exhausting exhaust throttle authority: close both and report.
    if f < 0.0 {
        hold(m, plant, spec.omega_rad_per_s, [0.0, 0.0])?;
        (p, g) = terminal(plant, Some(&g), None)?;
        let w = frac(plant, &p)?.1;
        return Ok(EgrSolved {
            point: p,
            guess: g,
            u: 0.0,
            u_thr: 0.0,
            w_egr_kg_per_s: w,
            u_needed: 3.0,
        });
    }
    let [u, u_thr] = split_range(s);
    hold(m, plant, spec.omega_rad_per_s, [u, u_thr])?;
    // Re-evaluate at the accepted state `g` whenever an early break left rejected-step
    // signals in `plant.air` so downstream `it4_point(&pl, ...)` reads consistent signals.
    let (p, g) = terminal(plant, Some(&g), None)?;
    let w = frac(plant, &p)?.1;
    let u_needed = if s >= SPLIT_MAX && f < target {
        if f > 0.0 { SPLIT_MAX * target / f } else { 3.0 }
    } else {
        s
    };
    Ok(EgrSolved {
        point: p,
        guess: g,
        u,
        u_thr,
        w_egr_kg_per_s: w,
        u_needed,
    })
}

/// Nominal open-loop EGR valve command in `[0, u_ref]` for speed `omega_rad_per_s` and
/// load fraction `load_frac` (fuel / full-load fuel), derived from [`EgrTargets`] (`I6`,
/// `I7`): closed below low-speed or light-load cutoff, rising smoothly to `u_ref` at rated
/// speed and full load.
#[must_use]
pub fn nominal_egr_command(targets: &EgrTargets, omega_rad_per_s: f64, load_frac: f64) -> f64 {
    if targets.fraction_rated <= 0.0 {
        return 0.0;
    }
    let speed_share = (targets.fraction(omega_rad_per_s) / targets.fraction_rated).clamp(0.0, 1.0);
    let load_share = ((load_frac - 0.10) / 0.40).clamp(0.0, 1.0);
    (targets.u_ref * speed_share * load_share).clamp(0.0, 1.0)
}

/// Steady-started bench for IT4 at speed `omega0` (rad/s), fuel `q0` (kg/cyl/cycle) and
/// initial actuator commands `[u_egr0, u_thr0]`, with EGR cooler coolant flow held and
/// optional cold start or crank-angle level.
///
/// # Errors
///
/// [`BenchError`] when the continuation or start solve fails.
#[allow(clippy::too_many_arguments)]
pub fn bench_at_level(
    model: &EngineModel,
    omega0: f64,
    q0: f64,
    u_egr0: f64,
    u_thr0: f64,
    cold: bool,
    duration_s: f64,
    crank_angle: bool,
) -> Result<(crate::bench::Bench, f64, f64), BenchError> {
    use crate::bench::{Bench, BenchConfig};
    use crate::calibrate::rated_guess;
    use crate::controller::controller_params;
    use crate::point::solve_point;
    use esim_ecu::control::Controller;

    let cfg = BenchConfig::from_model(model)?;
    let cond = cfg.conditions;
    let ctrl = Controller::new(controller_params(model, 1.0e-3)?, 0.0);
    let mut plant = model.plant(CrankMode::Speed, &cond)?;
    let mut ov = Overlay::default();
    ov.set("comp", "s_n", model.s("comp", "s_n")?, "derived", "");
    let mut guess = rated_guess(model, &ov)?;
    let w_rated = model.s("rated", "omega_rad_per_s")?;
    let q_r = ctrl.full_load_fuel(w_rated);
    let q_fl0 = ctrl.full_load_fuel(omega0);
    let mut prev: Option<PointSpec> = None;
    for (w, q, cmds) in [
        (w_rated, q_r, [0.0, 0.0]),
        (w_rated, 0.3 * q_r, [0.0, 0.0]),
        (0.5 * (w_rated + omega0), 0.3 * q_fl0, [0.0, 0.0]),
        (omega0, 0.3 * q_fl0, [0.0, 0.0]),
        (omega0, q0, [0.0, 0.0]),
        (omega0, q0, [u_egr0, u_thr0]),
    ] {
        hold(model, &mut plant, w, cmds)?;
        let spec = PointSpec {
            omega_rad_per_s: w,
            q_fuel_kg: q,
            fan_on_crank: cfg.fan_on_crank,
        };
        let from = prev.map(|s| (s, guess.clone()));
        guess = solve_continued_or_relaxed(
            &mut plant,
            &spec,
            Some(&guess),
            from.as_ref().map(|(s, g)| (s, g)),
        )?
        .1;
        prev = Some(spec);
    }
    hold(model, &mut plant, omega0, [u_egr0, u_thr0])?;
    let spec = PointSpec {
        omega_rad_per_s: omega0,
        q_fuel_kg: q0,
        fan_on_crank: cfg.fan_on_crank,
    };
    let (start, mut start_state) = solve_point(&mut plant, &spec, Some(&guess))?;
    if cold {
        start_state.thermal = Some([cond.t_amb_k; 5]);
    }
    let dt = plant.settings.tick_s;
    let ticks = (duration_s / dt).round() as u64 + 1;
    let ctrl_p = crate::controller::controller_params(model, dt)?;
    let acts = [u_egr0, u_thr0];
    let mut bench = if crank_angle {
        Bench::new_crank_angle_with_controller(
            model,
            cfg,
            &start_state,
            &start,
            None,
            ticks,
            ctrl_p,
            Some(&acts),
        )?
    } else {
        Bench::new_with_controller(
            model,
            cfg,
            &start_state,
            omega0,
            q0,
            start.torque_n_m,
            ticks,
            ctrl_p,
            Some(&acts),
        )?
    };
    // Initialize the simulation's held actuator commands and EGR coolant flow for tick 0.
    bench
        .sim_mut()
        .set_commands(&[u_egr0, u_thr0])
        .map_err(|e| BenchError::Derivation(format!("IT4 initial commands: {e}")))?;
    if let Some(thermal) = plant.thermal_params {
        let n_rpm = omega0.max(0.0) * 30.0 / PI;
        let mdot_c = model.s("egr_design", "coolant_fraction")? * thermal.pump.mdot_kg_per_s(n_rpm);
        let cp_c = thermal.coolant.cp_j_per_kg_k(thermal.thermostat.t_full_k);
        let air = bench.sim_mut().air_mut();
        for i in 0..air.coolant_cooler_holds().len() {
            let h = air.coolant_cooler_holds()[i];
            let c = &mut air.held_mut().coolers[h];
            c.mdot_kg_per_s = mdot_c;
            c.cp_j_per_kg_k = cp_c;
        }
    }
    Ok((bench, start.torque_n_m, start.t_to_k))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::variant_dir;

    #[test]
    fn solve_at_dyno_cac_returns_error_when_target_is_unreachable() {
        let m =
            EngineModel::load(&variant_dir(VARIANT).expect("IT4 dir"), VARIANT).expect("IT4 model");
        let rs = ratings(&m).expect("IT4 ratings");
        let r = rs.iter().find(|r| r.calibration).expect("Curve C");
        let n_cyl = m.s("cyl", "n_cyl").expect("n_cyl");
        let spec = PointSpec {
            omega_rad_per_s: r.omega_rad_per_s,
            q_fuel_kg: fuel_per_cycle_kg(r.bsfc_kg_per_j, r.torque_n_m, n_cyl),
            fan_on_crank: false,
        };
        let guess0 = crate::calibrate::rated_guess(&m, &Overlay::default()).expect("rated guess");
        // Target 25 degC (= ambient) is physically unreachable at eps <= 0.96; must return Err.
        let err = solve_at_dyno_cac(&m, &spec, Some(&guess0), None, 0.22, 0.0, 298.15)
            .expect_err("clamped/unconverged dyno CAC solve must return Err, not Ok");
        let msg = err.to_string();
        assert!(
            msg.contains("clamped") || msg.contains("did not converge"),
            "unexpected error: {msg}"
        );
    }
}
