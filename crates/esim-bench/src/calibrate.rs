//! Calibration of Engine 1 as the cylinder design specifies ("Calibration of Engine 1",
//! Procedure) with the turbocharger scaling of the turbomachinery design (section 10),
//! updated for the post-audit fixed-turbocharger and crank-angle wall-heat coupling.
//!
//! Fitted, and nothing else:
//!
//! | Parameter | Target |
//! |---|---|
//! | `cyl.c_v0`, `c_v1`, `c_v2`, `c_i`, `c_e`, `c_p0_pa` | crank-angle cylinder level at 2200, 1800, 1500, 1200 rpm (plus 2200 rpm motored) |
//! | `cyl.c_0`, `cyl.c_n1`, `cyl.c_n2` | brake torque at 2200, 1800, 1500, 1200 rpm (least squares) |
//! | `crank.a0_pa` | 4045HF285 friction power 13 kW at 1800 rpm (heavy-duty Chen-Flynn slopes A37) |
//! | `cyl.ha_ref_w_per_k`, `wall_exponent`, `theta_g` | crank-angle Woschni wall heat across calibration speeds + synthetic rated-speed part loads (bounded by `K13`; rated coolant heat rejection is held out) |
//! | `comp.s_eta` | rated compressor outlet temperature (`air.compressor_outlet_temp`) |
//! | `turb.s_w_t` | rated intake manifold pressure (`air.intake_manifold_pressure`) on the fixed-geometry turbine (or `wg_reg.p_crack_pa` in the wastegated sensitivity alternative E17) |
//!
//! Derived inside the loop from the plant's rated state: the exhaust restriction area
//! (test back pressure at the rated exhaust flow and turbine outlet temperature) and the
//! conductances `G_mc`, `G_oc` (A29). Fuel at every point is the published BSFC times
//! power. Held-out targets (torque at 2000, 1600, 1400, 1000 rpm; rated coolant heat
//! rejection; rated exhaust temperature; rated exhaust volume flow) never enter calibration.
//! Note: the 2200 rpm 22 kW friction sheet motivated adopting heavy-duty Chen-Flynn slopes
//! (`f2989ca`) and is therefore reported separately as a post-hoc check rather than counted
//! as a blind holdout.
//!
//! Each iteration solves the steady states of the calibration points and the motoring
//! point with the current parameters and updates every fitted value from them; the loop
//! stops when no fitted or loop-derived value changes by more than the tolerance
//! (relative), as the design's step 6 requires.

use std::f64::consts::PI;

use esim_engine::description::{crank_parts, cylinder_params};
use esim_engine::{CrankMode, SteadyGuess};
use esim_plant::MotoringPoint;

use esim_ecu::control::Controller;

use esim_cycle::Bank;

use crate::ca::{self, CaFit};
use crate::controller::controller_params;
use crate::derive::{self, exhaust_area, fuel_per_cycle_kg, rated};
use crate::error::BenchError;
use crate::model::{EngineModel, Overlay};
use crate::point::{Point, PointSpec, solve_continued, solve_continued_or_relaxed};

/// Options of the calibration loop.
#[derive(Clone, Copy, Debug)]
pub struct CalibrationOptions {
    /// Relative change of every fitted value below which the loop stops.
    pub tolerance: f64,
    /// Iteration cap.
    pub max_iterations: usize,
    /// Print each iteration's targets and fitted values to standard error.
    pub verbose: bool,
}

impl Default for CalibrationOptions {
    fn default() -> Self {
        Self {
            tolerance: 1.0e-6,
            max_iterations: 300,
            verbose: false,
        }
    }
}

/// The result: the overlay, the final points and the loop's record.
#[derive(Clone, Debug)]
pub struct Calibration {
    /// Derived and calibrated leaves.
    pub overlay: Overlay,
    /// Iterations performed.
    pub iterations: usize,
    /// Largest relative change of the last iteration.
    pub max_change: f64,
    /// The calibration points at the final parameters, rated first.
    pub points: Vec<Point>,
    /// The motoring point at 2200 rpm.
    pub motoring: Point,
}

/// Iterations over which the full-load EGR targets ramp in (from zero).
const EGR_RAMP: f64 = 5.0;

/// Under-relaxation of every update with full-load EGR.
const EGR_RELAX: f64 = 0.5;

/// Loop tolerance with full-load EGR (relative change of every fitted value).
const EGR_TOLERANCE: f64 = 2.0e-5;

/// Most step halvings of one calibration after a failed solve.
const MAX_RELAXATIONS: u32 = 8;

/// The fitted and loop-derived values, in a fixed order.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Fitted {
    c_v: [f64; 3],
    c_n: [f64; 3],
    a0_pa: f64,
    ha_ref: f64,
    s_eta: f64,
    s_w_t: f64,
    p_crack: f64,
    exhaust_area: Option<f64>,
    g_mc: f64,
    g_oc: f64,
    c_p0: f64,
    c_i: f64,
    c_e: f64,
    x_cv: f64,
    theta_g: f64,
    wall_exponent: f64,
    cd_iv: f64,
    dur: [f64; 3],
}

impl Fitted {
    fn as_array(&self) -> [f64; 24] {
        [
            self.c_v[0],
            self.c_v[1],
            self.c_v[2],
            self.c_n[0],
            self.c_n[1],
            self.c_n[2],
            self.a0_pa,
            self.ha_ref,
            self.s_eta,
            self.s_w_t,
            self.p_crack,
            self.exhaust_area.unwrap_or(0.0),
            self.g_mc,
            self.g_oc,
            self.c_p0,
            self.c_i,
            self.c_e,
            self.x_cv,
            self.theta_g,
            self.wall_exponent,
            self.cd_iv,
            self.dur[0],
            self.dur[1],
            self.dur[2],
        ]
    }

    /// Reference scales for [`Self::as_array`] so coefficients that cross zero (`c_v1/2`,
    /// `c_n1/2`, `a0_pa`, `c_p0`, `dur[1..3]`) measure convergence against their physical
    /// magnitude rather than dividing by `1e-12`.
    const SCALES: [f64; 24] = [
        1.0, 1.0, 1.0, // c_v
        1.0, 1.0, 1.0,   // c_n
        1.0e5, // a0_pa (1 bar)
        1.0, 1.0, 1.0, 1.0e5,   // ha_ref, s_eta, s_w_t, p_crack
        1.0e-12, // exhaust_area (strictly positive when present)
        1.0, 1.0,   // g_mc, g_oc
        1.0e4, // c_p0 (10 kPa)
        1.0, 1.0, // c_i, c_e
        1.0, 1.0, 1.0, 1.0, // x_cv, theta_g, wall_exponent, cd_iv
        10.0, 10.0, 10.0, // dur (deg CA)
    ];

    /// The point a fraction `s` of the way from `self` to `to`.
    fn toward(&self, to: &Self, s: f64) -> Self {
        let l = |a: f64, b: f64| a + s * (b - a);
        Self {
            c_v: [
                l(self.c_v[0], to.c_v[0]),
                l(self.c_v[1], to.c_v[1]),
                l(self.c_v[2], to.c_v[2]),
            ],
            c_n: [
                l(self.c_n[0], to.c_n[0]),
                l(self.c_n[1], to.c_n[1]),
                l(self.c_n[2], to.c_n[2]),
            ],
            a0_pa: l(self.a0_pa, to.a0_pa),
            ha_ref: l(self.ha_ref, to.ha_ref),
            s_eta: l(self.s_eta, to.s_eta),
            s_w_t: l(self.s_w_t, to.s_w_t),
            p_crack: l(self.p_crack, to.p_crack),
            exhaust_area: self.exhaust_area.zip(to.exhaust_area).map(|(a, b)| l(a, b)),
            g_mc: l(self.g_mc, to.g_mc),
            g_oc: l(self.g_oc, to.g_oc),
            c_p0: l(self.c_p0, to.c_p0),
            c_i: l(self.c_i, to.c_i),
            c_e: l(self.c_e, to.c_e),
            x_cv: l(self.x_cv, to.x_cv),
            theta_g: l(self.theta_g, to.theta_g),
            wall_exponent: l(self.wall_exponent, to.wall_exponent),
            cd_iv: l(self.cd_iv, to.cd_iv),
            dur: [
                l(self.dur[0], to.dur[0]),
                l(self.dur[1], to.dur[1]),
                l(self.dur[2], to.dur[2]),
            ],
        }
    }

    fn write(&self, o: &mut Overlay, t: &Profile) {
        let cal = "calibrated";
        let gen_ = "derived";
        let speeds = t.speeds.as_str();
        for (i, key) in ["c_v0", "c_v1", "c_v2"].iter().enumerate() {
            o.set(
                "cyl",
                key,
                self.c_v[i],
                gen_,
                &format!(
                    "generated from the crank-angle level: least-squares quadratic in n/1000 rpm \
                     through its volumetric efficiency over the factors (A4) and (A5) at {speeds}, \
                     at the plant's manifold states (crank-angle design, Section 8)"
                ),
            );
        }
        o.set(
            "cyl",
            "c_p0_pa",
            self.c_p0,
            gen_,
            &format!(
                "generated from the crank-angle level: least squares of (P1) with c_p1 = 1 on its \
                 pumping mean effective pressure at {speeds} and motored at 2200 rpm \
                 (crank-angle design, Section 8)"
            ),
        );
        o.set(
            "cyl",
            "c_i",
            self.c_i,
            gen_,
            "generated from the crank-angle level with c_p0_pa (crank-angle design, Section 8)",
        );
        o.set(
            "cyl",
            "c_e",
            self.c_e,
            gen_,
            "c_i times the squared ratio of the intake to the exhaust valve's effective area \
             at peak lift (crank-angle design, Section 8)",
        );
        o.set(
            "cyl",
            "x_cv",
            self.x_cv,
            gen_,
            &format!(
                "generated from the crank-angle level: least squares of (P2) on its peak \
                 pressure at {speeds} (crank-angle design, Section 8)"
            ),
        );
        o.set(
            "cyl",
            "theta_g",
            self.theta_g,
            gen_,
            &format!(
                "generated from the crank-angle level: with wall_exponent and (hA)_ref, least \
                 squares of (W1)-(W2) on its wall heat at {speeds} and rated-speed part loads \
                 0.85, 0.70 and 0.55 of rated fuel (grid 0.005, exponent 0.5-0.8, theta_g \
                 0.3-1.0; crank-angle design, Section 8)"
            ),
        );
        o.set(
            "cyl",
            "wall_exponent",
            self.wall_exponent,
            gen_,
            "generated from the crank-angle level with theta_g (crank-angle design, Section 8)",
        );
        o.set("ca", "cd_iv", self.cd_iv, cal, &t.cd_iv);
        for (i, key) in ["dur_d0_deg", "dur_d1_deg", "dur_d2_deg"]
            .iter()
            .enumerate()
        {
            o.set("ca", key, self.dur[i], cal, &t.dur);
        }
        o.set("cyl", "c_0", self.c_n[0], cal, &t.c_0);
        o.set("cyl", "c_n1", self.c_n[1], cal, "as c_0");
        o.set("cyl", "c_n2", self.c_n[2], cal, "as c_0");
        if let Some(text) = &t.a0 {
            o.set("crank", "a0_pa", self.a0_pa, cal, text);
        }
        o.set(
            "cyl",
            "ha_ref_w_per_k",
            self.ha_ref,
            gen_,
            "generated from the crank-angle level: least-squares level of (W1)-(W2) on its \
             Woschni wall heat across the calibration speeds and rated-speed part loads \
             (crank-angle design, Section 8); heat rejection is held out",
        );
        // A parameter set that carries the maker's turbocharger map carries these factors
        // itself (ranged assumptions); they are then not calibrated and not written.
        if !t.map_factors_fixed {
            o.set("comp", "s_eta", self.s_eta, cal, &t.s_eta);
            o.set("turb", "s_w_t", self.s_w_t, cal, &t.s_w_t);
        }
        if let Some(text) = &t.p_crack {
            o.set("wg_reg", "p_crack_pa", self.p_crack, cal, text);
        }
        if let Some(area) = self.exhaust_area {
            o.set(
                "exhaust",
                "area_m2",
                area,
                "derived",
                "orifice law inverted for the test back pressure \
                 rating.test_exhaust_backpressure at the plant's rated exhaust flow and turbine \
                 outlet temperature",
            );
        }
        o.set(
            "thermal",
            "g_mc_w_per_k",
            self.g_mc,
            "derived",
            "((1 - x_pc) Q_wall + (1 - x_fo) P_fric - Q_surf) / 35 K at the plant's rated state (A29)",
        );
        o.set(
            "thermal",
            "g_oc_w_per_k",
            self.g_oc,
            "derived",
            "(x_pc Q_wall + x_fo P_fric + P_bearing) / 15 K at the plant's rated state (A29)",
        );
    }
}

/// What a parameter set calibrates and how the overlay records it: engine 1's targets and
/// texts, or those of a parameter set with a `cal_points` table (engine 2), whose friction
/// constant and wastegate opening are leaves of the set and not fitted.
#[derive(Clone, Debug)]
struct Profile {
    speeds: String,
    cd_iv: String,
    dur: String,
    c_0: String,
    s_eta: String,
    s_w_t: String,
    /// The friction constant's record, `None` when the parameter set fixes it.
    a0: Option<String>,
    /// The wastegate opening's record, `None` when the parameter set fixes it.
    p_crack: Option<String>,
    /// Fraction of each iteration's update taken (1 for engine 1).
    relax: f64,
    /// The turbine flow factor is fitted to the rated design boost instead of the smoke
    /// constraint (a parameter set that fixes the wastegate opening).
    turbine_on_boost: bool,
    /// The compressor efficiency factor and the turbine flow factor are leaves of the
    /// parameter set (the maker's map with ranged transfer factors), not fitted.
    map_factors_fixed: bool,
}

impl Profile {
    fn of(base: &EngineModel) -> Result<Self, BenchError> {
        if !base.params.groups.contains_key("cal_points") {
            // Engine 1 has a fixed turbocharger (no wastegate regulator in the set); a set
            // with one fits its opening pressure unless the parameter set fixes `p_crack_pa`
            // (as the Interim Tier 4 PWX variant does from CTM114619's overboost limit).
            let mut p = if derive::smoke_sizes_turbine(base) {
                Self::engine1()
            } else {
                Self::engine1_fixed()
            };
            if base.params.leaf("wg_reg", "p_crack_pa").is_ok() {
                p.p_crack = None;
                p.turbine_on_boost = true;
            }
            p.a0 = if base.params.leaf("crank", "a0_pa").is_ok() {
                None
            } else {
                Some(a0_record(base)?)
            };
            return Ok(p);
        }
        let rows = derive::calibration_table(base)?;
        let rpm = |w: f64| format!("{:.0}", w * 30.0 / PI);
        let list = rows.iter().map(|r| rpm(r.0)).collect::<Vec<_>>().join(", ");
        let smoke = derive::calibration_air_speeds(base)?
            .iter()
            .map(|&w| rpm(w))
            .collect::<Vec<_>>()
            .join(", ");
        let fixed = |group: &str, key: &str| base.params.leaf(group, key).is_ok();
        Ok(Self {
            speeds: format!("the calibration points {list} rpm (cal_points)"),
            cd_iv: "rated design air flow (rated.vdot_air_m3_per_s, D9) at the target charge \
                    density, crank-angle level (crank-angle design, Section 10)"
                .into(),
            dur: format!(
                "least-squares quadratic in n/1000 rpm through the mixing-controlled burn \
                 durations at which the crank-angle brake torque equals the published torque at \
                 {list} rpm (cal_points), crank-angle design, Section 10"
            ),
            c_0: format!("least squares on brake torque at {list} rpm (cal_points), step 3"),
            s_eta: "rated design compressor outlet temperature rated.t_co_k (D10) \
                    (turbomachinery design 10, step 2)"
                .into(),
            s_w_t: if fixed("wg_reg", "p_crack_pa") {
                format!(
                    "rated design intake manifold pressure rated.p_im_pa (D9): the turbine flow \
                     factor at which the fixed wastegate (D8) regulates the rated boost; the \
                     smoke constraint at {smoke} rpm (E16) is checked as an inequality"
                )
            } else {
                format!(
                    "smoke constraint (E16): the turbine flow factor at which the published fuel \
                     at {smoke} rpm (cal_points) equals the controller's smoke-limited fuel (K8, E13)"
                )
            },
            a0: (!fixed("crank", "a0_pa")).then(|| {
                "motoring power rated.p_mot_sibling_w less the water pump, motored plant state, \
                 thermal design (F5), step 2"
                    .into()
            }),
            p_crack: (!fixed("wg_reg", "p_crack_pa")).then(|| {
                "rated intake manifold pressure rated.p_im_pa: the wastegate opening pressure \
                 that regulates the rated boost (E14)"
                    .into()
            }),
            relax: 1.0,
            turbine_on_boost: fixed("wg_reg", "p_crack_pa"),
            map_factors_fixed: fixed("comp", "s_w")
                && fixed("comp", "s_eta")
                && fixed("turb", "s_w_t"),
        })
    }

    fn engine1() -> Self {
        Self {
            speeds: "the calibration points 2200, 1800, 1500, 1200 and 1000 rpm".into(),
            cd_iv: "rated air flow air.intake_flow (A1) at the target charge density, crank-angle \
                    level (crank-angle design, Section 10)"
                .into(),
            dur: "least-squares quadratic in n/1000 rpm through the mixing-controlled burn \
                  durations at which the crank-angle brake torque equals the published torque at \
                  2200, 1800, 1500 and 1200 rpm (rating.full_load_curve), crank-angle design, \
                  Section 10"
                .into(),
            c_0: "least squares on brake torque at 2200, 1800, 1500, 1200 rpm (rating.full_load_curve), step 3"
                .into(),
            s_eta: "rated compressor outlet temperature air.compressor_outlet_temp (turbomachinery design 10, step 2)"
                .into(),
            s_w_t: "smoke constraint (E16): the turbine flow factor at which the published full-load \
                    fuel at 1000 rpm (rating.full_load_curve) equals the controller's smoke-limited \
                    fuel (K8, E13)"
                .into(),
            // Filled from the parameter set's motoring point in `Profile::of`.
            a0: None,
            p_crack: Some(
                "rated intake manifold pressure air.intake_manifold_pressure: the wastegate \
                 opening pressure that regulates the rated boost (E14)"
                    .into(),
            ),
            relax: 1.0,
            turbine_on_boost: false,
            map_factors_fixed: false,
        }
    }

    /// Engine 1 with its fixed turbocharger: no wastegate opening to fit, so the rated
    /// boost sizes the turbine and the smoke hypothesis (E16) is a check of the validation.
    fn engine1_fixed() -> Self {
        Self {
            speeds: "the calibration points 2200, 1800, 1500 and 1200 rpm".into(),
            cd_iv: "rated air flow air.intake_flow (actual volume flow at the sheet's standard \
                    conditions, fact air.engine_air_flow.definition) at the target charge \
                    density, crank-angle level (crank-angle design, Section 10)"
                .into(),
            s_w_t: "rated intake manifold pressure air.intake_manifold_pressure: the flow factor \
                    of the free-floating turbine at which the rated boost is reached (fixed \
                    turbocharger, fact air.turbocharger.wastegate.present); the smoke hypothesis \
                    at 1000 rpm (E16) is checked in the validation, not fitted"
                .into(),
            p_crack: None,
            turbine_on_boost: true,
            ..Self::engine1()
        }
    }
}

/// The friction constant's record, generated from the motoring point the loop fits it to
/// (`rated.p_mot_sibling_w` at `rated.omega_mot_sibling_rad_per_s`, else the rated speed),
/// so the overlay names the power, speed and provenance class actually used.
fn a0_record(base: &EngineModel) -> Result<String, BenchError> {
    let p_w = base.s("rated", "p_mot_sibling_w")?;
    let omega = base
        .s("rated", "omega_mot_sibling_rad_per_s")
        .or_else(|_| base.s("rated", "omega_rad_per_s"))?;
    let class = &base.params.leaf("rated", "p_mot_sibling_w")?.class;
    Ok(format!(
        "friction power rated.p_mot_sibling_w ({:.0} kW at {:.0} rpm, {class}) less the water \
         pump (A40), motored plant state, thermal design (F5), step 2",
        p_w / 1e3,
        omega * 30.0 / PI
    ))
}

/// Solves a 3x3 linear system by Gaussian elimination with partial pivoting.
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for c in 0..3 {
        let p = (c..3).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c] == 0.0 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        let pivot = a[c];
        for r in c + 1..3 {
            let f = a[r][c] / pivot[c];
            for (x, &p) in a[r].iter_mut().zip(&pivot).skip(c) {
                *x -= f * p;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let s: f64 = (r + 1..3).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    Some(x)
}

/// Least-squares quadratic `c0 + c1 x + c2 x²` through `(x_i, y_i)`.
fn fit_quadratic(xs: &[f64], ys: &[f64]) -> Option<[f64; 3]> {
    let mut a = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for (&x, &y) in xs.iter().zip(ys) {
        let row = [1.0, x, x * x];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * y;
        }
    }
    solve3(a, b)
}

/// Drops from guessed volume states, in the order compressor inlet, compressor outlet,
/// intake manifold, exhaust manifold, turbine outlet, the volumes an absent test
/// restriction removes (the compressor inlet, the turbine outlet).
fn without_absent_volumes(
    m: &EngineModel,
    volumes: &mut Vec<(f64, f64, f64)>,
) -> Result<(), BenchError> {
    let absent = derive::AbsentRestrictions::of(m)?;
    if absent.exhaust {
        volumes.remove(4);
    }
    if absent.intake {
        volumes.remove(0);
    }
    Ok(())
}

/// The initial rated guess: volumes from the rated targets and the design's stand-ins.
pub fn rated_guess(m: &EngineModel, overlay: &Overlay) -> Result<SteadyGuess, BenchError> {
    let r = rated(m)?;
    let s_n = overlay.get("comp", "s_n").unwrap_or(1.0);
    let mut volumes = vec![
        (r.p_ci, r.t_amb, 0.0),
        (r.p_co, r.t_co, 0.0),
        (r.p_im, 333.15, 0.0),
        (240.0e3, 880.0, 0.52),
        (r.p_amb + m.s("conditions", "dp_exhaust_pa")?, 760.0, 0.52),
    ];
    // An exhaust throttle and filter (IT4) add the filter inlet and outlet volumes.
    if let Some(line) = derive::ExhaustLine::of(m)? {
        let p_fo = r.p_amb + line.dp_tail_pa;
        let p_tt = p_fo + line.dp_filter_pa;
        volumes[4].0 = p_tt + line.dp_throttle_pa;
        volumes.push((p_tt, 760.0, 0.52));
        volumes.push((p_fo, 760.0, 0.52));
    }
    without_absent_volumes(m, &mut volumes)?;
    Ok(SteadyGuess {
        volumes: Some(volumes),
        comp_flows: Some(vec![r.w_air]),
        shaft_omegas: Some(vec![s_n * m.s("turbo_base", "omega_rad_per_s")?]),
        crank_omega: None,
        thermal: Some([398.15, 363.15, 373.15, 363.15, 690.0]),
    })
}

/// The initial motoring guess: near-ambient manifolds, slow turbocharger.
pub fn motoring_guess(m: &EngineModel, overlay: &Overlay) -> Result<SteadyGuess, BenchError> {
    let r = rated(m)?;
    let s_n = overlay.get("comp", "s_n").unwrap_or(1.0);
    let mut volumes = vec![
        (r.p_ci, r.t_amb, 0.0),
        (r.p_amb, 300.0, 0.0),
        (r.p_amb - 1.0e3, 300.0, 0.0),
        (r.p_amb + 4.0e3, 380.0, 0.0),
        (r.p_amb + 1.0e3, 370.0, 0.0),
    ];
    if derive::ExhaustLine::of(m)?.is_some() {
        volumes.push((r.p_amb + 0.7e3, 370.0, 0.0));
        volumes.push((r.p_amb + 0.2e3, 370.0, 0.0));
    }
    without_absent_volumes(m, &mut volumes)?;
    Ok(SteadyGuess {
        volumes: Some(volumes),
        comp_flows: Some(vec![0.8 * r.w_air]),
        shaft_omegas: Some(vec![0.25 * s_n * m.s("turbo_base", "omega_rad_per_s")?]),
        crank_omega: None,
        thermal: Some([360.0, 355.0, 360.0, 355.0, 400.0]),
    })
}

/// Runs the calibration from the base model `base` (parameter set without overlay).
///
/// # Errors
///
/// [`BenchError::Calibration`] when the loop does not converge within the iteration cap;
/// errors of the steady solves and derivations.
pub fn calibrate(base: &EngineModel, opts: &CalibrationOptions) -> Result<Calibration, BenchError> {
    let cond = base.conditions()?;
    let mut overlay = Overlay::default();
    derive::static_leaves(base, &mut overlay)?;
    let r = rated(base)?;
    // The IT4 variant's EGR cooler design point and exhaust line (nothing for engines
    // without them).
    derive::egr_cooler_leaves(base, &mut overlay)?;
    derive::exhaust_line_leaves(base, &mut overlay, r.w_air + r.w_fuel, 760.0, 0.52)?;
    let n_cyl = base.s("cyl", "n_cyl")?;
    let profile = Profile::of(base)?;
    let table = derive::calibration_table(base)?;
    let mut cal_points: Vec<(f64, f64, f64)> = table
        .iter()
        .filter(|row| row.3)
        .map(|&(w, t, b, _)| (w, t, b))
        .collect();
    // The η_cal speeds come first; the smoke-constraint speeds (E16) follow in table
    // order, so each starts from its faster neighbour.
    let n_eta = cal_points.len();
    let air_speeds = derive::calibration_air_speeds(base)?;
    let is_air = |w: f64| air_speeds.iter().any(|a| (a - w).abs() <= 1e-9 * w);
    cal_points.extend(
        table
            .iter()
            .filter(|row| !row.3 && is_air(row.0))
            .map(|&(w, t, b, _)| (w, t, b)),
    );
    // A fixed turbocharger has no wastegate regulator.
    let p_span = if base.params.groups.contains_key("wg_reg") {
        base.s("wg_reg", "p_span_pa")?
    } else {
        0.0
    };
    // Initial values: the cylinder design's worked example (first pass with stand-ins);
    // the turbine matched to the compressor like the base turbocharger (S5, s_W,t = s_W);
    // the wastegate half open at the rated compressor outlet pressure. A friction
    // constant or wastegate opening of the parameter set stays fixed.
    let mut fit = Fitted {
        c_v: [0.829411, 0.0, 0.0],
        c_n: [0.873, 0.0, 0.0],
        a0_pa: if profile.a0.is_some() {
            -0.530084e5
        } else {
            base.s("crank", "a0_pa")?
        },
        ha_ref: 49.5138,
        s_eta: if profile.map_factors_fixed {
            base.s("comp", "s_eta")?
        } else {
            1.0
        },
        s_w_t: if profile.map_factors_fixed {
            base.s("turb", "s_w_t")?
        } else if crate::it4::EgrTargets::of(base)?.is_some() {
            1.75 * overlay.get("comp", "s_w").unwrap_or(1.0)
        } else {
            overlay.get("comp", "s_w").unwrap_or(1.0)
        },
        p_crack: if profile.p_crack.is_some() {
            if crate::it4::EgrTargets::of(base)?.is_some() {
                r.p_co - cond.p_amb_pa
            } else {
                r.p_co - r.p_amb - 0.5 * p_span
            }
        } else if base.params.groups.contains_key("wg_reg") {
            base.s("wg_reg", "p_crack_pa")?
        } else {
            0.0
        },
        exhaust_area: exhaust_area(base, r.w_air + r.w_fuel, 760.0, 0.52)?,
        g_mc: 961.0,
        g_oc: 806.0,
        c_p0: 0.0,
        c_i: 325.253,
        c_e: 203.912,
        x_cv: 0.15,
        theta_g: 0.7,
        wall_exponent: 0.8,
        cd_iv: 0.5,
        dur: [80.0, 0.0, 0.0],
    };
    let p_mot_sibling = if profile.a0.is_some() {
        base.s("rated", "p_mot_sibling_w")?
    } else {
        0.0
    };
    let omega_mot_sibling = base
        .s("rated", "omega_mot_sibling_rad_per_s")
        .unwrap_or(r.omega);
    let q_rej_t = base.s("rated", "q_rej_w")?;

    let mut guesses: Vec<Option<SteadyGuess>> = vec![None; cal_points.len()];
    guesses[0] = Some(rated_guess(base, &overlay)?);
    let mut mot_guess = Some(motoring_guess(base, &overlay)?);
    let mut specs = vec![
        PointSpec {
            omega_rad_per_s: 0.0,
            q_fuel_kg: 0.0,
            fan_on_crank: false,
        };
        cal_points.len()
    ];
    let mut iterations = 0;
    let mut max_change = f64::INFINITY;
    let mut points = Vec::new();
    let mut motoring = None;
    let mut smoke_ratio = f64::NAN;
    // The fit of the last iteration whose points all solved; a failed solve, or a fit
    // outside the plant's parameter domain, halves the step from it (under-relaxation) up
    // to MAX_RELAXATIONS times.
    let mut solved_fit: Option<Fitted> = None;
    let mut relaxations = 0;
    // Full-load EGR (the IT4 variant, I6): every calibration point is solved at its
    // target EGR fraction, ramped in over the first EGR_RAMP iterations; the EGR valve
    // command and flow of each point are kept between iterations.
    let egr = crate::it4::EgrTargets::of(base)?;
    let mut egr_u = vec![0.0; cal_points.len()];
    let mut egr_w = vec![0.0; cal_points.len()];
    // Synthetic rated-speed part-load states (fractions of rated fuel; zero OEM data)
    // break the full-load speed/fuel collinearity when fitting (W1)-(W2) from the
    // crank-angle level.
    const WALL_PART_LOAD_FRACTIONS: [f64; 3] = [0.85, 0.70, 0.55];
    let mut pl_guesses: [Option<SteadyGuess>; 3] = [None, None, None];
    let pl_w = [0.0; 3];
    // The EGR valve solve at every point leaves a noise floor in the fitted values.
    let tolerance = if egr.is_some() {
        opts.tolerance.max(EGR_TOLERANCE)
    } else {
        opts.tolerance
    };
    let mut ramp = 0.0_f64;
    while iterations < opts.max_iterations {
        iterations += 1;
        fit.write(&mut overlay, &profile);
        // A fitted value the plant does not accept (a generated map coefficient outside its
        // range after a long step from a far start) is a failed iteration like a failed
        // solve.
        let built = base
            .with_overlay(&overlay)
            .and_then(|m| m.plant(CrankMode::Speed, &cond).map(|p| (m, p)));
        let (model, mut plant) = match built {
            Ok(mp) => mp,
            Err(e) => match solved_fit {
                Some(prev) if relaxations < MAX_RELAXATIONS => {
                    relaxations += 1;
                    fit = prev.toward(&fit, 0.5);
                    continue;
                }
                _ => return Err(e),
            },
        };

        // Calibration points, rated first; each guess is the point's own previous
        // solution or, the first time, the previous point's.
        ramp = (f64::from(u32::try_from(iterations).unwrap_or(u32::MAX)) / EGR_RAMP).min(1.0);
        // `relaxed`: the steady solves' last resort, a guess relaxed towards the ambient,
        // used only once the calibration's own fallback (the step halving below) is spent.
        let mut solve_all =
            |relaxed: bool| -> Result<(Vec<Point>, Vec<Point>, Point, SteadyGuess), BenchError> {
                let mut pts = Vec::with_capacity(cal_points.len());
                let mut new_guesses = guesses.clone();
                let mut new_specs = specs.clone();
                let mut new_u = egr_u.clone();
                let mut new_w = egr_w.clone();
                for (i, &(w, tq, bsfc)) in cal_points.iter().enumerate() {
                    let spec = PointSpec {
                        omega_rad_per_s: w,
                        q_fuel_kg: fuel_per_cycle_kg(bsfc, tq, n_cyl),
                        fan_on_crank: false,
                    };
                    let guess = new_guesses[i]
                        .clone()
                        .or_else(|| new_guesses[i - 1].clone());
                    let from = (i > 0)
                        .then(|| new_guesses[i - 1].as_ref().map(|g| (&new_specs[i - 1], g)))
                        .flatten();
                    let (p, next) = match &egr {
                        Some(e) => {
                            let sol = crate::it4::solve_egr_with(
                                &model,
                                &mut plant,
                                &spec,
                                guess.as_ref(),
                                from,
                                ramp * e.fraction(w),
                                new_u[i],
                                relaxed,
                            )?;
                            new_u[i] = sol.u + sol.u_thr;
                            new_w[i] = sol.w_egr_kg_per_s;
                            (sol.point, sol.guess)
                        }
                        None if relaxed => {
                            solve_continued_or_relaxed(&mut plant, &spec, guess.as_ref(), from)?
                        }
                        None => solve_continued(&mut plant, &spec, guess.as_ref(), from)?,
                    };
                    new_guesses[i] = Some(next);
                    new_specs[i] = spec;
                    pts.push(p);
                }
                // Synthetic rated-speed part-load points for wall-heat map generation
                // (EGR closed when present: fast single solve without actuator search,
                // spanning fuel/air ratio independently of speed).
                let mut pl_pts = Vec::with_capacity(WALL_PART_LOAD_FRACTIONS.len());
                let mut new_pl_guesses = pl_guesses.clone();
                let mut prev_pl_spec = new_specs[0];
                let mut prev_pl_guess = new_guesses[0].clone();
                if egr.is_some() {
                    crate::it4::hold(&model, &mut plant, new_specs[0].omega_rad_per_s, [0.0, 0.0])?;
                }
                for (i, &frac) in WALL_PART_LOAD_FRACTIONS.iter().enumerate() {
                    let spec = PointSpec {
                        omega_rad_per_s: new_specs[0].omega_rad_per_s,
                        q_fuel_kg: frac * new_specs[0].q_fuel_kg,
                        fan_on_crank: false,
                    };
                    let guess = new_pl_guesses[i].clone().or_else(|| prev_pl_guess.clone());
                    let from = prev_pl_guess.as_ref().map(|g| (&prev_pl_spec, g));
                    let (p, next) = if relaxed {
                        solve_continued_or_relaxed(&mut plant, &spec, guess.as_ref(), from)?
                    } else {
                        solve_continued(&mut plant, &spec, guess.as_ref(), from)?
                    };
                    new_pl_guesses[i] = Some(next.clone());
                    prev_pl_spec = spec;
                    prev_pl_guess = Some(next);
                    pl_pts.push(p);
                }
                // Motoring at the friction calibration speed, unfueled, water pump on the crank.
                let spec = PointSpec {
                    omega_rad_per_s: omega_mot_sibling,
                    q_fuel_kg: 0.0,
                    fan_on_crank: false,
                };
                let from = new_guesses[0].as_ref().map(|g| (&new_specs[0], g));
                // Motored with the EGR valve closed (no EGR in a motoring friction test).
                if egr.is_some() {
                    crate::it4::hold(&model, &mut plant, omega_mot_sibling, [0.0, 0.0])?;
                }
                let (mot, next) = if relaxed {
                    solve_continued_or_relaxed(&mut plant, &spec, mot_guess.as_ref(), from)?
                } else {
                    solve_continued(&mut plant, &spec, mot_guess.as_ref(), from)?
                };
                guesses = new_guesses;
                specs = new_specs;
                egr_u = new_u;
                egr_w = new_w;
                pl_guesses = new_pl_guesses;
                Ok((pts, pl_pts, mot, next))
            };
        let solved = match solve_all(false) {
            Ok(x) => x,
            Err(e) => match solved_fit {
                Some(prev) if relaxations < MAX_RELAXATIONS => {
                    relaxations += 1;
                    fit = prev.toward(&fit, 0.5);
                    continue;
                }
                // The step halving is spent (or there is no solved fit to halve from): the
                // steady solves' last resort before giving up.
                _ => solve_all(true).map_err(|_| e)?,
            },
        };
        let (pts, pl_pts, mot, next) = solved;
        points = pts;
        mot_guess = Some(next);
        solved_fit = Some(fit);
        let old = fit;
        let rp = &points[0];
        // Crank-angle level (crank-angle design, Section 10) at the plant's states: the
        // intake discharge coefficient from the rated air flow at the target charge
        // density (W ∝ p_im), so it does not chase the boost error; the mixing-controlled
        // duration at each η_cal point from the published torque, then a quadratic.
        let ca_old = CaFit {
            cd_iv: old.cd_iv,
            dur_d_deg: old.dur,
        };
        fit.cd_iv = ca::fit_cd_iv(
            &model,
            &ca_old,
            rp,
            (r.w_air * rp.p_im_pa / r.p_im) * (1.0 + egr_w[0] / rp.w_air_kg_per_s),
            old.cd_iv,
        )?;
        let mut xs = Vec::with_capacity(n_eta);
        let mut ds = Vec::with_capacity(n_eta);
        for (p, &(_, tq, _)) in points.iter().zip(&cal_points).take(n_eta) {
            let x = p.spec.omega_rad_per_s * 30.0 / PI / 1000.0;
            let d0 = old.dur[0] + old.dur[1] * x + old.dur[2] * x * x;
            let ca_fit = CaFit {
                cd_iv: fit.cd_iv,
                dur_d_deg: old.dur,
            };
            xs.push(x);
            ds.push(ca::fit_duration(&model, &ca_fit, p, tq, d0)?);
        }
        fit.dur = fit_quadratic(&xs, &ds)
            .ok_or_else(|| BenchError::Calibration("singular duration fit".into()))?;
        // The mean-value maps generated from the crank-angle level at every calibration
        // point (crank-angle design, Section 8).
        let bank = Bank::new(ca::bank_params(
            &model,
            &CaFit {
                cd_iv: fit.cd_iv,
                dur_d_deg: fit.dur,
            },
        )?)?;
        let cas = points
            .iter()
            .map(|p| ca::ca_point(&model, &bank, p, None))
            .collect::<Result<Vec<_>, _>>()?;
        let geo = cylinder_params(&model.params, "cyl")?.geometry;
        // Volumetric efficiency: each point's η_n scaled by the air-flow ratio, then a
        // quadratic in speed.
        let mut xs = Vec::with_capacity(points.len());
        let mut ys = Vec::with_capacity(points.len());
        for ((p, c), w_egr) in points.iter().zip(&cas).zip(&egr_w) {
            let x = p.spec.omega_rad_per_s * 30.0 / PI / 1000.0;
            let eta_n = old.c_v[0] + old.c_v[1] * x + old.c_v[2] * x * x;
            xs.push(x);
            ys.push(eta_n * c.w_air_kg_per_s / (p.w_air_kg_per_s + w_egr));
        }
        fit.c_v = fit_quadratic(&xs, &ys)
            .ok_or_else(|| BenchError::Calibration("singular c_v fit".into()))?;
        // Pumping (P1) with c_p1 = 1: least squares for c_p0 and c_i, c_e = c_i r_v with
        // r_v the squared ratio of the effective valve areas at peak lift.
        // The motored point enters too: it sets the pumping share of the motoring power
        // the friction constant is calibrated on.
        let ca_mot = ca::ca_point(&model, &bank, &mot, None)?;
        (fit.c_p0, fit.c_i, fit.c_e) = derive::fit_pumping_map(
            &model.gas,
            &geo,
            &bank,
            points.iter().zip(&cas).chain([(&mot, &ca_mot)]),
            egr.is_some(),
        );
        // Peak pressure (P2): x_cv scales the rise over the motored peak.
        let cylp = cylinder_params(&model.params, "cyl")?;
        fit.x_cv = derive::fit_peak_x_cv(&geo, cylp.peak.n_c, old.x_cv, points.iter().zip(&cas));
        // Wall heat (W1)–(W2): shape (wall_exponent <= 0.8, theta_g) and level (hA)_ref
        // by least squares on the crank-angle wall heat across the calibration speeds and
        // synthetic rated-speed part-load states; heat rejection is a prediction.
        let mdot_ref = model.s("cyl", "mdot_ref_kg_per_s")?;
        let afr = model.gas.afr_stoich();
        let pl_cas = pl_pts
            .iter()
            .map(|p| ca::ca_point(&model, &bank, p, None))
            .collect::<Result<Vec<_>, _>>()?;
        let xs_w: Vec<(f64, f64, f64, f64)> = points
            .iter()
            .zip(&cas)
            .zip(&egr_w)
            .chain(pl_pts.iter().zip(&pl_cas).zip(&pl_w))
            .map(|((p, c), w_egr)| {
                let mdot_e = p.w_air_kg_per_s + p.mdot_fuel_kg_per_s + w_egr;
                // Match CylinderBank::evaluate's fresh-O2 equivalence ratio: recirculated
                // lean exhaust carries unburned O2 fraction (1 - f_im).
                let lambda =
                    (p.w_air_kg_per_s + w_egr) * (1.0 - p.f_im) / (afr * p.mdot_fuel_kg_per_s);
                let eta_c = cylp.comb.eta_c(lambda, 0.0);
                let dt_ad = eta_c * p.mdot_fuel_kg_per_s * cylp.fuel.lhv_j_per_kg
                    / (mdot_e * model.gas.cp_j_per_kg_k(1000.0, p.f_to));
                (mdot_e / mdot_ref, p.t_im_k - p.t_metal_k, dt_ad, c.q_wall_w)
            })
            .collect();
        (fit.wall_exponent, fit.theta_g, fit.ha_ref) =
            derive::fit_wall_heat_map(&xs_w, (old.wall_exponent, old.theta_g));
        // Wastegate opening pressure: for engine 1's wastegated alternative, regulates the
        // rated boost directly; for full-load EGR (IT4), opens right above curve C's rated
        // compressor outlet pressure so the wastegate stays closed at curve C and on lower-
        // power ratings (allowing boost to drop naturally with load) while opening smoothly
        // on higher-power ratings (91-102 kW).
        if profile.p_crack.is_some() {
            if egr.is_some() {
                fit.p_crack = r.p_co - cond.p_amb_pa;
            } else {
                fit.p_crack = old.p_crack + (r.p_im - rp.p_im_pa);
            }
        }
        // Turbine flow factor from the smoke constraint (E16): the smoke-limited fuel over
        // the published fuel at the constraint speeds, the smallest ratio binding. A
        // smaller turbine raises the low-speed boost; the exponent damps the update
        // (boost ∝ s_W,t^-0.57 at 1000 rpm with the wastegate closed; the exponent 0.6 keeps the
        // first steps from a far start inside the solver's reach).
        let ctrl = Controller::new(controller_params(&model, 1.0e-3)?, 0.0);
        smoke_ratio = points
            .iter()
            .filter(|p| is_air(p.spec.omega_rad_per_s))
            .map(|p| {
                ctrl.smoke_fuel(p.p_im_pa, p.t_cac_out_k, p.spec.omega_rad_per_s) / p.spec.q_fuel_kg
            })
            .fold(f64::INFINITY, f64::min);
        if profile.map_factors_fixed {
            // The maker's turbine flow curve with its transfer factor: nothing to size.
        } else if egr.is_some() {
            // IT4: wastegate closed at curve C, split-range exhaust throttle supplies EGR
            // back pressure per CTM114619 p.504; turbine flow factor sized to rated boost.
            fit.s_w_t = old.s_w_t * (rp.p_im_pa / r.p_im).powf(2.5);
        } else if profile.turbine_on_boost {
            // Engine 2 (fixed wastegate): the turbine flow factor is sized to the rated boost.
            fit.s_w_t = old.s_w_t * (rp.p_im_pa / r.p_im).powf(1.75);
        } else if smoke_ratio.is_finite() {
            fit.s_w_t = old.s_w_t * smoke_ratio.powf(0.6);
        }
        // Compressor efficiency factor: the target isentropic efficiency from the
        // published outlet temperature at the target pressure ratio, over the model's.
        let air = model
            .gas
            .mixture(0.0)
            .map_err(|e| BenchError::Calibration(e.to_string()))?;
        let t2s = air
            .temperature_after_isentropic(rp.t_ci_k, r.p_co / rp.p_ci_pa)
            .map_err(|e| BenchError::Calibration(e.to_string()))?;
        let h = |t: f64| model.gas.h_j_per_kg(t, 0.0);
        let eta_target = (h(t2s) - h(rp.t_ci_k)) / (h(r.t_co) - h(rp.t_ci_k));
        if !profile.map_factors_fixed {
            fit.s_eta = old.s_eta * eta_target / rp.eta_comp;
        }
        // Conductances (A29) and the exhaust restriction at the rated state.
        (fit.g_mc, fit.g_oc) = derive::thermal_conductances(&model, rp)?;
        fit.exhaust_area = exhaust_area(&model, rp.w_exh_kg_per_s, rp.t_to_k, rp.f_to)?;
        let a_filter_old = overlay.get("dpf", "area_m2");
        let line_change = match derive::exhaust_line_leaves(
            &model,
            &mut overlay,
            rp.w_exh_kg_per_s,
            rp.t_to_k,
            rp.f_to,
        )? {
            Some(a) => a_filter_old.map_or(f64::INFINITY, |a0| ((a - a0) / a0).abs()),
            None => 0.0,
        };
        // Step 2: friction constant from the sibling's motoring power, unless the
        // parameter set fixes it.
        let stroke = cylinder_params(&model.params, "cyl")?.geometry.stroke_m;
        let v_d = cylinder_params(&model.params, "cyl")?.geometry.v_d_m3();
        if profile.a0.is_some() {
            let (_, mut friction, _) = crank_parts(&model.params, "crank", stroke)?;
            friction
                .calibrate_a0(&MotoringPoint {
                    n_rpm: omega_mot_sibling * 30.0 / PI,
                    p_motoring_w: p_mot_sibling,
                    p_accessories_w: mot.p_wp_w,
                    pmep_pa: mot.pmep_pa,
                    p_max_pa: mot.p_max_pa,
                    v_d_m3: v_d,
                })
                .map_err(|e| BenchError::Calibration(e.to_string()))?;
            fit.a0_pa = friction
                .model()
                .ok_or_else(|| BenchError::Calibration("friction is not Chen-Flynn".into()))?
                .a0_pa;
        }
        // Step 3: η_cal speed polynomial from the torque at the calibration points.
        let mut xs = Vec::new();
        let mut ys = Vec::new();
        for (p, &(_, tq, _)) in points.iter().zip(&cal_points).take(n_eta) {
            let n_hat = p.spec.omega_rad_per_s * 30.0 / PI / 1000.0;
            let eta_cal = old.c_n[0] + old.c_n[1] * n_hat + old.c_n[2] * n_hat * n_hat;
            let imep_needed = p.imep_g_pa + 4.0 * PI * (tq - p.torque_n_m) / v_d;
            xs.push(n_hat);
            ys.push(eta_cal * imep_needed / p.imep_g_pa);
        }
        fit.c_n = fit_quadratic(&xs, &ys)
            .ok_or_else(|| BenchError::Calibration("singular eta_cal fit".into()))?;
        // Under-relaxation of the whole update where the profile asks for it (engine 2,
        // whose three calibration points determine every quadratic exactly).
        if profile.relax < 1.0 {
            fit = old.toward(&fit, profile.relax);
        } else if egr.is_some() {
            // Full-load EGR couples the turbine, the wastegate and the valve at every
            // point: half steps.
            fit = old.toward(&fit, EGR_RELAX);
        }

        max_change = old
            .as_array()
            .iter()
            .zip(fit.as_array())
            .zip(Fitted::SCALES)
            .map(|((a, b), scale)| ((b - a) / a.abs().max(scale)).abs())
            .fold(line_change, |acc, v| {
                if acc.is_finite() && v.is_finite() {
                    acc.max(v)
                } else {
                    f64::INFINITY
                }
            });
        if opts.verbose {
            eprintln!(
                "it {iterations}: W {:.5}/{:.5} p_im {:.0}/{:.0} T_co {:.2}/{:.2} Q_rej {:.0}/{:.0} \
                 tq {:?} | c_v {:?} cd {:.4} dur {:?} pump ({:.0}, {:.1}) x_cv {:.4} | c_n {:?} a0 {:.0} hA {:.3} s_eta {:.4} s_wt {:.4} \
                 p_crack {:.0} smoke {:.4} A_exh {:.3e} | change {:.2e}",
                rp.w_air_kg_per_s,
                r.w_air,
                rp.p_im_pa,
                r.p_im,
                rp.t_co_k,
                r.t_co,
                rp.q_rej_w,
                q_rej_t,
                points
                    .iter()
                    .map(|p| (p.torque_n_m * 10.0).round() / 10.0)
                    .collect::<Vec<_>>(),
                fit.c_v,
                fit.cd_iv,
                fit.dur,
                fit.c_p0,
                fit.c_i,
                fit.x_cv,
                fit.c_n,
                fit.a0_pa,
                fit.ha_ref,
                fit.s_eta,
                fit.s_w_t,
                fit.p_crack,
                smoke_ratio,
                fit.exhaust_area.unwrap_or(f64::NAN),
                max_change
            );
        }
        motoring = Some(mot);
        if max_change < tolerance && (egr.is_none() || ramp >= 1.0) {
            break;
        }
    }
    if !max_change.is_finite() || max_change >= tolerance || (egr.is_some() && ramp < 1.0) {
        return Err(BenchError::Calibration(format!(
            "no convergence in {iterations} iterations: last relative change {max_change:.3e}"
        )));
    }
    // The final values are those the last points were solved with plus the last update,
    // which changed none by more than the tolerance.
    fit.write(&mut overlay, &profile);
    let rp = &points[0];
    let mot = motoring.ok_or_else(|| BenchError::Calibration("no iteration ran".into()))?;
    overlay.record = vec![
        (
            "base_params_hash".into(),
            format!("\"{}\"", base.params.hash()),
        ),
        ("iterations".into(), iterations.to_string()),
        ("max_relative_change".into(), format!("{max_change:?}")),
        (
            "rated_air_flow_kg_per_s".into(),
            format!("[{:?}, {:?}]", rp.w_air_kg_per_s, r.w_air),
        ),
        (
            "rated_p_im_pa".into(),
            format!("[{:?}, {:?}]", rp.p_im_pa, r.p_im),
        ),
        (
            "rated_t_co_k".into(),
            format!("[{:?}, {:?}]", rp.t_co_k, r.t_co),
        ),
        (
            "smoke_fuel_over_full_load_fuel".into(),
            format!("{smoke_ratio:?}"),
        ),
        (
            "rated_q_rej_w".into(),
            format!("[{:?}, {:?}]", rp.q_rej_w, q_rej_t),
        ),
        (
            "calibration_torque_n_m".into(),
            format!(
                "[{}]",
                points
                    .iter()
                    .zip(&cal_points)
                    .take(n_eta)
                    .map(|(p, c)| format!("[{:?}, {:?}]", p.torque_n_m, c.1))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        ),
        ("motored_pmep_pa".into(), format!("{:?}", mot.pmep_pa)),
        ("motored_p_max_pa".into(), format!("{:?}", mot.p_max_pa)),
    ];
    if egr.is_some() {
        overlay.record.push((
            "egr_valve_and_fraction".into(),
            format!(
                "[{}]",
                points
                    .iter()
                    .zip(egr_u.iter().zip(&egr_w))
                    .map(|(p, (u, w))| format!("[{u:?}, {:?}]", w / (p.w_air_kg_per_s + w)))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        ));
        overlay
            .record
            .push(("smoke_constraint_check".into(), format!("{smoke_ratio:?}")));
        overlay.set(
            "turb",
            "s_w_t",
            fit.s_w_t,
            "calibrated",
            "rated intake manifold pressure air.intake_manifold_pressure with the wastegate \
             set to the PWX overboost limit (I25) and split-range EGR valve + exhaust throttle \
             supplying full-load EGR (I6, I7; CTM114619 p.504); the smoke constraint at 1000 rpm \
             is a check (record)",
        );
    }
    Ok(Calibration {
        overlay,
        iterations,
        max_change,
        points,
        motoring: mot,
    })
}
