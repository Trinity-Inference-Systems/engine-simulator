//! Calibration of engine 3 (VGT, EGR and ICP design, Section 7): one fixed-point loop
//! per variant over the calibration ratings' two Appendix A points.
//!
//! Every calibration point is solved at its published fuel (the certification table's
//! fuel rate, `controller.q_*` of the parameter set): the VGT position is solved so that
//! the exhaust back pressure is the controller's target (the VGT loop at steady state),
//! with the EGR valve at the position that gives the full-load EGR fraction (N32) and the
//! ICP at its target. The brake torque is a result. From those states each iteration
//! updates:
//!
//! | Quantity | Class | From |
//! |---|---|---|
//! | `comp.s_eta`, `turb.vgt_eta_loss` | calibrated | mean boost of the calibration ratings at rated and at peak torque (damped chord) |
//! | EGR valve position at each calibration point | calibrated per point | the full-load EGR fraction N32 (with fuel and vane for torque and EBP) |
//! | `controller.egr_*` | calibrated | EGR valve lines: least squares in fuel of the calibration positions, per speed |
//! | `turb.s_w_t` | derived | the base rating's rated vane position at N30 |
//! | controller EBP and ICP lines (`ebp_*`, `icp_*`) | calibrated | published EBP and ICP of the calibration ratings against their fuel, least squares per speed (N17) |
//! | `ca_design.dur_rated_deg`, `ca_design.dur_peak_deg`, `ca.dur_d*_deg` | calibrated | linear mixing-controlled burn duration (N25, inside `[dur_min_deg, dur_max_deg]`): the mean relative error of the torque at the published fuel over the calibration points is zero at both rated speed and peak-torque speed |
//! | `cyl.c_v*`, `c_p0_pa`, `c_i`, `c_e`, `x_cv`, `theta_g`, `wall_exponent`, `ha_ref_w_per_k`, `c_0`, `c_n1`, `c_n2` | derived | generated from the crank-angle level at the calibration points (crank-angle design, Section 8), the indicated-efficiency level included |
//! | orifice areas, cooler and radiator design points, wall heat, turbocharger scaling, thermal conductances, ICP pump and regulator | derived | the base rating's rated state and the assumptions |
//!
//! The held-out ratings never enter the fit. Their published fuel is the full-load limit
//! of their controller, as it is for the calibration ratings; their torque at that fuel,
//! boost, back pressure and ICP are compared in [`super::validate`].

use std::f64::consts::PI;

use esim_engine::description::cylinder_params;
use esim_engine::{CrankMode, SteadyGuess};
use esim_plant::{
    Arrangement, Coolant, Side, effective_area_from_dp, effectiveness, ntu_for_effectiveness,
};

use esim_cycle::Bank;

use crate::ca::{self, CaFit};
use crate::derive::form_z_r0;
use crate::error::BenchError;
use crate::model::{EngineModel, Overlay};

use super::point::{
    Context, DtPoint, DtSpec, Solved, Targets, solve_egr_fraction, solve_targets, solve_vgt_loop,
    solve_with_dp_check,
};
use super::{Rating, Which, maps, ratings};

/// Options of the calibration loop.
#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Largest relative change of every overlay leaf at which the loop stops.
    pub tolerance: f64,
    /// Iteration cap.
    pub max_iterations: usize,
    /// Print each iteration to standard error.
    pub verbose: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            tolerance: 1.0e-6,
            max_iterations: 600,
            verbose: false,
        }
    }
}

/// One solved Appendix A point.
#[derive(Clone, Debug)]
pub struct RatingPoint {
    /// Index of the rating in [`ratings`].
    pub rating: usize,
    /// Which point.
    pub which: Which,
    /// The steady state.
    pub point: DtPoint,
    /// The VGT ran out of travel before reaching the back-pressure target.
    pub vgt_saturated: bool,
}

/// The result of a calibration.
#[derive(Clone, Debug)]
pub struct Calibration {
    /// The overlay.
    pub overlay: Overlay,
    /// Iterations performed.
    pub iterations: usize,
    /// Largest relative change of the last iteration.
    pub max_change: f64,
    /// Every rating's two points at the final parameters, calibration and held out.
    pub points: Vec<RatingPoint>,
    /// The converged overlay and calibration-point states, to start another calibration
    /// of the variant from (parameter continuation).
    pub warm: WarmStart,
}

/// A converged calibration's overlay and calibration-point states (fuel, vane, valve and
/// steady guess), from which [`calibrate_from`] starts the calibration of the same
/// variant with changed assumptions instead of from first estimates, and
/// [`super::validate::validate_from`] the base rating's points.
#[derive(Clone, Debug)]
pub struct WarmStart {
    overlay: Overlay,
    states: Vec<Vec<PointState>>,
}

impl WarmStart {
    /// Fuel (kg), VGT position and steady guess of the base rating's (the first, a
    /// calibration rating) point `which`.
    #[must_use]
    pub fn base_point(&self, which: Which) -> Option<(f64, f64, &SteadyGuess)> {
        let s = self.states.first()?.get(which.index())?;
        Some((s.q, s.x_vgt, s.guess.as_ref()?))
    }
}

/// Initial pumping and valve-loss constants before the crank-angle level generates them
/// (engine 1's first-pass stand-ins, cylinder design worked example).
const C_I_START: f64 = 325.253;
const C_E_START: f64 = 203.912;
/// Floor of the peak-pressure rise factor: the crank-angle peak can fall below the
/// polytropic motored estimate of (P2) when combustion starts late, which (P2) cannot
/// follow; the floor keeps the factor positive, as the cylinder model requires.
const X_CV_MIN: f64 = 0.005;
/// Step halvings after a failed solve, per iteration.
const MAX_RELAXATIONS: u32 = 8;
/// Torque fractions of a cold start's first solves: the published boost of a guess at full
/// load can lie past the compressor's map, from part load the steady solve follows.
const COLD_TORQUE_STEPS: [f64; 4] = [0.4, 0.6, 0.8, 1.0];
/// Step of the load fraction of a cold start, and its smallest value after halvings.
const COLD_STEP: f64 = 0.2;
const COLD_STEP_MIN: f64 = 0.2 / 64.0;
/// Initial EGR valve position of the loop.
const EGR_START: f64 = 0.3;

/// Smallest EGR cooler reference flow as a fraction of the rated air flow: the peak-torque
/// EGR rates of the calibration (N32) are of this order.
const EGR_REF_FRACTION: f64 = 0.1;

/// Sensitivity estimate of the mean boost errors at rated and at peak torque (Pa) to
/// `comp.s_eta` and `turb.vgt_eta_loss`, the chord of the knob update.
const JAC_START: [[f64; 2]; 2] = [[200.0e3, -15.0e3], [150.0e3, -60.0e3]];
/// Largest relative change of the turbine flow factor per iteration: larger steps move the
/// peak-torque vane position faster than its warm start follows.
const S_WT_STEP: f64 = 0.05;
/// Largest step of the full-load EGR fraction between continuation stages.
const EGR_STAGE_STEP: f64 = 0.05;
/// Largest relative change at which an intermediate continuation stage ends.
const STAGE_TOLERANCE: f64 = 1.0e-4;
/// Fraction of the chord step of the boost knobs taken per iteration.
const KNOB_DAMPING: f64 = 0.5;
/// Largest change of either boost knob per iteration.
const KNOB_STEP: f64 = 0.05;
/// Chord gain of each speed's burn duration on its mean relative torque error: with the
/// one-iteration lag between the crank-angle duration update and the mean-value torque
/// solve (`d torque / d ln dur ~ -0.3`), gain `0.85` gives loop gain `~0.25` (near
/// critical damping, no spiral overshoot).
const DUR_GAIN: f64 = 0.85;
/// Largest relative change of the burn-duration scale per iteration.
const DUR_STEP: f64 = 0.03;

/// The steady states the loop carries from one iteration to the next.
#[derive(Clone, Debug)]
struct PointState {
    q: f64,
    x_vgt: f64,
    x_egr: f64,
    guess: Option<SteadyGuess>,
}

/// The full-load EGR fractions `[rated, peak]` of `m` (N32).
fn egr_fractions(m: &EngineModel) -> Result<[f64; 2], BenchError> {
    Ok([
        m.s("controller", "egr_fraction_rated")?,
        m.s("controller", "egr_fraction_peak")?,
    ])
}

/// Writes the per-speed burn durations `[rated, peak]` (deg CA) and the linear duration
/// polynomial `d0 + d1 * (n / 1000)` (`d2 = 0`, two speeds) through them.
fn write_duration(o: &mut Overlay, omega: [f64; 2], dur_deg: [f64; 2]) {
    let x_rated = omega[0] * 30.0 / PI / 1000.0;
    let x_peak = omega[1] * 30.0 / PI / 1000.0;
    let d1 = (dur_deg[0] - dur_deg[1]) / (x_rated - x_peak);
    let d0 = dur_deg[1] - d1 * x_peak;
    o.set(
        "ca_design",
        "dur_rated_deg",
        dur_deg[0],
        "calibrated",
        "mixing-controlled burn duration at rated speed (N25), within [dur_min_deg, \
         dur_max_deg]: the mean relative error of the brake torque at the published fuel \
         (rating.certification_fuel_rate) over the calibration ratings' rated points is zero",
    );
    o.set(
        "ca_design",
        "dur_peak_deg",
        dur_deg[1],
        "calibrated",
        "mixing-controlled burn duration at peak-torque speed (N25), within [dur_min_deg, \
         dur_max_deg]: the mean relative error of the brake torque at the published fuel \
         (rating.certification_fuel_rate) over the calibration ratings' peak-torque points is zero",
    );
    o.set(
        "ca",
        "dur_d0_deg",
        d0,
        "calibrated",
        "linear mixing-controlled burn duration in n/1000 rpm through ca_design.dur_rated_deg \
         and ca_design.dur_peak_deg (N25)",
    );
    o.set("ca", "dur_d1_deg", d1, "calibrated", "as dur_d0_deg");
    o.set(
        "ca",
        "dur_d2_deg",
        0.0,
        "calibrated",
        "two speeds: no quadratic term (N25)",
    );
}

/// A line `p = a + b q` through the points by least squares (flat through the mean when
/// every fuel is equal), as two points on it at the smallest and largest fuel.
fn line(qs: &[f64], ps: &[f64]) -> [(f64, f64); 2] {
    let n = qs.len() as f64;
    let qm = qs.iter().sum::<f64>() / n;
    let pm = ps.iter().sum::<f64>() / n;
    let sqq: f64 = qs.iter().map(|q| (q - qm) * (q - qm)).sum();
    let sqp: f64 = qs.iter().zip(ps).map(|(q, p)| (q - qm) * (p - pm)).sum();
    let b = if sqq > 0.0 { sqp / sqq } else { 0.0 };
    let lo = qs.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = qs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    [(lo, pm + b * (lo - qm)), (hi, pm + b * (hi - qm))]
}

fn write_line(o: &mut Overlay, name: &str, which: Which, pts: [(f64, f64); 2], text: &str) {
    let w = match which {
        Which::Rated => "rated",
        Which::Peak => "peak",
    };
    o.set(
        "controller",
        &format!("{name}_{w}_q0_kg"),
        pts[0].0,
        "calibrated",
        text,
    );
    o.set(
        "controller",
        &super::value_key(name, w, 0),
        pts[0].1,
        "calibrated",
        text,
    );
    o.set(
        "controller",
        &format!("{name}_{w}_q1_kg"),
        pts[1].0,
        "calibrated",
        text,
    );
    o.set(
        "controller",
        &super::value_key(name, w, 1),
        pts[1].1,
        "calibrated",
        text,
    );
}

/// Least-squares line `y = c0 + c1 x`.
fn fit_linear(xs: &[f64], ys: &[f64]) -> [f64; 2] {
    let n = xs.len() as f64;
    let xm = xs.iter().sum::<f64>() / n;
    let ym = ys.iter().sum::<f64>() / n;
    let sxx: f64 = xs.iter().map(|x| (x - xm) * (x - xm)).sum();
    let sxy: f64 = xs.iter().zip(ys).map(|(x, y)| (x - xm) * (y - ym)).sum();
    let c1 = if sxx > 0.0 { sxy / sxx } else { 0.0 };
    [ym - c1 * xm, c1]
}

/// Everything that depends only on the base model: written once, before the loop.
fn static_leaves(base: &EngineModel, o: &mut Overlay) -> Result<(), BenchError> {
    if !base
        .params
        .groups
        .get("turb")
        .is_some_and(|g| g.leaves.contains_key("r0"))
    {
        let (r0, r0_ls) = form_z_r0(base)?;
        let note = if r0 == r0_ls {
            String::new()
        } else {
            format!(
                "; the least-squares optimum {r0_ls:.4} on (1.5, 2] is clamped to the design bound"
            )
        };
        o.set(
            "turb",
            "r0",
            r0,
            "derived",
            &format!(
                "upper zero of Form Z: least squares against LiU's Form Q over BSR 0.7-0.95 and \
                 0.8-1.2 x the base point's speed parameter, clamped to [1.55, 2] (N27){note}"
            ),
        );
    }
    let coolant = Coolant::new(base.s("thermal", "glycol_mass_percent")?)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let t_90 = 363.15;
    o.set(
        "thermal",
        "c_coolant_j_per_k",
        coolant.rho_kg_per_m3(t_90)
            * coolant.cp_j_per_kg_k(t_90)
            * base.s("thermal", "coolant_volume_m3")?,
        "derived",
        "rho c_p of the coolant at 90 degC x coolant volume (energy check only)",
    );
    let c = base.conditions()?;
    o.set(
        "thermal",
        "cp_air_j_per_kg_k",
        base.gas.cp_j_per_kg_k(c.t_amb_k, 0.0),
        "derived",
        "c_p of dry air at the test ambient temperature (N1)",
    );
    o.set(
        "thermal",
        "fan_rho_ref_kg_per_m3",
        c.p_amb_pa / (base.gas.r_j_per_kg_k(0.0) * c.t_amb_k),
        "derived",
        "dry air at the test conditions (N1)",
    );
    Ok(())
}

/// The base-rating-state derivations (module table, last row).
#[allow(clippy::too_many_lines)]
fn state_leaves(
    m: &EngineModel,
    rating: &Rating,
    rp: &DtPoint,
    o: &mut Overlay,
) -> Result<(), BenchError> {
    let gas = &m.gas;
    let c = m.conditions()?;
    let b = &rp.base;
    let w_air = b.w_air_kg_per_s;
    // Air cleaner: the restriction N6 at the rated air flow.
    let dp_af = m.s("exhaust_design", "dp_air_filter_pa")?;
    let a = effective_area_from_dp(w_air, dp_af, c.p_amb_pa - dp_af, c.t_amb_k, gas, 0.0)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    o.set(
        "air_filter",
        "area_m2",
        a / m.s("air_filter", "cd")?,
        "derived",
        "effective area for the air cleaner restriction (N6) at the base rating's rated air flow",
    );
    // Charge air cooler: drop and effectiveness N7 at the rated air flow.
    let dp_cac = m.s("cac_design", "dp_pa")?;
    let a = effective_area_from_dp(w_air, dp_cac, b.p_im_pa, b.t_co_k, gas, 0.0)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    o.set(
        "cac",
        "area_m2",
        a / m.s("cac", "cd")?,
        "derived",
        "effective area for the charge air cooler drop (N7) at the base rating's rated air flow \
         into the intake manifold pressure, upstream at the compressor outlet temperature",
    );
    let eps = m.s("cac_design", "eps")?;
    let t_out = b.t_co_k - eps * (b.t_co_k - c.t_amb_k);
    let dh = gas.h_j_per_kg(b.t_co_k, 0.0) - gas.h_j_per_kg(t_out, 0.0);
    let q_cac = w_air * dh;
    let c_hot = q_cac / (b.t_co_k - t_out);
    let c_air = (b.q_rej_w + q_cac) / m.s("cac_design", "cooling_air_dt_k")?;
    let cp_air = gas.cp_j_per_kg_k(c.t_amb_k, 0.0);
    o.set(
        "cac_hx",
        "eps",
        eps,
        "derived",
        "the design effectiveness N7",
    );
    o.set(
        "cac_hx",
        "c_hot_w_per_k",
        c_hot,
        "derived",
        "rated air flow x mean c_p over the cooler at the effectiveness N7",
    );
    o.set(
        "cac_hx",
        "c_cold_w_per_k",
        c_air,
        "derived",
        "cooling-air capacity rate (Q_rej + Q_cac) / cooling-air temperature rise (A2) at the \
         base rating's rated state",
    );
    o.set(
        "cac_hx",
        "mdot_hot_ref_kg_per_s",
        w_air,
        "derived",
        "the base rating's rated air flow",
    );
    o.set(
        "cac_hx",
        "mdot_cold_ref_kg_per_s",
        c_air / cp_air,
        "derived",
        "cooling-air capacity rate / c_p of air at ambient",
    );
    // Coolant pump and radiator (N22).
    let coolant = Coolant::new(m.s("thermal", "glycol_mass_percent")?)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    let t_full = m.s("thermal", "t_full_k")?;
    let cp_c = coolant.cp_j_per_kg_k(t_full);
    let m_c = b.q_rej_w / (cp_c * m.s("thermal_design", "dt_radiator_k")?);
    let c_cool = m_c * cp_c;
    let t_air_in = c.t_amb_k + q_cac / c_air;
    let eps_rad = b.q_rej_w * m.s("thermal_design", "radiator_oversize")?
        / ((t_full - t_air_in) * c_air.min(c_cool));
    o.set(
        "thermal",
        "pump_mdot_ref_kg_per_s",
        m_c,
        "derived",
        "heat rejection at the base rating's rated state / (c_p x the 5 K radiator drop, N22)",
    );
    o.set(
        "thermal",
        "pump_p_ref_w",
        m.s("thermal_design", "pump_dp_pa")? * m_c
            / coolant.rho_kg_per_m3(t_full)
            / m.s("thermal_design", "pump_eta")?,
        "derived",
        "dp_ref x rated coolant volume flow / eta_wp (A31)",
    );
    o.set(
        "thermal",
        "rad_eps",
        eps_rad,
        "derived",
        "radiator rejecting the rated heat with the coolant at the thermostat's full-open \
         temperature and the cooling air raised by the charge air cooler (N22, A7)",
    );
    o.set(
        "thermal",
        "rad_c_hot_w_per_k",
        c_cool,
        "derived",
        "rated coolant flow x c_p",
    );
    o.set(
        "thermal",
        "rad_c_cold_w_per_k",
        c_air,
        "derived",
        "cooling-air capacity rate of the charge air cooler (A2, A7)",
    );
    o.set(
        "thermal",
        "rad_mdot_hot_ref_kg_per_s",
        m_c,
        "derived",
        "rated coolant flow",
    );
    o.set(
        "thermal",
        "rad_mdot_cold_ref_kg_per_s",
        c_air / cp_air,
        "derived",
        "cooling-air capacity rate / c_p of air at ambient",
    );
    let rho_amb = c.p_amb_pa / (gas.r_j_per_kg_k(0.0) * c.t_amb_k);
    o.set(
        "thermal",
        "fan_vdot_ref_m3_per_s",
        c_air / cp_air / rho_amb,
        "derived",
        "cooling-air flow of the rated design point at the test density, fan at its reference \
         speed (rated)",
    );
    // EGR cooler (A17, A10).
    // Reference flow: the rated EGR flow, at least EGR_REF_FRACTION of the rated air flow
    // (the valve is closed at rated full load, N32; the design flow is the cooler's).
    let w_egr = rp.w_egr_kg_per_s.max(EGR_REF_FRACTION * w_air);
    let c_egr_hot = w_egr * gas.cp_j_per_kg_k(b.t_em_k, rp.f_em);
    let m_egr_c = m.s("egr_design", "coolant_fraction")? * m_c;
    let c_egr_cold = m_egr_c * cp_c;
    // The 11.5 in core has the effectiveness A17 at these flows in counterflow; the
    // variant's core has `conductance_ratio` times its conductance.
    let (c_ratio, side) = if c_egr_hot <= c_egr_cold {
        (c_egr_hot / c_egr_cold, Side::Hot)
    } else {
        (c_egr_cold / c_egr_hot, Side::Cold)
    };
    let ntu_ref = ntu_for_effectiveness(
        &Arrangement::Counterflow,
        m.s("egr_design", "eps")?,
        c_ratio,
        side,
    )
    .map_err(|e| BenchError::Derivation(e.to_string()))?;
    o.set(
        "egr_hx",
        "eps",
        effectiveness(
            &Arrangement::Counterflow,
            m.s("egr_design", "conductance_ratio")? * ntu_ref,
            c_ratio,
            side,
        ),
        "derived",
        "counterflow effectiveness at the design flows of the variant's core: the transfer \
         units that give the 11.5 in core the effectiveness A17, times the conductance ratio \
         of the core lengths (egr_design.conductance_ratio)",
    );
    o.set(
        "egr_hx",
        "c_hot_w_per_k",
        c_egr_hot,
        "derived",
        "the base rating's rated EGR flow x c_p of exhaust at the manifold temperature",
    );
    o.set(
        "egr_hx",
        "mdot_hot_ref_kg_per_s",
        w_egr,
        "derived",
        "the base rating's rated EGR flow",
    );
    o.set(
        "egr_hx",
        "mdot_cold_ref_kg_per_s",
        m_egr_c,
        "derived",
        "coolant fraction A10 x rated pump flow",
    );
    o.set(
        "egr_hx",
        "c_cold_w_per_k",
        c_egr_cold,
        "derived",
        "coolant flow through the cooler x c_p",
    );
    // Exhaust side: manifold wall, wall-heat reference flow, catalyst and tailpipe.
    let w_cyl = w_air + rp.w_egr_kg_per_s + b.mdot_fuel_kg_per_s;
    // Six runners merge in the manifold; the Gnielinski estimate uses the total flow in
    // the runner diameter, as for engine 1.
    o.set(
        "wall_em",
        "ha_ref_w_per_k",
        crate::derive::gnielinski_wall_ha(m, w_cyl)?,
        "derived",
        "Gnielinski with the Filonenko friction factor on the runner (N5) at the base rating's \
         rated cylinder-out flow, air transport properties at 750 K (A13)",
    );
    o.set(
        "wall_em",
        "mdot_ref_kg_per_s",
        w_cyl,
        "derived",
        "the base rating's rated cylinder-out flow",
    );
    o.set(
        "cyl",
        "mdot_ref_kg_per_s",
        w_cyl,
        "derived",
        "reference flow of the wall-heat scaling (W1): the base rating's rated cylinder-out flow",
    );
    let w_exh = b.w_exh_kg_per_s;
    let dp_doc = m.s("exhaust_design", "dp_doc_pa")?;
    let dp_tail = m.s("exhaust_design", "dp_tail_pa")?;
    let a = effective_area_from_dp(w_exh, dp_doc, c.p_amb_pa + dp_tail, b.t_to_k, gas, b.f_to)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    o.set(
        "doc",
        "area_m2",
        a / m.s("doc", "cd")?,
        "derived",
        "effective area for the oxidation catalyst drop (N8) at the base rating's rated exhaust \
         flow and turbine outlet temperature",
    );
    let a = effective_area_from_dp(w_exh, dp_tail, c.p_amb_pa, b.t_to_k, gas, b.f_to)
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
    o.set(
        "exhaust",
        "area_m2",
        a / m.s("exhaust", "cd")?,
        "derived",
        "effective area for the pipe and muffler drop (N8) at the base rating's rated exhaust \
         flow and turbine outlet temperature",
    );
    // Turbocharger scaling (turbomachinery design 10): the compressor matched at the base
    // rating's rated point to the plant's air flow and the published boost.
    // The matching factor (N33) puts the rated point at 1/k of the base point's flow, in
    // the map's efficient region with the peak-torque point.
    let ts = crate::derive::turbo_scaling(
        m,
        w_air,
        b.t_ci_k,
        b.p_ci_pa,
        rating.p_im[0] + dp_cac,
        m.s("turbo_base", "flow_match")?,
    )?;
    o.set(
        "comp",
        "s_w",
        ts.s_w,
        "derived",
        "matching factor N33 times the plant's corrected rated air flow of the base rating \
         over the LiU base point's (N28; turbomachinery design 10, step 2)",
    );
    o.set(
        "comp",
        "s_pi",
        ts.s_pi,
        "derived",
        "(Pi_target - 1)/(Pi_base - 1): the base rating's published rated boost plus the cooler \
         drop over the compressor inlet (step 2)",
    );
    o.set(
        "comp",
        "s_n",
        ts.s_n,
        "derived",
        "1/sqrt(s_W), geometric similarity S1",
    );
    o.set(
        "comp",
        "duct_area_m2",
        ts.duct_area_m2,
        "derived",
        "duct of the scaled impeller diameter D2_b sqrt(s_W) (S1)",
    );
    o.set(
        "turb",
        "s_n_t",
        ts.s_n,
        "derived",
        "the compressor's s_N on the common shaft (S1)",
    );
    o.set(
        "turb",
        "r_t_m",
        ts.r_t_m,
        "derived",
        "LiU tip radius x sqrt(s_W) (S1)",
    );
    o.set(
        "tc",
        "inertia_kg_m2",
        ts.inertia_kg_m2,
        "derived",
        "LiU J_tc x s_W^2.5 (S1)",
    );
    o.set(
        "tc",
        "omega_max_rad_per_s",
        ts.omega_max_rad_per_s,
        "derived",
        "scaled map maximum corrected speed (range check bound)",
    );
    // Thermal conductances (A29) at the rated state.
    let (g_mc, g_oc) = crate::derive::thermal_conductances(m, b)?;
    o.set(
        "thermal",
        "g_mc_w_per_k",
        g_mc,
        "derived",
        "((1 - x_pc) Q_wall + (1 - x_fo) P_fric - Q_surf) / 35 K at the base rating's rated \
         state (A29)",
    );
    o.set(
        "thermal",
        "g_oc_w_per_k",
        g_oc,
        "derived",
        "(x_pc Q_wall + x_fo P_fric + P_bearing) / 15 K at the base rating's rated state (A29)",
    );
    Ok(())
}

/// The ICP pump displacement and regulator area (N13, N14) from the largest oil draw at
/// rated speed among `points` and the rated ICP.
fn icp_leaves(
    m: &EngineModel,
    ctx: &Context,
    points: &[(Which, &DtPoint)],
    o: &mut Overlay,
) -> Result<(), BenchError> {
    let icp = ctx.icp;
    let (w_r, q_max, p_r) = points
        .iter()
        .filter(|(w, _)| *w == Which::Rated)
        .map(|(_, p)| (p.spec.omega_rad_per_s, p.spec.q_fuel_kg, p.spec.p_icp_pa))
        .fold((0.0, 0.0, 0.0), |acc, x| if x.1 > acc.1 { x } else { acc });
    let draw = ctx.oil_draw(q_max, w_r);
    let n_pump = icp.pump_ratio * w_r / (2.0 * PI);
    let eta_v = 1.0 - p_r / icp.p_leak_zero_pa;
    let margin = m.s("icp", "pump_margin")?;
    let d = margin * draw / (n_pump * eta_v);
    o.set(
        "icp",
        "d_pump_m3",
        d,
        "derived",
        "pump margin N13 x the largest injector oil draw at rated speed among the variant's \
         calibration ratings, over the pump speed and its volumetric efficiency at the rated ICP",
    );
    // Regulator fully open: pass the whole low-idle delivery at p_open (N14) and also pass
    // the high-idle no-load delivery at the printed high-idle ICP (`p_high_idle_pa`, EGES-270-1
    // Appendix A) with 20 % control headroom (`u = 0.20`) so the IPR never saturates wide open
    // and over-pressurises the rail during no-load high idle.
    let w_lo = m.s("icp", "omega_low_idle_rad_per_s")?;
    let p_open = m.s("icp", "p_open_pa")?;
    let q_lo = d * icp.pump_ratio * w_lo / (2.0 * PI) * (1.0 - p_open / icp.p_leak_zero_pa);
    let f_lo =
        icp.cd * (2.0 / icp.rho_oil_kg_per_m3).sqrt() * p_open / (p_open + icp.p_lin_pa).sqrt();
    let w_hi = m.s("icp", "omega_high_idle_rad_per_s")?;
    let p_hi = m.s("icp", "p_high_idle_pa")?;
    let q_hi = d * icp.pump_ratio * w_hi / (2.0 * PI) * (1.0 - p_hi / icp.p_leak_zero_pa);
    let f_hi = icp.cd * (2.0 / icp.rho_oil_kg_per_m3).sqrt() * p_hi / (p_hi + icp.p_lin_pa).sqrt();
    o.set(
        "icp",
        "a_ipr_m2",
        (q_lo / f_lo).max(q_hi / (0.8 * f_hi)),
        "derived",
        "regulator area that passes the low-idle delivery at p_open (N14) and holds the \
         printed high-idle ICP at no load with 20 % IPR control headroom",
    );
    Ok(())
}

/// The initial overlay: every loop-derived leaf from first estimates (speed-density air
/// flow at the published boost, the published fuel, 20 % EGR, 30 % of the fuel energy to
/// the coolant), the generated maps at their stand-ins.
#[allow(clippy::too_many_lines)]
fn initial(base: &EngineModel, rs: &[Rating], o: &mut Overlay) -> Result<(), BenchError> {
    let r = &rs[0];
    let c = base.conditions()?;
    let gas = &base.gas;
    let bore = base.s("cyl", "bore_m")?;
    let v_d = PI / 4.0 * bore * bore * base.s("cyl", "stroke_m")? * base.s("cyl", "n_cyl")?;
    let w = r.omega[0];
    let rho_im = r.p_im[0] / (gas.r_j_per_kg_k(0.0) * 330.0);
    let w_cyl = 0.9 * rho_im * v_d * w / (4.0 * PI);
    let w_air = 0.8 * w_cyl;
    let q = super::full_load_fuel(base, r)?[0];
    let n_cyl = base.s("cyl", "n_cyl")?;
    let mdot_f = q * n_cyl * w / (4.0 * PI);
    let p_ci = c.p_amb_pa - base.s("exhaust_design", "dp_air_filter_pa")?;
    let p_co = r.p_im[0] + base.s("cac_design", "dp_pa")?;
    let t_co = c.t_amb_k * (p_co / p_ci).powf(0.2857) / 0.72 - c.t_amb_k * (1.0 / 0.72 - 1.0);
    let mut b = crate::point::Point {
        spec: crate::point::PointSpec {
            omega_rad_per_s: w,
            q_fuel_kg: q,
            fan_on_crank: false,
        },
        torque_n_m: r.torque[0],
        power_w: r.power_w,
        mdot_fuel_kg_per_s: mdot_f,
        bsfc_kg_per_j: mdot_f / r.power_w,
        w_air_kg_per_s: w_air,
        w_exh_kg_per_s: w_air + mdot_f,
        w_wg_kg_per_s: 0.0,
        x_wg: 0.0,
        p_ci_pa: p_ci,
        t_ci_k: c.t_amb_k,
        p_co_pa: p_co,
        t_co_k: t_co,
        p_im_pa: r.p_im[0],
        t_im_k: 330.0,
        f_im: 0.1,
        t_cac_out_k: 320.0,
        q_cac_w: 0.0,
        p_em_pa: r.p_em[0],
        t_em_k: 900.0,
        p_to_pa: c.p_amb_pa + 8.0e3,
        t_to_k: 780.0,
        f_to: 0.5,
        t_cyl_out_k: 950.0,
        omega_tc_rad_per_s: 0.0,
        eta_comp: 0.72,
        eta_turb: 0.7,
        imep_g_pa: 0.0,
        pmep_pa: 0.0,
        p_max_pa: 0.0,
        phi: 0.6,
        eta_vol: 0.9,
        q_wall_w: 0.25 * mdot_f * base.s("cyl", "lhv_j_per_kg")?,
        p_fric_w: 0.08 * r.power_w,
        p_wp_w: 0.0,
        p_fan_w: 0.0,
        p_bearing_w: 1.5e3,
        q_rej_w: 0.3 * mdot_f * base.s("cyl", "lhv_j_per_kg")?,
        q_surf_w: 1.0e3,
        q_wa_w: 0.0,
        t_metal_k: 400.0,
        t_coolant_k: 365.0,
        t_oil_k: 375.0,
        t_wall_k: 700.0,
        iterations: 0,
        physical_residual: 0.0,
    };
    b.q_cac_w = w_air * 1005.0 * 0.8 * (t_co - c.t_amb_k);
    let rp = DtPoint {
        spec: DtSpec {
            omega_rad_per_s: w,
            q_fuel_kg: q,
            x_vgt: 0.5,
            x_egr: EGR_START,
            p_icp_pa: r.p_icp[0],
            fan_on_crank: false,
        },
        w_egr_kg_per_s: 0.2 * w_cyl,
        egr_rate: 0.2,
        f_em: 0.5,
        t_egr_out_k: 400.0,
        q_egr_w: 0.0,
        p_dco_pa: c.p_amb_pa + base.s("exhaust_design", "dp_tail_pa")?,
        w_turb_kg_per_s: w_air + mdot_f,
        p_hpop_w: 0.0,
        ipr_duty: 0.5,
        lambda_fresh: 1.6,
        bsr: 0.7,
        base: b,
    };
    // A model with only the static leaves cannot be read for the scaling base values
    // that live in the reference sets; `base` has them already.
    state_leaves(base, r, &rp, o)?;
    // ICP sizing from the published fuel of the variant's largest calibration rating.
    let ctx_icp = {
        let mut icp_m = base.clone();
        for (k, v) in [("d_pump_m3", 1.0e-6), ("a_ipr_m2", 1.0e-6)] {
            icp_m
                .params
                .insert_scalar("icp", k, v, "derived", "start")?;
        }
        Context::of(&icp_m)?
    };
    let mut est = Vec::new();
    for r in rs.iter().filter(|r| r.calibration) {
        let mut p = rp.clone();
        p.spec.q_fuel_kg = super::full_load_fuel(base, r)?[0];
        p.spec.omega_rad_per_s = r.omega[0];
        p.spec.p_icp_pa = r.p_icp[0];
        est.push(p);
    }
    let refs: Vec<(Which, &DtPoint)> = est.iter().map(|p| (Which::Rated, p)).collect();
    icp_leaves(base, &ctx_icp, &refs, o)?;
    // Generated maps at the cylinder design's first-pass stand-ins.
    for (k, v) in [
        ("c_v0", 0.9),
        ("c_v1", 0.0),
        ("c_v2", 0.0),
        ("c_p0_pa", 0.0),
        ("c_i", C_I_START),
        ("c_e", C_E_START),
        ("x_cv", 0.15),
        ("theta_g", 0.7),
        ("wall_exponent", 0.8),
        ("ha_ref_w_per_k", 200.0),
        ("c_0", 0.85),
        ("c_n1", 0.0),
        ("c_n2", 0.0),
    ] {
        o.set("cyl", k, v, "derived", "start value");
    }
    // Controller maps from the published values at the published fuels.
    for which in Which::BOTH {
        let i = which.index();
        let cal: Vec<&Rating> = rs.iter().filter(|r| r.calibration).collect();
        let qs = cal
            .iter()
            .map(|r| super::full_load_fuel(base, r).map(|q| q[i]))
            .collect::<Result<Vec<_>, _>>()?;
        let ebp: Vec<f64> = cal.iter().map(|r| r.p_em[i] - c.p_amb_pa).collect();
        let icp: Vec<f64> = cal.iter().map(|r| r.p_icp[i]).collect();
        write_line(o, "ebp", which, line(&qs, &ebp), "start value");
        write_line(o, "icp", which, line(&qs, &icp), "start value");
    }
    o.set("comp", "s_eta", 1.0, "calibrated", "start value");
    o.set("turb", "vgt_eta_loss", 0.1, "calibrated", "start value");
    for which in Which::BOTH {
        write_line(o, "egr", which, [(0.0, 0.0), (1.0, 0.0)], "start value");
    }
    let s_w = o.get("comp", "s_w").unwrap_or(1.0);
    o.set("turb", "s_w_t", 1.5 * s_w, "derived", "start value");
    let dur0 = base.s("ca_design", "dur_start_deg")?;
    write_duration(o, rs[0].omega, [dur0, dur0]);
    Ok(())
}

/// The guess for the first steady solve of a point from the published pressures, with
/// turbocharger speed factor `s_n` and rated air flow `w_ref` (kg/s).
fn cold_guess(
    m: &EngineModel,
    r: &Rating,
    which: Which,
    s_n: f64,
    w_ref: f64,
) -> Result<SteadyGuess, BenchError> {
    let c = m.conditions()?;
    let i = which.index();
    let p_amb = c.p_amb_pa;
    let f0 = COLD_TORQUE_STEPS[0];
    let p_im = p_amb + f0 * (r.p_im[i] - p_amb);
    let p_em = p_amb + f0 * (r.p_em[i] - p_amb);
    let frac = if which == Which::Rated { 1.0 } else { 0.6 };
    Ok(SteadyGuess {
        volumes: Some(vec![
            (p_amb - 2.0e3, c.t_amb_k, 0.0),
            (p_im + 4.0e3, 350.0, 0.0),
            (p_im, 320.0, 0.0),
            (p_em, 750.0, 0.3),
            (p_amb + 4.0e3, 680.0, 0.3),
            (p_amb + 2.5e3, 675.0, 0.3),
        ]),
        comp_flows: Some(vec![w_ref * frac * r.omega[i] / r.omega[0]]),
        shaft_omegas: Some(vec![frac * s_n * m.s("turbo_base", "omega_rad_per_s")?]),
        crank_omega: None,
        thermal: Some([400.0, 365.0, 375.0, 365.0, 650.0]),
    })
}

/// The full-load point of `targets` at speed `omega` (rad/s) with the EGR valve closed,
/// solved from a cold `guess` with fuel `q0` (kg) and VGT position `x0`: the torque
/// raised in steps (COLD_TORQUE_STEPS) from part load.
///
/// # Errors
///
/// As [`solve_targets`].
#[allow(clippy::too_many_arguments)]
pub fn cold_solve(
    plant: &mut esim_engine::Plant,
    ctx: &Context,
    omega: f64,
    targets: &Targets<'_>,
    q0: f64,
    x0: f64,
    guess: SteadyGuess,
) -> Result<Solved, BenchError> {
    let closed = |_: f64| 0.0;
    let (mut x, mut g) = (x0, Some(guess));
    let mut last: Option<Solved> = None;
    // The load fraction rises by COLD_STEP from the first of COLD_TORQUE_STEPS; a step
    // whose solve fails is halved, down to COLD_STEP_MIN, from the last solved fraction.
    let mut f = COLD_TORQUE_STEPS[0];
    let mut last_f = f;
    let mut step = COLD_STEP;
    loop {
        let step_targets = Targets {
            torque_n_m: f * targets.torque_n_m,
            fuel_kg: targets.fuel_kg.map(|q| f * q),
            p_em: targets.p_em,
            p_icp: targets.p_icp,
            x_egr: &closed,
        };
        let s = match solve_targets(plant, ctx, omega, &step_targets, f * q0, x, g.as_ref()) {
            Ok(s) => s,
            Err(first) if last.is_none() => {
                // Retry the first part-load step from the ambient default guess if the
                // boosted guess started near compressor surge, then from other vane
                // positions: the first steady solve has no neighbour to start from.
                let mut found = None;
                for x_try in [x, 0.3, 0.7, 0.2, 0.8, 1.0, 0.0] {
                    for guess in [None, g.as_ref()] {
                        if x_try == x && guess.is_some() {
                            continue;
                        }
                        if let Ok(s) =
                            solve_targets(plant, ctx, omega, &step_targets, f * q0, x_try, guess)
                        {
                            found = Some(s);
                            break;
                        }
                    }
                    if found.is_some() {
                        break;
                    }
                }
                found.ok_or(first)?
            }
            Err(e) => {
                if step <= COLD_STEP_MIN {
                    return Err(e);
                }
                step *= 0.5;
                f = (last_f + step).min(1.0);
                continue;
            }
        };
        (x, g) = (s.point.spec.x_vgt, Some(s.guess.clone()));
        last_f = f;
        last = Some(s);
        if f >= 1.0 {
            break;
        }
        f = (f + step).min(1.0);
    }
    last.ok_or_else(|| BenchError::Calibration("no cold step".into()))
}

/// The guess for the first steady solve of `r` at `which` in calibrated `m`.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn cold_guess_for(
    m: &EngineModel,
    r: &Rating,
    which: Which,
) -> Result<SteadyGuess, BenchError> {
    cold_guess(
        m,
        r,
        which,
        m.s("comp", "s_n")?,
        m.s("cac_hx", "mdot_hot_ref_kg_per_s")?,
    )
}

/// Runs the calibration of variant model `base` (parameter set without overlay) from
/// first estimates.
///
/// # Errors
///
/// [`BenchError::Calibration`] when the loop does not converge; errors of the steady
/// solves and derivations.
pub fn calibrate(base: &EngineModel, opts: &Options) -> Result<Calibration, BenchError> {
    calibrate_from(base, opts, None)
}

/// Runs the calibration of variant model `base` (parameter set without overlay), from
/// first estimates or, with `warm`, from another calibration of the variant: its overlay
/// (the leaves that depend on `base` alone written again) and its point states, with the
/// full-load EGR fraction (N32) at its target from the first iteration. Parameter
/// continuation in an assumption steps `warm` along with the assumption.
///
/// # Errors
///
/// [`BenchError::Calibration`] when the loop does not converge; errors of the steady
/// solves and derivations.
#[allow(clippy::too_many_lines)]
pub fn calibrate_from(
    base: &EngineModel,
    opts: &Options,
    warm: Option<&WarmStart>,
) -> Result<Calibration, BenchError> {
    let rs = ratings(base)?;
    let c = base.conditions()?;
    let mut overlay = match warm {
        Some(w) => w.overlay.clone(),
        None => Overlay::default(),
    };
    static_leaves(base, &mut overlay)?;
    if warm.is_none() {
        initial(base, &rs, &mut overlay)?;
    }
    let cal_idx: Vec<usize> = (0..rs.len()).filter(|&i| rs[i].calibration).collect();
    if cal_idx.first() != Some(&0) {
        return Err(BenchError::Calibration(
            "the base rating (first) must be a calibration rating".into(),
        ));
    }
    // The published fuel of every rating's two points: each point is solved at it.
    let q_pub = rs
        .iter()
        .map(|r| super::full_load_fuel(base, r))
        .collect::<Result<Vec<_>, _>>()?;
    let (dur_lo, dur_hi) = (
        base.s("ca_design", "dur_min_deg")?,
        base.s("ca_design", "dur_max_deg")?,
    );
    let dur_start = base.s("ca_design", "dur_start_deg")?;
    // The point states, calibration ratings x both points, rated first per rating.
    let mut states: Vec<Vec<PointState>> = match warm {
        Some(w) => w.states.clone(),
        None => cal_idx
            .iter()
            .map(|&i| {
                Which::BOTH
                    .iter()
                    .map(|&w| PointState {
                        q: q_pub[i][w.index()],
                        x_vgt: 0.5,
                        x_egr: 0.02,
                        guess: None,
                    })
                    .collect()
            })
            .collect(),
    };
    let mut solved_overlay: Option<Overlay> = None;
    let mut relaxations = 0;
    let loss_max = base.s("turbo_base", "vgt_eta_loss_max")?;
    // Continuation in the full-load EGR fraction (N32): from the valve closed in steps of
    // at most EGR_STAGE_STEP, each stage converged before the next, so that every point
    // stays on the branch of forward EGR flow (with the vanes holding the back pressure,
    // the open valve also has a branch of reversed flow). A warm start is already there.
    let target = egr_fractions(base)?;
    let n_stages = (target[0].max(target[1]) / EGR_STAGE_STEP).ceil().max(0.0) as usize;
    let mut stage = if warm.is_some() { n_stages } else { 0 };
    let mut iterations = 0;
    let mut max_change = f64::INFINITY;
    let mut last: Option<Vec<Vec<(DtPoint, bool)>>> = None;
    while iterations < opts.max_iterations {
        iterations += 1;
        let model = base.with_overlay(&overlay)?;
        let mut plant = model.plant(CrankMode::Speed, &c)?;
        let ctx = Context::of(&model)?;
        let mp = maps(&model)?;
        let fractions = if n_stages == 0 {
            target
        } else {
            target.map(|f| f * stage as f64 / n_stages as f64)
        };
        let attempt = (|| -> Result<_, BenchError> {
            let mut new_states = states.clone();
            let mut solved: Vec<Vec<(DtPoint, bool)>> = Vec::new();
            for (k, &ri) in cal_idx.iter().enumerate() {
                let r = &rs[ri];
                let mut per = Vec::new();
                for which in Which::BOTH {
                    let i = which.index();
                    let w = r.omega[i];
                    let st = &new_states[k][i];
                    let p_em = |q: f64| c.p_amb_pa + mp.ebp_full_load.at(w, q);
                    let p_icp = |q: f64| mp.icp_full_load.at(w, q);
                    let guess = match &st.guess {
                        Some(g) => g.clone(),
                        None => cold_guess(
                            &model,
                            r,
                            which,
                            overlay.get("comp", "s_n").unwrap_or(1.0),
                            overlay
                                .get("cac_hx", "mdot_hot_ref_kg_per_s")
                                .unwrap_or(0.25),
                        )?,
                    };
                    let valve = |_: f64| st.x_egr;
                    let t = Targets {
                        torque_n_m: r.torque[i],
                        fuel_kg: Some(q_pub[ri][i]),
                        p_em: &p_em,
                        p_icp: &p_icp,
                        x_egr: &valve,
                    };
                    // Vane and valve for the EBP and the full-load EGR fraction (N32) at
                    // the published fuel.
                    // A cold start solves with the valve closed first.
                    let (start, guess) = if st.guess.is_none() {
                        let s = cold_solve(&mut plant, &ctx, w, &t, st.q, st.x_vgt, guess)?;
                        (
                            [s.point.spec.q_fuel_kg, s.point.spec.x_vgt, st.x_egr],
                            s.guess,
                        )
                    } else {
                        ([st.q, st.x_vgt, st.x_egr], guess)
                    };
                    let s = solve_egr_fraction(
                        &mut plant,
                        &ctx,
                        w,
                        &t,
                        fractions[i],
                        start,
                        Some(&guess),
                    )?;
                    let (point, guess, sat) = (s.point, s.guess, s.vgt_saturated);
                    new_states[k][i] = PointState {
                        q: point.spec.q_fuel_kg,
                        x_vgt: point.spec.x_vgt,
                        x_egr: point.spec.x_egr,
                        guess: Some(guess.clone()),
                    };
                    per.push((point, sat));
                }
                solved.push(per);
            }
            Ok((solved, new_states))
        })();
        let (solved, new_states) = match attempt {
            Ok(x) => x,
            Err(e) => match &solved_overlay {
                Some(prev) if relaxations < MAX_RELAXATIONS => {
                    // A failed solve halves the step from the last overlay whose points all
                    // solved (under-relaxation).
                    relaxations += 1;
                    if opts.verbose {
                        eprintln!("it {iterations}: relaxing after: {e}");
                    }
                    let mut mid = overlay.clone();
                    for l in &mut mid.leaves {
                        if let Some(a) = prev.get(&l.group, &l.key) {
                            l.value = a + 0.5 * (l.value - a);
                        }
                    }
                    overlay = mid;
                    continue;
                }
                _ => return Err(e),
            },
        };
        states = new_states;
        solved_overlay = Some(overlay.clone());
        relaxations = 0;

        let old = overlay.clone();
        let rp = &solved[0][0].0;
        state_leaves(&model, &rs[0], rp, &mut overlay)?;
        let rated_refs: Vec<(Which, &DtPoint)> =
            solved.iter().map(|per| (Which::Rated, &per[0].0)).collect();
        icp_leaves(&model, &ctx, &rated_refs, &mut overlay)?;

        // Mean-value maps generated from the crank-angle level at the calibration points
        // and the motored point (crank-angle design, Section 8).
        let bank = Bank::new(ca::bank_params(&model, &CaFit::of(&model))?)?;
        let all: Vec<&DtPoint> = solved.iter().flat_map(|p| p.iter().map(|x| &x.0)).collect();
        let cas = all
            .iter()
            .map(|p| ca::ca_point(&model, &bank, &p.base, None))
            .collect::<Result<Vec<_>, _>>()?;
        let cylp = cylinder_params(&model.params, "cyl")?;
        let geo = cylp.geometry;
        let n_hat = |p: &DtPoint| p.spec.omega_rad_per_s * 30.0 / PI / 1000.0;
        let cv_old = [
            model.s("cyl", "c_v0")?,
            model.s("cyl", "c_v1")?,
            model.s("cyl", "c_v2")?,
        ];
        let (mut xs, mut ys) = (Vec::new(), Vec::new());
        for (p, ca_p) in all.iter().zip(&cas) {
            let x = n_hat(p);
            let eta_n = cv_old[0] + cv_old[1] * x + cv_old[2] * x * x;
            let w_in = p.base.w_air_kg_per_s + p.w_egr_kg_per_s;
            xs.push(x);
            ys.push(eta_n * ca_p.w_air_kg_per_s / w_in);
        }
        let cv = fit_linear(&xs, &ys);
        let gen_ = "derived";
        let at_points = "the calibration ratings' Appendix A points";
        overlay.set(
            "cyl",
            "c_v0",
            cv[0],
            gen_,
            &format!(
                "generated from the crank-angle level: least-squares line in n/1000 rpm through \
                 its volumetric efficiency at {at_points} (two speeds: no quadratic term), at \
                 the plant's manifold states (crank-angle design, Section 8)"
            ),
        );
        overlay.set("cyl", "c_v1", cv[1], gen_, "as c_v0");
        overlay.set("cyl", "c_v2", 0.0, gen_, "two speeds: no quadratic term");
        let (c_p0, c_i, c_e) = crate::derive::fit_pumping_map(
            &model.gas,
            &geo,
            &bank,
            all.iter().map(|p| &p.base).zip(&cas),
            true,
        );
        overlay.set(
            "cyl",
            "c_p0_pa",
            c_p0,
            gen_,
            &format!(
                "generated from the crank-angle level: least squares of (P1) with c_p1 = 1 on its \
                 pumping mean effective pressure at {at_points}"
            ),
        );
        overlay.set(
            "cyl",
            "c_i",
            c_i,
            gen_,
            "generated from the crank-angle level with c_p0_pa",
        );
        overlay.set(
            "cyl",
            "c_e",
            c_e,
            gen_,
            "c_i times the squared ratio of the intake to the exhaust valve's effective area at \
             peak lift",
        );
        let x_cv_old = model.s("cyl", "x_cv")?;
        let x_cv = crate::derive::fit_peak_x_cv(
            &geo,
            cylp.peak.n_c,
            x_cv_old,
            all.iter().map(|p| &p.base).zip(&cas),
        );
        overlay.set(
            "cyl",
            "x_cv",
            x_cv.max(X_CV_MIN),
            gen_,
            &format!("generated from the crank-angle level: least squares of (P2) on its peak pressure at {at_points}"),
        );
        // Wall heat (W1)-(W2): shape over the points, level at the base rated point.
        let mdot_ref = model.s("cyl", "mdot_ref_kg_per_s")?;
        let xs_w: Vec<(f64, f64, f64, f64)> = all
            .iter()
            .zip(&cas)
            .map(|(p, ca_p)| {
                let b = &p.base;
                let mdot_e = b.w_air_kg_per_s + p.w_egr_kg_per_s + b.mdot_fuel_kg_per_s;
                let eta_c = cylp.comb.eta_c(1.0 / b.phi, 0.0);
                let dt_ad = eta_c * b.mdot_fuel_kg_per_s * cylp.fuel.lhv_j_per_kg
                    / (mdot_e * model.gas.cp_j_per_kg_k(1000.0, b.f_to));
                (
                    mdot_e / mdot_ref,
                    b.t_im_k - b.t_metal_k,
                    dt_ad,
                    ca_p.q_wall_w,
                )
            })
            .collect();
        let (e_opt, th_opt, _) = crate::derive::fit_wall_heat_map(&xs_w, (0.8, 0.7));
        // Step `(wall_exponent, theta_g)` smoothly along the collinear wall-heat valley and
        // recompute `(hA)_ref` at the stepped shape so a flip between box corners never jumps
        // `ha_ref` 3x in one iteration or creates a high-heat midpoint under linear relaxation.
        let e_old = old.get("cyl", "wall_exponent").unwrap_or(0.8);
        let th_old = old.get("cyl", "theta_g").unwrap_or(0.7);
        let wall_exponent = e_old + (e_opt - e_old).clamp(-0.05, 0.05);
        let theta_g = th_old + (th_opt - th_old).clamp(-0.05, 0.05);
        let ha_ref = crate::derive::fit_wall_heat_level(&xs_w, wall_exponent, theta_g);
        overlay.set(
            "cyl",
            "theta_g",
            theta_g,
            gen_,
            &format!(
                "generated from the crank-angle level: with wall_exponent and (hA)_ref, least \
                 squares of (W1)-(W2) on its wall heat at {at_points} (grid 0.005, exponent \
                 0.5-0.8, theta_g 0.3-1.0)"
            ),
        );
        overlay.set(
            "cyl",
            "wall_exponent",
            wall_exponent,
            gen_,
            "generated from the crank-angle level with theta_g",
        );
        overlay.set(
            "cyl",
            "ha_ref_w_per_k",
            ha_ref,
            gen_,
            "generated from the crank-angle level: least-squares level of (W1)-(W2) on its \
             Woschni wall heat at the calibration ratings' Appendix A points",
        );
        // Indicated efficiency level (eta_cal) from the crank-angle level's gross IMEP at
        // the same fuel: both levels agree by construction.
        let cn_old = [
            model.s("cyl", "c_0")?,
            model.s("cyl", "c_n1")?,
            model.s("cyl", "c_n2")?,
        ];
        let (mut xs, mut ys) = (Vec::new(), Vec::new());
        for (p, ca_p) in all.iter().zip(&cas) {
            let x = n_hat(p);
            let eta = cn_old[0] + cn_old[1] * x + cn_old[2] * x * x;
            xs.push(x);
            ys.push(eta * ca_p.imep_g_pa / p.base.imep_g_pa);
        }
        let cn = fit_linear(&xs, &ys);
        overlay.set(
            "cyl",
            "c_0",
            cn[0],
            gen_,
            &format!(
                "generated from the crank-angle level: least-squares line in n/1000 rpm of the \
                 indicated-efficiency factor that gives its gross IMEP at the published fuel at \
                 {at_points}"
            ),
        );
        overlay.set("cyl", "c_n1", cn[1], gen_, "as c_0");
        overlay.set("cyl", "c_n2", 0.0, gen_, "two speeds: no quadratic term");

        // Linear burn duration (N25): the mean relative error of the torque at the
        // published fuel over the calibration ratings at rated speed (0) and peak-torque
        // speed (1); a longer burn lowers the torque.
        let n_cal = solved.len() as f64;
        let tq_err: [f64; 2] = std::array::from_fn(|i| {
            solved
                .iter()
                .zip(&cal_idx)
                .map(|(per, &ri)| per[i].0.base.torque_n_m / rs[ri].torque[i] - 1.0)
                .sum::<f64>()
                / n_cal
        });
        let dur_old = [
            old.get("ca_design", "dur_rated_deg").unwrap_or(dur_start),
            old.get("ca_design", "dur_peak_deg").unwrap_or(dur_start),
        ];
        let dur_new: [f64; 2] = std::array::from_fn(|i| {
            (dur_old[i] * (1.0 + (DUR_GAIN * tq_err[i]).clamp(-DUR_STEP, DUR_STEP)))
                .clamp(dur_lo, dur_hi)
        });
        write_duration(&mut overlay, rs[cal_idx[0]].omega, dur_new);
        // Compressor efficiency factor and closed-vane turbine efficiency loss: the mean
        // published boost of the calibration ratings at rated and at peak torque.
        let n = solved.len() as f64;
        let err: [f64; 2] = std::array::from_fn(|i| {
            solved.iter().map(|per| per[i].0.base.p_im_pa).sum::<f64>() / n
                - cal_idx.iter().map(|&ri| rs[ri].p_im[i]).sum::<f64>() / n
        });
        let knobs = [
            old.get("comp", "s_eta").unwrap_or(1.0),
            old.get("turb", "vgt_eta_loss").unwrap_or(0.0),
        ];
        // A chord step on the fixed sensitivity estimate JAC_START: the other leaves move
        // with the knobs, so secant updates of the sensitivities pick up their changes.
        let jac = JAC_START;
        let det = jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0];
        let step = [
            (-err[0] * jac[1][1] + err[1] * jac[0][1]) / det,
            (-err[1] * jac[0][0] + err[0] * jac[1][0]) / det,
        ];
        overlay.set(
            "comp",
            "s_eta",
            (knobs[0] + (KNOB_DAMPING * step[0]).clamp(-KNOB_STEP, KNOB_STEP)).clamp(0.5, 1.5),
            "calibrated",
            "with vgt_eta_loss, the mean published boost of the calibration ratings at rated and \
             at peak torque with the full-load EGR fraction N32 (rating.performance_spec); no \
             compressor outlet temperature is published (turbomachinery design 10, step 2)",
        );
        overlay.set(
            "turb",
            "vgt_eta_loss",
            (knobs[1] + (KNOB_DAMPING * step[1]).clamp(-KNOB_STEP, KNOB_STEP)).clamp(0.0, loss_max),
            "calibrated",
            "closed-vane turbine efficiency loss k of 1 - k (1 - x)^2, with s_eta, in [0, N34]",
        );
        // EGR valve lines: least squares in fuel of the calibration ratings' positions that
        // give the full-load EGR fraction (N32), at each speed.
        for which in Which::BOTH {
            let i = which.index();
            let qs: Vec<f64> = solved.iter().map(|per| per[i].0.spec.q_fuel_kg).collect();
            let xs: Vec<f64> = solved.iter().map(|per| per[i].0.spec.x_egr).collect();
            write_line(
                &mut overlay,
                "egr",
                which,
                line(&qs, &xs),
                &format!(
                    "full-load EGR valve position at {}: least-squares line in fuel of the \
                     calibration ratings' positions that give the full-load EGR fraction (N32)",
                    which.name()
                ),
            );
        }
        // Turbine flow factor: the base rating's rated vane position at N30 (turbine flow
        // proportional to s_W,t f_vgt(x) at fixed pressures).
        let vgt = esim_plant::VgtArea::new(
            model.s("turb", "c_f1")?,
            model.s("turb", "c_f2")?,
            model.s("turb", "c_vgt1")?,
            model.s("turb", "c_vgt2")?,
        )
        .map_err(|e| BenchError::Derivation(e.to_string()))?;
        let x_target = model.s("turbo_base", "x_vgt_rated")?;
        overlay.set(
            "turb",
            "s_w_t",
            old.get("turb", "s_w_t").unwrap_or(1.0)
                * (vgt.f(rp.spec.x_vgt) / vgt.f(x_target)).clamp(1.0 - S_WT_STEP, 1.0 + S_WT_STEP),
            "derived",
            "the turbine flow factor that puts the VGT at the position N30 at the base rating's \
             rated point with the back pressure at its target",
        );
        // Controller lines through the calibration ratings' published EBP and ICP against
        // their fuel.
        for which in Which::BOTH {
            let i = which.index();
            let qs: Vec<f64> = solved.iter().map(|per| per[i].0.spec.q_fuel_kg).collect();
            let ebp: Vec<f64> = cal_idx
                .iter()
                .map(|&ri| rs[ri].p_em[i] - c.p_amb_pa)
                .collect();
            let icp: Vec<f64> = cal_idx.iter().map(|&ri| rs[ri].p_icp[i]).collect();
            write_line(
                &mut overlay,
                "ebp",
                which,
                line(&qs, &ebp),
                &format!(
                    "full-load EBP target at {}: least-squares line of the calibration ratings' \
                     published exhaust back pressure (gauge) against their fuel (N17)",
                    which.name()
                ),
            );
            write_line(
                &mut overlay,
                "icp",
                which,
                line(&qs, &icp),
                &format!(
                    "full-load ICP target at {}: least-squares line of the calibration ratings' \
                     published injection control pressure against their fuel (N17)",
                    which.name()
                ),
            );
        }
        let (max_change_val, max_leaf) = overlay
            .leaves
            .iter()
            .filter_map(|l| {
                old.get(&l.group, &l.key).map(|a| {
                    (
                        ((l.value - a) / a.abs().max(1e-12)).abs(),
                        format!("{}.{}", l.group, l.key),
                    )
                })
            })
            .fold(
                (0.0_f64, String::new()),
                |acc, x| {
                    if x.0 > acc.0 { x } else { acc }
                },
            );
        max_change = max_change_val;
        if opts.verbose {
            let rs = &rs;
            let pim: Vec<String> = solved
                .iter()
                .zip(&cal_idx)
                .flat_map(|(per, &ri)| {
                    per.iter().enumerate().map(move |(i, (p, sat))| {
                        format!(
                            "{} {}: tq {:.1}/{:.1} p_im {:.1}/{:.1} p_em {:.1}/{:.1} kPa x_vgt {:.3}{} EGR {:.3} q {:.2} mg T_em {:.0} eta_c {:.3} eta_t {:.3} bsr {:.3} lam {:.2} Wc {:.3} wtc {:.0}",
                            rs[ri].code,
                            i,
                            p.base.torque_n_m,
                            rs[ri].torque[i],
                            p.base.p_im_pa / 1e3,
                            rs[ri].p_im[i] / 1e3,
                            p.base.p_em_pa / 1e3,
                            rs[ri].p_em[i] / 1e3,
                            p.spec.x_vgt,
                            if *sat { "*" } else { "" },
                            p.egr_rate,
                            p.spec.q_fuel_kg * 1e6,
                            p.base.t_em_k,
                            p.base.eta_comp,
                            p.base.eta_turb,
                            p.bsr,
                            p.lambda_fresh,
                            p.base.w_air_kg_per_s,
                            p.base.omega_tc_rad_per_s
                        )
                    })
                })
                .collect();
            eprintln!(
                "it {iterations}: change {max_change:.3e} ({max_leaf}) | dur [{:.2}, {:.2}] tq_err [{:+.4}, {:+.4}] s_eta {:.4} k_vgt {:.4} s_wt {:.4} | c_v {:?} c_n {:?} | {}",
                overlay
                    .get("ca_design", "dur_rated_deg")
                    .unwrap_or(f64::NAN),
                overlay.get("ca_design", "dur_peak_deg").unwrap_or(f64::NAN),
                tq_err[0],
                tq_err[1],
                overlay.get("comp", "s_eta").unwrap_or(f64::NAN),
                overlay.get("turb", "vgt_eta_loss").unwrap_or(f64::NAN),
                overlay.get("turb", "s_w_t").unwrap_or(f64::NAN),
                cv,
                cn,
                pim.join("; ")
            );
        }
        last = Some(solved);
        if stage < n_stages && max_change < STAGE_TOLERANCE {
            stage += 1;
            solved_overlay = None;
            max_change = f64::INFINITY;
        } else if stage >= n_stages && max_change < opts.tolerance {
            break;
        }
    }
    if max_change >= opts.tolerance {
        return Err(BenchError::Calibration(format!(
            "no convergence in {iterations} iterations: last relative change {max_change:.3e}"
        )));
    }
    let last = last.ok_or_else(|| BenchError::Calibration("no iteration ran".into()))?;
    let fractions = egr_fractions(base)?;
    for per in &last {
        for (i, p) in per.iter().enumerate() {
            if p.0.egr_rate < fractions[i] - 1.0e-6 {
                return Err(BenchError::Calibration(format!(
                    "{:.1} rpm: the open EGR valve gives a fraction of {:.4}, short of {} (N32)",
                    p.0.spec.omega_rad_per_s * 30.0 / PI,
                    p.0.egr_rate,
                    fractions[i]
                )));
            }
        }
    }
    // Final pass: every rating's points at the final parameters and their published fuel.
    let model = base.with_overlay(&overlay)?;
    let mut plant = model.plant(CrankMode::Speed, &c)?;
    let ctx = Context::of(&model)?;
    let mp = maps(&model)?;
    let mut points = Vec::new();
    for (ri, r) in rs.iter().enumerate() {
        for which in Which::BOTH {
            let i = which.index();
            let w = r.omega[i];
            // Start from the calibration rating's solution of the nearest fuel.
            let k = cal_idx
                .iter()
                .enumerate()
                .min_by(|a, b| {
                    (q_pub[*a.1][i] - q_pub[ri][i])
                        .abs()
                        .total_cmp(&(q_pub[*b.1][i] - q_pub[ri][i]).abs())
                })
                .map(|(k, _)| k)
                .unwrap_or(0);
            let st = &states[k][i];
            let p_em = |q: f64| c.p_amb_pa + mp.ebp_full_load.at(w, q);
            let p_icp = |q: f64| mp.icp_full_load.at(w, q);
            let valve = |q: f64| mp.egr_full_load.at(w, q);
            let t = Targets {
                torque_n_m: r.torque[i],
                fuel_kg: Some(q_pub[ri][i]),
                p_em: &p_em,
                p_icp: &p_icp,
                x_egr: &valve,
            };
            let s = solve_vgt_loop(
                &mut plant,
                &ctx,
                w,
                &t,
                q_pub[ri][i],
                st.x_vgt,
                st.guess.as_ref(),
            )?;
            // The controller's EGR pressure-difference check (N35) on the mapped valve.
            let s = solve_with_dp_check(&mut plant, &ctx, w, &t, mp.egr_dp_band_pa, s)?;
            points.push(RatingPoint {
                rating: ri,
                which,
                point: s.point,
                vgt_saturated: s.vgt_saturated,
            });
        }
    }
    overlay.record = vec![
        (
            "base_params_hash".into(),
            format!("\"{}\"", base.params.hash()),
        ),
        ("iterations".into(), iterations.to_string()),
        ("max_relative_change".into(), format!("{max_change:?}")),
    ];
    let warm = WarmStart {
        overlay: overlay.clone(),
        states,
    };
    Ok(Calibration {
        overlay,
        iterations,
        max_change,
        points,
        warm,
    })
}
