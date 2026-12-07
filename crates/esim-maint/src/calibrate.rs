//! The wear calibration (design: Calibration): the reference point from the plant, the rate
//! constants without published values from their stated targets, and the acid input of the
//! oil fitted to the manufacturer's oil-interval grid. Writes the wear calibration overlay.

use std::fmt::Write as _;

use esim_bench::EngineModel;
use esim_engine::ParameterSet;
use esim_engine::description::unit_for_key;
use esim_plant::{Arrangement, DesignPoint, Fouling, HeatExchanger, Side};
use esim_wear::fleet::{FleetDuty, OilPolicy, Policy};
use esim_wear::model::{WearState, oil_index};
use esim_wear::sim::{environment, heun_scratch, heun_step};
use esim_wear::{Duty, LinearStress, StressModel, UnitFactors, WearError, WearParams};

use crate::error::MaintError;
use crate::plant::ModeSolver;

/// Specific gas constant of air (J/(kg K)), for the crankcase gas density.
const R_AIR_J_PER_KG_K: f64 = 287.05;
/// Seconds per hour.
pub const HOUR_S: f64 = 3600.0;

/// One fitted cell of the oil-interval grid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridCell {
    /// Pan column index (0: from 0.10, 1: from 0.12, 2: from 0.14 L/kW).
    pub column: usize,
    /// Sulfur band index.
    pub band: usize,
    /// Printed interval (s).
    pub printed_s: f64,
    /// Model time to the TBN limit (s).
    pub model_s: f64,
}

/// The result of the wear calibration.
#[derive(Clone, Debug, PartialEq)]
pub struct WearCalibration {
    /// The calibrated parameters.
    pub params: WearParams,
    /// The fitted grid cells.
    pub fit: Vec<GridCell>,
    /// Gauss–Newton iterations of the acid fit.
    pub iterations: usize,
    /// Liner life under the OEM duty and schedule (s), the bearing calibration's anchor.
    pub liner_life_s: f64,
    /// The OEM duty's linear stress model.
    pub oem_stress: LinearStress,
}

/// Conductance of the clean charge air cooler at its design flows (W/K), from the
/// calibrated `cac_hx` group of the engine model.
///
/// # Errors
///
/// [`MaintError`] for a missing leaf or an invalid design point.
pub fn cac_ua_w_per_k(model: &EngineModel) -> Result<f64, MaintError> {
    let g = |k: &str| model.s("cac_hx", k);
    let mixed = if g("mixed_hot")? != 0.0 {
        Side::Hot
    } else {
        Side::Cold
    };
    let design = DesignPoint {
        eps: g("eps")?,
        c_hot_w_per_k: g("c_hot_w_per_k")?,
        c_cold_w_per_k: g("c_cold_w_per_k")?,
        mdot_hot_ref_kg_per_s: g("mdot_hot_ref_kg_per_s")?,
        mdot_cold_ref_kg_per_s: g("mdot_cold_ref_kg_per_s")?,
    };
    let hx = HeatExchanger::from_design(
        Arrangement::Crossflow { mixed },
        &design,
        g("beta_hot")?,
        (g("n_hot")?, g("n_cold")?),
    )
    .map_err(|e| MaintError::Wear(WearError::Invalid(format!("cac_hx: {e:?}"))))?;
    Ok(hx.ua_w_per_k(
        design.mdot_hot_ref_kg_per_s,
        design.mdot_cold_ref_kg_per_s,
        &Fouling::default(),
    ))
}

/// Time to the TBN limit of fresh oil at constant fuel flow with oil turnover, closed
/// form of (G4) with new-engine blow-by: `T(t) = T0 - (a r / c)(1 - e^{-c t})`.
fn tbn_time_s(p: &WearParams, a: f64, mdot_f: f64, m_oil: f64) -> f64 {
    let r = mdot_f / m_oil;
    let c = p.oil.consumption_per_fuel * r;
    let need = p.oil.tbn_new - p.oil.limit_tbn;
    let x = need * c / (a * r);
    if x >= 1.0 {
        f64::INFINITY
    } else {
        -libm::log(1.0 - x) / c
    }
}

/// Runs the wear calibration of engine 1.
///
/// # Errors
///
/// [`MaintError`] when a plant solve fails or a target cannot be met.
pub fn calibrate(model: &EngineModel, base: &ParameterSet) -> Result<WearCalibration, MaintError> {
    let mut p = WearParams::from_base(base)?;
    let oem = p.duty("oem")?.clone();
    let mut solver = ModeSolver::new(model, &oem)?;
    let s_r = solver.mode(0, &esim_wear::Hooks::NEW)?;
    let cond = model.conditions()?;
    let rho_amb = cond.p_amb_pa / (R_AIR_J_PER_KG_K * cond.t_amb_k);
    // Reference point and plant constants (derived).
    let bb0 = p.liner.blowby_limit_m3_per_s / p.liner.blowby_limit_ratio;
    let rho_bb = cond.p_amb_pa / (R_AIR_J_PER_KG_K * s_r.t_oil_k);
    p.reference = esim_wear::params::Reference {
        omega_rad_per_s: s_r.omega_rad_per_s,
        mdot_fuel_kg_per_s: s_r.mdot_fuel_kg_per_s,
        mdot_air_kg_per_s: s_r.mdot_air_kg_per_s,
        p_max_pa: s_r.p_max_pa,
        t_oil_k: s_r.t_oil_k,
        t_coolant_k: s_r.t_coolant_k,
        phi: s_r.phi,
        power_w: s_r.power_w,
        cac_ua_w_per_k: cac_ua_w_per_k(model)?,
        blowby_fraction: bb0 * rho_bb / s_r.mdot_air_kg_per_s,
    };
    let m_oil = p.oil.mass_kg();
    let mf = s_r.mdot_fuel_kg_per_s;
    // (C1) soot: the target mass fraction after 500 h at rated with oil turnover,
    // w(t) = (k m_f / m) (1 − e^{−q t}) / q.
    let turnover = p.oil.consumption_per_fuel * mf / m_oil;
    let t500 = 500.0 * HOUR_S;
    p.oil.k_soot =
        p.oil.soot_at_500h_rated * m_oil * turnover / (mf * -libm::expm1(-turnover * t500));
    // (C2) fuel dilution: the target equilibrium at rated oil temperature.
    let tau = esim_wear::model::evap_tau_s(s_r.t_oil_k, &p);
    p.oil.k_dilution = p.oil.dilution_eq_rated * m_oil * (1.0 / tau + turnover) / mf;
    // (C3) coolant: the limit at the OEM drain interval under the OEM duty.
    let lambda = libm::log(1.0 / p.coolant.limit) / p.oem.coolant_interval_s;
    p.coolant.k_calendar_per_s = p.coolant.calendar_share * lambda * oem.utilisation;
    p.coolant.k_operating_per_s = (1.0 - p.coolant.calendar_share) * lambda;
    // (C4) valve: the tighter of exhaust and intake reaches the bottom of its checking range
    // at the OEM check interval, new seats, at the reference point (drive 1). Compute each
    // side with its own seat radius r_w and closure because (1 + closure/r_w)^(j+1) is
    // nonlinear when intake and exhaust seat angles differ (e.g., DT 466: 60° vs 45°).
    let v = &p.valve;
    let j = v.area_exponent;
    let r_w_ex = v.r_w_exhaust_m();
    let c_ex = v.lash_exhaust_m - v.lash_exhaust_min_m;
    let k_ex = r_w_ex * (libm::pow(1.0 + c_ex / r_w_ex, j + 1.0) - 1.0)
        / ((j + 1.0) * v.exhaust_ratio * p.oem.valve_interval_s);
    let r_w_in = v.r_w_m();
    let c_in = v.lash_intake_m - v.lash_intake_min_m;
    let k_in = r_w_in * (libm::pow(1.0 + c_in / r_w_in, j + 1.0) - 1.0)
        / ((j + 1.0) * p.oem.valve_interval_s);
    p.valve.k_m_per_s = k_ex.min(k_in);
    // (C5) acid input fitted to the grid cells below the cap in the 0.10 and 0.12 L/kW
    // columns, by Gauss–Newton on log time in (ln k_a, ln k_s).
    let cap = p
        .oem
        .grid_plus50_s
        .iter()
        .flatten()
        .copied()
        .fold(0.0, f64::max);
    let mut cells = Vec::new();
    for (band, row) in p.oem.grid_plus50_s.iter().enumerate() {
        for (column, t) in row.iter().enumerate().take(2) {
            if *t < cap {
                cells.push((column, band, *t));
            }
        }
    }
    let pans = p.oem.grid_pan_m3.clone();
    let sulfur = p.oem.grid_sulfur.clone();
    let time = |ka: f64, ks: f64, c: (usize, usize, f64), p: &WearParams| {
        tbn_time_s(
            p,
            ka + ks * sulfur[c.1],
            mf,
            pans[c.0] * p.oil.rho_kg_per_m3,
        )
    };
    // Start: the turnover-free linear fit of (k_a + k_s S) = need m / (m_f t).
    let need = p.oil.tbn_new - p.oil.limit_tbn;
    let (mut sxx, mut sx, mut sy, mut sxy, n) = (0.0, 0.0, 0.0, 0.0, cells.len() as f64);
    for c in &cells {
        let y = need * pans[c.0] * p.oil.rho_kg_per_m3 / (mf * c.2);
        let x = sulfur[c.1];
        sxx += x * x;
        sx += x;
        sy += y;
        sxy += x * y;
    }
    let ks0 = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    let ka0 = (sy - ks0 * sx) / n;
    if !(ka0 > 0.0 && ks0 > 0.0) {
        return Err(MaintError::Wear(WearError::NoSolution(format!(
            "acid fit start k_a {ka0:e}, k_s {ks0:e}"
        ))));
    }
    let (mut la, mut ls) = (libm::log(ka0), libm::log(ks0));
    let mut iterations = 0;
    let mut acid_converged = false;
    for it in 0..50 {
        iterations = it + 1;
        let (ka, ks) = (libm::exp(la), libm::exp(ls));
        let (mut jtj, mut jtr) = ([[0.0; 2]; 2], [0.0; 2]);
        for c in &cells {
            let t0 = time(ka, ks, *c, &p);
            let ta = time(libm::exp(la + 1e-6), ks, *c, &p);
            let ts = time(ka, libm::exp(ls + 1e-6), *c, &p);
            if !(t0.is_finite()
                && ta.is_finite()
                && ts.is_finite()
                && t0 > 0.0
                && ta > 0.0
                && ts > 0.0)
            {
                return Err(MaintError::Wear(WearError::NoSolution(
                    "acid fit reached non-finite TBN life".into(),
                )));
            }
            let r = libm::log(t0 / c.2);
            let h = 1e-6;
            let ga = (libm::log(ta / c.2) - r) / h;
            let gs = (libm::log(ts / c.2) - r) / h;
            let g = [ga, gs];
            for a in 0..2 {
                jtr[a] += g[a] * r;
                for b in 0..2 {
                    jtj[a][b] += g[a] * g[b];
                }
            }
        }
        let det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0];
        if !(det.is_finite() && det.abs() > 1.0e-18) {
            return Err(MaintError::Wear(WearError::NoSolution(
                "acid fit Gauss-Newton matrix is singular".into(),
            )));
        }
        let da = -(jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) / det;
        let ds = -(-jtj[1][0] * jtr[0] + jtj[0][0] * jtr[1]) / det;
        if !(da.is_finite() && ds.is_finite()) {
            return Err(MaintError::Wear(WearError::NoSolution(
                "acid fit step is non-finite".into(),
            )));
        }
        la += da;
        ls += ds;
        if da.abs().max(ds.abs()) < 1e-9 {
            acid_converged = true;
            break;
        }
    }
    if !acid_converged {
        return Err(MaintError::Wear(WearError::NoSolution(
            "acid fit did not converge in 50 iterations".into(),
        )));
    }
    p.oil.k_acid = libm::exp(la);
    p.oil.k_acid_sulfur = libm::exp(ls);
    let fit = cells
        .iter()
        .map(|c| GridCell {
            column: c.0,
            band: c.1,
            printed_s: c.2,
            model_s: time(p.oil.k_acid, p.oil.k_acid_sulfur, *c, &p),
        })
        .collect();
    // (C6) bearing: rod bearings reach their wear limit at `life_ratio` times the liner
    // life under the OEM duty with oil changed on the OEM schedule (nominal engine).
    let oem_stress = solver.linearise()?;
    let env = environment(&oem, rho_amb);
    p.bearing.k_m_per_s = 1.0;
    let fd = FleetDuty {
        model: &oem_stress,
        env,
        fuel_new_kg_per_s: mf,
        share: 1.0,
    };
    let (liner_life_s, bearing_at) = liner_life(&p, &fd, p.bearing.life_ratio)?;
    p.bearing.k_m_per_s = (p.bearing.clearance_limit_m - p.bearing.clearance_new_m) / bearing_at;
    Ok(WearCalibration {
        params: p,
        fit,
        iterations,
        liner_life_s,
        oem_stress,
    })
}

/// Operating time to the liner wear limit of the nominal engine on duty `fd` with oil
/// changed on the OEM schedule, and the bearing clearance growth (with the bearing rate
/// constant as set in `p`) at `ratio` times that life.
///
/// # Errors
///
/// [`WearError::NoSolution`] when the liner limit is not reached in 200,000 h.
pub fn liner_life(p: &WearParams, fd: &FleetDuty<'_>, ratio: f64) -> Result<(f64, f64), WearError> {
    let policy = Policy::oem(p);
    let OilPolicy::Hours {
        interval_s,
        calendar_s,
    } = policy.oil
    else {
        return Err(WearError::Invalid("the OEM oil policy is age-based".into()));
    };
    let oil_every = interval_s.min(calendar_s * fd.env.utilisation);
    let u = UnitFactors::NOMINAL;
    let mut modes = heun_scratch(fd.model);
    let mut x = WearState::new(p);
    let mut t = 0.0;
    let mut next_oil = oil_every;
    let mut life = None;
    let max_s = 200_000.0 * HOUR_S;
    while t < max_s {
        let dt = p.slow_step_s.min(next_oil - t);
        let (nx, _, _) = heun_step(&x, dt, fd.model, &fd.env, p, &u, &mut modes)?;
        if life.is_none() && nx.liner_m >= p.liner.limit_m {
            // Linear interpolation inside the step.
            let dl = (nx.liner_m - x.liner_m).max(1.0e-18);
            let f = ((p.liner.limit_m - x.liner_m) / dl).clamp(0.0, 1.0);
            life = Some(t + f * dt);
        }
        if let Some(l) = life
            && t + dt >= ratio * l
        {
            let frac = ((ratio * l - t) / dt.max(1.0e-12)).clamp(0.0, 1.0);
            let bearing = x.bearing_m + frac * (nx.bearing_m - x.bearing_m);
            return Ok((l, bearing));
        }
        x = nx;
        t += dt;
        if t >= next_oil - 1e-6 {
            let fresh = WearState::new(p);
            x.soot = 0.0;
            x.fuel = 0.0;
            x.tbn = fresh.tbn;
            x.shear = 0.0;
            x.oil_age_s = 0.0;
            next_oil = t + oil_every;
        }
    }
    Err(WearError::NoSolution(
        "liner limit not reached in 200,000 h".into(),
    ))
}

/// Time to the oil's first condemning limit (s) of fresh oil on the nominal new engine
/// under duty `duty` with fuel sulfur `sulfur` and oil fill `v_pan_m3`, from the stress
/// model `model`.
///
/// # Errors
///
/// [`WearError::NoSolution`] when the limit is not reached in 5000 h.
pub fn oil_life_s(
    p: &WearParams,
    duty: &Duty,
    model: &dyn StressModel,
    rho_amb_kg_per_m3: f64,
    sulfur: f64,
    v_pan_m3: f64,
) -> Result<f64, WearError> {
    let mut q = p.clone();
    q.oil.v_pan_m3 = v_pan_m3;
    let mut env = environment(duty, rho_amb_kg_per_m3);
    env.fuel_sulfur = sulfur;
    let x = WearState::new(&q);
    let limit = |s: &WearState| oil_index(s, &q);
    esim_wear::sim::time_to_limit(
        &x,
        &limit,
        5000.0 * HOUR_S,
        q.slow_step_s,
        60.0,
        model,
        &env,
        &q,
        &UnitFactors::NOMINAL,
    )?
    .ok_or_else(|| WearError::NoSolution("oil limit not reached in 5000 h".into()))
}

fn leaf(out: &mut String, group: &str, key: &str, value: f64, class: &str, text: &str) {
    let _ = writeln!(out, "\n[groups.{group}.{key}]");
    let _ = writeln!(out, "value = {value:?}");
    let _ = writeln!(out, "unit = \"{}\"", unit_for_key(key));
    let _ = writeln!(out, "class = \"{class}\"");
    let field = if class == "derived" {
        "derivation"
    } else {
        "calibration"
    };
    let _ = writeln!(out, "{field} = \"{text}\"");
}

/// The wear calibration overlay (`<variant>.wear-calibration.toml`) of `cal`, recording
/// the hash of the base wear set it was computed from.
#[must_use]
pub fn overlay_toml(cal: &WearCalibration, base: &ParameterSet) -> String {
    let p = &cal.params;
    let r = &p.reference;
    let mut s = String::new();
    s.push_str(
        "# Wear calibration overlay: the reference point from the plant and the rate\n\
         # constants without published values, from their stated targets (degradation\n\
         # design, Calibration). Written by `cargo run --release -p esim-maint --bin\n\
         # esim-maint -- calibrate`; do not edit.\n\n[calibration]\n",
    );
    let _ = writeln!(s, "base_wear_hash = \"{}\"", base.hash());
    let _ = writeln!(s, "acid_fit_iterations = {}", cal.iterations);
    let _ = writeln!(s, "liner_life_h = {:?}", cal.liner_life_s / HOUR_S);
    let rows: Vec<String> = cal
        .fit
        .iter()
        .map(|c| {
            format!(
                "[{}, {}, {:?}, {:?}]",
                c.column,
                c.band,
                c.printed_s / HOUR_S,
                c.model_s / HOUR_S
            )
        })
        .collect();
    let _ = writeln!(
        s,
        "acid_fit_column_band_printed_h_model_h = [{}]",
        rows.join(", ")
    );
    let _ = writeln!(s, "\n[groups.reference]\ntype = \"wear_reference\"");
    let from_rated = "steady solve of the calibrated plant at rated speed and full-load fuel, fan on the crank, new-engine hooks";
    for (k, v) in [
        ("omega_rad_per_s", r.omega_rad_per_s),
        ("mdot_fuel_kg_per_s", r.mdot_fuel_kg_per_s),
        ("mdot_air_kg_per_s", r.mdot_air_kg_per_s),
        ("p_max_pa", r.p_max_pa),
        ("t_oil_k", r.t_oil_k),
        ("t_coolant_k", r.t_coolant_k),
        ("phi", r.phi),
        ("power_w", r.power_w),
    ] {
        leaf(&mut s, "reference", k, v, "derived", from_rated);
    }
    leaf(
        &mut s,
        "reference",
        "cac_ua_w_per_k",
        r.cac_ua_w_per_k,
        "derived",
        "UA of the charge air cooler core at its design flows, unfouled (cac_hx group)",
    );
    leaf(
        &mut s,
        "reference",
        "blowby_fraction",
        r.blowby_fraction,
        "derived",
        "run-in blow-by (blow-by limit over the limit ratio) times crankcase gas density at ambient pressure and rated oil temperature, over rated air flow",
    );
    let _ = writeln!(s, "\n[groups.oil]\ntype = \"wear_oil\"");
    leaf(
        &mut s,
        "oil",
        "k_soot",
        p.oil.k_soot,
        "calibrated",
        "soot_at_500h_rated after 500 h at the reference fuel flow with oil turnover (C1)",
    );
    leaf(
        &mut s,
        "oil",
        "k_dilution",
        p.oil.k_dilution,
        "calibrated",
        "dilution_eq_rated is the equilibrium at the reference fuel flow and oil temperature (C2)",
    );
    leaf(
        &mut s,
        "oil",
        "k_acid",
        p.oil.k_acid,
        "calibrated",
        "Gauss-Newton on log time to the TBN limit over the Plus-50 grid cells below the cap in the 0.10 and 0.12 L/kW columns (C5)",
    );
    leaf(
        &mut s,
        "oil",
        "k_acid_sulfur",
        p.oil.k_acid_sulfur,
        "calibrated",
        "as k_acid (C5)",
    );
    let _ = writeln!(s, "\n[groups.bearing]\ntype = \"wear_bearing\"");
    leaf(
        &mut s,
        "bearing",
        "k_m_per_s",
        p.bearing.k_m_per_s,
        "calibrated",
        "rod bearing clearance limit at life_ratio times the liner life of the OEM duty and oil schedule (C6)",
    );
    let _ = writeln!(s, "\n[groups.valve]\ntype = \"wear_valve\"");
    leaf(
        &mut s,
        "valve",
        "k_m_per_s",
        p.valve.k_m_per_s,
        "calibrated",
        "exhaust lash at the bottom of its checking range after the OEM valve interval at the reference point, new seats (C4)",
    );
    let _ = writeln!(s, "\n[groups.coolant]\ntype = \"wear_coolant\"");
    leaf(
        &mut s,
        "coolant",
        "k_calendar_per_s",
        p.coolant.k_calendar_per_s,
        "calibrated",
        "inhibitor at its limit after the OEM drain interval under the OEM duty, calendar share (C3)",
    );
    leaf(
        &mut s,
        "coolant",
        "k_operating_per_s",
        p.coolant.k_operating_per_s,
        "calibrated",
        "as k_calendar_per_s, operating share (C3)",
    );
    s
}
