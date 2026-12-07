//! The DOC/DPF of the IT4 PWX variant coupled to its plant: the filter wall fitted to the
//! clean drop of the calibration curve and checked at the other curves of both filter
//! sizes, the duty modes at the filter from steady solves, and the ash-cleaning item of the
//! maintenance optimiser against the manufacturer's 3000 h minimum.

use std::f64::consts::PI;
use std::fmt::Write as _;

use esim_bench::EngineModel;
use esim_bench::derive::fuel_per_cycle_kg;
use esim_bench::it4::{self, EgrTargets, Rating};
use esim_bench::point::PointSpec;
use esim_engine::ParameterSet;
use esim_wear::Duty;
use esim_wear::dpf::{
    AftertreatmentParams, CleanPolicy, DpfFleet, ExhaustMode, Flow, simulate_fleet,
};

use crate::MaintError;

/// Hours to seconds.
const HOUR_S: f64 = 3600.0;

/// The IT4 aftertreatment set.
///
/// # Errors
///
/// [`MaintError::Io`] or a parse error.
pub fn aftertreatment_set() -> Result<ParameterSet, MaintError> {
    let path = it4::dir().join(format!("{}.aftertreatment.toml", it4::VARIANT));
    let text = std::fs::read_to_string(&path)
        .map_err(|e| MaintError::Io(format!("{}: {e}", path.display())))?;
    Ok(ParameterSet::from_toml(&text)?)
}

/// The exhaust flow at the filter of a published rated point: air plus fuel at the
/// published exhaust temperature and the test back pressure.
///
/// # Errors
///
/// [`MaintError`] for a missing leaf.
pub fn rating_flow(m: &EngineModel, r: &Rating) -> Result<Flow, MaintError> {
    let f = (r.w_fuel_kg_per_s * m.gas.afr_stoich() / r.w_air_kg_per_s).min(1.0);
    Ok(Flow {
        mdot_kg_per_s: r.w_air_kg_per_s + r.w_fuel_kg_per_s,
        t_k: r.t_exh_k,
        p_pa: m.s("conditions", "p_amb_pa")? + m.s("conditions", "dp_exhaust_pa")?,
        r_j_per_kg_k: m.gas.r_j_per_kg_k(f),
    })
}

/// One clean-drop comparison.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CleanRow {
    /// Curve letter.
    pub curve: char,
    /// Filter size code.
    pub size: f64,
    /// Role: calibration of the wall (size 2) or of the size 3 diameter, or held out.
    pub fitted: bool,
    /// Published drop (Pa).
    pub published_pa: f64,
    /// Model drop (Pa).
    pub model_pa: f64,
}

/// The filter model fitted to the published clean drops: wall permeability on the
/// calibration curve (size 2), the size 3 substrate diameter on the first size 3 curve
/// (no size 3 dimensions are published), every other curve held out. Returns the size 2
/// parameters, the size 3 diameter and the rows.
///
/// # Errors
///
/// [`MaintError`] for a missing leaf or a fit without solution.
pub fn clean_check(
    m: &EngineModel,
) -> Result<(AftertreatmentParams, f64, Vec<CleanRow>), MaintError> {
    let mut p =
        AftertreatmentParams::from_set(&aftertreatment_set()?, m.s("gas", "fuel_h_per_c")?)?;
    let rs = it4::ratings(m)?;
    let cal = rs
        .iter()
        .find(|r| r.calibration)
        .ok_or_else(|| MaintError::Io("no calibration curve".into()))?;
    p.fit_wall(&rating_flow(m, cal)?, cal.dp_filter_pa)?;
    let s3 = rs
        .iter()
        .find(|r| r.filter_size > 2.5)
        .ok_or_else(|| MaintError::Io("no size 3 curve".into()))?;
    // Size 3: the diameter (bisection) at which the size 2 wall gives the curve's drop.
    let flow3 = rating_flow(m, s3)?;
    let (mut lo, mut hi) = (0.5 * p.filter.d_m, 2.0 * p.filter.d_m);
    let mut p3 = p;
    for _ in 0..60 {
        p3.filter.d_m = 0.5 * (lo + hi);
        if p3.pressure_drop_pa(0.0, 0.0, &flow3) > s3.dp_filter_pa {
            lo = p3.filter.d_m;
        } else {
            hi = p3.filter.d_m;
        }
    }
    let d3 = p3.filter.d_m;
    let mut rows = Vec::with_capacity(rs.len());
    for r in &rs {
        let pp = if r.filter_size > 2.5 { &p3 } else { &p };
        rows.push(CleanRow {
            curve: r.curve,
            size: r.filter_size,
            fitted: r.calibration || r.curve == s3.curve,
            published_pa: r.dp_filter_pa,
            model_pa: pp.pressure_drop_pa(0.0, 0.0, &rating_flow(m, r)?),
        });
    }
    Ok((p, d3, rows))
}

/// Torque of the full-load curve at `omega` (rad/s), linear between the table's points.
fn full_load_torque(m: &EngineModel, omega: f64) -> Result<f64, MaintError> {
    let w = m.v("full_load", "omega_rad_per_s")?;
    let t = m.v("full_load", "torque_n_m")?;
    let mut pts: Vec<(f64, f64)> = w.into_iter().zip(t).collect();
    pts.sort_by(|a, b| a.0.total_cmp(&b.0));
    let k = pts.partition_point(|p| p.0 < omega).clamp(1, pts.len() - 1);
    let (a, b) = (pts[k - 1], pts[k]);
    Ok(a.1 + (b.1 - a.1) * ((omega - a.0) / (b.0 - a.0)).clamp(0.0, 1.0))
}

/// The duty's modes at the filter from steady solves of the IT4 plant: each loaded mode
/// at its torque (fuel by secant) with the EGR fraction of I6 at the mode's speed (EGR
/// closed at low idle), the exhaust throttle open; the back-pressure fuel from the extra
/// pumping work, `(p_em/p_to) V_d n / 2` times the mode's BSFC per pascal.
///
/// # Errors
///
/// [`MaintError`] for a steady point that does not converge.
pub fn duty_modes(m: &EngineModel, duty: &Duty) -> Result<Vec<ExhaustMode>, MaintError> {
    let egr = EgrTargets::of(m)?;
    let n_cyl = m.s("cyl", "n_cyl")?;
    let bore = m.s("cyl", "bore_m")?;
    let stroke = m.s("cyl", "stroke_m")?;
    let v_d = n_cyl * PI / 4.0 * bore * bore * stroke;
    let lhv = m.s("cyl", "lhv_j_per_kg")?;
    let rs = it4::ratings(m)?;
    let cal = rs
        .iter()
        .find(|r| r.calibration)
        .ok_or_else(|| MaintError::Io("no calibration curve".into()))?;
    let mut plant = it4::plant(m)?;
    let s0 = PointSpec {
        omega_rad_per_s: cal.omega_rad_per_s,
        q_fuel_kg: fuel_per_cycle_kg(cal.bsfc_kg_per_j, cal.torque_n_m, n_cyl),
        fan_on_crank: false,
    };
    let g0 = esim_bench::calibrate::rated_guess(m, &esim_bench::Overlay::default())?;
    let target = |w: f64| egr.map_or(0.0, |e| e.fraction(w));
    let start = it4::solve_egr(
        m,
        &mut plant,
        &s0,
        Some(&g0),
        None,
        target(s0.omega_rad_per_s),
        0.0,
    )?;
    let mut out = Vec::with_capacity(duty.weight.len());
    for k in 0..duty.weight.len() {
        let omega = duty.speed_rad_per_s[k];
        let frac = duty.torque_fraction[k];
        let tq = frac * full_load_torque(m, omega)?;
        let f_egr = if frac > 0.0 { target(omega) } else { 0.0 };
        let mut q = (s0.q_fuel_kg * (0.1 + frac)).max(0.05 * s0.q_fuel_kg);
        let mut prev: Option<(f64, f64)> = None;
        let mut sol = None;
        let mut converged = false;
        for _ in 0..16 {
            let spec = PointSpec {
                omega_rad_per_s: omega,
                q_fuel_kg: q,
                fan_on_crank: true,
            };
            let e = it4::solve_egr(
                m,
                &mut plant,
                &spec,
                Some(&start.guess),
                Some((&s0, &start.guess)),
                f_egr,
                start.u.min(0.5),
            )?;
            let t = e.point.torque_n_m;
            let done = (t - tq).abs() < 0.5;
            let q_next = match prev {
                Some((q0, t0)) if (t - t0).abs() > 1e-9 => q + (tq - t) * (q - q0) / (t - t0),
                _ => q * if t < tq { 1.1 } else { 0.9 },
            };
            prev = Some((q, t));
            sol = Some(e);
            if done {
                converged = true;
                break;
            }
            q = q_next.max(0.01 * s0.q_fuel_kg);
        }
        if !converged {
            return Err(MaintError::Io(format!(
                "DPF mode {k} ({:.0} rpm, frac {frac:.2}) torque secant did not converge",
                omega * 30.0 / PI
            )));
        }
        let e = sol.ok_or_else(|| MaintError::Io("no mode solve".into()))?;
        let p = &e.point;
        // Read DPF inlet state downstream of the exhaust throttle (`tt`), falling back to
        // turbine outlet (`to`) if the topology has no intermediate `tt` volume.
        let s = plant.air.signals();
        let p_dpf = plant
            .air
            .signal_index("tt.p_pa")
            .map_or(p.p_to_pa, |idx| s[idx]);
        let t_dpf = plant
            .air
            .signal_index("tt.t_k")
            .map_or(p.t_to_k, |idx| s[idx]);
        let w_exh = p.w_air_kg_per_s + p.mdot_fuel_kg_per_s;
        let bsfc = if p.power_w > 1.0 {
            p.mdot_fuel_kg_per_s / p.power_w
        } else {
            cal.bsfc_kg_per_j
        };
        out.push(ExhaustMode {
            share: duty.weight[k],
            w_fuel_kg_per_s: p.mdot_fuel_kg_per_s,
            w_air_kg_per_s: p.w_air_kg_per_s,
            flow: Flow {
                mdot_kg_per_s: w_exh,
                t_k: t_dpf,
                p_pa: p_dpf,
                r_j_per_kg_k: m.gas.r_j_per_kg_k(p.f_to),
            },
            cp_j_per_kg_k: m.gas.cp_j_per_kg_k(t_dpf, p.f_to),
            lhv_j_per_kg: lhv,
            fuel_per_pa: (p.p_em_pa / p_dpf.max(1.0)) * v_d * omega / (4.0 * PI) * bsfc,
        });
    }
    Ok(out)
}

/// Ash-cleaning intervals of the age sweep (h).
pub const AGE_GRID_H: [f64; 9] = [
    1000.0, 2000.0, 3000.0, 4500.0, 6000.0, 9000.0, 12000.0, 18000.0, 24000.0,
];
/// Thresholds of the ash-level sweep (fractions of the regeneration trigger).
pub const LEVEL_GRID: [f64; 5] = [0.5, 0.6, 0.7, 0.8, 0.9];

/// One policy's fleet result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolicyRow {
    /// The policy.
    pub policy: CleanPolicy,
    /// Fleet result.
    pub fleet: DpfFleet,
}

/// The ash-cleaning sweep on one duty: age grid, ash-level grid and "only when full";
/// `n` units of `horizon_h` each.
#[must_use]
pub fn sweep(
    p: &AftertreatmentParams,
    modes: &[ExhaustMode],
    n: u64,
    horizon_h: f64,
    seed: u64,
) -> Vec<PolicyRow> {
    let mut pols: Vec<CleanPolicy> = AGE_GRID_H
        .iter()
        .map(|h| CleanPolicy::Age {
            interval_s: h * HOUR_S,
        })
        .collect();
    pols.extend(
        LEVEL_GRID
            .iter()
            .map(|&t| CleanPolicy::AshLevel { threshold: t }),
    );
    pols.push(CleanPolicy::Never);
    pols.into_iter()
        .map(|policy| PolicyRow {
            policy,
            fleet: simulate_fleet(p, modes, policy, n, horizon_h * HOUR_S, seed),
        })
        .collect()
}

fn policy_name(p: &CleanPolicy) -> String {
    match p {
        CleanPolicy::Age { interval_s } => format!("every {:.0} h", interval_s / HOUR_S),
        CleanPolicy::AshLevel { threshold } => format!("ash level {threshold:.1} x trigger"),
        CleanPolicy::Never => "only when full".into(),
    }
}

/// The sweep table in Markdown, cost in CU per operating hour.
#[must_use]
pub fn sweep_report(rows: &[PolicyRow]) -> String {
    let mut s = String::from(
        "| Policy | Cost CU/h | Planned cleanings | Found full | Regenerations /100 h | Dosing kg/h | Back-pressure fuel kg/h | First cleaning h |\n|---|---|---|---|---|---|---|---|\n",
    );
    for r in rows {
        let f = &r.fleet;
        let _ = writeln!(
            s,
            "| {} | {:.3} (±{:.3}) | {:.2} | {:.2} | {:.2} | {:.4} | {:.4} | {:.0} |",
            policy_name(&r.policy),
            f.cost_per_s * HOUR_S,
            f.cost_se_per_s * HOUR_S,
            f.cleanings,
            f.forced,
            f.regens_per_100h,
            f.dosing_kg_per_h,
            f.backpressure_kg_per_h,
            f.first_clean_s / HOUR_S
        );
    }
    s
}
