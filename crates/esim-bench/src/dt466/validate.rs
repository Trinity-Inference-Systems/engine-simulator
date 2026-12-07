//! Validation of engine 3 against Appendix A of the diagnostic manual and the fuel rates
//! of the certification table ([validation](../../../../docs/validation.md), DT 466
//! EPA04): every rating's two full-load points solved at the published fuel with the
//! calibrated plant and controller maps, and compared with the published torque
//! (threshold ±3 %) and the brake specific fuel consumption it implies (±4 %), the
//! published boost (±5 %, production tolerance ±14 kPa beside it), and the exhaust back
//! pressure and injection control pressure (compared and reported).

use std::fmt::Write as _;

use esim_engine::CrankMode;

use crate::error::BenchError;
use crate::model::EngineModel;

use super::calibrate::{RatingPoint, WarmStart, cold_guess_for, cold_solve};
use super::point::{Context, Targets, solve_vgt_loop, solve_with_dp_check};
use super::{Rating, Which, maps, omega_to_rpm, ratings};

/// Steps of the EGR valve map from closed to full in each point's solve.
const VALVE_STEPS: u32 = 4;

/// Boost threshold (relative, on absolute pressure), [validation](docs/validation.md).
pub const BOOST_THRESHOLD: f64 = 0.05;
/// Full-load torque threshold (relative), [validation](docs/validation.md).
pub const TORQUE_THRESHOLD: f64 = 0.03;
/// Brake specific fuel consumption threshold (relative), [validation](docs/validation.md).
pub const BSFC_THRESHOLD: f64 = 0.04;

/// One compared point.
#[derive(Clone, Debug)]
pub struct Row {
    /// The rating.
    pub rating: Rating,
    /// Which point.
    pub which: Which,
    /// The solved state.
    pub point: RatingPoint,
}

impl Row {
    /// Boost deviation, model over published minus one (absolute pressures).
    #[must_use]
    pub fn boost_dev(&self) -> f64 {
        self.point.point.base.p_im_pa / self.rating.p_im[self.which.index()] - 1.0
    }

    /// Exhaust back pressure deviation (absolute pressures).
    #[must_use]
    pub fn ebp_dev(&self) -> f64 {
        self.point.point.base.p_em_pa / self.rating.p_em[self.which.index()] - 1.0
    }

    /// ICP deviation.
    #[must_use]
    pub fn icp_dev(&self) -> f64 {
        self.point.point.spec.p_icp_pa / self.rating.p_icp[self.which.index()] - 1.0
    }

    /// Torque deviation at the published fuel, model over published minus one.
    #[must_use]
    pub fn torque_dev(&self) -> f64 {
        self.point.point.base.torque_n_m / self.rating.torque[self.which.index()] - 1.0
    }

    /// The torque at the published fuel passes its threshold.
    #[must_use]
    pub fn torque_pass(&self) -> bool {
        self.torque_dev().abs() <= TORQUE_THRESHOLD
    }

    /// Published brake specific fuel consumption (kg/J): the published fuel over the
    /// published power of the point.
    #[must_use]
    pub fn bsfc_published(&self) -> f64 {
        let i = self.which.index();
        self.point.point.base.mdot_fuel_kg_per_s / (self.rating.torque[i] * self.rating.omega[i])
    }

    /// Deviation of the brake specific fuel consumption: the same fuel over the model's
    /// power against the published power.
    #[must_use]
    pub fn bsfc_dev(&self) -> f64 {
        self.point.point.base.bsfc_kg_per_j / self.bsfc_published() - 1.0
    }

    /// The brake specific fuel consumption passes its threshold.
    #[must_use]
    pub fn bsfc_pass(&self) -> bool {
        self.bsfc_dev().abs() <= BSFC_THRESHOLD
    }

    /// The boost passes its threshold.
    #[must_use]
    pub fn boost_pass(&self) -> bool {
        self.boost_dev().abs() <= BOOST_THRESHOLD
    }
}

/// The validation of one variant.
#[derive(Clone, Debug)]
pub struct Validation {
    /// Variant id.
    pub variant: String,
    /// Parameter-set hash (calibrated).
    pub params_hash: String,
    /// Test barometer (Pa) the gauge values refer to.
    pub p_amb_pa: f64,
    /// The rows, rating by rating, rated first.
    pub rows: Vec<Row>,
}

/// Solves every rating's two points of calibrated `m`.
///
/// # Errors
///
/// Errors of the steady solves.
pub fn validate(m: &EngineModel) -> Result<Validation, BenchError> {
    validate_from(m, None)
}

/// Solves every rating's two points of calibrated `m`; with `warm` (the calibration of
/// `m`'s overlay), the base rating's points start from its calibration states instead of
/// a cold start.
///
/// # Errors
///
/// Errors of the steady solves.
pub fn validate_from(m: &EngineModel, warm: Option<&WarmStart>) -> Result<Validation, BenchError> {
    let rs = ratings(m)?;
    let c = m.conditions()?;
    let mut plant = m.plant(CrankMode::Speed, &c)?;
    let ctx = Context::of(m)?;
    let mp = maps(m)?;
    let mut rows = Vec::new();
    // Each point starts from the previous rating's solution at the same point.
    let mut prev: [Option<(f64, esim_engine::SteadyGuess)>; 2] = Which::BOTH.map(|w| {
        let (_, x, g) = warm?.base_point(w)?;
        Some((x, g.clone()))
    });
    for (r_idx, r) in rs.iter().enumerate() {
        for which in Which::BOTH {
            let i = which.index();
            let w = r.omega[i];
            let q_fl = super::full_load_fuel(m, r)?[i];
            let p_em = |q: f64| c.p_amb_pa + mp.ebp_full_load.at(w, q);
            let p_icp = |q: f64| mp.icp_full_load.at(w, q);
            // The point is solved at the published fuel; the torque is a result.
            let q0 = q_fl;
            let (x0, guess) = match &prev[i] {
                Some((x, g)) => (*x, g.clone()),
                None => {
                    let closed = |_: f64| 0.0;
                    let s = cold_solve(
                        &mut plant,
                        &ctx,
                        w,
                        &Targets {
                            torque_n_m: r.torque[i],
                            fuel_kg: Some(q_fl),
                            p_em: &p_em,
                            p_icp: &p_icp,
                            x_egr: &closed,
                        },
                        q_fl,
                        0.5,
                        cold_guess_for(m, r, which)?,
                    )?;
                    (s.point.spec.x_vgt, s.guess)
                }
            };
            // A cold start (no previous rating at this point) ramps the EGR valve from
            // closed to stay on the forward-EGR branch. When continuing from the previous
            // rating's open-valve solution, try the full mapped valve directly first so we
            // stay on that branch instead of jumping onto an alternate VGT branch at small
            // valve openings.
            let full_valve = |q: f64| mp.egr_full_load.at(w, q);
            let direct = if prev[i].is_some() {
                solve_vgt_loop(
                    &mut plant,
                    &ctx,
                    w,
                    &Targets {
                        torque_n_m: r.torque[i],
                        fuel_kg: Some(q_fl),
                        p_em: &p_em,
                        p_icp: &p_icp,
                        x_egr: &full_valve,
                    },
                    q0,
                    x0,
                    Some(&guess),
                )
                .ok()
                .filter(|s| s.point.egr_rate >= 0.0)
            } else {
                None
            };
            let s = match direct {
                Some(s) => s,
                None => {
                    let mut start = (q0, x0, guess);
                    let mut solved = None;
                    for k in 1..=VALVE_STEPS {
                        let scale = f64::from(k) / f64::from(VALVE_STEPS);
                        let valve = |q: f64| scale * mp.egr_full_load.at(w, q);
                        let s = solve_vgt_loop(
                            &mut plant,
                            &ctx,
                            w,
                            &Targets {
                                torque_n_m: r.torque[i],
                                fuel_kg: Some(q_fl),
                                p_em: &p_em,
                                p_icp: &p_icp,
                                x_egr: &valve,
                            },
                            start.0,
                            start.1,
                            Some(&start.2),
                        )?;
                        start = (s.point.spec.q_fuel_kg, s.point.spec.x_vgt, s.guess.clone());
                        solved = Some(s);
                    }
                    solved.ok_or_else(|| BenchError::Calibration("no valve step".into()))?
                }
            };
            // The controller's pressure-difference check on the mapped position (N35).
            let valve = |q: f64| mp.egr_full_load.at(w, q);
            let s = solve_with_dp_check(
                &mut plant,
                &ctx,
                w,
                &Targets {
                    torque_n_m: r.torque[i],
                    fuel_kg: Some(q_fl),
                    p_em: &p_em,
                    p_icp: &p_icp,
                    x_egr: &valve,
                },
                mp.egr_dp_band_pa,
                s,
            )?;
            prev[i] = Some((s.point.spec.x_vgt, s.guess.clone()));
            rows.push(Row {
                rating: r.clone(),
                which,
                point: RatingPoint {
                    rating: r_idx,
                    which,
                    point: s.point,
                    vgt_saturated: s.vgt_saturated,
                },
            });
        }
    }
    Ok(Validation {
        variant: m.variant.clone(),
        params_hash: m.params.hash(),
        p_amb_pa: c.p_amb_pa,
        rows,
    })
}

/// The comparison and model-state tables in Markdown.
#[must_use]
pub fn report(v: &Validation) -> String {
    let mut s = String::new();
    let g = |p: f64| (p - v.p_amb_pa) / 1e3;
    let _ = writeln!(s, "\n### {} (`{}`)\n", v.variant, v.params_hash);
    let role = |r: &Row| {
        if r.rating.calibration {
            "calibration"
        } else {
            "held out"
        }
    };
    let verdict = |pass: bool| if pass { "pass" } else { "FAIL" };
    let _ = writeln!(
        s,
        "| Rating | Point | Role | Fuel published mg | Torque published N m | Torque model N m | Deviation | Result (±3 %) | BSFC published g/kWh | BSFC model g/kWh | Deviation | Result (±4 %) |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|---|");
    for r in &v.rows {
        let i = r.which.index();
        let p = &r.point.point;
        let _ = writeln!(
            s,
            "| {} | {} | {} | {:.2} | {:.1} | {:.1} | {:+.2} % | {} | {:.1} | {:.1} | {:+.2} % | {} |",
            r.rating.code,
            r.which.name(),
            role(r),
            p.spec.q_fuel_kg * 1e6,
            r.rating.torque[i],
            p.base.torque_n_m,
            100.0 * r.torque_dev(),
            verdict(r.torque_pass()),
            r.bsfc_published() * 3.6e9,
            p.base.bsfc_kg_per_j * 3.6e9,
            100.0 * r.bsfc_dev(),
            verdict(r.bsfc_pass()),
        );
    }
    let _ = writeln!(s);
    let _ = writeln!(
        s,
        "| Rating | Point | Role | Boost published kPa (±tol) | Boost model kPa | Deviation | Result (±5 %) | EBP published kPa | EBP model kPa | Deviation | ICP published MPa | ICP model MPa |"
    );
    let _ = writeln!(s, "|---|---|---|---|---|---|---|---|---|---|---|---|");
    for r in &v.rows {
        let i = r.which.index();
        let p = &r.point.point;
        let _ = writeln!(
            s,
            "| {} | {} | {} | {:.0} (±{:.0}) | {:.1} | {:+.2} % | {} | {:.0} | {:.1}{} | {:+.2} % | {:.1} | {:.2} |",
            r.rating.code,
            r.which.name(),
            role(r),
            g(r.rating.p_im[i]),
            r.rating.p_im_tol / 1e3,
            g(p.base.p_im_pa),
            100.0 * r.boost_dev(),
            verdict(r.boost_pass()),
            g(r.rating.p_em[i]),
            g(p.base.p_em_pa),
            if r.point.vgt_saturated {
                " (VGT at stop)"
            } else {
                ""
            },
            100.0 * r.ebp_dev(),
            r.rating.p_icp[i] / 1e6,
            p.spec.p_icp_pa / 1e6,
        );
    }
    let _ = writeln!(s);
    let _ = writeln!(
        s,
        "| Rating | Point | rpm | q mg | Torque N m | x_vgt | x_egr | EGR rate | lambda fresh | phi | T_im K | T_em K | T_to K | omega_tc krpm | eta_c | eta_t | eta_vol | p_max bar | IPR duty | P_hpop kW | Q_rej kW | Q_egr kW |"
    );
    let _ = writeln!(
        s,
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"
    );
    for r in &v.rows {
        let p = &r.point.point;
        let b = &p.base;
        let _ = writeln!(
            s,
            "| {} | {} | {:.0} | {:.2} | {:.1} | {:.3} | {:.3} | {:.3} | {:.2} | {:.3} | {:.1} | {:.0} | {:.0} | {:.1} | {:.3} | {:.3} | {:.3} | {:.1} | {:.3} | {:.2} | {:.1} | {:.1} |",
            r.rating.code,
            r.which.name(),
            omega_to_rpm(p.spec.omega_rad_per_s),
            p.spec.q_fuel_kg * 1e6,
            b.torque_n_m,
            p.spec.x_vgt,
            p.spec.x_egr,
            p.egr_rate,
            p.lambda_fresh,
            b.phi,
            b.t_im_k,
            b.t_em_k,
            b.t_to_k,
            omega_to_rpm(b.omega_tc_rad_per_s) / 1e3,
            b.eta_comp,
            b.eta_turb,
            b.eta_vol,
            b.p_max_pa / 1e5,
            p.ipr_duty,
            p.p_hpop_w / 1e3,
            b.q_rej_w / 1e3,
            p.q_egr_w / 1e3,
        );
    }
    s
}
