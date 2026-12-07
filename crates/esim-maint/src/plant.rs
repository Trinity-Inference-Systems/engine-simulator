//! Operating stress of duty modes from the plant (design: Duty-cycle abstraction): steady
//! solves at each mode with the degradation hooks applied, the full-load modes at the
//! controller's fuel limit, the part-load modes at the torque of the mode.

use std::sync::Mutex;

use esim_bench::calibrate::rated_guess;
use esim_bench::controller::controller_params;
use esim_bench::dt466;
use esim_bench::it4;
use esim_bench::model::Overlay;
use esim_bench::point::solve_continued_or_relaxed;
use esim_bench::{EngineFamily, EngineModel, Point, PointSpec};
use esim_ecu::control::Controller;
use esim_ecu::egr_vgt::AirPathMaps;
use esim_engine::{CrankMode, Plant, SteadyGuess};
use esim_wear::model::{N_HOOKS, N_STRESS};
use esim_wear::{Duty, Hooks, LinearStress, Stress, StressModel, WearError};

use crate::error::MaintError;

/// Writes the degradation hooks into a plant (steady or transient): the air cleaner's
/// area factor, the charge air cooler's fouling, the compressor and turbine efficiency
/// factors, the injector flow and spray factors, the blow-by fraction and the oil
/// viscosity factor (friction and turbocharger bearings).
pub fn apply_hooks(air: &mut esim_engine::AirPath, h: &Hooks) {
    for (comp, hook, v) in [
        ("air_filter", "area_factor", h.filter_area_factor()),
        ("cac", "fouling", h.cac_r_k_per_w),
        ("comp", "eta_factor", h.comp_eta),
        ("turb", "eta_factor", h.turb_eta),
    ] {
        if let Some(ph) = air.plant_hook(comp, hook) {
            air.set_plant_hook(ph, v);
        }
    }
    let held = air.held_mut();
    held.cylinder_wear.k_inj = h.k_inj;
    held.cylinder_wear.k_eta_inj = h.k_eta_inj;
    held.cylinder_wear.x_blowby = h.x_blowby;
    held.friction_wear.k_visc = h.k_visc;
    held.oil_viscosity_ratio = h.k_visc;
}

/// The stress of a steady point; `lost_power_w` is signed (negative where degradation
/// gains power, as thinner oil does), so that differences stay linear.
#[must_use]
pub fn stress_of(p: &Point, lost_power_w: f64) -> Stress {
    Stress {
        omega_rad_per_s: p.spec.omega_rad_per_s,
        mdot_fuel_kg_per_s: p.mdot_fuel_kg_per_s,
        mdot_air_kg_per_s: p.w_air_kg_per_s,
        phi: p.phi,
        p_max_pa: p.p_max_pa,
        t_oil_k: p.t_oil_k,
        t_coolant_k: p.t_coolant_k,
        power_w: p.power_w,
        p_im_pa: p.p_im_pa,
        t_im_k: p.t_im_k,
        lost_power_w,
    }
}

/// A converged solution: its spec and its guess for the next solve.
type Solution = (PointSpec, SteadyGuess);

/// Extra air-path state for Engine 3 (Navistar DT 466: VGT, EGR, HEUI ICP).
struct Dt466Ctx {
    ctx: dt466::point::Context,
    maps: AirPathMaps,
    /// Fixed nominal `(x_vgt, x_egr, p_icp_pa)` per duty mode.
    controls: Vec<(f64, f64, f64)>,
}

/// Extra air-path state for Engine 1 IT4 (Deere 4045HFC92: cooled EGR + exhaust throttle).
struct It4Ctx {
    model: EngineModel,
    /// Fixed nominal `[u_egr, u_thr]` commands per duty mode.
    commands: Vec<[f64; 2]>,
}

/// Steady solves of a duty's modes on any calibrated engine plant (speed-imposed crank,
/// installed fan on the crank): Engine 1 (Deere 4045 T3 & IT4), Engine 2 (Series 60), or
/// Engine 3 (Navistar DT 466).
pub struct ModeSolver {
    plant: Plant,
    ctrl: Controller,
    dt466: Option<Dt466Ctx>,
    it4: Option<It4Ctx>,
    speeds: Vec<f64>,
    fractions: Vec<f64>,
    weights: Vec<f64>,
    /// New-engine full-load torque at each mode speed (N m).
    t_max_new: Vec<f64>,
    /// New-engine full-load power at each mode speed (W).
    p_max_new: Vec<f64>,
    /// Last solution of each mode.
    last: Vec<Solution>,
    /// Torque each part-load mode is solved at (N m): the mode's fraction of `t_max_new`,
    /// raised where the steady solve cannot reach it (low idle).
    targets: Vec<f64>,
}

/// Torque a part-load mode's fuel secant must reach (N m). The linear stress model takes
/// forward differences of these solves with hook steps that move a mode's torque by a
/// few hundredths of a newton metre at low idle; a tolerance of that size would accept the
/// unperturbed fuel and zero the derivative, so the tolerance sits well below it.
const TORQUE_TOL_N_M: f64 = 1.0e-3;

impl ModeSolver {
    /// The solver for `duty` on `model` (calibrated Engine 1, Engine 2, or Engine 3).
    ///
    /// # Errors
    ///
    /// [`MaintError`] when the plant cannot be built or a new-engine mode does not
    /// converge.
    pub fn new(model: &EngineModel, duty: &Duty) -> Result<Self, MaintError> {
        let family = EngineFamily::parse_variant(&model.variant)?;
        if family == EngineFamily::NavistarDt466 {
            return Self::new_dt466(model, duty);
        }
        let is_it4 = family == EngineFamily::DeereIt4;
        let cond = model.conditions()?;
        let mut plant = model.plant(CrankMode::Speed, &cond)?;
        let ctrl = Controller::new(controller_params(model, 1.0e-3)?, 0.0);
        let mut ov = Overlay::default();
        ov.set("comp", "s_n", model.s("comp", "s_n")?, "derived", "");
        let g0 = rated_guess(model, &ov)?;
        let w_rated = model.s("rated", "omega_rad_per_s")?;
        let rated = PointSpec {
            omega_rad_per_s: w_rated,
            q_fuel_kg: ctrl.full_load_fuel(w_rated),
            fan_on_crank: true,
        };
        if is_it4 {
            it4::hold(model, &mut plant, w_rated, [0.0, 0.0])?;
        }
        let (_, g_rated) = solve_continued_or_relaxed(&mut plant, &rated, Some(&g0), None)?;
        let it4_ctx = if is_it4 {
            let egr = it4::EgrTargets::of(model)?;
            let mut commands = Vec::with_capacity(duty.speed_rad_per_s.len());
            for (&w, &frac) in duty.speed_rad_per_s.iter().zip(&duty.torque_fraction) {
                if frac > 0.0
                    && let Some(e) = egr
                {
                    let spec = PointSpec {
                        omega_rad_per_s: w,
                        q_fuel_kg: ctrl.full_load_fuel(w),
                        fan_on_crank: true,
                    };
                    let target = e.fraction(w) * frac;
                    let cmd = it4::solve_egr(
                        model,
                        &mut plant,
                        &spec,
                        Some(&g_rated),
                        Some((&rated, &g_rated)),
                        target,
                        0.0,
                    )
                    .map_or([0.0, 0.0], |sol| [sol.u, sol.u_thr]);
                    commands.push(cmd);
                } else {
                    commands.push([0.0, 0.0]);
                }
            }
            Some(It4Ctx {
                model: model.clone(),
                commands,
            })
        } else {
            None
        };
        let mut s = Self {
            plant,
            ctrl,
            dt466: None,
            it4: it4_ctx,
            speeds: duty.speed_rad_per_s.clone(),
            fractions: duty.torque_fraction.clone(),
            weights: duty.weight.clone(),
            t_max_new: Vec::new(),
            p_max_new: Vec::new(),
            last: Vec::new(),
            targets: Vec::new(),
        };
        apply_hooks(&mut s.plant.air, &Hooks::NEW);
        let anchor = (rated, g_rated);
        for m in 0..s.speeds.len() {
            if s.fractions[m] > 0.0 {
                let (p, sol) = s.full_load(s.speeds[m], &anchor, m)?;
                s.t_max_new.push(p.torque_n_m);
                s.p_max_new.push(p.power_w);
                s.last.push(sol);
                s.targets.push(s.fractions[m] * p.torque_n_m);
            } else {
                // Low idle: no full-load solve there (the steady solver does not reach
                // full load at low idle); start from the lightest fuel fraction that
                // converges (0.10 first for Deere 4045 bit-identity, stepping up for
                // larger engines with higher motoring friction).
                let w = s.speeds[m];
                let q_fl = s.ctrl.full_load_fuel(w);
                let mut try_frac = |frac_q: f64| {
                    let spec = PointSpec {
                        omega_rad_per_s: w,
                        q_fuel_kg: frac_q * q_fl,
                        fan_on_crank: true,
                    };
                    s.solve(&spec, &anchor, m).map(|(_, sol)| sol)
                };
                let sol = try_frac(0.1)
                    .or_else(|_| try_frac(0.2))
                    .or_else(|_| try_frac(0.3))
                    .or_else(|_| try_frac(0.4))?;
                s.t_max_new.push(f64::NAN);
                s.p_max_new.push(0.0);
                s.last.push(sol);
                s.targets.push(0.0);
            }
        }
        s.relax_part_load_targets()?;
        Ok(s)
    }

    fn new_dt466(model: &EngineModel, duty: &Duty) -> Result<Self, MaintError> {
        let cond = model.conditions()?;
        let mut plant = model.plant(CrankMode::Speed, &cond)?;
        let rs = dt466::ratings(model)?;
        let r = &rs[0];
        let gp = dt466::bench::governor_params(model, r, 1.0e-3)?;
        let ctrl = Controller::new(gp, 0.0);
        let ctx = dt466::point::Context::of(model)?;
        let maps = dt466::maps(model)?;
        let g_rated = dt466::calibrate::cold_guess_for(model, r, dt466::Which::Rated)?;
        let g_peak = dt466::calibrate::cold_guess_for(model, r, dt466::Which::Peak)?;
        let mut controls = Vec::with_capacity(duty.speed_rad_per_s.len());
        let mut t_max_new = Vec::with_capacity(duty.speed_rad_per_s.len());
        let mut p_max_new = Vec::with_capacity(duty.speed_rad_per_s.len());
        let mut last = Vec::with_capacity(duty.speed_rad_per_s.len());
        let mut targets = Vec::with_capacity(duty.speed_rad_per_s.len());
        apply_hooks(&mut plant.air, &Hooks::NEW);
        for (m, (&w, &frac)) in duty
            .speed_rad_per_s
            .iter()
            .zip(&duty.torque_fraction)
            .enumerate()
        {
            let q_fl = ctrl.full_load_fuel(w);
            let p_em = |q: f64| cond.p_amb_pa + maps.targets(w, q, q_fl).ebp_gauge_pa;
            let p_icp = |q: f64| maps.targets(w, q, q_fl).icp_pa;
            let valve = |q: f64| maps.targets(w, q, q_fl).x_egr;
            let guess = if w > 0.5 * (r.omega[0] + r.omega[1]) {
                &g_rated
            } else {
                &g_peak
            };
            if frac > 0.0 {
                let fl_spec = dt466::point::DtSpec {
                    omega_rad_per_s: w,
                    q_fuel_kg: q_fl,
                    x_vgt: 0.5,
                    x_egr: valve(q_fl),
                    p_icp_pa: p_icp(q_fl),
                    fan_on_crank: true,
                };
                // Solve full load at mapped EBP/EGR/ICP using the VGT loop at the
                // controller's full-load fuel; the torque is the plant's.
                let fl_tq_est = if (w - r.omega[0]).abs() < (w - r.omega[1]).abs() {
                    r.torque[0]
                } else {
                    r.torque[1]
                };
                let t_fl = dt466::point::Targets {
                    torque_n_m: fl_tq_est,
                    fuel_kg: Some(q_fl),
                    p_em: &p_em,
                    p_icp: &p_icp,
                    x_egr: &valve,
                };
                // From the cold guess directly, else from part load up (the guess holds
                // the published pressures of part load).
                let full = match dt466::point::solve_vgt_loop(
                    &mut plant,
                    &ctx,
                    w,
                    &t_fl,
                    q_fl,
                    0.5,
                    Some(guess),
                ) {
                    Ok(sol) => Ok(sol),
                    Err(_) => dt466::calibrate::cold_solve(
                        &mut plant,
                        &ctx,
                        w,
                        &t_fl,
                        q_fl,
                        0.5,
                        guess.clone(),
                    )
                    .and_then(|s0| {
                        dt466::point::solve_vgt_loop(
                            &mut plant,
                            &ctx,
                            w,
                            &t_fl,
                            q_fl,
                            s0.point.spec.x_vgt,
                            Some(&s0.guess),
                        )
                    }),
                };
                let (pt_fl, g_fl, xv_fl, xe_fl, icp_fl) = if let Ok(sol) = full {
                    let q_use = sol.point.spec.q_fuel_kg.min(q_fl);
                    let ds = dt466::point::DtSpec {
                        omega_rad_per_s: w,
                        q_fuel_kg: q_use,
                        x_vgt: sol.point.spec.x_vgt,
                        x_egr: sol.point.spec.x_egr,
                        p_icp_pa: p_icp(q_use),
                        fan_on_crank: true,
                    };
                    let (p, g) = dt466::point::solve(&mut plant, &ctx, &ds, Some(&sol.guess))?;
                    (p, g, ds.x_vgt, ds.x_egr, ds.p_icp_pa)
                } else {
                    let (p, g) = dt466::point::solve(&mut plant, &ctx, &fl_spec, Some(guess))
                        .or_else(|_| dt466::point::solve(&mut plant, &ctx, &fl_spec, None))?;
                    (p, g, fl_spec.x_vgt, fl_spec.x_egr, fl_spec.p_icp_pa)
                };
                let tq_max = pt_fl.base.torque_n_m;
                let pw_max = pt_fl.base.power_w;
                t_max_new.push(tq_max);
                p_max_new.push(pw_max);
                if frac >= 0.999 {
                    controls.push((xv_fl, xe_fl, icp_fl));
                    last.push((pt_fl.base.spec, g_fl));
                    targets.push(tq_max);
                } else {
                    let target_tq = frac * tq_max;
                    let t_part = dt466::point::Targets {
                        torque_n_m: target_tq,
                        fuel_kg: None,
                        p_em: &p_em,
                        p_icp: &p_icp,
                        x_egr: &valve,
                    };
                    let (prim, fall) = if frac < 0.5 {
                        (None, Some(&g_fl))
                    } else {
                        (Some(&g_fl), None)
                    };
                    let sol = dt466::point::solve_vgt_loop(
                        &mut plant,
                        &ctx,
                        w,
                        &t_part,
                        frac * q_fl,
                        xv_fl,
                        prim,
                    )
                    .or_else(|_| {
                        dt466::point::solve_vgt_loop(
                            &mut plant,
                            &ctx,
                            w,
                            &t_part,
                            frac * q_fl,
                            xv_fl,
                            fall,
                        )
                    })?;
                    let xv_p = sol.point.spec.x_vgt;
                    let xe_p = sol.point.spec.x_egr;
                    let q_p = sol.point.spec.q_fuel_kg;
                    let ds_fan = dt466::point::DtSpec {
                        omega_rad_per_s: w,
                        q_fuel_kg: q_p,
                        x_vgt: xv_p,
                        x_egr: xe_p,
                        p_icp_pa: p_icp(q_p),
                        fan_on_crank: true,
                    };
                    let (pt_fan, g_fan) =
                        dt466::point::solve(&mut plant, &ctx, &ds_fan, Some(&sol.guess))
                            .or_else(|_| dt466::point::solve(&mut plant, &ctx, &ds_fan, None))?;
                    controls.push((xv_p, xe_p, ds_fan.p_icp_pa));
                    last.push((pt_fan.base.spec, g_fan));
                    targets.push(target_tq);
                }
            } else {
                // Low idle: open VGT / closed EGR light point; solve down to 0 N m via
                // relax_part_load_targets.
                let q_idle = 0.12 * q_fl;
                let ds = dt466::point::DtSpec {
                    omega_rad_per_s: w,
                    q_fuel_kg: q_idle,
                    x_vgt: 0.25,
                    x_egr: 0.0,
                    p_icp_pa: p_icp(q_idle),
                    fan_on_crank: true,
                };
                let (pt, g) = dt466::point::solve(&mut plant, &ctx, &ds, None)?;
                controls.push((ds.x_vgt, ds.x_egr, ds.p_icp_pa));
                t_max_new.push(f64::NAN);
                p_max_new.push(0.0);
                last.push((pt.base.spec, g));
                targets.push(0.0);
                let _ = m;
            }
        }
        let mut s = Self {
            plant,
            ctrl,
            dt466: Some(Dt466Ctx {
                ctx,
                maps,
                controls,
            }),
            it4: None,
            speeds: duty.speed_rad_per_s.clone(),
            fractions: duty.torque_fraction.clone(),
            weights: duty.weight.clone(),
            t_max_new,
            p_max_new,
            last,
            targets,
        };
        s.relax_part_load_targets()?;
        Ok(s)
    }

    fn relax_part_load_targets(&mut self) -> Result<(), MaintError> {
        // A part-load mode is solved at its own torque with every path of the steady
        // solve, the relaxed last resort included: a raised target is a different
        // operating point, not an answer for the mode, so it comes only when no path
        // solves the mode's own torque (low idle at zero torque, M3 open issue), and then
        // at the lowest torque any path solves, in 10 N m steps. At low idle the plain
        // solve from a warm guess does not reach the cold equilibrium with the thermostat
        // shut within its iteration budget, while the guess pulled towards the ambient
        // does.
        let t_scale = self
            .t_max_new
            .iter()
            .copied()
            .filter(|x| x.is_finite())
            .fold(0.0_f64, f64::max);
        let step = (0.02 * t_scale).max(10.0);
        let max_bump = (0.25 * t_scale).max(100.0);
        for m in 0..self.speeds.len() {
            if self.fractions[m] >= 0.999 {
                continue;
            }
            let mut target = self.targets[m];
            loop {
                if self.at_torque(m, target).is_ok() {
                    break;
                }
                target += step;
                if target > max_bump + self.targets[m] {
                    return Err(MaintError::Wear(WearError::Stress(format!(
                        "mode {m} does not converge up to {target:.0} N m"
                    ))));
                }
            }
            self.targets[m] = target;
        }
        Ok(())
    }

    /// Torque each mode is solved at with new-engine hooks (N m); full-load modes give
    /// the new engine's maximum.
    #[must_use]
    pub fn targets(&self) -> Vec<f64> {
        (0..self.speeds.len())
            .map(|m| {
                if self.fractions[m] >= 0.999 {
                    self.t_max_new[m]
                } else {
                    self.targets[m]
                }
            })
            .collect()
    }

    fn solve(
        &mut self,
        spec: &PointSpec,
        from: &Solution,
        mode: usize,
    ) -> Result<(Point, Solution), MaintError> {
        if let Some(dt) = &self.dt466 {
            let (x_vgt, x_egr, _) = dt.controls[mode];
            let q_fl = self.ctrl.full_load_fuel(spec.omega_rad_per_s);
            let p_icp = dt
                .maps
                .targets(spec.omega_rad_per_s, spec.q_fuel_kg, q_fl)
                .icp_pa;
            let ds = dt466::point::DtSpec {
                omega_rad_per_s: spec.omega_rad_per_s,
                q_fuel_kg: spec.q_fuel_kg,
                x_vgt,
                x_egr,
                p_icp_pa: p_icp,
                fan_on_crank: spec.fan_on_crank,
            };
            let (p, g) = dt466::point::solve(&mut self.plant, &dt.ctx, &ds, Some(&from.1))
                .or_else(|_| dt466::point::solve(&mut self.plant, &dt.ctx, &ds, None))?;
            return Ok((p.base, (*spec, g)));
        }
        if let Some(it4_ctx) = &self.it4 {
            it4::hold(
                &it4_ctx.model,
                &mut self.plant,
                spec.omega_rad_per_s,
                it4_ctx.commands[mode],
            )?;
        }
        let (p, g) = solve_continued_or_relaxed(
            &mut self.plant,
            spec,
            Some(&from.1),
            Some((&from.0, &from.1)),
        )?;
        Ok((p, (*spec, g)))
    }

    /// Full load at `omega`: the controller's full-load fuel, limited by its smoke fuel
    /// at the point's boost and intake temperature (fixed point, at most 6 passes).
    fn full_load(
        &mut self,
        omega: f64,
        from: &Solution,
        mode: usize,
    ) -> Result<(Point, Solution), MaintError> {
        let q_fl = self.ctrl.full_load_fuel(omega);
        let mut q = q_fl;
        let mut start = from.clone();
        let mut out = None;
        for _ in 0..6 {
            let spec = PointSpec {
                omega_rad_per_s: omega,
                q_fuel_kg: q,
                fan_on_crank: true,
            };
            let (p, sol) = self.solve(&spec, &start, mode)?;
            let q_next = q_fl.min(self.ctrl.smoke_fuel(p.p_im_pa, p.t_im_k, omega));
            start = sol.clone();
            out = Some((p, sol));
            if (q_next - q).abs() <= 1e-6 * q_fl {
                break;
            }
            q = q_next;
        }
        out.ok_or_else(|| MaintError::Wear(WearError::Stress("no full-load solve".into())))
    }

    /// Mode `m` at brake torque `target` (N m): secant on the fuel from the mode's last
    /// solution.
    fn at_torque(&mut self, m: usize, target: f64) -> Result<(Point, Solution), MaintError> {
        let omega = self.speeds[m];
        let from = self.last[m].clone();
        let mut q0 = from.0.q_fuel_kg;
        let (mut p0, mut s0) = self.solve(
            &PointSpec {
                omega_rad_per_s: omega,
                q_fuel_kg: q0,
                fan_on_crank: true,
            },
            &from,
            m,
        )?;
        let mut q1 = q0 * (1.0 + 0.02) + 1e-8;
        for _ in 0..20 {
            if (p0.torque_n_m - target).abs() <= TORQUE_TOL_N_M {
                self.last[m] = s0.clone();
                return Ok((p0, s0));
            }
            let (p1, s1) = self.solve(
                &PointSpec {
                    omega_rad_per_s: omega,
                    q_fuel_kg: q1,
                    fan_on_crank: true,
                },
                &s0,
                m,
            )?;
            let slope = (p1.torque_n_m - p0.torque_n_m) / (q1 - q0);
            let q2 = if slope.abs() > 0.0 && slope.is_finite() {
                q1 + (target - p1.torque_n_m) / slope
            } else {
                q1 * 1.05
            };
            q0 = q1;
            p0 = p1;
            s0 = s1;
            q1 = q2.max(0.2 * q0);
        }
        Err(MaintError::Wear(WearError::Stress(format!(
            "mode {m}: no fuel gives {target:.1} N m"
        ))))
    }

    /// The stress of mode `m` with hooks `h`.
    ///
    /// # Errors
    ///
    /// [`MaintError`] for a solve that does not converge.
    pub fn mode(&mut self, m: usize, h: &Hooks) -> Result<Stress, MaintError> {
        apply_hooks(&mut self.plant.air, h);
        let omega = self.speeds[m];
        let from = self.last[m].clone();
        if self.fractions[m] >= 0.999 {
            let (p, sol) = self.full_load(omega, &from, m)?;
            self.last[m] = sol;
            return Ok(stress_of(&p, self.p_max_new[m] - p.power_w));
        }
        let target = self.targets[m];
        let (p, sol) = self.at_torque(m, target)?;
        // A degraded engine that would need more than the controller's fuel limit for the
        // mode's torque runs at full load and falls short.
        let q_lim = self
            .ctrl
            .full_load_fuel(omega)
            .min(self.ctrl.smoke_fuel(p.p_im_pa, p.t_im_k, omega));
        if sol.0.q_fuel_kg <= q_lim * (1.0 + 1e-9) {
            return Ok(stress_of(&p, 0.0));
        }
        let (pf, sf) = self.full_load(omega, &sol, m)?;
        self.last[m] = sf;
        Ok(stress_of(&pf, (target - pf.torque_n_m) * omega))
    }

    /// The stress of every mode with hooks `h`.
    ///
    /// # Errors
    ///
    /// As [`ModeSolver::mode`].
    pub fn all(&mut self, h: &Hooks) -> Result<Vec<Stress>, MaintError> {
        (0..self.speeds.len()).map(|m| self.mode(m, h)).collect()
    }

    /// Time shares of the modes.
    #[must_use]
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// The linear stress model of the duty (design: Fleet coupling): base at new-engine
    /// hooks, Jacobian by forward differences with the steps of [`HOOK_STEPS`].
    ///
    /// # Errors
    ///
    /// As [`ModeSolver::mode`].
    pub fn linearise(&mut self) -> Result<LinearStress, MaintError> {
        let base: Vec<[f64; N_STRESS]> = self
            .all(&Hooks::NEW)?
            .iter()
            .map(Stress::to_array)
            .collect();
        let n = base.len();
        let mut jacobian = vec![[[0.0; N_HOOKS]; N_STRESS]; n];
        for (j, step) in HOOK_STEPS.iter().enumerate() {
            let mut h = Hooks::NEW.to_array();
            h[j] += step;
            let s = self.all(&Hooks::from_array(&h))?;
            for m in 0..n {
                let a = s[m].to_array();
                for i in 0..N_STRESS {
                    jacobian[m][i][j] = (a[i] - base[m][i]) / step;
                }
            }
        }
        Ok(LinearStress {
            weights: self.weights.clone(),
            base,
            jacobian,
        })
    }
}

/// Forward-difference steps of the hooks, in [`Hooks`] order: about a third of each hook's
/// end-of-life change (design: Fleet coupling).
pub const HOOK_STEPS: [f64; N_HOOKS] = [0.3, 5.0e-4, -0.01, -0.01, -0.02, -0.005, -0.05, 0.002];

/// A stress model that re-solves the plant at every call: the reference the linear model
/// is checked against.
pub struct PlantStress {
    solver: Mutex<ModeSolver>,
    weights: Vec<f64>,
}

impl PlantStress {
    /// Wraps a mode solver.
    #[must_use]
    pub fn new(solver: ModeSolver) -> Self {
        let weights = solver.weights().to_vec();
        Self {
            solver: Mutex::new(solver),
            weights,
        }
    }
}

impl StressModel for PlantStress {
    fn weights(&self) -> &[f64] {
        &self.weights
    }

    fn stress(&self, h: &Hooks, out: &mut [Stress]) -> Result<(), WearError> {
        let mut s = self
            .solver
            .lock()
            .map_err(|_| WearError::Stress("mode solver lock poisoned".into()))?;
        for (m, o) in out.iter_mut().enumerate() {
            *o = s.mode(m, h).map_err(|e| WearError::Stress(e.to_string()))?;
            // As the linear model: degradation never makes power out of nothing.
            o.lost_power_w = o.lost_power_w.max(0.0);
        }
        Ok(())
    }
}
