//! The transient bench of engine 3 (VGT, EGR and ICP design, Section 5): the engine on
//! the dynamometer with the governor and the air-path and ICP controller in the loop on
//! ideal measurements, and its duty cycles, run with every invariant of the kernel
//! monitored.
//!
//! Per tick, after the plant step of tick `k`: the governor computes the fuel command
//! `u_k` from crank speed, boost and intake temperature; the air-path controller computes
//! the VGT and EGR valve commands and the IPR duty from crank speed, `u_k`, the full-load
//! fuel, the exhaust back pressure and the rail's ICP. Before the step of tick `k + 1`
//! the actuators take their commands, the EGR cooler its coolant flow, the rail is
//! integrated over the tick (backward Euler) with the IPR duty and the injectors' oil
//! draw, its pump drive power is charged to the crank, and the injectors deliver the
//! command at the rail's pressure (the driver reads the same pressure: ideal
//! measurement).

use esim_ecu::control::{Controller, ControllerParams, Demand, Limit};
use esim_ecu::egr_vgt::{AirPathControl, AirPathInputs, AirPathOutputs, LoopParams};
use esim_engine::{CrankMode, Simulation};
use esim_plant::{ThermalNetworkParams, delivered_fuel_kg};

use crate::bench::{Bench, BenchConfig, ControlHook, DynoMode, RunSummary, Setpoints, TickTruth};
use crate::duty::rpm_to_omega;
use crate::error::BenchError;
use crate::model::EngineModel;

use super::calibrate::cold_guess_for;
use super::point::{Context, Targets, solve_vgt_loop, solve_with_dp_check};
use super::{Rating, Which, full_load_curve, maps, ratings};

/// The governor parameters of `rating` in calibrated `m` at tick `dt_s` (s): the rating's
/// full-load fuel curve ([`full_load_curve`]), its idle speeds, the controller's gains and
/// smoke limit, and the plant's speed-density air estimate.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn governor_params(
    m: &EngineModel,
    rating: &Rating,
    dt_s: f64,
) -> Result<ControllerParams, BenchError> {
    let n_cyl = m.s("cyl", "n_cyl")?;
    let bore = m.s("cyl", "bore_m")?;
    let stroke = m.s("cyl", "stroke_m")?;
    Ok(ControllerParams {
        kp: m.s("controller", "kp_kg_s_per_rad")?,
        ki: m.s("controller", "ki_per_s")?,
        omega_low_idle: rating.omega_low_idle,
        omega_high_idle: rating.omega_high_idle,
        full_load: full_load_curve(m, rating)?,
        lambda_smoke: m.s("controller", "lambda_smoke")?,
        afr_s: m.gas.afr_stoich(),
        c_v: [
            m.s("cyl", "c_v0")?,
            m.s("cyl", "c_v1")?,
            m.s("cyl", "c_v2")?,
        ],
        v_d_m3: n_cyl * std::f64::consts::PI / 4.0 * bore * bore * stroke,
        n_cyl,
        r_air: m.gas.r_j_per_kg_k(0.0),
        dt_s,
    })
}

/// The air-path loop gains of `m` at tick `dt_s` (s) (N18).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn loop_params(m: &EngineModel, dt_s: f64) -> Result<LoopParams, BenchError> {
    Ok(LoopParams {
        vgt_band_pa: m.s("controller", "vgt_band_pa")?,
        vgt_ti_s: m.s("controller", "vgt_ti_s")?,
        ipr_band_pa: m.s("controller", "ipr_band_pa")?,
        ipr_ti_s: m.s("controller", "ipr_ti_s")?,
        dt_s,
    })
}

/// The governor, the air-path and ICP controller and the ICP rail in the bench loop.
pub struct Dt466Hook {
    /// The governor.
    pub gov: Controller,
    /// The air-path and ICP controller.
    pub air: AirPathControl,
    /// The ICP system, the EGR cooler's coolant share and the fuel density.
    pub ctx: Context,
    /// The thermal network's parameters (coolant pump and properties).
    pub thermal: ThermalNetworkParams,
    dt_s: f64,
    p_amb_pa: f64,
    /// Rail gauge pressure (Pa).
    pub p_icp_pa: f64,
    omega: f64,
    q_cmd: f64,
    /// The air-path outputs the actuators take before the next step.
    pub out: AirPathOutputs,
    sig_map: usize,
    sig_imt: usize,
    sig_ebp: usize,
}

impl ControlHook for Dt466Hook {
    fn command(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), BenchError> {
        let q = self.gov.update(
            t.omega,
            t.signals[self.sig_map],
            t.signals[self.sig_imt],
            sp.demand,
        );
        self.out = self.air.update(&AirPathInputs {
            omega_rad_per_s: t.omega,
            q_kg: q,
            q_fl_kg: self.gov.rated_full_load_fuel(t.omega),
            ebp_gauge_pa: t.signals[self.sig_ebp] - self.p_amb_pa,
            map_gauge_pa: t.signals[self.sig_map] - self.p_amb_pa,
            icp_pa: self.p_icp_pa,
            egr_enabled: true,
            vgt_closed_loop: true,
            icp_closed_loop: true,
        });
        self.omega = t.omega;
        self.q_cmd = q;
        Ok((q, self.gov.limit))
    }

    fn after_inputs(&mut self, _k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        sim.set_commands(&[self.out.x_vgt, self.out.x_egr])?;
        let omega_now = match sim.air().layout().crank_off {
            Some(off) => sim.state().0[off],
            None => sim.air().held().omega_e_rad_per_s,
        };
        let q_now = sim.air().held().q_fuel_kg;
        let thermal = &self.thermal;
        let n_rpm = omega_now.max(0.0) * 30.0 / std::f64::consts::PI;
        let mdot_c = self.ctx.egr_coolant_fraction * thermal.pump.mdot_kg_per_s(n_rpm);
        let cp_c = thermal.coolant.cp_j_per_kg_k(thermal.thermostat.t_full_k);
        let air = sim.air_mut();
        for i in 0..air.coolant_cooler_holds().len() {
            let h = air.coolant_cooler_holds()[i];
            let c = &mut air.held_mut().coolers[h];
            c.mdot_kg_per_s = mdot_c;
            c.cp_j_per_kg_k = cp_c;
        }
        let f = self
            .ctx
            .icp
            .step(
                self.p_icp_pa,
                self.dt_s,
                omega_now,
                self.out.ipr_duty,
                self.ctx.oil_draw(q_now, omega_now),
            )
            .map_err(|e| BenchError::Derivation(format!("ICP rail: {e}")))?;
        self.p_icp_pa = f.p_pa;
        let held = air.held_mut();
        held.p_acc_w += f.p_drive_w;
        held.q_fuel_kg = delivered_fuel_kg(&self.ctx.icp, held.q_fuel_kg, f.p_pa, f.p_pa);
        Ok(())
    }
}

/// Engine 3 on the bench with its controller.
pub struct Dt466Bench {
    /// The bench.
    pub bench: Bench,
    /// The controller in the loop.
    pub hook: Dt466Hook,
    /// Brake torque of the steady start (N m).
    pub torque0_n_m: f64,
}

impl Dt466Bench {
    /// Runs `duration_s` (s) of `schedule` from the current tick.
    ///
    /// # Errors
    ///
    /// As [`Bench::run_with`].
    pub fn run(
        &mut self,
        schedule: &dyn Fn(f64) -> Setpoints,
        duration_s: f64,
    ) -> Result<RunSummary, BenchError> {
        self.bench.run_with(schedule, duration_s, &mut self.hook)
    }
}

/// The bench of calibrated `m` with the controller of rating `rating` (index in
/// [`ratings`]), at the steady state of crank speed `omega` (rad/s) and brake torque
/// `torque` (N m) with the controller's part-load targets (the VGT on the back pressure,
/// the EGR valve on its map, the ICP held), gross (fan off the crank, as the steady
/// points), sized for `duration_s` (s).
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge.
pub fn bench_at(
    m: &EngineModel,
    rating: usize,
    omega: f64,
    torque: f64,
    duration_s: f64,
) -> Result<Dt466Bench, BenchError> {
    bench_at_level(m, rating, omega, torque, false, duration_s, false)
}

/// [`bench_at`] with optional ambient cold start (`cold`) and crank-angle level
/// (`crank_angle`).
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge.
pub fn bench_at_level(
    m: &EngineModel,
    rating: usize,
    omega: f64,
    torque: f64,
    cold: bool,
    duration_s: f64,
    crank_angle: bool,
) -> Result<Dt466Bench, BenchError> {
    let rs = ratings(m)?;
    let r = rs
        .get(rating)
        .ok_or_else(|| BenchError::Derivation(format!("no rating {rating}")))?;
    let c = m.conditions()?;
    let mut plant = m.plant(CrankMode::Speed, &c)?;
    let dt = plant.settings.tick_s;
    let thermal = plant
        .thermal_params
        .ok_or_else(|| BenchError::Derivation("the bench needs a thermal network".into()))?;
    let ctx = Context::of(m)?;
    let mp = maps(m)?;
    let gp = governor_params(m, r, dt)?;
    let gov = Controller::new(gp.clone(), 0.0);
    let q_fl = gov.full_load_fuel(omega);
    let p_em = |q: f64| c.p_amb_pa + mp.targets(omega, q, q_fl).ebp_gauge_pa;
    let p_icp = |q: f64| mp.targets(omega, q, q_fl).icp_pa;
    let valve = |q: f64| mp.targets(omega, q, q_fl).x_egr;
    // Start from the rated full-load guess scaled to the torque.
    let which = if omega > 0.5 * (r.omega[0] + r.omega[1]) {
        Which::Rated
    } else {
        Which::Peak
    };
    let frac = (torque / r.torque[which.index()]).clamp(0.05, 1.0);
    let targets = Targets {
        torque_n_m: torque,
        fuel_kg: None,
        p_em: &p_em,
        p_icp: &p_icp,
        x_egr: &valve,
    };
    let guess = cold_guess_for(m, r, which)?;
    let (primary, fallback) = if frac < 0.5 {
        (None, Some(&guess))
    } else {
        (Some(&guess), None)
    };
    let s = solve_vgt_loop(&mut plant, &ctx, omega, &targets, frac * q_fl, 0.5, primary).or_else(
        |_| {
            solve_vgt_loop(
                &mut plant,
                &ctx,
                omega,
                &targets,
                frac * q_fl,
                0.5,
                fallback,
            )
        },
    )?;
    let mut s = solve_with_dp_check(&mut plant, &ctx, omega, &targets, mp.egr_dp_band_pa, s)?;
    if cold {
        s.guess.thermal = Some([c.t_amb_k; 5]);
    }
    let p = &s.point;
    let mut cfg = BenchConfig::from_model(m)?;
    cfg.fan_on_crank = false;
    let ticks = (duration_s / dt).round() as u64 + 1;
    let acts = [p.spec.x_vgt, p.spec.x_egr];
    let bench = if crank_angle {
        Bench::new_crank_angle_with_controller(
            m,
            cfg,
            &s.guess,
            &p.base,
            None,
            ticks,
            gp.clone(),
            Some(&acts),
        )?
    } else {
        Bench::new_with_controller(
            m,
            cfg,
            &s.guess,
            omega,
            p.spec.q_fuel_kg,
            p.base.torque_n_m,
            ticks,
            gp.clone(),
            Some(&acts),
        )?
    };
    let (sig_map, sig_imt) = bench.location_signals();
    let sig_ebp = bench
        .sim()
        .air()
        .signal_index("em.p_pa")
        .ok_or_else(|| BenchError::Derivation("no signal em.p_pa".into()))?;
    let duty = ctx.icp.steady_duty(
        p.spec.p_icp_pa,
        omega,
        ctx.oil_draw(p.spec.q_fuel_kg, omega),
    );
    let air = AirPathControl::new(mp, loop_params(m, dt)?, p.spec.x_vgt, duty);
    let out = AirPathOutputs {
        x_egr: p.spec.x_egr,
        ..air.last
    };
    Ok(Dt466Bench {
        bench,
        hook: Dt466Hook {
            gov: Controller::new(gp, p.spec.q_fuel_kg),
            air,
            p_amb_pa: c.p_amb_pa,
            p_icp_pa: p.spec.p_icp_pa,
            omega,
            q_cmd: p.spec.q_fuel_kg,
            out,
            ctx,
            thermal,
            dt_s: dt,
            sig_map,
            sig_imt,
            sig_ebp,
        },
        torque0_n_m: p.base.torque_n_m,
    })
}

/// The duty cycles of engine 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cycle {
    /// Governor at the rated speed of the rating, torque dynamometer stepping 25 → 60 →
    /// 95 → 40 → 25 % of the rating's rated torque.
    LoadSteps,
    /// Full pedal with the speed dynamometer ramping from rated speed down to the
    /// peak-torque speed of the rating.
    FullLoadRamp,
}

impl Cycle {
    /// Every cycle.
    pub const ALL: [Self; 2] = [Self::LoadSteps, Self::FullLoadRamp];

    /// The cycle's name.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::LoadSteps => "load steps at rated speed",
            Self::FullLoadRamp => "full-load speed ramp",
        }
    }

    /// The cycle's length (s).
    #[must_use]
    pub fn duration_s(self) -> f64 {
        match self {
            Self::LoadSteps => 20.0,
            Self::FullLoadRamp => 20.0,
        }
    }
}

/// Runs `cycle` on calibrated `m` with the controller of the base rating (the first).
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge or a kernel error other than
/// an invariant violation (which the summary carries).
pub fn run_cycle(m: &EngineModel, cycle: Cycle) -> Result<RunSummary, BenchError> {
    let rs = ratings(m)?;
    let r = &rs[0];
    let (w_r, w_p) = (r.omega[0], r.omega[1]);
    let t_r = r.torque[0];
    let d = cycle.duration_s();
    match cycle {
        Cycle::LoadSteps => {
            let mut b = bench_at(m, 0, w_r, 0.25 * t_r, d)?;
            let schedule = |t: f64| {
                let f = match t {
                    t if t < 2.0 => 0.25,
                    t if t < 7.0 => 0.6,
                    t if t < 12.0 => 0.95,
                    t if t < 16.0 => 0.4,
                    _ => 0.25,
                };
                Setpoints {
                    dyno: DynoMode::Torque(f * t_r),
                    demand: Demand::Speed(w_r),
                }
            };
            b.run(&schedule, d)
        }
        Cycle::FullLoadRamp => {
            let mut b = bench_at(m, 0, w_r, t_r, d)?;
            let n_r = w_r * 30.0 / std::f64::consts::PI;
            let n_p = w_p * 30.0 / std::f64::consts::PI;
            let rate = (n_r - n_p) / (d - 4.0);
            let schedule = move |t: f64| Setpoints {
                dyno: DynoMode::Speed(rpm_to_omega((n_r - rate * (t - 1.0).max(0.0)).max(n_p))),
                demand: Demand::Pedal(1.0),
            };
            b.run(&schedule, d)
        }
    }
}
