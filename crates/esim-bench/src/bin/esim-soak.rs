//! `esim-soak`: long runs of any modelled engine variant on the bench, a repeated duty
//! period (governor load steps, a full-load speed ramp, pedal steps, low idle) from a cold
//! start, with the invariant monitor on every tick and one CSV line of drift data per
//! period.
//!
//! `cargo run --release -p esim-bench --bin esim-soak -- [--variant <id>] [mv|ca] <hours>`.
//!
//! Defaults to `deere-4045-hf285-t3` when `--variant` is omitted. Supported variants:
//! `deere-4045-hf285-t3`, `deere-4045-it4-below-130kw`, `ddc-s60-12.7-ddec4`,
//! `navistar-dt466-epa04`, and `navistar-dt466-epa04-245hp`.
//!
//! Each line holds the period index, the simulated time from the integer tick and the sum
//! of the periods run (clock drift), the wall time, the worst balance margins since the
//! start, the cumulative compensated mass, burned-mass and energy residuals with their
//! accumulated rounding scales, and the state at the end of the period (crank and turbo
//! speeds, intake pressure, coolant, oil and metal temperatures), whose change from one
//! period to the next shows any drift of the limit cycle.

use std::process::ExitCode;
use std::time::Instant;

use esim_bench::bench::{ControlHook, RunSummary, TickTruth};
use esim_bench::duty::{bench_at_level, rpm_to_omega};
use esim_bench::model::{DEERE, variant_dir};
use esim_bench::{BenchError, DynoMode, EngineFamily, EngineModel, Setpoints};
use esim_ecu::control::{Controller, Demand, Limit};
use esim_engine::{CrankMode, Simulation};
use esim_plant::ThermalNetworkParams;

/// Length of one duty period (s).
const PERIOD_S: f64 = 120.0;

#[derive(Clone, Copy)]
struct DutyProfile {
    base_torque_n_m: f64,
    step_torque_n_m: f64,
    step_rpm: f64,
    ramp_hi_rpm: f64,
    ramp_lo_rpm: f64,
    pedal_rpm: f64,
    idle_rpm: f64,
}

impl DutyProfile {
    fn setpoints(self, t: f64) -> Setpoints {
        let tau = t % PERIOD_S;
        if tau < 30.0 {
            let frac = match tau {
                x if x < 3.0 => 0.0,
                x if x < 9.0 => 0.45,
                x if x < 15.0 => 0.9,
                x if x < 21.0 => 0.25,
                _ => 0.0,
            };
            Setpoints {
                dyno: DynoMode::Torque(
                    self.base_torque_n_m + frac * (self.step_torque_n_m - self.base_torque_n_m),
                ),
                demand: Demand::Speed(rpm_to_omega(self.step_rpm)),
            }
        } else if tau < 57.0 {
            let s = tau - 30.0;
            let span = (self.ramp_hi_rpm - self.ramp_lo_rpm).max(100.0);
            let rate = span / 24.0;
            let n = if s < 1.0 {
                self.ramp_hi_rpm
            } else {
                (self.ramp_hi_rpm - rate * (s - 1.0)).max(self.ramp_lo_rpm)
            };
            Setpoints {
                dyno: DynoMode::Speed(rpm_to_omega(n)),
                demand: Demand::Pedal(1.0),
            }
        } else if tau < 71.0 {
            let s = tau - 57.0;
            Setpoints {
                dyno: DynoMode::Speed(rpm_to_omega(self.pedal_rpm)),
                demand: Demand::Pedal(if (1.0..8.0).contains(&s) { 1.0 } else { 0.2 }),
            }
        } else {
            Setpoints {
                dyno: DynoMode::Torque(self.base_torque_n_m),
                demand: Demand::Speed(rpm_to_omega(self.idle_rpm)),
            }
        }
    }
}

struct It4SoakHook {
    gov: Controller,
    egr_targets: Option<esim_bench::it4::EgrTargets>,
    egr_coolant_fraction: f64,
    thermal: ThermalNetworkParams,
    sig_map: usize,
    sig_imt: usize,
    sig_ebp: usize,
    omega: f64,
    u_egr: f64,
}

impl ControlHook for It4SoakHook {
    fn command(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), BenchError> {
        let p_im = t.signals[self.sig_map];
        let t_im = t.signals[self.sig_imt];
        let p_em = t.signals[self.sig_ebp];
        let q = self.gov.update(t.omega, p_im, t_im, sp.demand);
        let q_fl = self.gov.rated_full_load_fuel(t.omega).max(1e-12);
        let load_frac = (q / q_fl).clamp(0.0, 1.0);
        let u_nom = self.egr_targets.as_ref().map_or(0.0, |et| {
            esim_bench::it4::nominal_egr_command(et, t.omega, load_frac)
        });
        let dp = (p_em - p_im).max(0.0);
        let dp_guard = (dp / 10_000.0).clamp(0.0, 1.0);
        let hi_bp_taper = ((110_000.0 - dp) / 30_000.0).clamp(0.0, 1.0);
        let warm = t
            .sim
            .thermal_state()
            .is_none_or(|th| th.t_coolant_k >= 323.15);
        self.u_egr = if warm {
            (u_nom * dp_guard * hi_bp_taper).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.omega = t.omega;
        Ok((q, self.gov.limit))
    }

    fn after_inputs(&mut self, _k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        sim.set_commands(&[self.u_egr, 0.0])?;
        let n_rpm = self.omega.max(0.0) * 30.0 / std::f64::consts::PI;
        let mdot_c = self.egr_coolant_fraction * self.thermal.pump.mdot_kg_per_s(n_rpm);
        let cp_c = self
            .thermal
            .coolant
            .cp_j_per_kg_k(self.thermal.thermostat.t_full_k);
        let air = sim.air_mut();
        for i in 0..air.coolant_cooler_holds().len() {
            let h = air.coolant_cooler_holds()[i];
            let c = &mut air.held_mut().coolers[h];
            c.mdot_kg_per_s = mdot_c;
            c.cp_j_per_kg_k = cp_c;
        }
        Ok(())
    }
}

enum SoakBench {
    Standard(Box<esim_bench::Bench>),
    It4(Box<(esim_bench::Bench, It4SoakHook)>),
    Dt466(Box<esim_bench::dt466::bench::Dt466Bench>),
}

impl SoakBench {
    fn run(
        &mut self,
        schedule: &dyn Fn(f64) -> Setpoints,
        duration_s: f64,
    ) -> Result<RunSummary, BenchError> {
        match self {
            Self::Standard(b) => b.run(schedule, duration_s),
            Self::It4(pair) => pair.0.run_with(schedule, duration_s, &mut pair.1),
            Self::Dt466(b) => b.run(schedule, duration_s),
        }
    }

    fn t_s(&self) -> f64 {
        match self {
            Self::Standard(b) => b.sim().t_s(),
            Self::It4(pair) => pair.0.sim().t_s(),
            Self::Dt466(b) => b.bench.sim().t_s(),
        }
    }
}

fn build_bench(
    variant: &str,
    duration_s: f64,
    crank_angle: bool,
) -> Result<(SoakBench, DutyProfile), BenchError> {
    let family = EngineFamily::parse_variant(variant)?;
    let dir = variant_dir(variant)?;
    let model = EngineModel::load(&dir, variant)?;
    match family {
        EngineFamily::NavistarDt466 => {
            let rs = esim_bench::dt466::ratings(&model)?;
            let r = &rs[0];
            let n_r = r.omega[0] * 30.0 / std::f64::consts::PI;
            let n_p = r.omega[1] * 30.0 / std::f64::consts::PI;
            let n_idle = r.omega_low_idle * 30.0 / std::f64::consts::PI;
            let b = esim_bench::dt466::bench::bench_at_level(
                &model,
                0,
                rpm_to_omega(1400.0),
                0.3 * r.torque[1],
                true,
                duration_s,
                crank_angle,
            )?;
            let profile = DutyProfile {
                base_torque_n_m: 0.08 * r.torque[0],
                step_torque_n_m: r.torque[0],
                step_rpm: n_r,
                ramp_hi_rpm: n_r,
                ramp_lo_rpm: n_p,
                pedal_rpm: 0.5 * (n_r + n_p),
                idle_rpm: n_idle,
            };
            Ok((SoakBench::Dt466(Box::new(b)), profile))
        }
        EngineFamily::DeereIt4 => {
            let ctrl = Controller::new(
                esim_bench::controller::controller_params(&model, 1.0e-3)?,
                0.0,
            );
            let omega0 = rpm_to_omega(1200.0);
            let q0 = 0.3 * ctrl.full_load_fuel(omega0);
            let egr_targets = esim_bench::it4::EgrTargets::of(&model)?;
            let (b, _, _) = esim_bench::it4::bench_at_level(
                &model,
                omega0,
                q0,
                0.0,
                0.0,
                true,
                duration_s,
                crank_angle,
            )?;
            let (sig_map, sig_imt) = b.location_signals();
            let sig_ebp = b
                .sim()
                .air()
                .signal_index("em.p_pa")
                .ok_or_else(|| BenchError::Derivation("no signal em.p_pa".into()))?;
            let thermal = model
                .plant(CrankMode::Speed, &model.conditions()?)?
                .thermal_params
                .ok_or_else(|| BenchError::Derivation("IT4 soak needs thermal network".into()))?;
            let egr_coolant_fraction = model.s("egr_design", "coolant_fraction")?;
            let hook = It4SoakHook {
                gov: Controller::new(
                    esim_bench::controller::controller_params(&model, 1.0e-3)?,
                    q0,
                ),
                egr_targets,
                egr_coolant_fraction,
                thermal,
                sig_map,
                sig_imt,
                sig_ebp,
                omega: omega0,
                u_egr: 0.0,
            };
            let profile = DutyProfile {
                base_torque_n_m: 40.0,
                step_torque_n_m: 373.0,
                step_rpm: 2000.0,
                ramp_hi_rpm: 2200.0,
                ramp_lo_rpm: 1200.0,
                pedal_rpm: 1600.0,
                idle_rpm: 850.0,
            };
            Ok((SoakBench::It4(Box::new((b, hook))), profile))
        }
        EngineFamily::DdcS60 | EngineFamily::DeereT3 => {
            let ctrl = Controller::new(
                esim_bench::controller::controller_params(&model, 1.0e-3)?,
                0.0,
            );
            let omega0 = rpm_to_omega(1200.0);
            let q0 = 0.3 * ctrl.full_load_fuel(omega0);
            let (b, _) = bench_at_level(&model, omega0, q0, true, duration_s, crank_angle)?;
            let profile = if family == EngineFamily::DdcS60 {
                DutyProfile {
                    base_torque_n_m: 120.0,
                    step_torque_n_m: 1650.0,
                    step_rpm: 1800.0,
                    ramp_hi_rpm: 2100.0,
                    ramp_lo_rpm: 1200.0,
                    pedal_rpm: 1500.0,
                    idle_rpm: 650.0,
                }
            } else {
                DutyProfile {
                    base_torque_n_m: 40.0,
                    step_torque_n_m: 453.0,
                    step_rpm: 1800.0,
                    ramp_hi_rpm: 2200.0,
                    ramp_lo_rpm: 1000.0,
                    pedal_rpm: 1500.0,
                    idle_rpm: 800.0,
                }
            };
            Ok((SoakBench::Standard(Box::new(b)), profile))
        }
    }
}

fn run(variant: &str, crank_angle: bool, hours: f64) -> Result<bool, BenchError> {
    let periods = (hours * 3600.0 / PERIOD_S).ceil() as u64;
    let duration_s = periods as f64 * PERIOD_S;
    let (mut bench, profile) = build_bench(variant, duration_s, crank_angle)?;
    let sched = move |t: f64| profile.setpoints(t);
    println!(
        "period,t_tick_s,t_sum_s,wall_s,m_mass,m_burned,m_energy,m_cumulative,m_shaft,m_crank,m_thermal,ca_crank_energy,cum_mass_kg,scale_mass_kg,cum_burned_kg,scale_burned_kg,cum_energy_j,scale_energy_j,omega_rad_per_s,omega_tc_rad_per_s,p_im_pa,t_coolant_k,t_oil_k,t_metal_k,violation"
    );
    let wall = Instant::now();
    let mut t_sum = 0.0;
    for p in 0..periods {
        let s = bench.run(&sched, PERIOD_S)?;
        t_sum += PERIOD_S;
        let m = s.margins;
        let last = s.samples.last();
        let f = |g: fn(&esim_bench::bench::Sample) -> f64| last.map_or(f64::NAN, g);
        println!(
            "{p},{:.6},{t_sum:.6},{:.1},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3e},{:.3},{:.1},{:.0},{:.3},{:.3},{:.3},{}",
            bench.t_s(),
            wall.elapsed().as_secs_f64(),
            m.mass,
            m.burned_mass,
            m.energy,
            m.cumulative,
            m.shaft_energy,
            m.crank_energy,
            m.thermal_energy,
            s.ca_crank_energy.unwrap_or(f64::NAN),
            s.cumulative[0].0,
            s.cumulative[0].1,
            s.cumulative[1].0,
            s.cumulative[1].1,
            s.cumulative[2].0,
            s.cumulative[2].1,
            f(|x| x.omega),
            f(|x| x.omega_tc),
            f(|x| x.p_im),
            f(|x| x.t_coolant),
            f(|x| x.t_oil),
            f(|x| x.t_metal),
            s.violation
                .as_ref()
                .map_or(String::new(), |v| format!("{v:?}").replace(',', ";")),
        );
        if s.violation.is_some() || s.ticks < (PERIOD_S / 1.0e-3).round() as u64 {
            return Ok(false);
        }
    }
    Ok(true)
}

fn main() -> ExitCode {
    let mut variant = DEERE.to_string();
    let mut pos = Vec::new();
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        if arg == "--variant" {
            let Some(v) = it.next() else {
                eprintln!("usage: esim-soak [--variant <id>] [mv|ca] <hours>");
                return ExitCode::from(2);
            };
            variant = v;
        } else {
            pos.push(arg);
        }
    }
    let (ca, hours) = match pos.as_slice() {
        [l, h] if (l == "mv" || l == "ca") && h.parse::<f64>().is_ok_and(|x| x > 0.0) => {
            (l == "ca", h.parse::<f64>().unwrap_or(1.0))
        }
        _ => {
            eprintln!("usage: esim-soak [--variant <id>] [mv|ca] <hours>");
            return ExitCode::from(2);
        }
    };
    match run(&variant, ca, hours) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("esim-soak: {e}");
            ExitCode::FAILURE
        }
    }
}
