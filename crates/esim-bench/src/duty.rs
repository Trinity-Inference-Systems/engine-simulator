//! Representative duty cycles of Engine 1 on the bench: governor load steps, a full-load
//! speed ramp on the speed-controlled dynamometer, pedal steps, and a cold start with
//! warm-up. Each starts from a steady state of the calibrated plant and runs with every
//! invariant of the kernel monitored.

use std::f64::consts::PI;

use esim_engine::CrankMode;

use crate::bench::{Bench, BenchConfig, DynoMode, RunSummary, Setpoints};
use crate::calibrate::rated_guess;
use esim_ecu::control::{Controller, Demand};

use crate::controller::controller_params;
use crate::error::BenchError;
use crate::model::{EngineModel, Overlay};
use crate::point::{PointSpec, solve_continued_or_relaxed, solve_point};

/// Converts engine speed from rpm to rad/s.
#[must_use]
pub fn rpm_to_omega(n: f64) -> f64 {
    n * PI / 30.0
}

/// The duty cycles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cycle {
    /// Isochronous governor at 1800 rpm on the torque-controlled dynamometer: load steps
    /// 0 → 45 % → 90 % → 25 % → 0 of the published 1800 rpm full-load torque (453 N m),
    /// 6 s apart; 90 % stays inside the model's full-load torque (450.6 N m) so the
    /// governor can hold speed.
    LoadSteps,
    /// Pedal at 100 %, speed-controlled dynamometer ramping 2200 → 1000 rpm in 24 s.
    SpeedRamp,
    /// Speed-controlled dynamometer at 1500 rpm, pedal 20 % → 100 % → 20 %.
    PedalSteps,
    /// Cold engine (every thermal node at the 25 degC ambient), started from a steady
    /// 1200 rpm, 30 % fuel point, brought to low idle by the governor for 20 s, then
    /// 300 N m at 1800 rpm under the governor until `duration_s`.
    ColdStart,
}

impl Cycle {
    /// All cycles.
    pub const ALL: [Cycle; 4] = [
        Cycle::LoadSteps,
        Cycle::SpeedRamp,
        Cycle::PedalSteps,
        Cycle::ColdStart,
    ];

    /// The default duration (s).
    #[must_use]
    pub fn duration_s(self) -> f64 {
        match self {
            Cycle::LoadSteps => 30.0,
            Cycle::SpeedRamp => 27.0,
            Cycle::PedalSteps => 14.0,
            Cycle::ColdStart => 600.0,
        }
    }
}

/// The result of one cycle.
#[derive(Clone, Debug)]
pub struct CycleRun {
    /// The cycle.
    pub cycle: Cycle,
    /// Its summary: ticks, invariant margins, violation, samples.
    pub summary: RunSummary,
}

/// A cycle ready to run: the bench at its start state and the schedule.
pub struct PreparedCycle {
    /// The bench at the start state.
    pub bench: Bench,
    /// The schedule.
    pub schedule: Box<dyn Fn(f64) -> Setpoints>,
    /// Start speed (rad/s).
    pub omega0: f64,
    /// Start fuel (kg per cycle).
    pub q0: f64,
}

/// Runs `cycle` for `duration_s` (s) on the calibrated `model`.
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge or a kernel error other than an
/// invariant violation (which the summary carries).
pub fn run_cycle(
    model: &EngineModel,
    cycle: Cycle,
    duration_s: f64,
) -> Result<CycleRun, BenchError> {
    let mut p = prepare_cycle(model, cycle, duration_s)?;
    let summary = p.bench.run(&*p.schedule, duration_s)?;
    Ok(CycleRun { cycle, summary })
}

/// The bench of `cycle` at its steady start, sized for `duration_s` (s), and its schedule.
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge.
pub fn prepare_cycle(
    model: &EngineModel,
    cycle: Cycle,
    duration_s: f64,
) -> Result<PreparedCycle, BenchError> {
    let ctrl = Controller::new(controller_params(model, 1.0e-3)?, 0.0);
    // Published full-load torque at 1800 rpm (rating.full_load_curve) (N m).
    let t_fl_1800 = 453.0;
    let (omega0, q0) = match cycle {
        Cycle::LoadSteps => (
            rpm_to_omega(1800.0),
            0.15 * ctrl.full_load_fuel(rpm_to_omega(1800.0)),
        ),
        Cycle::SpeedRamp => (
            rpm_to_omega(2200.0),
            ctrl.full_load_fuel(rpm_to_omega(2200.0)),
        ),
        Cycle::PedalSteps => (
            rpm_to_omega(1500.0),
            0.2 * ctrl.full_load_fuel(rpm_to_omega(1500.0)),
        ),
        // The plant's steady solve does not converge at low idle and light fuel (open
        // issue), so the cold start begins at 1200 rpm, 30 % fuel, and the governor brings
        // it to low idle.
        Cycle::ColdStart => (
            rpm_to_omega(1200.0),
            0.3 * ctrl.full_load_fuel(rpm_to_omega(1200.0)),
        ),
    };
    let (bench, tq0) = bench_at(model, omega0, q0, cycle == Cycle::ColdStart, duration_s)?;
    let schedule = move |t: f64| -> Setpoints {
        match cycle {
            Cycle::LoadSteps => {
                let frac = match t {
                    t if t < 3.0 => 0.0,
                    t if t < 9.0 => 0.45,
                    t if t < 15.0 => 0.9,
                    t if t < 21.0 => 0.25,
                    _ => 0.0,
                };
                Setpoints {
                    dyno: DynoMode::Torque(tq0 + frac * (t_fl_1800 - tq0)),
                    demand: Demand::Speed(rpm_to_omega(1800.0)),
                }
            }
            Cycle::SpeedRamp => {
                let n = if t < 1.0 {
                    2200.0
                } else {
                    (2200.0 - 50.0 * (t - 1.0)).max(1000.0)
                };
                Setpoints {
                    dyno: DynoMode::Speed(rpm_to_omega(n)),
                    demand: Demand::Pedal(1.0),
                }
            }
            Cycle::PedalSteps => Setpoints {
                dyno: DynoMode::Speed(rpm_to_omega(1500.0)),
                demand: Demand::Pedal(if (1.0..8.0).contains(&t) { 1.0 } else { 0.2 }),
            },
            Cycle::ColdStart => {
                if t < 20.0 {
                    Setpoints {
                        dyno: DynoMode::Torque(tq0),
                        demand: Demand::Speed(rpm_to_omega(800.0)),
                    }
                } else {
                    Setpoints {
                        dyno: DynoMode::Torque(300.0),
                        demand: Demand::Speed(rpm_to_omega(1800.0)),
                    }
                }
            }
        }
    };
    Ok(PreparedCycle {
        bench,
        schedule: Box::new(schedule),
        omega0,
        q0,
    })
}

/// The bench at the steady state of crank speed `omega0` (rad/s) and fuel `q0` (kg per
/// cycle), reached by continuation from rated, the fan on the crank, sized for
/// `duration_s` (s); with `cold`, every thermal node starts at ambient. Returns the bench
/// and the start's brake torque (N m).
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge.
pub fn bench_at(
    model: &EngineModel,
    omega0: f64,
    q0: f64,
    cold: bool,
    duration_s: f64,
) -> Result<(Bench, f64), BenchError> {
    bench_at_level(model, omega0, q0, cold, duration_s, false)
}

/// [`bench_at`] at the mean-value level (`crank_angle` false) or at the crank-angle
/// level ([`Bench::new_crank_angle`], started from the crank-angle cycle at the steady
/// state of the start).
///
/// # Errors
///
/// [`BenchError`] for a start state that does not converge.
pub fn bench_at_level(
    model: &EngineModel,
    omega0: f64,
    q0: f64,
    cold: bool,
    duration_s: f64,
    crank_angle: bool,
) -> Result<(Bench, f64), BenchError> {
    let cfg = BenchConfig::from_model(model)?;
    let cond = cfg.conditions;
    let ctrl = Controller::new(controller_params(model, 1.0e-3)?, 0.0);
    // The start: the steady state at that speed and fuel, the fan on the crank.
    let mut plant = model.plant(CrankMode::Speed, &cond)?;
    let mut ov = Overlay::default();
    ov.set("comp", "s_n", model.s("comp", "s_n")?, "derived", "");
    let mut guess = rated_guess(model, &ov)?;
    // Continuation from the engine's own rated speed: speed first at rated fuel, then start fuel.
    let w_rated = model
        .s("rated", "omega_rad_per_s")
        .unwrap_or_else(|_| rpm_to_omega(2200.0));
    let q_r = ctrl.full_load_fuel(w_rated);
    let q_fl0 = ctrl.full_load_fuel(omega0);
    // Each step walks from the previous one when the direct solve fails: the wastegate
    // closes on the way down in fuel and speed.
    let mut prev: Option<PointSpec> = None;
    for (w, q) in [
        (w_rated, q_r),
        (w_rated, 0.3 * q_r),
        (0.5 * (w_rated + omega0), 0.3 * q_fl0),
        (omega0, 0.3 * q_fl0),
        (omega0, q0),
    ] {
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
    let spec = PointSpec {
        omega_rad_per_s: omega0,
        q_fuel_kg: q0,
        fan_on_crank: cfg.fan_on_crank,
    };
    let (start, mut start_state) = solve_point(&mut plant, &spec, Some(&guess))?;
    if cold {
        start_state.thermal = Some([cond.t_amb_k; 5]);
    }
    let ticks = (duration_s / 1.0e-3).round() as u64 + 1;
    let bench = if crank_angle {
        Bench::new_crank_angle(model, cfg, &start_state, &start, None, ticks)?
    } else {
        Bench::new(
            model,
            cfg,
            &start_state,
            omega0,
            q0,
            start.torque_n_m,
            ticks,
        )?
    };
    Ok((bench, start.torque_n_m))
}
