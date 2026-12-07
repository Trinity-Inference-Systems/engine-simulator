//! The test bench: the engine (crank free) on a dynamometer, the minimal controller in
//! the loop, and a schedule of setpoints, run tick by tick with every invariant of the
//! kernel monitored (plant assembly design, section 8).
//!
//! Per tick `k` at `t_k`: the schedule gives the dynamometer setpoint and the operator
//! demand; the dynamometer torque is evaluated at the crank speed of `t_k` and held over
//! the tick, its controller integral advanced after the tick (a digital speed controller
//! at the tick rate); the accessories and the cooling air follow the speed of `t_k`; the
//! fuel command is `u_{k-1}`; the kernel takes the tick and checks the invariants; then the
//! controller reads the samples of `t_k` (crank speed, boost at the `map` location, intake
//! temperature at the `imt` location) and computes `u_k`.
//!
//! At the crank-angle level ([`Bench::new_crank_angle`]) the crank-angle engine carries
//! the cylinders and the crankshaft: before each plant step it integrates the tick with
//! the manifold states of `t_k` held and hands the tick's flows to the kernel as held
//! streams ([`esim_engine::CylinderTick`]); the kernel's crank is speed-imposed at the
//! tick's mean speed, and the crank speed and angle of `t_k` are the crank-angle
//! engine's.

use esim_cycle::{CaEngine, CrankMode as CaMode, SteadyCycle, TickInputs};
use esim_engine::{
    CrankMode, CylinderTick, EngineError, InitialState, IntegrationSettings, Margins, Simulation,
    SteadyGuess, ViolationKind,
};
use esim_plant::{Load, LoadInputs, ThermalNetworkParams};
use esim_thermo::WorkingGas;

use esim_ecu::control::{Controller, ControllerParams, Demand, Limit};

use crate::controller::controller_params;
use crate::error::BenchError;
use crate::model::{Conditions, EngineModel, gas_point, hold_ambient, hold_speed_inputs};
use crate::point::Point;

/// Dynamometer or driven-machine load mode and setpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DynoMode {
    /// Speed controlled at this speed (rad/s).
    Speed(f64),
    /// Torque controlled at this absorbed torque (N m).
    Torque(f64),
    /// Rigid-driveline vehicle road load at this road grade (rad, positive uphill).
    Vehicle {
        /// Vehicle mass, drag, tire and driveline parameters.
        load: esim_plant::VehicleLoad,
        /// Road grade (rad).
        grade_rad: f64,
    },
    /// Constant electrical power load (generator set) at this electrical power (W).
    Genset {
        /// Generator electrical efficiency in `(0, 1]`.
        eta_gen: f64,
        /// Generator rotor inertia referred to the crank (kg m^2).
        j_kg_m2: f64,
        /// Electrical power demand (W).
        power_w: f64,
    },
}

/// The setpoints at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setpoints {
    /// Dynamometer.
    pub dyno: DynoMode,
    /// Operator demand to the controller.
    pub demand: Demand,
}

/// A schedule: setpoints as a function of time (s).
pub type Schedule<'a> = &'a dyn Fn(f64) -> Setpoints;

/// Dynamometer parameters (E11).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynoParams {
    /// Proportional gain (N m s/rad).
    pub kp: f64,
    /// Integral gain (N m/rad).
    pub ki: f64,
    /// Anti-windup time constant (s).
    pub tau_aw_s: f64,
    /// Torque limit, four-quadrant (N m).
    pub tq_max: f64,
    /// Inertia (kg m^2).
    pub j: f64,
}

/// Bench configuration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BenchConfig {
    /// Ambient and fuel conditions.
    pub conditions: Conditions,
    /// Fan driven by the crank.
    pub fan_on_crank: bool,
    /// Dynamometer.
    pub dyno: DynoParams,
    /// Record a sample every this many ticks.
    pub sample_every: u64,
}

impl BenchConfig {
    /// The configuration of `model`: test conditions, installed fan on the crank, the
    /// dynamometer of the `dyno` group, a sample every 10 ms.
    ///
    /// # Errors
    ///
    /// [`BenchError::Description`] for a missing parameter.
    pub fn from_model(model: &EngineModel) -> Result<Self, BenchError> {
        Ok(Self {
            conditions: model.conditions()?,
            fan_on_crank: true,
            dyno: DynoParams {
                kp: model.s("dyno", "kp_n_m_s_per_rad")?,
                ki: model.s("dyno", "ki_n_m_per_rad")?,
                tau_aw_s: model.s("dyno", "tau_aw_s")?,
                tq_max: model.s("dyno", "tq_max_n_m")?,
                j: model.s("dyno", "j_kg_m2")?,
            },
            sample_every: 10,
        })
    }
}

/// One recorded sample at a tick boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Time (s).
    pub t_s: f64,
    /// Crank speed (rad/s).
    pub omega: f64,
    /// Brake torque (N m).
    pub torque_brake: f64,
    /// Dynamometer torque (N m).
    pub torque_load: f64,
    /// Fuel per cylinder and cycle used over the tick (kg).
    pub q_fuel: f64,
    /// Intake manifold pressure (Pa).
    pub p_im: f64,
    /// Exhaust manifold pressure (Pa).
    pub p_em: f64,
    /// Turbocharger speed (rad/s).
    pub omega_tc: f64,
    /// Turbine outlet temperature (K).
    pub t_to: f64,
    /// Fuel-air equivalence ratio φ.
    pub phi: f64,
    /// Coolant, oil and metal temperatures (K).
    pub t_coolant: f64,
    /// Oil temperature (K).
    pub t_oil: f64,
    /// Metal temperature (K).
    pub t_metal: f64,
    /// The limit that set the command computed at this tick.
    pub limit: Limit,
}

/// The outcome of a run.
#[derive(Clone, Debug)]
pub struct RunSummary {
    /// Ticks completed.
    pub ticks: u64,
    /// The worst residual-to-bound ratio of every balance check.
    pub margins: Margins,
    /// The cumulative mass, burned-mass and energy residuals (compensated totals) and
    /// their accumulated scales.
    pub cumulative: [(f64, f64); 3],
    /// The violation that stopped the run, if one did: its kind, component and quantity.
    pub violation: Option<(ViolationKind, Option<String>, Option<String>)>,
    /// At the crank-angle level: the worst kinetic-energy residual of the crankshaft per
    /// tick relative to its crank work, `|Δ(½ J ω²) − (W_crank − W_f − W_acc − W_load)| /
    /// |W_crank|`.
    pub ca_crank_energy: Option<f64>,
    /// Recorded samples.
    pub samples: Vec<Sample>,
}

/// The truth at `t_k` after the plant step of tick `k`, for a controller in the loop.
pub struct TickTruth<'a> {
    /// The simulation after the step.
    pub sim: &'a Simulation,
    /// Tick index `k`.
    pub k: u64,
    /// Crank speed at `t_k` (rad/s).
    pub omega: f64,
    /// Crank phase at `t_k` (rad).
    pub phase: f64,
    /// Thermal temperatures at `t_k`.
    pub thermal: Option<esim_plant::ThermalState>,
    /// Signals at `t_k`.
    pub signals: &'a [f64],
    /// Dynamometer torque held over the tick (N m).
    pub torque_load: f64,
}

/// A controller in the bench loop: called after the plant step of each tick with the truth
/// at `t_k` and the schedule's setpoints; returns `u_k` and the limit that set it.
pub trait ControlHook {
    /// The command `u_k` (kg per cylinder and cycle) and its limit.
    ///
    /// # Errors
    ///
    /// [`BenchError`] to stop the run.
    fn command(
        &mut self,
        truth: &TickTruth<'_>,
        sp: &Setpoints,
    ) -> Result<(f64, Limit), BenchError>;

    /// Writes into the plant before the step of tick `k` (plant fault injection: area,
    /// efficiency, fouling, injector, thermal and oil hooks); the default writes nothing.
    ///
    /// # Errors
    ///
    /// [`BenchError`] to stop the run.
    fn before_step(&mut self, _k: u64, _sim: &mut Simulation) -> Result<(), BenchError> {
        Ok(())
    }

    /// Writes into the plant after the bench has held the speed-dependent inputs of tick
    /// `k` (accessory power, cooling air), before the step: an engine's own held inputs
    /// (actuator commands, coolant-cooled coolers, an oil pump's drive power); the default
    /// writes nothing.
    ///
    /// # Errors
    ///
    /// [`BenchError`] to stop the run.
    fn after_inputs(&mut self, _k: u64, _sim: &mut Simulation) -> Result<(), BenchError> {
        Ok(())
    }

    /// Writes into the crank-angle engine before the step of tick `k` (per-cylinder
    /// faults); the default writes nothing.
    ///
    /// # Errors
    ///
    /// [`BenchError`] to stop the run.
    fn before_step_ca(&mut self, _k: u64, _engine: &mut CaEngine) -> Result<(), BenchError> {
        Ok(())
    }
}

/// The M3 controller with ideal measurement (`TruthInputs`, sensors design Section 5.7):
/// crank speed, boost at the `map` location and intake temperature at the `imt` location
/// straight from the truth.
pub struct IdealMeasurement {
    /// The control law.
    pub ctrl: Controller,
    p_im: usize,
    t_im: usize,
}

impl ControlHook for IdealMeasurement {
    fn command(&mut self, t: &TickTruth<'_>, sp: &Setpoints) -> Result<(f64, Limit), BenchError> {
        let q = self.ctrl.update(
            t.omega,
            t.signals[self.p_im],
            t.signals[self.t_im],
            sp.demand,
        );
        Ok((q, self.ctrl.limit))
    }
}

/// The engine on the test bench.
pub struct Bench {
    sim: Simulation,
    ctrl: Controller,
    thermal: ThermalNetworkParams,
    cfg: BenchConfig,
    dt: f64,
    xi: f64,
    u_prev: f64,
    idx: SignalIdx,
    crank_off: Option<usize>,
    phase_off: Option<usize>,
    tc_off: usize,
    ca: Option<CaRun>,
}

/// Air-path substeps per tick at the crank-angle level.
const CA_AIR_SUBSTEPS: usize = 8;

/// The crank-angle engine of a crank-angle bench and what it reads from the plant.
struct CaRun {
    engine: CaEngine,
    /// Signals `im.p_pa`, `im.t_k`, `im.f`, `em.p_pa`, `em.t_k`, `em.f`.
    sig: [usize; 6],
    gas: WorkingGas,
    p_amb: f64,
    worst_ke: f64,
}

#[derive(Clone, Copy)]
struct SignalIdx {
    tq_brake: usize,
    p_im: usize,
    t_imt: usize,
    p_em: usize,
    t_to: usize,
    phi: usize,
}

impl Bench {
    /// The engine of `model` on the bench, started at the steady state `start` (from
    /// [`crate::solve_point`] in speed mode at crank speed `omega` (rad/s) with fuel
    /// `q_fuel` (kg) and brake torque `torque` (N m)), sized for `run_ticks` ticks. The
    /// dynamometer integral starts where it holds that torque at that speed, the governor
    /// integral where it holds that fuel.
    ///
    /// # Errors
    ///
    /// [`BenchError`] for a rejected description or initial state.
    pub fn new(
        model: &EngineModel,
        cfg: BenchConfig,
        start: &SteadyGuess,
        omega: f64,
        q_fuel: f64,
        torque: f64,
        run_ticks: u64,
    ) -> Result<Self, BenchError> {
        let dt = model
            .plant(CrankMode::Free, &cfg.conditions)?
            .settings
            .tick_s;
        let p = controller_params(model, dt)?;
        Self::new_with_controller(model, cfg, start, omega, q_fuel, torque, run_ticks, p, None)
    }

    /// [`Self::new`] with the governor's parameters `p` (an engine whose controller is not
    /// built from engine 1's `controller` leaves) and the actuators starting at `actuators`
    /// (`None`: at their clamped initial commands).
    ///
    /// # Errors
    ///
    /// [`BenchError`] for a rejected description or initial state.
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_controller(
        model: &EngineModel,
        cfg: BenchConfig,
        start: &SteadyGuess,
        omega: f64,
        q_fuel: f64,
        torque: f64,
        run_ticks: u64,
        p: ControllerParams,
        actuators: Option<&[f64]>,
    ) -> Result<Self, BenchError> {
        let mut plant = model.plant(CrankMode::Free, &cfg.conditions)?;
        // Sparse truth log: one row per second; the bench records its own samples.
        let ticks_per_s = (1.0 / plant.settings.tick_s).round() as u64;
        plant.settings = IntegrationSettings {
            truth_every_ticks: ticks_per_s,
            measured_every_ticks: ticks_per_s,
            ..plant.settings
        };
        let dt = plant.settings.tick_s;
        let thermal = plant
            .thermal_params
            .ok_or_else(|| BenchError::Derivation("the bench needs a thermal network".into()))?;
        let idx = |name: &str| {
            plant
                .air
                .signal_index(name)
                .ok_or_else(|| BenchError::Derivation(format!("no signal {name}")))
        };
        let loc = |id: &str| -> Result<usize, BenchError> {
            let l = plant
                .sensor_locations
                .iter()
                .find(|l| l.id == id)
                .ok_or_else(|| BenchError::Derivation(format!("no sensor location {id}")))?;
            idx(&l.signal)
        };
        let sidx = SignalIdx {
            tq_brake: idx("crank.tq_brake_n_m")?,
            p_im: loc("map")?,
            t_imt: loc("imt")?,
            p_em: idx("em.p_pa")?,
            t_to: idx("to.t_k")?,
            phi: idx("cyl.phi")?,
        };
        let lay = plant.air.layout();
        let crank_off = Some(
            lay.crank_off
                .ok_or_else(|| BenchError::Derivation("crank is not free".into()))?,
        );
        let tc_off = lay.shaft_omega(0);
        let phase_off = lay.phase_off;
        hold_ambient(&mut plant.air, &model.gas, &cfg.conditions);
        let initial = InitialState {
            volumes: start
                .volumes
                .clone()
                .ok_or_else(|| BenchError::Derivation("start without volumes".into()))?,
            comp_flows: start.comp_flows.clone().unwrap_or_default(),
            shaft_omegas: start.shaft_omegas.clone().unwrap_or_default(),
            crank_omega: Some(omega),
            crank_phase: Some(0.0),
            actuators: actuators.map(<[f64]>::to_vec),
            thermal: start.thermal,
        };
        let mut sim = Simulation::new(plant, &initial, run_ticks)?;
        if let Some(a) = actuators {
            sim.held_mut().commands.copy_from_slice(a);
        }
        if !(cfg.dyno.tq_max.is_finite()
            && cfg.dyno.tq_max > 0.0
            && cfg.dyno.ki.is_finite()
            && cfg.dyno.ki > 0.0)
        {
            return Err(BenchError::Derivation(
                "dyno tq_max and ki must be positive".into(),
            ));
        }
        // The dynamometer integral that holds `torque` at zero speed error.
        let u = cfg.dyno.tq_max * (torque / cfg.dyno.tq_max).clamp(-0.999, 0.999).atanh();
        Ok(Self {
            sim,
            ctrl: Controller::new(p, q_fuel),
            thermal,
            cfg,
            dt,
            xi: u / cfg.dyno.ki,
            u_prev: q_fuel,
            idx: sidx,
            crank_off,
            phase_off,
            tc_off,
            ca: None,
        })
    }

    /// The engine of `model` at the crank-angle level on the bench, started at the steady
    /// state `start` of the mean-value point `point` (speed-imposed solve): the kernel's
    /// crank is speed-imposed, the crank-angle engine starts from its periodic cycle at the
    /// state of `point` with every cylinder at its own phase, cylinder 1 at firing top
    /// dead centre. `start_cycle` is that cycle when already known.
    ///
    /// # Errors
    ///
    /// [`BenchError`] for a rejected description, initial state or crank-angle start.
    pub fn new_crank_angle(
        model: &EngineModel,
        cfg: BenchConfig,
        start: &SteadyGuess,
        point: &Point,
        start_cycle: Option<&SteadyCycle>,
        run_ticks: u64,
    ) -> Result<Self, BenchError> {
        let dt = model
            .plant(CrankMode::Speed, &cfg.conditions)?
            .settings
            .tick_s;
        let ctrl_p = controller_params(model, dt)?;
        Self::new_crank_angle_with_controller(
            model,
            cfg,
            start,
            point,
            start_cycle,
            run_ticks,
            ctrl_p,
            None,
        )
    }

    /// Crank-angle bench with a supplied governor `ctrl_p` and optional initial actuator
    /// positions `actuators` (for engine 3's VGT and EGR actuators).
    ///
    /// # Errors
    ///
    /// [`BenchError`] for an invalid plant, crank-angle bank or starting cycle.
    #[allow(clippy::too_many_arguments)]
    pub fn new_crank_angle_with_controller(
        model: &EngineModel,
        cfg: BenchConfig,
        start: &SteadyGuess,
        point: &Point,
        start_cycle: Option<&SteadyCycle>,
        run_ticks: u64,
        ctrl_p: ControllerParams,
        actuators: Option<&[f64]>,
    ) -> Result<Self, BenchError> {
        let omega = point.spec.omega_rad_per_s;
        let q_fuel = point.spec.q_fuel_kg;
        let mut plant = model.plant(CrankMode::Speed, &cfg.conditions)?;
        let ticks_per_s = (1.0 / plant.settings.tick_s).round() as u64;
        // The manifolds and the turbocharger shaft see the cylinders' flows change from
        // tick to tick at the firing frequency: the air path takes more substeps per tick
        // (crank-angle design, Section 7).
        plant.settings = IntegrationSettings {
            truth_every_ticks: ticks_per_s,
            measured_every_ticks: ticks_per_s,
            substeps: plant.settings.substeps.max(CA_AIR_SUBSTEPS),
            ..plant.settings
        };
        let dt = plant.settings.tick_s;
        let thermal = plant
            .thermal_params
            .ok_or_else(|| BenchError::Derivation("the bench needs a thermal network".into()))?;
        let idx = |name: &str| {
            plant
                .air
                .signal_index(name)
                .ok_or_else(|| BenchError::Derivation(format!("no signal {name}")))
        };
        let loc = |id: &str| -> Result<usize, BenchError> {
            let l = plant
                .sensor_locations
                .iter()
                .find(|l| l.id == id)
                .ok_or_else(|| BenchError::Derivation(format!("no sensor location {id}")))?;
            idx(&l.signal)
        };
        let sidx = SignalIdx {
            tq_brake: idx("crank.tq_brake_n_m")?,
            p_im: loc("map")?,
            t_imt: loc("imt")?,
            p_em: idx("em.p_pa")?,
            t_to: idx("to.t_k")?,
            phi: idx("cyl.phi")?,
        };
        let sig = [
            idx("im.p_pa")?,
            idx("im.t_k")?,
            idx("im.f")?,
            idx("em.p_pa")?,
            idx("em.t_k")?,
            idx("em.f")?,
        ];
        let lay = plant.air.layout();
        let tc_off = lay.shaft_omega(0);
        let phase_off = lay.phase_off;
        hold_ambient(&mut plant.air, &model.gas, &cfg.conditions);
        let initial = InitialState {
            volumes: start
                .volumes
                .clone()
                .ok_or_else(|| BenchError::Derivation("start without volumes".into()))?,
            comp_flows: start.comp_flows.clone().unwrap_or_default(),
            shaft_omegas: start.shaft_omegas.clone().unwrap_or_default(),
            crank_omega: None,
            crank_phase: Some(0.0),
            actuators: actuators.map(<[f64]>::to_vec),
            thermal: start.thermal,
        };
        let mut sim = Simulation::new(plant, &initial, run_ticks)?;
        sim.held_mut().omega_e_rad_per_s = omega;
        if let Some(a) = actuators {
            sim.held_mut().commands.copy_from_slice(a);
        }
        // The manifold signals of t_0, which the first crank-angle tick reads.
        let y0 = sim.state().0.to_vec();
        sim.air_mut().evaluate_boundary(&y0)?;
        let p = crate::ca::engine_params(model)?;
        let env = crate::ca::env_at(model, point)?;
        let cycle = match start_cycle {
            Some(c) => c.clone(),
            None => crate::ca::ca_point(model, &esim_cycle::Bank::new(p.bank)?, point, None)?.cycle,
        };
        let x = TickInputs {
            im: env.im,
            em: env.em,
            cc: env.cc,
            q_fuel_kg: q_fuel,
            t_metal_k: point.t_metal_k,
            t_oil_k: point.t_oil_k,
            t_fuel_k: cfg.conditions.t_fuel_k,
            dtheta_soi_deg: 0.0,
            load_torque_n_m: 0.0,
            j_load_kg_m2: 0.0,
            p_acc_w: 0.0,
            friction_wear: esim_plant::FrictionWear::default(),
            a_c_wear: 0.0,
        };
        let engine = CaEngine::new(&p, CaMode::Free, 0.0, omega, &x, Some(&cycle))?;
        if !(cfg.dyno.tq_max.is_finite()
            && cfg.dyno.tq_max > 0.0
            && cfg.dyno.ki.is_finite()
            && cfg.dyno.ki > 0.0)
        {
            return Err(BenchError::Derivation(
                "dyno tq_max and ki must be positive".into(),
            ));
        }
        let torque = point.torque_n_m;
        let u = cfg.dyno.tq_max * (torque / cfg.dyno.tq_max).clamp(-0.999, 0.999).atanh();
        let p_amb = cfg.conditions.p_amb_pa;
        Ok(Self {
            sim,
            ctrl: Controller::new(ctrl_p, q_fuel),
            thermal,
            xi: u / cfg.dyno.ki,
            cfg,
            dt,
            u_prev: q_fuel,
            idx: sidx,
            crank_off: None,
            phase_off,
            tc_off,
            ca: Some(CaRun {
                engine,
                sig,
                gas: model.gas,
                p_amb,
                worst_ke: 0.0,
            }),
        })
    }

    /// Sets how often (in ticks) samples are appended to [`RunSummary::samples`].
    pub fn set_sample_every(&mut self, every: u64) {
        self.cfg.sample_every = every.max(1);
    }

    /// The crank-angle engine, at the crank-angle level.
    #[must_use]
    pub fn ca_engine(&self) -> Option<&CaEngine> {
        self.ca.as_ref().map(|c| &c.engine)
    }

    /// The simulation.
    #[must_use]
    pub fn sim(&self) -> &Simulation {
        &self.sim
    }

    /// The simulation, mutably (to set a thermal state or overrides before a run).
    pub fn sim_mut(&mut self) -> &mut Simulation {
        &mut self.sim
    }

    /// The controller.
    #[must_use]
    pub fn controller(&self) -> &Controller {
        &self.ctrl
    }

    /// The M3 controller on ideal measurements as a [`ControlHook`], in the bench's current
    /// controller state, for a hook that wraps it (the degradation coupling of M8).
    #[must_use]
    pub fn ideal_measurement(&self) -> IdealMeasurement {
        IdealMeasurement {
            ctrl: self.ctrl.clone(),
            p_im: self.idx.p_im,
            t_im: self.idx.t_imt,
        }
    }

    /// Runs `duration_s` (s) of `schedule` from the current tick with the M3 controller on
    /// ideal measurements. A violation stops the run and is returned in the summary with
    /// the samples up to it.
    ///
    /// # Errors
    ///
    /// [`BenchError::Engine`] for a kernel error other than an invariant violation.
    pub fn run(
        &mut self,
        schedule: Schedule<'_>,
        duration_s: f64,
    ) -> Result<RunSummary, BenchError> {
        let mut hook = IdealMeasurement {
            ctrl: self.ctrl.clone(),
            p_im: self.idx.p_im,
            t_im: self.idx.t_imt,
        };
        let r = self.run_with(schedule, duration_s, &mut hook);
        self.ctrl = hook.ctrl;
        r
    }

    /// The bench's sensor-location signal indices `(map, imt)`.
    #[must_use]
    pub fn location_signals(&self) -> (usize, usize) {
        (self.idx.p_im, self.idx.t_imt)
    }

    /// Runs `duration_s` (s) of `schedule` from the current tick with `hook` computing the
    /// command after each plant step (the sensors, controller and datalink of a composed
    /// run). A violation stops the run and is returned in the summary.
    ///
    /// # Errors
    ///
    /// [`BenchError::Engine`] for a kernel error other than an invariant violation, or the
    /// hook's error.
    pub fn run_with(
        &mut self,
        schedule: Schedule<'_>,
        duration_s: f64,
        hook: &mut dyn ControlHook,
    ) -> Result<RunSummary, BenchError> {
        let n = (duration_s / self.dt).round() as u64;
        let mut samples = Vec::with_capacity((n / self.cfg.sample_every.max(1) + 1) as usize);
        let mut violation = None;
        let mut done = 0;
        for _ in 0..n {
            let t = self.sim.t_s();
            let sp = schedule(t);
            let k = self.sim.tick();
            hook.before_step(k, &mut self.sim)?;
            let omega = match (&self.ca, self.crank_off) {
                (Some(c), _) => c.engine.omega(),
                (None, Some(off)) => self.sim.state().0[off],
                (None, None) => self.sim.air().held().omega_e_rad_per_s,
            };
            let rho = self.sim.air().held().rho_amb_kg_per_m3;
            let d = self.cfg.dyno;
            let (load, inputs) = match sp.dyno {
                DynoMode::Speed(w) => (
                    Load::DynoSpeed {
                        k_p: d.kp,
                        k_i: d.ki,
                        tau_aw_s: d.tau_aw_s,
                        tq_max_n_m: d.tq_max,
                        absorbing: false,
                        j_kg_m2: d.j,
                    },
                    LoadInputs {
                        omega_set: w,
                        tq_cmd_n_m: 0.0,
                        p_el_w: 0.0,
                        grade_rad: 0.0,
                    },
                ),
                DynoMode::Torque(tq) => (
                    Load::DynoTorque { j_kg_m2: d.j },
                    LoadInputs {
                        omega_set: omega,
                        tq_cmd_n_m: tq,
                        p_el_w: 0.0,
                        grade_rad: 0.0,
                    },
                ),
                DynoMode::Vehicle { load, grade_rad } => (
                    Load::Vehicle(load),
                    LoadInputs {
                        omega_set: omega,
                        tq_cmd_n_m: 0.0,
                        p_el_w: 0.0,
                        grade_rad,
                    },
                ),
                DynoMode::Genset {
                    eta_gen,
                    j_kg_m2,
                    power_w,
                } => (
                    Load::ConstantPower { eta_gen, j_kg_m2 },
                    LoadInputs {
                        omega_set: omega,
                        tq_cmd_n_m: 0.0,
                        p_el_w: power_w,
                        grade_rad: 0.0,
                    },
                ),
            };
            let (tq_load, dxi) = load.torque(omega, self.xi, &inputs, rho);
            let q_delivered = {
                let held = self.sim.held_mut();
                held.load = load;
                held.load_inputs = inputs;
                held.load_torque_n_m = tq_load;
                // The injector hooks turn the command into the delivered fuel (cylinder
                // design: `k_inj q_cmd + Δq_inj` without the injection lag).
                let w = held.cylinder_wear;
                held.q_fuel_kg = (w.k_inj * self.u_prev + w.dq_inj_kg).max(0.0);
                held.q_fuel_kg
            };
            hold_speed_inputs(
                self.sim.air_mut(),
                &self.thermal,
                omega,
                self.cfg.fan_on_crank,
            );
            hook.after_inputs(k, &mut self.sim)?;
            let phase = match &self.ca {
                Some(c) => c.engine.theta(),
                None => self.phase_off.map_or(0.0, |i| self.sim.state().0[i]),
            };
            if let Some(ca) = self.ca.as_mut() {
                hook.before_step_ca(k, &mut ca.engine)?;
                // Refresh manifold signals from the converged air-path state at t_k and
                // read live thermal temperatures (not 1-tick-stale held thermal state).
                let y_cur = self.sim.state().0.to_vec();
                let th_live = self.sim.thermal_state();
                if let Some(st) = th_live {
                    self.sim.air_mut().hold_thermal(&st);
                }
                self.sim.air_mut().evaluate_boundary(&y_cur)?;
                let s = self.sim.air().signals();
                let held = self.sim.air().held();
                let t_metal_k = th_live.map_or(held.t_metal_k, |st| st.t_metal_k);
                let t_oil_k = th_live.map_or(held.t_oil_k, |st| st.t_oil_k);
                let x = TickInputs {
                    im: gas_point(
                        &ca.gas,
                        s[ca.sig[0]],
                        s[ca.sig[1]],
                        s[ca.sig[2]].clamp(0.0, 1.0),
                    ),
                    em: gas_point(
                        &ca.gas,
                        s[ca.sig[3]],
                        s[ca.sig[4]],
                        s[ca.sig[5]].clamp(0.0, 1.0),
                    ),
                    cc: gas_point(&ca.gas, ca.p_amb, t_oil_k, 0.0),
                    q_fuel_kg: held.q_fuel_kg,
                    t_metal_k,
                    t_oil_k,
                    t_fuel_k: held.t_fuel_k,
                    dtheta_soi_deg: held.dtheta_soi_deg,
                    load_torque_n_m: tq_load,
                    j_load_kg_m2: load.inertia_kg_m2(),
                    p_acc_w: held.p_acc_w,
                    friction_wear: held.friction_wear,
                    a_c_wear: held.cylinder_wear.a_c_wear,
                };
                let t = ca.engine.step(self.dt, &x)?;
                let ke = (t.ke_end_j - t.ke_start_j)
                    - (t.w_crank_j - t.w_fric_j - t.w_acc_j - t.w_load_j);
                let ke_scale =
                    t.w_crank_j.abs() + t.w_fric_j.abs() + t.w_acc_j.abs() + t.w_load_j.abs();
                if !ke.is_finite() {
                    ca.worst_ke = f64::INFINITY;
                } else if ke_scale > 1.0e-6 {
                    ca.worst_ke = ca.worst_ke.max(ke.abs() / ke_scale);
                }
                let r = 1.0 / self.dt;
                let t_exh = if t.exhaust.m_kg > 0.0 {
                    ca.gas
                        .temperature_from_h(
                            t.exhaust.e_j / t.exhaust.m_kg,
                            (t.exhaust.mb_kg / t.exhaust.m_kg).clamp(0.0, 1.0),
                            x.em.t_k,
                        )
                        .unwrap_or(x.em.t_k)
                } else {
                    x.em.t_k
                };
                let mean_omega = t.theta_advance_rad * r;
                let (imep_g, imep_n) = ca.engine.last_imep_pa();
                let (phi, air_cyl) = ca.engine.last_phi_air();
                let v_s = ca.engine.bank().kinematics().v_s_m3;
                let (tq_ind, tq_brake) = if t.theta_advance_rad.abs() > 1.0e-9 {
                    (
                        t.w_crank_j / t.theta_advance_rad,
                        (t.w_crank_j - t.w_fric_j - t.w_acc_j) / t.theta_advance_rad,
                    )
                } else {
                    (0.0, 0.0)
                };
                let tick = CylinderTick {
                    intake: [t.intake.m_kg * r, t.intake.mb_kg * r, t.intake.e_j * r],
                    exhaust: [t.exhaust.m_kg * r, t.exhaust.mb_kg * r, t.exhaust.e_j * r],
                    out: [
                        (t.blowby.m_kg + t.storage.m_kg) * r,
                        (t.blowby.mb_kg + t.storage.mb_kg) * r,
                        (t.blowby.e_j + t.storage.e_j) * r,
                    ],
                    fuel_kg_per_s: t.fuel_kg * r,
                    fuel_w: t.fuel_e_j * r,
                    piston_w: t.w_piston_j * r,
                    q_wall_w: t.q_wall_j * r,
                    fric_w: t.w_fric_j * r,
                    acc_w: t.w_acc_j * r,
                    load_w: t.w_load_j * r,
                    tq_ind_n_m: tq_ind,
                    tq_brake_n_m: tq_brake,
                    p_max_pa: t.p_max_pa,
                    t_exh_k: t_exh,
                    imep_g_pa: imep_g,
                    pmep_pa: imep_g - imep_n,
                    phi,
                    eta_vol: air_cyl / (x.im.rho_kg_per_m3 * v_s),
                };
                let held = self.sim.held_mut();
                held.cylinder_tick = Some(tick);
                held.omega_e_rad_per_s = mean_omega;
            }
            let omega_tc = self.sim.state().0[self.tc_off];
            let thermal = self.sim.thermal_state();
            match self.sim.step() {
                Ok(()) => {}
                Err(EngineError::Invariant(r)) => {
                    violation = Some((r.kind, r.component.clone(), r.quantity.clone()));
                    break;
                }
                Err(e) => return Err(e.into()),
            }
            done += 1;
            if matches!(sp.dyno, DynoMode::Speed(_)) {
                self.xi += self.dt * dxi;
            } else {
                // A torque-controlled dynamometer tracks the speed: its speed integral
                // restarts bumplessly when the mode switches back.
                let u = d.tq_max * (tq_load / d.tq_max).clamp(-0.999, 0.999).atanh();
                self.xi = u / d.ki;
            }
            let s = self.sim.signals();
            let p_im = s[self.idx.p_im];
            let q_used = q_delivered;
            let (u, limit) = hook.command(
                &TickTruth {
                    sim: &self.sim,
                    k,
                    omega,
                    phase,
                    thermal,
                    signals: s,
                    torque_load: tq_load,
                },
                &sp,
            )?;
            self.u_prev = u;
            if (done - 1) % self.cfg.sample_every.max(1) == 0 {
                let th = thermal;
                samples.push(Sample {
                    t_s: t,
                    omega,
                    torque_brake: s[self.idx.tq_brake],
                    torque_load: tq_load,
                    q_fuel: q_used,
                    p_im,
                    p_em: s[self.idx.p_em],
                    omega_tc,
                    t_to: s[self.idx.t_to],
                    phi: s[self.idx.phi],
                    t_coolant: th.map_or(f64::NAN, |x| x.t_coolant_k),
                    t_oil: th.map_or(f64::NAN, |x| x.t_oil_k),
                    t_metal: th.map_or(f64::NAN, |x| x.t_metal_k),
                    limit,
                });
            }
        }
        let m = self.sim.monitor();
        let scales = m.cumulative_scales();
        let cum = |k: ViolationKind| {
            let (a, b) = m.cumulative(k);
            a + b
        };
        Ok(RunSummary {
            ticks: done,
            margins: m.margins(),
            cumulative: [
                (cum(ViolationKind::CumulativeMass), scales[0]),
                (cum(ViolationKind::CumulativeBurnedMass), scales[1]),
                (cum(ViolationKind::CumulativeEnergy), scales[2]),
            ],
            violation,
            samples,
            ca_crank_energy: self.ca.as_ref().map(|c| c.worst_ke),
        })
    }
}
