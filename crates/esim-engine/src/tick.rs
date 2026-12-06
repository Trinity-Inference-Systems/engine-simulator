//! The tick loop (design document section 6.1): the multi-rate integration of the air
//! path and the thermal network on the controller's single clock, the one-tick command
//! delay, the invariant check and the in-memory truth log.
//!
//! One [`Simulation::step`] advances one tick `Δt`: the thermal temperatures of `y_s`
//! are held, a boundary evaluation fills the signals, the air path takes `N_f` substeps
//! with the configured integrator over `y_f`, the ledger is read and feeds one
//! [`esim_solve::Rk4`] step of the thermal network over `y_s`, and the invariants of
//! the tick are checked before the ledger is re-based. Commands are applied one tick
//! late: a controller reads the samples of tick `k` after its step and sets `u_k`,
//! which the plant uses over `[t_{k+1}, t_{k+2})`. After the first tick no step
//! allocates (design document section 12.5, A17).

use esim_plant::{
    AftertreatmentInputs, AftertreatmentOutputs, AftertreatmentParams, AftertreatmentState,
    ThermalInputs, ThermalNetwork, ThermalState, ThermalWear, Y_O2_AIR, dpf_area_factor,
    step_aftertreatment,
};
use esim_solve::{NewtonOptions, OdeSystem, Rk4, Sdirk, SdirkCarry, SdirkMethod, SolveError};

use crate::airpath::{AirPath, PlantHook};
use crate::error::EngineError;
use crate::held::HeldInputs;
use crate::log::{TruthLog, truth_row};
use crate::monitor::{InvariantMonitor, TickContext, ViolationKind, ViolationReport};
use crate::spec::{IntegrationSettings, Integrator, Plant};

/// The air-path integrator (design document section 6.2).
enum AirPathIntegrator {
    /// Three- or two-stage SDIRK with step halving.
    Sdirk(Box<Sdirk>),
    /// Classic RK4, the cross-check.
    Rk4(Rk4),
}

/// The thermal network with its loss ledgers appended as passive states (design document
/// section 3.1): the radiator, surfaces and wall-to-ambient loss integrals that the
/// thermal energy check reads. Dimension 5 + 3.
struct ThermalWrap {
    network: ThermalNetwork,
}

impl OdeSystem for ThermalWrap {
    fn dim(&self) -> usize {
        8
    }

    fn rhs(&mut self, t: f64, y: &[f64], dydt: &mut [f64]) {
        // The five thermal node equations.
        self.network.rhs(t, &y[..5], &mut dydt[..5]);
        // The loss ledgers: the radiator, surface and wall duties of this state.
        let flows = self.network.heat_flows_w(y);
        dydt[5] = flows.q_rad_w;
        dydt[6] = flows.q_surf_w;
        dydt[7] = flows.q_wa_w;
    }
}

/// The initial condition of a run (design document section 3.1).
pub struct InitialState {
    /// Per volume: pressure (Pa), temperature (K) and burned fraction.
    pub volumes: Vec<(f64, f64, f64)>,
    /// Per backward-mode compressor: the flow state `W_c` (kg/s). Empty for a
    /// forward-compressor plant.
    pub comp_flows: Vec<f64>,
    /// Per shaft: the speed `ω` (rad/s).
    pub shaft_omegas: Vec<f64>,
    /// Crank speed `ω_e` (rad/s), in `mode = "free"`.
    pub crank_omega: Option<f64>,
    /// Crank phase `θ` (rad).
    pub crank_phase: Option<f64>,
    /// Actuator positions; `None` initializes each at its clamped initial command.
    pub actuators: Option<Vec<f64>>,
    /// The five thermal temperatures `[T_m, T_c, T_o, T_wax, T_w]` (K); `None` starts
    /// every node at [`esim_thermo::T_REF_K`].
    pub thermal: Option<[f64; 5]>,
}

/// An `InvalidState` error for a wrong-length initial vector.
fn length_error(quantity: &'static str, len: usize) -> EngineError {
    EngineError::InvalidState {
        component: "initial".to_string(),
        quantity,
        value: len as f64,
    }
}

/// Engine-out emissions and dosing rates fed into an attached aftertreatment train.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AftertreatmentDosing {
    /// Engine-out NOx mass flow entering the DOC (kg/s).
    pub mdot_nox_in_kg_per_s: f64,
    /// Engine-out soot mass flow entering the DPF (kg/s).
    pub mdot_soot_in_kg_per_s: f64,
    /// Hydrocarbon dosing mass flow upstream of the DOC (kg/s).
    pub mdot_hc_dose_kg_per_s: f64,
    /// DEF (32.5% aqueous urea) dosing mass flow upstream of the SCR (kg/s).
    pub mdot_urea_kg_per_s: f64,
}

struct AftertreatmentLink {
    params: AftertreatmentParams,
    state: AftertreatmentState,
    dosing: AftertreatmentDosing,
    last_outputs: Option<AftertreatmentOutputs>,
    sig_mdot: usize,
    sig_t_in: usize,
    sig_f_in: usize,
    dpf_hook: Option<PlantHook>,
}

/// A running engine: the plant, the state vectors, the integrators, the invariant
/// monitor and the truth log.
pub struct Simulation {
    air: AirPath,
    thermal: Option<ThermalWrap>,
    aftertreatment: Option<AftertreatmentLink>,
    settings: IntegrationSettings,
    y_f: Vec<f64>,
    y_s: Vec<f64>,
    integrator: AirPathIntegrator,
    thermal_rk4: Option<Rk4>,
    monitor: InvariantMonitor,
    log: TruthLog,
    tick: u64,
    cycle_count: i64,
    // Tick-start snapshots and scratch, sized at build.
    y_f_start: Vec<f64>,
    y_s_start: Vec<f64>,
    signals_start: Vec<f64>,
    held_start: HeldInputs,
    t_guess_start: Vec<f64>,
    t_e_guess_start: f64,
    thermal_start: Option<ThermalNetwork>,
    /// What the air-path integrator carried into the tick, with Jacobian reuse on.
    carry_start: Option<SdirkCarry>,
    row_buf: Vec<f64>,
    ledger_power_buf: Vec<f64>,
}

impl Simulation {
    /// A new simulation of `plant` from `initial`, with the truth log sized for
    /// `run_ticks` ticks (design document section 12.5, A17: the log is preallocated
    /// and never grows).
    ///
    /// The held inputs start at their build defaults (ambient boundaries, zero
    /// commands); the scenario driver writes them through [`Simulation::held_mut`] and
    /// [`Simulation::set_commands`] before each tick.
    ///
    /// # Errors
    ///
    /// [`EngineError::InvalidState`] when an initial vector has the wrong length or an
    /// initial volume state is not physical.
    pub fn new(
        mut plant: Plant,
        initial: &InitialState,
        run_ticks: u64,
    ) -> Result<Self, EngineError> {
        let lay = plant.air.layout();
        let dim = lay.dim;
        if initial.volumes.len() != lay.n_volumes {
            return Err(length_error("volumes", initial.volumes.len()));
        }
        if initial.comp_flows.len() != lay.n_comp_flows {
            return Err(length_error("comp_flows", initial.comp_flows.len()));
        }
        if initial.shaft_omegas.len() != lay.n_shafts {
            return Err(length_error("shaft_omegas", initial.shaft_omegas.len()));
        }
        if let Some(x) = &initial.actuators
            && x.len() != lay.n_actuators
        {
            return Err(length_error("actuators", x.len()));
        }

        // Assemble y_f from the initial condition.
        let mut y_f = vec![0.0; dim];
        let gas = *plant.air.gas();
        for (i, &(p, t, f)) in initial.volumes.iter().enumerate() {
            let state = plant.air.volumes[i].state(&gas, p, t, f).map_err(|_| {
                EngineError::InvalidState {
                    component: plant.air.component_ids[i].clone(),
                    quantity: "state",
                    value: p,
                }
            })?;
            y_f[lay.volume_m(i)] = state.m_kg;
            y_f[lay.volume_mb(i)] = state.m_b_kg;
            y_f[lay.volume_u(i)] = state.u_j;
        }
        for (k, &w) in initial.comp_flows.iter().enumerate() {
            y_f[lay.comp_flow(k)] = w;
        }
        for (j, &w) in initial.shaft_omegas.iter().enumerate() {
            y_f[lay.shaft_omega(j)] = w;
        }
        if let Some(off) = lay.crank_off {
            y_f[off] = initial.crank_omega.unwrap_or(0.0);
        }
        if let Some(off) = lay.phase_off {
            y_f[off] = initial.crank_phase.unwrap_or(0.0);
        }
        // Actuators: the given positions, or the clamped initial commands.
        for a in 0..lay.n_actuators {
            y_f[lay.actuators_off + a] = match &initial.actuators {
                Some(v) => v[a],
                None => {
                    let (lo, hi) = plant.actuator_bounds[a];
                    plant.air.held().commands[a].clamp(lo, hi)
                }
            };
        }
        // The ledger starts at zero.

        // y_s: the thermal states, built with `state_from` so the coolant entry is the
        // coolant energy in the enthalpy state, plus zero loss ledgers.
        let mut y_s = Vec::new();
        let initial_thermal_state = if let Some(net) = plant.thermal.as_ref() {
            let temps = initial.thermal.unwrap_or([esim_thermo::T_REF_K; 5]);
            let st = ThermalState {
                t_metal_k: temps[0],
                t_coolant_k: temps[1],
                t_oil_k: temps[2],
                t_wax_k: temps[3],
                t_exhaust_wall_k: temps[4],
            };
            y_s.extend_from_slice(&net.state_from(&st));
            y_s.extend_from_slice(&[0.0; 3]);
            Some(st)
        } else {
            None
        };

        // Integrators.
        let settings = plant.settings;
        let newton = NewtonOptions {
            tol: settings.newton_tol,
            max_iter: settings.newton_max_iter,
        };
        let integrator = match settings.air_path {
            Integrator::Sdirk3 => {
                AirPathIntegrator::Sdirk(Box::new(Sdirk::new(dim, SdirkMethod::Three, newton)))
            }
            Integrator::Sdirk2 => {
                AirPathIntegrator::Sdirk(Box::new(Sdirk::new(dim, SdirkMethod::Two, newton)))
            }
            Integrator::Rk4 => AirPathIntegrator::Rk4(Rk4::new(dim)),
        };
        let mut integrator = integrator;
        // Jacobian reuse (design document section 6.2), with the buffer that saves what
        // the integrator carries into each tick for a bit-identical replay.
        let carry_start = match &mut integrator {
            AirPathIntegrator::Sdirk(s) if settings.newton_reuse > 0.0 => {
                s.set_jacobian_reuse(Some(settings.newton_reuse));
                Some(s.new_carry())
            }
            _ => None,
        };
        let thermal_rk4 = plant.thermal.as_ref().map(|_| Rk4::new(8));

        // The truth log, sized for the run: ticks 0, n, 2n, ... below `run_ticks`.
        let rows = if settings.truth_every_ticks > 0 {
            usize::try_from(run_ticks.div_ceil(settings.truth_every_ticks)).unwrap_or(usize::MAX)
        } else {
            0
        };
        let slot_defs: Vec<(String, &'static str)> = plant
            .slot_defs
            .iter()
            .map(|s| {
                let rate_unit = match s.unit {
                    "j" | "J" => "W",
                    "kg" => "kg/s",
                    other => other,
                };
                (s.name.clone(), rate_unit)
            })
            .collect();
        let coolant_enthalpy = plant
            .thermal
            .as_ref()
            .is_some_and(ThermalNetwork::coolant_enthalpy_state);
        let log = TruthLog::new(
            &plant.air,
            &slot_defs,
            plant.thermal.is_some(),
            coolant_enthalpy,
            rows,
        );
        let row_buf = Vec::with_capacity(log.n_columns());

        let monitor = InvariantMonitor::new(
            lay.n_ledger,
            lay.n_volumes,
            plant.air.slot_roles.clone(),
            plant.slot_defs.iter().map(|s| s.name.clone()).collect(),
            plant.shaft_checks,
            plant.crank_check,
            plant.thermal_check,
            plant.actuator_bounds,
        );

        let y_s_len = y_s.len();
        let n_signals = plant.air.signal_table().names.len();
        let n_ledger = lay.n_ledger;
        let n_volumes = lay.n_volumes;
        // Seed held thermal temperatures from y_s immediately so pre-tick-0 boundary
        // evaluations (e.g., crank-angle initialization) never see ambient 298.15 K.
        if let Some(st) = initial_thermal_state {
            plant.air.hold_thermal(&st);
        }
        let held_start = plant.air.held().clone();
        Ok(Self {
            air: plant.air,
            thermal: plant.thermal.map(|n| ThermalWrap { network: n }),
            aftertreatment: None,
            settings,
            y_f,
            y_s,
            integrator,
            thermal_rk4,
            monitor,
            log,
            tick: 0,
            cycle_count: 0,
            y_f_start: vec![0.0; dim],
            y_s_start: vec![0.0; y_s_len],
            signals_start: vec![0.0; n_signals],
            held_start,
            t_guess_start: vec![0.0; n_volumes],
            t_e_guess_start: 0.0,
            thermal_start: None,
            carry_start,
            row_buf,
            ledger_power_buf: vec![0.0; n_ledger],
        })
    }

    /// The air path.
    #[must_use]
    pub fn air(&self) -> &AirPath {
        &self.air
    }

    /// The air path, mutably (to write the held inputs).
    pub fn air_mut(&mut self) -> &mut AirPath {
        &mut self.air
    }

    /// The held inputs, mutably.
    pub fn held_mut(&mut self) -> &mut HeldInputs {
        self.air.held_mut()
    }

    /// Writes the thermal network's degradation and fault hooks (coolant pump, thermostat,
    /// radiator, fan) between ticks; a plant without a thermal network ignores them.
    pub fn set_thermal_wear(&mut self, wear: &ThermalWear) {
        if let Some(w) = self.thermal.as_mut() {
            w.network.set_wear(wear);
        }
    }

    /// Attaches a plant-coupled DOC/DPF/SCR aftertreatment model to the simulation. Every
    /// tick reads exhaust flow, temperature and burned fraction from the air path, steps
    /// the thermal/soot/NH3 states, and feeds the live DPF restriction back into the
    /// plant's `dpf` (or `exhaust`) orifice `area_factor` hook.
    ///
    /// # Errors
    ///
    /// [`EngineError::InvalidState`] when the plant has no exhaust flow or temperature
    /// signal to bind.
    pub fn attach_aftertreatment(
        &mut self,
        params: AftertreatmentParams,
        initial: AftertreatmentState,
    ) -> Result<(), EngineError> {
        let find = |names: &[&str], qty: &'static str| -> Result<usize, EngineError> {
            for &n in names {
                if let Some(i) = self.air.signal_index(n) {
                    return Ok(i);
                }
            }
            Err(EngineError::InvalidState {
                component: "aftertreatment".to_string(),
                quantity: qty,
                value: 0.0,
            })
        };
        let sig_mdot = find(&["dpf.mdot_kg_per_s", "exhaust.mdot_kg_per_s"], "mdot_exh")?;
        let sig_t_in = find(&["tt.t_k", "to.t_k", "em.t_k"], "t_exh")?;
        let sig_f_in = find(&["tt.f", "to.f", "em.f"], "f_exh")?;
        let dpf_hook = self
            .air
            .plant_hook("dpf", "area_factor")
            .or_else(|| self.air.plant_hook("exhaust", "area_factor"));
        let state = initial.clamped();
        if let Some(hook) = dpf_hook {
            let af = dpf_area_factor(state.m_soot_kg, state.m_ash_kg, &params.dpf);
            self.air.set_plant_hook(hook, af);
        }
        self.aftertreatment = Some(AftertreatmentLink {
            params,
            state,
            dosing: AftertreatmentDosing::default(),
            last_outputs: None,
            sig_mdot,
            sig_t_in,
            sig_f_in,
            dpf_hook,
        });
        Ok(())
    }

    /// Updates engine-out emissions and dosing rates for the attached aftertreatment model.
    pub fn set_aftertreatment_dosing(&mut self, dosing: AftertreatmentDosing) {
        if let Some(at) = self.aftertreatment.as_mut() {
            at.dosing = dosing;
        }
    }

    /// Current state of the attached aftertreatment model, if any.
    #[must_use]
    pub fn aftertreatment_state(&self) -> Option<&AftertreatmentState> {
        self.aftertreatment.as_ref().map(|a| &a.state)
    }

    /// Mutable access to the attached aftertreatment state (for fault injection).
    pub fn aftertreatment_state_mut(&mut self) -> Option<&mut AftertreatmentState> {
        self.aftertreatment.as_mut().map(|a| &mut a.state)
    }

    /// Re-synchronizes the plant's DPF `area_factor` hook from the current aftertreatment
    /// soot/ash state (call after mutating [`Simulation::aftertreatment_state_mut`]).
    pub fn sync_aftertreatment_hook(&mut self) {
        if let Some(at) = self.aftertreatment.as_ref()
            && let Some(hook) = at.dpf_hook
        {
            let af = dpf_area_factor(at.state.m_soot_kg, at.state.m_ash_kg, &at.params.dpf);
            self.air.set_plant_hook(hook, af);
        }
    }

    /// Last tick's algebraic outputs of the attached aftertreatment model, if any.
    #[must_use]
    pub fn aftertreatment_outputs(&self) -> Option<&AftertreatmentOutputs> {
        self.aftertreatment
            .as_ref()
            .and_then(|a| a.last_outputs.as_ref())
    }

    /// Sets the controller commands `u_k` (design document section 7: commands act one
    /// tick late). A controller that ran on the samples of tick `k` — read through
    /// [`Simulation::signals`] after the step of tick `k`, when [`Simulation::tick`]
    /// is `k + 1` — sets them here, and the plant uses them over `[t_{k+1}, t_{k+2})`.
    ///
    /// # Errors
    ///
    /// [`EngineError::InvalidState`] when `commands` has not one entry per actuator.
    pub fn set_commands(&mut self, commands: &[f64]) -> Result<(), EngineError> {
        let n = self.air.layout().n_actuators;
        if commands.len() != n {
            return Err(EngineError::InvalidState {
                component: "commands".to_string(),
                quantity: "len",
                value: commands.len() as f64,
            });
        }
        self.air.held_mut().commands.copy_from_slice(commands);
        Ok(())
    }

    /// The state vectors `(y_f, y_s)`.
    #[must_use]
    pub fn state(&self) -> (&[f64], &[f64]) {
        (&self.y_f, &self.y_s)
    }

    /// The tick-boundary signals `signals(t_k)` of the last step — the values a sensor
    /// chain samples at the boundary (design document section 7), not an intermediate
    /// integrator stage.
    #[must_use]
    pub fn signals(&self) -> &[f64] {
        &self.signals_start
    }

    /// The integration settings.
    #[must_use]
    pub fn settings(&self) -> &IntegrationSettings {
        &self.settings
    }

    /// The tick index.
    #[must_use]
    pub fn tick(&self) -> u64 {
        self.tick
    }

    /// The time `t_k = k Δt` (s), from the integer tick.
    #[must_use]
    pub fn t_s(&self) -> f64 {
        self.tick as f64 * self.settings.tick_s
    }

    /// The truth log.
    #[must_use]
    pub fn log(&self) -> &TruthLog {
        &self.log
    }

    /// The invariant monitor.
    #[must_use]
    pub fn monitor(&self) -> &InvariantMonitor {
        &self.monitor
    }

    /// The invariant monitor, mutably (to override range bounds).
    pub fn monitor_mut(&mut self) -> &mut InvariantMonitor {
        &mut self.monitor
    }

    /// The thermal temperatures, when a thermal network is present.
    #[must_use]
    pub fn thermal_state(&self) -> Option<ThermalState> {
        self.thermal.as_ref().map(|w| w.network.state_to(&self.y_s))
    }

    /// The whole-cycle count from the crank phase rewrapping (signed: negative counts
    /// reverse revolutions).
    #[must_use]
    pub fn cycle_count(&self) -> i64 {
        self.cycle_count
    }

    /// One tick, design document section 6.1.
    ///
    /// # Errors
    ///
    /// [`EngineError::Invariant`] when an invariant is violated (the run stops with the
    /// report): a balance, range or finiteness check, an integrator failure (kind
    /// `solver` or `non_finite`), or a component that rejects the state at the tick
    /// boundary (kind `range`, naming the component). [`EngineError::LogFull`] when the
    /// run outlasts the ticks its truth log was sized for.
    pub fn step(&mut self) -> Result<(), EngineError> {
        let dt = self.settings.tick_s;
        let n_f = self.settings.substeps;
        let ledger_off = self.air.layout().ledger_off;
        let n_ledger = self.air.layout().n_ledger;

        // Check log capacity before mutating any state so LogFull leaves the simulation intact.
        if self.settings.truth_every_ticks > 0
            && self.tick.is_multiple_of(self.settings.truth_every_ticks)
            && self.log.n_rows() >= self.log.capacity()
        {
            return Err(EngineError::LogFull {
                rows: self.log.capacity(),
            });
        }

        // Snapshot the tick start: states, temperature guesses, thermal network.
        self.y_f_start.copy_from_slice(&self.y_f);
        self.y_s_start.copy_from_slice(&self.y_s);
        let (t_guess, t_e_guess) = self.air.guesses();
        self.t_guess_start.copy_from_slice(t_guess);
        self.t_e_guess_start = t_e_guess;
        self.thermal_start = self.thermal.as_ref().map(|w| w.network);
        if let (Some(c), AirPathIntegrator::Sdirk(s)) =
            (self.carry_start.as_mut(), &self.integrator)
        {
            s.save_carry(c);
        }

        // 5. Hold the thermal temperatures of y_s(t_k) for the tick, before the
        // boundary evaluation, so signals(t_k) come from the function the integrator
        // evaluates over the tick.
        if let Some(w) = self.thermal.as_ref() {
            let st = w.network.state_to(&self.y_s);
            self.air.hold_thermal(&st);
        }
        self.held_start.copy_from(self.air.held())?;

        // 1. Tick-boundary evaluation: cache the temperature guesses and fill the
        // signals at t_k. A component that rejects the state there is out of its
        // physical range.
        let boundary = self.air.evaluate_boundary(&self.y_f);
        self.signals_start.copy_from_slice(self.air.signals());
        if let Err(EngineError::InvalidState {
            component,
            quantity,
            value,
        }) = boundary
        {
            let mut r = self.report(ViolationKind::Range, value);
            r.component = Some(component);
            r.quantity = Some(quantity.to_string());
            return Err(EngineError::Invariant(Box::new(r)));
        }
        boundary?;

        // 6. Air path: N_f substeps of h_f, at offsets from the tick start.
        // Algebraic diagnostic signals (cooler/compressor t_out, compressor eta_is) are not
        // consumed inside the ODE substeps and are refreshed at the next tick boundary.
        let h_f = dt / n_f as f64;
        self.air.set_compute_signals(false);
        for si in 0..n_f {
            let t_off = si as f64 * h_f;
            match &mut self.integrator {
                AirPathIntegrator::Sdirk(s) => {
                    if let Err(e) = s.step(&mut self.air, t_off, &mut self.y_f, h_f) {
                        self.air.set_compute_signals(true);
                        return Err(self.solver_error(e, si));
                    }
                }
                AirPathIntegrator::Rk4(r) => r.step(&mut self.air, t_off, &mut self.y_f, h_f),
            }
        }
        self.air.set_compute_signals(true);
        // A tick that ends non-finite after a component rejected a stage state is
        // reported as that component's rejection (the NaN derivatives of a rejection
        // spread to every state, so the first non-finite entry names nothing useful).
        if let Some((component, quantity, value)) = self.air.first_rejection()
            && !self.y_f.iter().all(|v| v.is_finite())
        {
            let (component, quantity) = (component.to_string(), quantity.to_string());
            let mut r = self.report(ViolationKind::NonFinite, value);
            r.component = Some(component);
            r.quantity = Some(quantity);
            return Err(EngineError::Invariant(Box::new(r)));
        }

        // 7. Ledger read: the tick's average powers.
        let ledger_powers = self.air.ledger_powers(&self.y_f, dt);

        // 8. Thermal: one Rk4 step of Δt on y_s, then commit the thermostat play.
        let omega_e = self.crank_omega_now();
        if let (Some(wrap), Some(rk)) = (self.thermal.as_mut(), self.thermal_rk4.as_mut()) {
            let h = self.air.held();
            wrap.network.set_inputs(&ThermalInputs {
                n_rpm: omega_e * 60.0 / std::f64::consts::TAU,
                t_amb_k: h.t_amb_k,
                rho_amb_kg_per_m3: h.rho_amb_kg_per_m3,
                s_fan: h.s_fan,
                ram_air_m3_per_s: h.ram_air_m3_per_s,
                ledger: ledger_powers,
            });
            rk.step(wrap, 0.0, &mut self.y_s, dt);
            wrap.network.commit_step(&self.y_s);
        }

        // 9. Commit: rewrap the crank phase.
        self.cycle_count += self.air.rewrap_phase(&mut self.y_f);

        // Invariants for this tick, before the ledger is re-based.
        let ctx = TickContext {
            y_f_start: &self.y_f_start,
            y_f_end: &self.y_f,
            y_s_start: &self.y_s_start,
            y_s_end: &self.y_s,
            ledger: &self.y_f[ledger_off..ledger_off + n_ledger],
            signals: &self.signals_start,
            tick: self.tick,
            t_s: self.t_s(),
            dt_s: dt,
            n_substeps: n_f,
            held: &self.held_start,
            t_guess: &self.t_guess_start,
            t_e_guess: self.t_e_guess_start,
            thermal_start: self.thermal_start.as_ref(),
            air: &self.air,
        };
        let carry = &self.carry_start;
        self.monitor.check_tick(&ctx).map_err(|mut r| {
            r.solver_start.clone_from(carry);
            EngineError::Invariant(r)
        })?;

        // Log at sampling ticks: state, signals and held inputs at t_k, with the
        // tick's average ledger powers over [t_k, t_{k+1}) and the cumulative totals
        // including this tick (design document section 9.1).
        if self.settings.truth_every_ticks > 0
            && self.tick.is_multiple_of(self.settings.truth_every_ticks)
        {
            for j in 0..n_ledger {
                self.ledger_power_buf[j] = self.y_f[ledger_off + j] / dt;
            }
            let cumulative = [
                self.monitor.cumulative(ViolationKind::CumulativeMass),
                self.monitor.cumulative(ViolationKind::CumulativeBurnedMass),
                self.monitor.cumulative(ViolationKind::CumulativeEnergy),
            ];
            truth_row(
                &self.air,
                &self.y_f_start,
                &self.y_s_start,
                &self.signals_start,
                &self.held_start,
                &self.ledger_power_buf,
                cumulative,
                self.t_s(),
                &mut self.row_buf,
            );
            self.log.push(self.tick, &self.row_buf)?;
        }

        // Re-base the ledger and the thermal loss ledgers to zero.
        self.y_f[ledger_off..ledger_off + n_ledger].fill(0.0);
        if self.thermal.is_some() {
            self.y_s[5..8].fill(0.0);
        }

        // Advance the optional plant-coupled aftertreatment train and write the live DPF
        // restriction area factor back into the plant for the next tick.
        if let Some(at) = self.aftertreatment.as_mut() {
            let s_before = at.state;
            let mdot = self.signals_start[at.sig_mdot].max(0.0);
            let t_in = self.signals_start[at.sig_t_in].max(200.0);
            let f_in = self.signals_start[at.sig_f_in].clamp(0.0, 1.0);
            let cp = self.air.gas().cp_j_per_kg_k(t_in, f_in);
            let y_o2 = Y_O2_AIR * (1.0 - f_in);
            let inputs = AftertreatmentInputs {
                mdot_exh_kg_per_s: mdot,
                t_in_k: t_in,
                cp_exh_j_per_kg_k: cp,
                y_o2,
                mdot_nox_in_kg_per_s: at.dosing.mdot_nox_in_kg_per_s,
                mdot_soot_in_kg_per_s: at.dosing.mdot_soot_in_kg_per_s,
                mdot_hc_dose_kg_per_s: at.dosing.mdot_hc_dose_kg_per_s,
                mdot_urea_kg_per_s: at.dosing.mdot_urea_kg_per_s,
                t_amb_k: self.air.held().t_amb_k,
            };
            let (out, energy) = step_aftertreatment(&mut at.state, &inputs, &at.params, dt);
            let s_after = at.state;
            let de_bricks = at.params.doc.c_j_per_k * (s_after.t_doc_k - s_before.t_doc_k)
                + at.params.dpf.c_j_per_k * (s_after.t_dpf_k - s_before.t_dpf_k)
                + at.params.scr.c_j_per_k * (s_after.t_scr_k - s_before.t_scr_k);
            let e_net = energy.e_gas_to_at_j + energy.e_hc_j + energy.e_soot_j - energy.e_amb_j;
            let res = de_bricks - e_net;
            let scale = de_bricks.abs()
                + energy.e_gas_to_at_j.abs()
                + energy.e_hc_j.abs()
                + energy.e_soot_j.abs()
                + energy.e_amb_j.abs();
            let stored = at.params.doc.c_j_per_k * s_after.t_doc_k.abs()
                + at.params.dpf.c_j_per_k * s_after.t_dpf_k.abs()
                + at.params.scr.c_j_per_k * s_after.t_scr_k.abs();
            let bound = 1.0e-9 * scale + 16.0 * f64::EPSILON * stored + 1.0e-9;
            let at_finite = s_after.t_doc_k.is_finite()
                && s_after.t_dpf_k.is_finite()
                && s_after.t_scr_k.is_finite()
                && s_after.m_soot_kg.is_finite()
                && out.dpf_area_factor.is_finite()
                && res.is_finite();
            let dpf_hook = at.dpf_hook;
            let area_factor = out.dpf_area_factor;
            at.last_outputs = Some(out);
            if !at_finite {
                let mut r = self.report(ViolationKind::NonFinite, f64::NAN);
                r.component = Some("aftertreatment".to_string());
                r.quantity = Some("state".to_string());
                return Err(EngineError::Invariant(Box::new(r)));
            }
            if res.abs() > bound {
                let mut r = self.report(ViolationKind::ThermalEnergy, res);
                r.component = Some("aftertreatment".to_string());
                r.quantity = Some("energy_j".to_string());
                r.bound = bound;
                r.scale = scale;
                return Err(EngineError::Invariant(Box::new(r)));
            }
            if let Some(hook) = dpf_hook {
                self.air.set_plant_hook(hook, area_factor);
            }
        }

        // Advance the integer tick; time is computed from it.
        self.tick += 1;
        Ok(())
    }

    /// Runs `n_ticks` ticks.
    ///
    /// # Errors
    ///
    /// As [`Simulation::step`].
    pub fn run(&mut self, n_ticks: u64) -> Result<(), EngineError> {
        for _ in 0..n_ticks {
            self.step()?;
        }
        Ok(())
    }

    /// Replays the tick of a violation report (design document section 8.2): restores
    /// `y_f_start`, `y_s_start`, the held inputs, the temperature guesses and the
    /// thermal network of the report, and runs that one tick in audit mode with the
    /// cumulative totals cleared. On the simulation the report came from (or one built
    /// from the same plant), the replay reproduces the violation bit for bit.
    ///
    /// # Errors
    ///
    /// The result of the replayed [`Simulation::step`]; [`EngineError::InvalidState`]
    /// when the report's vectors do not fit this simulation's plant.
    pub fn replay_tick(&mut self, report: &ViolationReport) -> Result<(), EngineError> {
        let fits = report.y_f_start.len() == self.y_f.len()
            && report.y_s_start.len() == self.y_s.len()
            && report.t_guess_start.len() == self.t_guess_start.len()
            && report.thermal_start.is_some() == self.thermal.is_some();
        if !fits {
            return Err(EngineError::InvalidState {
                component: "report".to_string(),
                quantity: "len",
                value: report.y_f_start.len() as f64,
            });
        }
        self.y_f.copy_from_slice(&report.y_f_start);
        self.y_s.copy_from_slice(&report.y_s_start);
        for &(hook, value) in &report.plant_hooks_start {
            self.air.set_plant_hook(hook, value);
        }
        self.air.held_mut().copy_from(&report.held_inputs)?;
        self.air
            .set_guesses(&report.t_guess_start, report.t_e_guess_start);
        if let (Some(w), Some(net)) = (self.thermal.as_mut(), report.thermal_start) {
            w.network = net;
        }
        if let AirPathIntegrator::Sdirk(s) = &mut self.integrator {
            match &report.solver_start {
                Some(c) => s.restore_carry(c),
                None => s.forget_jacobian(),
            }
        }
        self.tick = report.tick;
        self.monitor.reset_cumulative();
        self.air.set_audit(true);
        let result = self.step();
        self.air.set_audit(false);
        result
    }

    /// The crank speed now: the state in free mode, the held input in speed mode.
    fn crank_omega_now(&self) -> f64 {
        match self.air.layout().crank_off {
            Some(off) => self.y_f[off],
            None => self.air.held().omega_e_rad_per_s,
        }
    }

    /// A report of the current tick from the simulation's snapshots.
    fn report(&self, kind: ViolationKind, value: f64) -> ViolationReport {
        let ledger_off = self.air.layout().ledger_off;
        let ctx = TickContext {
            y_f_start: &self.y_f_start,
            y_f_end: &self.y_f,
            y_s_start: &self.y_s_start,
            y_s_end: &self.y_s,
            ledger: &self.y_f[ledger_off..],
            signals: &self.signals_start,
            tick: self.tick,
            t_s: self.t_s(),
            dt_s: self.settings.tick_s,
            n_substeps: self.settings.substeps,
            held: &self.held_start,
            t_guess: &self.t_guess_start,
            t_e_guess: self.t_e_guess_start,
            thermal_start: self.thermal_start.as_ref(),
            air: &self.air,
        };
        let mut r = ctx.report(kind, value, f64::NAN, f64::NAN);
        r.solver_start.clone_from(&self.carry_start);
        r
    }

    /// Converts an integrator failure into an invariant violation (design document
    /// section 6.2): `NonFinite` becomes kind `non_finite`, anything else (a Newton
    /// iteration that survived all halvings) kind `solver`.
    fn solver_error(&self, e: SolveError, substep: usize) -> EngineError {
        let kind = match e {
            SolveError::NonFinite => ViolationKind::NonFinite,
            _ => ViolationKind::Solver,
        };
        let mut report = self.report(kind, f64::NAN);
        report.substep = Some(substep);
        report.newton_iteration = match e {
            SolveError::NewtonDidNotConverge { iterations, .. } => Some(iterations),
            _ => None,
        };
        if let Some((component, quantity, value)) = self.air.rejection() {
            report.component = Some(component.to_string());
            report.quantity = Some(quantity.to_string());
            report.value = value;
        }
        EngineError::Invariant(Box::new(report))
    }
}
