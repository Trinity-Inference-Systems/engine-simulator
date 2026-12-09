//! Composed runs of the Deere PowerTech PWX 4045HFC92 Interim Tier 4 variant
//! (`deere-4045-it4-below-130kw`): Engine 1's Level 16/23 sensor bank, ECU, J1939 node
//! and OBD-II responder coupled with IT4's 4-valve + wastegate + cooled-EGR + exhaust
//! throttle plant, live EGR cooler coolant flow, live EGR and exhaust-throttle control,
//! plant-coupled DOC/DPF aftertreatment (`Simulation::attach_aftertreatment`) with active
//! regeneration (exhaust throttle heating + DOC HC dosing + DPF soot oxidation + live DPF
//! restriction feedback), and IT4 supervisory diagnostics (CTM114619 pp. 1984–1985:
//! SPN 3251.0 DPF ΔP, 3719.0 DPF service-regen soot, 3246.0 DPF outlet over-temp,
//! 412.16/0 EGR over-temp, 102.16/0 PWX overboost, 2791.7 EGR actuator, 3464.7 exhaust
//! throttle actuator).

use std::f64::consts::PI;

use esim_bench::bench::{ControlHook, Setpoints, TickTruth};
use esim_bench::it4::{self, EgrTargets, nominal_egr_command};
use esim_bench::model::deere_dir;
use esim_bench::{BenchError, EngineModel};
use esim_cycle::CaEngine;
use esim_ecu::control::Limit;
use esim_ecu::egr_vgt::egr_dp_factor;
use esim_ecu::{GovernorMode, Protection};
use esim_engine::{AftertreatmentDosing, ParameterSet, PlantHook, Simulation};
use esim_plant::{
    AftertreatmentParams, AftertreatmentState, ThermalNetworkParams, dpf_area_factor,
};

use crate::build::{self, EngineIo};
use crate::common;
use crate::error::RunError;
use crate::run::{self, Composed, ComposedConfig};
use crate::scenario::{self, FaultSection, Level, Mode, Scenario};
use crate::{RunOptions, RunReport};

/// IT4-specific supervisory DTCs `(spn, fmi, stop_lamp)` backed by CTM114619 pp. 1984–1985
/// and 4045HFC92 Curve C p. 3.
pub const IT4_DTCS: [(u32, u8, bool); 9] = [
    (3251, 0, false), // DPF differential pressure above 17 kPa max
    (3719, 0, true),  // DPF soot load at service regeneration level (50 % derate)
    (3246, 0, true),  // DPF outlet gas temperature >= 815 degC (50 % derate)
    (412, 16, false), // EGR gas temperature >= 240 degC (20 % derate)
    (412, 0, true),   // EGR gas temperature >= 250 degC (60 % derate)
    (102, 16, false), // PWX boost >= 160 kPa gauge (20 % derate)
    (102, 0, true),   // PWX boost >= 165 kPa gauge (50 % derate)
    (2791, 7, false), // EGR valve actuator not responding
    (3464, 7, false), // Exhaust throttle actuator not responding
];

/// Extra truth telemetry columns emitted by IT4 after `dyno.torque_n_m`.
const IT4_TRUTH_COLS: [(&str, &str); 11] = [
    ("at.t_doc_k", "K"),
    ("at.t_dpf_k", "K"),
    ("at.m_soot_g", "g"),
    ("at.m_ash_g", "g"),
    ("at.dp_dpf_pa", "Pa"),
    ("at.dpf_area_factor", "1"),
    ("at.mdot_hc_dose_kg_per_s", "kg/s"),
    ("at.regen_active", "1"),
    ("at.u_egr", "1"),
    ("at.u_exh_throttle", "1"),
    ("at.egr_fraction", "1"),
];

/// IT4-specific aftertreatment and actuator parameters loaded from the model directory.
#[derive(Clone, Copy, Debug)]
pub struct It4Params {
    egr_targets: EgrTargets,
    egr_coolant_fraction: f64,
    thermal: ThermalNetworkParams,
    at_params: AftertreatmentParams,
    v_dpf_m3: f64,
    t_dosing_min_k: f64,
    regen_trigger_kg_per_m3: f64,
    regen_end_kg_per_m3: f64,
    regen_target_t_k: f64,
    dp_dpf_max_pa: f64,
    soot_per_fuel: f64,
    nox_per_fuel: f64,
}

impl It4Params {
    /// Loads the Interim Tier 4 actuator, thermal, and DOC/DPF aftertreatment parameters
    /// from `model` and `<dir>/deere-4045-it4-below-130kw.aftertreatment.toml`.
    ///
    /// # Errors
    ///
    /// Returns [`RunError`] if required parameters or the aftertreatment file are missing.
    pub fn load(model: &EngineModel, dir: &std::path::Path) -> Result<Self, RunError> {
        let egr_targets = EgrTargets::of(model)?
            .ok_or_else(|| RunError::Spec("IT4 model has no egr_design targets".into()))?;
        let egr_coolant_fraction = model.s("egr_design", "coolant_fraction")?;
        let thermal = model
            .plant(esim_engine::CrankMode::Speed, &model.conditions()?)?
            .thermal_params
            .ok_or_else(|| RunError::Spec("IT4 model has no thermal network".into()))?;
        let at_path = dir.join(format!("{}.aftertreatment.toml", it4::VARIANT));
        let at_raw = std::fs::read_to_string(&at_path)
            .map_err(|e| RunError::Io(format!("{}: {e}", at_path.display())))?;
        let at_ps = ParameterSet::from_toml(&at_raw)
            .map_err(|e| RunError::Spec(format!("IT4 aftertreatment params: {e}")))?;
        let gs = |g: &str, k: &str| -> Result<f64, RunError> {
            at_ps
                .scalar(g, k)
                .map_err(|e| RunError::Spec(format!("aftertreatment {g}.{k}: {e}")))
        };
        let d_m = gs("filter", "d_m")?;
        let l_m = gs("filter", "l_m")?;
        let v_dpf_m3 = 0.25 * PI * d_m * d_m * l_m;
        let mut at_params = AftertreatmentParams::medium_duty_default();
        // Match IT4 DOC/DPF light-off, kinetics, and restriction sensitivity to the
        // 9.28 L cordierite filter (4 g/L = 37.1 g soot raises ΔP by ~4x, halving area).
        at_params.doc.t_lightoff_k = (gs("doc", "t_dosing_min_k")? - 50.0).max(450.0);
        at_params.doc.f_no2_max = gs("doc", "no2_fraction_max")?;
        at_params.dpf.e_o2_j_per_mol = gs("soot", "e_o2_j_per_mol")?;
        at_params.dpf.e_no2_j_per_mol = gs("soot", "e_no2_j_per_mol")?;
        at_params.dpf.k_soot_per_kg = 40.0;
        at_params.dpf.k_ash_per_kg = 25.0;
        Ok(Self {
            egr_targets,
            egr_coolant_fraction,
            thermal,
            at_params,
            v_dpf_m3,
            t_dosing_min_k: gs("doc", "t_dosing_min_k")?,
            regen_trigger_kg_per_m3: gs("regen", "trigger_kg_per_m3")?,
            regen_end_kg_per_m3: gs("regen", "end_kg_per_m3")?,
            regen_target_t_k: gs("regen", "t_k")?,
            dp_dpf_max_pa: gs("filter", "exhaust_restriction_max_pa")?,
            soot_per_fuel: gs("soot", "soot_per_fuel")?,
            nox_per_fuel: gs("soot", "nox_per_fuel")?,
        })
    }

    /// Returns the DOC/DPF aftertreatment parameters to attach to the plant simulation.
    #[must_use]
    pub const fn aftertreatment_params(&self) -> AftertreatmentParams {
        self.at_params
    }
}

/// Optional actuator, dosing, cooling-pump, and base-DPF overrides applied during an IT4
/// control tick (shared by [`It4Hook`] and external interactive sessions such as `esim-py`).
#[derive(Clone, Copy, Debug)]
pub struct It4ActuatorOverrides {
    /// Optional stuck-position override (`0..=1`) for the cooled-EGR valve.
    pub egr_stuck: Option<f64>,
    /// Optional stuck-position override (`0..=1`) for the exhaust throttle.
    pub exh_thr_stuck: Option<f64>,
    /// When true, inhibits DOC hydrocarbon dosing during active regeneration.
    pub doc_dosing_off: bool,
    /// Coolant pump flow multiplier (1.0 healthy, < 1.0 under pump wear/fault).
    pub k_pump: f64,
    /// Base DPF area factor multiplier from scenario plant faults (1.0 healthy).
    pub dpf_area_base: f64,
}

impl Default for It4ActuatorOverrides {
    fn default() -> Self {
        Self {
            egr_stuck: None,
            exh_thr_stuck: None,
            doc_dosing_off: false,
            k_pump: 1.0,
            dpf_area_base: 1.0,
        }
    }
}

/// Plant and controller measurements consumed by one IT4 actuation tick.
#[derive(Clone, Copy, Debug)]
pub struct It4StepInputs {
    /// Crankshaft speed (`rad/s`).
    pub omega: f64,
    /// Commanded cycle fuel (`kg/cycle`).
    pub q_cmd: f64,
    /// Rated full-load fuel at `omega` (`kg/cycle`).
    pub q_full_load: f64,
    /// Coolant temperature (`K`).
    pub coolant_k: f64,
    /// Intake manifold pressure (`Pa`).
    pub p_im_pa: f64,
    /// Exhaust manifold pressure (`Pa`).
    pub p_em_pa: f64,
    /// Fuel mass flow rate (`kg/s`).
    pub mdot_fuel: f64,
    /// Equivalence ratio (`-`).
    pub phi: f64,
}

/// Shared closed-loop state of the IT4 EGR, exhaust-throttle, DOC dosing, and DPF active
/// regeneration controller used by both `esim-run` and `esim-py`.
#[derive(Clone, Copy, Debug, Default)]
pub struct It4ControlState {
    /// Whether active DPF regeneration is currently latched on.
    pub regen_active: bool,
    /// Commanded EGR valve opening (`0..=1`) before stuck-actuator override.
    pub u_egr_cmd: f64,
    /// Commanded exhaust throttle opening (`0..=1`) before stuck-actuator override.
    pub u_thr_cmd: f64,
    /// Commanded DOC hydrocarbon dosing flow (`kg/s`).
    pub mdot_hc_dose: f64,
}

impl It4ControlState {
    /// Constructs an initial IT4 controller state with starting EGR command `u_egr0`.
    #[must_use]
    pub const fn new(u_egr0: f64) -> Self {
        Self {
            regen_active: false,
            u_egr_cmd: u_egr0,
            u_thr_cmd: 0.0,
            mdot_hc_dose: 0.0,
        }
    }

    /// Evaluates the IT4 active regeneration state machine, DOC dosing, cooled-EGR schedule,
    /// stuck-actuator overrides, EGR cooler coolant flow (`k_pump`-coupled), aftertreatment
    /// feed rates, and DPF restriction hook, writing them into `sim`. Returns `Ok(true)` if
    /// `regen_active` toggled on this tick.
    ///
    /// # Errors
    ///
    /// Returns [`RunError::Spec`] if `sim` rejects the actuator command vector.
    pub fn apply_step(
        &mut self,
        p: &It4Params,
        inp: &It4StepInputs,
        ov: &It4ActuatorOverrides,
        dpf_area_hook: Option<PlantHook>,
        sim: &mut Simulation,
    ) -> Result<bool, RunError> {
        let omega = inp.omega;
        let running = omega > 50.0;
        let warm = inp.coolant_k >= 333.15;
        let load_frac = (inp.q_cmd / inp.q_full_load.max(1e-12)).clamp(0.0, 1.0);

        // 1. Live DPF active regeneration state machine & DOC HC dosing.
        let (t_doc_k, t_dpf_k, m_soot_kg, m_ash_kg) = sim
            .aftertreatment_state()
            .map_or((300.0, 300.0, 0.0, 0.0), |st| {
                (st.t_doc_k, st.t_dpf_k, st.m_soot_kg, st.m_ash_kg)
            });
        let rho_soot = m_soot_kg / p.v_dpf_m3;
        let was_regen = self.regen_active;
        if !self.regen_active && running && warm && rho_soot >= p.regen_trigger_kg_per_m3 {
            self.regen_active = true;
        } else if self.regen_active && (!running || rho_soot <= p.regen_end_kg_per_m3) {
            self.regen_active = false;
        }
        let regen_toggled = self.regen_active != was_regen;

        if self.regen_active {
            // Close exhaust throttle to lift turbine-outlet exhaust above DOC light-off.
            let heat_need = ((p.t_dosing_min_k + 40.0 - t_doc_k) / 120.0).clamp(0.15, 0.45);
            self.u_thr_cmd = heat_need;
            if !ov.doc_dosing_off && t_doc_k >= p.t_dosing_min_k {
                let t_err = (p.regen_target_t_k - t_dpf_k).max(0.0);
                self.mdot_hc_dose = (t_err * 1.5e-5).clamp(0.0, 2.0e-3);
            } else {
                self.mdot_hc_dose = 0.0;
            }
        } else {
            self.u_thr_cmd = 0.0;
            self.mdot_hc_dose = 0.0;
        }

        // 2. Live EGR command from I6/I7 schedule with forward pressure-drop guard; real
        // IT4 ECUs close EGR during active DPF regeneration (CTM114619 p. 508) and taper
        // valve opening under high exhaust backpressure so EGR cannot choke the engine.
        self.u_egr_cmd = if running && warm && !self.regen_active {
            let dp_fwd = inp.p_em_pa - inp.p_im_pa;
            let hi_bp_taper = ((110_000.0 - dp_fwd) / 30_000.0).clamp(0.0, 1.0);
            nominal_egr_command(&p.egr_targets, omega, load_frac)
                * egr_dp_factor(dp_fwd, 10_000.0)
                * hi_bp_taper
        } else {
            0.0
        };

        // 3. Apply actuator commands (with optional stuck overrides).
        let u_egr_act = ov.egr_stuck.unwrap_or(self.u_egr_cmd);
        let u_thr_act = ov.exh_thr_stuck.unwrap_or(self.u_thr_cmd);
        sim.set_commands(&[u_egr_act, u_thr_act])
            .map_err(|e| RunError::Spec(format!("IT4 actuators: {e}")))?;

        // 4. Live EGR cooler coolant flow (coupled to coolant pump wear/fault).
        let n_rpm = omega.max(0.0) * 30.0 / PI;
        let mdot_c = p.egr_coolant_fraction * p.thermal.pump.mdot_kg_per_s(n_rpm) * ov.k_pump;
        let cp_c = p
            .thermal
            .coolant
            .cp_j_per_kg_k(p.thermal.thermostat.t_full_k);
        let air = sim.air_mut();
        for i in 0..air.coolant_cooler_holds().len() {
            let h = air.coolant_cooler_holds()[i];
            let c = &mut air.held_mut().coolers[h];
            c.mdot_kg_per_s = mdot_c;
            c.cp_j_per_kg_k = cp_c;
        }

        // 5. Update aftertreatment emissions/dosing and combine live DPF restriction with
        // any scenario plant.dpf.area_factor fault.
        let mdot_soot_in = inp.mdot_fuel * p.soot_per_fuel * (0.5 + 1.5 * inp.phi);
        let mdot_nox_in = inp.mdot_fuel * p.nox_per_fuel;
        sim.set_aftertreatment_dosing(AftertreatmentDosing {
            mdot_nox_in_kg_per_s: mdot_nox_in,
            mdot_soot_in_kg_per_s: mdot_soot_in,
            mdot_hc_dose_kg_per_s: self.mdot_hc_dose,
            mdot_urea_kg_per_s: 0.0,
        });
        if let Some(hook) = dpf_area_hook {
            let af = dpf_area_factor(m_soot_kg, m_ash_kg, &p.at_params.dpf);
            let combined = (ov.dpf_area_base * af).clamp(p.at_params.dpf.min_area_factor, 1.0);
            sim.air_mut().set_plant_hook(hook, combined);
        }
        Ok(regen_toggled)
    }
}

/// Local IT4 fault actions (actuator and aftertreatment layers).
#[derive(Clone, Copy, Debug)]
enum LocalAction {
    EgrStuck(f64),
    ExhThrottleStuck(f64),
    DpfSootKg(f64),
    DpfAshKg(f64),
    DocDosingOff,
}

#[derive(Clone, Debug)]
struct LocalFault {
    id: String,
    layer: String,
    name: String,
    target: String,
    hook: String,
    value: f64,
    t_on: u64,
    t_off: Option<u64>,
    ramp_ticks: u64,
    action: LocalAction,
}

impl LocalFault {
    fn at(&self, k: u64) -> (bool, Option<f64>) {
        let on = k >= self.t_on && self.t_off.is_none_or(|off| k < off);
        if !on || self.ramp_ticks == 0 {
            return (on, None);
        }
        let elapsed = k.saturating_sub(self.t_on);
        if elapsed >= self.ramp_ticks {
            (true, None)
        } else {
            (true, Some(elapsed as f64 / self.ramp_ticks as f64))
        }
    }
}

fn resolve_local_fault(
    i: usize,
    f: &FaultSection,
    tick_s: f64,
) -> Result<Option<LocalFault>, RunError> {
    let bad = |m: &str| RunError::Spec(format!("fault {i} ({}): {m}", f.hook));
    let action = match (f.layer.as_str(), f.target.as_str(), f.hook.as_str()) {
        ("actuator", "egr_valve", "stuck") => {
            if !(0.0..=1.0).contains(&f.value) {
                return Err(bad("egr_valve stuck position must lie in [0, 1]"));
            }
            LocalAction::EgrStuck(f.value)
        }
        ("actuator", "exh_throttle", "stuck") => {
            if !(0.0..=1.0).contains(&f.value) {
                return Err(bad("exh_throttle stuck position must lie in [0, 1]"));
            }
            LocalAction::ExhThrottleStuck(f.value)
        }
        ("actuator", t, h) => {
            return Err(bad(&format!("unknown IT4 actuator fault {t}.{h}")));
        }
        ("aftertreatment", "dpf", "soot_g") => {
            if !(f.value.is_finite() && f.value >= 0.0) {
                return Err(bad("dpf soot_g must be non-negative"));
            }
            LocalAction::DpfSootKg(f.value * 1e-3)
        }
        ("aftertreatment", "dpf", "ash_g") => {
            if !(f.value.is_finite() && f.value >= 0.0) {
                return Err(bad("dpf ash_g must be non-negative"));
            }
            LocalAction::DpfAshKg(f.value * 1e-3)
        }
        ("aftertreatment", "doc", "hc_dosing_off") => LocalAction::DocDosingOff,
        ("aftertreatment", t, h) => {
            return Err(bad(&format!("unknown IT4 aftertreatment fault {t}.{h}")));
        }
        _ => return Ok(None),
    };
    if let Some(off) = f.t_off_s
        && !(off.is_finite() && off > f.t_on_s)
    {
        return Err(bad("t_off_s must be finite and strictly after t_on_s"));
    }
    if !(f.ramp_s.is_finite() && f.ramp_s >= 0.0) {
        return Err(bad("ramp_s must be finite and non-negative"));
    }
    let supports_ramp = matches!(action, LocalAction::DpfSootKg(_) | LocalAction::DpfAshKg(_));
    if !supports_ramp && f.ramp_s > 0.0 {
        return Err(bad("hook does not support ramp_s > 0"));
    }
    let t_on = libm::round(f.t_on_s / tick_s) as u64;
    let t_off = f.t_off_s.map(|t| libm::round(t / tick_s) as u64);
    let ramp_ticks = libm::round(f.ramp_s / tick_s) as u64;
    Ok(Some(LocalFault {
        id: f.id.clone(),
        layer: f.layer.clone(),
        name: format!("fault.{i}.{}.{}.{}", f.layer, f.target, f.hook),
        target: f.target.clone(),
        hook: f.hook.clone(),
        value: f.value,
        t_on,
        t_off,
        ramp_ticks,
        action,
    }))
}

/// Signal indices on the IT4 plant used by the EGR/DPF controller and supervisory monitors.
#[derive(Clone, Copy, Debug)]
struct It4Signals {
    p_im: usize,
    p_em: usize,
    p_tt: usize,
    p_fo: usize,
    w_air: usize,
    w_egr: usize,
    t_egr_out: usize,
    x_egr: usize,
    x_thr: usize,
    mdot_fuel: usize,
    phi: usize,
}

impl It4Signals {
    fn resolve(names: &[String]) -> Result<Self, RunError> {
        let idx = |n: &str| {
            names
                .iter()
                .position(|s| s == n)
                .ok_or_else(|| RunError::Spec(format!("IT4 plant missing signal {n}")))
        };
        Ok(Self {
            p_im: idx("im.p_pa")?,
            p_em: idx("em.p_pa")?,
            p_tt: idx("tt.p_pa")?,
            p_fo: idx("fo.p_pa")?,
            w_air: idx("comp.mdot_kg_per_s")?,
            w_egr: idx("egr.mdot_kg_per_s")?,
            t_egr_out: idx("egr.t_out_k")?,
            x_egr: idx("egr_valve.x")?,
            x_thr: idx("exh_throttle_act.x")?,
            mdot_fuel: idx("cyl.mdot_fuel_kg_per_s")?,
            phi: idx("cyl.phi")?,
        })
    }
}

/// Full-stack IT4 control hook wrapping Engine 1's [`Composed`] hook with live EGR,
/// exhaust throttle, coupled DOC/DPF aftertreatment + active regeneration, and CTM114619
/// supervisory diagnostics.
pub struct It4Hook {
    composed: Composed,
    params: It4Params,
    sig: It4Signals,
    dpf_area_hook: Option<PlantHook>,
    dpf_area_base: f64,
    p_amb_pa: f64,
    tick_s: f64,
    local: Vec<LocalFault>,
    local_applied: Vec<bool>,
    local_ramping: Vec<bool>,
    local_onset_soot: Vec<f64>,
    egr_stuck: Option<f64>,
    exh_thr_stuck: Option<f64>,
    doc_dosing_off: bool,
    // Controller state (shared with `esim-py`).
    ctrl: It4ControlState,
    last_omega: f64,
    last_q_cmd: f64,
    last_coolant_k: f64,
    last_p_im_pa: f64,
    last_p_em_pa: f64,
    last_mdot_fuel: f64,
    last_phi: f64,
    // Supervisory IT4 DTC debounce counters (ticks), active flags, and IT4 derate state.
    sup_on: [u32; IT4_DTCS.len()],
    sup_off: [u32; IT4_DTCS.len()],
    sup_active: [bool; IT4_DTCS.len()],
    ecu_mature_ticks: u32,
    ecu_heal_ticks: u32,
    protection: Protection,
    derate_rate_per_s: f64,
    it4_derate: f64,
    scenario_forced_dtcs: Vec<(u32, u8, u64, u64)>,
}

impl It4Hook {
    fn apply_local_faults(&mut self, k: u64, sim: &mut Simulation) -> Result<(), RunError> {
        for i in 0..self.local.len() {
            let (want, ramp) = self.local[i].at(k);
            let prev = self.composed.extra_fault_state[i];
            let changed = want != prev;
            let finishing_ramp = want && ramp.is_none() && self.local_ramping[i];
            if !changed && ramp.is_none() && !finishing_ramp {
                continue;
            }
            self.local_ramping[i] = want && ramp.is_some();
            let lf = &self.local[i];
            match lf.action {
                LocalAction::EgrStuck(pos) => {
                    self.egr_stuck = want.then_some(pos);
                }
                LocalAction::ExhThrottleStuck(pos) => {
                    self.exh_thr_stuck = want.then_some(pos);
                }
                LocalAction::DocDosingOff => {
                    self.doc_dosing_off = want;
                }
                LocalAction::DpfSootKg(target_kg) => {
                    if let Some(st) = sim.aftertreatment_state_mut() {
                        if changed && want && !self.local_applied[i] {
                            self.local_onset_soot[i] = st.m_soot_kg;
                            self.local_applied[i] = true;
                        }
                        if want {
                            let v0 = self.local_onset_soot[i];
                            let desired = match ramp {
                                Some(r) => v0 + r * (target_kg - v0),
                                None => target_kg,
                            };
                            // One-shot / ramp injection raises soot to `desired` without
                            // fighting active regeneration burning it back down afterwards.
                            if ramp.is_some() || changed || finishing_ramp {
                                st.m_soot_kg = st.m_soot_kg.max(desired);
                            }
                        } else if changed {
                            self.local_applied[i] = false;
                        }
                    }
                }
                LocalAction::DpfAshKg(target_kg) => {
                    if let Some(st) = sim.aftertreatment_state_mut() {
                        if changed && want {
                            self.local_onset_soot[i] = st.m_ash_kg;
                        }
                        st.m_ash_kg = match (want, ramp) {
                            (false, _) => self.local_onset_soot[i],
                            (true, Some(r)) => {
                                self.local_onset_soot[i]
                                    + r * (target_kg - self.local_onset_soot[i])
                            }
                            (true, None) => target_kg,
                        };
                    }
                }
            }
            if changed {
                self.composed.extra_fault_state[i] = want;
                let value = (!matches!(lf.action, LocalAction::DocDosingOff)).then_some(lf.value);
                let payload = common::format_fault_payload(
                    &lf.id,
                    &lf.layer,
                    &lf.target,
                    &lf.hook,
                    value,
                    lf.ramp_ticks,
                );
                let target = lf.target.clone();
                self.composed.event(
                    k,
                    if want { "fault_on" } else { "fault_off" },
                    &target,
                    &payload,
                )?;
            }
        }
        Ok(())
    }

    fn update_supervisory_and_telemetry(&mut self, t: &TickTruth<'_>) -> Result<(), RunError> {
        let s = t.signals;
        let p_im = s[self.sig.p_im];
        let p_em = s[self.sig.p_em];
        let dp_dpf = (s[self.sig.p_tt] - s[self.sig.p_fo]).max(0.0);
        let w_air = s[self.sig.w_air];
        let w_egr = s[self.sig.w_egr];
        let egr_frac = if w_air + w_egr > 1e-6 {
            (w_egr / (w_air + w_egr)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let t_egr_out = s[self.sig.t_egr_out];
        let x_egr = s[self.sig.x_egr];
        let x_thr = s[self.sig.x_thr];
        let coolant_k = t.thermal.map_or(355.0, |th| th.t_coolant_k);

        let (t_doc_k, t_dpf_k, m_soot_kg, m_ash_kg) = t
            .sim
            .aftertreatment_state()
            .map_or((300.0, 300.0, 0.0, 0.0), |st| {
                (st.t_doc_k, st.t_dpf_k, st.m_soot_kg, st.m_ash_kg)
            });
        let (t_dpf_out_k, af) = t.sim.aftertreatment_outputs().map_or_else(
            || {
                (
                    t_dpf_k,
                    dpf_area_factor(m_soot_kg, m_ash_kg, &self.params.at_params.dpf),
                )
            },
            |o| (o.t_dpf_out_k, o.dpf_area_factor),
        );

        self.last_omega = t.omega;
        self.last_coolant_k = coolant_k;
        self.last_p_im_pa = p_im;
        self.last_p_em_pa = p_em;
        self.last_mdot_fuel = s[self.sig.mdot_fuel].max(0.0);
        self.last_phi = s[self.sig.phi].clamp(0.0, 1.0);

        // Populate IT4 extra truth telemetry before Composed::command logs the truth row.
        self.composed.extra_truth[0] = t_doc_k;
        self.composed.extra_truth[1] = t_dpf_k;
        self.composed.extra_truth[2] = m_soot_kg * 1e3;
        self.composed.extra_truth[3] = m_ash_kg * 1e3;
        self.composed.extra_truth[4] = dp_dpf;
        self.composed.extra_truth[5] =
            (self.dpf_area_base * af).clamp(self.params.at_params.dpf.min_area_factor, 1.0);
        self.composed.extra_truth[6] = self.ctrl.mdot_hc_dose;
        self.composed.extra_truth[7] = f64::from(u8::from(self.ctrl.regen_active));
        self.composed.extra_truth[8] = x_egr;
        self.composed.extra_truth[9] = x_thr;
        self.composed.extra_truth[10] = egr_frac;

        // Evaluate IT4 supervisory diagnostics (2 s total maturation / 2 s total healing,
        // accounting for esim-ecu's own mature_s/heal_s on extra_dtcs) and push changes
        // into Composed's ECU so they appear on J1939 DM1/DM2, OBD-II, lamps,
        // measured.parquet, and events.parquet.
        let running = t.omega > 50.0;
        let rho_soot = m_soot_kg / self.params.v_dpf_m3;
        let boost_g = p_im - self.p_amb_pa;
        let conds = [
            running && dp_dpf > self.params.dp_dpf_max_pa,
            rho_soot > 1.5 * self.params.regen_trigger_kg_per_m3,
            t_dpf_out_k > 1088.15,
            running && w_egr > 1e-4 && t_egr_out > 513.15,
            running && w_egr > 1e-4 && t_egr_out > 523.15,
            running && boost_g > 160_000.0,
            running && boost_g > 165_000.0,
            running && (x_egr - self.ctrl.u_egr_cmd).abs() > 0.15,
            running && (x_thr - self.ctrl.u_thr_cmd).abs() > 0.15,
        ];
        let target_ticks = libm::round(2.0 / self.tick_s) as u32;
        let n_mature = target_ticks.saturating_sub(self.ecu_mature_ticks).max(1);
        let n_heal = target_ticks.saturating_sub(self.ecu_heal_ticks).max(1);
        let k = self.composed.ticks;
        for (i, &(spn, fmi, _)) in IT4_DTCS.iter().enumerate() {
            let suppressed = self
                .composed
                .ecu
                .dtc(spn, fmi)
                .is_some_and(|st| st.suppressed);
            let tripped = !suppressed && conds[i];
            if self.sup_active[i] {
                if tripped {
                    self.sup_off[i] = 0;
                } else {
                    self.sup_off[i] += 1;
                    if self.sup_off[i] >= n_heal {
                        self.sup_active[i] = false;
                        self.sup_on[i] = 0;
                        let held_by_scenario = self
                            .scenario_forced_dtcs
                            .iter()
                            .any(|&(fs, ff, on, off)| fs == spn && ff == fmi && k >= on && k < off);
                        if !held_by_scenario {
                            self.composed.ecu.force_dtc(spn, fmi, false);
                        }
                    }
                }
            } else if tripped {
                self.sup_on[i] += 1;
                if self.sup_on[i] >= n_mature {
                    self.sup_active[i] = true;
                    self.sup_off[i] = 0;
                    self.composed.ecu.force_dtc(spn, fmi, true);
                }
            } else {
                self.sup_on[i] = 0;
            }
        }
        Ok(())
    }

    fn actuate(&mut self, k: u64, sim: &mut Simulation) -> Result<(), RunError> {
        let q_full_load = self
            .composed
            .ecu
            .controller()
            .rated_full_load_fuel(self.last_omega);
        let inputs = It4StepInputs {
            omega: self.last_omega,
            q_cmd: self.last_q_cmd,
            q_full_load,
            coolant_k: self.last_coolant_k,
            p_im_pa: self.last_p_im_pa,
            p_em_pa: self.last_p_em_pa,
            mdot_fuel: self.last_mdot_fuel,
            phi: self.last_phi,
        };
        let overrides = It4ActuatorOverrides {
            egr_stuck: self.egr_stuck,
            exh_thr_stuck: self.exh_thr_stuck,
            doc_dosing_off: self.doc_dosing_off,
            k_pump: self.composed.hooks.thermal_wear.k_pump,
            dpf_area_base: self.dpf_area_base,
        };
        let regen_toggled =
            self.ctrl
                .apply_step(&self.params, &inputs, &overrides, self.dpf_area_hook, sim)?;
        if regen_toggled {
            self.composed.event(
                k,
                "dpf_regen",
                "aftertreatment",
                &format!("{{\"active\":{}}}", u8::from(self.ctrl.regen_active)),
            )?;
        }
        Ok(())
    }

    /// Finishes the wrapped composed hook.
    ///
    /// # Errors
    ///
    /// As [`Composed::finish`].
    pub fn finish(self) -> Result<run::Finished, RunError> {
        self.composed.finish()
    }
}

impl common::RunHook for It4Hook {
    fn ticks(&self) -> u64 {
        self.composed.ticks
    }

    fn finish_run(self) -> Result<run::Finished, RunError> {
        self.finish()
    }
}

impl ControlHook for It4Hook {
    fn command(
        &mut self,
        truth: &TickTruth<'_>,
        sp: &Setpoints,
    ) -> Result<(f64, Limit), BenchError> {
        let r = self.update_supervisory_and_telemetry(truth);
        self.composed.keep(r)?;
        let (mut q_cmd, mut limit) = self.composed.command(truth, sp)?;
        // Apply CTM114619 pp. 1984-1985 IT4-specific fuel derates when protection is active.
        let target_derate = if self.protection == Protection::None {
            0.0
        } else {
            let mut d = 0.0_f64;
            for (spn, fmi, frac) in [
                (3719_u32, 0_u8, 0.50_f64),
                (3246, 0, 0.50),
                (412, 16, 0.20),
                (412, 0, 0.60),
                (102, 16, 0.20),
                (102, 0, 0.50),
            ] {
                if self
                    .composed
                    .ecu
                    .dtc(spn, fmi)
                    .is_some_and(|st| st.state == esim_ecu::diag::DtcState::Active)
                {
                    d = d.max(frac);
                }
            }
            d
        };
        let step = self.derate_rate_per_s * self.tick_s;
        if target_derate > self.it4_derate {
            self.it4_derate = (self.it4_derate + step).min(target_derate);
        } else {
            self.it4_derate = (self.it4_derate - step).max(target_derate);
        }
        if self.it4_derate > 0.0 {
            let q_fl = self
                .composed
                .ecu
                .controller()
                .rated_full_load_fuel(truth.omega);
            let q_cap = ((1.0 - self.it4_derate) * q_fl).max(0.0);
            if q_cmd > q_cap {
                q_cmd = q_cap;
                limit = if q_cap <= 0.0 {
                    Limit::Zero
                } else {
                    Limit::FullLoad
                };
            }
        }
        self.last_q_cmd = q_cmd;
        Ok((q_cmd, limit))
    }

    fn before_step(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        if let Some(hook) = self.dpf_area_hook {
            sim.air_mut().set_plant_hook(hook, self.dpf_area_base);
        }
        self.composed.before_step(k, sim)?;
        if let Some(hook) = self.dpf_area_hook {
            self.dpf_area_base = sim.air().plant_hook_value(hook);
        }
        let r = self.apply_local_faults(k, sim);
        self.composed.keep(r)
    }

    fn after_inputs(&mut self, k: u64, sim: &mut Simulation) -> Result<(), BenchError> {
        let r = self.actuate(k, sim);
        self.composed.keep(r)
    }

    fn before_step_ca(&mut self, k: u64, engine: &mut CaEngine) -> Result<(), BenchError> {
        self.composed.before_step_ca(k, engine)
    }
}

/// Runs `scenario` on the Deere Interim Tier 4 PWX variant (`deere-4045-it4-below-130kw`)
/// with live EGR, exhaust throttle, plant-coupled DOC/DPF aftertreatment, active DPF
/// regeneration, CTM114619 supervisory diagnostics, J1939, and optional OBD-II.
///
/// # Errors
///
/// [`RunError`] for an invalid scenario, convergence failure, live bus error, or I/O error.
#[allow(clippy::too_many_lines)]
pub fn run_scenario(
    text: &str,
    scenario: &Scenario,
    opts: &RunOptions,
) -> Result<RunReport, RunError> {
    let dir = deere_dir();
    let mut model = EngineModel::load(&dir, &scenario.variant)?;
    build::add_fault_edges(&mut model, &dir)?;
    let it4_params = It4Params::load(&model, &dir)?;
    let n0 = run::rpm(scenario.start.speed_rpm);
    let ctrl_p = esim_bench::controller::controller_params(&model, 1.0e-3)?;
    let q_fl0 = esim_ecu::Controller::new(ctrl_p.clone(), 0.0).full_load_fuel(n0);
    let q0 = scenario.start.fuel_fraction * q_fl0;
    let u_egr0 = if scenario.start.cold {
        0.0
    } else {
        nominal_egr_command(&it4_params.egr_targets, n0, scenario.start.fuel_fraction)
    };
    let crank_angle = scenario.run.level == Level::CrankAngle;
    let (mut bench, _, t_to0) = it4::bench_at_level(
        &model,
        n0,
        q0,
        u_egr0,
        0.0,
        scenario.start.cold,
        scenario.run.duration_s,
        crank_angle,
    )?;
    common::apply_scenario_wear(scenario, &dir, bench.sim_mut().air_mut())?;
    let t_at0 = if scenario.start.cold {
        model.conditions()?.t_amb_k
    } else {
        t_to0.max(300.0)
    };
    bench
        .sim_mut()
        .attach_aftertreatment(it4_params.at_params, AftertreatmentState::clean_at(t_at0))
        .map_err(|e| RunError::Spec(format!("IT4 aftertreatment attach: {e}")))?;

    let tick_s = bench.sim().settings().tick_s;
    let tick_ns = libm::round(tick_s * 1e9) as u64;
    let mut io = EngineIo::build(&model, &dir, &scenario.variant, tick_s)?;
    for &code in &IT4_DTCS {
        if !io
            .extra_dtcs
            .iter()
            .any(|&(s, f, _)| s == code.0 && f == code.1)
        {
            io.extra_dtcs.push(code);
        }
    }
    common::configure_sensors(&mut io.sensors, &scenario.run);
    common::apply_deere_ecu_settings(&mut io, &scenario.ecu)?;

    // Split scenario faults into local IT4 actuator/aftertreatment faults and shared faults.
    let mat = io
        .sensors
        .channels
        .iter()
        .find(|c| c.id == "mat")
        .map(|c| c.transfer.clone());
    let mut shared_faults = Vec::new();
    let mut local_faults = Vec::new();
    for (i, f) in scenario.fault.iter().enumerate() {
        if let Some(lf) = resolve_local_fault(i, f, tick_s)? {
            local_faults.push(lf);
        } else {
            let action =
                crate::resolve_fault(i, f, scenario.run.level, mat.as_ref(), bench.sim().air(), 4)?;
            shared_faults.push(crate::schedule_fault(i, f, action, tick_s)?);
        }
    }

    let scn = common::deere_aux_scenario(&scenario.aux, io.scenario_defaults);
    let live = scenario.run.mode == Mode::Realtime || opts.iface.is_some();
    let rx = common::build_rx_source(scenario, opts, tick_s, tick_ns, live)?;
    let lever_pts = scenario.schedule.lever.clone();
    let governor = match scenario.schedule.governor {
        scenario::GovernorKind::Pedal => GovernorMode::Pedal,
        scenario::GovernorKind::AllSpeed => GovernorMode::AllSpeed,
    };
    let sched_section = scenario.schedule.clone();
    let lever_sched = lever_pts.clone();
    let schedule = move |t: f64| Setpoints {
        dyno: common::dyno_setpoint(&sched_section, t),
        demand: if governor == GovernorMode::Pedal {
            esim_ecu::Demand::Pedal(scenario::pwl(&lever_sched, t))
        } else {
            esim_ecu::Demand::Speed(0.0)
        },
    };
    let rates = (
        scenario.run.truth_every_ticks,
        scenario.run.measured_every_ticks,
    );
    let signal_names = bench.sim().air().signal_table().names.clone();
    let sig = It4Signals::resolve(&signal_names)?;
    let dpf_area_hook = bench.sim().air().plant_hook("dpf", "area_factor");
    let p_amb_pa = model.conditions()?.p_amb_pa;
    let id = common::build_identity(text, scenario, &model, &dir, tick_s)?;
    let cfg = ComposedConfig {
        sensors: io.sensors.clone(),
        signal_names: signal_names.clone(),
        ecu: io.ecu.clone(),
        extra_dtcs: io.extra_dtcs.clone(),
        q0,
        node: scenario.j1939.node_config(&io.set, scenario.run.seed),
        rx,
        faults: shared_faults.clone(),
        scn,
        lever: Box::new(move |t| scenario::pwl(&lever_pts, t)),
        governor,
        p_amb_pa,
        rates,
    };
    let probe = esim_sensor::SensorBank::build(&io.sensors, &signal_names)?;
    let probe_ecu = esim_ecu::Ecu::build(&io.ecu, &io.extra_dtcs, q0)?;
    let truth_cols = common::build_truth_cols(
        &signal_names,
        &bench.sim().air().signal_table().units,
        &IT4_TRUTH_COLS,
        &probe,
        &shared_faults,
        local_faults.iter().map(|lf| lf.name.as_str()),
    );
    let measured_cols = probe_ecu.measured_columns();
    let outputs =
        common::create_outputs(opts, &id, &truth_cols, &measured_cols, rates, tick_s, live)?;
    let n_local = local_faults.len();
    let ecu_mature_ticks = libm::round(io.ecu.diag.mature_s / tick_s) as u32;
    let ecu_heal_ticks = libm::round(io.ecu.diag.heal_s / tick_s) as u32;
    let protection = io.ecu.diag.protection;
    let derate_rate_per_s = io.ecu.diag.derate_rate_per_s;
    let scenario_forced_dtcs: Vec<(u32, u8, u64, u64)> = shared_faults
        .iter()
        .filter_map(|sf| match sf.action {
            run::FaultAction::Dtc(spn, fmi, run::DtcHook::Force) => Some((spn, fmi, sf.on, sf.off)),
            _ => None,
        })
        .collect();
    // Read converged start-state signals before tick 0 so after_inputs(0) does not slam
    // EGR closed or mistake a cold start for warm.
    let init_sigs = bench.sim().signals();
    let init_p_im = init_sigs[sig.p_im];
    let init_p_em = init_sigs[sig.p_em];
    let init_mdot_fuel = init_sigs[sig.mdot_fuel].max(0.0);
    let init_phi = init_sigs[sig.phi].clamp(0.0, 1.0);
    let init_coolant_k = bench.sim().thermal_state().map_or(
        if scenario.start.cold {
            model.conditions()?.t_amb_k
        } else {
            355.0
        },
        |th| th.t_coolant_k,
    );
    let composed = Composed::new(cfg, Some(outputs))?
        .with_obd2(common::Obd2Link::from_scenario(
            scenario,
            esim_obd2::EcuName::new("ECM", "Deere4045IT4"),
            tick_s,
        ))
        .with_extra_truth(IT4_TRUTH_COLS.len(), n_local);
    let hook = It4Hook {
        composed,
        params: it4_params,
        sig,
        dpf_area_hook,
        dpf_area_base: 1.0,
        p_amb_pa,
        tick_s,
        local: local_faults,
        local_applied: vec![false; n_local],
        local_ramping: vec![false; n_local],
        local_onset_soot: vec![0.0; n_local],
        egr_stuck: None,
        exh_thr_stuck: None,
        doc_dosing_off: false,
        ctrl: It4ControlState::new(u_egr0),
        last_omega: n0,
        last_q_cmd: q0,
        last_coolant_k: init_coolant_k,
        last_p_im_pa: init_p_im,
        last_p_em_pa: init_p_em,
        last_mdot_fuel: init_mdot_fuel,
        last_phi: init_phi,
        sup_on: [0; IT4_DTCS.len()],
        sup_off: [0; IT4_DTCS.len()],
        sup_active: [false; IT4_DTCS.len()],
        ecu_mature_ticks,
        ecu_heal_ticks,
        protection,
        derate_rate_per_s,
        it4_derate: 0.0,
        scenario_forced_dtcs,
    };
    common::run_and_finalize(
        &mut bench,
        &schedule,
        scenario.run.duration_s,
        hook,
        opts,
        &id,
    )
}
