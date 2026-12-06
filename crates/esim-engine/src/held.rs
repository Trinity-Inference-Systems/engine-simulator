//! Inputs held constant over one tick (design document sections 4.2 and 6.1 step 5).
//!
//! Commands, boundary points, the load, thermal temperatures and the degradation hooks
//! are written into the plant before the tick and not touched during it, so the
//! right-hand side stays a pure function of `(t, y)` within a tick and prescribed ramps
//! stay accurate over long runs.

use esim_plant::{CylinderWear, FrictionWear, GasPoint, Load, LoadInputs};

/// The cold side of a cooler on a restriction edge (design document section 2.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ColdSide {
    /// Coolant: the duty goes to the coolant node of the thermal network.
    Coolant,
    /// Cooling air: the duty raises the radiator air inlet temperature.
    CoolingAir,
    /// Ambient air: the duty leaves with the cooling air, not a thermal node.
    Ambient,
}

/// The cold-side inlet of one cooler, held over the tick.
///
/// The driver sets it each tick from the thermal state and the scenario: the coolant
/// pump flow and `T_c`, the cooling-air flow and its inlet temperature, or the ambient
/// condition. The capacity rate is `mdot · cp`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoolerHold {
    /// Cold-side mass flow (kg/s).
    pub mdot_kg_per_s: f64,
    /// Cold-side specific heat (J/(kg K)).
    pub cp_j_per_kg_k: f64,
    /// Cold-side inlet temperature (K).
    pub t_k: f64,
}

/// The cylinder bank's flows over one tick from the crank-angle level (crank-angle
/// design, Section 7), as average rates over the tick. When held, the cylinder edge books
/// these instead of evaluating the mean-value bank, and the crank's friction, accessory
/// and load powers are the crank-angle crankshaft's; the air path's balances then close
/// with the cylinders' storage change booked as a flow out of the air path.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CylinderTick {
    /// From the intake node into the cylinders: mass (kg/s), burned mass (kg/s),
    /// enthalpy (W).
    pub intake: [f64; 3],
    /// From the cylinders into the exhaust node: mass, burned mass, enthalpy.
    pub exhaust: [f64; 3],
    /// Out of the air path: blow-by to the crankcase plus the change of the cylinder
    /// contents (mass, burned mass, energy).
    pub out: [f64; 3],
    /// Burned fuel (kg/s).
    pub fuel_kg_per_s: f64,
    /// Fuel energy into the gas (W), the ledger's `fuel_e`.
    pub fuel_w: f64,
    /// Piston work rate `Σ ∫ p dV / Δt` (W), the ledger's `w_ind`.
    pub piston_w: f64,
    /// Wall heat (W).
    pub q_wall_w: f64,
    /// Friction power (W).
    pub fric_w: f64,
    /// Accessory power (W).
    pub acc_w: f64,
    /// Load power (W).
    pub load_w: f64,
    /// Mean crank-side gas torque over the tick (N m).
    pub tq_ind_n_m: f64,
    /// Mean brake torque over the tick (N m).
    pub tq_brake_n_m: f64,
    /// Highest cylinder pressure of the tick (Pa).
    pub p_max_pa: f64,
    /// Temperature of the exhaust enthalpy of the tick (K).
    pub t_exh_k: f64,
    /// Gross indicated mean effective pressure of the last completed cycles (Pa).
    pub imep_g_pa: f64,
    /// Pumping mean effective pressure of the last completed cycles (Pa).
    pub pmep_pa: f64,
    /// Fuel-air equivalence ratio of the tick's burned fuel and intake air.
    pub phi: f64,
    /// Volumetric efficiency of the tick's intake on the intake-manifold density.
    pub eta_vol: f64,
}

/// Inputs held constant over one tick.
///
/// Sized at build: `commands` has one entry per actuator and `boundaries` one per
/// boundary, in declaration order; `coolers` one per cooler edge. The values are
/// written per tick by the scenario driver ([`crate::Simulation`] or a test) and never
/// change inside the right-hand side.
#[derive(Clone, Debug, PartialEq)]
pub struct HeldInputs {
    /// Controller commands `u`, one per actuator (dimensionless, clamped to the
    /// actuator limits inside the right-hand side).
    pub commands: Vec<f64>,
    /// Boundary gas points, one per boundary, fixed for the tick.
    pub boundaries: Vec<GasPoint>,
    /// Load model on the crank (torque or prescribed speed).
    pub load: Load,
    /// Load-model inputs: speed setpoint, torque command, electrical power, grade.
    pub load_inputs: LoadInputs,
    /// Load torque evaluated at the tick start and held over the tick (N m). For
    /// [`Load::SpeedImposed`] this is zero.
    pub load_torque_n_m: f64,
    /// Prescribed crank speed (rad/s), used when the crank is in `mode = "speed"`.
    pub omega_e_rad_per_s: f64,
    /// Accessory power entering the crank equation (W).
    pub p_acc_w: f64,
    /// Water pump shaft power dissipated in the coolant (W), for the thermal ledger.
    pub p_water_pump_w: f64,
    /// Oil temperature for friction and shaft bearing friction (K).
    pub t_oil_k: f64,
    /// Oil viscosity ratio `μ_oil / μ_ref` for shaft bearing friction (dimensionless),
    /// 1 when absent.
    pub oil_viscosity_ratio: f64,
    /// Metal node temperature for cylinder wall heat (K).
    pub t_metal_k: f64,
    /// Exhaust wall temperature for gas-to-wall heat of walled volumes (K).
    pub t_wall_k: f64,
    /// Fuel temperature (K).
    pub t_fuel_k: f64,
    /// Delivered fuel per cylinder and cycle (kg).
    pub q_fuel_kg: f64,
    /// Injection timing error `Δθ` (deg).
    pub dtheta_soi_deg: f64,
    /// Cylinder-bank degradation hooks.
    pub cylinder_wear: CylinderWear,
    /// Friction degradation hooks.
    pub friction_wear: FrictionWear,
    /// Peak cylinder pressure held when the plant has no cylinder bank (Pa), for the
    /// friction model; ignored when a cylinder bank is present.
    pub p_max_pa: f64,
    /// Cold-side inlets, one per cooler edge in declaration order.
    pub coolers: Vec<CoolerHold>,
    /// Ambient temperature for the thermal network (K).
    pub t_amb_k: f64,
    /// Ambient air density for the thermal network (kg/m^3).
    pub rho_amb_kg_per_m3: f64,
    /// Fan drive state for the thermal network (dimensionless), clamped into [0, 1].
    pub s_fan: f64,
    /// Ram air volume flow for the thermal network (m^3/s).
    pub ram_air_m3_per_s: f64,
    /// The cylinder bank's flows from the crank-angle level, when it runs.
    pub cylinder_tick: Option<CylinderTick>,
}

impl HeldInputs {
    /// Held inputs for a plant with `n_actuators` actuators and `n_boundaries`
    /// boundaries and `n_coolers` coolers, at the given ambient point.
    ///
    /// Defaults: commands zero, boundaries at the ambient point, load torque zero,
    /// temperatures at [`esim_thermo::T_REF_K`], fuel zero, no wear, fan off.
    #[must_use]
    pub fn new(
        n_actuators: usize,
        n_boundaries: usize,
        n_coolers: usize,
        ambient: GasPoint,
    ) -> Self {
        Self {
            commands: vec![0.0; n_actuators],
            boundaries: vec![ambient; n_boundaries],
            load: Load::SpeedImposed,
            load_inputs: LoadInputs {
                omega_set: 0.0,
                tq_cmd_n_m: 0.0,
                p_el_w: 0.0,
                grade_rad: 0.0,
            },
            load_torque_n_m: 0.0,
            omega_e_rad_per_s: 0.0,
            p_acc_w: 0.0,
            p_water_pump_w: 0.0,
            t_oil_k: esim_thermo::T_REF_K,
            oil_viscosity_ratio: 1.0,
            t_metal_k: esim_thermo::T_REF_K,
            t_wall_k: esim_thermo::T_REF_K,
            t_fuel_k: esim_thermo::T_REF_K,
            q_fuel_kg: 0.0,
            dtheta_soi_deg: 0.0,
            cylinder_wear: CylinderWear::default(),
            friction_wear: FrictionWear::default(),
            p_max_pa: 0.0,
            coolers: vec![
                CoolerHold {
                    mdot_kg_per_s: 0.0,
                    cp_j_per_kg_k: 1005.0,
                    t_k: ambient.t_k,
                };
                n_coolers
            ],
            t_amb_k: ambient.t_k,
            rho_amb_kg_per_m3: ambient.rho_kg_per_m3,
            s_fan: 0.0,
            ram_air_m3_per_s: 0.0,
            cylinder_tick: None,
        }
    }

    /// Copies `src` into `self` without allocating (design document section 4.2: no
    /// allocation per tick). The vector fields keep their build-time lengths; the
    /// tick loop uses this for the per-tick snapshot and tick replay for the restore.
    ///
    /// # Errors
    ///
    /// [`crate::EngineError::InvalidState`] when a vector field of `src` has a length
    /// different from `self`'s (the two belong to different plants).
    pub fn copy_from(&mut self, src: &Self) -> Result<(), crate::EngineError> {
        let Self {
            commands,
            boundaries,
            load,
            load_inputs,
            load_torque_n_m,
            omega_e_rad_per_s,
            p_acc_w,
            p_water_pump_w,
            t_oil_k,
            oil_viscosity_ratio,
            t_metal_k,
            t_wall_k,
            t_fuel_k,
            q_fuel_kg,
            dtheta_soi_deg,
            cylinder_wear,
            friction_wear,
            p_max_pa,
            coolers,
            t_amb_k,
            rho_amb_kg_per_m3,
            s_fan,
            ram_air_m3_per_s,
            cylinder_tick,
        } = src;
        for (name, a, b) in [
            ("commands", self.commands.len(), commands.len()),
            ("boundaries", self.boundaries.len(), boundaries.len()),
            ("coolers", self.coolers.len(), coolers.len()),
        ] {
            if a != b {
                return Err(crate::EngineError::InvalidState {
                    component: "held".to_string(),
                    quantity: name,
                    value: b as f64,
                });
            }
        }
        self.commands.copy_from_slice(commands);
        self.boundaries.copy_from_slice(boundaries);
        self.coolers.copy_from_slice(coolers);
        self.load = *load;
        self.load_inputs = *load_inputs;
        self.load_torque_n_m = *load_torque_n_m;
        self.omega_e_rad_per_s = *omega_e_rad_per_s;
        self.p_acc_w = *p_acc_w;
        self.p_water_pump_w = *p_water_pump_w;
        self.t_oil_k = *t_oil_k;
        self.oil_viscosity_ratio = *oil_viscosity_ratio;
        self.t_metal_k = *t_metal_k;
        self.t_wall_k = *t_wall_k;
        self.t_fuel_k = *t_fuel_k;
        self.q_fuel_kg = *q_fuel_kg;
        self.dtheta_soi_deg = *dtheta_soi_deg;
        self.cylinder_wear = *cylinder_wear;
        self.friction_wear = *friction_wear;
        self.p_max_pa = *p_max_pa;
        self.t_amb_k = *t_amb_k;
        self.rho_amb_kg_per_m3 = *rho_amb_kg_per_m3;
        self.s_fan = *s_fan;
        self.ram_air_m3_per_s = *ram_air_m3_per_s;
        self.cylinder_tick = *cylinder_tick;
        Ok(())
    }
}
