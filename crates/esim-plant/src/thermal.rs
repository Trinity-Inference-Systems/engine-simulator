//! Engine thermal network: metal, coolant, oil, thermostat wax and exhaust wall
//! nodes, the coolant pump, the thermostat with hysteresis, and the radiator and fan.
//!
//! The network holds every temperature state with a time constant of seconds or
//! longer ([design document](../../../docs/design/thermal-and-friction.md), "Engine
//! thermal network"):
//!
//! ```text
//! C_m dT_m/dt = (1 - x_pc) Q_wall + (1 - x_fo) P_fric - G_mc (T_m - T_c)
//!                - G_mo (T_m - T_o) - Q_surf                                          (N1)
//! C_c dT_c/dt = G_mc (T_m - T_c) + G_oc (T_o - T_c) + Q_egr + P_wp
//!                + Q_wa,wet - Q_rad                                                   (N2)
//! C_o dT_o/dt = x_pc Q_wall + x_fo P_fric + G_mo (T_m - T_o) - G_oc (T_o - T_c)      (N3)
//! tau_wax dT_wax/dt = T_c - T_wax                                                    (N4)
//! Q_surf = G_sa (T_m - T_amb) + eps_r sigma A_eng (T_m^4 - T_amb^4)                  (N5)
//! ```
//!
//! Every heat source crosses from the fast air path through the heat ledger as
//! [`LedgerPowers`]; the thermal step applies `dE_k/dt` as a constant source, so the
//! transfer is exact to rounding. At steady state the node equations sum to the heat
//! rejection identity (N6), [`ThermalNetwork::heat_rejection_w`].
//!
//! The state vector integrated by `Rk4` at the controller tick is
//! `[T_metal, coolant, T_oil, T_wax, T_exhaust_wall]` in kelvin; with
//! `coolant_enthalpy_state` the coolant entry is the coolant energy (J) above the
//! reference temperature instead of the temperature (K), which keeps the node exact
//! when `ρ cp` varies with temperature.

use esim_solve::OdeSystem;

use crate::friction::{Fan, WaterPump};
use crate::heat_exchanger::{Fouling, HeatExchanger, Inlet};
use crate::liquids::Coolant;
use crate::wall::{STEFAN_BOLTZMANN_W_PER_M2_K4, WallNode};

/// Errors of the thermal network and thermostat constructors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThermalError {
    /// Capacity must be positive and finite (J/K).
    InvalidCapacity(f64),
    /// Conductance must be non-negative and finite (W/K).
    InvalidConductance(f64),
    /// Split fraction must lie in [0, 1] (dimensionless).
    InvalidSplit(f64),
    /// Emissivity must lie in [0, 1] (dimensionless).
    InvalidEmissivity(f64),
    /// Area must be positive and finite (m^2).
    InvalidArea(f64),
    /// Time constant must be positive and finite (s).
    InvalidTimeConstant(f64),
    /// Leak fraction must lie in [0, 1] (dimensionless).
    InvalidLeakFraction(f64),
    /// Fan drive slip must lie in [0, 1] (dimensionless).
    InvalidFanSlip(f64),
    /// Coolant pump flow factor must be non-negative and finite (dimensionless).
    InvalidPumpFlowFactor(f64),
    /// Air specific heat must be positive and finite (J/(kg K)).
    InvalidAirSpecificHeat(f64),
    /// Coolant volume must be positive and finite (m^3).
    InvalidCoolantVolume(f64),
    /// Reference speed must be positive and finite (rpm).
    InvalidReferenceSpeed(f64),
    /// Film reference mass flow must be positive and finite (kg/s).
    InvalidReferenceFlow(f64),
    /// Reference air density must be positive and finite (kg/m^3).
    InvalidReferenceDensity(f64),
    /// Thermostat hysteresis width must be non-negative and finite (K).
    InvalidHysteresis(f64),
    /// The thermostat's full-open temperature must exceed its start-to-open
    /// temperature (K); the pair is reported.
    InvalidThermostatRange(f64, f64),
}

impl core::fmt::Display for ThermalError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidCapacity(v) => {
                write!(f, "capacity must be positive and finite, got {v} J/K")
            }
            Self::InvalidConductance(v) => {
                write!(
                    f,
                    "conductance must be non-negative and finite, got {v} W/K"
                )
            }
            Self::InvalidSplit(v) => write!(f, "split fraction must lie in [0, 1], got {v}"),
            Self::InvalidEmissivity(v) => write!(f, "emissivity must lie in [0, 1], got {v}"),
            Self::InvalidArea(v) => write!(f, "area must be positive and finite, got {v} m^2"),
            Self::InvalidTimeConstant(v) => {
                write!(f, "time constant must be positive and finite, got {v} s")
            }
            Self::InvalidLeakFraction(v) => {
                write!(f, "thermostat leak fraction must lie in [0, 1], got {v}")
            }
            Self::InvalidFanSlip(v) => write!(f, "fan drive slip must lie in [0, 1], got {v}"),
            Self::InvalidPumpFlowFactor(v) => {
                write!(f, "coolant pump flow factor must be non-negative, got {v}")
            }
            Self::InvalidAirSpecificHeat(v) => {
                write!(
                    f,
                    "air specific heat must be positive and finite, got {v} J/(kg K)"
                )
            }
            Self::InvalidCoolantVolume(v) => {
                write!(f, "coolant volume must be positive and finite, got {v} m^3")
            }
            Self::InvalidReferenceSpeed(v) => {
                write!(
                    f,
                    "reference speed must be positive and finite, got {v} rpm"
                )
            }
            Self::InvalidReferenceFlow(v) => {
                write!(f, "film reference mass flow must be positive, got {v} kg/s")
            }
            Self::InvalidReferenceDensity(v) => {
                write!(
                    f,
                    "reference air density must be positive and finite, got {v} kg/m^3"
                )
            }
            Self::InvalidHysteresis(v) => {
                write!(
                    f,
                    "thermostat hysteresis width must be non-negative, got {v} K"
                )
            }
            Self::InvalidThermostatRange(t_open, t_full) => write!(
                f,
                "thermostat full-open temperature {t_full} K must exceed start-to-open \
                 temperature {t_open} K"
            ),
        }
    }
}

impl std::error::Error for ThermalError {}

/// Indices of the thermal state vector, integrated by `Rk4` at the controller tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalState {
    /// Metal temperature `T_m` (K): block, head, liners, pistons.
    pub t_metal_k: f64,
    /// Coolant temperature `T_c` (K); with `coolant_enthalpy_state` the state entry
    /// is the coolant energy (J) instead.
    pub t_coolant_k: f64,
    /// Oil temperature `T_o` (K): sump and galleries.
    pub t_oil_k: f64,
    /// Thermostat wax temperature `T_wax` (K), first-order lag.
    pub t_wax_k: f64,
    /// Exhaust manifold wall temperature `T_w` (K).
    pub t_exhaust_wall_k: f64,
}

/// Average powers over the tick from the heat ledger (W).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LedgerPowers {
    /// Cylinder energy residual `Q_wall` (W): `mdot_f LHV + sum(mdot_in h_in) -
    /// sum(mdot_out h_out) - P_ind`, from the cylinder model per cycle-averaged tick.
    pub q_wall_w: f64,
    /// Friction power `P_fric = FMEP V_d n / (2 * 60)` (W).
    pub p_friction_w: f64,
    /// Water pump shaft power `P_wp` (W), dissipated in the coolant.
    pub p_water_pump_w: f64,
    /// EGR cooler duty `Q_egr` (W), to the coolant.
    pub q_egr_w: f64,
    /// Gas-to-exhaust-wall heat `Q_gw` (W), (W1).
    pub q_gas_to_wall_w: f64,
    /// Charge air cooler duty to the cooling air (W); it raises the radiator air inlet
    /// temperature (A7) and is not a node source.
    pub q_cac_to_air_w: f64,
    /// Turbocharger shaft bearing friction power (W), delivered entirely to the oil
    /// node (design document §6.4 `w_fric_tc` → oil). Zero for engines without a
    /// turbocharger shaft.
    pub p_bearing_friction_w: f64,
}

/// Inputs held over the tick (a zero-order hold whose error is of order `h/tau`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ThermalInputs {
    /// Engine speed (rpm).
    pub n_rpm: f64,
    /// Ambient temperature (K).
    pub t_amb_k: f64,
    /// Ambient air density (kg/m^3).
    pub rho_amb_kg_per_m3: f64,
    /// Fan drive state (dimensionless), clamped into [0, 1].
    pub s_fan: f64,
    /// Ram air volume flow (m^3/s).
    pub ram_air_m3_per_s: f64,
    /// Average ledger powers of the tick (W).
    pub ledger: LedgerPowers,
}

/// Degradation hooks owned by the thermal network; new-engine values are the default.
/// The degradation layer writes them between segments.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalWear {
    /// Radiator fouling: air-side debris and coolant-side scale (K/W).
    pub radiator: Fouling,
    /// Coolant pump flow factor (dimensionless), 1 when new.
    pub k_pump: f64,
    /// Thermostat calibration shift (K), 0 when new.
    pub d_t_open_k: f64,
    /// Fan drive slip (dimensionless), entering `n_fan (1 - s_slip)`, 0 when new.
    pub fan_slip: f64,
    /// Thermostat stuck at this lift in [0, 1] (dimensionless): 0 stuck closed (only the
    /// leak path), 1 stuck fully open; `None` when the valve follows its wax element.
    pub stuck_lift: Option<f64>,
}

impl Default for ThermalWear {
    fn default() -> Self {
        Self {
            radiator: Fouling::default(),
            k_pump: 1.0,
            d_t_open_k: 0.0,
            fan_slip: 0.0,
            stuck_lift: None,
        }
    }
}

/// All heat flows of the network at a state (W): the ledger sources, the radiator,
/// surface and wall losses, and the wall duty booked to the coolant. The energy checks
/// accumulate the sources and the losses with the same integrator as the nodes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeatFlows {
    /// Cylinder wall heat `Q_wall` (W), split by `x_pc` between oil and metal.
    pub q_wall_w: f64,
    /// Friction power `P_fric` (W), split by `x_fo` between oil and metal.
    pub p_friction_w: f64,
    /// Turbocharger bearing friction power (W), to the oil node.
    pub p_bearing_friction_w: f64,
    /// Water pump shaft power `P_wp` (W), to the coolant.
    pub p_water_pump_w: f64,
    /// EGR cooler duty `Q_egr` (W), to the coolant.
    pub q_egr_w: f64,
    /// Gas-to-exhaust-wall heat `Q_gw` (W), to the wall node.
    pub q_gas_to_wall_w: f64,
    /// Charge air cooler duty to the cooling air (W); sets the radiator air inlet.
    pub q_cac_to_air_w: f64,
    /// Radiator duty `Q_rad` (W), coolant to air.
    pub q_rad_w: f64,
    /// Engine surface loss `Q_surf` (W), metal to ambient, (N5).
    pub q_surf_w: f64,
    /// Exhaust wall loss `Q_wa` (W), wall to its sink, (W3).
    pub q_wa_w: f64,
    /// Wall duty booked to the coolant (W); equals `q_wa_w` when the manifold is
    /// water-cooled, else zero.
    pub q_wa_to_coolant_w: f64,
}

/// Wax-element thermostat with a play-operator memory, (N4) and the thermostat
/// section of the design document.
///
/// The lift `y` follows the heating branch from start-to-open `T_open` to fully open
/// `T_full` and returns along a branch shifted down by the hysteresis width `w`:
///
/// ```text
/// xi <- min(max(xi, T_wax), T_wax + w)              committed once per accepted step
/// y = clamp((xi - T_open) / (T_full - T_open), 0, 1)
/// ```
///
/// While `T_wax` rises, `xi = T_wax`: opening starts at `T_open`. While it falls,
/// `xi = T_wax + w`: the valve closes at `T_open - w`. After a reversal, `y` holds
/// until `T_wax` has moved by `w`. Inside an integration step the right-hand side
/// evaluates the clamp with the stage's `T_wax` and the committed `xi`, so the
/// right-hand side is continuous; `xi` is updated only after the step is accepted
/// ([`ThermalNetwork::commit_step`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thermostat {
    /// Start-to-open temperature `T_open` (K).
    pub t_open_k: f64,
    /// Fully open temperature `T_full` (K).
    pub t_full_k: f64,
    /// Hysteresis width `w` (K); half the initial-opening tolerance band (A32).
    pub hysteresis_k: f64,
    /// Leak flow fraction `x_leak` (dimensionless), 0.02 (A33).
    pub leak_fraction: f64,
    /// Wax time constant `tau_wax` (s), 10 s (A25).
    pub tau_wax_s: f64,
}

impl Thermostat {
    /// # Errors
    ///
    /// [`ThermalError::InvalidThermostatRange`] unless both temperatures are positive
    /// and finite with `t_full_k > t_open_k`; [`ThermalError::InvalidTimeConstant`] for
    /// a non-positive or non-finite wax time constant;
    /// [`ThermalError::InvalidLeakFraction`] unless `leak_fraction` lies in [0, 1].
    pub fn new(
        t_open_k: f64,
        t_full_k: f64,
        hysteresis_k: f64,
        leak_fraction: f64,
        tau_wax_s: f64,
    ) -> Result<Self, ThermalError> {
        if !(t_open_k.is_finite() && t_open_k > 0.0)
            || !(t_full_k.is_finite() && t_full_k > t_open_k)
        {
            return Err(ThermalError::InvalidThermostatRange(t_open_k, t_full_k));
        }
        if !(tau_wax_s.is_finite() && tau_wax_s > 0.0) {
            return Err(ThermalError::InvalidTimeConstant(tau_wax_s));
        }
        if !(leak_fraction.is_finite() && (0.0..=1.0).contains(&leak_fraction)) {
            return Err(ThermalError::InvalidLeakFraction(leak_fraction));
        }
        if !(hysteresis_k.is_finite() && hysteresis_k >= 0.0) {
            return Err(ThermalError::InvalidHysteresis(hysteresis_k));
        }
        Ok(Self {
            t_open_k,
            t_full_k,
            hysteresis_k,
            leak_fraction,
            tau_wax_s,
        })
    }

    /// Lift `y` in [0, 1] at wax temperature `t_wax_k` (K) with committed play state
    /// `xi_k` (K), using the struct's temperature bounds.
    #[must_use]
    pub fn lift(&self, t_wax_k: f64, xi_k: f64) -> f64 {
        self.lift_with(t_wax_k, xi_k, self.t_open_k, self.t_full_k)
    }

    /// Lift at explicit temperature bounds; the degradation hook `d_t_open_k` shifts
    /// both bounds without changing the width.
    pub(crate) fn lift_with(&self, t_wax_k: f64, xi_k: f64, t_open_k: f64, t_full_k: f64) -> f64 {
        let xi_eff = xi_k.max(t_wax_k).min(t_wax_k + self.hysteresis_k);
        let y = (xi_eff - t_open_k) / (t_full_k - t_open_k);
        y.clamp(0.0, 1.0)
    }

    /// Commit of the play state after an accepted step: `xi <- min(max(xi, T_wax),
    /// T_wax + w)`.
    #[must_use]
    pub fn update_play(&self, t_wax_k: f64, xi_k: f64) -> f64 {
        xi_k.max(t_wax_k).min(t_wax_k + self.hysteresis_k)
    }

    /// Radiator flow fraction `x_leak + (1 - x_leak) y` of the pump flow at lift `y`
    /// (dimensionless).
    #[must_use]
    pub fn radiator_fraction(&self, y: f64) -> f64 {
        self.leak_fraction + (1.0 - self.leak_fraction) * y
    }
}

/// Construction parameters of the [`ThermalNetwork`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalNetworkParams {
    /// Metal capacity `C_m = phi_m m_dry c_ci` (J/K) (A23).
    pub c_metal_j_per_k: f64,
    /// Coolant capacity `rho cp (V_eng + V_ext)` (J/K) at the node temperature; used
    /// when `coolant_enthalpy_state` is false (A24).
    pub c_coolant_j_per_k: f64,
    /// Oil capacity `rho_o c_o V_o` (J/K) (A15).
    pub c_oil_j_per_k: f64,
    /// Exhaust wall capacity `C_w` (J/K), (W2).
    pub c_wall_j_per_k: f64,
    /// Metal-to-coolant conductance `G_mc` (W/K) (A29).
    pub g_mc_w_per_k: f64,
    /// Metal-to-oil conductance `G_mo` (W/K), 50 W/K (A30).
    pub g_mo_w_per_k: f64,
    /// Oil-to-coolant conductance `G_oc` (W/K) (A29).
    pub g_oc_w_per_k: f64,
    /// Surface-to-ambient conductance `G_sa` (W/K) (A21).
    pub g_sa_w_per_k: f64,
    /// Engine surface emittance (dimensionless) (A20).
    pub emissivity: f64,
    /// Engine envelope area `A_eng` (m^2).
    pub area_engine_m2: f64,
    /// Fraction of cylinder wall heat reaching the oil through the pistons `x_pc`
    /// (dimensionless), 0.10 (A27).
    pub x_pc: f64,
    /// Fraction of friction power going to the oil `x_fo` (dimensionless), 0.5 (A28).
    pub x_fo: f64,
    /// Coolant property model.
    pub coolant: Coolant,
    /// Total coolant volume `V_eng + V_ext` (m^3); needed for the enthalpy state.
    pub coolant_volume_m3: f64,
    /// Hold the coolant node's energy (J) as its state instead of its temperature (K),
    /// for exact conservation when `ρ cp` varies with temperature.
    pub coolant_enthalpy_state: bool,
    /// Radiator core, crossflow with the coolant mixed.
    pub radiator: HeatExchanger,
    /// Specific heat of the cooling air (J/(kg K)), held constant over the tick.
    pub cp_air_j_per_kg_k: f64,
    /// Cooling fan.
    pub fan: Fan,
    /// Water pump; its shaft power enters through the ledger, its flow drives the
    /// radiator.
    pub pump: WaterPump,
    /// Thermostat.
    pub thermostat: Thermostat,
    /// Exhaust manifold wall node.
    pub wall: WallNode,
    /// Water-cooled manifold (Deere 4045TF285 marine variant): the wall's (W3) sink is
    /// the coolant and `Q_wa` is booked to it.
    pub manifold_to_coolant: bool,
}

/// The engine thermal network: an [`OdeSystem`] over the five thermal states, driven
/// by ledger powers and inputs held over the tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThermalNetwork {
    c_metal_j_per_k: f64,
    c_coolant_j_per_k: f64,
    c_oil_j_per_k: f64,
    c_wall_j_per_k: f64,
    g_mc_w_per_k: f64,
    g_mo_w_per_k: f64,
    g_oc_w_per_k: f64,
    g_sa_w_per_k: f64,
    emissivity: f64,
    area_engine_m2: f64,
    x_pc: f64,
    x_fo: f64,
    coolant: Coolant,
    coolant_volume_m3: f64,
    coolant_enthalpy_state: bool,
    radiator: HeatExchanger,
    cp_air_j_per_kg_k: f64,
    fan: Fan,
    pump: WaterPump,
    thermostat: Thermostat,
    wall: WallNode,
    manifold_to_coolant: bool,
    inputs: ThermalInputs,
    wear: ThermalWear,
    /// Committed thermostat play state (K).
    xi_k: f64,
}

impl ThermalNetwork {
    /// Builds the network from `params`, validating every parameter.
    ///
    /// # Errors
    ///
    /// [`ThermalError`] variants for each invalid parameter: capacities and the wall
    /// capacity positive, conductances non-negative, splits and the emissivity in
    /// [0, 1], areas, the air specific heat, the coolant volume and the reference
    /// speeds positive, the thermostat range valid (through [`Thermostat::new`]), and
    /// the wall node's film reference flow positive.
    pub fn new(params: &ThermalNetworkParams) -> Result<Self, ThermalError> {
        let p = params;
        for c in [
            p.c_metal_j_per_k,
            p.c_coolant_j_per_k,
            p.c_oil_j_per_k,
            p.c_wall_j_per_k,
        ] {
            if !(c.is_finite() && c > 0.0) {
                return Err(ThermalError::InvalidCapacity(c));
            }
        }
        for g in [
            p.g_mc_w_per_k,
            p.g_mo_w_per_k,
            p.g_oc_w_per_k,
            p.g_sa_w_per_k,
        ] {
            if !(g.is_finite() && g >= 0.0) {
                return Err(ThermalError::InvalidConductance(g));
            }
        }
        if !(p.emissivity.is_finite() && (0.0..=1.0).contains(&p.emissivity)) {
            return Err(ThermalError::InvalidEmissivity(p.emissivity));
        }
        if !(p.area_engine_m2.is_finite() && p.area_engine_m2 > 0.0) {
            return Err(ThermalError::InvalidArea(p.area_engine_m2));
        }
        for x in [p.x_pc, p.x_fo] {
            if !(x.is_finite() && (0.0..=1.0).contains(&x)) {
                return Err(ThermalError::InvalidSplit(x));
            }
        }
        if !(p.coolant_volume_m3.is_finite() && p.coolant_volume_m3 > 0.0) {
            return Err(ThermalError::InvalidCoolantVolume(p.coolant_volume_m3));
        }
        if !(p.cp_air_j_per_kg_k.is_finite() && p.cp_air_j_per_kg_k > 0.0) {
            return Err(ThermalError::InvalidAirSpecificHeat(p.cp_air_j_per_kg_k));
        }
        if !(p.pump.n_ref_rpm.is_finite() && p.pump.n_ref_rpm > 0.0) {
            return Err(ThermalError::InvalidReferenceSpeed(p.pump.n_ref_rpm));
        }
        if !(p.fan.n_ref_rpm.is_finite() && p.fan.n_ref_rpm > 0.0) {
            return Err(ThermalError::InvalidReferenceSpeed(p.fan.n_ref_rpm));
        }
        if !(p.fan.rho_ref_kg_per_m3.is_finite() && p.fan.rho_ref_kg_per_m3 > 0.0) {
            return Err(ThermalError::InvalidReferenceDensity(
                p.fan.rho_ref_kg_per_m3,
            ));
        }
        if !(p.wall.ha_out_w_per_k.is_finite() && p.wall.ha_out_w_per_k >= 0.0) {
            return Err(ThermalError::InvalidConductance(p.wall.ha_out_w_per_k));
        }
        if !(p.wall.emissivity.is_finite() && (0.0..=1.0).contains(&p.wall.emissivity)) {
            return Err(ThermalError::InvalidEmissivity(p.wall.emissivity));
        }
        if !(p.wall.area_out_m2.is_finite() && p.wall.area_out_m2 > 0.0) {
            return Err(ThermalError::InvalidArea(p.wall.area_out_m2));
        }
        if !(p.wall.gas_side.mdot_ref_kg_per_s.is_finite()
            && p.wall.gas_side.mdot_ref_kg_per_s > 0.0)
        {
            return Err(ThermalError::InvalidReferenceFlow(
                p.wall.gas_side.mdot_ref_kg_per_s,
            ));
        }
        if !(p.wall.gas_side.ha_ref_w_per_k.is_finite() && p.wall.gas_side.ha_ref_w_per_k >= 0.0) {
            return Err(ThermalError::InvalidConductance(
                p.wall.gas_side.ha_ref_w_per_k,
            ));
        }
        let thermostat = Thermostat::new(
            p.thermostat.t_open_k,
            p.thermostat.t_full_k,
            p.thermostat.hysteresis_k,
            p.thermostat.leak_fraction,
            p.thermostat.tau_wax_s,
        )?;
        Ok(Self {
            c_metal_j_per_k: p.c_metal_j_per_k,
            c_coolant_j_per_k: p.c_coolant_j_per_k,
            c_oil_j_per_k: p.c_oil_j_per_k,
            c_wall_j_per_k: p.c_wall_j_per_k,
            g_mc_w_per_k: p.g_mc_w_per_k,
            g_mo_w_per_k: p.g_mo_w_per_k,
            g_oc_w_per_k: p.g_oc_w_per_k,
            g_sa_w_per_k: p.g_sa_w_per_k,
            emissivity: p.emissivity,
            area_engine_m2: p.area_engine_m2,
            x_pc: p.x_pc,
            x_fo: p.x_fo,
            coolant: p.coolant,
            coolant_volume_m3: p.coolant_volume_m3,
            coolant_enthalpy_state: p.coolant_enthalpy_state,
            radiator: p.radiator,
            cp_air_j_per_kg_k: p.cp_air_j_per_kg_k,
            fan: p.fan,
            pump: p.pump,
            thermostat,
            wall: p.wall,
            manifold_to_coolant: p.manifold_to_coolant,
            inputs: ThermalInputs::default(),
            wear: ThermalWear::default(),
            xi_k: f64::NAN,
        })
    }

    /// Replaces the inputs held over the tick.
    pub fn set_inputs(&mut self, inputs: &ThermalInputs) {
        self.inputs = *inputs;
    }

    /// Writes the degradation hooks between segments. Expected domain: `k_pump >= 0`,
    /// `fan_slip` in [0, 1], `d_t_open_k` finite, fouling resistances non-negative;
    /// out-of-domain values propagate as zero duties, never as panics.
    pub fn set_wear(&mut self, wear: &ThermalWear) {
        self.wear = *wear;
    }

    /// Commits the hybrid states after an accepted step: the thermostat play state
    /// from the step's wax temperature `y[3]` (K). Fan-clutch on/off states belong to
    /// the controller design and enter as the `s_fan` input.
    pub fn commit_step(&mut self, y: &[f64]) {
        self.xi_k = self.thermostat.update_play(y[3], self.xi_k);
    }

    /// Steady-state heat rejection to coolant (W), (N6) with the turbocharger bearing
    /// friction, which reaches the coolant through the oil:
    ///
    /// ```text
    /// Q_rad = Q_wall + P_fric + P_wp + P_bearing + Q_egr + Q_wa,wet - Q_surf
    /// ```
    ///
    /// evaluated at state `y`. The splits `x_pc`, `x_fo` and the conductances only move
    /// heat between nodes and do not change (N6). At the mean-value level the cylinder's
    /// wall-heat level is fitted to this quantity (cylinder design, Calibration of
    /// Engine 1).
    #[must_use]
    pub fn heat_rejection_w(&self, y: &[f64]) -> f64 {
        let flows = self.heat_flows_w(y);
        flows.q_wall_w
            + flows.p_friction_w
            + flows.p_water_pump_w
            + self.inputs.ledger.p_bearing_friction_w
            + flows.q_egr_w
            + flows.q_wa_to_coolant_w
            - flows.q_surf_w
    }

    /// Radiator duty `Q_rad` (W) at state `y`: the heat the cooling system must
    /// remove, coolant to air.
    #[must_use]
    pub fn radiator_duty_w(&self, y: &[f64]) -> f64 {
        self.heat_flows_w(y).q_rad_w
    }

    /// All heat flows (W) at state `y`, for the ledger and the energy checks.
    #[must_use]
    pub fn heat_flows_w(&self, y: &[f64]) -> HeatFlows {
        self.heat_flows_with_coolant_temperature_k(y).0
    }

    /// [`ThermalNetwork::heat_flows_w`] together with the coolant temperature (K) the
    /// flows were evaluated at, so a caller that needs both does not invert the
    /// coolant state twice.
    fn heat_flows_with_coolant_temperature_k(&self, y: &[f64]) -> (HeatFlows, f64) {
        let inputs = &self.inputs;
        let wear = &self.wear;
        let t_m = y[0];
        let t_c = self.coolant_temperature_k(y[1]);
        let t_wax = y[3];
        let t_w = y[4];
        let t_amb = inputs.t_amb_k;

        // Coolant pump flow, with the k_pump hook.
        let mdot_pump = wear.k_pump * self.pump.mdot_kg_per_s(inputs.n_rpm);
        // Thermostat lift at the stage's T_wax and the committed play state, with the
        // calibration shift on both bounds.
        let t_open = self.thermostat.t_open_k + wear.d_t_open_k;
        let t_full = self.thermostat.t_full_k + wear.d_t_open_k;
        // Before the first commit the play state is undefined; first contact takes the
        // current wax temperature, which is what the play operator would commit.
        let xi = if self.xi_k.is_nan() { t_wax } else { self.xi_k };
        let lift = match wear.stuck_lift {
            Some(y) => y.clamp(0.0, 1.0),
            None => self.thermostat.lift_with(t_wax, xi, t_open, t_full),
        };
        let mdot_rad = mdot_pump * self.thermostat.radiator_fraction(lift);

        // Fan, with the slip hook on the fan speed.
        let n_fan = inputs.n_rpm.max(0.0) * (1.0 - wear.fan_slip.clamp(0.0, 1.0));
        let mdot_air = self.fan.air_mass_flow_kg_per_s(
            n_fan,
            inputs.s_fan,
            inputs.rho_amb_kg_per_m3,
            inputs.ram_air_m3_per_s.max(0.0),
        );
        // Radiator: coolant mixed (C_max at all normal flows), air unmixed; the air
        // inlet is ambient plus the charge air cooler's heating of the cooling air
        // (A7).
        let c_air = mdot_air * self.cp_air_j_per_kg_k;
        let t_air_in = if c_air > 1.0e-6 {
            t_amb + inputs.ledger.q_cac_to_air_w / c_air
        } else {
            t_amb
        };
        let hot = Inlet {
            mdot_kg_per_s: mdot_rad,
            c_w_per_k: mdot_rad * self.coolant.cp_j_per_kg_k(t_c),
            t_k: t_c,
        };
        let cold = Inlet {
            mdot_kg_per_s: mdot_air,
            c_w_per_k: c_air,
            t_k: t_air_in,
        };
        let q_rad = self.radiator.duty_w(&hot, &cold, &wear.radiator);

        // Engine surface, (N5).
        let t_m2 = t_m * t_m;
        let t_a2 = t_amb * t_amb;
        let q_surf = self.g_sa_w_per_k * (t_m - t_amb)
            + self.emissivity
                * STEFAN_BOLTZMANN_W_PER_M2_K4
                * self.area_engine_m2
                * (t_m2 * t_m2 - t_a2 * t_a2);

        // Exhaust wall to its sink: ambient, or the coolant when water-cooled.
        let sink = if self.manifold_to_coolant { t_c } else { t_amb };
        let q_wa = self.wall.q_wall_to_ambient_w(t_w, sink);
        let q_wa_to_coolant = if self.manifold_to_coolant { q_wa } else { 0.0 };

        (
            HeatFlows {
                q_wall_w: inputs.ledger.q_wall_w,
                p_friction_w: inputs.ledger.p_friction_w,
                p_bearing_friction_w: inputs.ledger.p_bearing_friction_w,
                p_water_pump_w: inputs.ledger.p_water_pump_w,
                q_egr_w: inputs.ledger.q_egr_w,
                q_gas_to_wall_w: inputs.ledger.q_gas_to_wall_w,
                q_cac_to_air_w: inputs.ledger.q_cac_to_air_w,
                q_rad_w: q_rad,
                q_surf_w: q_surf,
                q_wa_w: q_wa,
                q_wa_to_coolant_w: q_wa_to_coolant,
            },
            t_c,
        )
    }

    /// The state vector from temperatures: with `coolant_enthalpy_state` the coolant
    /// entry is the coolant energy `V * energy(T_c)` (J), else the temperature (K).
    #[must_use]
    pub fn state_from(&self, s: &ThermalState) -> [f64; 5] {
        let coolant = if self.coolant_enthalpy_state {
            self.coolant.energy_j_per_m3(s.t_coolant_k) * self.coolant_volume_m3
        } else {
            s.t_coolant_k
        };
        [
            s.t_metal_k,
            coolant,
            s.t_oil_k,
            s.t_wax_k,
            s.t_exhaust_wall_k,
        ]
    }

    /// The steady-state balance of every node at state `y` (design document
    /// plant-assembly section 11): per node the net heat flow `C dT/dt` (W) and the sum of
    /// the magnitudes of its terms `Σ|Q|` (W), in state order metal, coolant, oil, wax,
    /// exhaust wall. The wax node has no capacity; its entry is the lag balance
    /// `τ_wax dT_wax/dt = T_c − T_wax` (K) against `|T_c| + |T_wax|` (K).
    #[must_use]
    pub fn node_balances(&self, y: &[f64]) -> [(f64, f64); 5] {
        let (flows, t_c) = self.heat_flows_with_coolant_temperature_k(y);
        let t_m = y[0];
        let t_o = y[2];
        let t_wax = y[3];
        let q_mc = self.g_mc_w_per_k * (t_m - t_c);
        let q_mo = self.g_mo_w_per_k * (t_m - t_o);
        let q_oc = self.g_oc_w_per_k * (t_o - t_c);
        let wall_m = (1.0 - self.x_pc) * flows.q_wall_w;
        let fric_m = (1.0 - self.x_fo) * flows.p_friction_w;
        let wall_o = self.x_pc * flows.q_wall_w;
        let fric_o = self.x_fo * flows.p_friction_w;
        let bearing = self.inputs.ledger.p_bearing_friction_w;
        [
            (
                wall_m + fric_m - q_mc - q_mo - flows.q_surf_w,
                wall_m.abs() + fric_m.abs() + q_mc.abs() + q_mo.abs() + flows.q_surf_w.abs(),
            ),
            (
                q_mc + q_oc + flows.q_egr_w + flows.p_water_pump_w + flows.q_wa_to_coolant_w
                    - flows.q_rad_w,
                q_mc.abs()
                    + q_oc.abs()
                    + flows.q_egr_w.abs()
                    + flows.p_water_pump_w.abs()
                    + flows.q_wa_to_coolant_w.abs()
                    + flows.q_rad_w.abs(),
            ),
            (
                wall_o + fric_o + bearing + q_mo - q_oc,
                wall_o.abs() + fric_o.abs() + bearing.abs() + q_mo.abs() + q_oc.abs(),
            ),
            (t_c - t_wax, t_c.abs() + t_wax.abs()),
            (
                flows.q_gas_to_wall_w - flows.q_wa_w,
                flows.q_gas_to_wall_w.abs() + flows.q_wa_w.abs(),
            ),
        ]
    }

    /// True when the coolant state entry holds its energy (J) rather than its
    /// temperature (K).
    #[must_use]
    pub fn coolant_enthalpy_state(&self) -> bool {
        self.coolant_enthalpy_state
    }

    /// Temperatures from the state vector; the coolant entry is read as energy (J)
    /// with `coolant_enthalpy_state`, else as temperature (K).
    #[must_use]
    pub fn state_to(&self, y: &[f64]) -> ThermalState {
        ThermalState {
            t_metal_k: y[0],
            t_coolant_k: self.coolant_temperature_k(y[1]),
            t_oil_k: y[2],
            t_wax_k: y[3],
            t_exhaust_wall_k: y[4],
        }
    }

    /// Coolant temperature (K) from the state's coolant entry.
    fn coolant_temperature_k(&self, coolant_state: f64) -> f64 {
        if self.coolant_enthalpy_state {
            self.coolant
                .temperature_from_energy(coolant_state / self.coolant_volume_m3)
        } else {
            coolant_state
        }
    }
}

impl OdeSystem for ThermalNetwork {
    fn dim(&self) -> usize {
        5
    }

    /// The node equations (N1)–(N4), the surface loss (N5) and the wall balance (W2),
    /// with every source from the ledger. In enthalpy mode the coolant entry of `dydt`
    /// is `dH/dt` (W), the same balance.
    fn rhs(&mut self, _t: f64, y: &[f64], dydt: &mut [f64]) {
        let (flows, t_c) = self.heat_flows_with_coolant_temperature_k(y);
        let t_m = y[0];
        let t_o = y[2];
        let t_wax = y[3];

        // (N1) metal.
        dydt[0] = ((1.0 - self.x_pc) * flows.q_wall_w + (1.0 - self.x_fo) * flows.p_friction_w
            - self.g_mc_w_per_k * (t_m - t_c)
            - self.g_mo_w_per_k * (t_m - t_o)
            - flows.q_surf_w)
            / self.c_metal_j_per_k;
        // (N2) coolant: in temperature mode the balance divides by the capacity;
        // with the enthalpy state the coolant entry is energy (J) and its rate of
        // change is the balance itself (W).
        let coolant_balance_w = self.g_mc_w_per_k * (t_m - t_c)
            + self.g_oc_w_per_k * (t_o - t_c)
            + flows.q_egr_w
            + flows.p_water_pump_w
            + flows.q_wa_to_coolant_w
            - flows.q_rad_w;
        dydt[1] = if self.coolant_enthalpy_state {
            coolant_balance_w
        } else {
            coolant_balance_w / self.c_coolant_j_per_k
        };
        // (N3) oil.
        dydt[2] = (self.x_pc * flows.q_wall_w
            + self.x_fo * flows.p_friction_w
            + self.inputs.ledger.p_bearing_friction_w
            + self.g_mo_w_per_k * (t_m - t_o)
            - self.g_oc_w_per_k * (t_o - t_c))
            / self.c_oil_j_per_k;
        // (N4) wax.
        dydt[3] = (t_c - t_wax) / self.thermostat.tau_wax_s;
        // (W2) exhaust wall.
        dydt[4] = (flows.q_gas_to_wall_w - flows.q_wa_w) / self.c_wall_j_per_k;
    }
}
