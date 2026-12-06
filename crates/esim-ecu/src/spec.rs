//! The controller's description: input calibration, diagnostics thresholds, reactions and
//! control. Every number comes from a fact or a labelled assumption of the sensors design
//! (Q1–Q35), assembled by the engine build (`esim-run`).

use esim_sensor::ThermistorTable;

use crate::control::ControllerParams;

/// How the controller converts an input pin to a value (sensors design, Section 5.1).
#[derive(Clone, Debug, PartialEq)]
pub enum InputKind {
    /// Thermistor with a pull-up to the ADC reference: `R = R_pu V/(V_ref − V)`, then the
    /// table inverse (K).
    Thermistor {
        /// The curve (the sensor's own, Q1).
        table: ThermistorTable,
        /// Pull-up (Ω) (Q3).
        r_pull_up: f64,
    },
    /// Ratiometric pressure: `p = p_min + (V_corr/V_nom − lo)/span (p_max − p_min)` (Pa),
    /// `V_corr = V V_nom / V_sup,meas` with the supply monitor channel `monitor` (Q11), or
    /// the ADC reference for an internal sensor (`monitor` = `None`).
    Ratiometric {
        /// Low end (Pa).
        p_min: f64,
        /// High end (Pa).
        p_max: f64,
        /// Output at `p_min` as a fraction of the supply.
        lo: f64,
        /// Span as a fraction of the supply.
        span: f64,
        /// Channel index of the supply monitor.
        monitor: Option<usize>,
    },
    /// Throttle potentiometer: `% = (V/V_nom − lo)/span`, as a ratio in [0, 1] (Q30).
    Potentiometer {
        /// Output at 0 as a fraction of the supply.
        lo: f64,
        /// Span as a fraction of the supply.
        span: f64,
        /// Channel index of the supply monitor (for the out-of-range check).
        monitor: usize,
    },
    /// Level input: the pin voltage (V).
    Level,
    /// Monitor divider: the pin voltage divided by `ratio` (V).
    Divider {
        /// Ratio.
        ratio: f64,
    },
}

/// One analog input, in ADC channel order.
#[derive(Clone, Debug, PartialEq)]
pub struct InputCal {
    /// Channel id.
    pub id: String,
    /// SPN of the quantity.
    pub spn: u32,
    /// Conversion.
    pub kind: InputKind,
    /// Input filter time constant (s), 0 for none (Q13).
    pub tau_filter_s: f64,
}

/// Wheel geometry the controller knows (Q14).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedCal {
    /// Crank positions per revolution.
    pub crank_positions: usize,
    /// Crank teeth per revolution (positions less missing).
    pub crank_teeth: usize,
    /// Pump edges per pump revolution (notches plus the extra notch).
    pub pump_edges: usize,
    /// Crank angle of the pump's extra notch after the crank gap (rad).
    pub pump_extra_crank_rad: f64,
    /// Firing order (cylinder numbers), for the crank-segment measurement.
    pub firing_order: [u8; 4],
}

/// Protection option of the scenario (Q24).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protection {
    /// No derate or shutdown.
    None,
    /// Derate only (default).
    Derate,
    /// Derate and the shutdown sequence.
    DerateShutdown,
}

/// Thresholds, timers and reactions of the diagnostics (Sections 5.3–5.6).
#[derive(Clone, Debug, PartialEq)]
pub struct DiagCal {
    /// Thermistor pin limits low, high (V) (Q4).
    pub thermistor_v: (f64, f64),
    /// Ratiometric pin limits low, high (V) (Q6).
    pub ratiometric_v: (f64, f64),
    /// Rail pressure pin limits low, high (V) (Q6, the rail input's own limits).
    pub rail_v: (f64, f64),
    /// Throttle limits as fractions of the supply, low, high (fact, p.174).
    pub throttle_frac: (f64, f64),
    /// Supply monitor limits low, high (V) (facts `ecu.dtc.sensor_supply.*`).
    pub supply_v: (f64, f64),
    /// Coolant slightly, moderately, extremely high (K).
    pub coolant_k: [f64; 3],
    /// MAT slightly, moderately, extremely high (K).
    pub mat_k: [f64; 3],
    /// Fuel temperature moderately, extremely high (K).
    pub fuel_k: [f64; 2],
    /// ECU temperature moderately, extremely high (K).
    pub ecu_k: [f64; 2],
    /// Oil pressure tables, moderately and extremely low: (rad/s, Pa gauge) ascending.
    pub oil_tables: [Vec<(f64, f64)>; 2],
    /// Oil pressure with the engine stopped (Pa) and its time (s) (Q26).
    pub oil_stopped_pa: f64,
    /// BAP range (Pa) and the stopped BAP–MAP difference (Pa), with its time (s) (Q26).
    pub bap_range_pa: (f64, f64),
    /// Stopped BAP–MAP difference (Pa) (Q26).
    pub bap_map_pa: f64,
    /// Time of the stopped checks (s) (Q26).
    pub stopped_check_s: f64,
    /// MAP model difference (Pa), its time (s) and the steadiness limit (1/s) (Q27).
    pub map_model: (f64, f64, f64),
    /// Rail mismatch (Pa) (fact) and its time (s).
    pub rail_mismatch: (f64, f64),
    /// WIF threshold (V) and time (s) (Q17); pin limits low, high (V) (Q6).
    pub wif: (f64, f64),
    /// Battery low (V) and time (s) (Q29).
    pub battery_low: (f64, f64),
    /// Overspeed warning and stop (rad/s) (Q21).
    pub overspeed: (f64, f64),
    /// Pump-reference tolerance (rad crank) (Q14).
    pub pump_ref_tol_rad: f64,
    /// Maturation and healing time (s) (Q19).
    pub mature_s: f64,
    /// Healing time (s) (Q19).
    pub heal_s: f64,
    /// Hysteresis: temperature (K), pressure (Pa), speed fraction (Q19).
    pub hysteresis: (f64, f64, f64),
    /// Running time enabling the level codes (s) (fact `ecu.dtc.enable.running_time`).
    pub run_enable_s: f64,
    /// Defaults: coolant, MAT, fuel temperature (K), BAP (Pa), rail command (Pa).
    pub defaults: Defaults,
    /// Derates (fractions) per reaction group.
    pub derates: Derates,
    /// Derate rate (fraction per second) (Q23).
    pub derate_rate_per_s: f64,
    /// ECU over-temperature speed limit (rad/s) (fact).
    pub speed_limit_rad_per_s: f64,
    /// Shutdown warning lead (s) (fact).
    pub shutdown_lead_s: f64,
    /// Protection option (Q24).
    pub protection: Protection,
}

/// Default values substituted while a code is active.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Defaults {
    /// Coolant (K).
    pub coolant_k: f64,
    /// MAT (K).
    pub mat_k: f64,
    /// Fuel temperature (K) (Q25 for 174.03).
    pub fuel_k: f64,
    /// Barometric pressure (Pa).
    pub bap_pa: f64,
    /// Rail pressure command (Pa).
    pub rail_pa: f64,
}

/// Derate fractions (facts `ecu.derate.*`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Derates {
    /// Coolant 110.16, 110.00.
    pub coolant: (f64, f64),
    /// MAT 105.16, 105.00.
    pub mat: (f64, f64),
    /// Fuel temperature 174.00.
    pub fuel: f64,
    /// Oil pressure 100.18, 100.01.
    pub oil: (f64, f64),
    /// Rail pressure sensor 157.03/.04.
    pub rail: f64,
    /// Water in fuel 97.16.
    pub wif: f64,
    /// Crank position 637.08/.02/.10.
    pub crank: f64,
}

/// Engine-state thresholds (Q20).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StateCal {
    /// Cranking above (rad/s).
    pub cranking_rad_per_s: f64,
    /// Stopped below (rad/s).
    pub stopped_rad_per_s: f64,
    /// Cranking becomes running at or above (rad/s) (fact `ecu.engine_state.running_speed`).
    pub running_rad_per_s: f64,
}

/// Unpublished calibration tables derived from the nominal plant (Q31, Q33).
#[derive(Clone, Debug, PartialEq)]
pub struct EstimatorCal {
    /// Full-load brake torque (rad/s, N m) of the published curve, ascending.
    pub t_full_load: Vec<(f64, f64)>,
    /// Friction torque estimate, motored with accessories (rad/s, N m), ascending (Q31).
    pub t_friction: Vec<(f64, f64)>,
    /// Reference torque (N m) (fact `rating.peak_torque`).
    pub t_ref_n_m: f64,
    /// MAP model grid: speeds (rad/s), fuel fractions of full load, and MAP (Pa) rows
    /// per speed (Q27).
    pub map_model: (Vec<f64>, Vec<f64>, Vec<Vec<f64>>),
    /// Fuel density (kg/m^3) (Q32).
    pub rho_fuel_kg_per_m3: f64,
    /// Temperature of that density (K) (Q32).
    pub rho_fuel_t_ref_k: f64,
    /// Thermal expansion coefficient of the fuel (1/K) with which the controller corrects
    /// the density from the measured fuel temperature (Q32, K4); 0 for a constant density.
    pub rho_fuel_beta_per_k: f64,
}

/// Rail set point stand-in (Q16): `p_lo + (p_hi − p_lo) clamp((n − n_lo)/(n_hi − n_lo)) clamp(q/q_fl)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RailCal {
    /// Set point at low idle (Pa).
    pub p_lo_pa: f64,
    /// Set point at rated (Pa).
    pub p_hi_pa: f64,
    /// Speed of `p_lo` (rad/s).
    pub n_lo_rad_per_s: f64,
    /// Speed of `p_hi` (rad/s).
    pub n_hi_rad_per_s: f64,
}

/// The controller's description.
#[derive(Clone, Debug, PartialEq)]
pub struct EcuSpec {
    /// Base tick (s).
    pub tick_s: f64,
    /// ADC reference (V) and bits (Q10).
    pub adc: (f64, u8),
    /// Nominal sensor supply (V).
    pub v_supply_nominal: f64,
    /// Inputs, in ADC channel order.
    pub inputs: Vec<InputCal>,
    /// Wheels.
    pub speed: SpeedCal,
    /// Engine state.
    pub state: StateCal,
    /// Diagnostics.
    pub diag: DiagCal,
    /// Control law.
    pub control: ControllerParams,
    /// Estimators.
    pub est: EstimatorCal,
    /// Rail set point.
    pub rail: RailCal,
    /// Engine hours (s) and revolutions at the start.
    pub totals_start: (f64, f64),
    /// Running time at the start for runs that start from a steady state (s), `None` to
    /// start `Stopped`.
    pub t_run_start_s: Option<f64>,
    /// Alarm level per code `(SPN, FMI, STOP)` (facts `ecu.dtc.alarm_level`, Q22).
    pub alarm_levels: Vec<(u32, u8, bool)>,
}
