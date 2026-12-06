//! Brake torque, crankshaft dynamics and the load models of the plant
//! ([design document](../../../docs/design/cylinder-and-crankshaft.md), "Brake torque
//! and crankshaft" and "Load models").
//!
//! The assembly's crank equation `J dω/dt = Tq_ind − Tq_f − Tq_acc − Tq_load` with the
//! smooth standstill factor `s(ω) = tanh(ω/ω_ε)`: above the regularization band the
//! forms equal the thermal design's brake torque, and near standstill friction, pumping
//! and accessory torques fall to zero smoothly instead of driving the crank backwards.
//! The crankshaft speed `ω` is one state of the air-path vector (`mode = "free"`) or an
//! input (`mode = "speed"`).

use libm::{cos, pow, sin, tanh};
use std::f64::consts::PI;

/// Standard gravity (m/s^2), for the vehicle road-load placeholder.
pub const GRAVITY_M_PER_S2: f64 = 9.80665;

/// Standstill regularization speed `ω_ε` (rad/s), (K17): 2 rad/s. Above 20 rad/s
/// (190 rpm) `s(ω) = 1` to 4e-9; the bank carries the same value in
/// [`crate::CylinderParams::omega_eps_rad_per_s`] so that (X2) closes at every speed.
pub const OMEGA_EPS_RAD_PER_S: f64 = 2.0;

/// The crankshaft: total engine inertia and the standstill regularization speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crankshaft {
    /// Engine (flywheel plus crank, damper, gears and reduced reciprocating masses)
    /// inertia (kg m^2).
    pub j_kg_m2: f64,
    /// Standstill regularization speed `ω_ε` (rad/s), (M1)/(K17).
    pub omega_eps_rad_per_s: f64,
}

/// The four torques at the crank (N·m): indicated (net of pumping), friction,
/// accessories and load. Positive `ind` drives the crank; the other three brake it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrankTorques {
    /// Net indicated torque `Tq_ind`, (M1).
    pub ind: f64,
    /// Friction torque `Tq_f` from the friction mean effective pressure.
    pub fric: f64,
    /// Accessory torque `Tq_acc`.
    pub acc: f64,
    /// Load torque `Tq_load` from the load model.
    pub load: f64,
}

impl Crankshaft {
    /// Friction torque (N·m) from the friction mean effective pressure (Pa) with the
    /// smooth sign (M1): `V_d / (4π) · FMEP · s(ω)`, subtracted from the crank equation.
    /// It vanishes smoothly at standstill and opposes the motion at any sign of `ω`.
    #[must_use]
    pub fn friction_torque_n_m(&self, v_d_m3: f64, fmep_pa: f64, omega: f64) -> f64 {
        v_d_m3 / (4.0 * PI) * fmep_pa * tanh(omega / self.omega_eps_rad_per_s)
    }

    /// Accessory torque (N·m) from the accessory power (W):
    /// `Σ P_acc ω / (ω² + ω_ε²)`, which stays finite as `ω → 0` and opposes the motion.
    #[must_use]
    pub fn accessory_torque_n_m(&self, p_acc_w: f64, omega: f64) -> f64 {
        p_acc_w * omega / (omega * omega + self.omega_eps_rad_per_s.powi(2))
    }

    /// Brake torque (N·m), (M1): `Tq_b = Tq_ind − Tq_f − Tq_acc`.
    #[must_use]
    pub fn brake_torque_n_m(&self, tq: &CrankTorques) -> f64 {
        tq.ind - tq.fric - tq.acc
    }

    /// `dω/dt` of (M2) and the four ledger powers (W): with `J_tot = j_kg_m2 +
    /// j_load_kg_m2`, `dω/dt = (Tq_ind − Tq_f − Tq_acc − Tq_load)/J_tot` and
    /// `w_x = Tq_x ω`. The kinetic energy `½ J_tot ω²` closes with the integrated
    /// `w_ind − w_fric − w_acc − w_load`.
    #[must_use]
    pub fn rate(&self, omega: f64, tq: &CrankTorques, j_load_kg_m2: f64) -> (f64, [f64; 4]) {
        let j_tot = self.j_kg_m2 + j_load_kg_m2;
        let tq_net = tq.ind - tq.fric - tq.acc - tq.load;
        (
            tq_net / j_tot,
            [
                tq.ind * omega,
                tq.fric * omega,
                tq.acc * omega,
                tq.load * omega,
            ],
        )
    }
}

/// Inputs of one load evaluation, held over the tick unless stated.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoadInputs {
    /// Speed setpoint (rad/s), for the speed-controlled dynamometer.
    pub omega_set: f64,
    /// Commanded torque (N·m), for the torque-controlled dynamometer.
    pub tq_cmd_n_m: f64,
    /// Electrical power demand (W), for the constant-power load.
    pub p_el_w: f64,
    /// Road grade (rad), for the vehicle placeholder.
    pub grade_rad: f64,
}

/// Vehicle road-load placeholder: a rigid driveline with the clutch closed; the vehicle
/// design replaces it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleLoad {
    /// Vehicle mass (kg).
    pub m_kg: f64,
    /// Rolling-resistance coefficient (dimensionless).
    pub c_rr: f64,
    /// Drag area `C_d A` (m^2).
    pub cd_a_m2: f64,
    /// Wheel radius (m).
    pub r_wheel_m: f64,
    /// Gearbox ratio (dimensionless).
    pub i_gear: f64,
    /// Final-drive ratio (dimensionless).
    pub i_axle: f64,
    /// Driveline efficiency (dimensionless): divide in traction, multiply in overrun.
    pub eta_drive: f64,
    /// Wheel and driveline inertia referred to the wheels (kg m^2).
    pub j_wheel_kg_m2: f64,
}

/// A load on the crankshaft, per scenario.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Load {
    /// Speed imposed: `ω(t)` prescribed, brake torque reported; no load torque.
    SpeedImposed,
    /// Dynamometer, speed controlled: `u = K_p (ω − ω_set) + K_i ξ`,
    /// `Tq_load = sat(u)`, `dξ/dt = (ω − ω_set) + (sat(u) − u)/(K_i τ_aw)`.
    DynoSpeed {
        /// Proportional gain (N·m per rad/s).
        k_p: f64,
        /// Integral gain (N·m per rad).
        k_i: f64,
        /// Anti-windup time constant (s).
        tau_aw_s: f64,
        /// Torque limit (N·m).
        tq_max_n_m: f64,
        /// Absorbing machine: `Tq_max (1 + tanh((2u − Tq_max)/Tq_max))/2`, which stays
        /// in `[0, Tq_max]`; false is the four-quadrant `Tq_max tanh(u/Tq_max)`.
        absorbing: bool,
        /// Dynamometer inertia (kg m^2), added to the crank.
        j_kg_m2: f64,
    },
    /// Dynamometer, torque controlled: `Tq_load = Tq_set(t) s(ω)`, the prescribed torque
    /// with the standstill factor `s(ω) = tanh(ω/ω_ε)` of (M1), so that a resisting
    /// torque falls to zero at rest instead of driving the crank backwards.
    DynoTorque {
        /// Dynamometer inertia (kg m^2).
        j_kg_m2: f64,
    },
    /// Propeller or fan law: `Tq_load = k_i ω^(i−1)` for `ω ≥ 0`, with
    /// `k_i = Tq_ref / ω_ref^(i−1)`; `i` = 3 for a ship propeller, above 3 for wave
    /// making.
    PowerLaw {
        /// Exponent `i` (dimensionless).
        exponent: f64,
        /// Reference torque (N·m).
        tq_ref_n_m: f64,
        /// Reference speed (rad/s).
        omega_ref: f64,
        /// Driven-machine inertia (kg m^2).
        j_kg_m2: f64,
    },
    /// Constant electrical power: `Tq_load = P_el ω / (η_gen (ω² + ω_ε²))`, for
    /// generator sets under isochronous governing.
    ConstantPower {
        /// Generator efficiency (dimensionless).
        eta_gen: f64,
        /// Generator inertia (kg m^2).
        j_kg_m2: f64,
    },
    /// Vehicle road load (placeholder).
    Vehicle(VehicleLoad),
}

/// The saturated control torque `sat(u)`: the four-quadrant `Tq_max tanh(u/Tq_max)`, or
/// for an absorbing machine `Tq_max (1 + tanh((2u − Tq_max)/Tq_max))/2`, which stays in
/// `[0, Tq_max]`.
fn saturate(u: f64, tq_max: f64, absorbing: bool) -> f64 {
    if absorbing {
        tq_max * (1.0 + tanh((2.0 * u - tq_max) / tq_max)) / 2.0
    } else {
        tq_max * tanh(u / tq_max)
    }
}

impl Load {
    /// Load torque (N·m) and, for [`Load::DynoSpeed`], the integrator rate `dξ/dt`
    /// (rad/s), at crank speed `omega` (rad/s), integral state `xi` (rad) and inputs
    /// `u`. Ambient air density `rho_amb` (kg/m^3) enters only the vehicle road load.
    #[must_use]
    pub fn torque(&self, omega: f64, xi: f64, u: &LoadInputs, rho_amb: f64) -> (f64, f64) {
        match self {
            Self::SpeedImposed => (0.0, 0.0),
            Self::DynoSpeed {
                k_p,
                k_i,
                tau_aw_s,
                tq_max_n_m,
                absorbing,
                ..
            } => {
                let ctrl = k_p * (omega - u.omega_set) + k_i * xi;
                let sat = saturate(ctrl, *tq_max_n_m, *absorbing);
                let dxi = (omega - u.omega_set) + (sat - ctrl) / (k_i * tau_aw_s);
                (sat, dxi)
            }
            Self::DynoTorque { .. } => (u.tq_cmd_n_m * tanh(omega / OMEGA_EPS_RAD_PER_S), 0.0),
            Self::PowerLaw {
                exponent,
                tq_ref_n_m,
                omega_ref,
                ..
            } => {
                if omega < 0.0 {
                    return (0.0, 0.0);
                }
                let k = tq_ref_n_m / pow(*omega_ref, *exponent - 1.0);
                (k * pow(omega, *exponent - 1.0), 0.0)
            }
            Self::ConstantPower { eta_gen, .. } => {
                let we = OMEGA_EPS_RAD_PER_S;
                (
                    u.p_el_w * omega / (eta_gen * (omega * omega + we * we)),
                    0.0,
                )
            }
            Self::Vehicle(v) => {
                let ratio = v.i_gear * v.i_axle;
                let v_wheel = omega * v.r_wheel_m / ratio;
                // Rolling resistance opposes motion and vanishes smoothly at standstill;
                // aerodynamic drag is signed (v|v|); only road grade acts independently of motion.
                let roll_sign = libm::tanh(omega / OMEGA_EPS_RAD_PER_S);
                let f_road = v.m_kg
                    * GRAVITY_M_PER_S2
                    * (v.c_rr * cos(u.grade_rad) * roll_sign + sin(u.grade_rad))
                    + 0.5 * rho_amb * v.cd_a_m2 * v_wheel * v_wheel.abs();
                // η_d^±1: divide in traction, multiply in overrun (sign of F_road).
                let eta = if f_road * omega >= 0.0 {
                    v.eta_drive
                } else {
                    1.0 / v.eta_drive
                };
                (v.r_wheel_m * f_road / (ratio * eta), 0.0)
            }
        }
    }

    /// The load's inertia `J_load` (kg m^2) referred to the crank.
    #[must_use]
    pub fn inertia_kg_m2(&self) -> f64 {
        match self {
            Self::SpeedImposed => 0.0,
            Self::DynoSpeed { j_kg_m2, .. } => *j_kg_m2,
            Self::DynoTorque { j_kg_m2 } => *j_kg_m2,
            Self::PowerLaw { j_kg_m2, .. } => *j_kg_m2,
            Self::ConstantPower { j_kg_m2, .. } => *j_kg_m2,
            Self::Vehicle(v) => {
                let ratio = v.i_gear * v.i_axle;
                (v.m_kg * v.r_wheel_m * v.r_wheel_m + v.j_wheel_kg_m2) / (ratio * ratio)
            }
        }
    }
}
