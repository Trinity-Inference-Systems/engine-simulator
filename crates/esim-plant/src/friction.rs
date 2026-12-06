//! Engine friction, motoring and accessories: the Chen–Flynn mean effective pressure
//! with an oil-viscosity factor and wear hooks, its calibration from a published
//! motoring power, the smooth low-speed floor, the LiU Diesel 2 polynomial variant,
//! brake-torque bookkeeping, and the fan and water pump.

use libm::{pow, sqrt};
use std::f64::consts::PI;

use crate::liquids::Walther;

/// Errors of the friction constructors and the `a0` calibration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FrictionError {
    /// Speed must be positive and finite (rpm).
    InvalidSpeed(f64),
    /// Displacement must be positive and finite (m^3).
    InvalidDisplacement(f64),
    /// Peak cylinder pressure must be non-negative and finite (Pa).
    InvalidPeakPressure(f64),
    /// Pumping mean effective pressure must be finite (Pa).
    InvalidPumpingLoss(f64),
    /// Motoring power must be finite and not below the accessory power (W).
    InvalidMotoringPower(f64),
    /// Accessory power must be non-negative and finite (W).
    InvalidAccessoryPower(f64),
    /// The low-speed floor must be finite (Pa).
    InvalidFloor(f64),
    /// The floor's smoothing width must be finite and non-negative (Pa).
    InvalidFloorWidth(f64),
    /// `a0` calibration applies to the Chen–Flynn model only.
    NotChenFlynn,
}

impl core::fmt::Display for FrictionError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidSpeed(v) => write!(f, "speed must be positive and finite, got {v} rpm"),
            Self::InvalidDisplacement(v) => {
                write!(f, "displacement must be positive and finite, got {v} m^3")
            }
            Self::InvalidPeakPressure(v) => {
                write!(
                    f,
                    "peak pressure must be non-negative and finite, got {v} Pa"
                )
            }
            Self::InvalidPumpingLoss(v) => {
                write!(
                    f,
                    "pumping mean effective pressure must be finite, got {v} Pa"
                )
            }
            Self::InvalidMotoringPower(v) => {
                write!(
                    f,
                    "motoring power must be finite and at least the accessory power, \
                          got {v} W"
                )
            }
            Self::InvalidAccessoryPower(v) => {
                write!(
                    f,
                    "accessory power must be non-negative and finite, got {v} W"
                )
            }
            Self::InvalidFloor(v) => {
                write!(f, "low-speed floor must be finite, got {v} Pa")
            }
            Self::InvalidFloorWidth(v) => {
                write!(
                    f,
                    "floor smoothing width must be finite and non-negative, got {v} Pa"
                )
            }
            Self::NotChenFlynn => {
                write!(f, "a0 calibration applies to the Chen-Flynn model only")
            }
        }
    }
}

impl std::error::Error for FrictionError {}

/// Chen–Flynn friction mean effective pressure, (F3)–(F4), with the slope coefficients
/// transferred from the Torino 3 L fit through mean piston speed (A37):
///
/// ```text
/// FMEP = k_wear * (a0 + a_p p_max + a_c c_m + a_cc c_m^2) * (nu(T_o) / nu_ref)^n_v
///        + dFMEP_wear                                                              (F3)
/// c_m  = 2 S n / 60                                                               (F4)
/// ```
///
/// The published Torino fit `FMEP [bar] = -0.2679 + 6.177e-4 n - 5.164e-8 n^2 +
/// 0.00584 p_max [bar]` states that only the constant is engine-dependent
/// [src:finesso-2025-heat-release-from-testbed-data Eq. 16]; converted to SI on mean
/// piston speed with the target engine's stroke:
///
/// ```text
/// a_p  = 0.00584                                (Pa/Pa)
/// a_c  = 6.177e-4 * 1e5 * 60 / (2 S)            (Pa per m/s)
/// a_cc = -5.164e-8 * 1e5 * (60 / (2 S))^2       (Pa per (m/s)^2)
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChenFlynn {
    /// Constant term `a0` (Pa); calibrated from a published motoring power.
    pub a0_pa: f64,
    /// Slope on peak cylinder pressure `a_p` (Pa/Pa).
    pub a_p: f64,
    /// Slope on mean piston speed `a_c` (Pa per m/s).
    pub a_c_pa_s_per_m: f64,
    /// Curvature on mean piston speed `a_cc` (Pa per (m/s)^2).
    pub a_cc_pa_s2_per_m2: f64,
    /// Engine stroke `S` (m), for the mean piston speed `c_m = 2 S n / 60`.
    pub stroke_m: f64,
}

impl ChenFlynn {
    /// The transferred slope coefficients at stroke `stroke_m` (m) with `a0 = 0`, to be
    /// calibrated by [`Friction::calibrate_a0`] (A37).
    #[must_use]
    pub fn torino_slopes(stroke_m: f64) -> Self {
        Self {
            a0_pa: 0.0,
            a_p: 0.00584,
            a_c_pa_s_per_m: 6.177e-4 * 1.0e5 * 60.0 / (2.0 * stroke_m),
            a_cc_pa_s2_per_m2: -5.164e-8 * 1.0e5 * pow(60.0 / (2.0 * stroke_m), 2.0),
            stroke_m,
        }
    }

    /// Mean piston speed `c_m = 2 S n / 60` (m/s), (F4).
    #[must_use]
    pub fn mean_piston_speed_m_per_s(&self, n_rpm: f64) -> f64 {
        2.0 * self.stroke_m * n_rpm / 60.0
    }

    /// The viscosity-independent bracket of (F3) (Pa) at speed `n_rpm` (rpm) and peak
    /// pressure `p_max_pa` (Pa): `a0 + a_p p_max + a_c c_m + a_cc c_m^2`.
    #[must_use]
    pub fn base_fmep_pa(&self, n_rpm: f64, p_max_pa: f64) -> f64 {
        let c_m = self.mean_piston_speed_m_per_s(n_rpm.abs());
        self.a0_pa
            + self.a_p * p_max_pa
            + self.a_c_pa_s_per_m * c_m
            + self.a_cc_pa_s2_per_m2 * c_m * c_m
    }
}

/// Friction mean effective pressure of the LiU Diesel 2 model, (F6): a polynomial
/// in the fuel injected per cycle and the speed [src:liu-ekberg-2018-sne-open-mvem-hd-diesel
/// p.4 Eq. 20]:
///
/// ```text
/// FMEP = c_f0 + c_f1 n + c_f2 q_f + c_f3 q_f n                                   (F6)
/// ```
///
/// with `n` the speed (rpm) and `q_f` the fuel per cycle (kg). LiU publishes the
/// coefficients with the fuel in mg per cycle; the struct holds them per kilogram
/// (the published fuel coefficients times 1e6), so the form stays in SI. The M2
/// parameter set of the cylinder design supplies the values; this module owns the
/// form only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiuPolynomial {
    /// Constant term (Pa).
    pub c_f0_pa: f64,
    /// Slope on speed (Pa per rpm).
    pub c_f1_pa_per_rpm: f64,
    /// Slope on fuel per cycle (Pa per kg).
    pub c_f2_pa_per_kg: f64,
    /// Cross slope on fuel and speed (Pa per (kg rpm)).
    pub c_f3_pa_per_kg_rpm: f64,
}

impl LiuPolynomial {
    /// FMEP (Pa) at fuel `q_f_kg` (kg per cycle) and speed `n_rpm` (rpm), (F6).
    #[must_use]
    pub fn fmep_pa(&self, q_f_kg: f64, n_rpm: f64) -> f64 {
        self.c_f0_pa
            + n_rpm * (self.c_f1_pa_per_rpm + q_f_kg * self.c_f3_pa_per_kg_rpm)
            + q_f_kg * self.c_f2_pa_per_kg
    }
}

/// Oil-viscosity correction `(nu(T_o) / nu(T_o,ref))^n_v` of (F3).
///
/// Total friction falls with oil viscosity because the hydrodynamic contacts dominate;
/// valve-train friction rises as the oil thins
/// [src:burke-2011-bath-phd-thermal-lubrication-control p.46–47]. `n_v` = 0.3 (A39),
/// sensitivity 0.13–0.53. Friction scales with kinematic, not dynamic, viscosity (A16).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViscosityCorrection {
    /// The oil's Walther line.
    pub oil: Walther,
    /// Reference oil temperature `T_o,ref` (K); 100 °C for the published friction
    /// measurement (A41).
    pub t_ref_k: f64,
    /// Viscosity exponent `n_v` (dimensionless).
    pub exponent: f64,
}

impl ViscosityCorrection {
    /// The viscosity factor `(nu(T_o) / nu(T_o,ref))^n_v` at `t_oil_k` (K)
    /// (dimensionless).
    #[must_use]
    pub fn factor(&self, t_oil_k: f64) -> f64 {
        pow(
            self.oil.nu_m2_per_s(t_oil_k) / self.oil.nu_m2_per_s(self.t_ref_k),
            self.exponent,
        )
    }
}

/// Friction increase written by the degradation layer between segments. New-engine
/// values are `k_wear = 1`, `d_fmep_pa = 0`, `k_visc = 1`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrictionWear {
    /// Multiplier on the viscosity-corrected FMEP (dimensionless).
    pub k_wear: f64,
    /// Constant addition for boundary friction from worn surfaces (Pa).
    pub d_fmep_pa: f64,
    /// Factor on the oil's kinematic viscosity at every temperature (dimensionless): fuel
    /// dilution or shear thins the oil, `ν → k_visc ν(T_o)` in the Chen–Flynn viscosity
    /// correction; the LiU polynomial does not read viscosity.
    pub k_visc: f64,
}

impl Default for FrictionWear {
    fn default() -> Self {
        Self {
            k_wear: 1.0,
            d_fmep_pa: 0.0,
            k_visc: 1.0,
        }
    }
}

/// A published motoring point for the `a0` calibration, (F5):
///
/// ```text
/// P_mot = (FMEP_mot + PMEP_mot) V_d n / 120 + sum(P_acc,test)                     (F5)
/// a0 = FMEP_mot,pub - (a_p p_max,mot + a_c c_m + a_cc c_m^2)   at T_o = T_o,ref
/// ```
///
/// `p_max,mot` and `PMEP_mot` come from the cylinder model run unfueled at ambient
/// intake pressure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotoringPoint {
    /// Engine speed of the published measurement (rpm).
    pub n_rpm: f64,
    /// Published friction power at that speed (W).
    pub p_motoring_w: f64,
    /// Engine-driven accessories fitted during the test, whose power is subtracted
    /// (A40) (W).
    pub p_accessories_w: f64,
    /// Pumping mean effective pressure of the motored run (Pa).
    pub pmep_pa: f64,
    /// Peak cylinder pressure of the motored run (Pa).
    pub p_max_pa: f64,
    /// Engine displacement (m^3).
    pub v_d_m3: f64,
}

/// The FMEP form of a [`Friction`].
#[derive(Clone, Copy, Debug, PartialEq)]
enum Form {
    /// Chen–Flynn (F3)–(F4) with the oil-viscosity correction.
    ChenFlynn {
        model: ChenFlynn,
        viscosity: ViscosityCorrection,
        /// Kinematic viscosity of the oil at the reference oil temperature (m^2/s),
        /// the denominator of the viscosity factor; constant for a fixed oil line, so
        /// it is computed once at construction instead of on every FMEP evaluation.
        nu_ref_m2_per_s: f64,
    },
    /// The LiU Diesel 2 polynomial (F6), without viscosity correction.
    Liu(LiuPolynomial),
}

/// Engine friction: the Chen–Flynn model with its oil-viscosity correction, or the
/// LiU Diesel 2 polynomial (F6), with the wear hooks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Friction {
    form: Form,
    /// Low-speed floor `fmep_min_pa` (Pa), (F7); `f64::NAN` leaves the floor off.
    floor_pa: f64,
    /// Smoothing width `eps_pa` (Pa) of the floor's smooth max, (F7).
    eps_pa: f64,
}

impl Friction {
    /// Friction model from the Chen–Flynn coefficients and the viscosity correction.
    #[must_use]
    pub fn new(model: ChenFlynn, viscosity: ViscosityCorrection) -> Self {
        let nu_ref_m2_per_s = viscosity.oil.nu_m2_per_s(viscosity.t_ref_k);
        Self {
            form: Form::ChenFlynn {
                model,
                viscosity,
                nu_ref_m2_per_s,
            },
            floor_pa: f64::NAN,
            eps_pa: 0.0,
        }
    }

    /// Friction model from the LiU Diesel 2 polynomial (F6); oil temperature and peak
    /// pressure do not enter.
    #[must_use]
    pub fn liu(polynomial: LiuPolynomial) -> Self {
        Self {
            form: Form::Liu(polynomial),
            floor_pa: f64::NAN,
            eps_pa: 0.0,
        }
    }

    /// The Chen–Flynn coefficients; `None` for the LiU polynomial.
    #[must_use]
    pub fn model(&self) -> Option<&ChenFlynn> {
        match &self.form {
            Form::ChenFlynn { model, .. } => Some(model),
            Form::Liu(_) => None,
        }
    }

    /// The viscosity correction; `None` for the LiU polynomial.
    #[must_use]
    pub fn viscosity(&self) -> Option<&ViscosityCorrection> {
        match &self.form {
            Form::ChenFlynn { viscosity, .. } => Some(viscosity),
            Form::Liu(_) => None,
        }
    }

    /// The LiU polynomial; `None` for the Chen–Flynn model.
    #[must_use]
    pub fn liu_polynomial(&self) -> Option<&LiuPolynomial> {
        match &self.form {
            Form::Liu(poly) => Some(poly),
            Form::ChenFlynn { .. } => None,
        }
    }

    /// The low-speed floor (Pa) and smoothing width (Pa), (F7); `None` when the
    /// floor is off and the model is the bare (F3).
    #[must_use]
    pub fn low_speed_floor(&self) -> Option<(f64, f64)> {
        if self.floor_pa.is_nan() {
            None
        } else {
            Some((self.floor_pa, self.eps_pa))
        }
    }

    /// Sets the low-speed floor: `fmep = smax(fmep_raw, fmep_min)` with the smooth
    /// max (F7). The calibrated `a0` is negative once the cylinder model's motored
    /// `p_max` and `PMEP` are subtracted, so the motored polynomial goes negative
    /// below about 390 rpm; the floor keeps friction dissipative through the
    /// cranking range. `eps_pa` (Pa) smooths the max; 0 is the exact max. Without
    /// this method the behaviour is the bare (F3).
    ///
    /// # Errors
    ///
    /// [`FrictionError::InvalidFloor`] for a non-finite floor;
    /// [`FrictionError::InvalidFloorWidth`] for a non-finite or negative width.
    pub fn with_low_speed_floor(
        mut self,
        fmep_min_pa: f64,
        eps_pa: f64,
    ) -> Result<Self, FrictionError> {
        if !fmep_min_pa.is_finite() {
            return Err(FrictionError::InvalidFloor(fmep_min_pa));
        }
        if !(eps_pa.is_finite() && eps_pa >= 0.0) {
            return Err(FrictionError::InvalidFloorWidth(eps_pa));
        }
        self.floor_pa = fmep_min_pa;
        self.eps_pa = eps_pa;
        Ok(self)
    }

    /// Friction mean effective pressure (Pa) at speed `n_rpm` (rpm), peak pressure
    /// `p_max_pa` (Pa), fuel per cylinder and cycle `q_f_kg` (kg) and oil temperature
    /// `t_oil_k` (K): (F3) for Chen–Flynn, which reads peak pressure and oil
    /// temperature, or (F6) for the LiU polynomial, which reads fuel and speed. The
    /// wear hook scales the base and `d_fmep_pa` adds a constant. With a floor set by
    /// [`Friction::with_low_speed_floor`] the result is the smooth max of (F7) over
    /// that value; without it the bare value.
    #[must_use]
    pub fn fmep_pa(
        &self,
        n_rpm: f64,
        p_max_pa: f64,
        q_f_kg: f64,
        t_oil_k: f64,
        wear: &FrictionWear,
    ) -> f64 {
        let base = match &self.form {
            Form::ChenFlynn {
                model,
                viscosity,
                nu_ref_m2_per_s,
            } => {
                model.base_fmep_pa(n_rpm, p_max_pa)
                    * pow(
                        wear.k_visc * viscosity.oil.nu_m2_per_s(t_oil_k) / nu_ref_m2_per_s,
                        viscosity.exponent,
                    )
            }
            Form::Liu(poly) => poly.fmep_pa(q_f_kg, n_rpm),
        };
        let raw = wear.k_wear * base + wear.d_fmep_pa;
        if self.floor_pa.is_nan() {
            raw
        } else {
            smax(raw, self.floor_pa, self.eps_pa)
        }
    }

    /// Solves `a0` from a published motoring power, (F5), at the calibration oil
    /// temperature `T_o,ref` where the viscosity factor is one.
    ///
    /// # Errors
    ///
    /// [`FrictionError::InvalidSpeed`] for a non-positive or non-finite speed;
    /// [`FrictionError::InvalidDisplacement`] for a non-positive or non-finite
    /// displacement; [`FrictionError::InvalidPeakPressure`] for a negative or
    /// non-finite peak pressure; [`FrictionError::InvalidPumpingLoss`] for a
    /// non-finite pumping loss; [`FrictionError::InvalidAccessoryPower`] for a
    /// negative or non-finite accessory power; and
    /// [`FrictionError::InvalidMotoringPower`] for a non-finite or infeasible motoring
    /// power; [`FrictionError::NotChenFlynn`] for the LiU polynomial, which has no `a0`.
    pub fn calibrate_a0(&mut self, published: &MotoringPoint) -> Result<(), FrictionError> {
        let Form::ChenFlynn { model, .. } = &mut self.form else {
            return Err(FrictionError::NotChenFlynn);
        };
        let p = published;
        if !(p.n_rpm.is_finite() && p.n_rpm > 0.0) {
            return Err(FrictionError::InvalidSpeed(p.n_rpm));
        }
        if !(p.v_d_m3.is_finite() && p.v_d_m3 > 0.0) {
            return Err(FrictionError::InvalidDisplacement(p.v_d_m3));
        }
        if !(p.p_max_pa.is_finite() && p.p_max_pa >= 0.0) {
            return Err(FrictionError::InvalidPeakPressure(p.p_max_pa));
        }
        if !p.pmep_pa.is_finite() {
            return Err(FrictionError::InvalidPumpingLoss(p.pmep_pa));
        }
        if !(p.p_accessories_w.is_finite() && p.p_accessories_w >= 0.0) {
            return Err(FrictionError::InvalidAccessoryPower(p.p_accessories_w));
        }
        if !(p.p_motoring_w.is_finite() && p.p_motoring_w >= p.p_accessories_w) {
            return Err(FrictionError::InvalidMotoringPower(p.p_motoring_w));
        }
        let fmep_pub =
            120.0 * (p.p_motoring_w - p.p_accessories_w) / (p.v_d_m3 * p.n_rpm) - p.pmep_pa;
        let c_m = model.mean_piston_speed_m_per_s(p.n_rpm);
        model.a0_pa = fmep_pub
            - (model.a_p * p.p_max_pa
                + model.a_c_pa_s_per_m * c_m
                + model.a_cc_pa_s2_per_m2 * c_m * c_m);
        Ok(())
    }
}

/// Engine-driven fan: rated power at rated fan speed, with the fan laws
/// [src:doe-2003-improving-fan-system-performance-sourcebook p.8].
///
/// ```text
/// P_fan = P_fan,ref (n_fan / n_fan,ref)^3 (rho_amb / rho_ref) s_fan^3
/// mdot_air = rho_amb [V_dot_fan,ref s_fan (n_fan / n_fan,ref) + ram]
/// ```
///
/// `s_fan` (dimensionless) is the drive state, clamped into [0, 1]: 1 for a direct
/// drive, a clutch command from the controller for on/off fan drives, or a
/// viscous-clutch law when documented. The density factor is the standard fan-law
/// extension (A34). Fan drive slip enters as `n_fan (1 - s_slip)` through the caller.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fan {
    /// Rated fan power at rated fan speed (W).
    pub p_ref_w: f64,
    /// Rated fan speed (rpm).
    pub n_ref_rpm: f64,
    /// Rated fan volume flow at the reference air density (m^3/s).
    pub vdot_ref_m3_per_s: f64,
    /// Reference air density (kg/m^3).
    pub rho_ref_kg_per_m3: f64,
    /// Fan speed over engine speed (dimensionless); 1 for a direct drive.
    pub drive_ratio: f64,
}

impl Fan {
    /// Fan shaft power (W) at engine speed `n_engine_rpm` (rpm), drive state `s_fan`
    /// and ambient density `rho_amb` (kg/m^3).
    #[must_use]
    pub fn power_w(&self, n_engine_rpm: f64, s_fan: f64, rho_amb: f64) -> f64 {
        let s = clamp01(s_fan);
        let speed_ratio = self.drive_ratio * n_engine_rpm.max(0.0) / self.n_ref_rpm;
        self.p_ref_w * speed_ratio.powi(3) * (rho_amb / self.rho_ref_kg_per_m3) * s.powi(3)
    }

    /// Cooling-air mass flow (kg/s) at engine speed `n_engine_rpm` (rpm), drive state
    /// `s_fan`, ambient density `rho_amb` (kg/m^3) and ram volume flow `ram_m3_per_s`
    /// (m^3/s).
    #[must_use]
    pub fn air_mass_flow_kg_per_s(
        &self,
        n_engine_rpm: f64,
        s_fan: f64,
        rho_amb: f64,
        ram_m3_per_s: f64,
    ) -> f64 {
        let s = clamp01(s_fan);
        rho_amb
            * (self.vdot_ref_m3_per_s * s * self.drive_ratio * n_engine_rpm.max(0.0)
                / self.n_ref_rpm
                + ram_m3_per_s.max(0.0))
    }
}

/// Engine water pump: flow linear in speed, shaft power by the affinity cube law.
///
/// `P_wp,ref = dp_ref V_dot_ref / eta_wp` with `dp_ref` = 100 kPa and `eta_wp` = 0.5
/// (A31). The degradation hook `k_pump` scales the flow outside this struct; the shaft
/// power does not carry it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaterPump {
    /// Coolant mass flow at the reference speed (kg/s).
    pub mdot_ref_kg_per_s: f64,
    /// Reference speed (rpm).
    pub n_ref_rpm: f64,
    /// Shaft power at the reference speed (W).
    pub p_ref_w: f64,
}

impl WaterPump {
    /// Coolant mass flow (kg/s) at engine speed `n_rpm` (rpm), without the `k_pump`
    /// degradation hook.
    #[must_use]
    pub fn mdot_kg_per_s(&self, n_rpm: f64) -> f64 {
        self.mdot_ref_kg_per_s * n_rpm.max(0.0) / self.n_ref_rpm
    }

    /// Shaft power (W) at engine speed `n_rpm` (rpm), the affinity cube law.
    #[must_use]
    pub fn power_w(&self, n_rpm: f64) -> f64 {
        let ratio = n_rpm.max(0.0) / self.n_ref_rpm;
        self.p_ref_w * ratio.powi(3)
    }
}

/// Brake torque (N·m) for a four-stroke engine, (F1):
///
/// ```text
/// T_brake = V_d / (4 pi) * (IMEP_g - PMEP - FMEP) - sum(T_acc)
/// ```
///
/// `v_d_m3` (m^3) is the total displacement, the mean effective pressures in Pa, and
/// `sum_t_acc_nm` (N·m) the sum of the accessory torques `P_acc / omega`.
#[must_use]
pub fn brake_torque_nm(
    v_d_m3: f64,
    imep_g_pa: f64,
    pmep_pa: f64,
    fmep_pa: f64,
    sum_t_acc_nm: f64,
) -> f64 {
    v_d_m3 / (4.0 * PI) * (imep_g_pa - pmep_pa - fmep_pa) - sum_t_acc_nm
}

/// Shaft power (W) from a mean effective pressure, (F2): `P = MEP * V_d * n / 120`.
#[must_use]
pub fn power_from_mep_w(mep_pa: f64, v_d_m3: f64, n_rpm: f64) -> f64 {
    mep_pa * v_d_m3 * n_rpm / 120.0
}

/// Angular velocity (rad/s) at speed `n_rpm` (rpm): `omega = 2 pi n / 60`.
#[must_use]
pub fn omega_rad_per_s(n_rpm: f64) -> f64 {
    2.0 * PI * n_rpm / 60.0
}

/// The smooth max of (F7): `smax(x, m) = (x + m + sqrt((x − m)² + eps²)) / 2`,
/// continuous in value and slope; as `eps` → 0 it is the exact max.
fn smax(x: f64, m: f64, eps: f64) -> f64 {
    (x + m + sqrt((x - m) * (x - m) + eps * eps)) / 2.0
}

/// Clamps a drive state into [0, 1].
fn clamp01(x: f64) -> f64 {
    x.clamp(0.0, 1.0)
}
