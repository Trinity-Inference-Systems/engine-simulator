//! Auxiliary models for quantities the plant does not model yet (sensors design, Section
//! 4.2): oil gallery pressure (Q15) and rail pressure (Q16). Both are stand-ins with
//! labelled assumptions, logged in the truth log under `aux.*`.

use esim_plant::Walther;

use crate::error::SensorError;

/// Parameters of the auxiliary models.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AuxSpec {
    /// Oil kinematic viscosity fit points `(ν (m^2/s), T (K))` (the Plus-50 II 40 and
    /// 100 °C values).
    pub oil_visc_points: [(f64, f64); 2],
    /// Gauge oil pressure at the reference point (Pa) (fact `lube.oil_pressure`).
    pub oil_p_ref_pa: f64,
    /// Engine speed at the reference point (rad/s) (rated speed).
    pub oil_n_ref_rad_per_s: f64,
    /// Oil temperature at the reference point (K) (rated full-load minimum).
    pub oil_t_ref_k: f64,
    /// Regulating-valve cap (Pa gauge) (highest normal reading).
    pub oil_p_cap_pa: f64,
    /// Rail pressure lag (s) (Q16).
    pub rail_tau_s: f64,
}

/// The oil gallery pressure stand-in (Q15): `p = min(p_cap, K n ν(T_oil))`, `K` fixed by
/// the reference point.
#[derive(Clone, Copy, Debug)]
pub struct OilPressureModel {
    walther: Walther,
    k: f64,
    cap: f64,
}

impl OilPressureModel {
    /// The model of `spec`.
    ///
    /// # Errors
    ///
    /// [`SensorError::Viscosity`] for a rejected viscosity fit.
    pub fn new(spec: &AuxSpec) -> Result<Self, SensorError> {
        if !(spec.oil_p_ref_pa.is_finite() && spec.oil_p_ref_pa >= 0.0) {
            return Err(SensorError::BadParameter(
                "oil_p_ref_pa must be finite and non-negative".into(),
            ));
        }
        if !(spec.oil_n_ref_rad_per_s.is_finite() && spec.oil_n_ref_rad_per_s > 0.0) {
            return Err(SensorError::BadParameter(
                "oil_n_ref_rad_per_s must be finite and positive".into(),
            ));
        }
        if !(spec.oil_t_ref_k.is_finite() && spec.oil_t_ref_k > 0.0) {
            return Err(SensorError::BadParameter(
                "oil_t_ref_k must be finite and positive".into(),
            ));
        }
        if !(spec.oil_p_cap_pa.is_finite() && spec.oil_p_cap_pa >= 0.0) {
            return Err(SensorError::BadParameter(
                "oil_p_cap_pa must be finite and non-negative".into(),
            ));
        }
        let [(n1, t1), (n2, t2)] = spec.oil_visc_points;
        let walther = Walther::from_two_points(n1, t1, n2, t2)
            .map_err(|e| SensorError::Viscosity(e.to_string()))?;
        let nu_ref = walther.nu_m2_per_s(spec.oil_t_ref_k);
        if !(nu_ref.is_finite() && nu_ref > 0.0) {
            return Err(SensorError::BadParameter(
                "oil viscosity at reference temperature must be finite and positive".into(),
            ));
        }
        let k = spec.oil_p_ref_pa / (spec.oil_n_ref_rad_per_s * nu_ref);
        if !k.is_finite() {
            return Err(SensorError::BadParameter(
                "oil pressure gain must be finite".into(),
            ));
        }
        Ok(Self {
            walther,
            k,
            cap: spec.oil_p_cap_pa,
        })
    }

    /// Gauge oil pressure (Pa) at crank speed `omega` (rad/s), oil temperature `t_oil_k`
    /// (K) and viscosity factor `k_visc` (dimensionless, 1 for sound oil): the leakage
    /// flow through the bearings scales inversely with viscosity, so the pressure below
    /// the cap scales with `k_visc ν(T)`.
    #[must_use]
    pub fn pressure_gauge_pa(&self, omega: f64, t_oil_k: f64, k_visc: f64) -> f64 {
        if !omega.is_finite() || !t_oil_k.is_finite() || !k_visc.is_finite() {
            return 0.0;
        }
        if omega <= 0.0 || t_oil_k <= 0.0 || k_visc <= 0.0 {
            return 0.0;
        }
        let nu = self.walther.nu_m2_per_s(t_oil_k);
        if !nu.is_finite() {
            return if nu.is_sign_positive() { self.cap } else { 0.0 };
        }
        (self.k * omega * k_visc * nu).clamp(0.0, self.cap)
    }
}
