//! Engine 3, the Navistar DT 466 EPA04, on the bench (M7; design document
//! `docs/design/vgt-egr-icp.md`): its ratings from the parameter set, steady operating
//! points with the VGT and EGR valve positions and the injection control pressure system,
//! the calibration of the two variants, the validation against Appendix A and the
//! transient bench with the air-path and ICP controller in the loop.
//!
//! Both registry variants share this module: `navistar-dt466-epa04` (210-225 hp,
//! S300V111) and `navistar-dt466-epa04-245hp` (245-300 hp, S300V110). Each has its own
//! parameter set, calibration overlay and ratings.

pub mod bench;
pub mod calibrate;
pub mod point;
pub mod sensitivity;
pub mod validate;

use std::f64::consts::PI;
use std::path::PathBuf;

use esim_ecu::egr_vgt::{AirPathMaps, SpeedLine};
use esim_plant::IcpParams;

use crate::error::BenchError;
use crate::model::{EngineModel, engine_dir};

/// Variant id of the 210-225 hp ratings.
pub const VARIANT: &str = "navistar-dt466-epa04";
/// Variant id of the 245-300 hp ratings.
pub const VARIANT_245: &str = "navistar-dt466-epa04-245hp";
/// Both variants.
pub const VARIANTS: [&str; 2] = [VARIANT, VARIANT_245];

/// The model directory of engine 3 in the repository.
#[must_use]
pub fn dir() -> PathBuf {
    engine_dir("navistar-dt466")
}

/// Engine 3 in variant `variant`, calibrated.
///
/// # Errors
///
/// As [`EngineModel::load`].
pub fn model(variant: &str) -> Result<EngineModel, BenchError> {
    EngineModel::load(&dir(), variant)
}

/// The two Appendix A full-load points of a rating.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Which {
    /// Rated power at rated speed.
    Rated,
    /// Peak torque at its speed.
    Peak,
}

impl Which {
    /// Both points, rated first.
    pub const BOTH: [Self; 2] = [Self::Rated, Self::Peak];

    /// Index into two-element per-point arrays.
    #[must_use]
    pub fn index(self) -> usize {
        match self {
            Self::Rated => 0,
            Self::Peak => 1,
        }
    }

    /// The point's name in tables.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Rated => "rated",
            Self::Peak => "peak torque",
        }
    }
}

/// One Appendix A rating: its speeds, torques and full-load pressures, in SI. Pressures
/// `p_im` and `p_em` are absolute, `p_icp` gauge; per-point arrays are `[rated, peak]`.
#[derive(Clone, Debug, PartialEq)]
pub struct Rating {
    /// Unit code (`12NPL`).
    pub code: String,
    /// Rated power (W).
    pub power_w: f64,
    /// Speeds of the two points (rad/s).
    pub omega: [f64; 2],
    /// Brake torques of the two points (N m): rated power over rated speed, peak torque.
    pub torque: [f64; 2],
    /// High idle (rad/s).
    pub omega_high_idle: f64,
    /// Low idle (rad/s).
    pub omega_low_idle: f64,
    /// Intake manifold pressure (Pa, absolute).
    pub p_im: [f64; 2],
    /// Its production tolerance (Pa, ±).
    pub p_im_tol: f64,
    /// Exhaust back pressure (Pa, absolute).
    pub p_em: [f64; 2],
    /// Injection control pressure (Pa, gauge).
    pub p_icp: [f64; 2],
    /// Its production tolerance (Pa, ±).
    pub p_icp_tol: f64,
    /// A calibration rating (else held out).
    pub calibration: bool,
}

/// The ratings of `m` in the order of its parameter set (`meta.ratings`).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf, [`BenchError::Derivation`] when the
/// rating list and the vectors disagree in length.
pub fn ratings(m: &EngineModel) -> Result<Vec<Rating>, BenchError> {
    let codes: Vec<String> = m
        .params
        .meta
        .get("ratings")
        .ok_or_else(|| BenchError::Derivation("no meta.ratings".into()))?
        .split(',')
        .map(|s| s.trim().to_string())
        .collect();
    let v = |k: &str| m.v("ratings", k);
    let power = v("power_w")?;
    let w_r = v("omega_rated_rad_per_s")?;
    let w_p = v("omega_peak_rad_per_s")?;
    let tq_p = v("torque_peak_n_m")?;
    let hi = v("omega_high_idle_rad_per_s")?;
    let lo = v("omega_low_idle_rad_per_s")?;
    let im_r = v("p_im_rated_pa")?;
    let im_p = v("p_im_peak_pa")?;
    let im_t = v("p_im_tol_pa")?;
    let em_r = v("p_em_rated_pa")?;
    let em_p = v("p_em_peak_pa")?;
    let icp_r = v("p_icp_rated_pa")?;
    let icp_p = v("p_icp_peak_pa")?;
    let icp_t = v("p_icp_tol_pa")?;
    let cal = v("calibration")?;
    if power.len() != codes.len() || cal.len() != codes.len() {
        return Err(BenchError::Derivation(
            "ratings: vectors and meta.ratings differ in length".into(),
        ));
    }
    Ok(codes
        .into_iter()
        .enumerate()
        .map(|(i, code)| Rating {
            code,
            power_w: power[i],
            omega: [w_r[i], w_p[i]],
            torque: [power[i] / w_r[i], tq_p[i]],
            omega_high_idle: hi[i],
            omega_low_idle: lo[i],
            p_im: [im_r[i], im_p[i]],
            p_im_tol: im_t[i],
            p_em: [em_r[i], em_p[i]],
            p_icp: [icp_r[i], icp_p[i]],
            p_icp_tol: icp_t[i],
            calibration: cal[i] > 0.5,
        })
        .collect())
}

/// The ICP system of `m` (`icp` group; pump displacement and regulator area from the
/// calibration overlay).
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf, [`BenchError::Derivation`] for an
/// invalid parameter.
pub fn icp_params(m: &EngineModel) -> Result<IcpParams, BenchError> {
    let s = |k: &str| m.s("icp", k);
    IcpParams {
        v_m3: s("v_m3")?,
        bulk_modulus_pa: s("bulk_modulus_pa")?,
        d_pump_m3: s("d_pump_m3")?,
        pump_ratio: s("pump_ratio")?,
        p_leak_zero_pa: s("p_leak_zero_pa")?,
        eta_mech: s("eta_mech")?,
        a_ipr_m2: s("a_ipr_m2")?,
        cd: s("cd")?,
        rho_oil_kg_per_m3: s("rho_oil_kg_per_m3")?,
        p_lin_pa: s("p_lin_pa")?,
        p_relief_pa: s("p_relief_pa")?,
        p_relief_span_pa: s("p_relief_span_pa")?,
        a_relief_m2: s("a_relief_m2")?,
        intensification: s("intensification")?,
        vop_pa: s("vop_pa")?,
    }
    .validated()
    .map_err(|e| BenchError::Derivation(e.to_string()))
}

/// Keys of one controller map line in the `controller` group: `<name>_<point>_q0_kg`,
/// `_p0_pa`, `_q1_kg`, `_p1_pa` (two points on the line at each of the two speeds).
fn line_keys(name: &str, which: Which) -> [String; 4] {
    let w = match which {
        Which::Rated => "rated",
        Which::Peak => "peak",
    };
    [
        format!("{name}_{w}_q0_kg"),
        value_key(name, w, 0),
        format!("{name}_{w}_q1_kg"),
        value_key(name, w, 1),
    ]
}

/// The value key of point `j` of line `name` at point `w`: a pressure (`_p<j>_pa`), or the
/// EGR valve position (`_x<j>`, dimensionless).
pub(crate) fn value_key(name: &str, w: &str, j: usize) -> String {
    if name == "egr" {
        format!("{name}_{w}_x{j}")
    } else {
        format!("{name}_{w}_p{j}_pa")
    }
}

/// A line in fuel at both speeds from its two points per speed in `m`.
fn speed_line(m: &EngineModel, name: &str, omega: [f64; 2]) -> Result<SpeedLine, BenchError> {
    let mut a = [0.0; 2];
    let mut b = [0.0; 2];
    let mut limits = [[0.0; 2]; 2];
    for which in Which::BOTH {
        let k = line_keys(name, which);
        let (q0, p0, q1, p1) = (
            m.s("controller", &k[0])?,
            m.s("controller", &k[1])?,
            m.s("controller", &k[2])?,
            m.s("controller", &k[3])?,
        );
        // Peak torque is the low speed.
        let i = 1 - which.index();
        b[i] = if q1 > q0 { (p1 - p0) / (q1 - q0) } else { 0.0 };
        a[i] = p0 - b[i] * q0;
        // The two points are the ends of the calibration ratings' fuel range.
        limits[i] = [q0.min(q1), q0.max(q1)];
    }
    Ok(SpeedLine {
        omega_rad_per_s: omega,
        a,
        b_per_kg: b,
        q_limits_kg: limits,
    })
}

/// The two map speeds of `m` (rad/s), ascending: peak torque, rated.
///
/// # Errors
///
/// As [`ratings`].
pub fn map_speeds(m: &EngineModel) -> Result<[f64; 2], BenchError> {
    let r = ratings(m)?;
    Ok([r[0].omega[1], r[0].omega[0]])
}

/// The controller's target maps of calibrated `m`.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn maps(m: &EngineModel) -> Result<AirPathMaps, BenchError> {
    let w = map_speeds(m)?;
    Ok(AirPathMaps {
        ebp_full_load: speed_line(m, "ebp", w)?,
        icp_full_load: speed_line(m, "icp", w)?,
        egr_full_load: speed_line(m, "egr", w)?,
        icp_no_load: [
            (
                m.s("icp", "omega_low_idle_rad_per_s")?,
                m.s("icp", "p_low_idle_pa")?,
            ),
            (
                m.s("icp", "omega_high_idle_rad_per_s")?,
                m.s("icp", "p_high_idle_pa")?,
            ),
        ],
        part_load_exponent: m.s("controller", "part_load_exponent")?,
        egr_dp_band_pa: m.s("controller", "egr_dp_band_pa")?,
    })
}

/// The full-load fuel (kg per cylinder and cycle) of `rating` at its two points: the
/// published fuel rate of the certification table, from the parameter set.
///
/// # Errors
///
/// [`BenchError::Description`] for a missing leaf.
pub fn full_load_fuel(m: &EngineModel, rating: &Rating) -> Result<[f64; 2], BenchError> {
    let c = rating.code.to_lowercase();
    Ok([
        m.s("controller", &format!("q_rated_{c}_kg"))?,
        m.s("controller", &format!("q_peak_{c}_kg"))?,
    ])
}

/// The controller's full-load fuel curve of `rating` (speed rad/s, fuel kg), ascending:
/// assumption N16 through the two published points: a fraction of the peak-torque fuel
/// at low idle, linear to peak torque and to rated, zero at high idle.
///
/// # Errors
///
/// As [`full_load_fuel`].
pub fn full_load_curve(m: &EngineModel, rating: &Rating) -> Result<Vec<(f64, f64)>, BenchError> {
    let q = full_load_fuel(m, rating)?;
    let frac = m.s("controller", "torque_fraction_low_idle")?;
    Ok(vec![
        (rating.omega_low_idle, frac * q[1]),
        (rating.omega[1], q[1]),
        (rating.omega[0], q[0]),
        (rating.omega_high_idle, 0.0),
    ])
}

/// Converts angular speed from rad/s to rpm.
#[must_use]
pub fn omega_to_rpm(omega: f64) -> f64 {
    omega * 30.0 / PI
}
