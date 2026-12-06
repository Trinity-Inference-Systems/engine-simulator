//! Turbocharger components: compressor, turbine, wastegate and shaft.
//!
//! This module group implements the turbomachinery of the mean-value plant as specified in
//! `docs/design/turbomachinery.md` (sections 3 to 8 and 12):
//!
//! * a parametric Ellipse compressor map with enthalpy-based work model, forward and backward
//!   causality, extended to surge, reverse flow and beyond choke ([`EllipseCompressor`]);
//! * a beta-line table compressor map for digitized maps behind the same interface
//!   ([`TableCompressor`]);
//! * a nozzle-type turbine with speed-dependent flow coefficients, two efficiency forms, a VGT
//!   effective-area factor and a wastegate ([`Turbine`], [`Wastegate`]);
//! * the turbocharger shaft, `J dω/dt = Tq_t − Tq_c − Tq_f` with viscous bearing friction
//!   ([`Shaft`]);
//! * map scaling from the LiU Diesel 2 base to another engine ([`CompressorScale`],
//!   [`TurbineScale`]).
//!
//! Notation follows the design document: subscript 1 is compressor inlet, 2 compressor outlet,
//! 3 turbine inlet, 4 turbine outlet; `W` mass flow (kg/s), `p` pressure (Pa), `T` temperature
//! (K), `ω` shaft speed (rad/s). Mean-value volumes carry no velocity, so static and total
//! values are taken as equal (assumption A0 of the design document).
//!
//! All transcendental functions go through `libm` so results are deterministic; `f64::sqrt` is
//! IEEE-correctly-rounded. Evaluation allocates nothing; tables allocate at construction only.

mod compressor;
mod compressor_table;
mod scale;
mod shaft;
mod turbine;

pub use compressor::{
    Causality, CharPoint, Compressor, CompressorMap, CompressorOutput, CompressorRegion,
    EllipseCompressor, EllipseParams, SpeedFunctions,
};
pub use compressor_table::{CompressorTableData, TableCompressor};
pub use scale::{CompressorScale, TurbineScale};
pub use shaft::{Shaft, ShaftRate};
pub use turbine::{
    CubicEfficiency, NozzleTurbine, OMEGA_ETA_RAD_PER_S_K05, OMEGA_FLOW_RAD_PER_S_K05,
    QuadraticEfficiency, TableTurbine, TableTurbineData, Turbine, TurbineEfficiency, TurbineMap,
    TurbineOutput, VgtArea, Wastegate,
};

use std::fmt;

use esim_thermo::ThermoError;
use libm::pow;

use crate::volume::GasPoint;

/// Invalid input to a turbomachinery component, a map parameter outside its valid range, or a
/// property inversion that could not be completed.
///
/// Each invalid-input variant carries the rejected value; the [`fmt::Display`] message names
/// the offending quantity. No public method panics on bad input: it returns the matching
/// variant instead.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TurboError {
    /// A parameter is outside its valid range; the name and the value.
    InvalidParameter {
        /// Name of the offending parameter.
        name: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// A table is not strictly monotone in beta.
    NotMonotone {
        /// Index of the speed line whose beta monotonicity failed.
        speed_line: usize,
    },
    /// A table lacks the zero-speed line.
    MissingZeroSpeedLine,
    /// A gas state is non-physical (non-positive pressure or temperature, non-finite value).
    InvalidState {
        /// Name of the offending state quantity.
        name: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// Temperature inversion failed; the wrapped error says which property could not be
    /// reached.
    Thermo(ThermoError),
}

impl fmt::Display for TurboError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidParameter { name, value } => {
                write!(f, "parameter {name} outside its valid range, got {value}")
            }
            Self::NotMonotone { speed_line } => {
                write!(
                    f,
                    "table is not strictly monotone in beta on speed line {speed_line}"
                )
            }
            Self::MissingZeroSpeedLine => write!(f, "table lacks the zero-speed line"),
            Self::InvalidState { name, value } => {
                write!(f, "gas state {name} non-physical, got {value}")
            }
            Self::Thermo(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for TurboError {}

impl From<ThermoError> for TurboError {
    fn from(e: ThermoError) -> Self {
        Self::Thermo(e)
    }
}

/// Reference state of a map's corrected quantities (design document section 3.1).
///
/// Corrected flow and speed use the reference conditions supplied with the map:
///
/// ```text
/// ρR = R1 / R_map        gas-constant ratio (-), 1 when r_map is None
/// θ1 = (T1 / T_ref) · ρR temperature ratio with gas correction (-)
/// δ1 = p1 / p_ref        pressure ratio to reference (-)
/// ```
///
/// LiU Diesel 2 uses `T_ref = 293 K`, `p_ref = 101300 Pa` and no gas correction
/// (`r_map = None`, so `ρR = 1`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapReference {
    /// Reference pressure (Pa); must be positive and finite.
    pub p_ref_pa: f64,
    /// Reference temperature (K); must be positive and finite.
    pub t_ref_k: f64,
    /// Specific gas constant of the map gas (J/(kg K)); `None` disables the gas correction
    /// (`ρR = 1`). When `Some`, must be positive and finite.
    pub r_map_j_per_kg_k: Option<f64>,
}

impl MapReference {
    /// Map reference at `p_ref_pa` (Pa), `t_ref_k` (K) and map-gas constant
    /// `r_map_j_per_kg_k` (J/(kg K)) or `None` for no gas correction.
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] unless the references are positive and finite and the
    /// map gas constant is positive and finite.
    pub fn new(
        p_ref_pa: f64,
        t_ref_k: f64,
        r_map_j_per_kg_k: Option<f64>,
    ) -> Result<Self, TurboError> {
        let r = MapReference {
            p_ref_pa,
            t_ref_k,
            r_map_j_per_kg_k,
        };
        r.validate()?;
        Ok(r)
    }

    pub(crate) fn validate(&self) -> Result<(), TurboError> {
        if !(self.p_ref_pa.is_finite() && self.p_ref_pa > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "map p_ref_pa",
                value: self.p_ref_pa,
            });
        }
        if !(self.t_ref_k.is_finite() && self.t_ref_k > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "map t_ref_k",
                value: self.t_ref_k,
            });
        }
        if let Some(r) = self.r_map_j_per_kg_k
            && !(r.is_finite() && r > 0.0)
        {
            return Err(TurboError::InvalidParameter {
                name: "map r_map_j_per_kg_k",
                value: r,
            });
        }
        Ok(())
    }

    /// Gas-constant ratio `ρR = R1 / R_map`: 1 when no map gas is given, otherwise the ratio
    /// of the stream's gas constant to the map gas constant (dimensionless).
    #[must_use]
    pub fn gas_constant_ratio(&self, r_stream_j_per_kg_k: f64) -> f64 {
        match self.r_map_j_per_kg_k {
            None => 1.0,
            Some(r_map) => r_stream_j_per_kg_k / r_map,
        }
    }
}

/// How isentropic enthalpy differences are computed (design document section 4.6).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IsentropicModel {
    /// Equal entropy with the `esim-thermo` mixture at the stream's burned fraction:
    /// `T2s` solves `s0(T2s) = s0(T1) + R ln(Π)`.
    VariableProperties,
    /// Ideal gas with constant properties (reproduction of LiU Diesel 2):
    /// `Δh_is = cp · T1 · (Π^k − 1)`, `k = (gamma − 1) / gamma`.
    ConstantProperties {
        /// Specific heat at constant pressure (J/(kg K)).
        cp_j_per_kg_k: f64,
        /// Ratio of specific heats (dimensionless), greater than 1.
        gamma: f64,
    },
}

/// Corrected flow from a mass flow: `W̄ = W · sqrt(θ1) / δ1` (kg/s), with `θ1` the gas- and
/// temperature-corrected inlet temperature ratio (dimensionless) and `δ1 = p1 / p_ref`
/// (dimensionless).
#[must_use]
pub fn w_corr_from_w(w_kg_per_s: f64, theta1: f64, delta1: f64) -> f64 {
    w_kg_per_s * theta1.sqrt() / delta1
}

/// Mass flow from a corrected flow: `W = W̄ · δ1 / sqrt(θ1)` (kg/s).
#[must_use]
pub fn w_from_w_corr(w_corr_kg_per_s: f64, theta1: f64, delta1: f64) -> f64 {
    w_corr_kg_per_s * delta1 / theta1.sqrt()
}

/// Corrected speed from shaft speed: `Ω̄ = ω / sqrt(θ1)` (rad/s).
#[must_use]
pub fn omega_corr_from(omega_rad_per_s: f64, theta1: f64) -> f64 {
    omega_rad_per_s / theta1.sqrt()
}

/// Shaft speed from a corrected speed: `ω = Ω̄ · sqrt(θ1)` (rad/s).
#[must_use]
pub fn omega_from_corr(omega_corr_rad_per_s: f64, theta1: f64) -> f64 {
    omega_corr_rad_per_s * theta1.sqrt()
}

/// Cubic Hermite value on `[x0, x1]` with endpoint values `y0`, `y1` and endpoint slopes
/// `m0`, `m1`, at `x`.
pub(crate) fn hermite_eval(x0: f64, x1: f64, y0: f64, y1: f64, m0: f64, m1: f64, x: f64) -> f64 {
    let h = x1 - x0;
    let t = (x - x0) / h;
    let t2 = t * t;
    let t3 = t2 * t;
    let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
    let h10 = t3 - 2.0 * t2 + t;
    let h01 = -2.0 * t3 + 3.0 * t2;
    let h11 = t3 - t2;
    h00 * y0 + h10 * h * m0 + h01 * y1 + h11 * h * m1
}

/// Derivative of [`hermite_eval`] with respect to `x`.
pub(crate) fn hermite_deriv(x0: f64, x1: f64, y0: f64, y1: f64, m0: f64, m1: f64, x: f64) -> f64 {
    let h = x1 - x0;
    let t = (x - x0) / h;
    let dh00 = 6.0 * t * t - 6.0 * t;
    let dh10 = 3.0 * t * t - 4.0 * t + 1.0;
    let dh01 = -6.0 * t * t + 6.0 * t;
    let dh11 = 3.0 * t * t - 2.0 * t;
    (dh00 * y0 + dh01 * y1) / h + dh10 * m0 + dh11 * m1
}

/// Fritsch-Carlson-style monotone slopes for data `(x_j, y_j)`: zero where adjacent secants
/// differ in sign, otherwise the weighted harmonic mean
/// `(w1 + w2) / (w1 / d_{k-1} + w2 / d_k)` with `w1 = 2 h_k + h_{k-1}` and
/// `w2 = h_k + 2 h_{k-1}`; one-sided three-point end slopes limited to the first secant's
/// sign and to three times its size. Writes `x.len()` slopes into `out`. Two-node data gets
/// the single secant at both ends.
///
/// # Panics
///
/// Panics if `x.len() != y.len()`, `x.len() < 2`, or `x` is not strictly increasing — all
/// checked by callers before evaluation.
pub(crate) fn monotone_slopes(x: &[f64], y: &[f64], out: &mut [f64]) {
    let n = x.len();
    debug_assert_eq!(n, y.len());
    debug_assert!(n >= 2);
    // Secants.
    let mut d = vec![0.0f64; n];
    for j in 1..n {
        d[j] = (y[j] - y[j - 1]) / (x[j] - x[j - 1]);
    }
    if n == 2 {
        out[0] = d[1];
        out[1] = d[1];
        return;
    }
    // Interior slopes.
    for k in 1..n - 1 {
        let h_prev = x[k] - x[k - 1];
        let h_next = x[k + 1] - x[k];
        if d[k] * d[k + 1] <= 0.0 {
            out[k] = 0.0;
        } else {
            let w1 = 2.0 * h_next + h_prev;
            let w2 = h_next + 2.0 * h_prev;
            out[k] = (w1 + w2) / (w1 / d[k] + w2 / d[k + 1]);
        }
    }
    // End slopes: three-point one-sided Lagrange derivative, limited to the adjacent
    // secant's sign and three times its size.
    let h0 = x[1] - x[0];
    let h1 = x[2] - x[1];
    let mut m_first = -((2.0 * h0 + h1) / (h0 * (h0 + h1))) * y[0] + ((h0 + h1) / (h0 * h1)) * y[1]
        - (h0 / (h1 * (h0 + h1))) * y[2];
    let d_first = d[1];
    if m_first * d_first <= 0.0 {
        m_first = 0.0;
    } else if m_first.abs() > 3.0 * d_first.abs() {
        m_first = 3.0 * d_first;
    }
    out[0] = m_first;
    let hl = x[n - 1] - x[n - 2];
    let hm = x[n - 2] - x[n - 3];
    let mut m_last = (hl / (hm * (hm + hl))) * y[n - 3] - ((hm + hl) / (hm * hl)) * y[n - 2]
        + ((2.0 * hl + hm) / (hl * (hm + hl))) * y[n - 1];
    let d_last = d[n - 1];
    if m_last * d_last <= 0.0 {
        m_last = 0.0;
    } else if m_last.abs() > 3.0 * d_last.abs() {
        m_last = 3.0 * d_last;
    }
    out[n - 1] = m_last;
}

/// Validates a gas point's pressure, temperature and burned fraction. `side` names which end
/// of the component the point belongs to, so the error message locates the offending value.
pub(crate) fn validate_turbo_point(side: &'static str, p: &GasPoint) -> Result<(), TurboError> {
    if !(p.p_pa.is_finite() && p.p_pa > 0.0) {
        let name = match side {
            "inlet" => "inlet pressure",
            _ => "outlet pressure",
        };
        return Err(TurboError::InvalidState {
            name,
            value: p.p_pa,
        });
    }
    if !(p.t_k.is_finite() && p.t_k > 0.0) {
        let name = match side {
            "inlet" => "inlet temperature",
            _ => "outlet temperature",
        };
        return Err(TurboError::InvalidState { name, value: p.t_k });
    }
    if !(p.f.is_finite() && (0.0..=1.0).contains(&p.f)) {
        let name = match side {
            "inlet" => "inlet burned fraction",
            _ => "outlet burned fraction",
        };
        return Err(TurboError::InvalidState { name, value: p.f });
    }
    Ok(())
}

/// Reverse-flow compressor characteristic `(Π̂, ∂Π̂/∂W̄)` for `w < 0` (design document
/// section 4.2): turbine-like branch up to `u = -W̄ / (K0 W̄_max) <= u_cap`, continued
/// linearly past `u_cap`.
pub(crate) fn reverse_flow_pi(
    w: f64,
    pi_c0: f64,
    k0: f64,
    kt: f64,
    u_cap: f64,
    w_corr_max: f64,
) -> (f64, f64) {
    let u = -w / (k0 * w_corr_max);
    if u <= u_cap {
        let one_minus = 1.0 - u * u;
        let pi = (pi_c0 - 1.0) + pow(one_minus, -1.0 / kt);
        let dpi_dw = -(2.0 * u / kt) * pow(one_minus, -1.0 / kt - 1.0) / (k0 * w_corr_max);
        (pi, dpi_dw)
    } else {
        let uc = u_cap;
        let one_minus = 1.0 - uc * uc;
        let pi_cap = (pi_c0 - 1.0) + pow(one_minus, -1.0 / kt);
        let dpi_cap = (2.0 * uc / kt) * pow(one_minus, -1.0 / kt - 1.0) / (-k0 * w_corr_max);
        let w_cap = -k0 * w_corr_max * uc;
        (pi_cap + dpi_cap * (w - w_cap), dpi_cap)
    }
}

/// Bracketing speed-line index `j` and up-to-four-line Hermite window `(j, a, n_lines)`
/// covering `lines[a..a + n_lines]` for `x` in strictly increasing `lines` (length >= 2).
pub(crate) fn speed_line_window(lines: &[f64], x: f64) -> (usize, usize, usize) {
    let i = lines.len() - 1;
    let j = if x >= lines[i] {
        i - 1
    } else if x <= lines[0] {
        0
    } else {
        let mut k = 0;
        while k < i && lines[k + 1] < x {
            k += 1;
        }
        k
    };
    let a = j.saturating_sub(1).min(i.saturating_sub(3));
    let n_lines = (a + 4).min(i + 1) - a;
    (j, a, n_lines)
}

/// Fixed-weight cubic Hermite endpoint slopes `(m_jl, m_{jl+1})` across an up-to-four-line
/// speed window `xs[..n_lines]`, `ys[..n_lines]` at bracketing interval `[jl, jl + 1]`.
pub(crate) fn window_hermite_slopes(
    xs: &[f64],
    ys: &[f64],
    n_lines: usize,
    jl: usize,
) -> (f64, f64) {
    let mut sec = [0.0f64; 3];
    for k in 0..n_lines.saturating_sub(1) {
        sec[k] = (ys[k + 1] - ys[k]) / (xs[k + 1] - xs[k]);
    }
    let slope_at = |idx: usize| -> f64 {
        if idx == 0 {
            sec[0]
        } else if idx == n_lines - 1 {
            sec[n_lines - 2]
        } else {
            let hl = xs[idx] - xs[idx - 1];
            let hr = xs[idx + 1] - xs[idx];
            (sec[idx - 1] * hr + sec[idx] * hl) / (hl + hr)
        }
    };
    (slope_at(jl), slope_at(jl + 1))
}
