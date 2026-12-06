//! Parametric Ellipse compressor map with enthalpy-based work model (design document
//! section 4), forward and backward causality, and the component that couples it to the
//! plant volumes (section 4.7).
//!
//! Maps use corrected flow and speed with reference conditions supplied with the map
//! (section 3.1):
//!
//! ```text
//! ρR = R1 / R_map        gas-constant ratio (-)
//! θ1 = (T1 / T_ref) · ρR temperature ratio with gas correction (-)
//! δ1 = p1 / p_ref        pressure ratio to reference (-)
//! W̄  = W · sqrt(θ1) / δ1 corrected flow (kg/s)
//! Ω̄  = ω / sqrt(θ1)      corrected speed (rad/s)
//! n  = Ω̄ / Ω̄_max        normalized corrected speed (-)
//! ```

use libm::{atan, exp, log, pow};

use crate::turbo::{
    CompressorScale, IsentropicModel, MapReference, TableCompressor, TurboError, reverse_flow_pi,
    validate_turbo_point,
};

use crate::volume::{GasPoint, Stream, VolumeRate};
use esim_thermo::WorkingGas;

/// Where a compressor operating point lies (design document sections 4.2 and 8).
///
/// `SurgeLinear` is the invented forward branch above the zero-slope line: forward mode is a
/// quasi-static model and cannot represent surge cycles; the branch exists only so that the
/// function is defined during fast transients. `AboveMapSpeed` flags `n > 1`, where the speed
/// functions are extrapolated to `n_valid` (overspeed studies only).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompressorRegion {
    /// Reverse flow, `W̄ < 0`: the compressor acts as a poor turbine.
    Reverse,
    /// Unstable branch, `0 ≤ W̄ < W̄_ZS`: pressure build-up cubic from `Π_c0` to `Π_ZS`.
    Unstable,
    /// Ellipse region, `W̄_ZS ≤ W̄ ≤ W̄_sw`: the superellipse speed line solved for pressure
    /// ratio.
    Ellipse,
    /// Beyond choke, `W̄ > W̄_sw`: exponential decay to zero pressure ratio.
    BeyondChoke,
    /// Forward mode above the zero-slope line, `Π > Π_ZS`: linear branch with no physical
    /// meaning, defined only to keep the function continuous.
    SurgeLinear,
    /// Normalized corrected speed `n > 1`: speed functions extrapolated, overspeed only.
    AboveMapSpeed,
}

/// Corrected characteristic evaluated at one point (design document section 12).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CharPoint {
    /// Pressure build-up `Π̂` (dimensionless) in backward mode, or the given `Π` in forward
    /// mode.
    pub pi: f64,
    /// Corrected flow `W̄` (kg/s).
    pub w_corr_kg_per_s: f64,
    /// Slope `∂Π̂/∂W̄` (s/kg), for Jacobians.
    pub dpi_dw_s_per_kg: f64,
    /// Corrected Euler work `e` (J/kg) and `e/Ω̄` (J s/(kg rad)); for a table map, the
    /// corrected actual work `Δh̄` and its speed quotient.
    pub e_j_per_kg: f64,
    /// Corrected work per unit corrected speed `e/Ω̄` (J s/(kg rad)); finite at `ω = 0`.
    pub e_per_speed: f64,
    /// Region the operating point lies in.
    pub region: CompressorRegion,
}

/// Speed-function coefficients of the parametric model, plain data built by the parameter
/// build (design document sections 4.1 and 13).
///
/// Units are SI; the coefficient names follow the design document (`C_Wch1..4`, `C_Πch1..3`,
/// `C_Wzs1..2`, `C_Πzs1..2`, `C_cur1..3`, `C_b1..2`, `C_a1..3`, `C_loss`, `Γ`, `K0`, `Kt`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipseParams {
    /// Maximum map corrected flow `W̄_max` (kg/s); positive.
    pub w_corr_max_kg_per_s: f64,
    /// Maximum map pressure ratio `Π_max` (dimensionless); greater than 1.
    pub pi_max: f64,
    /// Maximum map corrected speed `Ω̄_max` (rad/s); positive. LiU Diesel 2: 122992.56 rpm,
    /// i.e. 12879.75 rad/s.
    pub omega_corr_max_rad_per_s: f64,
    /// Choke-line flow coefficients `C_Wch1..4` (dimensionless).
    pub c_wch: [f64; 4],
    /// Choke-line pressure-ratio coefficients `C_Πch1..3` (dimensionless).
    pub c_pich: [f64; 3],
    /// Zero-slope-line flow coefficients `C_Wzs1..2` (kg/s and dimensionless exponent).
    pub c_wzs: [f64; 2],
    /// Zero-slope-line pressure-ratio coefficients `C_Πzs1..2` (dimensionless).
    pub c_pizs: [f64; 2],
    /// Ellipse-exponent coefficients `C_cur1..3` (dimensionless).
    pub c_cur: [f64; 3],
    /// Surge property `Γ = (Π_max − Π_min)/(Π_max − 1)` (dimensionless); CPgui fixes 0.5.
    pub gamma_surge: f64,
    /// Reverse-flow exponent `Kt` (dimensionless); CPgui rule of thumb 2.
    pub k_reverse_t: f64,
    /// Reverse-flow scale `K0` (dimensionless); CPgui rule of thumb 0.3.
    pub k_reverse_0: f64,
    /// Switch point of the beyond-choke region, as a fraction of the ellipse chord
    /// (dimensionless); design choice 0.99.
    pub x_sw: f64,
    /// Cap of the reverse-flow branch `u_cap` (dimensionless), where the vertical asymptote
    /// is cut and continued linearly; design choice 0.95.
    pub u_cap: f64,
    /// Maximum isentropic enthalpy rise `Δh_max` (J/kg); positive.
    pub delta_h_max_j_per_kg: f64,
    /// Euler-work coefficients `C_b1..2` (dimensionless).
    pub c_b: [f64; 2],
    /// Disc-friction and recirculation coefficients `C_a1..3` (dimensionless).
    pub c_a: [f64; 3],
    /// Loss scale `C_loss` (dimensionless); non-negative.
    pub c_loss: f64,
    /// Reference air density `ρ_ref` of the loss term (kg/m^3); LiU Diesel 2 uses the
    /// constant 1.18902 so that `Δh̄` stays a function of corrected quantities only.
    pub rho_ref_kg_per_m3: f64,
    /// Impeller diameter `D2` (m); positive. Also the default Moore-Greitzer duct diameter.
    pub d2_m: f64,
}

/// Speed-line functions of the parametric model at one normalized corrected speed
/// (design document section 4.1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedFunctions {
    /// Choke-line flow `W̄_Ch` (kg/s).
    pub w_ch_kg_per_s: f64,
    /// Choke-line pressure ratio `Π_Ch` (dimensionless).
    pub pi_ch: f64,
    /// Zero-slope-line flow `W̄_ZS` (kg/s).
    pub w_zs_kg_per_s: f64,
    /// Zero-slope-line pressure ratio `Π_ZS` (dimensionless).
    pub pi_zs: f64,
    /// Ellipse exponent `CUR` (dimensionless).
    pub cur: f64,
    /// Pressure ratio at zero flow `Π_c0 = Π_ZS − Γ (Π_ZS − 1)` (dimensionless).
    pub pi_c0: f64,
}

/// Parametric Ellipse compressor (design document section 4).
///
/// `EllipseCompressor::new` validates the coefficients and computes `n_valid`, the largest
/// `n ≤ 1.2` for which `W̄_Ch > W̄_ZS` and `Π_ZS > Π_Ch` hold on a 1000-point scan; a model
/// whose functions violate either inequality anywhere in `[0, 1]` is rejected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipseCompressor {
    params: EllipseParams,
    n_valid: f64,
    /// Loss coefficient `c_L = C_loss · ρ_ref · D2³ / 2` (kg).
    c_loss_coeff: f64,
}

impl EllipseCompressor {
    /// Validates `params` and computes `n_valid` (design document section 4.1).
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidParameter`] for a coefficient outside its valid range, for the
    /// ellipse exponent `CUR ≤ 1` anywhere on the scan (the zero-slope-line tangent would not
    /// be horizontal), or for a speed-function pair violating `W̄_Ch > W̄_ZS` or
    /// `Π_ZS > Π_Ch` anywhere in `[0, 1]`.
    pub fn new(params: &EllipseParams) -> Result<Self, TurboError> {
        macro_rules! need {
            ($cond:expr, $name:literal, $value:expr) => {
                if !($cond) {
                    return Err(TurboError::InvalidParameter {
                        name: $name,
                        value: $value,
                    });
                }
            };
        }
        need!(
            params.w_corr_max_kg_per_s.is_finite() && params.w_corr_max_kg_per_s > 0.0,
            "w_corr_max_kg_per_s",
            params.w_corr_max_kg_per_s
        );
        need!(
            params.pi_max.is_finite() && params.pi_max > 1.0,
            "pi_max",
            params.pi_max
        );
        need!(
            params.omega_corr_max_rad_per_s.is_finite() && params.omega_corr_max_rad_per_s > 0.0,
            "omega_corr_max_rad_per_s",
            params.omega_corr_max_rad_per_s
        );
        need!(
            params.delta_h_max_j_per_kg.is_finite() && params.delta_h_max_j_per_kg > 0.0,
            "delta_h_max_j_per_kg",
            params.delta_h_max_j_per_kg
        );
        need!(
            params.d2_m.is_finite() && params.d2_m > 0.0,
            "d2_m",
            params.d2_m
        );
        need!(
            params.rho_ref_kg_per_m3.is_finite() && params.rho_ref_kg_per_m3 > 0.0,
            "rho_ref_kg_per_m3",
            params.rho_ref_kg_per_m3
        );
        need!(
            params.c_loss.is_finite() && params.c_loss >= 0.0,
            "c_loss",
            params.c_loss
        );
        need!(
            params.gamma_surge.is_finite() && params.gamma_surge > 0.0 && params.gamma_surge < 1.0,
            "gamma_surge",
            params.gamma_surge
        );
        need!(
            params.k_reverse_0.is_finite() && params.k_reverse_0 > 0.0,
            "k_reverse_0",
            params.k_reverse_0
        );
        need!(
            params.k_reverse_t.is_finite() && params.k_reverse_t > 0.0,
            "k_reverse_t",
            params.k_reverse_t
        );
        need!(
            params.x_sw.is_finite() && params.x_sw > 0.0 && params.x_sw < 1.0,
            "x_sw",
            params.x_sw
        );
        need!(
            params.u_cap.is_finite() && params.u_cap > 0.0 && params.u_cap < 1.0,
            "u_cap",
            params.u_cap
        );
        need!(
            params.c_wzs[0].is_finite() && params.c_wzs[0] > 0.0,
            "c_wzs[0]",
            params.c_wzs[0]
        );
        need!(
            params.c_wzs[1].is_finite() && params.c_wzs[1] > 0.0,
            "c_wzs[1]",
            params.c_wzs[1]
        );
        need!(
            params.c_pizs[1].is_finite() && params.c_pizs[1] > 0.0,
            "c_pizs[1]",
            params.c_pizs[1]
        );
        need!(
            params.c_pich[2].is_finite() && params.c_pich[2] > 0.0,
            "c_pich[2]",
            params.c_pich[2]
        );
        need!(
            params.c_cur[2].is_finite() && params.c_cur[2] >= 0.0,
            "c_cur[2]",
            params.c_cur[2]
        );
        need!(
            params.c_a[1].is_finite() && params.c_a[1] >= 0.0,
            "c_a[1]",
            params.c_a[1]
        );
        need!(
            params.c_a[2].is_finite() && params.c_a[2] > 0.0,
            "c_a[2]",
            params.c_a[2]
        );
        for c in params
            .c_wch
            .iter()
            .chain(params.c_pich.iter())
            .chain(params.c_pizs.iter())
            .chain(params.c_cur.iter())
            .chain(params.c_b.iter())
            .chain(params.c_a.iter())
        {
            if !c.is_finite() {
                return Err(TurboError::InvalidParameter {
                    name: "speed-function coefficient",
                    value: *c,
                });
            }
        }

        // 1000-point scan of [0, 1.2]: a model whose speed functions violate either
        // inequality anywhere in [0, 1] is rejected; n_valid is the largest n on the scan
        // for which W̄_Ch > W̄_ZS and Π_ZS > Π_Ch hold (and CUR > 1, needed for the
        // horizontal tangent at the zero-slope line).
        let mut n_valid = 0.0;
        for k in 0..1000 {
            let n = 1.2 * f64::from(k) / 999.0;
            let sf = Self::speed_functions_raw(params, n);
            let ok = sf.w_ch_kg_per_s > sf.w_zs_kg_per_s
                && sf.pi_zs > sf.pi_ch
                && sf.pi_ch > 0.0
                && sf.pi_c0 > 0.0
                && sf.cur > 1.0;
            if !ok {
                if n <= 1.0 {
                    return Err(TurboError::InvalidParameter {
                        name: "speed_functions",
                        value: n,
                    });
                }
                // Beyond the map speed a violation only stops the extension of n_valid.
                break;
            }
            n_valid = n;
        }

        let c_loss_coeff = params.c_loss * params.rho_ref_kg_per_m3 * pow(params.d2_m, 3.0) / 2.0;
        Ok(Self {
            params: *params,
            n_valid,
            c_loss_coeff,
        })
    }

    /// The parameters the model was built from.
    #[must_use]
    pub fn params(&self) -> &EllipseParams {
        &self.params
    }

    /// Largest normalized corrected speed the speed functions are valid at (dimensionless).
    #[must_use]
    pub fn n_valid(&self) -> f64 {
        self.n_valid
    }

    /// Loss coefficient `c_L = C_loss · ρ_ref · D2³ / 2` (kg).
    #[must_use]
    pub fn c_loss_coeff(&self) -> f64 {
        self.c_loss_coeff
    }

    /// Speed-line functions at normalized corrected speed `n_corr` (dimensionless), evaluated
    /// at `n_c = min(max(n, 0), n_valid)`.
    #[must_use]
    pub fn speed_functions(&self, n_corr: f64) -> SpeedFunctions {
        let n_c = n_corr.clamp(0.0, self.n_valid);
        Self::speed_functions_raw(&self.params, n_c)
    }

    fn speed_functions_raw(p: &EllipseParams, n: f64) -> SpeedFunctions {
        let w_ch =
            p.w_corr_max_kg_per_s * (p.c_wch[0] + p.c_wch[1] * atan(p.c_wch[2] * n - p.c_wch[3]));
        let pi_ch = p.pi_max * (p.c_pich[0] + p.c_pich[1] * pow(n, p.c_pich[2]));
        let w_zs = p.w_corr_max_kg_per_s * p.c_wzs[0] * pow(n, p.c_wzs[1]);
        let pi_zs = 1.0 + (p.pi_max - 1.0) * p.c_pizs[0] * pow(n, p.c_pizs[1]);
        let cur = p.c_cur[0] + p.c_cur[1] * pow(n, p.c_cur[2]);
        let pi_c0 = pi_zs - p.gamma_surge * (pi_zs - 1.0);
        SpeedFunctions {
            w_ch_kg_per_s: w_ch,
            pi_ch,
            w_zs_kg_per_s: w_zs,
            pi_zs,
            cur,
            pi_c0,
        }
    }

    /// Switch flow `W̄_sw = W̄_ZS + x_sw (W̄_Ch − W̄_ZS)` of the beyond-choke region.
    #[inline]
    fn switch_flow(&self, sf: &SpeedFunctions) -> f64 {
        sf.w_zs_kg_per_s + self.params.x_sw * (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s)
    }

    /// Switch pressure ratio `Π_sw` and intermediate `1 - x_sw^cur` at `sf`.
    #[inline]
    fn switch_pi(&self, sf: &SpeedFunctions) -> (f64, f64) {
        let one_minus = 1.0 - pow(self.params.x_sw, sf.cur);
        let pi_sw = sf.pi_ch + (sf.pi_zs - sf.pi_ch) * pow(one_minus, 1.0 / sf.cur);
        (pi_sw, one_minus)
    }

    /// Switch flow and pressure ratio of the beyond-choke region at speed functions `sf`:
    /// `W̄_sw = W̄_ZS + x_sw (W̄_Ch − W̄_ZS)` and `Π_sw` from the ellipse, with the ellipse
    /// slope at the switch point (design document section 4.2).
    fn switch_point(&self, sf: &SpeedFunctions) -> (f64, f64, f64 /* dΠ̂/dW̄ at W̄_sw */) {
        let x = self.params.x_sw;
        let w_sw = self.switch_flow(sf);
        let (pi_sw, one_minus) = self.switch_pi(sf);
        let dpi_dw =
            -(sf.pi_zs - sf.pi_ch) * pow(x, sf.cur - 1.0) * pow(one_minus, 1.0 / sf.cur - 1.0)
                / (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s);
        (w_sw, pi_sw, dpi_dw)
    }

    /// Backward characteristic: pressure build-up `Π̂` for corrected flow `W̄` (kg/s) at
    /// corrected speed `Ω̄` (rad/s), with the slope `∂Π̂/∂W̄` (s/kg) and the region.
    ///
    /// Four regions in `W̄` at fixed speed (design document section 4.2): reverse flow
    /// (`W̄ < 0`), the unstable branch (`0 ≤ W̄ < W̄_ZS`), the ellipse
    /// (`W̄_ZS ≤ W̄ ≤ W̄_sw`) and beyond choke (`W̄ > W̄_sw`), where the pressure ratio decays
    /// exponentially with `σ = −Π̂'(W̄_sw)/Π_sw`.
    #[must_use]
    pub fn pi_hat(&self, w_corr_kg_per_s: f64, omega_corr_rad_per_s: f64) -> CharPoint {
        let n = omega_corr_rad_per_s / self.params.omega_corr_max_rad_per_s;
        let sf = self.speed_functions(n);
        let w_sw = self.switch_flow(&sf);
        let w = w_corr_kg_per_s;
        let (pi, dpi_dw, region) = if w < 0.0 {
            let p = &self.params;
            let (pi, dpi_dw) = reverse_flow_pi(
                w,
                sf.pi_c0,
                p.k_reverse_0,
                p.k_reverse_t,
                p.u_cap,
                p.w_corr_max_kg_per_s,
            );
            (pi, dpi_dw, CompressorRegion::Reverse)
        } else if w < sf.w_zs_kg_per_s {
            let s = w / sf.w_zs_kg_per_s;
            let pi = sf.pi_c0 + (sf.pi_zs - sf.pi_c0) * (3.0 * s * s - 2.0 * s * s * s);
            let dpi_dw = (sf.pi_zs - sf.pi_c0) * (6.0 * s - 6.0 * s * s) / sf.w_zs_kg_per_s;
            (pi, dpi_dw, CompressorRegion::Unstable)
        } else if w <= w_sw {
            let x = (w - sf.w_zs_kg_per_s) / (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s);
            let one_minus = 1.0 - pow(x, sf.cur);
            let pi = sf.pi_ch + (sf.pi_zs - sf.pi_ch) * pow(one_minus, 1.0 / sf.cur);
            let dpi_dw =
                -(sf.pi_zs - sf.pi_ch) * pow(x, sf.cur - 1.0) * pow(one_minus, 1.0 / sf.cur - 1.0)
                    / (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s);
            (pi, dpi_dw, CompressorRegion::Ellipse)
        } else {
            let (_, pi_sw, dpi_sw) = self.switch_point(&sf);
            let sigma = -dpi_sw / pi_sw;
            let pi = pi_sw * exp(-sigma * (w - w_sw));
            (pi, -sigma * pi, CompressorRegion::BeyondChoke)
        };
        let region = if n > 1.0 {
            CompressorRegion::AboveMapSpeed
        } else {
            region
        };
        let (e, e_per_speed) = self.euler_work(w, omega_corr_rad_per_s);
        CharPoint {
            pi,
            w_corr_kg_per_s: w,
            dpi_dw_s_per_kg: dpi_dw,
            e_j_per_kg: e,
            e_per_speed,
            region,
        }
    }

    /// Forward characteristic: corrected flow `W̄` for pressure ratio `Π` (dimensionless) at
    /// corrected speed `Ω̄` (rad/s) — the exact inverse of [`EllipseCompressor::pi_hat`] on
    /// the stable side, plus the linear branch above the zero-slope line (design document
    /// section 4.3).
    ///
    /// # Panics
    ///
    /// None; a non-positive `Π` yields non-finite output rather than a panic, and callers
    /// validate pressures before evaluation.
    #[must_use]
    pub fn w_for_pi(&self, pi: f64, omega_corr_rad_per_s: f64) -> CharPoint {
        let n = omega_corr_rad_per_s / self.params.omega_corr_max_rad_per_s;
        let sf = self.speed_functions(n);
        let alpha = 0.15 * self.params.pi_max / self.params.w_corr_max_kg_per_s;
        let (w, dpi_dw, region) = if pi > sf.pi_zs {
            // Linear branch above the zero-slope line: no physical meaning, keeps the
            // function defined during fast transients.
            let w = sf.w_zs_kg_per_s - (pi - sf.pi_zs) / alpha;
            (w, -alpha, CompressorRegion::SurgeLinear)
        } else {
            let (pi_sw, one_minus_sw) = self.switch_pi(&sf);
            if pi < pi_sw {
                let w_sw = self.switch_flow(&sf);
                let dpi_sw = -(sf.pi_zs - sf.pi_ch)
                    * pow(self.params.x_sw, sf.cur - 1.0)
                    * pow(one_minus_sw, 1.0 / sf.cur - 1.0)
                    / (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s);
                let sigma = -dpi_sw / pi_sw;
                let w = w_sw + log(pi_sw / pi) / sigma;
                (w, -sigma * pi, CompressorRegion::BeyondChoke)
            } else {
                let y = (pi - sf.pi_ch) / (sf.pi_zs - sf.pi_ch);
                let one_minus = (1.0 - pow(y, sf.cur)).max(0.0);
                let w = sf.w_zs_kg_per_s
                    + (sf.w_ch_kg_per_s - sf.w_zs_kg_per_s) * pow(one_minus, 1.0 / sf.cur);
                // dΠ/dW̄ along the speed line; zero at the zero-slope line (flat speed line).
                let dpi_dw = -(sf.pi_zs - sf.pi_ch)
                    / ((sf.w_ch_kg_per_s - sf.w_zs_kg_per_s)
                        * pow(y, sf.cur - 1.0)
                        * pow(one_minus, 1.0 / sf.cur - 1.0));
                (w, dpi_dw, CompressorRegion::Ellipse)
            }
        };
        let region = if n > 1.0 {
            CompressorRegion::AboveMapSpeed
        } else {
            region
        };
        let (e, e_per_speed) = self.euler_work(w, omega_corr_rad_per_s);
        CharPoint {
            pi,
            w_corr_kg_per_s: w,
            dpi_dw_s_per_kg: dpi_dw,
            e_j_per_kg: e,
            e_per_speed,
            region,
        }
    }

    /// Corrected Euler work `e = b(n) − a(n) W̄` (J/kg at `T_ref`) and `e/Ω̄` (J s/(kg rad))
    /// at corrected flow `W̄` (kg/s) and corrected speed `Ω̄` (rad/s), written so that the
    /// torque stays finite at `ω = 0` (design document section 4.5).
    #[must_use]
    pub fn euler_work(&self, w_corr_kg_per_s: f64, omega_corr_rad_per_s: f64) -> (f64, f64) {
        let p = &self.params;
        let n = (omega_corr_rad_per_s / p.omega_corr_max_rad_per_s).max(0.0);
        let b = p.delta_h_max_j_per_kg * (p.c_b[0] * n * n + p.c_b[1] * n * n * n);
        let denom = pow(1.0 + p.c_a[1] * n * n, p.c_a[2]);
        let a = (p.delta_h_max_j_per_kg / p.w_corr_max_kg_per_s) * p.c_a[0] * n / denom;
        let e = b - a * w_corr_kg_per_s;
        // e/Ω̄ in the form that stays finite as Ω̄ → 0 (the C_a1 W̄ term divided by n cancels).
        let e_per_speed = (p.delta_h_max_j_per_kg * (p.c_b[0] * n + p.c_b[1] * n * n)
            - (p.delta_h_max_j_per_kg / p.w_corr_max_kg_per_s) * p.c_a[0] * w_corr_kg_per_s
                / denom)
            / p.omega_corr_max_rad_per_s;
        (e, e_per_speed)
    }
}

/// Compressor characteristic behind one interface: the parametric Ellipse model or a
/// beta-line table map (design document sections 4 and 5).
#[derive(Clone, Debug, PartialEq)]
pub enum CompressorMap {
    /// Parametric Ellipse model; the default for every engine.
    Ellipse(EllipseCompressor),
    /// Beta-line table map for digitized maps.
    Table(TableCompressor),
}

impl CompressorMap {
    /// Backward characteristic at corrected flow `W̄` (kg/s) and corrected speed `Ω̄` (rad/s).
    #[must_use]
    pub fn backward(&self, w_corr_kg_per_s: f64, omega_corr_rad_per_s: f64) -> CharPoint {
        match self {
            Self::Ellipse(m) => m.pi_hat(w_corr_kg_per_s, omega_corr_rad_per_s),
            Self::Table(m) => m.backward(w_corr_kg_per_s, omega_corr_rad_per_s),
        }
    }

    /// Forward characteristic at pressure ratio `Π` (dimensionless) and corrected speed
    /// `Ω̄` (rad/s).
    #[must_use]
    pub fn forward(&self, pi: f64, omega_corr_rad_per_s: f64) -> CharPoint {
        match self {
            Self::Ellipse(m) => m.w_for_pi(pi, omega_corr_rad_per_s),
            Self::Table(m) => m.forward(pi, omega_corr_rad_per_s),
        }
    }

    /// Maximum map corrected flow `W̄_max` (kg/s) of the underlying map.
    #[must_use]
    pub fn w_corr_max_kg_per_s(&self) -> f64 {
        match self {
            Self::Ellipse(m) => m.params().w_corr_max_kg_per_s,
            Self::Table(m) => m.w_corr_max_kg_per_s(),
        }
    }
}

/// Causality of the compressor (design document section 4.4).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Causality {
    /// Flow from pressure ratio (quasi-static, the LiU Diesel 2 form).
    Forward,
    /// Flow is a state; duct area (m^2) and length (m) of the Moore-Greitzer momentum
    /// balance `dW/dt = (A_d / L_d) (Π̂ p1 − p2)`. Backward is required for surge and
    /// reverse flow.
    Backward {
        /// Duct area `A_d = π d_c² / 4` (m^2); positive.
        duct_area_m2: f64,
        /// Duct length `L_d` (m); positive.
        duct_length_m: f64,
    },
}

/// The compressor component: a map, its map reference, scale factors, causality and the
/// isentropic property model (design document section 12).
#[derive(Clone, Debug, PartialEq)]
pub struct Compressor {
    /// Characteristic in corrected quantities.
    pub map: CompressorMap,
    /// Reference state of the map's corrected quantities.
    pub reference: MapReference,
    /// Scaling factors of the map to another engine.
    pub scale: CompressorScale,
    /// Causality of the component.
    pub causality: Causality,
    /// How isentropic enthalpy differences are computed.
    pub isentropic: IsentropicModel,
}

/// Everything one evaluation of a compressor returns (design document section 12).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompressorOutput {
    /// Stream from inlet side to outlet side; a negative flow carries the outlet point's
    /// enthalpy and burned fraction.
    pub stream: Stream,
    /// Shaft power absorbed (W); negative when the compressor drives the shaft in strong
    /// reverse flow.
    pub power_w: f64,
    /// Share of `power_w` entering the outlet-side volume (dimensionless); the rest enters
    /// the inlet side.
    pub outlet_power_share: f64,
    /// Torque on the shaft (N m), positive braking.
    pub torque_n_m: f64,
    /// Rate of the compressor mass-flow state (kg/s^2); zero in forward mode.
    pub dmdot_dt_kg_per_s2: f64,
    /// Steady-flow outlet temperature (K) and isentropic efficiency (dimensionless),
    /// diagnostics; for `W ≤ 0` the outlet temperature is the inlet temperature and the
    /// efficiency is zero. Below the zero-slope line the outlet temperature is that of the
    /// delivered gas with the loss per unit flow held at its zero-slope-line value (design
    /// document section 4.8), so it stays finite as the flow goes to zero.
    pub t_out_k: f64,
    /// Isentropic efficiency (dimensionless); zero for `W ≤ 0` or `Π ≤ 1`.
    pub eta_is: f64,
    /// The corrected characteristic at the operating point.
    pub point: CharPoint,
}

impl CompressorOutput {
    /// Adds the stream and the shaft power to the rates of the two volumes (design document
    /// section 4.7): the stream leaves the inlet volume and enters the outlet volume, and
    /// the shaft power is shared with `outlet_power_share` going to the volume that receives
    /// the flow. Whatever the share is, the total energy added is exactly `power_w`.
    pub fn apply(&self, inlet: &mut VolumeRate, outlet: &mut VolumeRate) {
        inlet.add_outflow(&self.stream);
        inlet.add_heat((1.0 - self.outlet_power_share) * self.power_w);
        outlet.add_inflow(&self.stream);
        outlet.add_heat(self.outlet_power_share * self.power_w);
    }
}

impl Compressor {
    /// Evaluates the compressor between `inlet` and `outlet` at shaft speed
    /// `omega_rad_per_s` (rad/s). `mdot_state_kg_per_s` (kg/s) is the flow state in backward
    /// mode and ignored in forward mode.
    ///
    /// The speed functions are evaluated at `max(ω, 0)`. In backward mode the output carries
    /// the rate of the compressor mass-flow state,
    /// `dW/dt = (A_d / L_d) (Π̂ p1 − p2)` (kg/s^2).
    ///
    /// # Errors
    ///
    /// [`TurboError::InvalidState`] for a non-positive or non-finite pressure, temperature or
    /// burned fraction at either point, or a non-finite speed;
    /// [`TurboError::InvalidParameter`] for a non-positive duct area or length, or a
    /// non-positive map reference or scale factor;
    /// [`TurboError::Thermo`] when an isentropic state or temperature inversion fails.
    pub fn evaluate(
        &self,
        gas: &WorkingGas,
        inlet: &GasPoint,
        outlet: &GasPoint,
        omega_rad_per_s: f64,
        mdot_state_kg_per_s: f64,
    ) -> Result<CompressorOutput, TurboError> {
        self.evaluate_with_diagnostics(
            gas,
            inlet,
            outlet,
            omega_rad_per_s,
            mdot_state_kg_per_s,
            true,
        )
    }

    /// As [`Self::evaluate`], skipping the diagnostic outlet-temperature and isentropic
    /// efficiency inversions (`t_out_k`, `eta_is` returned as `NaN`) when
    /// `compute_diagnostics` is `false` (for inner ODE right-hand-side stages that only
    /// consume `stream`, `power_w`, `outlet_power_share`, `dmdot_dt_kg_per_s2`, and
    /// `torque_n_m`).
    ///
    /// # Errors
    ///
    /// Same as [`Self::evaluate`].
    pub fn evaluate_with_diagnostics(
        &self,
        gas: &WorkingGas,
        inlet: &GasPoint,
        outlet: &GasPoint,
        omega_rad_per_s: f64,
        mdot_state_kg_per_s: f64,
        compute_diagnostics: bool,
    ) -> Result<CompressorOutput, TurboError> {
        validate_turbo_point("inlet", inlet)?;
        validate_turbo_point("outlet", outlet)?;
        if !omega_rad_per_s.is_finite() {
            return Err(TurboError::InvalidState {
                name: "omega_rad_per_s",
                value: omega_rad_per_s,
            });
        }
        self.reference.validate()?;
        self.scale.validate()?;

        let rho_r = self.reference.gas_constant_ratio(inlet.r_j_per_kg_k);
        let theta1 = (inlet.t_k / self.reference.t_ref_k) * rho_r;
        let delta1 = inlet.p_pa / self.reference.p_ref_pa;
        let sqrt_theta1 = theta1.sqrt();
        let omega_corr = omega_rad_per_s.max(0.0) / sqrt_theta1;

        let (point, dmdot_dt) = match self.causality {
            Causality::Forward => {
                let pi = outlet.p_pa / inlet.p_pa;
                if self.scale.is_unity() {
                    // Bitwise reproduction of the unscaled model.
                    (self.map.forward(pi, omega_corr), 0.0)
                } else {
                    // The base model is evaluated at the transformed arguments Π_b, Ω̄_b and
                    // the result mapped back to the scaled machine (design document §10).
                    let pi_b = self.scale.unscale_pi(pi);
                    let omega_b = omega_corr / self.scale.s_n;
                    let base = self.map.forward(pi_b, omega_b);
                    (self.scale.apply_forward(&base, pi, omega_corr), 0.0)
                }
            }
            Causality::Backward {
                duct_area_m2,
                duct_length_m,
            } => {
                if !(duct_area_m2.is_finite() && duct_area_m2 > 0.0) {
                    return Err(TurboError::InvalidParameter {
                        name: "duct_area_m2",
                        value: duct_area_m2,
                    });
                }
                if !(duct_length_m.is_finite() && duct_length_m > 0.0) {
                    return Err(TurboError::InvalidParameter {
                        name: "duct_length_m",
                        value: duct_length_m,
                    });
                }
                if !mdot_state_kg_per_s.is_finite() {
                    return Err(TurboError::InvalidState {
                        name: "mdot_state_kg_per_s",
                        value: mdot_state_kg_per_s,
                    });
                }
                let w_corr = mdot_state_kg_per_s * sqrt_theta1 / delta1;
                let point = if self.scale.is_unity() {
                    // Bitwise reproduction of the unscaled model.
                    self.map.backward(w_corr, omega_corr)
                } else {
                    let w_b = w_corr / self.scale.s_w;
                    let omega_b = omega_corr / self.scale.s_n;
                    let base = self.map.backward(w_b, omega_b);
                    self.scale.apply_backward(&base, w_corr, omega_corr)
                };
                let dmdot_dt =
                    (duct_area_m2 / duct_length_m) * (point.pi * inlet.p_pa - outlet.p_pa);
                (point, dmdot_dt)
            }
        };

        let w = match &self.causality {
            Causality::Forward => point.w_corr_kg_per_s * delta1 / sqrt_theta1,
            Causality::Backward { .. } => mdot_state_kg_per_s,
        };

        // Work, power and torque (design document section 4.5); the table map carries the
        // actual work directly.
        let (power_w, torque_n_m) = match &self.map {
            CompressorMap::Ellipse(m) => {
                // Scale c_L = C_loss * rho_ref * D2^3 / 2 by s_W / s_N (under S1,
                // D2^3 ~ s_W^(3/2) = s_W / s_N) so the disc-friction ratio c_L * Omega / W
                // is invariant under map scaling and eta_is = s_eta * eta_b holds exactly.
                let c_l = m.c_loss_coeff() * self.scale.s_w / self.scale.s_n;
                let power =
                    theta1 * point.e_j_per_kg * (w + c_l * omega_corr * delta1 / sqrt_theta1);
                let torque = sqrt_theta1 * w * point.e_per_speed + c_l * delta1 * point.e_j_per_kg;
                (power, torque)
            }
            CompressorMap::Table(_) => {
                let power = theta1 * w * point.e_j_per_kg;
                let torque = sqrt_theta1 * w * point.e_per_speed;
                (power, torque)
            }
        };

        // Energy sharing near zero flow (design document section 4.7).
        let w_epsilon = 1.0e-4 * self.map.w_corr_max_kg_per_s() * delta1 / sqrt_theta1;
        let s = 0.5 * (1.0 + w / (w * w + w_epsilon * w_epsilon).sqrt());

        let stream = if w >= 0.0 {
            Stream::from_point(w, inlet)
        } else {
            Stream::from_point(w, outlet)
        };

        // Outlet state and efficiency (design document section 4.6); the pressure ratio of
        // the actual volumes is used, which equals Π̂ at the backward-mode steady state.
        let (t_out_k, eta_is) = if !compute_diagnostics {
            (f64::NAN, f64::NAN)
        } else if w > 0.0 {
            let pi_ratio = outlet.p_pa / inlet.p_pa;
            // Below the zero-slope line the delivered gas carries the disc-friction and
            // recirculation loss per unit flow of the zero-slope line, not `P_c / W`, which
            // grows without bound as the through-flow vanishes (design document section 4.8).
            let held_work = self.delivered_work_below_zero_slope(&point, theta1, omega_corr);
            // The isentropic state feeds both the ideal enthalpy rise and the outlet
            // temperature; it is computed once.
            let (dh_is, t_out) = match &self.isentropic {
                IsentropicModel::ConstantProperties {
                    cp_j_per_kg_k,
                    gamma,
                } => {
                    let k = (gamma - 1.0) / gamma;
                    let dh_is = cp_j_per_kg_k * inlet.t_k * (pow(pi_ratio, k) - 1.0);
                    let t_out = match held_work {
                        Some(dh) => inlet.t_k + dh / cp_j_per_kg_k,
                        None => inlet.t_k + power_w / (w * cp_j_per_kg_k),
                    };
                    (dh_is, t_out)
                }
                IsentropicModel::VariableProperties => {
                    let mixture = gas.mixture(inlet.f)?;
                    let t2s = mixture.temperature_after_isentropic(inlet.t_k, pi_ratio)?;
                    let dh_is = gas.h_j_per_kg(t2s, inlet.f) - inlet.h_j_per_kg;
                    let h_out = match held_work {
                        Some(dh) => inlet.h_j_per_kg + dh,
                        None => inlet.h_j_per_kg + power_w / w,
                    };
                    let t_out = gas.temperature_from_h(h_out, inlet.f, t2s)?;
                    (dh_is, t_out)
                }
            };
            let eta = if pi_ratio > 1.0 && power_w > 0.0 {
                dh_is * w / power_w
            } else {
                0.0
            };
            (t_out, eta)
        } else {
            (inlet.t_k, 0.0)
        };

        Ok(CompressorOutput {
            stream,
            power_w,
            outlet_power_share: s,
            torque_n_m,
            dmdot_dt_kg_per_s2: dmdot_dt,
            t_out_k,
            eta_is,
            point,
        })
    }

    /// Specific work (J/kg) the delivered gas leaves with when the parametric model operates
    /// below its zero-slope line, `0 < W̄ < W̄_ZS`; `None` on and beyond the line and for a
    /// table map, where it is the steady-flow `P_c / W` (design document section 4.8).
    ///
    /// The loss term `c_L Ω̄ e` of section 4.5 is the rotor's disc friction and
    /// recirculation loss, a power that does not vanish with the through-flow. Charged to
    /// the through-flow alone, its specific work `c_L Ω̄ e / W̄` grows without bound as
    /// `W̄ → 0`. Below the zero-slope line the delivered gas carries the loss per unit flow
    /// of the zero-slope line, `θ1 · e · (1 + c_L Ω̄ / W̄_ZS)`; the rest of the loss heats
    /// the gas that recirculates through the impeller, which the energy coupling of
    /// section 4.7 books to the two volumes. The value is continuous at `W̄_ZS` and finite
    /// at zero flow.
    fn delivered_work_below_zero_slope(
        &self,
        point: &CharPoint,
        theta1: f64,
        omega_corr_rad_per_s: f64,
    ) -> Option<f64> {
        let CompressorMap::Ellipse(m) = &self.map else {
            return None;
        };
        // The zero-slope line of the scaled machine: flow scaled by s_W at speed Ω̄ / s_N.
        let w_zs = self.scale.s_w
            * m.speed_functions(
                omega_corr_rad_per_s / self.scale.s_n / m.params().omega_corr_max_rad_per_s,
            )
            .w_zs_kg_per_s;
        (point.w_corr_kg_per_s < w_zs).then(|| {
            let c_l = m.c_loss_coeff() * self.scale.s_w / self.scale.s_n;
            theta1 * point.e_j_per_kg * (1.0 + c_l * omega_corr_rad_per_s / w_zs)
        })
    }
}
