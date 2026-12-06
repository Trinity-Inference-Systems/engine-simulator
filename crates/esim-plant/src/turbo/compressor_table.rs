//! Beta-line table compressor map for digitized maps (design document section 5).
//!
//! Data: speed lines `N̄_i`, `i = 0..I`, with `N̄_0 = 0` mandatory, and beta nodes
//! `β_j ∈ [0, 1]`, `j = 0..J`, with `β = 0` on the zero-slope line and `β = 1` on the choke
//! line. Each node holds `W̄_ij`, `Π_ij` and the corrected actual work `Δh̄_ij` (J/kg at
//! `T_ref`).
//!
//! Interpolation at `(N̄, β)`: monotone piecewise-cubic Hermite (Fritsch-Carlson slopes) in
//! `β` on each of the four speed lines around `N̄`, then cubic Hermite with fixed-weight
//! slopes in `N̄` across those four values. Backward evaluation solves `W̄(N̄, β) = W̄` for
//! `β` by Newton's method with a bracket and bisection fallback; forward evaluation solves
//! `Π(N̄, β) = Π` the same way. Outside the table the formulas of sections 4.2 and 4.3 apply
//! with the edge values.
//!
//! Construction checks strict monotonicity of `W̄` (increasing) and `Π` (decreasing) in `β`
//! on a grid refined within every cell and rejects the table otherwise.

use libm::{exp, log};

use crate::turbo::{
    CharPoint, CompressorRegion, TurboError, hermite_deriv, hermite_eval, monotone_slopes,
    reverse_flow_pi, speed_line_window, window_hermite_slopes,
};

/// Sub-intervals each beta cell is refined into when checking monotonicity at construction.
const MONOTON_REFINEMENT: usize = 8;

/// Raw node data of a beta-line table compressor map, plain data built offline (Python) and
/// recorded as a calibration procedure.
#[derive(Clone, Debug, PartialEq)]
pub struct CompressorTableData {
    /// Speed lines `N̄_i` (rad/s), strictly increasing, with `N̄_0 = 0` mandatory.
    pub speed_lines_rad_per_s: Vec<f64>,
    /// Beta nodes `β_j` (dimensionless), strictly increasing in [0, 1], with `β_0 = 0` and
    /// `β_J = 1`.
    pub beta: Vec<f64>,
    /// Corrected flow `W̄_ij` (kg/s), indexed `[speed_line][beta]`.
    pub w_corr: Vec<Vec<f64>>,
    /// Pressure ratio `Π_ij` (dimensionless), indexed `[speed_line][beta]`.
    pub pi: Vec<Vec<f64>>,
    /// Corrected actual work `Δh̄_ij` (J/kg at `T_ref`), indexed `[speed_line][beta]`.
    pub delta_h: Vec<Vec<f64>>,
    /// Maximum map corrected speed `Ω̄_max` (rad/s), for the `AboveMapSpeed` flag.
    pub omega_corr_max_rad_per_s: f64,
    /// Pressure ratio at zero flow `Π_c0` (dimensionless), used below the table.
    pub pi_c0: f64,
    /// Reverse-flow scale `K0` (dimensionless); positive.
    pub k0: f64,
    /// Reverse-flow exponent `Kt` (dimensionless); positive.
    pub kt: f64,
    /// Surge property `Γ` (dimensionless), in (0, 1).
    pub gamma_surge: f64,
    /// Cap of the reverse-flow branch `u_cap` (dimensionless), in (0, 1).
    pub u_cap: f64,
    /// Maximum map corrected flow `W̄_max` (kg/s), for the forward linear branch; positive.
    pub w_corr_max: f64,
    /// Maximum map pressure ratio `Π_max` (dimensionless), for the forward linear branch;
    /// positive.
    pub pi_max: f64,
}

/// Beta-line table compressor map (design document section 5).
#[derive(Clone, Debug, PartialEq)]
pub struct TableCompressor {
    speed_lines: Vec<f64>,
    beta: Vec<f64>,
    w_corr: Vec<Vec<f64>>,
    pi: Vec<Vec<f64>>,
    delta_h: Vec<Vec<f64>>,
    // Fritsch-Carlson slopes in beta, [speed_line][beta].
    slope_w: Vec<Vec<f64>>,
    slope_pi: Vec<Vec<f64>>,
    slope_h: Vec<Vec<f64>>,
    omega_corr_max: f64,
    pi_c0: f64,
    k0: f64,
    kt: f64,
    gamma_surge: f64,
    u_cap: f64,
    w_corr_max: f64,
    pi_max: f64,
}

/// Which stored quantity a [`TableCompressor::surface`] call interpolates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Qty {
    W,
    Pi,
    H,
}

/// Newton/bisection solver settings for the beta solves (design document section 5).
const SOLVE_TOL: f64 = 1.0e-13;
const SOLVE_MAX_ITER: usize = 60;

impl TableCompressor {
    /// Validates `data`, precomputes the beta-direction Fritsch-Carlson slopes and checks
    /// strict monotonicity of `W̄` (increasing) and `Π` (decreasing) in `β`.
    ///
    /// # Errors
    ///
    /// [`TurboError::MissingZeroSpeedLine`] unless `N̄_0 = 0`;
    /// [`TurboError::InvalidParameter`] for a non-finite value, a non-monotone speed-line or
    /// beta grid, a grid of inconsistent shape, or a non-positive `Ω̄_max`, `W̄_max`, `Π_max`,
    /// `K0`, `Kt`, or `Γ`/`u_cap` outside (0, 1);
    /// [`TurboError::NotMonotone`] if `W̄` is not strictly increasing or `Π` not strictly
    /// decreasing in `β` on the refined grid (carrying the first offending speed line).
    pub fn new(data: &CompressorTableData) -> Result<Self, TurboError> {
        let lines = &data.speed_lines_rad_per_s;
        let beta = &data.beta;
        if lines.len() < 2 || beta.len() < 2 {
            return Err(TurboError::InvalidParameter {
                name: "grid_size",
                value: lines.len() as f64,
            });
        }
        if lines[0] != 0.0 {
            return Err(TurboError::MissingZeroSpeedLine);
        }
        for w in lines.windows(2) {
            if !(w[0].is_finite() && w[1].is_finite() && w[1] > w[0]) {
                return Err(TurboError::InvalidParameter {
                    name: "speed_lines_rad_per_s",
                    value: w[0],
                });
            }
        }
        if !(beta[0] == 0.0 && beta[beta.len() - 1] == 1.0) {
            return Err(TurboError::InvalidParameter {
                name: "beta_endpoints",
                value: beta[0],
            });
        }
        for w in beta.windows(2) {
            if !(w[0] >= 0.0 && w[1] <= 1.0 && w[1] > w[0]) {
                return Err(TurboError::InvalidParameter {
                    name: "beta",
                    value: w[0],
                });
            }
        }
        let i = lines.len();
        let j = beta.len();
        for (name, grid) in [
            ("w_corr", &data.w_corr),
            ("pi", &data.pi),
            ("delta_h", &data.delta_h),
        ] {
            if grid.len() != i {
                return Err(TurboError::InvalidParameter {
                    name: "grid_shape",
                    value: grid.len() as f64,
                });
            }
            for row in grid {
                if row.len() != j {
                    return Err(TurboError::InvalidParameter {
                        name: "grid_shape",
                        value: row.len() as f64,
                    });
                }
                if !row.iter().all(|v| v.is_finite()) {
                    return Err(TurboError::InvalidParameter {
                        name,
                        value: row[0],
                    });
                }
            }
        }
        for (name, v) in [
            ("omega_corr_max_rad_per_s", data.omega_corr_max_rad_per_s),
            ("w_corr_max", data.w_corr_max),
            ("pi_max", data.pi_max),
            ("k0", data.k0),
            ("kt", data.kt),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(TurboError::InvalidParameter { name, value: v });
            }
        }
        if !(data.gamma_surge.is_finite() && data.gamma_surge > 0.0 && data.gamma_surge < 1.0) {
            return Err(TurboError::InvalidParameter {
                name: "gamma_surge",
                value: data.gamma_surge,
            });
        }
        if !(data.u_cap.is_finite() && data.u_cap > 0.0 && data.u_cap < 1.0) {
            return Err(TurboError::InvalidParameter {
                name: "u_cap",
                value: data.u_cap,
            });
        }
        if !(data.pi_c0.is_finite() && data.pi_c0 > 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "pi_c0",
                value: data.pi_c0,
            });
        }
        if data.pi.iter().flatten().any(|&v| v <= 0.0) {
            return Err(TurboError::InvalidParameter {
                name: "pi",
                value: data.pi[0][0],
            });
        }

        // Fritsch-Carlson slopes in beta for each speed line and quantity.
        let mut slope_w = vec![vec![0.0; j]; i];
        let mut slope_pi = vec![vec![0.0; j]; i];
        let mut slope_h = vec![vec![0.0; j]; i];
        for row in 0..i {
            monotone_slopes(beta, &data.w_corr[row], &mut slope_w[row]);
            monotone_slopes(beta, &data.pi[row], &mut slope_pi[row]);
            monotone_slopes(beta, &data.delta_h[row], &mut slope_h[row]);
            // Guard edge slopes of strictly monotone W̄ and Π grids so continuation slopes
            // (dpi/dW at β=1, dΔh/dW at β∈{0,1}) never divide by zero. A one-sided secant
            // fraction (0.25 * secant) stays inside the Fritsch-Carlson monotone interval
            // (0, 3 * secant].
            let d_w0 = (data.w_corr[row][1] - data.w_corr[row][0]) / (beta[1] - beta[0]);
            if slope_w[row][0] <= 0.0 {
                slope_w[row][0] = 0.25 * d_w0;
            }
            let d_w1 =
                (data.w_corr[row][j - 1] - data.w_corr[row][j - 2]) / (beta[j - 1] - beta[j - 2]);
            if slope_w[row][j - 1] <= 0.0 {
                slope_w[row][j - 1] = 0.25 * d_w1;
            }
            let d_p1 = (data.pi[row][j - 1] - data.pi[row][j - 2]) / (beta[j - 1] - beta[j - 2]);
            if slope_pi[row][j - 1] >= 0.0 {
                slope_pi[row][j - 1] = 0.25 * d_p1;
            }
        }

        // Monotonicity on a grid refined within every cell.
        for row in 0..i {
            for cell in 0..j - 1 {
                let b0 = beta[cell];
                let b1 = beta[cell + 1];
                let mut prev_w = data.w_corr[row][cell];
                let mut prev_p = data.pi[row][cell];
                for s in 1..=MONOTON_REFINEMENT {
                    let b = b0 + (b1 - b0) * s as f64 / MONOTON_REFINEMENT as f64;
                    let w = hermite_eval(
                        b0,
                        b1,
                        data.w_corr[row][cell],
                        data.w_corr[row][cell + 1],
                        slope_w[row][cell],
                        slope_w[row][cell + 1],
                        b,
                    );
                    let p = hermite_eval(
                        b0,
                        b1,
                        data.pi[row][cell],
                        data.pi[row][cell + 1],
                        slope_pi[row][cell],
                        slope_pi[row][cell + 1],
                        b,
                    );
                    if !(w > prev_w && p < prev_p) {
                        return Err(TurboError::NotMonotone { speed_line: row });
                    }
                    prev_w = w;
                    prev_p = p;
                }
            }
        }

        Ok(Self {
            speed_lines: lines.clone(),
            beta: beta.clone(),
            w_corr: data.w_corr.clone(),
            pi: data.pi.clone(),
            delta_h: data.delta_h.clone(),
            slope_w,
            slope_pi,
            slope_h,
            omega_corr_max: data.omega_corr_max_rad_per_s,
            pi_c0: data.pi_c0,
            k0: data.k0,
            kt: data.kt,
            gamma_surge: data.gamma_surge,
            u_cap: data.u_cap,
            w_corr_max: data.w_corr_max,
            pi_max: data.pi_max,
        })
    }

    /// Maximum map corrected flow `W̄_max` (kg/s).
    #[must_use]
    pub fn w_corr_max_kg_per_s(&self) -> f64 {
        self.w_corr_max
    }

    /// Interpolated corrected characteristic at corrected speed `N̄` (rad/s) and beta
    /// coordinate `beta` (dimensionless): returns `W̄` (kg/s), `Π` (dimensionless) and the
    /// corrected actual work `Δh̄` (J/kg at `T_ref`). This is the table's surface evaluation,
    /// exposed for the node-exactness and interpolation checks; `backward` and `forward`
    /// solve it for `beta`.
    #[must_use]
    pub fn eval(&self, nbar: f64, beta: f64) -> (f64, f64, f64) {
        let (w, _) = self.surface(nbar, beta, Qty::W);
        let (pi, _) = self.surface(nbar, beta, Qty::Pi);
        let (dh, _) = self.surface(nbar, beta, Qty::H);
        (w, pi, dh)
    }

    /// The beta cell `[b0, b1]` and node index containing `beta`.
    fn beta_cell(&self, beta: f64) -> (f64, f64, usize) {
        let last = self.beta.len() - 1;
        if beta >= self.beta[last] {
            (self.beta[last - 1], self.beta[last], last - 1)
        } else if beta <= self.beta[0] {
            (self.beta[0], self.beta[1], 0)
        } else {
            let mut k = 0;
            while k < last && self.beta[k + 1] < beta {
                k += 1;
            }
            (self.beta[k], self.beta[k + 1], k)
        }
    }

    /// Interpolated value of one stored quantity and its derivative with respect to `β` at
    /// `(nbar, beta)`.
    fn surface(&self, nbar: f64, beta: f64, qty: Qty) -> (f64, f64) {
        // Bracketing speed-line index and the up-to-four-line window [a, a+3].
        let (j, a, n_lines) = speed_line_window(&self.speed_lines, nbar);
        let (b0, b1, cell) = self.beta_cell(beta);

        // Beta-Hermite value and derivative on each window line.
        let mut v = [0.0f64; 4];
        let mut dv = [0.0f64; 4];
        for k in 0..n_lines {
            let row = a + k;
            let (y0, y1, m0, m1) = match qty {
                Qty::W => (
                    self.w_corr[row][cell],
                    self.w_corr[row][cell + 1],
                    self.slope_w[row][cell],
                    self.slope_w[row][cell + 1],
                ),
                Qty::Pi => (
                    self.pi[row][cell],
                    self.pi[row][cell + 1],
                    self.slope_pi[row][cell],
                    self.slope_pi[row][cell + 1],
                ),
                Qty::H => (
                    self.delta_h[row][cell],
                    self.delta_h[row][cell + 1],
                    self.slope_h[row][cell],
                    self.slope_h[row][cell + 1],
                ),
            };
            v[k] = hermite_eval(b0, b1, y0, y1, m0, m1, beta);
            dv[k] = hermite_deriv(b0, b1, y0, y1, m0, m1, beta);
        }

        // N̄ secants of the window and the slopes at the bracketing lines.
        let xs = &self.speed_lines[a..a + n_lines];
        let jl = j - a;
        let (mj, mj1) = window_hermite_slopes(xs, &v, n_lines, jl);
        let (dmj, dmj1) = window_hermite_slopes(xs, &dv, n_lines, jl);

        // Cubic Hermite in N̄ between the bracketing lines.
        let n0 = xs[jl];
        let n1 = xs[jl + 1];
        let dn = n1 - n0;
        let value = hermite_eval(n0, n1, v[jl], v[jl + 1], mj, mj1, nbar);
        let t = (nbar - n0) / dn;
        let t2 = t * t;
        let t3 = t2 * t;
        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;
        // The N̄ basis depends only on nbar, so the β derivative chains through the values
        // and the N̄ slopes.
        let dvalue_dbeta = h00 * dv[jl] + h01 * dv[jl + 1] + h10 * dn * dmj + h11 * dn * dmj1;
        (value, dvalue_dbeta)
    }

    /// Solve `qty(nbar, β) = target` for `β ∈ [0, 1]` by Newton with a bracket and bisection
    /// fallback (tolerance 1e-13 in `β`, at most 60 iterations).
    fn solve_beta(&self, nbar: f64, target: f64, qty: Qty) -> f64 {
        let g = |b: f64| self.surface(nbar, b, qty).0 - target;
        let (mut lo, mut hi) = (0.0f64, 1.0f64);
        let g_lo = g(lo);
        let g_hi = g(hi);
        if g_lo == 0.0 {
            return lo;
        }
        if g_hi == 0.0 {
            return hi;
        }
        let mut b = 0.5;
        for _ in 0..SOLVE_MAX_ITER {
            let (val, dval) = self.surface(nbar, b, qty);
            let r = val - target;
            if r.abs() < SOLVE_TOL || (hi - lo) < SOLVE_TOL {
                break;
            }
            // Maintain the bracket: move the endpoint whose sign matches g(b).
            if (g_lo > 0.0) == (r > 0.0) {
                lo = b;
            } else {
                hi = b;
            }
            // Newton step, kept inside the bracket.
            let mut next = if dval != 0.0 && r.is_finite() {
                b - r / dval
            } else {
                0.5 * (lo + hi)
            };
            if !(next > lo && next < hi) || !next.is_finite() {
                next = 0.5 * (lo + hi);
            }
            b = next;
        }
        b
    }

    /// Backward characteristic: pressure build-up `Π̂` for corrected flow `W̄` (kg/s) at
    /// corrected speed `N̄` (rad/s), with the slope `∂Π̂/∂W̄` (s/kg), the corrected actual
    /// work `Δh̄` and the region (design document section 5).
    #[must_use]
    pub fn backward(&self, w_corr_kg_per_s: f64, nbar: f64) -> CharPoint {
        let n = nbar / self.omega_corr_max;
        let (w_zs, _) = self.surface(nbar, 0.0, Qty::W);
        let (pi_zs, _) = self.surface(nbar, 0.0, Qty::Pi);
        let (w_sw, dw_db1) = self.surface(nbar, 1.0, Qty::W);
        let (pi_sw, dpi_db1) = self.surface(nbar, 1.0, Qty::Pi);
        // Edge slope (∂Π/∂β)/(∂W̄/∂β) at β = 1, for the beyond-choke exponential.
        let slope_beta1 = dpi_db1 / dw_db1;

        let w = w_corr_kg_per_s;
        let (pi, dpi_dw, region, delta_h, beta, continued) = if w < 0.0 {
            // Reverse flow: the 4.2 turbine-like branch with the table's Π_c0, K0, Kt.
            let (pi, dpi_dw) =
                reverse_flow_pi(w, self.pi_c0, self.k0, self.kt, self.u_cap, self.w_corr_max);
            // Work continued linearly in W̄ from the β = 0 edge.
            let (h_edge, _) = self.surface(nbar, 0.0, Qty::H);
            let delta_h = h_edge + slope_h_at(self, nbar, 0.0) * (w - w_zs);
            (pi, dpi_dw, CompressorRegion::Reverse, delta_h, 0.0, true)
        } else if w < w_zs {
            // Unstable branch: cubic from Π_c0 to Π_ZS.
            let s = w / w_zs;
            let pi = self.pi_c0 + (pi_zs - self.pi_c0) * (3.0 * s * s - 2.0 * s * s * s);
            let dpi_dw = (pi_zs - self.pi_c0) * (6.0 * s - 6.0 * s * s) / w_zs;
            let (h_edge, _) = self.surface(nbar, 0.0, Qty::H);
            let delta_h = h_edge + slope_h_at(self, nbar, 0.0) * (w - w_zs);
            (pi, dpi_dw, CompressorRegion::Unstable, delta_h, 0.0, true)
        } else if w <= w_sw {
            // Ellipse region: solve W̄(N̄, β) = W̄.
            let beta = self.solve_beta(nbar, w, Qty::W);
            let (_, dw) = self.surface(nbar, beta, Qty::W);
            let (pi, dpi) = self.surface(nbar, beta, Qty::Pi);
            let dpi_dw = dpi / dw;
            let delta_h = self.surface(nbar, beta, Qty::H).0;
            (pi, dpi_dw, CompressorRegion::Ellipse, delta_h, beta, false)
        } else {
            // Beyond choke: exponential decay with σ from the β = 1 edge slope.
            let sigma = -slope_beta1 / pi_sw;
            let pi = pi_sw * exp(-sigma * (w - w_sw));
            let (h_edge, _) = self.surface(nbar, 1.0, Qty::H);
            let delta_h = h_edge + slope_h_at(self, nbar, 1.0) * (w - w_sw);
            (
                pi,
                -sigma * pi,
                CompressorRegion::BeyondChoke,
                delta_h,
                1.0,
                true,
            )
        };
        let region = if n > 1.0 {
            CompressorRegion::AboveMapSpeed
        } else {
            region
        };
        let e_per_speed = self.delta_h_per_speed(nbar, delta_h, beta, w, continued);
        CharPoint {
            pi,
            w_corr_kg_per_s: w,
            dpi_dw_s_per_kg: dpi_dw,
            e_j_per_kg: delta_h,
            e_per_speed,
            region,
        }
    }

    /// Forward characteristic: corrected flow `W̄` for pressure ratio `Π` (dimensionless) at
    /// corrected speed `N̄` (rad/s), with the slope, the corrected actual work and the region
    /// (design document section 5).
    #[must_use]
    pub fn forward(&self, pi: f64, nbar: f64) -> CharPoint {
        let n = nbar / self.omega_corr_max;
        let (w_zs, _) = self.surface(nbar, 0.0, Qty::W);
        let (pi_zs, _) = self.surface(nbar, 0.0, Qty::Pi);
        let (w_sw, _) = self.surface(nbar, 1.0, Qty::W);
        let (pi_sw, _) = self.surface(nbar, 1.0, Qty::Pi);
        let (_, dw_db1) = self.surface(nbar, 1.0, Qty::W);
        let (_, dpi_db1) = self.surface(nbar, 1.0, Qty::Pi);
        let slope_beta1 = dpi_db1 / dw_db1;

        let alpha = 0.15 * self.pi_max / self.w_corr_max;
        let (w, dpi_dw, region, delta_h, beta, continued) = if pi > pi_zs {
            // Linear branch above the zero-slope line.
            let w = w_zs - (pi - pi_zs) / alpha;
            let (h_edge, _) = self.surface(nbar, 0.0, Qty::H);
            let delta_h = h_edge + slope_h_at(self, nbar, 0.0) * (w - w_zs);
            (w, -alpha, CompressorRegion::SurgeLinear, delta_h, 0.0, true)
        } else if pi < pi_sw {
            // Beyond choke: invert the exponential.
            let sigma = -slope_beta1 / pi_sw;
            let w = w_sw + log(pi_sw / pi) / sigma;
            let (h_edge, _) = self.surface(nbar, 1.0, Qty::H);
            let delta_h = h_edge + slope_h_at(self, nbar, 1.0) * (w - w_sw);
            (
                w,
                -sigma * pi,
                CompressorRegion::BeyondChoke,
                delta_h,
                1.0,
                true,
            )
        } else {
            // Ellipse region: solve Π(N̄, β) = Π.
            let beta = self.solve_beta(nbar, pi, Qty::Pi);
            let (w, dw) = self.surface(nbar, beta, Qty::W);
            let (_, dpi) = self.surface(nbar, beta, Qty::Pi);
            let dpi_dw = dpi / dw;
            let delta_h = self.surface(nbar, beta, Qty::H).0;
            (w, dpi_dw, CompressorRegion::Ellipse, delta_h, beta, false)
        };
        let region = if n > 1.0 {
            CompressorRegion::AboveMapSpeed
        } else {
            region
        };
        let e_per_speed = self.delta_h_per_speed(nbar, delta_h, beta, w, continued);
        CharPoint {
            pi,
            w_corr_kg_per_s: w,
            dpi_dw_s_per_kg: dpi_dw,
            e_j_per_kg: delta_h,
            e_per_speed,
            region,
        }
    }

    /// `Δh̄ / N̄` (J s/(kg rad)) at the operating point, replaced below `1e-6 N̄_1` by its
    /// `N̄ → 0` limit at the operating beta (design document section 5: `Δh̄ = 0` on `N̄ = 0`,
    /// so the quotient is finite and tends to the Hermite slope in `N̄` at `N̄ = 0`).
    /// `beta` is 0 on the reverse-flow and unstable edges, the solved beta inside the table
    /// and 1 on the beyond-choke edge. `continued` marks the operating points whose work is
    /// continued outside the table; there the limit adds the derivative of the linear
    /// continuation in flow, `(∂²Δh̄/∂N̄∂β)/(∂W̄/∂β)` at the edge times `(w − W̄(0, beta))`,
    /// so the torque is continuous across the switch.
    fn delta_h_per_speed(
        &self,
        nbar: f64,
        delta_h: f64,
        beta: f64,
        w: f64,
        continued: bool,
    ) -> f64 {
        if self.speed_lines.len() < 2 {
            return 0.0;
        }
        let n1 = self.speed_lines[1];
        if nbar < 1.0e-6 * n1 {
            // The N̄-direction Hermite slope at the zero-speed line at the current beta:
            // Δh̄ = 0 on N̄ = 0, so the slope is the one-sided secant from N̄ = 0 to the
            // first speed line at that beta.
            let (h0, dh0_db) = self.surface(0.0, beta, Qty::H);
            let (h1, dh1_db) = self.surface(n1, beta, Qty::H);
            let mut s = (h1 - h0) / n1;
            if continued {
                // The work continues linearly in W̄ from the edge with the edge's slope
                // (∂Δh̄/∂β)/(∂W̄/∂β); its N̄ derivative at N̄ = 0 adds the mixed term
                // (∂²Δh̄/∂N̄∂β)/(∂W̄/∂β) · (w − W̄(0, beta)), the limit of the quotient.
                let (w0, dw0_db) = self.surface(0.0, beta, Qty::W);
                s += (dh1_db - dh0_db) / n1 / dw0_db * (w - w0);
            }
            s
        } else {
            delta_h / nbar
        }
    }
}

/// `(∂Δh̄/∂β)` at `(nbar, beta)` divided by `(∂W̄/∂β)`, the work slope in flow used to
/// continue `Δh̄` linearly outside the table.
fn slope_h_at(t: &TableCompressor, nbar: f64, beta: f64) -> f64 {
    let (_, dh_db) = t.surface(nbar, beta, Qty::H);
    let (_, w_db) = t.surface(nbar, beta, Qty::W);
    dh_db / w_db
}
