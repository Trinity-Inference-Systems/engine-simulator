//! Valve lift profiles and effective flow areas (crank-angle design, Section 3).
//!
//! The lift rises and falls as `L(φ) = L_max sin²(π φ / Δ)` over the open duration `Δ`
//! from the opening angle (C2): zero lift and zero lift rate at both events, so the flow
//! area is continuously differentiable in crank angle. The effective area is the curtain
//! area `π d L` at low lift, bounded by the port area `π d² / 4` at high lift through the
//! smooth combination `C_d π d L / √(1 + (4 L / d)²)` (C2).
//!
//! A valve may instead follow a tabulated lift shape ([`LiftShape`]): the lift over peak
//! lift sampled at equal fractions of the open duration, interpolated by a monotone
//! piecewise cubic (Fritsch–Carlson), scaled to the valve's peak lift and stretched over
//! its open duration.

use std::f64::consts::PI;

use libm::{sin, sqrt};

use crate::error::CycleError;

/// Largest number of samples of a [`LiftShape`].
pub const LIFT_SHAPE_MAX_POINTS: usize = 129;

/// A tabulated lift shape: lift over peak lift `s_k = L/L_max` at the equally spaced
/// fractions `x_k = k/(n − 1)` of the open duration, `k = 0..n`.
///
/// The samples lie in `[0, 1]`, the first and the last are zero (closed at both events)
/// and the largest is one, so the valve's peak lift is the table's peak. Between samples
/// the shape is the monotone piecewise cubic Hermite interpolant of Fritsch and Carlson:
/// continuous with a continuous first derivative, monotone between samples where the
/// samples are, never below zero; the end slopes are the one-sided three-point estimates
/// with the same limiter. Outside `[0, 1]` the valve is shut and the shape is zero. Its
/// error against a smooth curve it samples falls at least as the square of the spacing
/// (the limited slopes are first-order accurate next to extrema): 7e-4 of the peak with
/// 33 samples of `sin²`, 4.5e-5 with 129.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiftShape {
    n: usize,
    s: [f64; LIFT_SHAPE_MAX_POINTS],
    slope: [f64; LIFT_SHAPE_MAX_POINTS],
}

impl LiftShape {
    /// The shape of the samples `s` (dimensionless), equally spaced over the open
    /// duration from opening to closing.
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidParameter`] for fewer than 3 or more than
    /// [`LIFT_SHAPE_MAX_POINTS`] samples, a sample outside `[0, 1]` or not finite, a
    /// non-zero first or last sample, or a largest sample other than 1.
    pub fn new(s: &[f64]) -> Result<Self, CycleError> {
        let n = s.len();
        let bad = |name: &'static str, value: f64| CycleError::InvalidParameter { name, value };
        if !(3..=LIFT_SHAPE_MAX_POINTS).contains(&n) {
            return Err(bad("lift_shape.len", n as f64));
        }
        if let Some(&v) = s
            .iter()
            .find(|v| !(v.is_finite() && (0.0..=1.0).contains(*v)))
        {
            return Err(bad("lift_shape", v));
        }
        if s[0] != 0.0 || s[n - 1] != 0.0 {
            return Err(bad("lift_shape.ends", s[0].max(s[n - 1])));
        }
        let peak = s.iter().copied().fold(0.0, f64::max);
        if peak != 1.0 {
            return Err(bad("lift_shape.peak", peak));
        }
        let h = 1.0 / (n - 1) as f64;
        let mut d = [0.0; LIFT_SHAPE_MAX_POINTS];
        for k in 0..n - 1 {
            d[k] = (s[k + 1] - s[k]) / h;
        }
        let mut slope = [0.0; LIFT_SHAPE_MAX_POINTS];
        // Interior: harmonic mean of the neighbouring secants where they agree in sign,
        // zero at a local extremum (Fritsch–Carlson with equal spacing).
        for k in 1..n - 1 {
            slope[k] = if d[k - 1] * d[k] > 0.0 {
                2.0 * d[k - 1] * d[k] / (d[k - 1] + d[k])
            } else {
                0.0
            };
        }
        // Ends: one-sided three-point estimate, limited to keep the end segment monotone.
        let end = |d0: f64, d1: f64| {
            let m = 0.5 * (3.0 * d0 - d1);
            if m * d0 <= 0.0 {
                0.0
            } else if d0 * d1 <= 0.0 && m.abs() > 3.0 * d0.abs() {
                3.0 * d0
            } else {
                m
            }
        };
        slope[0] = end(d[0], d[1]);
        slope[n - 1] = -end(-d[n - 2], -d[n - 3]);
        let mut table = [0.0; LIFT_SHAPE_MAX_POINTS];
        table[..n].copy_from_slice(s);
        Ok(Self { n, s: table, slope })
    }

    /// The shape (dimensionless) at fraction `x` of the open duration; zero outside
    /// `[0, 1]`.
    #[must_use]
    pub fn at(&self, x: f64) -> f64 {
        if !(0.0..=1.0).contains(&x) {
            return 0.0;
        }
        let m = (self.n - 1) as f64;
        let u = x * m;
        // Segment index; the last sample belongs to the last segment.
        let k = (u as usize).min(self.n - 2);
        let h = 1.0 / m;
        let t = u - k as f64;
        let t2 = t * t;
        let t3 = t2 * t;
        let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = -2.0 * t3 + 3.0 * t2;
        let h11 = t3 - t2;
        let v = h00 * self.s[k]
            + h10 * h * self.slope[k]
            + h01 * self.s[k + 1]
            + h11 * h * self.slope[k + 1];
        v.max(0.0)
    }
}

/// How the lift of a valve varies over its open duration.
///
/// The table is held inline so that valves stay `Copy` and lift evaluation never follows
/// a pointer; a bank holds two valves, so the size does not matter.
#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)]
pub enum LiftLaw {
    /// `L_max sin²(π φ / Δ)` (C2).
    Sin2,
    /// `L_max s(φ / Δ)` with a tabulated shape `s`.
    Table(LiftShape),
}

/// Full cycle of a four-stroke engine (rad).
pub const CYCLE_RAD: f64 = 4.0 * PI;

/// Wraps an angle into `[0, 4π)`.
#[must_use]
pub fn wrap_cycle(theta: f64) -> f64 {
    let w = theta % CYCLE_RAD;
    if w < 0.0 { w + CYCLE_RAD } else { w }
}

/// One valve of a cylinder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Valve {
    d_m: f64,
    l_max_m: f64,
    cd: f64,
    open_rad: f64,
    dur_rad: f64,
    lift: LiftLaw,
}

/// The parameters of one valve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ValveSpec {
    /// Head diameter (m).
    pub d_m: f64,
    /// Peak lift (m).
    pub l_max_m: f64,
    /// Discharge coefficient on the effective area (dimensionless).
    pub cd: f64,
    /// Opening angle in the cylinder's cycle (deg after firing top dead centre, any
    /// value; wrapped into [0, 720)).
    pub open_deg: f64,
    /// Closing angle (deg after firing top dead centre; wrapped like the opening).
    pub close_deg: f64,
    /// Lift over the open duration: the analytic `sin²` law or a tabulated shape.
    pub lift: LiftLaw,
}

impl Valve {
    /// The valve of `spec`.
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidParameter`] for a non-positive diameter or lift, a discharge
    /// coefficient outside (0, 1.2], or a zero open duration.
    pub fn new(spec: &ValveSpec) -> Result<Self, CycleError> {
        for (name, v) in [("d_m", spec.d_m), ("l_max_m", spec.l_max_m)] {
            if !(v.is_finite() && v > 0.0) {
                return Err(CycleError::InvalidParameter { name, value: v });
            }
        }
        if !(spec.cd.is_finite() && spec.cd > 0.0 && spec.cd <= 1.2) {
            return Err(CycleError::InvalidParameter {
                name: "cd",
                value: spec.cd,
            });
        }
        if !(spec.open_deg.is_finite() && spec.close_deg.is_finite()) {
            return Err(CycleError::InvalidParameter {
                name: "open_deg",
                value: spec.open_deg,
            });
        }
        let open = wrap_cycle(spec.open_deg.to_radians());
        let dur = wrap_cycle(spec.close_deg.to_radians() - open);
        if !(dur.is_finite() && dur > 0.0) {
            return Err(CycleError::InvalidParameter {
                name: "close_deg",
                value: spec.close_deg,
            });
        }
        Ok(Self {
            d_m: spec.d_m,
            l_max_m: spec.l_max_m,
            cd: spec.cd,
            open_rad: open,
            dur_rad: dur,
            lift: spec.lift,
        })
    }

    /// Opening angle (rad, in [0, 4π)).
    #[must_use]
    pub fn open_rad(&self) -> f64 {
        self.open_rad
    }

    /// Closing angle (rad, in [0, 4π)).
    #[must_use]
    pub fn close_rad(&self) -> f64 {
        wrap_cycle(self.open_rad + self.dur_rad)
    }

    /// Lift (m) at local cycle angle `theta` (rad).
    #[must_use]
    pub fn lift_m(&self, theta: f64) -> f64 {
        let phi = wrap_cycle(theta - self.open_rad);
        if phi < self.dur_rad {
            match &self.lift {
                LiftLaw::Sin2 => {
                    let s = sin(PI * phi / self.dur_rad);
                    self.l_max_m * s * s
                }
                LiftLaw::Table(shape) => self.l_max_m * shape.at(phi / self.dur_rad),
            }
        } else {
            0.0
        }
    }

    /// Effective flow area `C_d π d L / √(1 + (4L/d)²)` (m^2) at lift `l_m`.
    #[must_use]
    pub fn area_at_lift_m2(&self, l_m: f64) -> f64 {
        let x = 4.0 * l_m / self.d_m;
        self.cd * PI * self.d_m * l_m / sqrt(1.0 + x * x)
    }

    /// Effective flow area (m^2) at local cycle angle `theta` (rad).
    #[must_use]
    pub fn area_m2(&self, theta: f64) -> f64 {
        self.area_at_lift_m2(self.lift_m(theta))
    }

    /// Peak lift (m).
    #[must_use]
    pub fn l_max_m(&self) -> f64 {
        self.l_max_m
    }
}
