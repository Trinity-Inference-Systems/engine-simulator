//! Tooth edges of the crank and pump wheels at the mean-value level (sensors design,
//! Section 4.7, Q14).
//!
//! Edge angles are fixed at build. The edges of `[t_{k−1}, t_k)` come from the cubic
//! Hermite interpolant of crank angle and speed between the two tick boundaries, solved
//! for each edge angle by bisection to 1 ns, and are timestamped by the controller's
//! timer at 1 µs resolution (truncation). M6 replaces the interpolant by the crank-angle
//! model without changing the interface.

use std::f64::consts::PI;

use crate::error::SensorError;

/// Capacity of an edge buffer (edges per tick).
pub const EDGE_CAPACITY: usize = 64;

/// The edges a wheel produced in one tick, as timer timestamps (µs from t = 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeBuf {
    t_us: [u64; EDGE_CAPACITY],
    n: usize,
}

impl Default for EdgeBuf {
    fn default() -> Self {
        Self {
            t_us: [0; EDGE_CAPACITY],
            n: 0,
        }
    }
}

impl EdgeBuf {
    /// The timestamps, ascending.
    #[must_use]
    pub fn as_slice(&self) -> &[u64] {
        &self.t_us[..self.n]
    }

    /// Empties the buffer.
    pub fn clear(&mut self) {
        self.n = 0;
    }

    /// Appends a timestamp, keeping the buffer ascending; edges beyond the capacity are
    /// dropped (a tick never carries that many at engine speeds).
    pub fn push(&mut self, t_us: u64) {
        if self.n == EDGE_CAPACITY {
            return;
        }
        let mut i = self.n;
        while i > 0 && self.t_us[i - 1] > t_us {
            self.t_us[i] = self.t_us[i - 1];
            i -= 1;
        }
        self.t_us[i] = t_us;
        self.n += 1;
    }
}

/// A toothed wheel.
#[derive(Clone, Debug, PartialEq)]
pub struct WheelSpec {
    /// Edge angles on the wheel (rad), ascending in `[0, 2π)`.
    pub angles_rad: Vec<f64>,
    /// Wheel turns per crank turn (1 crank, 0.5 pump).
    pub ratio: f64,
}

impl WheelSpec {
    /// The crank wheel of Q14: `positions` positions at equal spacing, the last `missing`
    /// without a tooth. Produces an empty wheel (rejected by [`crate::SensorBank::build`])
    /// when `positions == 0` or `missing >= positions`.
    #[must_use]
    pub fn crank(positions: usize, missing: usize) -> Self {
        if positions == 0 || missing >= positions {
            return Self {
                angles_rad: Vec::new(),
                ratio: 1.0,
            };
        }
        let step = 2.0 * PI / positions as f64;
        Self {
            angles_rad: (0..positions - missing).map(|i| i as f64 * step).collect(),
            ratio: 1.0,
        }
    }

    /// Validated crank wheel constructor.
    ///
    /// # Errors
    ///
    /// [`SensorError::BadParameter`] if `positions == 0` or `missing >= positions`.
    pub fn try_crank(positions: usize, missing: usize) -> Result<Self, SensorError> {
        if positions == 0 || missing >= positions {
            return Err(SensorError::BadParameter(format!(
                "invalid crank wheel: positions={positions}, missing={missing}"
            )));
        }
        Ok(Self::crank(positions, missing))
    }

    /// The pump wheel of Q14: `notches` equal notches at half crank speed and one extra
    /// notch half a spacing after the reference notch (at 0). Produces an empty wheel
    /// (rejected by [`crate::SensorBank::build`]) when `notches == 0`.
    #[must_use]
    pub fn pump(notches: usize) -> Self {
        if notches == 0 {
            return Self {
                angles_rad: Vec::new(),
                ratio: 0.5,
            };
        }
        let step = 2.0 * PI / notches as f64;
        let mut a: Vec<f64> = (0..notches).map(|i| i as f64 * step).collect();
        a.insert(1, 0.5 * step);
        Self {
            angles_rad: a,
            ratio: 0.5,
        }
    }

    /// Validated pump wheel constructor.
    ///
    /// # Errors
    ///
    /// [`SensorError::BadParameter`] if `notches == 0`.
    pub fn try_pump(notches: usize) -> Result<Self, SensorError> {
        if notches == 0 {
            return Err(SensorError::BadParameter(
                "invalid pump wheel: notches must be at least 1".into(),
            ));
        }
        Ok(Self::pump(notches))
    }

    /// Checks that the wheel has a positive finite ratio and non-empty strictly ascending
    /// edge angles in `[0, 2π)`.
    ///
    /// # Errors
    ///
    /// [`SensorError::BadParameter`] otherwise.
    pub fn validate(&self) -> Result<(), SensorError> {
        if !(self.ratio.is_finite() && self.ratio > 0.0) {
            return Err(SensorError::BadParameter(format!(
                "wheel ratio {:?} must be finite and positive",
                self.ratio
            )));
        }
        if self.angles_rad.is_empty() {
            return Err(SensorError::BadParameter(
                "wheel must have at least one edge angle".into(),
            ));
        }
        let two_pi = 2.0 * PI;
        for &a in &self.angles_rad {
            if !(a.is_finite() && (0.0..two_pi).contains(&a)) {
                return Err(SensorError::BadParameter(format!(
                    "wheel edge angle {a:?} out of [0, 2π)"
                )));
            }
        }
        for w in self.angles_rad.windows(2) {
            if w[1] <= w[0] {
                return Err(SensorError::BadParameter(format!(
                    "wheel edge angles {:?} and {:?} are not strictly ascending",
                    w[0], w[1]
                )));
            }
        }
        Ok(())
    }
}

/// Cubic Hermite interpolant of angle over one tick: `θ(s)` for `s ∈ [0, 1]`.
#[derive(Clone, Copy, Debug)]
pub struct Hermite {
    /// Angle at the start (rad).
    pub th0: f64,
    /// Angle at the end (rad).
    pub th1: f64,
    /// Speed at the start times the tick (rad).
    pub m0: f64,
    /// Speed at the end times the tick (rad).
    pub m1: f64,
}

impl Hermite {
    /// `θ(s)`.
    #[must_use]
    pub fn at(&self, s: f64) -> f64 {
        let s2 = s * s;
        let s3 = s2 * s;
        (2.0 * s3 - 3.0 * s2 + 1.0) * self.th0
            + (s3 - 2.0 * s2 + s) * self.m0
            + (-2.0 * s3 + 3.0 * s2) * self.th1
            + (s3 - s2) * self.m1
    }

    /// The fraction `s` at which `θ(s) = target`, by bisection to `tol` (requires
    /// `θ(0) ≤ target < θ(1)`).
    #[must_use]
    pub fn solve(&self, target: f64, tol: f64) -> f64 {
        if !target.is_finite() {
            return 0.0;
        }
        let tol = if tol.is_finite() && tol > 0.0 {
            tol
        } else {
            0.0
        };
        let (mut lo, mut hi) = (0.0f64, 1.0f64);
        for _ in 0..64 {
            if hi - lo <= tol {
                break;
            }
            let mid = 0.5 * (lo + hi);
            if self.at(mid) <= target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
}

/// Wheel faults.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WheelFaults {
    /// Open circuit: no edges.
    pub open: bool,
    /// One tooth index that gives no edge.
    pub missing_tooth: Option<usize>,
    /// Extra edges at this Poisson rate (1/s).
    pub extra_rate_per_s: f64,
    /// Angular offset of the wheel on its hub (rad of the wheel).
    pub offset_rad: f64,
}

/// Emits the edges of `wheel` over one tick into `out`: the wheel angle runs over the
/// Hermite interpolant `h` of crank angle, the tick starts at `t0_ns` and lasts `dt_ns`.
pub fn emit(
    wheel: &WheelSpec,
    faults: &WheelFaults,
    h: &Hermite,
    t0_ns: u64,
    dt_ns: u64,
    out: &mut EdgeBuf,
) {
    if faults.open || dt_ns == 0 || wheel.angles_rad.is_empty() {
        return;
    }
    let r = wheel.ratio;
    let off = faults.offset_rad;
    if !(r.is_finite()
        && r > 0.0
        && off.is_finite()
        && h.th0.is_finite()
        && h.th1.is_finite()
        && h.m0.is_finite()
        && h.m1.is_finite())
    {
        return;
    }
    // Wheel angle range [a0, a1).
    let a0 = r * h.th0 - off;
    let a1 = r * h.th1 - off;
    if !a0.is_finite() || !a1.is_finite() || a1 <= a0 {
        return;
    }
    let two_pi = 2.0 * PI;
    let tol = 1.0 / dt_ns as f64;
    let mut m = libm::floor(a0 / two_pi) as i64;
    let m_end = libm::floor(a1 / two_pi) as i64;
    while m <= m_end && out.as_slice().len() < EDGE_CAPACITY {
        for (i, &e) in wheel.angles_rad.iter().enumerate() {
            if out.as_slice().len() >= EDGE_CAPACITY {
                break;
            }
            if faults.missing_tooth == Some(i) {
                continue;
            }
            let phi = two_pi * m as f64 + e;
            if phi >= a0 && phi < a1 {
                let s = h.solve((phi + off) / r, tol);
                let t_ns = t0_ns as f64 + s * dt_ns as f64;
                if t_ns.is_finite() && t_ns >= 0.0 {
                    out.push(libm::floor(t_ns / 1000.0) as u64);
                }
            }
        }
        if m == i64::MAX {
            break;
        }
        m += 1;
    }
}
