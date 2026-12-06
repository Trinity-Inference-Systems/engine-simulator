//! Transfer functions (sensors design, Section 4.4).
//!
//! Thermistors (Q1, Q2): `ln R` linear in `1/T` between the table points, the end
//! segments extended (constant β), exact at every point and strictly monotone; the
//! controller inverts the same curve. Ratiometric pressure sensors (Q5):
//! `V = V_sup (0.1 + 0.8 (p − p_min)/(p_max − p_min))`. Potentiometer (Q30):
//! `V = V_sup (lo + span x)`. Level (Q17): a fixed voltage dry or wet. Divider: a fraction
//! of a voltage (supply and battery monitors, Q10).

use crate::error::SensorError;

/// A thermistor curve: `(1/T, ln R)` points ascending in `1/T` (descending in `T`).
#[derive(Clone, Debug, PartialEq)]
pub struct ThermistorTable {
    pts: Vec<(f64, f64)>,
}

impl ThermistorTable {
    /// The curve through `(T, R)` points (K, Ω), strictly ascending in temperature and
    /// strictly descending in resistance.
    ///
    /// # Errors
    ///
    /// [`SensorError::BadTable`] otherwise.
    pub fn new(points_t_k_r_ohm: &[(f64, f64)]) -> Result<Self, SensorError> {
        if points_t_k_r_ohm.len() < 2 {
            return Err(SensorError::BadTable("fewer than two points".into()));
        }
        for &(t, r) in points_t_k_r_ohm {
            if !(t.is_finite() && r.is_finite() && t > 0.0 && r > 0.0) {
                return Err(SensorError::BadTable(format!(
                    "point ({t:?}, {r:?}) must be finite and positive"
                )));
            }
        }
        for w in points_t_k_r_ohm.windows(2) {
            if !(w[1].0 > w[0].0
                && w[1].1 < w[0].1
                && 1.0 / w[0].0 > 1.0 / w[1].0
                && libm::log(w[0].1) > libm::log(w[1].1))
            {
                return Err(SensorError::BadTable(format!(
                    "points {:?} and {:?} are not strictly monotone",
                    w[0], w[1]
                )));
            }
        }
        let mut pts: Vec<(f64, f64)> = points_t_k_r_ohm
            .iter()
            .map(|&(t, r)| (1.0 / t, libm::log(r)))
            .collect();
        pts.reverse();
        Ok(Self { pts })
    }

    fn segment_by_x(&self, x: f64) -> usize {
        let n = self.pts.len();
        let mut i = 0;
        while i + 2 < n && x > self.pts[i + 1].0 {
            i += 1;
        }
        i
    }

    fn segment_by_y(&self, y: f64) -> usize {
        let n = self.pts.len();
        let mut i = 0;
        while i + 2 < n && y > self.pts[i + 1].1 {
            i += 1;
        }
        i
    }

    /// Resistance (Ω) at temperature `t_k` (K).
    #[must_use]
    pub fn resistance(&self, t_k: f64) -> f64 {
        let x = 1.0 / t_k.max(1.0);
        let i = self.segment_by_x(x);
        let (a, b) = (self.pts[i], self.pts[i + 1]);
        libm::exp(a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0))
    }

    /// Temperature (K) at resistance `r_ohm` (Ω), the inverse of [`Self::resistance`].
    #[must_use]
    pub fn temperature(&self, r_ohm: f64) -> f64 {
        if r_ohm.is_nan() || r_ohm <= 0.0 {
            return 5000.0;
        }
        if r_ohm.is_infinite() {
            return 1.0;
        }
        let y = libm::log(r_ohm);
        let i = self.segment_by_y(y);
        let (a, b) = (self.pts[i], self.pts[i + 1]);
        let inv_t = (a.0 + (b.0 - a.0) * (y - a.1) / (b.1 - a.1)).max(1.0 / 5000.0);
        1.0 / inv_t
    }
}

/// A transfer function from the element output to a resistance or voltage.
#[derive(Clone, Debug, PartialEq)]
pub enum Transfer {
    /// NTC thermistor: temperature (K) to resistance (Ω).
    Thermistor(ThermistorTable),
    /// Ratiometric: pressure (Pa) to `V_sup (lo + span (p − p_min)/(p_max − p_min))`.
    Ratiometric {
        /// Pressure at the low end (Pa).
        p_min: f64,
        /// Pressure at the high end (Pa).
        p_max: f64,
        /// Output at `p_min` as a fraction of the supply (0.1, Q5).
        lo: f64,
        /// Span as a fraction of the supply (0.8, Q5).
        span: f64,
    },
    /// Potentiometer: position in [0, 1] to `V_sup (lo + span x)`.
    Potentiometer {
        /// Output at 0 as a fraction of the supply.
        lo: f64,
        /// Span as a fraction of the supply.
        span: f64,
    },
    /// Level switch: `wet_v` (V) when the input is above 0.5, else `dry_v`.
    Level {
        /// Output dry (V).
        dry_v: f64,
        /// Output wet (V).
        wet_v: f64,
    },
    /// Divider: the input voltage times `ratio`.
    Divider {
        /// Ratio.
        ratio: f64,
    },
}

impl Transfer {
    /// Transfer output (Ω for thermistors, else V) at element output `x` with sensor
    /// supply `v_sup` (V).
    #[must_use]
    pub fn eval(&self, x: f64, v_sup: f64) -> f64 {
        match self {
            Self::Thermistor(t) => t.resistance(x),
            Self::Ratiometric {
                p_min,
                p_max,
                lo,
                span,
            } => {
                let dp = p_max - p_min;
                let frac = if dp.is_finite() && dp != 0.0 {
                    (x - p_min) / dp
                } else {
                    0.0
                };
                v_sup * (lo + span * frac)
            }
            Self::Potentiometer { lo, span } => v_sup * (lo + span * x),
            Self::Level { dry_v, wet_v } => {
                if x > 0.5 {
                    *wet_v
                } else {
                    *dry_v
                }
            }
            Self::Divider { ratio } => x * ratio,
        }
    }

    /// Whether the transfer output is a resistance (thermistor) rather than a voltage.
    #[must_use]
    pub fn is_resistive(&self) -> bool {
        matches!(self, Self::Thermistor(_))
    }
}
