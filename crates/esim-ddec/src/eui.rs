//! Electronic unit injectors (DQ8): a cam-driven plunger per cylinder whose spill valve the
//! ECM closes by a solenoid pulse; fuel is delivered while the valve is closed, at a rate
//! per crank angle, after the solenoid's response time. The ECM measures each injector's
//! response time (the beginning of injection it detects on the solenoid current), adds it
//! to the pulse, and logs a response time long (FMI 0, flash 61) or short (FMI 1, flash 71)
//! [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.125]. Within the limits the
//! measured time compensates exactly; beyond them the compensation is held at the limit
//! and the delivered fuel moves by the rate times the uncompensated time.

/// The injectors of one engine.
#[derive(Clone, Debug, PartialEq)]
pub struct Injectors {
    /// Delivery per crank angle (kg/rad).
    pub rate_kg_per_rad: f64,
    /// Nominal response time (s).
    pub t_nominal_s: f64,
    /// Limits of the measured response time: short, long (s).
    pub limits_s: (f64, f64),
    /// Actual response time per cylinder (s) (fault hook).
    pub actual_s: Vec<f64>,
}

impl Injectors {
    /// `n` sound injectors.
    #[must_use]
    pub fn new(n: usize, rate_kg_per_rad: f64, t_nominal_s: f64, limits_s: (f64, f64)) -> Self {
        Self {
            rate_kg_per_rad,
            t_nominal_s,
            limits_s,
            actual_s: vec![t_nominal_s; n],
        }
    }

    /// Solenoid pulse (s) the ECM commands for `q` (kg per cycle) at `omega` (rad/s) on
    /// cylinder `i`, with its measured response time held within the limits.
    #[must_use]
    pub fn pulse_s(&self, i: usize, q: f64, omega: f64) -> f64 {
        let Some(&actual) = self.actual_s.get(i) else {
            return 0.0;
        };
        if !(q.is_finite()
            && omega.is_finite()
            && self.rate_kg_per_rad.is_finite()
            && actual.is_finite()
            && q > 0.0
            && omega > 0.0
            && self.rate_kg_per_rad > 0.0)
        {
            return 0.0;
        }
        let (lo, hi) = (
            self.limits_s.0.min(self.limits_s.1),
            self.limits_s.0.max(self.limits_s.1),
        );
        let comp = if lo.is_finite() && hi.is_finite() {
            actual.clamp(lo, hi)
        } else {
            actual
        };
        q / (self.rate_kg_per_rad * omega) + comp
    }

    /// Fuel (kg per cycle) cylinder `i` delivers for command `q` at `omega`, tapering
    /// fast-injector uncompensated excess smoothly to zero as `q -> 0+` so there is no
    /// step discontinuity at the minimum fuel boundary.
    #[must_use]
    pub fn delivered_for(&self, i: usize, q: f64, omega: f64) -> f64 {
        let Some(&actual) = self.actual_s.get(i) else {
            return 0.0;
        };
        if !(q.is_finite()
            && omega.is_finite()
            && self.rate_kg_per_rad.is_finite()
            && actual.is_finite()
            && q > 0.0
            && omega > 0.0
            && self.rate_kg_per_rad > 0.0)
        {
            return 0.0;
        }
        let t_fuel = q / (self.rate_kg_per_rad * omega);
        let (lo, hi) = (
            self.limits_s.0.min(self.limits_s.1),
            self.limits_s.0.max(self.limits_s.1),
        );
        let comp = if lo.is_finite() && hi.is_finite() {
            actual.clamp(lo, hi)
        } else {
            actual
        };
        let dt_err = comp - actual;
        let eff_err = if dt_err > 0.0 {
            let denom = 0.25 * self.t_nominal_s;
            let scale = if denom.is_finite() && denom > 0.0 {
                (t_fuel / denom).clamp(0.0, 1.0)
            } else {
                1.0
            };
            dt_err * scale
        } else {
            dt_err
        };
        (self.rate_kg_per_rad * omega * (t_fuel + eff_err)).max(0.0)
    }

    /// Mean fuel over the cylinders (kg per cycle) for the command `q` at `omega`.
    #[must_use]
    pub fn mean_delivered(&self, q: f64, omega: f64) -> f64 {
        if self.actual_s.is_empty()
            || !q.is_finite()
            || !omega.is_finite()
            || q <= 0.0
            || omega <= 0.0
        {
            return 0.0;
        }
        let n = self.actual_s.len() as f64;
        (0..self.actual_s.len())
            .map(|i| self.delivered_for(i, q, omega))
            .sum::<f64>()
            / n
    }

    /// Writes each cylinder's delivered-fuel ratio relative to [`Self::mean_delivered`]
    /// into `out` (1.0 when zero mean fuel is delivered), for crank-angle per-cylinder
    /// fuelling without allocating.
    pub fn per_cylinder_factors(&self, q: f64, omega: f64, out: &mut [f64]) {
        let mean = self.mean_delivered(q, omega);
        if mean <= 0.0 {
            out.fill(1.0);
            return;
        }
        for (i, dst) in out.iter_mut().enumerate().take(self.actual_s.len()) {
            *dst = self.delivered_for(i, q, omega) / mean;
        }
    }
}
