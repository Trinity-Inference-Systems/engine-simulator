//! The control law of the engine controller, moved unchanged from the M3 bench: an isochronous all-speed governor, the full-load torque
//! limit from the published curve, the smoke limit, and the one-tick delay.
//!
//! The controller runs once per controller tick on the values of tick `k` and produces
//! the fuel command `u_k` (kg per cylinder and cycle), which the plant uses over
//! `[t_{k+1}, t_{k+2})` (plant assembly design, section 7). The bench calls it with ideal
//! measurements (the M3 regression and calibration); [`crate::Ecu`] calls it with the
//! processed sensor values, a derate on the full-load fuel and fuel cuts (sensors design,
//! Section 5.7).
//!
//! - **Full-load limit.** The published full-load table gives torque and BSFC, so the fuel
//!   at full load is `q_fl = 4π · BSFC · T / z` (the same fuel the calibration feeds the
//!   plant at each table speed), interpolated linearly in speed. Below the table's lowest
//!   speed the curve is held at 480 N m and 219 g/kWh down to low idle (E12). This is the
//!   torque limit as the Level 16 controller's fuel-quantity form of its one torque curve
//!   [src:deere-ctm502-level16-hpcr-2015 p.179].
//! - **Smoke limit.** `q_smoke = m_air / (afr_s λ_smoke)` with the speed-density air per
//!   cylinder and cycle `m_air = η_n(n) p_im V_d / (z R T_im)` from the measured boost and
//!   intake temperature (cylinder design, Smoke-limited λ; E13).
//! - **Governor.** Isochronous PI on speed (`ecu.governor_droop`, isochronous): `q = K_p e +
//!   I`, `dI/dt = K_p K_i e`, with conditional integration while the output is limited.
//!   In pedal mode the demand is a fraction of `q_fl` and the governor only limits speed
//!   above high idle.

/// What the operator asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Demand {
    /// All-speed governor at this speed (rad/s), clamped to [low idle, high idle].
    Speed(f64),
    /// Pedal position in [0, 1]: that fraction of the full-load fuel.
    Pedal(f64),
}

/// Which limit set the last command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// The governor or the pedal.
    Demand,
    /// The full-load (torque) curve.
    FullLoad,
    /// The smoke limit.
    Smoke,
    /// No fuel (overspeed or negative demand).
    Zero,
}

/// Controller parameters (built by the bench from the parameter set's `controller` and
/// `cyl` groups).
#[derive(Clone, Debug, PartialEq)]
pub struct ControllerParams {
    /// Governor proportional gain (kg per cycle per rad/s).
    pub kp: f64,
    /// Governor integral rate (1/s).
    pub ki: f64,
    /// Low idle (rad/s).
    pub omega_low_idle: f64,
    /// High idle (rad/s).
    pub omega_high_idle: f64,
    /// Full-load fuel curve: (speed rad/s, fuel kg per cycle), ascending in speed.
    pub full_load: Vec<(f64, f64)>,
    /// Smoke-limited λ.
    pub lambda_smoke: f64,
    /// Stoichiometric air-fuel ratio of the fuel.
    pub afr_s: f64,
    /// Volumetric-efficiency speed polynomial `c_v0 + c_v1 n̂ + c_v2 n̂²` of the air
    /// estimate, `n̂ = n / 1000 rpm` (the plant's (A3)).
    pub c_v: [f64; 3],
    /// Displacement (m^3).
    pub v_d_m3: f64,
    /// Cylinders.
    pub n_cyl: f64,
    /// Gas constant of air (J/(kg K)).
    pub r_air: f64,
    /// Controller tick (s).
    pub dt_s: f64,
}

/// The controller state: the governor integral and the last limit.
#[derive(Clone, Debug)]
pub struct Controller {
    /// Parameters.
    pub p: ControllerParams,
    integral: f64,
    /// The limit that set the last command.
    pub limit: Limit,
    /// The unlimited demand of the last command (kg per cycle), at least 0.
    pub demand: f64,
}

impl Controller {
    /// A controller whose governor integral starts at `q0` (kg), so that a steady start
    /// holds its fuel.
    #[must_use]
    pub fn new(p: ControllerParams, q0: f64) -> Self {
        let q0 = if q0.is_finite() { q0.max(0.0) } else { 0.0 };
        Self {
            p,
            integral: q0,
            limit: Limit::Demand,
            demand: q0,
        }
    }

    /// Sets the governor integrator to `value` (bumpless tracking / anti-windup reset).
    pub fn track_integral(&mut self, value: f64) {
        self.integral = if value.is_finite() {
            value.max(0.0)
        } else {
            0.0
        };
    }

    /// Full-load fuel (kg per cycle) at `omega` (rad/s): linear in speed, held at the
    /// curve's ends.
    #[must_use]
    pub fn full_load_fuel(&self, omega: f64) -> f64 {
        let c = &self.p.full_load;
        if c.is_empty() || !omega.is_finite() {
            return 0.0;
        }
        let val = if omega <= c[0].0 {
            c[0].1
        } else {
            let mut out = c[c.len() - 1].1;
            for w in c.windows(2) {
                let (a, b) = (w[0], w[1]);
                if omega <= b.0 {
                    out = if b.0 > a.0 {
                        a.1 + (b.1 - a.1) * (omega - a.0) / (b.0 - a.0)
                    } else {
                        a.1
                    };
                    break;
                }
            }
            out
        };
        if val.is_finite() { val.max(0.0) } else { 0.0 }
    }

    /// Rated full-load fuel reference (kg per cycle) at `omega` (rad/s), excluding the
    /// high-idle governor runout ramp to zero. Equals [`Self::full_load_fuel`] up to rated
    /// speed and holds rated fuel across the high-idle droop region so load fraction
    /// (`q / q_fl`) and air-path/ICP targets do not read 100 % full load at no-load high idle.
    #[must_use]
    pub fn rated_full_load_fuel(&self, omega: f64) -> f64 {
        let c = &self.p.full_load;
        if c.is_empty() || !omega.is_finite() {
            return 0.0;
        }
        let end = if c.len() >= 2 && c[c.len() - 1].1 <= 0.0 {
            c.len() - 1
        } else {
            c.len()
        };
        let s = &c[..end];
        if s.is_empty() {
            return 0.0;
        }
        let val = if omega <= s[0].0 {
            s[0].1
        } else {
            let mut out = s[s.len() - 1].1;
            for w in s.windows(2) {
                let (a, b) = (w[0], w[1]);
                if omega <= b.0 {
                    out = if b.0 > a.0 {
                        a.1 + (b.1 - a.1) * (omega - a.0) / (b.0 - a.0)
                    } else {
                        a.1
                    };
                    break;
                }
            }
            out
        };
        if val.is_finite() { val.max(0.0) } else { 0.0 }
    }

    /// Smoke-limited fuel (kg per cycle) at boost `p_im` (Pa), intake temperature `t_im`
    /// (K) and crank speed `omega` (rad/s).
    #[must_use]
    pub fn smoke_fuel(&self, p_im: f64, t_im: f64, omega: f64) -> f64 {
        if !p_im.is_finite()
            || !t_im.is_finite()
            || !omega.is_finite()
            || p_im <= 0.0
            || t_im <= 0.0
            || omega < 0.0
        {
            return 0.0;
        }
        let p = &self.p;
        // Air per cylinder and cycle from speed density: η_n(n) ρ_im V_d / z.
        let n = omega * 30.0 / std::f64::consts::PI / 1000.0;
        let eta = (p.c_v[0] + p.c_v[1] * n + p.c_v[2] * n * n).max(0.0);
        let denom = p.r_air * t_im * p.n_cyl * p.afr_s * p.lambda_smoke;
        if !(denom.is_finite() && denom > 0.0) {
            return 0.0;
        }
        let q = (eta * p_im * p.v_d_m3) / denom;
        if q.is_finite() { q.max(0.0) } else { 0.0 }
    }

    /// The command `u_k` (kg per cylinder and cycle) from the samples of tick `k`: crank
    /// speed `omega` (rad/s), boost `p_im` (Pa), intake temperature `t_im` (K).
    pub fn update(&mut self, omega: f64, p_im: f64, t_im: f64, demand: Demand) -> f64 {
        self.update_limited(omega, p_im, t_im, demand, 1.0)
    }

    /// [`Self::update`] with the full-load fuel scaled by `fl_factor` (`1 − d` for a derate
    /// `d`; a derate limits fuel, sensors design Section 5.6).
    pub fn update_limited(
        &mut self,
        omega: f64,
        p_im: f64,
        t_im: f64,
        demand: Demand,
        fl_factor: f64,
    ) -> f64 {
        let fl_factor = if fl_factor.is_finite() {
            fl_factor.max(0.0)
        } else {
            0.0
        };
        let q_fl_raw = self.full_load_fuel(omega) * fl_factor;
        let q_fl = if q_fl_raw.is_finite() {
            q_fl_raw.max(0.0)
        } else {
            0.0
        };
        let q_smoke = self.smoke_fuel(p_im, t_im, omega);
        let q_max = q_fl.min(q_smoke).max(0.0);
        if !self.integral.is_finite() {
            self.integral = 0.0;
        }
        let p = &self.p;
        let (raw, governed) = match demand {
            Demand::Speed(w_set) => {
                if !w_set.is_finite()
                    || !omega.is_finite()
                    || !p.omega_low_idle.is_finite()
                    || !p.omega_high_idle.is_finite()
                {
                    (0.0, None)
                } else {
                    let (w_lo, w_hi) = if p.omega_low_idle <= p.omega_high_idle {
                        (p.omega_low_idle, p.omega_high_idle)
                    } else {
                        (p.omega_high_idle, p.omega_low_idle)
                    };
                    let w = w_set.clamp(w_lo, w_hi);
                    let e = w - omega;
                    (p.kp * e + self.integral, Some(e))
                }
            }
            Demand::Pedal(x) => {
                // Pedal demand with a high-idle limiter: no fuel above high idle.
                let x = if x.is_finite() {
                    x.clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let q = x * q_fl;
                (
                    if !omega.is_finite() || omega > p.omega_high_idle {
                        0.0
                    } else {
                        q
                    },
                    None,
                )
            }
        };
        let raw = if raw.is_finite() { raw } else { 0.0 };
        self.demand = raw.max(0.0);
        let q = raw.clamp(0.0, q_max);
        self.limit = if q <= 0.0 {
            Limit::Zero
        } else if q < raw {
            if q_smoke < q_fl {
                Limit::Smoke
            } else {
                Limit::FullLoad
            }
        } else {
            Limit::Demand
        };
        if let Some(e) = governed {
            // Conditional integration: integrate unless the output is held at a limit in
            // the direction the error pushes it.
            let saturated = (raw > q_max && e > 0.0) || (raw < 0.0 && e < 0.0);
            if !saturated {
                let next = self.integral + p.kp * p.ki * e * p.dt_s;
                if next.is_finite() {
                    self.integral = next;
                }
            }
            self.integral = self.integral.clamp(0.0, q_max);
        } else {
            self.integral = q;
        }
        q
    }
}
