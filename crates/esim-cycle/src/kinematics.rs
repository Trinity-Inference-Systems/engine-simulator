//! Slider-crank kinematics of one cylinder (crank-angle design, Section 2).
//!
//! With crank radius `r = S/2`, rod length `l` and local crank angle `θ` (0 at top dead
//! centre), the piston travel from top dead centre is
//!
//! ```text
//! s(θ)   = r (1 − cos θ) + l − √(l² − r² sin² θ)
//! V(θ)   = V_c + A_p s(θ)
//! ```
//!
//! with its first and second derivatives in `θ`, which the crank torque and the
//! reciprocating-mass inertia need.

use std::f64::consts::PI;

use esim_plant::Geometry;
use libm::{cos, sin, sqrt};

use crate::error::CycleError;

/// Slider-crank of one cylinder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SliderCrank {
    /// Crank radius `r = S/2` (m).
    pub r_m: f64,
    /// Connecting-rod length (m).
    pub l_m: f64,
    /// Bore (m).
    pub bore_m: f64,
    /// Piston area (m^2).
    pub a_p_m2: f64,
    /// Clearance volume (m^3).
    pub v_c_m3: f64,
    /// Swept volume of one cylinder (m^3).
    pub v_s_m3: f64,
}

/// Piston travel and its derivatives at one crank angle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Travel {
    /// Travel from top dead centre `s` (m).
    pub s_m: f64,
    /// `ds/dθ` (m/rad).
    pub ds_m: f64,
    /// `d²s/dθ²` (m/rad^2).
    pub d2s_m: f64,
}

impl SliderCrank {
    /// The slider-crank of `g` (one cylinder).
    ///
    /// # Errors
    ///
    /// [`CycleError::InvalidParameter`] for a non-positive bore or stroke, a rod not
    /// longer than the crank radius, or a compression ratio not above 1.
    pub fn new(g: &Geometry) -> Result<Self, CycleError> {
        for (name, v) in [
            ("bore_m", g.bore_m),
            ("stroke_m", g.stroke_m),
            ("rod_m", g.rod_m),
        ] {
            if !(v.is_finite() && v > 0.0) {
                return Err(CycleError::InvalidParameter { name, value: v });
            }
        }
        if g.rod_m <= 0.5 * g.stroke_m {
            return Err(CycleError::InvalidParameter {
                name: "rod_m",
                value: g.rod_m,
            });
        }
        if !(g.r_c.is_finite() && g.r_c > 1.0) {
            return Err(CycleError::InvalidParameter {
                name: "r_c",
                value: g.r_c,
            });
        }
        let a_p = PI / 4.0 * g.bore_m * g.bore_m;
        let v_s = a_p * g.stroke_m;
        Ok(Self {
            r_m: 0.5 * g.stroke_m,
            l_m: g.rod_m,
            bore_m: g.bore_m,
            a_p_m2: a_p,
            v_c_m3: v_s / (g.r_c - 1.0),
            v_s_m3: v_s,
        })
    }

    /// Piston travel and its derivatives at local crank angle `theta` (rad, 0 at top
    /// dead centre).
    #[must_use]
    pub fn travel(&self, theta: f64) -> Travel {
        let (r, l) = (self.r_m, self.l_m);
        let (sn, cs) = (sin(theta), cos(theta));
        let q = sqrt(l * l - r * r * sn * sn);
        let s = r * (1.0 - cs) + l - q;
        let ds = r * sn * (1.0 + r * cs / q);
        let d2s =
            r * cs + r * r * (cs * cs - sn * sn) / q + r.powi(4) * sn * sn * cs * cs / (q * q * q);
        Travel {
            s_m: s,
            ds_m: ds,
            d2s_m: d2s,
        }
    }

    /// Cylinder volume (m^3) at piston travel `s_m`.
    #[must_use]
    pub fn volume_m3(&self, s_m: f64) -> f64 {
        self.v_c_m3 + self.a_p_m2 * s_m
    }

    /// Heat-transfer area (m^2) at piston travel `s_m`: head and piston crown as flat
    /// discs of the bore (C5) and the liner wetted above the piston, including the
    /// clearance height `V_c / A_p`.
    #[must_use]
    pub fn wall_area_m2(&self, s_m: f64, crown_factor: f64) -> f64 {
        crown_factor * 2.0 * self.a_p_m2 + PI * self.bore_m * (s_m + self.v_c_m3 / self.a_p_m2)
    }

    /// Mean of `(ds/dθ)²` over one revolution (m^2), by the trapezoidal rule on 3600
    /// points (spectrally accurate for the periodic integrand): the reciprocating mass
    /// `m` adds `m (ds/dθ)²` to the crank inertia, `m` times this on average.
    #[must_use]
    pub fn mean_ds2_m2(&self) -> f64 {
        let n = 3600;
        let mut sum = 0.0;
        for i in 0..n {
            let ds = self.travel(2.0 * PI * i as f64 / n as f64).ds_m;
            sum += ds * ds;
        }
        sum / n as f64
    }
}
