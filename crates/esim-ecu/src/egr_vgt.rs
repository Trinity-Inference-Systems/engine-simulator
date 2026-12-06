//! Air-path and injection-pressure control of the DT 466 EPA04 controller (design document
//! `docs/design/vgt-egr-icp.md`, Section 5): the targets of exhaust back pressure (EBP),
//! injection control pressure (ICP) and EGR valve position from speed and fuel, the VGT
//! loop on EBP and the injection pressure regulator (IPR) loop on ICP.
//!
//! The DT 466 controller closes the VGT loop on EBP, commands the EGR valve position over
//! CAN 2 from its inputs, and holds ICP with the IPR [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.26]
//! [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.27]
//! [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.31]. The maps are not
//! published; their form (assumption N17 of the DT 466 parameter build):
//!
//! - **Full load.** Target EBP (gauge) and ICP (gauge) are linear in the full-load fuel
//!   `q_fl` at 1400 and 2300 rpm, linear in speed between and held outside
//!   ([`SpeedLine`]). The EGR valve's full-load position depends on speed only.
//! - **Part load.** With the load fraction `l = (q / q_fl)^k`: EBP `l · EBP_fl`, ICP
//!   `ICP_nl + l (ICP_fl − ICP_nl)` from the no-load line through the published low- and
//!   high-idle ICP, EGR position flat in load and closed at zero fuel.
//! - **Loops.** The VGT position `x` (0 closed, 1 open) is `1 − e/B − I` with the EBP error
//!   `e = EBP_set − EBP` (too little back pressure closes the vanes), the IPR duty is
//!   `e/B + I` with the ICP error; `dI/dt = e / (B T_i)`, integrated only while the output
//!   is not held at a limit in the direction the error pushes it.
//! - **EGR pressure difference.** The desired EGR position is computed from, among
//!   others, EBP and MAP [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.418],
//!   and exhaust flows from the exhaust manifold through the cooler into the intake only
//!   while the exhaust side is the higher
//!   [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.27]. The commanded
//!   position is the map's times [`egr_dp_factor`] of the measured difference
//!   `EBP − MAP` (both gauge): zero at or below no difference, rising linearly to one over
//!   the band `Δp_b` (assumption N35), so the valve never opens into reversed flow.

/// The fraction of the mapped EGR valve position the controller commands at the measured
/// pressure difference `dp_pa` (EBP minus MAP, Pa) with band `band_pa` (Pa):
/// `clamp(dp / band, 0, 1)`; a band of zero or less is a step at zero difference.
#[must_use]
pub fn egr_dp_factor(dp_pa: f64, band_pa: f64) -> f64 {
    if !dp_pa.is_finite() {
        return 0.0;
    }
    if band_pa.is_finite() && band_pa > 0.0 {
        (dp_pa / band_pa).clamp(0.0, 1.0)
    } else if dp_pa > 0.0 {
        1.0
    } else {
        0.0
    }
}

/// A quantity linear in fuel at two speeds and linear in speed between: `a_i + b_i q` at
/// `omega_i`, held outside `[omega_0, omega_1]` and, at each speed, outside the fuel range
/// `q_limits_kg` of the points the line was fitted on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedLine {
    /// The two speeds (rad/s), ascending.
    pub omega_rad_per_s: [f64; 2],
    /// Value at zero fuel at each speed (the quantity's unit).
    pub a: [f64; 2],
    /// Slope in fuel per cylinder and cycle at each speed (the quantity's unit per kg).
    pub b_per_kg: [f64; 2],
    /// Fuel range `[low, high]` (kg) of the line at each speed; the value is held at the
    /// range's ends outside it.
    pub q_limits_kg: [[f64; 2]; 2],
}

impl SpeedLine {
    fn speed_frac(&self, omega: f64) -> f64 {
        let [w0, w1] = self.omega_rad_per_s;
        let dw = w1 - w0;
        if omega.is_finite() && dw.is_finite() && dw != 0.0 {
            ((omega - w0) / dw).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// The value at speed `omega` (rad/s) and fuel `q` (kg per cylinder and cycle).
    #[must_use]
    pub fn at(&self, omega: f64, q: f64) -> f64 {
        let s = self.speed_frac(omega);
        let at = |i: usize| {
            let [lo, hi] = self.q_limits_kg[i];
            let q_clamped = if !q.is_finite() {
                0.0
            } else if lo.is_nan() && hi.is_nan() {
                q
            } else if lo.is_nan() {
                q.min(hi)
            } else if hi.is_nan() {
                q.max(lo)
            } else if lo <= hi {
                q.clamp(lo, hi)
            } else {
                q.clamp(hi, lo)
            };
            self.a[i] + self.b_per_kg[i] * q_clamped
        };
        let (v0, v1) = (at(0), at(1));
        v0 + s * (v1 - v0)
    }

    /// The low end of the line's fuel range at speed `omega` (rad/s): linear in speed
    /// between the two speeds' and held outside; negative infinity for a line without a
    /// range.
    #[must_use]
    pub fn q_low(&self, omega: f64) -> f64 {
        let s = self.speed_frac(omega);
        let (q0, q1) = (self.q_limits_kg[0][0], self.q_limits_kg[1][0]);
        if q0.is_finite() && q1.is_finite() {
            q0 + s * (q1 - q0)
        } else {
            f64::NEG_INFINITY
        }
    }

    /// A line constant in fuel through `(omega_0, v_0)` and `(omega_1, v_1)`.
    #[must_use]
    pub fn flat(omega_rad_per_s: [f64; 2], v: [f64; 2]) -> Self {
        Self {
            omega_rad_per_s,
            a: v,
            b_per_kg: [0.0, 0.0],
            q_limits_kg: [[f64::NEG_INFINITY, f64::INFINITY]; 2],
        }
    }
}

/// The controller's targets at one speed and fuel.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Targets {
    /// Exhaust back pressure above the barometer (Pa).
    pub ebp_gauge_pa: f64,
    /// Injection control pressure above the sump (Pa).
    pub icp_pa: f64,
    /// EGR valve position (0 closed, 1 open).
    pub x_egr: f64,
}

/// The target maps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirPathMaps {
    /// Full-load EBP target (Pa gauge) in full-load fuel.
    pub ebp_full_load: SpeedLine,
    /// Full-load ICP target (Pa gauge) in full-load fuel.
    pub icp_full_load: SpeedLine,
    /// Full-load EGR valve position, flat in fuel.
    pub egr_full_load: SpeedLine,
    /// No-load ICP line: (speed rad/s, ICP Pa) at low idle and at high idle.
    pub icp_no_load: [(f64, f64); 2],
    /// Exponent of the load fraction in the part-load interpolation.
    pub part_load_exponent: f64,
    /// Band of the EGR pressure-difference check (Pa): the commanded valve position is
    /// the map's times [`egr_dp_factor`] of the measured `EBP − MAP`.
    pub egr_dp_band_pa: f64,
}

impl AirPathMaps {
    /// No-load ICP target (Pa) at `omega` (rad/s): the line through the idle values, held
    /// outside them.
    #[must_use]
    pub fn icp_no_load(&self, omega: f64) -> f64 {
        let [(w0, p0), (w1, p1)] = self.icp_no_load;
        let dw = w1 - w0;
        let s = if omega.is_finite() && dw.is_finite() && dw != 0.0 {
            ((omega - w0) / dw).clamp(0.0, 1.0)
        } else {
            0.0
        };
        p0 + s * (p1 - p0)
    }

    /// The targets at speed `omega` (rad/s), fuel `q` and full-load fuel `q_fl` (kg per
    /// cylinder and cycle).
    #[must_use]
    pub fn targets(&self, omega: f64, q: f64, q_fl: f64) -> Targets {
        let l = if q.is_finite()
            && q_fl.is_finite()
            && q_fl > 0.0
            && self.part_load_exponent.is_finite()
        {
            libm::pow((q / q_fl).clamp(0.0, 1.0), self.part_load_exponent).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let nl = self.icp_no_load(omega);
        let icp_fl = self.icp_full_load.at(omega, q_fl);
        Targets {
            ebp_gauge_pa: l * self.ebp_full_load.at(omega, q_fl).max(0.0),
            icp_pa: (nl + l * (icp_fl - nl)).max(0.0),
            // Below the fuel range of its full-load line the valve position falls in
            // proportion to the fuel, to closed at zero fuel.
            x_egr: if q.is_finite() && q > 0.0 {
                let q_low = self.egr_full_load.q_low(omega);
                let part = if q_low.is_finite() && q_low > 0.0 {
                    (q / q_low).min(1.0)
                } else {
                    1.0
                };
                let x = part * self.egr_full_load.at(omega, q);
                if x.is_finite() {
                    x.clamp(0.0, 1.0)
                } else {
                    0.0
                }
            } else {
                0.0
            },
        }
    }
}

/// Gains of the two loops.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoopParams {
    /// EBP error per full vane stroke (Pa).
    pub vgt_band_pa: f64,
    /// VGT integral time (s).
    pub vgt_ti_s: f64,
    /// ICP error per full regulator duty (Pa).
    pub ipr_band_pa: f64,
    /// IPR integral time (s).
    pub ipr_ti_s: f64,
    /// Controller tick (s).
    pub dt_s: f64,
}

/// The outputs of one controller tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirPathOutputs {
    /// The targets the loops worked to.
    pub targets: Targets,
    /// VGT position command (0 closed, 1 open).
    pub x_vgt: f64,
    /// EGR valve position command, sent to the EGR drive module: the map's position
    /// scaled by the pressure-difference check.
    pub x_egr: f64,
    /// IPR duty (0 open spill, 1 closed).
    pub ipr_duty: f64,
}

/// The inputs of one controller tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirPathInputs {
    /// Engine speed (rad/s).
    pub omega_rad_per_s: f64,
    /// Fuel command (kg per cylinder and cycle).
    pub q_kg: f64,
    /// Full-load fuel at this speed (kg per cylinder and cycle).
    pub q_fl_kg: f64,
    /// Measured exhaust back pressure (Pa gauge).
    pub ebp_gauge_pa: f64,
    /// Measured intake manifold pressure, boost (Pa gauge).
    pub map_gauge_pa: f64,
    /// Measured injection control pressure (Pa gauge).
    pub icp_pa: f64,
    /// EGR allowed; false commands the valve closed (cranking, an EBP or EGR fault).
    pub egr_enabled: bool,
    /// VGT on its EBP loop; false holds the last position (an EBP fault: the controller
    /// relies on its pre-programmed values).
    pub vgt_closed_loop: bool,
    /// IPR on its ICP loop; false freezes the ICP integrator and holds the last duty
    /// (ICP sensor fault or excess-ICP open-loop fallback).
    pub icp_closed_loop: bool,
}

/// The air-path and ICP controller: maps, loop gains and the two integrals.
#[derive(Clone, Debug, PartialEq)]
pub struct AirPathControl {
    /// Target maps.
    pub maps: AirPathMaps,
    /// Loop gains.
    pub p: LoopParams,
    i_vgt: f64,
    i_ipr: f64,
    /// Outputs of the last tick.
    pub last: AirPathOutputs,
}

impl AirPathControl {
    /// A controller whose integrals hold VGT position `x_vgt` and IPR duty `duty` at zero
    /// error, so that a steady start stays steady.
    #[must_use]
    pub fn new(maps: AirPathMaps, p: LoopParams, x_vgt: f64, duty: f64) -> Self {
        let x_vgt = if x_vgt.is_finite() {
            x_vgt.clamp(0.0, 1.0)
        } else {
            0.5
        };
        let duty = if duty.is_finite() {
            duty.clamp(0.0, 1.0)
        } else {
            0.0
        };
        Self {
            maps,
            p,
            i_vgt: 1.0 - x_vgt,
            i_ipr: duty,
            last: AirPathOutputs {
                targets: Targets {
                    ebp_gauge_pa: 0.0,
                    icp_pa: 0.0,
                    x_egr: 0.0,
                },
                x_vgt,
                x_egr: 0.0,
                ipr_duty: duty,
            },
        }
    }

    /// Sets the IPR duty and aligns its integrator (bumpless open-loop default tracking).
    pub fn set_ipr_duty(&mut self, duty: f64) {
        let d = if duty.is_finite() {
            duty.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.i_ipr = d;
        self.last.ipr_duty = d;
    }

    /// One tick from the inputs `x`.
    pub fn update(&mut self, x: &AirPathInputs) -> AirPathOutputs {
        let t = self.maps.targets(x.omega_rad_per_s, x.q_kg, x.q_fl_kg);
        let p = self.p;
        if !self.i_vgt.is_finite() {
            self.i_vgt = 1.0 - self.last.x_vgt.clamp(0.0, 1.0);
        }
        if !self.i_ipr.is_finite() {
            self.i_ipr = self.last.ipr_duty.clamp(0.0, 1.0);
        }
        let x_vgt = if x.vgt_closed_loop
            && p.vgt_band_pa.is_finite()
            && p.vgt_band_pa > 0.0
            && x.ebp_gauge_pa.is_finite()
            && t.ebp_gauge_pa.is_finite()
        {
            let e = t.ebp_gauge_pa - x.ebp_gauge_pa;
            let raw = 1.0 - e / p.vgt_band_pa - self.i_vgt;
            let held = (raw < 0.0 && e > 0.0) || (raw > 1.0 && e < 0.0);
            if !held && p.vgt_ti_s.is_finite() && p.vgt_ti_s > 0.0 && p.dt_s.is_finite() {
                let next = self.i_vgt + e / (p.vgt_band_pa * p.vgt_ti_s) * p.dt_s;
                if next.is_finite() {
                    self.i_vgt = next.clamp(0.0, 1.0);
                }
            }
            if raw.is_finite() {
                raw.clamp(0.0, 1.0)
            } else {
                self.last.x_vgt
            }
        } else {
            self.last.x_vgt
        };
        let duty = if x.icp_closed_loop
            && p.ipr_band_pa.is_finite()
            && p.ipr_band_pa > 0.0
            && x.icp_pa.is_finite()
            && t.icp_pa.is_finite()
        {
            let e = t.icp_pa - x.icp_pa;
            let raw = e / p.ipr_band_pa + self.i_ipr;
            let d = if raw.is_finite() {
                raw.clamp(0.0, 1.0)
            } else {
                self.last.ipr_duty
            };
            let held = (raw > 1.0 && e > 0.0) || (raw < 0.0 && e < 0.0);
            if !held && p.ipr_ti_s.is_finite() && p.ipr_ti_s > 0.0 && p.dt_s.is_finite() {
                let next = self.i_ipr + e / (p.ipr_band_pa * p.ipr_ti_s) * p.dt_s;
                if next.is_finite() {
                    self.i_ipr = next.clamp(0.0, 1.0);
                }
            }
            d
        } else {
            self.last.ipr_duty
        };
        self.last = AirPathOutputs {
            targets: t,
            x_vgt,
            x_egr: if x.egr_enabled {
                (t.x_egr * egr_dp_factor(x.ebp_gauge_pa - x.map_gauge_pa, self.maps.egr_dp_band_pa))
                    .clamp(0.0, 1.0)
            } else {
                0.0
            },
            ipr_duty: duty,
        };
        self.last
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn maps() -> AirPathMaps {
        let w = [146.6, 240.9];
        AirPathMaps {
            ebp_full_load: SpeedLine {
                omega_rad_per_s: w,
                a: [20.0e3, 50.0e3],
                b_per_kg: [8.0e8, 1.2e9],
                q_limits_kg: [[f64::NEG_INFINITY, f64::INFINITY]; 2],
            },
            icp_full_load: SpeedLine::flat(w, [17.0e6, 23.0e6]),
            egr_full_load: SpeedLine::flat(w, [0.3, 0.5]),
            icp_no_load: [(73.3, 4.5e6), (290.1, 15.0e6)],
            part_load_exponent: 1.0,
            egr_dp_band_pa: 2.0e3,
        }
    }

    /// At full load the targets are the full-load lines; at half load EBP halves and ICP
    /// lies halfway from the no-load line; the EGR valve closes without fuel.
    #[test]
    fn targets_interpolate_in_load() {
        let m = maps();
        let w = 240.9;
        let full = m.targets(w, 100.0e-6, 100.0e-6);
        assert!((full.ebp_gauge_pa - 170.0e3).abs() < 1e-6);
        assert!((full.icp_pa - 23.0e6).abs() < 1e-6);
        let half = m.targets(w, 50.0e-6, 100.0e-6);
        assert!((half.ebp_gauge_pa - 85.0e3).abs() < 1e-6);
        let nl = m.icp_no_load(w);
        assert!((half.icp_pa - 0.5 * (nl + 23.0e6)).abs() < 1e-6);
        assert_eq!(m.targets(w, 0.0, 100.0e-6).x_egr, 0.0);
        assert!((m.targets(w, 1.0e-6, 100.0e-6).x_egr - 0.5).abs() < 1e-12);
    }

    /// Too little back pressure closes the vanes; too little ICP raises the duty; at the
    /// targets the outputs hold their start values.
    #[test]
    fn loops_act_in_the_right_direction_and_hold_a_steady_start() {
        let p = LoopParams {
            vgt_band_pa: 60.0e3,
            vgt_ti_s: 0.5,
            ipr_band_pa: 4.0e6,
            ipr_ti_s: 0.05,
            dt_s: 1.0e-3,
        };
        let m = maps();
        let w = 240.9;
        let t = m.targets(w, 100.0e-6, 100.0e-6);
        let mut c = AirPathControl::new(m, p, 0.4, 0.7);
        let at = |ebp: f64, icp: f64, on: bool| AirPathInputs {
            omega_rad_per_s: w,
            q_kg: 100.0e-6,
            q_fl_kg: 100.0e-6,
            ebp_gauge_pa: ebp,
            map_gauge_pa: ebp - 10.0e3,
            icp_pa: icp,
            egr_enabled: on,
            vgt_closed_loop: on,
            icp_closed_loop: true,
        };
        let o = c.update(&at(t.ebp_gauge_pa, t.icp_pa, true));
        assert!((o.x_vgt - 0.4).abs() < 1e-12 && (o.ipr_duty - 0.7).abs() < 1e-12);
        let o = c.update(&at(t.ebp_gauge_pa - 10.0e3, t.icp_pa - 1.0e6, true));
        assert!(o.x_vgt < 0.4 && o.ipr_duty > 0.7);
        let held = c.update(&at(0.0, t.icp_pa, false));
        assert_eq!(held.x_vgt, o.x_vgt);
        assert_eq!(held.x_egr, 0.0);
    }

    /// The EGR valve takes its mapped position only while the back pressure exceeds the
    /// boost by the band; it closes when the boost reaches the back pressure (reversed
    /// flow), and opens part way in between.
    #[test]
    fn egr_valve_closes_without_a_forward_pressure_difference() {
        let p = LoopParams {
            vgt_band_pa: 60.0e3,
            vgt_ti_s: 0.5,
            ipr_band_pa: 4.0e6,
            ipr_ti_s: 0.05,
            dt_s: 1.0e-3,
        };
        let m = maps();
        let w = 240.9;
        let mut c = AirPathControl::new(m, p, 0.4, 0.7);
        let mut at = |map: f64| {
            c.update(&AirPathInputs {
                omega_rad_per_s: w,
                q_kg: 100.0e-6,
                q_fl_kg: 100.0e-6,
                ebp_gauge_pa: 110.0e3,
                map_gauge_pa: map,
                icp_pa: 23.0e6,
                egr_enabled: true,
                vgt_closed_loop: true,
                icp_closed_loop: true,
            })
            .x_egr
        };
        assert!((at(100.0e3) - 0.5).abs() < 1e-12);
        assert!((at(109.0e3) - 0.25).abs() < 1e-12);
        assert_eq!(at(110.0e3), 0.0);
        assert_eq!(at(119.0e3), 0.0);
        assert_eq!(egr_dp_factor(1.0, 0.0), 1.0);
        assert_eq!(egr_dp_factor(0.0, 0.0), 0.0);
    }
}
