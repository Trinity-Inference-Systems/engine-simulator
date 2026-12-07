//! The DT 466 ECM: input processing of the ADC counts with the printed substitutes, engine
//! speed from the 60-2 crank wheel, the diagnostic codes of the code table with maturation,
//! healing and occurrence counts, the EWPS (coolant derate, warning and critical levels,
//! oil pressure lines, overspeed; shutdown under 3-way protection), the amber and red
//! ENGINE lamps, the governor with its full-load and smoke limits, and the air-path and
//! ICP control (`esim_ecu::egr_vgt`) with the EGR pressure-difference check.
//!
//! Fault reactions with a printed basis: an EBP fault closes the EGR valve and holds the
//! VGT at its last position (fact `sensor.exhaust_backpressure.fault_response`); a lost
//! EGR drive module reports 100 % EGR position (DTC 368); an ICP above the working range
//! or an ICP sensor fault leaves the regulator at its last duty ("programmed default
//! values", DTC 331); out-of-range temperatures take the printed defaults.

use std::f64::consts::PI;

use esim_ecu::control::{Controller, Demand, Limit};
use esim_ecu::egr_vgt::{AirPathControl, AirPathInputs, AirPathOutputs};
use esim_j1587::{CodeState, Ident};
use esim_j1939::{DtcEntry, Lamps};
use esim_sensor::EcuInputs;

use crate::can2::{EcmCommands, EcmView};
use crate::spec::{Channel, Condition, EcmSpec, Ewps, Lamp, QUANTITIES};

/// Run-time state of one code.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CodeRt {
    /// Condition tripped and maturing (not yet active).
    pub pending: bool,
    /// Active.
    pub active: bool,
    /// Logged (active once, count not cleared).
    pub logged: bool,
    /// Occurrence count (0–255).
    pub count: u8,
    /// Ticks the condition has held.
    pub t_on: u32,
    /// Ticks the condition has been absent.
    pub t_off: u32,
    /// Engine hours when first logged.
    pub first_h: f64,
    /// Engine hours when it last became active.
    pub last_h: f64,
    /// Seconds active in total.
    pub seconds_active: f64,
    /// Forced on by fault injection.
    pub forced: bool,
    /// Suppressed by fault injection (never sets pending or active).
    pub suppressed: bool,
}

/// A change of one code, for the event log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CodeEvent {
    /// Index in the code table.
    pub code: usize,
    /// Entered pending state before maturation.
    pub pending: bool,
    /// Became active (true) or inactive (false, when `pending` is false).
    pub active: bool,
}

/// The ECM's readings of its inputs (SI; pressures absolute except oil and ICP).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Readings {
    /// Pin voltages in channel order (V).
    pub pins: [f64; 12],
    /// Channel in range, in channel order.
    pub ok: [bool; 12],
    /// Processed values in channel order: ECT, EOT, IAT, MAT (K), MAP, EBP, BAP (Pa
    /// absolute), EOP, ICP (Pa gauge), accelerator (0–1), battery (V), sup1 (V).
    pub values: [f64; 12],
}

/// What the ECM commands at a tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EcmOutputs {
    /// Fuel per cylinder and cycle (kg) sent to the IDM.
    pub q_kg: f64,
    /// Air-path and ICP outputs (VGT position, desired EGR position, IPR duty).
    pub air: AirPathOutputs,
    /// What goes to the modules on CAN 2.
    pub can2: EcmCommands,
}

/// The ECM.
#[derive(Debug)]
pub struct Ecm {
    /// Description.
    pub spec: EcmSpec,
    gov: Controller,
    /// The idle governor of pedal operation: the all-speed law at low idle.
    idle: Controller,
    air: AirPathControl,
    /// Code states, in table order.
    pub codes: Vec<CodeRt>,
    states: Vec<CodeState>,
    dm1: Vec<DtcEntry>,
    dm2: Vec<DtcEntry>,
    /// Events of the last step.
    pub events: Vec<CodeEvent>,
    /// Readings of the last step.
    pub readings: Readings,
    /// Crank speed (rad/s).
    pub omega: f64,
    last_edge_ns: Option<u64>,
    last_gap_ns: u64,
    dt_buf: [u64; 5],
    dt_len: u8,
    dt_pos: u8,
    t_s: f64,
    /// Engine shut down by the EWPS.
    pub shut_down: bool,
    /// Whether ICP has reached `icp_start_pa` (5 MPa) to enable injection (and stayed above
    /// physical nozzle valve opening pressure `vop_pa / intensification` while running).
    icp_enabled: bool,
    /// Amber and red ENGINE lamps.
    pub lamps: (bool, bool),
    /// Published values in [`QUANTITIES`] order (SI; NaN not available).
    pub published: Vec<f64>,
    /// Whether each published quantity has an active input sensor fault (for J1939 Error).
    pub published_err: [bool; QUANTITIES.len()],
    /// When true, `Demand::Speed` derives its target speed from the measured APS reading
    /// between low and high idle (so APS faults affect all-speed governor mode too).
    pub all_speed_from_aps: bool,
    /// Engine seconds, revolutions and fuel (m^3) totals.
    pub totals: (f64, f64, f64),
    /// Last outputs and the governor's limit.
    pub last: (EcmOutputs, Limit),
    /// Full-load fuel factor of the coolant derate (1 without).
    pub fl_factor: f64,
}

impl Ecm {
    /// The ECM at the start of a run whose plant holds fuel `q0` (kg per cylinder and
    /// cycle) at `omega0` (rad/s) with VGT position `x_vgt0`, EGR position `x_egr0` and
    /// IPR duty `duty0`; engine seconds `hours_s` at the start.
    #[must_use]
    pub fn new(
        spec: EcmSpec,
        q0: f64,
        omega0: f64,
        (x_vgt0, x_egr0, duty0): (f64, f64, f64),
        hours_s: f64,
    ) -> Self {
        let n = spec.codes.len();
        let gov = Controller::new(spec.gov.clone(), q0);
        // The idle governor holds the start's fuel when the run starts at idle.
        let at_idle = omega0 <= 1.1 * spec.gov.omega_low_idle;
        let idle = Controller::new(spec.gov.clone(), if at_idle { q0 } else { 0.0 });
        let mut air = AirPathControl::new(spec.maps, spec.loops, x_vgt0, duty0);
        air.last.x_egr = x_egr0;
        let air_init = air.last;
        let (positions, _) = spec.crank_wheel;
        let last_gap_ns = if omega0.is_finite() && omega0 > 0.0 && positions > 0 {
            let tooth = 2.0 * PI / positions as f64;
            (libm::round(tooth / omega0 * 1e9) as u64).max(1)
        } else {
            0
        };
        Self {
            gov,
            idle,
            air,
            codes: vec![CodeRt::default(); n],
            states: Vec::with_capacity(n),
            dm1: Vec::with_capacity(n),
            dm2: Vec::with_capacity(n),
            events: Vec::with_capacity(n),
            readings: Readings::default(),
            omega: omega0,
            last_edge_ns: None,
            last_gap_ns,
            dt_buf: [0; 5],
            dt_len: 0,
            dt_pos: 0,
            t_s: 0.0,
            shut_down: false,
            icp_enabled: false,
            lamps: (false, false),
            published: vec![f64::NAN; QUANTITIES.len()],
            published_err: [false; QUANTITIES.len()],
            all_speed_from_aps: false,
            totals: (hours_s, 0.0, 0.0),
            last: (
                EcmOutputs {
                    q_kg: q0,
                    air: air_init,
                    can2: EcmCommands {
                        q_kg: q0,
                        eot_k: 0.0,
                        icp_pa: 0.0,
                        x_egr: x_egr0,
                    },
                },
                Limit::Demand,
            ),
            fl_factor: 1.0,
            spec,
        }
    }

    fn volts(&self, count: u16) -> f64 {
        let (v_ref, bits) = self.spec.adc;
        (f64::from(count) + 0.5) * v_ref / f64::from(1u32 << bits)
    }

    /// Reads the counts into values with the printed substitutes.
    fn read(&mut self, inp: &EcuInputs, running: bool) {
        let mut r = Readings::default();
        for (i, ch) in Channel::ALL.iter().enumerate() {
            let v = match inp.counts.get(i) {
                Some(&c) => self.volts(c),
                None if *ch == Channel::Sup1 => 0.5 * self.spec.v_supply,
                None => 0.0,
            };
            r.pins[i] = v;
            let (lo, hi) = self.spec.fault_v[i];
            r.ok[i] = matches!(*ch, Channel::Battery | Channel::Sup1) || (v >= lo && v <= hi);
        }
        let sup1_v = r.pins[Channel::Sup1 as usize] / 0.5;
        // Only apply ratiometric supply correction when the monitored supply is near
        // nominal (within ±20%); a shorted-to-ground or shorted-to-battery supply must
        // not fabricate phantom mid-scale readings.
        let ratio = if sup1_v >= 0.8 * self.spec.v_supply && sup1_v <= 1.2 * self.spec.v_supply {
            self.spec.v_supply / sup1_v
        } else {
            1.0
        };
        let sub = self.spec.substitutes;
        let th = |c: Channel, k: usize| self.spec.thermistors[k].temperature(r.pins[c as usize]);
        let p = |c: Channel, k: usize| self.spec.pressures[k].pressure(r.pins[c as usize] * ratio);
        let pick = |ok: bool, x: f64, s: f64| if ok { x } else { s };
        let ok = |c: Channel| r.ok[c as usize];
        let bap = pick(ok(Channel::Bap), p(Channel::Bap, 2), sub[5]);
        r.values = [
            pick(
                ok(Channel::Ect),
                th(Channel::Ect, 0),
                if running { sub[1] } else { sub[0] },
            ),
            pick(
                ok(Channel::Eot),
                th(Channel::Eot, 1),
                if running { sub[3] } else { sub[2] },
            ),
            pick(ok(Channel::Iat), th(Channel::Iat, 2), sub[4]),
            // MAT has no printed default: the IAT stands in.
            pick(
                ok(Channel::Mat),
                th(Channel::Mat, 3),
                pick(ok(Channel::Iat), th(Channel::Iat, 2), sub[4]),
            ),
            // A failed MAP reads no boost.
            pick(ok(Channel::Map), p(Channel::Map, 0), bap),
            pick(ok(Channel::Ebp), p(Channel::Ebp, 1), bap),
            bap,
            pick(ok(Channel::Eop), p(Channel::Eop, 3), f64::NAN),
            p(Channel::Icp, 4),
            if ok(Channel::Aps) {
                let [v0, v1] = self.spec.aps_v;
                let dv = v1 - v0;
                if dv.abs() > 0.0 {
                    ((r.pins[Channel::Aps as usize] * ratio - v0) / dv).clamp(0.0, 1.0)
                } else {
                    0.0
                }
            } else {
                0.0
            },
            if self.spec.battery_ratio.abs() > 0.0 {
                r.pins[Channel::Battery as usize] / self.spec.battery_ratio
            } else {
                0.0
            },
            sup1_v,
        ];
        self.readings = r;
    }

    /// Speed from the crank edges of the tick with a 5-interval median filter rejecting
    /// single-edge EMI glitches: the angle between two edges is one tooth spacing, one more
    /// per missing tooth across the gap (an interval over twice the last). No edge for
    /// 0.2 s (including from t = 0) means stopped.
    fn speed(&mut self, inp: &EcuInputs) {
        let (positions, missing) = self.spec.crank_wheel;
        let tooth = if positions > 0 {
            2.0 * PI / positions as f64
        } else {
            0.0
        };
        let now_ns = libm::round(self.t_s * 1e9) as u64;
        let min_dt_ns = if self.spec.overspeed_rad_per_s > 0.0 {
            (tooth / (2.5 * self.spec.overspeed_rad_per_s) * 1e9).max(50_000.0) as u64
        } else {
            50_000
        };
        for &t in inp.crank.as_slice() {
            let t_ns = t.saturating_mul(1000);
            if let Some(prev) = self.last_edge_ns {
                if t_ns <= prev {
                    continue;
                }
                let dt = t_ns - prev;
                if dt < min_dt_ns {
                    continue;
                }
                let gap = self.last_gap_ns > 0 && dt > 2 * self.last_gap_ns;
                let dt_per_tooth = if gap { dt / (missing as u64 + 1) } else { dt };
                self.dt_buf[usize::from(self.dt_pos)] = dt_per_tooth;
                self.dt_pos = (self.dt_pos + 1) % 5;
                if self.dt_len < 5 {
                    self.dt_len += 1;
                }
                let n = usize::from(self.dt_len);
                let mut tmp = self.dt_buf;
                tmp[..n].sort_unstable();
                let med = tmp[n / 2];
                if med > 0 && tooth > 0.0 {
                    self.omega = tooth / (med as f64 * 1e-9);
                }
                if !gap && med > 0 {
                    self.last_gap_ns = med;
                }
                self.last_edge_ns = Some(t_ns);
            } else {
                self.last_edge_ns = Some(t_ns);
            }
        }
        if now_ns.saturating_sub(self.last_edge_ns.unwrap_or(0)) > 200_000_000 {
            self.omega = 0.0;
            self.dt_len = 0;
            self.dt_pos = 0;
            self.last_gap_ns = 0;
            self.last_edge_ns = None;
        }
    }

    fn oil_line(&self, which: usize, omega: f64) -> f64 {
        let (w, warn, crit) = &self.spec.oil_lines;
        let p = if which == 0 { warn } else { crit };
        if omega <= w[0] {
            return p[0];
        }
        for i in 0..2 {
            if omega <= w[i + 1] {
                let dw = w[i + 1] - w[i];
                let f = if dw > 0.0 { (omega - w[i]) / dw } else { 0.0 };
                return p[i] + f * (p[i + 1] - p[i]);
            }
        }
        p[2]
    }

    /// One controller tick `k`: reads `inp`, runs the governor for `demand` (a pedal
    /// demand takes the accelerator sensor), the air-path and ICP control on the
    /// measurements, the diagnostics, the EWPS and the lamps, with `link` what CAN 2 has
    /// delivered. Returns the commands.
    #[allow(clippy::too_many_lines)]
    pub fn step(&mut self, k: u64, inp: &EcuInputs, demand: Demand, link: &EcmView) -> EcmOutputs {
        let dt = self.spec.tick_s;
        self.t_s = k as f64 * dt;
        self.events.clear();
        self.speed(inp);
        let omega = self.omega;
        let w_lo = self.spec.gov.omega_low_idle;
        let running = omega > 0.5 * w_lo;
        self.read(inp, running);
        let r = self.readings;
        let val = |c: Channel| r.values[c as usize];
        let ok = |c: Channel| r.ok[c as usize];
        let bap = val(Channel::Bap);
        let ect = val(Channel::Ect);
        // Governor and limits; the coolant derate (DTC 325) scales the full-load fuel.
        self.fl_factor = if ok(Channel::Ect) && ect > self.spec.derate.0 {
            (1.0 - self.spec.derate.1 * (ect - self.spec.derate.0)).max(0.0)
        } else {
            1.0
        };
        let (demand, desired_speed) = match demand {
            Demand::Pedal(_) => (Demand::Pedal(val(Channel::Aps)), f64::NAN),
            Demand::Speed(w) => {
                let w_hi = self.spec.gov.omega_high_idle;
                let w_set = if self.all_speed_from_aps {
                    w_lo + val(Channel::Aps) * (w_hi - w_lo)
                } else {
                    w.clamp(w_lo, w_hi)
                };
                (Demand::Speed(w_set), w_set)
            }
        };
        let (p_im, t_im) = (val(Channel::Map), val(Channel::Mat));
        let icp_ok = ok(Channel::Icp);
        let icp_val = val(Channel::Icp);
        // Enforce the cranking/startup minimum ICP (5 MPa, fact fuel.injection_control_pressure.min)
        // before enabling injection, and inhibit injection again if ICP collapses below the
        // physical injector nozzle valve opening pressure (vop_pa / intensification ~ 3.94 MPa),
        // requiring recovery to icp_start_pa (5 MPa) to re-enable. Stabilized low idle at
        // 4.5 +/- 0.5 MPa (EGES-270-1 Appendix A) remains above VOP once enabled.
        let p_run_min = if self.spec.icp.intensification > 0.0 {
            (self.spec.icp.vop_pa / self.spec.icp.intensification).min(self.spec.icp_start_pa)
        } else {
            self.spec.icp_start_pa
        };
        if !running {
            self.icp_enabled = false;
        } else if !icp_ok {
            self.icp_enabled = true;
        } else if self.icp_enabled {
            if icp_val < p_run_min {
                self.icp_enabled = false;
            }
        } else if icp_val >= self.spec.icp_start_pa {
            self.icp_enabled = true;
        }
        let icp_inhibit = icp_ok && !self.icp_enabled;
        let pedal = matches!(demand, Demand::Pedal(_));
        let mut on_idle_gov = false;
        let (q, limit, demand_q) = if self.shut_down || !running || icp_inhibit {
            self.gov.track_integral(0.0);
            self.gov.demand = 0.0;
            self.idle.track_integral(0.0);
            self.idle.demand = 0.0;
            (0.0, Limit::Zero, 0.0)
        } else {
            let q_cmd = self
                .gov
                .update_limited(omega, p_im, t_im, demand, self.fl_factor);
            // Low idle is the minimum engine speed
            // [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.592], 700 rpm
            // [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601]: with the
            // pedal the fuel is at least the idle governor's, which is zero above low idle.
            if pedal {
                let q_idle = self.idle.update_limited(
                    omega,
                    p_im,
                    t_im,
                    Demand::Speed(w_lo),
                    self.fl_factor,
                );
                if q_idle > q_cmd {
                    on_idle_gov = true;
                    (q_idle, self.idle.limit, self.idle.demand)
                } else {
                    self.idle.track_integral(q_cmd.min(q_idle));
                    (q_cmd, self.gov.limit, self.gov.demand)
                }
            } else {
                self.idle.track_integral(0.0);
                (q_cmd, self.gov.limit, self.gov.demand)
            }
        };
        // Air path and ICP: evaluate ICP loop status BEFORE updating the PI controller so
        // an ICP sensor fault or excess-ICP condition never winds up the integrator or
        // latches a corrupted fault-tick 0.0 / 1.0 duty spike; instead command the
        // programmed open-loop steady-state duty (DTC 331 "programmed default values").
        let ebp_ok = ok(Channel::Ebp);
        let icp_excess_active = self.active_cond(Condition::IcpExcess);
        let icp_closed_loop = icp_ok && !icp_excess_active;
        let q_fl = self.gov.rated_full_load_fuel(omega);
        let mut out = self.air.update(&AirPathInputs {
            omega_rad_per_s: omega,
            q_kg: q,
            q_fl_kg: q_fl,
            ebp_gauge_pa: val(Channel::Ebp) - bap,
            map_gauge_pa: val(Channel::Map) - bap,
            icp_pa: icp_val,
            egr_enabled: running && ebp_ok && ok(Channel::Map) && !link.egr_lost,
            vgt_closed_loop: ebp_ok,
            icp_closed_loop,
        });
        if !icp_closed_loop {
            let n_cyl = self.spec.n_cyl as f64;
            let mdot_f = q * n_cyl * omega.max(0.0) / (4.0 * PI);
            let q_oil = self.spec.icp.oil_draw_m3_per_s(mdot_f, self.spec.rho_fuel);
            let default_duty = self
                .spec
                .icp
                .steady_duty(out.targets.icp_pa, omega.max(1.0), q_oil);
            self.air.set_ipr_duty(default_duty);
            out.ipr_duty = self.air.last.ipr_duty.clamp(0.0, 1.0);
        }
        // Diagnostics (with hysteresis on threshold codes to prevent boundary chatter).
        let hours = self.totals.0 / 3600.0;
        let heal = libm::round(self.spec.heal_s / dt) as u32;
        let icp_target = out.targets.icp_pa;
        let icp_err = (icp_val - icp_target).abs();
        let eop = val(Channel::Eop);
        let near_idle = running && omega < 1.1 * w_lo;
        let (bat_lo, bat_hi) = self.spec.bat_limits_v;
        let bat = val(Channel::Battery);
        let (ect_warn, ect_crit) = self.spec.ect_levels_k;
        for i in 0..self.codes.len() {
            let def = &self.spec.codes[i];
            let was_active = self.codes[i].active;
            let (cond, enable) = match def.cond {
                Condition::High(c) => (r.pins[c as usize] > self.spec.fault_v[c as usize].1, true),
                Condition::Low(c) => (r.pins[c as usize] < self.spec.fault_v[c as usize].0, true),
                Condition::BatLow => {
                    let lim = if was_active { bat_lo + 0.5 } else { bat_lo };
                    (bat < lim, true)
                }
                Condition::BatHigh => {
                    let lim = if was_active { bat_hi - 0.5 } else { bat_hi };
                    (bat > lim, true)
                }
                Condition::MapIdle => {
                    let lim = if was_active {
                        self.spec.map_idle_high_pa - 5_000.0
                    } else {
                        self.spec.map_idle_high_pa
                    };
                    (ok(Channel::Map) && val(Channel::Map) > lim, near_idle)
                }
                Condition::EbpExcess => {
                    let lim = if was_active {
                        self.spec.ebp_excess_pa - 10_000.0
                    } else {
                        self.spec.ebp_excess_pa
                    };
                    (ebp_ok && val(Channel::Ebp) - bap > lim, true)
                }
                Condition::IcpExcess => {
                    let lim = if was_active {
                        self.spec.icp_excess_pa - 0.5e6
                    } else {
                        self.spec.icp_excess_pa
                    };
                    (icp_ok && icp_val > lim, true)
                }
                Condition::IcpDev => {
                    let lim = if was_active {
                        self.spec.icp_dev_pa.0 - 0.3e6
                    } else {
                        self.spec.icp_dev_pa.0
                    };
                    (icp_ok && icp_err > lim, running)
                }
                Condition::IcpDevLarge => {
                    let lim = if was_active {
                        self.spec.icp_dev_pa.1 - 0.5e6
                    } else {
                        self.spec.icp_dev_pa.1
                    };
                    (icp_ok && icp_err > lim, running)
                }
                Condition::OilWarning => {
                    let lim = if was_active {
                        self.oil_line(0, omega) + 10_000.0
                    } else {
                        self.oil_line(0, omega)
                    };
                    (ok(Channel::Eop) && eop < lim, running)
                }
                Condition::OilCritical => {
                    let lim = if was_active {
                        self.oil_line(1, omega) + 10_000.0
                    } else {
                        self.oil_line(1, omega)
                    };
                    (ok(Channel::Eop) && eop < lim, running)
                }
                Condition::Overspeed => {
                    let lim = if was_active {
                        0.99 * self.spec.overspeed_rad_per_s
                    } else {
                        self.spec.overspeed_rad_per_s
                    };
                    (omega > lim, true)
                }
                Condition::EctWarning => {
                    let lim = if was_active { ect_warn - 2.0 } else { ect_warn };
                    (ok(Channel::Ect) && ect > lim, true)
                }
                Condition::EctCritical => {
                    let lim = if was_active { ect_crit - 2.0 } else { ect_crit };
                    (ok(Channel::Ect) && ect > lim, true)
                }
                Condition::Derate => {
                    let cond = if was_active {
                        ok(Channel::Ect) && ect > self.spec.derate.0 - 2.0
                    } else {
                        self.fl_factor < 1.0
                    };
                    (cond, true)
                }
                // Detected by the EGR drive module and reported over CAN 2 (N41).
                Condition::EgrPosition => (!link.egr_lost && link.egr_actuator_fault, true),
                Condition::EgrModule => (link.egr_lost, true),
                Condition::Idm => (link.idm_lost, true),
                Condition::InjectorOpen(c) => {
                    (c < 8 && (link.injector_open & (1u8 << c) != 0), true)
                }
            };
            let n_mature = libm::round(def.mature_s / dt) as u32;
            let rt = &mut self.codes[i];
            // Unified fault-manager semantics matching esim-ecu and esim-ddec: forcing wins
            // over suppression and enable; !enable && !forced freezes timers.
            let cond = (cond && !rt.suppressed) || rt.forced;
            if !enable && !rt.forced {
                if rt.active {
                    rt.seconds_active += dt;
                }
                continue;
            }
            if rt.active {
                rt.seconds_active += dt;
                if cond {
                    rt.t_off = 0;
                } else {
                    rt.t_off += 1;
                    if rt.t_off >= heal {
                        rt.active = false;
                        rt.pending = false;
                        rt.t_on = 0;
                        self.events.push(CodeEvent {
                            code: i,
                            pending: false,
                            active: false,
                        });
                    }
                }
            } else if cond {
                rt.t_on += 1;
                if rt.t_on >= n_mature {
                    rt.pending = false;
                    rt.active = true;
                    rt.t_off = 0;
                    rt.count = rt.count.saturating_add(1);
                    if !rt.logged {
                        rt.first_h = hours;
                    }
                    rt.logged = true;
                    rt.last_h = hours;
                    self.events.push(CodeEvent {
                        code: i,
                        pending: false,
                        active: true,
                    });
                } else if !rt.pending {
                    rt.pending = true;
                    self.events.push(CodeEvent {
                        code: i,
                        pending: true,
                        active: false,
                    });
                }
            } else {
                rt.t_on = 0;
                rt.pending = false;
            }
        }
        // EWPS shutdown and lamps.
        let critical = self
            .codes
            .iter()
            .zip(&self.spec.codes)
            .any(|(c, d)| c.active && d.critical);
        if critical && self.spec.ewps == Ewps::Protection {
            self.shut_down = true;
        }
        let lamp = |l: Lamp| {
            self.codes
                .iter()
                .zip(&self.spec.codes)
                .any(|(c, d)| c.active && d.lamp == l)
        };
        self.lamps = (lamp(Lamp::Amber), lamp(Lamp::Red));
        // Totals and published values.
        let n_cyl = self.spec.n_cyl as f64;
        let mdot = q * n_cyl * omega / (4.0 * PI);
        let fuel_rate = if self.spec.rho_fuel > 0.0 {
            mdot / self.spec.rho_fuel
        } else {
            0.0
        };
        if running {
            self.totals.0 += dt;
        }
        self.totals.1 += omega / (2.0 * PI) * dt;
        self.totals.2 += fuel_rate * dt;
        let q_pk = self
            .spec
            .gov
            .full_load
            .iter()
            .map(|p| p.1)
            .fold(0.0, f64::max)
            .max(1e-12);
        let torque_mode =
            if omega > self.spec.gov.omega_high_idle || self.active_cond(Condition::Overspeed) {
                9.0
            } else if matches!(limit, Limit::FullLoad | Limit::Smoke)
                || (self.fl_factor < 1.0
                    && q > 0.0
                    && q >= self.gov.full_load_fuel(omega) * self.fl_factor - 1e-15)
            {
                8.0
            } else if on_idle_gov
                || self.shut_down
                || !running
                || icp_inhibit
                || q <= 0.0
                || (pedal && val(Channel::Aps) < 0.005)
                || (!pedal && desired_speed <= w_lo + 1e-6)
            {
                0.0
            } else {
                1.0
            };
        let vals = [
            omega,
            val(Channel::Aps),
            (q / q_fl.max(1e-12)).clamp(0.0, 1.25),
            eop,
            val(Channel::Map) - bap,
            ect,
            val(Channel::Mat),
            val(Channel::Iat),
            val(Channel::Eot),
            f64::NAN,
            bat,
            fuel_rate,
            bap,
            if icp_ok { icp_val } else { f64::NAN },
            self.totals.0,
            self.totals.1,
            self.totals.2,
            self.spec.rated.1,
            self.spec.rated.0,
            torque_mode,
            (demand_q / q_pk).clamp(0.0, 1.25),
            (q / q_pk).clamp(0.0, 1.25),
            f64::NAN,
            desired_speed,
            f64::NAN,
            w_lo,
            self.spec.gov.omega_high_idle,
            self.spec.t_ref_n_m,
        ];
        self.published.copy_from_slice(&vals);
        self.published_err = [false; QUANTITIES.len()];
        self.published_err[1] = !ok(Channel::Aps);
        self.published_err[3] = !ok(Channel::Eop);
        self.published_err[4] = !ok(Channel::Map) || !ok(Channel::Bap);
        self.published_err[5] = !ok(Channel::Ect);
        self.published_err[6] = !ok(Channel::Mat);
        self.published_err[7] = !ok(Channel::Iat);
        self.published_err[8] = !ok(Channel::Eot);
        self.published_err[10] = bat < bat_lo
            || bat > bat_hi
            || self.active_cond(Condition::BatLow)
            || self.active_cond(Condition::BatHigh);
        self.published_err[12] = !ok(Channel::Bap);
        self.published_err[13] = !icp_ok;
        let o = EcmOutputs {
            q_kg: q,
            air: out,
            can2: EcmCommands {
                q_kg: q,
                eot_k: val(Channel::Eot),
                // The IDM times the pulses on the measured ICP, or on the desired ICP when
                // the sensor has failed.
                icp_pa: if icp_ok { icp_val } else { icp_target },
                x_egr: out.x_egr,
            },
        };
        self.last = (o, limit);
        o
    }

    fn active_cond(&self, c: Condition) -> bool {
        self.codes
            .iter()
            .zip(&self.spec.codes)
            .any(|(r, d)| r.active && d.cond == c)
    }

    /// Forces a code on or off (fault injection); returns `false` when no matching code
    /// exists in the table.
    pub fn force(&mut self, ident: Ident, fmi: u8, on: bool) -> bool {
        let mut known = false;
        for (r, d) in self.codes.iter_mut().zip(&self.spec.codes) {
            if d.ident == ident && d.fmi == fmi {
                r.forced = on;
                known = true;
            }
        }
        known
    }

    /// Suppresses a code (fault injection: the diagnostic never sees its condition while
    /// suppressed); returns `false` when no matching code exists in the table.
    pub fn suppress(&mut self, ident: Ident, fmi: u8, on: bool) -> bool {
        let mut known = false;
        for (r, d) in self.codes.iter_mut().zip(&self.spec.codes) {
            if d.ident == ident && d.fmi == fmi {
                r.suppressed = on;
                known = true;
            }
        }
        known
    }

    /// The published values and the code table as the J1587 node reads them.
    #[must_use]
    pub fn j1587_view(&mut self) -> esim_j1587::Published<'_> {
        self.states.clear();
        for (r, d) in self.codes.iter().zip(&self.spec.codes) {
            self.states.push(CodeState {
                ident: d.ident,
                fmi: d.fmi,
                active: r.active,
                logged: r.logged,
                count: r.count,
                first_h: r.first_h,
                last_h: r.last_h,
                seconds_active: r.seconds_active,
            });
        }
        esim_j1587::Published {
            values: &self.published,
            codes: &self.states,
        }
    }

    /// DM1 and DM2 entries (PID and mapped SID codes) and the J1939 lamps.
    #[must_use]
    pub fn dm(&mut self) -> (&[DtcEntry], &[DtcEntry], Lamps) {
        self.dm1.clear();
        self.dm2.clear();
        for (r, d) in self.codes.iter().zip(&self.spec.codes) {
            let e = DtcEntry {
                spn: d.spn,
                fmi: d.fmi,
                oc: r.count.min(126),
            };
            if r.active {
                self.dm1.push(e);
            } else if r.logged {
                self.dm2.push(e);
            }
        }
        (
            &self.dm1,
            &self.dm2,
            Lamps {
                awl: u8::from(self.lamps.0),
                rsl: u8::from(self.lamps.1),
                ..Lamps::default()
            },
        )
    }

    /// Clears the count (and the log entry) of one inactive code, or of every inactive
    /// code (J1587 PID 195 / J1939 DM3).
    pub fn clear(&mut self, which: Option<(Ident, u8)>) {
        for (r, d) in self.codes.iter_mut().zip(&self.spec.codes) {
            if which.is_none_or(|(id, fmi)| d.ident == id && d.fmi == fmi) && !r.active {
                r.count = 0;
                r.logged = false;
                r.first_h = 0.0;
                r.last_h = 0.0;
                r.seconds_active = 0.0;
            }
        }
    }

    /// Clears all active diagnostic codes and resets their timers and lamps (J1939 DM11).
    pub fn clear_active(&mut self) {
        for r in &mut self.codes {
            if r.active {
                r.pending = false;
                r.active = false;
                r.logged = false;
                r.count = 0;
                r.t_on = 0;
                r.t_off = 0;
                r.first_h = 0.0;
                r.last_h = 0.0;
                r.seconds_active = 0.0;
            }
        }
        let lamp = |l: Lamp| {
            self.codes
                .iter()
                .zip(&self.spec.codes)
                .any(|(c, d)| c.active && d.lamp == l)
        };
        self.lamps = (lamp(Lamp::Amber), lamp(Lamp::Red));
    }
}
