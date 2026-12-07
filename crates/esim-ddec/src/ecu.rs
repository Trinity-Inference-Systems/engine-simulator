//! The DDEC IV controller of the Series 60 (design `docs/design/ddec-iv-eui-j1587.md`):
//! input processing of the ADC counts, speed from the timing reference sensor, the code
//! table with maturation and occurrence counts, engine protection (warning, 30 s
//! rampdown, shutdown), the Check Engine and Stop Engine lamps with the flash codes, the
//! limiting-speed governor with its droop, the full-load and smoke limits, and the unit
//! injector pulses.

use std::f64::consts::PI;

use esim_ecu::control::{Controller, Demand, Limit};
use esim_j1587::CodeState;
use esim_sensor::EcuInputs;

use crate::eui::Injectors;
use crate::flash::FlashPlan;
use crate::spec::{Channel, CodeKind, Condition, DdecSpec, Protection, QUANTITIES};

/// Operator switches.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Switches {
    /// Diagnostic Request Switch held.
    pub diag_request: bool,
}

/// Run-time state of one code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CodeRt {
    /// Condition tripped and maturing (not yet active).
    pub pending: bool,
    /// Active.
    pub active: bool,
    /// Logged (active once, count not cleared).
    pub logged: bool,
    /// Occurrence count (0–255).
    pub count: u8,
    /// Ticks the condition has held (maturation).
    pub t_on: u32,
    /// Ticks the condition has been absent (healing).
    pub t_off: u32,
    /// Engine hours when first logged.
    pub first_h: f64,
    /// Engine hours when it last became active.
    pub last_h: f64,
    /// Seconds active in total.
    pub seconds_active: f64,
    /// Activation sequence number (larger is more recent).
    pub seq: u64,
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

/// The controller's readings of its inputs (SI).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Readings {
    /// Coolant (K).
    pub coolant_k: f64,
    /// Oil (K).
    pub oil_k: f64,
    /// Fuel (K).
    pub fuel_k: f64,
    /// Intake air after the cooler (K).
    pub air_k: f64,
    /// Boost, absolute (Pa).
    pub boost_pa: f64,
    /// Oil pressure, gauge (Pa).
    pub oil_pa: f64,
    /// Throttle (0–1).
    pub throttle: f64,
    /// Battery (V).
    pub battery_v: f64,
    /// Monitored 5 V sensor supply voltage (V).
    pub sup1_v: f64,
    /// Pin voltages in channel order (V).
    pub pins: [f64; 9],
}

/// The controller.
#[derive(Debug)]
pub struct Ddec {
    /// Description.
    pub spec: DdecSpec,
    ctrl: Controller,
    /// The limiting-speed governor's idle governor (at low idle, the all-speed law).
    idle: Controller,
    /// Unit injectors (fault hook: `actual_s`).
    pub injectors: Injectors,
    /// Code states, in table order.
    pub codes: Vec<CodeRt>,
    states: Vec<CodeState>,
    /// Events of the last step.
    pub events: Vec<CodeEvent>,
    /// Readings of the last step.
    pub readings: Readings,
    /// Crank speed (rad/s).
    pub omega: f64,
    last_edge_us: Option<u64>,
    dt_buf: [u64; 5],
    dt_len: u8,
    dt_pos: u8,
    t_s: f64,
    seq: u64,
    sel_since_s: Option<f64>,
    /// Engine shut down by protection.
    pub shut_down: bool,
    overspeed_cut: bool,
    flash: Option<(f64, FlashPlan)>,
    /// Stop Engine Light, Check Engine Light.
    pub lamps: (bool, bool),
    /// Published values in [`QUANTITIES`] order (SI; NaN not configured).
    pub published: Vec<f64>,
    /// Whether each published quantity has an active input sensor fault (for J1939 Error).
    pub published_err: [bool; QUANTITIES.len()],
    /// When true, `Demand::Speed` derives its target speed from the measured TPS reading
    /// between low and high idle (so TPS faults affect all-speed governor mode too).
    pub all_speed_from_tps: bool,
    /// Engine seconds, revolutions and fuel (m^3) totals.
    pub totals: (f64, f64, f64),
    /// Last fuel command and the limit that set it.
    pub last: (f64, Limit),
    /// Full-load fuel factor of the protection (1 without a rampdown).
    pub fl_factor: f64,
}

impl Ddec {
    /// A controller at the start of a run whose plant holds fuel `q0` (kg per cycle) at
    /// `omega0` (rad/s), with engine hours `hours_s` at the start.
    #[must_use]
    pub fn new(spec: DdecSpec, q0: f64, omega0: f64, hours_s: f64) -> Self {
        let n = spec.codes.len();
        let injectors = Injectors::new(
            spec.n_cyl,
            spec.eui[0],
            spec.eui[1],
            (spec.eui[3], spec.eui[2]),
        );
        let ctrl = Controller::new(spec.ctrl.clone(), q0);
        // The idle governor holds the start's fuel when the run starts at idle.
        let at_idle = omega0 <= 1.1 * spec.ctrl.omega_low_idle;
        let idle = Controller::new(spec.ctrl.clone(), if at_idle { q0 } else { 0.0 });
        Self {
            ctrl,
            idle,
            injectors,
            codes: vec![
                CodeRt {
                    pending: false,
                    active: false,
                    logged: false,
                    count: 0,
                    t_on: 0,
                    t_off: 0,
                    first_h: 0.0,
                    last_h: 0.0,
                    seconds_active: 0.0,
                    seq: 0,
                    forced: false,
                    suppressed: false,
                };
                n
            ],
            states: Vec::with_capacity(n),
            events: Vec::with_capacity(n),
            readings: Readings::default(),
            omega: omega0,
            last_edge_us: None,
            dt_buf: [0; 5],
            dt_len: 0,
            dt_pos: 0,
            t_s: 0.0,
            seq: 0,
            sel_since_s: None,
            shut_down: false,
            overspeed_cut: false,
            flash: None,
            lamps: (false, false),
            published: vec![f64::NAN; QUANTITIES.len()],
            published_err: [false; QUANTITIES.len()],
            all_speed_from_tps: false,
            totals: (hours_s, 0.0, 0.0),
            last: (q0, Limit::Demand),
            fl_factor: 1.0,
            spec,
        }
    }

    fn volts(&self, count: u16) -> f64 {
        let (v_ref, bits) = self.spec.adc;
        (f64::from(count) + 0.5) * v_ref / f64::from(1u32 << bits)
    }

    fn thermistor_k(&self, v: f64) -> f64 {
        let v_ref = self.spec.adc.0;
        let r = self.spec.r_pull_up * v / (v_ref - v).max(1e-9);
        self.spec.thermistor.temperature(r)
    }

    fn pressure(&self, v: f64, v_sup: f64, range: (f64, f64)) -> f64 {
        let (lo, span) = self.spec.pressure_lo_span;
        if !(v.is_finite() && v_sup.is_finite() && v_sup > 0.0 && span.abs() > 0.0) {
            return range.0.max(0.0);
        }
        (range.0 + (v / v_sup - lo) / span * (range.1 - range.0)).max(0.0)
    }

    fn in_range(&self, v: f64) -> bool {
        v >= self.spec.fault_v.0 && v <= self.spec.fault_v.1
    }

    /// One controller tick `k`: reads `inp`, runs the diagnostics, protection and lamps,
    /// and returns the mean fuel the injectors deliver (kg per cylinder and cycle) for the
    /// operator `demand` (the throttle comes from its sensor in pedal mode).
    #[allow(clippy::too_many_lines)]
    pub fn step(&mut self, k: u64, inp: &EcuInputs, sw: Switches, demand: Demand) -> f64 {
        let dt = self.spec.tick_s;
        self.t_s = k as f64 * dt;
        self.events.clear();
        // Inputs.
        let mut pins = [0.0; 9];
        for (i, p) in pins.iter_mut().enumerate().take(8) {
            *p = self.volts(inp.counts.get(i).copied().unwrap_or(0));
        }
        let sup1_v = match inp.counts.get(Channel::Sup1 as usize) {
            Some(&c) => {
                let pin = self.volts(c);
                pins[Channel::Sup1 as usize] = pin;
                pin / 0.5
            }
            None => {
                pins[Channel::Sup1 as usize] = 0.5 * self.spec.v_supply;
                self.spec.v_supply
            }
        };
        // Only apply ratiometric supply correction when the monitored supply is near
        // nominal (within ±20%); a shorted-to-ground or shorted-to-battery supply must
        // not fabricate phantom mid-scale readings.
        let v_sup_eff = if sup1_v >= 0.8 * self.spec.v_supply && sup1_v <= 1.2 * self.spec.v_supply
        {
            sup1_v
        } else {
            self.spec.v_supply
        };
        let sub = self.spec.substitutes_k;
        let mut in_range = [false; 9];
        for (f, &v) in in_range.iter_mut().zip(&pins).take(8) {
            *f = self.in_range(v);
        }
        in_range[Channel::Sup1 as usize] = true;
        let ok = |c: Channel| in_range[c as usize];
        let temp = |c: Channel, s: f64| {
            if ok(c) {
                self.thermistor_k(pins[c as usize])
            } else {
                s
            }
        };
        let readings = Readings {
            coolant_k: temp(Channel::Cts, sub[0]),
            air_k: temp(Channel::Ats, sub[1]),
            fuel_k: temp(Channel::Fts, sub[2]),
            oil_k: temp(Channel::Ots, sub[3]),
            boost_pa: if ok(Channel::Tbs) {
                self.pressure(
                    pins[Channel::Tbs as usize],
                    v_sup_eff,
                    self.spec.boost_range,
                )
            } else {
                self.spec.boost_range.0
            },
            oil_pa: if ok(Channel::Ops) {
                self.pressure(pins[Channel::Ops as usize], v_sup_eff, self.spec.oil_range)
            } else {
                f64::NAN
            },
            throttle: if ok(Channel::Tps) {
                let (lo, span) = self.spec.throttle_lo_span;
                ((pins[Channel::Tps as usize] / v_sup_eff - lo) / span).clamp(0.0, 1.0)
            } else {
                0.0
            },
            battery_v: pins[Channel::Battery as usize] / self.spec.battery_ratio,
            sup1_v,
            pins,
        };
        self.readings = readings;
        // Speed from TRS edges with a 5-interval median filter rejecting single-edge EMI
        // glitches; none for 0.2 s (including from t = 0) means stopped.
        let tooth = if self.spec.trs_teeth > 0 {
            2.0 * PI / self.spec.trs_teeth as f64
        } else {
            0.0
        };
        let now_us = libm::round(self.t_s * 1e6) as u64;
        let min_dt_us = if self.spec.overspeed_rad_per_s > 0.0 {
            (tooth / (2.5 * self.spec.overspeed_rad_per_s) * 1e6).max(50.0) as u64
        } else {
            50
        };
        for &t in inp.crank.as_slice() {
            if let Some(prev) = self.last_edge_us {
                if t <= prev {
                    continue;
                }
                let dt_us = t - prev;
                if dt_us >= min_dt_us {
                    self.dt_buf[usize::from(self.dt_pos)] = dt_us;
                    self.dt_pos = (self.dt_pos + 1) % 5;
                    if self.dt_len < 5 {
                        self.dt_len += 1;
                    }
                    let n = usize::from(self.dt_len);
                    let mut tmp = self.dt_buf;
                    tmp[..n].sort_unstable();
                    let med = tmp[n / 2];
                    if med > 0 && tooth > 0.0 {
                        self.omega = tooth / (med as f64 * 1e-6);
                    }
                    self.last_edge_us = Some(t);
                }
            } else {
                self.last_edge_us = Some(t);
            }
        }
        if now_us.saturating_sub(self.last_edge_us.unwrap_or(0)) > 200_000 {
            self.omega = 0.0;
            self.dt_len = 0;
            self.dt_pos = 0;
            self.last_edge_us = None;
        }
        let omega = self.omega;
        let running = omega > self.spec.injector_enable_rad_per_s;
        // Diagnostics.
        let hours = self.totals.0 / 3600.0;
        let (mature, heal) = self.spec.mature_heal_s;
        let (d_cool, d_oil_t, d_oil_p) = self.spec.delays_s;
        let line = self.spec.oil_line;
        let oil_line = |w: f64| {
            let dw = line[1].0 - line[0].0;
            let f = if dw > 0.0 {
                ((w - line[0].0) / dw).clamp(0.0, 1.0)
            } else {
                0.0
            };
            line[0].1 + f * (line[1].1 - line[0].1)
        };
        let warm = |c: Channel| {
            let other = if c == Channel::Cts {
                readings.oil_k
            } else {
                readings.coolant_k
            };
            other > self.spec.warm_k
        };
        let (v_lo, v_hi) = self.spec.fault_v;
        let thermistor =
            |c: Channel| matches!(c, Channel::Cts | Channel::Ots | Channel::Fts | Channel::Ats);
        for i in 0..self.codes.len() {
            let def = &self.spec.codes[i];
            let was_active = self.codes[i].active;
            let (cond, enable, delay) = match def.cond {
                Condition::High(c) => (pins[c as usize] > v_hi, !thermistor(c) || warm(c), mature),
                Condition::Low(c) => (pins[c as usize] < v_lo, true, mature),
                Condition::ProtectCoolant => {
                    let lim = if was_active {
                        self.spec.limits_k.0 - 2.0
                    } else {
                        self.spec.limits_k.0
                    };
                    (
                        ok(Channel::Cts) && readings.coolant_k > lim,
                        running,
                        d_cool,
                    )
                }
                Condition::ProtectOilT => {
                    let lim = if was_active {
                        self.spec.limits_k.1 - 2.0
                    } else {
                        self.spec.limits_k.1
                    };
                    (ok(Channel::Ots) && readings.oil_k > lim, running, d_oil_t)
                }
                Condition::ProtectOilP => {
                    let lim = if was_active {
                        oil_line(omega) + 10_000.0
                    } else {
                        oil_line(omega)
                    };
                    (ok(Channel::Ops) && readings.oil_pa < lim, running, d_oil_p)
                }
                Condition::Overspeed => {
                    let lim = if was_active {
                        0.99 * self.spec.overspeed_rad_per_s
                    } else {
                        self.spec.overspeed_rad_per_s
                    };
                    (omega > lim, true, 0.0)
                }
                Condition::EuiLong(c) => (
                    self.injectors
                        .actual_s
                        .get(c)
                        .is_some_and(|&t| t > self.spec.eui[2]),
                    running && readings.oil_k >= self.spec.eui_enable_oil_k,
                    mature,
                ),
                Condition::EuiShort(c) => (
                    self.injectors
                        .actual_s
                        .get(c)
                        .is_some_and(|&t| t < self.spec.eui[3]),
                    running && readings.oil_k >= self.spec.eui_enable_oil_k,
                    mature,
                ),
            };
            let n_mature = libm::round(delay / dt) as u32;
            let n_heal = libm::round(heal / dt) as u32;
            let r = &mut self.codes[i];
            // Unified fault-manager semantics matching esim-ecu: forcing wins over
            // suppression and enable; !enable && !forced freezes timers.
            let cond = (cond && !r.suppressed) || r.forced;
            if !enable && !r.forced {
                if r.active {
                    r.seconds_active += dt;
                }
                continue;
            }
            if r.active {
                r.seconds_active += dt;
                if cond {
                    r.t_off = 0;
                } else {
                    r.t_off += 1;
                    if r.t_off >= n_heal {
                        r.active = false;
                        r.pending = false;
                        r.t_on = 0;
                        self.events.push(CodeEvent {
                            code: i,
                            pending: false,
                            active: false,
                        });
                    }
                }
            } else if cond {
                r.t_on += 1;
                if r.t_on >= n_mature {
                    r.pending = false;
                    r.active = true;
                    r.t_off = 0;
                    r.count = r.count.saturating_add(1);
                    if !r.logged {
                        r.first_h = hours;
                    }
                    r.logged = true;
                    r.last_h = hours;
                    self.seq += 1;
                    r.seq = self.seq;
                    self.events.push(CodeEvent {
                        code: i,
                        pending: false,
                        active: true,
                    });
                } else if !r.pending {
                    r.pending = true;
                    self.events.push(CodeEvent {
                        code: i,
                        pending: true,
                        active: false,
                    });
                }
            } else {
                r.t_on = 0;
                r.pending = false;
            }
        }
        // Protection.
        let protect = self
            .codes
            .iter()
            .zip(&self.spec.codes)
            .any(|(r, d)| r.active && d.kind == CodeKind::Protection);
        if protect {
            let t0 = *self.sel_since_s.get_or_insert(self.t_s);
            let (t_ramp, frac) = self.spec.rampdown;
            let x = if t_ramp > 0.0 && t_ramp.is_finite() {
                ((self.t_s - t0) / t_ramp).clamp(0.0, 1.0)
            } else {
                1.0
            };
            match self.spec.protection {
                Protection::WarningOnly => self.fl_factor = 1.0,
                Protection::Rampdown => {
                    self.fl_factor = (1.0 - (1.0 - frac.clamp(0.0, 1.0)) * x).clamp(0.0, 1.0);
                }
                Protection::Shutdown => {
                    if x >= 1.0 {
                        self.shut_down = true;
                    }
                }
            }
        } else {
            self.sel_since_s = None;
            self.fl_factor = 1.0;
        }
        // Lamps.
        let any_active = self.codes.iter().any(|r| r.active);
        let bulb = self.t_s < self.spec.bulb_check_s;
        let mut sel = bulb || protect;
        let mut cel = bulb || any_active;
        if self.shut_down {
            let [on, off, _, _] = self.spec.flash_s;
            let period = on + off;
            sel = period > 0.0 && self.t_s.rem_euclid(period) < on;
        }
        if self.events.iter().any(|e| !e.pending) {
            self.flash = None;
        }
        let idling = omega <= self.spec.ctrl.omega_low_idle * 1.1;
        if sw.diag_request && (!running || idling) {
            if self.flash.is_none() {
                let mut act: Vec<(u64, u8)> = self
                    .codes
                    .iter()
                    .zip(&self.spec.codes)
                    .filter(|(r, _)| r.active)
                    .map(|(r, d)| (r.seq, d.flash))
                    .collect();
                act.sort_by_key(|a| std::cmp::Reverse(a.0));
                let act: Vec<u8> = act.into_iter().map(|x| x.1).collect();
                let inact: Vec<u8> = self
                    .codes
                    .iter()
                    .zip(&self.spec.codes)
                    .filter(|(r, _)| r.logged && !r.active)
                    .map(|(_, d)| d.flash)
                    .collect();
                self.flash = Some((self.t_s, FlashPlan::new(&act, &inact, self.spec.flash_s)));
            }
            if let Some((t0, plan)) = &self.flash {
                (sel, cel) = plan.lamps(self.t_s - t0);
            }
        } else {
            self.flash = None;
        }
        self.lamps = (sel, cel);
        // Governor and limits. The limiting-speed governor: the throttle sets the fuel
        // (percent load) with the droop above rated speed, and the idle governor holds low
        // idle; the engine runs "between idle speed and rated speed"
        // [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.479], on the idle
        // governor at idle [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.241].
        let pedal = matches!(demand, Demand::Pedal(_));
        let (demand, desired_speed) = match demand {
            Demand::Pedal(_) => {
                let w_r = self.spec.rated_rad_per_s;
                let w_hi = self.spec.ctrl.omega_high_idle;
                let droop = if w_hi > w_r {
                    ((w_hi - omega) / (w_hi - w_r)).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                (Demand::Pedal(readings.throttle * droop), f64::NAN)
            }
            Demand::Speed(w) => {
                let w_lo = self.spec.ctrl.omega_low_idle;
                let w_hi = self.spec.ctrl.omega_high_idle;
                let w_set = if self.all_speed_from_tps {
                    w_lo + readings.throttle * (w_hi - w_lo)
                } else {
                    w.clamp(w_lo, w_hi)
                };
                (Demand::Speed(w_set), w_set)
            }
        };
        if omega > self.spec.overspeed_rad_per_s {
            self.overspeed_cut = true;
        } else if omega < 0.99 * self.spec.overspeed_rad_per_s {
            self.overspeed_cut = false;
        }
        let overspeed = self.overspeed_cut;
        let mut on_idle_gov = false;
        let (q, limit, demand_q) = if self.shut_down || !running || overspeed {
            self.ctrl.track_integral(0.0);
            self.ctrl.demand = 0.0;
            self.idle.track_integral(0.0);
            self.idle.demand = 0.0;
            (0.0, Limit::Zero, 0.0)
        } else {
            let (p, t, f) = (readings.boost_pa, readings.air_k, self.fl_factor);
            let q = self.ctrl.update_limited(omega, p, t, demand, f);
            if pedal {
                let w_idle = self.spec.ctrl.omega_low_idle;
                let q_idle = self
                    .idle
                    .update_limited(omega, p, t, Demand::Speed(w_idle), f);
                if q_idle > q {
                    on_idle_gov = true;
                    (q_idle, self.idle.limit, self.idle.demand)
                } else {
                    self.idle.track_integral(q.min(q_idle));
                    (q, self.ctrl.limit, self.ctrl.demand)
                }
            } else {
                self.idle.track_integral(0.0);
                (q, self.ctrl.limit, self.ctrl.demand)
            }
        };
        self.last = (q, limit);
        let delivered = self.injectors.mean_delivered(q, omega);
        // Totals and published values (fuel density corrected for measured fuel temperature).
        let n_cyl = self.spec.n_cyl as f64;
        let mdot = delivered * n_cyl * omega / (4.0 * PI);
        let rho_f = self.spec.rho_fuel
            / (1.0 + self.spec.beta_fuel * (readings.fuel_k - self.spec.t_rho_ref_k)).max(0.1);
        if running {
            self.totals.0 += dt;
        }
        self.totals.1 += omega / (2.0 * PI) * dt;
        self.totals.2 += mdot / rho_f * dt;
        let q_fl = self.ctrl.rated_full_load_fuel(omega).max(1e-12);
        let q_pk = self
            .spec
            .ctrl
            .full_load
            .iter()
            .map(|p| p.1)
            .fold(0.0, f64::max)
            .max(1e-12);
        let torque_mode = if overspeed || omega > self.spec.ctrl.omega_high_idle {
            9.0
        } else if matches!(limit, Limit::FullLoad | Limit::Smoke)
            || (self.fl_factor < 1.0
                && q > 0.0
                && q >= self.ctrl.full_load_fuel(omega) * self.fl_factor - 1e-15)
        {
            8.0
        } else if on_idle_gov
            || self.shut_down
            || !running
            || q <= 0.0
            || (pedal && readings.throttle < 0.005)
            || (!pedal && desired_speed <= self.spec.ctrl.omega_low_idle + 1e-6)
        {
            0.0
        } else {
            1.0
        };
        let p = &mut self.published;
        let vals = [
            omega,
            readings.throttle,
            (q / q_fl).clamp(0.0, 1.25),
            readings.oil_pa,
            readings.boost_pa - self.spec.boost_range.0,
            readings.coolant_k,
            readings.air_k,
            readings.oil_k,
            readings.fuel_k,
            readings.battery_v,
            mdot / rho_f,
            f64::NAN,
            self.totals.0,
            self.totals.1,
            self.totals.2,
            self.spec.rated_w,
            self.spec.rated_rad_per_s,
            torque_mode,
            (demand_q / q_pk).clamp(0.0, 1.25),
            (delivered / q_pk).clamp(0.0, 1.25),
            f64::NAN,
            desired_speed,
            f64::NAN,
            self.spec.ctrl.omega_low_idle,
            self.spec.ctrl.omega_high_idle,
            self.spec.t_ref_n_m,
        ];
        p.copy_from_slice(&vals);
        self.published_err = [false; QUANTITIES.len()];
        self.published_err[1] = !ok(Channel::Tps);
        self.published_err[3] = !ok(Channel::Ops);
        self.published_err[4] = !ok(Channel::Tbs);
        self.published_err[5] = !ok(Channel::Cts);
        self.published_err[6] = !ok(Channel::Ats);
        self.published_err[7] = !ok(Channel::Ots);
        self.published_err[8] = !ok(Channel::Fts);
        delivered
    }

    /// What the J1587 node publishes: the values and the code table.
    #[must_use]
    pub fn j1587_view(&mut self) -> esim_j1587::Published<'_> {
        self.refresh_states();
        esim_j1587::Published {
            values: &self.published,
            codes: &self.states,
        }
    }

    fn refresh_states(&mut self) {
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
    }

    /// Forces the code `ident` FMI `fmi` active whatever its condition (fault injection),
    /// or releases it; false when the table has no such code.
    pub fn force(&mut self, ident: esim_j1587::Ident, fmi: u8, on: bool) -> bool {
        let mut known = false;
        for (r, d) in self.codes.iter_mut().zip(&self.spec.codes) {
            if d.ident == ident && d.fmi == fmi {
                r.forced = on;
                known = true;
            }
        }
        known
    }

    /// Suppresses the code `ident` FMI `fmi` (fault injection: the diagnostic never sees
    /// its condition while suppressed); false when the table has no such code.
    pub fn suppress(&mut self, ident: esim_j1587::Ident, fmi: u8, on: bool) -> bool {
        let mut known = false;
        for (r, d) in self.codes.iter_mut().zip(&self.spec.codes) {
            if d.ident == ident && d.fmi == fmi {
                r.suppressed = on;
                known = true;
            }
        }
        known
    }

    /// Clears the count (and the log entry) of one code, or of every inactive code.
    pub fn clear(&mut self, which: Option<(esim_j1587::Ident, u8)>) {
        for (r, d) in self.codes.iter_mut().zip(&self.spec.codes) {
            if which.is_none_or(|(id, fmi)| d.ident == id && d.fmi == fmi) && !r.active {
                r.count = 0;
                r.logged = false;
                r.first_h = 0.0;
                r.last_h = 0.0;
                r.seconds_active = 0.0;
                r.seq = 0;
            }
        }
        self.flash = None;
    }

    /// Clears active codes only and refreshes the lamps (J1939 DM11); previously active
    /// (inactive logged) codes are preserved for DM2 / DM3.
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
                r.seq = 0;
            }
        }
        self.flash = None;
        let protect = self
            .codes
            .iter()
            .zip(&self.spec.codes)
            .any(|(r, d)| r.active && d.kind == CodeKind::Protection);
        let any_active = self.codes.iter().any(|r| r.active);
        let bulb = self.t_s < self.spec.bulb_check_s;
        let mut sel = bulb || protect;
        let cel = bulb || any_active;
        if self.shut_down {
            let [on, off, _, _] = self.spec.flash_s;
            let period = on + off;
            sel = period > 0.0 && self.t_s.rem_euclid(period) < on;
        }
        self.lamps = (sel, cel);
    }
}
