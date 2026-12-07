//! The private CAN 2 link of the DT 466 controller (fact `datalink.private_can`): the ECM
//! sends the fuel command, oil temperature and ICP to the injector drive module (IDM) and
//! the desired EGR position to the EGR drive module; the EGR drive module returns the
//! valve position from its Hall sensors and the IDM its injector coil status
//! ([src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.378]
//! [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.418]).
//!
//! The manual prints neither identifiers, layouts nor rates. Assumption N39: 250 kbit/s,
//! commands every 10 ms, the valve position every 10 ms, the IDM status every 100 ms; the
//! identifiers are proprietary-B J1939 groups of this model (priority 3, ECM source address
//! 0x00, IDM 0x01, EGR drive module 0x02):
//!
//! | PGN | From | Bytes |
//! |---|---|---|
//! | 0xFF01 | ECM | fuel volume per stroke (0.01 mm^3, u16), oil temperature (1 degC, offset −40, u8), ICP (1/256 MPa, u16) |
//! | 0xFF02 | ECM | desired EGR position (0.1 %, u16) |
//! | 0xFF03 | EGR drive module | valve position (0.1 %, u16), actuator fault (bit 0 of byte 3) |
//! | 0xFF04 | IDM | injector coil open, bit per cylinder (u8) |
//!
//! A module that hears no command for the module timeout falls to its safe state (the IDM
//! stops injecting, the EGR drive module closes the valve, N39); the ECM sets DTC 368
//! after 1 s without the EGR drive module (fact `ecu.dtc.368.threshold`) and DTC 543
//! after 1 s without the IDM (N39). Frames are captured in candump format on `can2`.
//!
//! The EGR drive module detects an EGR actuator fault itself and reports it; the ECM sets
//! DTC 365 on the report
//! ([src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.419]). The manual
//! prints neither threshold nor time: the module flags a valve that stays further than a
//! travel fraction from the position it drives to for a time (assumption N41).

use esim_j1939::id::make_id;
use esim_j1939::{CanFrame, frame_bits};

/// Default CAN 2 bit rate (bit/s) (N39).
const DEFAULT_BIT_RATE_PER_S: f64 = 250_000.0;
/// CAN 2.0 intermission between consecutive frames (bits).
const INTERMISSION_BITS: f64 = 3.0;

/// Source addresses on CAN 2 (N39).
const SA_ECM: u8 = 0x00;
const SA_IDM: u8 = 0x01;
const SA_EGR: u8 = 0x02;
/// Proprietary-B groups (N39).
const PGN_FUEL: u32 = 0xFF01;
const PGN_EGR_CMD: u32 = 0xFF02;
const PGN_EGR_POS: u32 = 0xFF03;
const PGN_IDM: u32 = 0xFF04;
const PRIORITY: u8 = 3;

/// A fault of the link or a module.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Can2Fault {
    /// The IDM neither sends nor receives (power, connector or harness).
    IdmSilent,
    /// The EGR drive module neither sends nor receives.
    EgrModuleSilent,
    /// The link carries no frame at all (both CAN 2 wires open).
    BusOpen,
}

/// What the ECM sends at a tick.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EcmCommands {
    /// Fuel per cylinder and cycle (kg).
    pub q_kg: f64,
    /// Oil temperature as the ECM reads it (K).
    pub eot_k: f64,
    /// ICP as the ECM reads it (Pa gauge).
    pub icp_pa: f64,
    /// Desired EGR valve position (0 closed, 1 open).
    pub x_egr: f64,
}

/// What the ECM has received over CAN 2.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EcmView {
    /// Last valve position reported by the EGR drive module.
    pub egr_position: f64,
    /// No EGR drive module message for the DTC 368 time.
    pub egr_lost: bool,
    /// No IDM message for the DTC 543 time.
    pub idm_lost: bool,
    /// Injector coil open flags from the IDM's last status, bit per cylinder.
    pub injector_open: u8,
    /// The EGR drive module's last message reports an EGR actuator fault (DTC 365).
    pub egr_actuator_fault: bool,
}

/// The link and both modules.
#[derive(Clone, Debug)]
pub struct Can2 {
    bit_rate_per_s: f64,
    bus_free_ns: u64,
    periods_ns: (u64, u64, u64),
    timeouts_s: (f64, f64, f64),
    rho_fuel: f64,
    faults: (bool, bool, bool),
    next_count: (u64, u64, u64),
    // Module side: last command received (s), command held.
    idm_heard_s: f64,
    idm_cmd: EcmCommands,
    egr_heard_s: f64,
    egr_cmd: f64,
    // ECM side: last message received (s).
    ecm_egr_s: f64,
    ecm_idm_s: f64,
    view: EcmView,
    // The EGR drive module's actuator monitor (N41): travel fraction and time (s); the
    // time since which the valve has been away from its drive position; the flag.
    egr_monitor: Option<(f64, f64)>,
    egr_away_since_s: Option<f64>,
    egr_fault: bool,
    /// Injector coils open (fault hook), bit per cylinder.
    pub coil_open: u8,
    /// Frames of the last tick with their times (ns), for the capture.
    pub frames: Vec<(u64, CanFrame)>,
}

fn period_ns(s: f64) -> u64 {
    if s.is_finite() && s > 0.0 {
        (libm::round(s * 1e9) as u64).max(1)
    } else {
        0
    }
}

fn u16_le(x: f64, scale: f64) -> [u8; 2] {
    if !(x.is_finite() && scale.is_finite() && scale > 0.0) {
        return 0u16.to_le_bytes();
    }
    let raw = libm::round(x / scale).clamp(0.0, 64255.0) as u16;
    raw.to_le_bytes()
}

fn from_u16(b: &[u8], scale: f64) -> f64 {
    f64::from(u16::from_le_bytes([b[0], b[1]])) * scale
}

impl Can2 {
    /// The link at time 0 with the modules holding `start` (both heard at time 0):
    /// periods (s) of the commands, the valve position and the IDM status; timeouts (s) of
    /// DTC 368, DTC 543 and of a module without commands; fuel density (kg/m^3).
    #[must_use]
    pub fn new(
        periods_s: (f64, f64, f64),
        timeouts_s: (f64, f64, f64),
        rho_fuel: f64,
        start: EcmCommands,
    ) -> Self {
        let start_egr = if start.x_egr.is_finite() {
            start.x_egr.clamp(0.0, 1.0)
        } else {
            0.0
        };
        Self {
            bit_rate_per_s: DEFAULT_BIT_RATE_PER_S,
            bus_free_ns: 0,
            periods_ns: (
                period_ns(periods_s.0),
                period_ns(periods_s.1),
                period_ns(periods_s.2),
            ),
            timeouts_s,
            rho_fuel,
            faults: (false, false, false),
            next_count: (0, 0, 0),
            idm_heard_s: 0.0,
            idm_cmd: EcmCommands {
                x_egr: start_egr,
                ..start
            },
            egr_heard_s: 0.0,
            egr_cmd: start_egr,
            ecm_egr_s: 0.0,
            ecm_idm_s: 0.0,
            view: EcmView {
                egr_position: start_egr,
                ..EcmView::default()
            },
            egr_monitor: None,
            egr_away_since_s: None,
            egr_fault: false,
            coil_open: 0,
            frames: Vec::with_capacity(16),
        }
    }

    /// Sets the CAN 2 bit rate (bit/s) used to serialize frame wire times; non-finite or
    /// non-positive rates are ignored (keeping the default 250 kbit/s).
    #[must_use]
    pub fn with_bit_rate(mut self, bit_rate_per_s: f64) -> Self {
        if bit_rate_per_s.is_finite() && bit_rate_per_s > 0.0 {
            self.bit_rate_per_s = bit_rate_per_s;
        }
        self
    }

    /// The link with the EGR drive module's actuator monitor: a valve further than `dev`
    /// (travel fraction) from the position the module drives to for `time_s` (s) is an
    /// actuator fault, which the module reports with the valve position.
    #[must_use]
    pub fn with_egr_monitor(mut self, dev: f64, time_s: f64) -> Self {
        self.egr_monitor = Some((dev, time_s));
        self
    }

    /// Sets or clears a fault.
    pub fn set_fault(&mut self, f: Can2Fault, on: bool) {
        match f {
            Can2Fault::IdmSilent => self.faults.0 = on,
            Can2Fault::EgrModuleSilent => self.faults.1 = on,
            Can2Fault::BusOpen => self.faults.2 = on,
        }
    }

    /// What the ECM has received, as of the last tick.
    #[must_use]
    pub fn view(&self) -> EcmView {
        self.view
    }

    fn idm_up(&self) -> bool {
        !(self.faults.0 || self.faults.2)
    }

    fn egr_up(&self) -> bool {
        !(self.faults.1 || self.faults.2)
    }

    /// Emits `frame` onto the CAN 2 capture starting no earlier than `t_ns`, advancing the
    /// bus busy clock by the CAN 2.0B frame duration plus 3-bit intermission at
    /// `self.bit_rate_per_s`.
    fn emit_frame(&mut self, t_ns: u64, frame: CanFrame) {
        let start_ns = self.bus_free_ns.max(t_ns);
        let dur_ns = libm::round(f64::from(frame_bits(&frame)) * 1e9 / self.bit_rate_per_s) as u64;
        let ifs_ns = libm::round(INTERMISSION_BITS * 1e9 / self.bit_rate_per_s) as u64;
        let end_ns = start_ns.saturating_add(dur_ns);
        self.bus_free_ns = end_ns.saturating_add(ifs_ns);
        self.frames.push((end_ns, frame));
    }

    /// One tick at time `t_s` (s): the ECM's commands `cmd` go out when due, the modules
    /// answer when due (the EGR drive module reports the valve position `x_valve` its Hall
    /// sensors read); the ECM's view is updated. No allocation after the first ticks.
    pub fn tick(&mut self, t_s: f64, cmd: &EcmCommands, x_valve: f64) {
        self.frames.clear();
        let t_ns = if t_s.is_finite() && t_s >= 0.0 {
            libm::round(t_s * 1e9) as u64
        } else {
            0
        };
        let x_valve = if x_valve.is_finite() {
            x_valve.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if self.periods_ns.0 > 0 && t_ns >= self.next_count.0.saturating_mul(self.periods_ns.0) {
            self.next_count.0 = t_ns / self.periods_ns.0 + 1;
            // Fuel volume per stroke (mm^3), EOT (degC + 40), ICP (1/256 MPa).
            let mm3 = if self.rho_fuel > 0.0 {
                cmd.q_kg / self.rho_fuel * 1e9
            } else {
                0.0
            };
            let v = u16_le(mm3, 0.01);
            let eot = if cmd.eot_k.is_finite() {
                libm::round(cmd.eot_k - 273.15 + 40.0).clamp(0.0, 250.0) as u8
            } else {
                0
            };
            let icp = u16_le(cmd.icp_pa, 1.0e6 / 256.0);
            let fuel = CanFrame::from_bytes(
                make_id(PRIORITY, PGN_FUEL, 0xFF, SA_ECM),
                [v[0], v[1], eot, icp[0], icp[1], 0xFF, 0xFF, 0xFF],
                8,
            );
            let x_egr = if cmd.x_egr.is_finite() {
                cmd.x_egr.clamp(0.0, 1.0)
            } else {
                0.0
            };
            let x = u16_le(x_egr * 100.0, 0.1);
            let egr = CanFrame::from_bytes(
                make_id(PRIORITY, PGN_EGR_CMD, 0xFF, SA_ECM),
                [x[0], x[1], 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
                8,
            );
            if !self.faults.2 {
                self.emit_frame(t_ns, fuel);
                self.emit_frame(t_ns, egr);
            }
            if self.idm_up() {
                self.idm_heard_s = t_s;
                self.idm_cmd = EcmCommands {
                    q_kg: from_u16(&fuel.data[0..2], 0.01) * 1e-9 * self.rho_fuel,
                    eot_k: f64::from(fuel.data[2]) - 40.0 + 273.15,
                    icp_pa: from_u16(&fuel.data[3..5], 1.0e6 / 256.0),
                    x_egr: 0.0,
                };
            }
            if self.egr_up() {
                self.egr_heard_s = t_s;
                self.egr_cmd = (from_u16(&egr.data[0..2], 0.1) / 100.0).clamp(0.0, 1.0);
            }
        }
        // The drive module's own monitor of the valve against the position it drives to
        // runs whenever the module itself has power (even if CAN 2 wires are open).
        if let Some((dev, time_s)) = self.egr_monitor {
            if !self.faults.1 && (x_valve - self.egr_drive(t_s)).abs() > dev {
                let since = *self.egr_away_since_s.get_or_insert(t_s);
                self.egr_fault = t_s - since >= time_s;
            } else {
                self.egr_away_since_s = None;
                self.egr_fault = false;
            }
        }
        if self.periods_ns.1 > 0 && t_ns >= self.next_count.1.saturating_mul(self.periods_ns.1) {
            self.next_count.1 = t_ns / self.periods_ns.1 + 1;
            if self.egr_up() {
                let x = u16_le(x_valve * 100.0, 0.1);
                let status = 0xFE | u8::from(self.egr_fault);
                let f = CanFrame::from_bytes(
                    make_id(PRIORITY, PGN_EGR_POS, 0xFF, SA_EGR),
                    [x[0], x[1], status, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
                    8,
                );
                self.emit_frame(t_ns, f);
                self.ecm_egr_s = t_s;
                self.view.egr_position = (from_u16(&f.data[0..2], 0.1) / 100.0).clamp(0.0, 1.0);
                self.view.egr_actuator_fault = f.data[2] & 1 != 0;
            }
        }
        if self.periods_ns.2 > 0 && t_ns >= self.next_count.2.saturating_mul(self.periods_ns.2) {
            self.next_count.2 = t_ns / self.periods_ns.2 + 1;
            if self.idm_up() {
                let f = CanFrame::from_bytes(
                    make_id(PRIORITY, PGN_IDM, 0xFF, SA_IDM),
                    [self.coil_open, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF],
                    8,
                );
                self.emit_frame(t_ns, f);
                self.ecm_idm_s = t_s;
                self.view.injector_open = f.data[0];
            }
        }
        // The ECM's timeouts: one second is more than the time between two messages.
        self.view.egr_lost = t_s - self.ecm_egr_s > self.timeouts_s.0;
        self.view.idm_lost = t_s - self.ecm_idm_s > self.timeouts_s.1;
        if self.view.egr_lost {
            // DTC 368: the ECM reports 100 % EGR position (fact ecu.dtc.368.threshold).
            self.view.egr_position = 1.0;
            self.view.egr_actuator_fault = false;
        }
        if self.view.idm_lost {
            self.view.injector_open = 0;
        }
    }

    /// The EGR valve position the drive module drives to at time `t_s` (s): the last
    /// command, or closed without power or without commands for the module timeout.
    #[must_use]
    pub fn egr_drive(&self, t_s: f64) -> f64 {
        if self.safe_states(t_s).1 {
            0.0
        } else {
            self.egr_cmd
        }
    }

    /// The fuel command (kg per cylinder and cycle) and the ICP (Pa gauge) the IDM injects
    /// with at time `t_s` (s): nothing without power or without commands for the module
    /// timeout.
    #[must_use]
    pub fn idm_command(&self, t_s: f64) -> (f64, f64) {
        if self.safe_states(t_s).0 {
            (0.0, self.idm_cmd.icp_pa)
        } else {
            (self.idm_cmd.q_kg, self.idm_cmd.icp_pa)
        }
    }

    /// Whether each module is in its safe state at time `t_s` (s), `(idm, egr_module)`:
    /// without power (immediate) or without commands for the module timeout (e.g. CAN 2
    /// wires open while modules remain powered).
    #[must_use]
    pub fn safe_states(&self, t_s: f64) -> (bool, bool) {
        (
            self.faults.0 || t_s - self.idm_heard_s > self.timeouts_s.2,
            self.faults.1 || t_s - self.egr_heard_s > self.timeouts_s.2,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn link() -> Can2 {
        let start = EcmCommands {
            q_kg: 80.0e-6,
            eot_k: 370.0,
            icp_pa: 20.0e6,
            x_egr: 0.3,
        };
        Can2::new((0.01, 0.01, 0.1), (1.0, 1.0, 1.0), 850.0, start)
    }

    /// Commands reach the modules within the frame resolution, and the ECM hears the
    /// valve position and the coil status.
    #[test]
    fn commands_and_reports_cross_the_link() {
        let mut c = link();
        let cmd = EcmCommands {
            q_kg: 91.3e-6,
            eot_k: 372.15,
            icp_pa: 17.0e6,
            x_egr: 0.123,
        };
        c.coil_open = 0b100;
        for k in 0..200 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.2);
        }
        let (q, p) = c.idm_command(0.2);
        assert!((q - cmd.q_kg).abs() < 0.01e-9 * 850.0, "{q}");
        assert!((p - cmd.icp_pa).abs() < 4.0e3, "{p}");
        assert!((c.egr_drive(0.2) - 0.123).abs() < 1e-3);
        let v = c.view();
        assert!((v.egr_position - 0.2).abs() < 1e-3 && !v.egr_lost && !v.idm_lost);
        assert_eq!(v.injector_open, 0b100);
    }

    /// A silent EGR drive module closes the valve after the module timeout, and the ECM
    /// flags it lost (DTC 368) after its own timeout and reports 100 % position; the IDM
    /// keeps injecting.
    #[test]
    fn a_silent_egr_module_closes_the_valve_and_is_flagged() {
        let mut c = link();
        let cmd = EcmCommands {
            q_kg: 80.0e-6,
            eot_k: 370.0,
            icp_pa: 20.0e6,
            x_egr: 0.3,
        };
        c.set_fault(Can2Fault::EgrModuleSilent, true);
        for k in 0..900 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.3);
        }
        assert!(!c.view().egr_lost);
        for k in 900..1100 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.3);
        }
        assert!(c.view().egr_lost && !c.view().idm_lost);
        assert_eq!(c.view().egr_position, 1.0);
        assert_eq!(c.egr_drive(1.1), 0.0);
        assert!(c.idm_command(1.1).0 > 0.0);
    }

    /// The drive module reports an actuator fault once the valve has stayed away from
    /// the commanded position for the monitor's time, and withdraws it when the valve
    /// follows again; a valve that only lags the command is no fault.
    #[test]
    fn the_egr_module_reports_a_valve_that_does_not_follow() {
        let mut c = link().with_egr_monitor(0.1, 5.0);
        let cmd = EcmCommands {
            q_kg: 80.0e-6,
            eot_k: 370.0,
            icp_pa: 20.0e6,
            x_egr: 0.3,
        };
        // Stuck at 0.6 against a command of 0.3.
        for k in 0..4900 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.6);
        }
        assert!(!c.view().egr_actuator_fault);
        for k in 4900..5100 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.6);
        }
        assert!(c.view().egr_actuator_fault);
        for k in 5100..5200 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.31);
        }
        assert!(!c.view().egr_actuator_fault);
        // Within the band the whole time: never a fault.
        let mut c = link().with_egr_monitor(0.1, 5.0);
        for k in 0..7000 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.38);
        }
        assert!(!c.view().egr_actuator_fault);
    }

    /// An open bus silences both modules: the IDM stops injecting after the module
    /// timeout and both are flagged lost.
    #[test]
    fn an_open_bus_stops_injection() {
        let mut c = link();
        let cmd = EcmCommands::default();
        c.set_fault(Can2Fault::BusOpen, true);
        for k in 0..1100 {
            c.tick(f64::from(k) * 1e-3, &cmd, 0.0);
        }
        assert!(c.view().idm_lost && c.view().egr_lost);
        assert_eq!(c.idm_command(1.1).0, 0.0);
        assert!(c.frames.is_empty());
    }
}
