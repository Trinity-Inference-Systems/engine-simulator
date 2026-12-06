//! The diagnostic trouble codes of Engine 1 and the fault manager (sensors design, Sections
//! 5.3 and 5.4).

/// Alarm level of a code (Q22; facts `ecu.dtc.alarm_level`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alarm {
    /// Warning: amber lamp.
    Warning,
    /// Stop: red lamp.
    Stop,
}

/// When a code may mature (Section 5.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Enable {
    /// Always while powered.
    Key,
    /// Engine `Running`.
    Run,
    /// `Running` for the enabling time (3 min).
    Run3Min,
    /// Engine `Stopped`.
    Stopped,
}

/// The condition of a code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cond {
    /// Pin (or corrected pin) voltage of a channel above a limit.
    PinHigh(usize, f64),
    /// Pin voltage below a limit.
    PinLow(usize, f64),
    /// Processed value of a channel at or above a threshold, with hysteresis.
    Above(usize, f64, f64),
    /// Oil pressure below table 0 (moderately low) or 1 (extremely low).
    OilLow(usize),
    /// Oil pressure above the stopped limit.
    OilStopped,
    /// Rail pressure differs from its set point.
    RailMismatch,
    /// Barometric pressure out of range, or differing from MAP when stopped.
    Bap,
    /// MAP differs from the MAP model in steady operation.
    MapModel,
    /// Water in fuel.
    Water,
    /// Supply monitor high or low.
    SupplyHigh(usize),
    /// Supply monitor low.
    SupplyLow(usize),
    /// Battery low.
    BatteryLow,
    /// Speed at or above a threshold (rad/s), with hysteresis.
    Overspeed(f64),
    /// No crank edges while pump edges arrive.
    CrankMissing,
    /// Extra crank edges.
    CrankExtra,
    /// Crank gap not found.
    CrankGap,
    /// No pump edges while crank edges arrive.
    PumpMissing,
    /// Extra pump edges.
    PumpExtra,
    /// Pump extra notch not found.
    PumpGap,
    /// Pump reference notch away from its crank angle.
    PumpRef,
    /// A derate is active and the engine is not shut down.
    Derating,
    /// A speed derate is active.
    SpeedDerate,
    /// A protection STOP code with the shutdown sequence enabled.
    ShutdownWarning,
    /// Shutdown executed.
    Shutdown,
    /// Not simulated: set only by injection (M5).
    Never,
}

/// One code of the table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DtcDef {
    /// SPN.
    pub spn: u32,
    /// FMI.
    pub fmi: u8,
    /// Alarm level.
    pub alarm: Alarm,
    /// Enable.
    pub enable: Enable,
    /// Maturation (s).
    pub mature_s: f64,
    /// Healing (s).
    pub heal_s: f64,
    /// Condition.
    pub cond: Cond,
}

/// Fault-manager state of a code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DtcState {
    /// Never set, or cleared.
    Inactive = 0,
    /// Condition true, maturing.
    Pending = 1,
    /// Active.
    Active = 2,
    /// Healed.
    PreviouslyActive = 3,
}

/// The fault manager's record of one code.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DtcStatus {
    /// State.
    pub state: DtcState,
    /// State before `Pending`.
    pub before: DtcState,
    /// Occurrence count (0–126).
    pub oc: u8,
    /// Maturation timer (diagnostic steps).
    pub t_mature: u32,
    /// Healing timer (diagnostic steps).
    pub t_heal: u32,
    /// Tick of the last activation.
    pub since_tick: u64,
    /// The condition with hysteresis, as last evaluated.
    pub cond: bool,
    /// Forced on by injection.
    pub forced: bool,
    /// Suppressed by injection: the diagnostic never sees its condition (a missed
    /// detection); forcing wins over suppression.
    pub suppressed: bool,
}

impl Default for DtcStatus {
    fn default() -> Self {
        Self {
            state: DtcState::Inactive,
            before: DtcState::Inactive,
            oc: 0,
            t_mature: 0,
            t_heal: 0,
            since_tick: 0,
            cond: false,
            forced: false,
            suppressed: false,
        }
    }
}

/// What a step of the fault manager changed, for the event log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DtcChange {
    /// Became pending.
    Pending,
    /// Became active.
    Active,
    /// Healed.
    Healed,
    /// Cleared by DM3 or DM11.
    Cleared,
}

/// One fault-manager step of a code (Section 5.4): `cond` and `enable` at tick `k`, a
/// diagnostic step of `steps_mature` / `steps_heal` steps.
pub fn step(
    s: &mut DtcStatus,
    cond: bool,
    enable: bool,
    steps_mature: u32,
    steps_heal: u32,
    k: u64,
) -> Option<DtcChange> {
    let cond = (cond && !s.suppressed) || s.forced;
    if !enable && !s.forced {
        return None;
    }
    match s.state {
        DtcState::Inactive | DtcState::PreviouslyActive => {
            if cond {
                s.before = s.state;
                s.t_mature = 0;
                if steps_mature == 0 {
                    activate(s, k);
                    return Some(DtcChange::Active);
                }
                s.state = DtcState::Pending;
                return Some(DtcChange::Pending);
            }
            None
        }
        DtcState::Pending => {
            if cond {
                s.t_mature += 1;
                if s.t_mature >= steps_mature {
                    activate(s, k);
                    return Some(DtcChange::Active);
                }
            } else {
                s.state = s.before;
                s.t_mature = 0;
            }
            None
        }
        DtcState::Active => {
            if cond {
                s.t_heal = 0;
            } else {
                s.t_heal += 1;
                if s.t_heal >= steps_heal {
                    s.state = DtcState::PreviouslyActive;
                    return Some(DtcChange::Healed);
                }
            }
            None
        }
    }
}

/// Next SAE J1939-73 DM1/DM2 occurrence count on fault activation: strictly increments
/// below `126` and saturates at `126` (reserving `127` for "not available" per J1939-73).
#[must_use]
pub const fn next_occurrence_count(oc: u8) -> u8 {
    if oc < 126 { oc + 1 } else { 126 }
}

fn activate(s: &mut DtcStatus, k: u64) {
    s.state = DtcState::Active;
    s.oc = next_occurrence_count(s.oc);
    s.since_tick = k;
    s.t_heal = 0;
}

/// FMIs whose broadcast substitutes the error indicator (fact p.302–303).
#[must_use]
pub fn is_error_fmi(fmi: u8) -> bool {
    matches!(fmi, 2..=6 | 8 | 11 | 12)
}

#[cfg(test)]
mod tests {
    use super::next_occurrence_count;

    #[test]
    fn next_occurrence_count_exhaustive_u8() {
        for oc in 0u8..=255 {
            let next = next_occurrence_count(oc);
            assert!(next <= 126, "oc={oc} produced {next} > 126");
            if oc < 126 {
                assert_eq!(next, oc + 1);
            } else {
                assert_eq!(next, 126);
            }
        }
    }
}
