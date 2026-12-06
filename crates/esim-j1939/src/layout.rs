//! Protocol layouts and an engine's message set, read from TOML.
//!
//! `data/datalink/j1939-layouts.toml` holds the layout of each parameter group the
//! simulator can send (length; per SPN start byte, start bit, size, resolution, offset,
//! unit, with its source and page), shared by all engines. An engine's message set
//! (`data/engines/<engine>/model/<variant>.j1939.toml`) picks groups, gives each its
//! priority, period and phase, and binds every sent SPN to a quantity the controller
//! publishes. Every byte or bit a group does not bind is all ones (J10).

use std::collections::BTreeMap;
use std::fmt;

use serde::Deserialize;

use crate::id::{Name, Pgn};
use crate::node::{MAX_PAYLOAD, MAX_SPN_ROWS};

/// Errors reading layouts or a message set.
#[derive(Debug, Clone, PartialEq)]
pub enum LayoutError {
    /// TOML syntax or schema error.
    Toml(String),
    /// A unit the codec does not know.
    UnknownUnit(String),
    /// A group of the message set has no layout.
    UnknownGroup(Pgn),
    /// An SPN of the message set is not in its group's layout.
    UnknownSpn {
        /// Group.
        pgn: Pgn,
        /// Parameter.
        spn: u32,
    },
    /// A parameter does not fit its group, or a field size is not supported.
    BadField {
        /// Group.
        pgn: Pgn,
        /// Parameter.
        spn: u32,
    },
    /// A message-set parameter names a quantity the controller does not publish.
    UnknownQuantity(String),
    /// A period or phase that is not a whole number of ticks, or a kind that is unknown.
    BadGroup(String),
}

impl fmt::Display for LayoutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Toml(e) => write!(f, "TOML: {e}"),
            Self::UnknownUnit(u) => write!(f, "unknown unit {u:?}"),
            Self::UnknownGroup(p) => write!(f, "no layout for PGN {p}"),
            Self::UnknownSpn { pgn, spn } => {
                write!(f, "SPN {spn} is not in the layout of PGN {pgn}")
            }
            Self::BadField { pgn, spn } => write!(f, "SPN {spn} does not fit PGN {pgn}"),
            Self::UnknownQuantity(q) => write!(f, "the controller publishes no quantity {q:?}"),
            Self::BadGroup(g) => write!(f, "invalid group: {g}"),
        }
    }
}

impl std::error::Error for LayoutError {}

/// The J1939 unit of a parameter, which fixes the conversion from SI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// rpm, from rad/s.
    Rpm,
    /// °C, from K.
    DegC,
    /// kPa, from Pa.
    KPa,
    /// MPa, from Pa.
    MPa,
    /// %, from a ratio.
    Percent,
    /// L/h, from m^3/s.
    LitrePerHour,
    /// L, from m^3.
    Litre,
    /// V.
    Volt,
    /// h, from s.
    Hour,
    /// Revolutions.
    Rev,
    /// N m.
    NewtonMetre,
    /// A state code, sent as is.
    State,
}

impl Unit {
    fn parse(s: &str) -> Result<Self, LayoutError> {
        Ok(match s {
            "rpm" => Self::Rpm,
            "degC" => Self::DegC,
            "kPa" => Self::KPa,
            "MPa" => Self::MPa,
            "percent" => Self::Percent,
            "L/h" => Self::LitrePerHour,
            "L" => Self::Litre,
            "V" => Self::Volt,
            "h" => Self::Hour,
            "rev" => Self::Rev,
            "N m" => Self::NewtonMetre,
            "state" => Self::State,
            _ => return Err(LayoutError::UnknownUnit(s.to_string())),
        })
    }

    /// The unit's name as written in the layouts file and the datalink log.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Rpm => "rpm",
            Self::DegC => "degC",
            Self::KPa => "kPa",
            Self::MPa => "MPa",
            Self::Percent => "percent",
            Self::LitrePerHour => "L/h",
            Self::Litre => "L",
            Self::Volt => "V",
            Self::Hour => "h",
            Self::Rev => "rev",
            Self::NewtonMetre => "N m",
            Self::State => "state",
        }
    }
}

/// The layout of one parameter in its group.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParamLayout {
    /// SPN.
    pub spn: u32,
    /// Start byte, 1-based.
    pub byte: u16,
    /// Start bit in the start byte, 1-based (1 = least significant).
    pub bit: u8,
    /// Size in bits (2, 4, 8, 16, 24 or 32).
    pub bits: u8,
    /// Resolution per bit (J1939 unit).
    pub resolution: f64,
    /// Offset (J1939 unit).
    pub offset: f64,
    /// J1939 unit.
    pub unit: Unit,
}

/// One bound parameter of a message-set group.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParamSpec {
    /// Its layout.
    pub layout: ParamLayout,
    /// Index of the published quantity it carries.
    pub quantity: usize,
}

/// What a group carries.
#[derive(Clone, Debug, PartialEq)]
pub enum GroupKind {
    /// Bound parameters; unbound bits all ones.
    Params(Vec<ParamSpec>),
    /// DM1, active codes.
    Dm1,
    /// DM2, previously active codes.
    Dm2,
}

/// One group of the message set.
#[derive(Clone, Debug, PartialEq)]
pub struct GroupSpec {
    /// Acronym (EEC1, ET1, …).
    pub acronym: String,
    /// PGN.
    pub pgn: Pgn,
    /// Priority.
    pub priority: u8,
    /// Period (ticks), `None` for on request only.
    pub period_ticks: Option<u64>,
    /// Phase after the start of broadcasts (ticks).
    pub phase_ticks: u64,
    /// Length (bytes) for parameter groups.
    pub len: u16,
    /// Content.
    pub kind: GroupKind,
}

/// The node settings and groups of an engine.
#[derive(Clone, Debug, PartialEq)]
pub struct MessageSet {
    /// Source address (J2).
    pub source_address: u8,
    /// NAME (J3).
    pub name: Name,
    /// Ticks from the address claim to the first periodic broadcast (J16).
    pub broadcast_start_ticks: u64,
    /// Ticks between BAM packets (J12).
    pub bam_interval_ticks: u64,
    /// RTS/CTS timeouts T1, T2, T3, T4 and Tr (ticks) (J12).
    pub tp_timeouts_ticks: [u64; 5],
    /// Whether the periodic DM1 is sent only while a fault is active (J11); a request
    /// for DM1 is answered either way.
    pub dm1_only_when_active: bool,
    /// With `dm1_only_when_active`: whether one DM1 without codes is sent at once when the
    /// active list becomes empty (the alternative of J20); off, the engine falls silent at
    /// the heal (the nominal of J20). A scenario option, not part of the set file.
    pub dm1_all_clear_on_heal: bool,
    /// Service cycle of request answers (ticks): a request is answered at the next
    /// multiple of the cycle after its delivery; 0 answers in the delivery tick (J13).
    pub request_cycle_ticks: u64,
    /// Groups, in file order.
    pub groups: Vec<GroupSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LayoutsFile {
    group: Vec<LayoutGroup>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LayoutGroup {
    pgn: u32,
    acronym: String,
    #[allow(dead_code)]
    name: String,
    length: u16,
    #[allow(dead_code)]
    source: String,
    #[allow(dead_code)]
    page: u32,
    #[serde(default)]
    param: Vec<LayoutParam>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LayoutParam {
    spn: u32,
    #[allow(dead_code)]
    name: String,
    byte: u16,
    #[serde(default = "one")]
    bit: u8,
    bits: u8,
    resolution: f64,
    offset: f64,
    unit: String,
    #[allow(dead_code)]
    source: String,
    #[allow(dead_code)]
    page: u32,
}

fn one() -> u8 {
    1
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetFile {
    node: SetNode,
    group: Vec<SetGroup>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetNode {
    source_address: u8,
    name: SetName,
    broadcast_start_ms: u64,
    bam_packet_interval_ms: u64,
    tp_timeouts_ms: [u64; 5],
    #[serde(default)]
    dm1_only_when_active: bool,
    #[serde(default)]
    request_cycle_ms: u64,
    #[allow(dead_code)]
    assumptions: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetName {
    identity: u32,
    manufacturer: u16,
    ecu_instance: u8,
    function_instance: u8,
    function: u8,
    vehicle_system: u8,
    vehicle_system_instance: u8,
    industry_group: u8,
    arbitrary_address_capable: bool,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetGroup {
    acronym: String,
    pgn: u32,
    priority: u8,
    period_ms: Option<u64>,
    #[serde(default)]
    phase_ms: u64,
    kind: String,
    #[allow(dead_code)]
    basis: String,
    #[allow(dead_code)]
    assumptions: Vec<String>,
    #[serde(default)]
    param: Vec<SetParam>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetParam {
    spn: u32,
    value: String,
}

fn ms_to_ticks(ms: u64, tick_ns: u64, what: &str) -> Result<u64, LayoutError> {
    if tick_ns == 0 {
        return Err(LayoutError::BadGroup("tick_ns must be > 0".to_string()));
    }
    let ns = ms
        .checked_mul(1_000_000)
        .ok_or_else(|| LayoutError::BadGroup(format!("{what}: {ms} ms overflows nanoseconds")))?;
    if !ns.is_multiple_of(tick_ns) {
        return Err(LayoutError::BadGroup(format!(
            "{what}: {ms} ms is not a whole number of ticks"
        )));
    }
    Ok(ns / tick_ns)
}

impl MessageSet {
    /// Reads the shared layouts and an engine's message set, binding every parameter to
    /// the index of its quantity in `quantities` (the controller's published names), at a
    /// controller tick of `tick_ns` (ns).
    ///
    /// # Errors
    ///
    /// [`LayoutError`] for malformed files, unknown groups, SPNs, units or quantities, or
    /// fields that do not fit their group.
    pub fn parse(
        layouts_toml: &str,
        set_toml: &str,
        quantities: &[&str],
        tick_ns: u64,
    ) -> Result<Self, LayoutError> {
        if tick_ns == 0 {
            return Err(LayoutError::BadGroup("tick_ns must be > 0".to_string()));
        }
        let lf: LayoutsFile =
            toml::from_str(layouts_toml).map_err(|e| LayoutError::Toml(e.to_string()))?;
        let sf: SetFile = toml::from_str(set_toml).map_err(|e| LayoutError::Toml(e.to_string()))?;
        let mut layouts: BTreeMap<u32, &LayoutGroup> = BTreeMap::new();
        for g in &lf.group {
            layouts.insert(g.pgn, g);
        }
        let mut groups = Vec::with_capacity(sf.group.len());
        for g in &sf.group {
            let period_ticks = g
                .period_ms
                .map(|p| ms_to_ticks(p, tick_ns, &g.acronym))
                .transpose()?;
            if period_ticks == Some(0) {
                return Err(LayoutError::BadGroup(format!(
                    "{}: period_ms must be > 0",
                    g.acronym
                )));
            }
            let phase_ticks = ms_to_ticks(g.phase_ms, tick_ns, &g.acronym)?;
            let (kind, len) = match g.kind.as_str() {
                "dm1" => (GroupKind::Dm1, 8),
                "dm2" => (GroupKind::Dm2, 8),
                "params" => {
                    let lg = layouts
                        .get(&g.pgn)
                        .ok_or(LayoutError::UnknownGroup(g.pgn))?;
                    if lg.acronym != g.acronym {
                        return Err(LayoutError::BadGroup(format!(
                            "PGN {} is {} in the layouts, {} in the message set",
                            g.pgn, lg.acronym, g.acronym
                        )));
                    }
                    if usize::from(lg.length) > MAX_PAYLOAD {
                        return Err(LayoutError::BadGroup(format!(
                            "{}: length {} exceeds maximum payload {MAX_PAYLOAD}",
                            g.acronym, lg.length
                        )));
                    }
                    if g.param.len() > MAX_SPN_ROWS {
                        return Err(LayoutError::BadGroup(format!(
                            "{}: {} parameters exceeds maximum {MAX_SPN_ROWS}",
                            g.acronym,
                            g.param.len()
                        )));
                    }
                    let mut params = Vec::with_capacity(g.param.len());
                    for sp in &g.param {
                        let lp = lg.param.iter().find(|p| p.spn == sp.spn).ok_or(
                            LayoutError::UnknownSpn {
                                pgn: g.pgn,
                                spn: sp.spn,
                            },
                        )?;
                        let layout = ParamLayout {
                            spn: lp.spn,
                            byte: lp.byte,
                            bit: lp.bit,
                            bits: lp.bits,
                            resolution: lp.resolution,
                            offset: lp.offset,
                            unit: Unit::parse(&lp.unit)?,
                        };
                        let sizes_ok = matches!(layout.bits, 2 | 4 | 8 | 16 | 24 | 32)
                            && (layout.bits < 8 || layout.bit == 1)
                            && layout.byte >= 1
                            && layout.bit >= 1
                            && layout.bit <= 8;
                        if !sizes_ok
                            || !layout.resolution.is_finite()
                            || layout.resolution <= 0.0
                            || !layout.offset.is_finite()
                        {
                            return Err(LayoutError::BadField {
                                pgn: g.pgn,
                                spn: sp.spn,
                            });
                        }
                        let end_bit = (usize::from(layout.byte) - 1) * 8 + usize::from(layout.bit)
                            - 1
                            + usize::from(layout.bits);
                        if end_bit > usize::from(lg.length) * 8 {
                            return Err(LayoutError::BadField {
                                pgn: g.pgn,
                                spn: sp.spn,
                            });
                        }
                        let quantity = quantities
                            .iter()
                            .position(|q| *q == sp.value)
                            .ok_or_else(|| LayoutError::UnknownQuantity(sp.value.clone()))?;
                        params.push(ParamSpec { layout, quantity });
                    }
                    (GroupKind::Params(params), lg.length)
                }
                k => {
                    return Err(LayoutError::BadGroup(format!(
                        "{}: unknown kind {k:?}",
                        g.acronym
                    )));
                }
            };
            groups.push(GroupSpec {
                acronym: g.acronym.clone(),
                pgn: g.pgn,
                priority: g.priority,
                period_ticks,
                phase_ticks,
                len,
                kind,
            });
        }
        let bam_interval_ticks =
            ms_to_ticks(sf.node.bam_packet_interval_ms, tick_ns, "BAM interval")?;
        if bam_interval_ticks == 0 {
            return Err(LayoutError::BadGroup(
                "BAM interval must be > 0".to_string(),
            ));
        }
        let n = &sf.node.name;
        let t = sf.node.tp_timeouts_ms;
        Ok(Self {
            source_address: sf.node.source_address,
            name: Name {
                identity: n.identity,
                manufacturer: n.manufacturer,
                ecu_instance: n.ecu_instance,
                function_instance: n.function_instance,
                function: n.function,
                vehicle_system: n.vehicle_system,
                vehicle_system_instance: n.vehicle_system_instance,
                industry_group: n.industry_group,
                arbitrary_address_capable: n.arbitrary_address_capable,
            },
            broadcast_start_ticks: ms_to_ticks(
                sf.node.broadcast_start_ms,
                tick_ns,
                "broadcast start",
            )?,
            bam_interval_ticks,
            tp_timeouts_ticks: [
                ms_to_ticks(t[0], tick_ns, "T1")?,
                ms_to_ticks(t[1], tick_ns, "T2")?,
                ms_to_ticks(t[2], tick_ns, "T3")?,
                ms_to_ticks(t[3], tick_ns, "T4")?,
                ms_to_ticks(t[4], tick_ns, "Tr")?,
            ],
            dm1_only_when_active: sf.node.dm1_only_when_active,
            dm1_all_clear_on_heal: false,
            request_cycle_ticks: ms_to_ticks(sf.node.request_cycle_ms, tick_ns, "request cycle")?,
            groups,
        })
    }

    /// The group of `pgn`.
    #[must_use]
    pub fn group(&self, pgn: Pgn) -> Option<&GroupSpec> {
        self.groups.iter().find(|g| g.pgn == pgn)
    }
}
