//! The engine's J1939 node (sensors design, Sections 7.1, 7.5–7.9).
//!
//! Per controller tick the node takes the frames delivered at that tick (in arrival
//! order), answers requests, runs the address-claim rules and the transport sessions, and
//! releases the periodic groups due; every frame it sends carries the tick it is released
//! at and the sequence number of its parameter-group record, the reference of the
//! datalink log.
//!
//! - Address claim at tick 0 before any other frame; broadcasts from
//!   `broadcast_start_ticks` later (J16). A competing claim for the engine's address with
//!   a numerically lower NAME wins: the engine sends Cannot Claim (Address Claimed from
//!   254) and afterwards sends only Cannot Claim in answer to a Request for Address
//!   Claimed; otherwise it repeats its claim in the delivery tick.
//! - Requests answered in the delivery tick (J13): PDU2 answers with their own global
//!   identifier; multi-packet answers by BAM for a global request, RTS/CTS for a
//!   destination-specific one; unsupported destination-specific requests get a NACK, global
//!   ones nothing; DM3 and DM11 are acknowledged when destination-specific.
//! - Periodic group `i` released at `start + φ_i + n P_i + δ_n` with `δ_n` uniform in
//!   `{0, …, J}` from stream `j1939.<pgn>.jitter` at counter `n` (J14).
//! - BAM: TP.CM, then TP.DT every `bam_interval_ticks`; one session per source and
//!   destination at a time; a waiting BAM starts in the tick of the current session's last
//!   packet (J12).
//! - RTS/CTS: RTS, packets on CTS, end on the end-of-message acknowledge; abort `FF` with
//!   reason 3 when T3 (after RTS or packets) or T4 (after a hold CTS) expires (J12).

use std::collections::VecDeque;

use esim_rng::{Philox4x32, stream_id};

use crate::codec::{EncodeState, dtc_bytes, encode_param, lamp_byte, to_j1939_unit};
use crate::id::{
    CanFrame, GLOBAL, NULL_ADDRESS, PGN_ACK, PGN_ADDRESS_CLAIMED, PGN_REQUEST, PGN_TP_CM,
    PGN_TP_DT, Pgn, make_id,
};
use crate::layout::{GroupKind, MessageSet};

/// Maximum queued BAM or RTS/CTS transport sessions waiting for an in-flight transfer.
const MAX_TP_WAIT: usize = 32;

/// PGN of DM2 (previously active DTCs).
pub const PGN_DM2: Pgn = 65227;
/// PGN of DM3 (clear previously active DTCs).
pub const PGN_DM3: Pgn = 65228;
/// PGN of DM11 (clear active DTCs).
pub const PGN_DM11: Pgn = 65235;
/// Largest payload a record holds (bytes): DM1 with 63 codes.
pub const MAX_PAYLOAD: usize = 254;
/// Largest number of DTCs a DM1/DM2 carries.
pub const MAX_DTCS: usize = 63;
/// Largest number of SPN rows of one record (DTC rows plus four lamp rows).
pub const MAX_SPN_ROWS: usize = MAX_DTCS + 4;
/// Priority of the transport frames.
const TP_PRIORITY: u8 = 7;
/// `PgRecord::cause` of a group sent on a change of state (the all-clear DM1, J20).
pub const CAUSE_CHANGE: u8 = 3;

/// Status of a published value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueStatus {
    /// Sent as a value.
    Valid,
    /// Sent as the error indicator.
    Error,
    /// Sent as not available.
    NotAvailable,
}

/// One diagnostic trouble code as sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct DtcEntry {
    /// SPN.
    pub spn: u32,
    /// FMI.
    pub fmi: u8,
    /// Occurrence count.
    pub oc: u8,
}

/// Lamp states (2-bit J1939 codes: `0` off, `1` on, `2` error, `3` not available).
/// [`Lamps::default`] sets `awl = 0`, `rsl = 0`, and `mil = 3`, `protect = 3` (not available).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lamps {
    /// Malfunction indicator lamp (SPN 1213).
    pub mil: u8,
    /// Red stop lamp (SPN 623).
    pub rsl: u8,
    /// Amber warning lamp (SPN 624).
    pub awl: u8,
    /// Protect lamp (SPN 987).
    pub protect: u8,
}

impl Default for Lamps {
    fn default() -> Self {
        Self {
            mil: 3,
            rsl: 0,
            awl: 0,
            protect: 3,
        }
    }
}

/// What the controller publishes, as the node reads it at a tick.
#[derive(Clone, Copy, Debug)]
pub struct Published<'a> {
    /// Values in SI with status, indexed by the quantities the message set was bound to.
    pub values: &'a [(f64, ValueStatus)],
    /// Active codes, in DM1 order.
    pub active: &'a [DtcEntry],
    /// Previously active codes, in DM2 order.
    pub previous: &'a [DtcEntry],
    /// Lamps.
    pub lamps: Lamps,
}

/// A diagnostic service the controller must perform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// DM3: clear previously active codes and their counts.
    ClearPrevious,
    /// DM11: clear active codes.
    ClearActive,
}

/// A frame released at a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxFrame {
    /// The frame.
    pub frame: CanFrame,
    /// Release tick.
    pub tick: u64,
    /// Sequence number of its record.
    pub seq: u64,
}

/// One parameter of a sent group, as logged in `datalink_spn`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpnRecord {
    /// SPN.
    pub spn: u32,
    /// The encoder's input in the J1939 unit (DTC rows: the FMI; lamp rows: the state).
    pub value: f64,
    /// Unit (`dtc` for DTC rows).
    pub unit: &'static str,
    /// Raw value written (DTC rows: the occurrence count).
    pub raw: u64,
    /// 0 valid, 1 clamped, 2 error, 3 not available.
    pub state: u8,
}

impl Default for SpnRecord {
    fn default() -> Self {
        Self {
            spn: 0,
            value: 0.0,
            unit: "",
            raw: 0,
            state: 0,
        }
    }
}

/// One parameter group sent, as logged in `datalink_pg`.
#[derive(Clone, Copy, Debug)]
pub struct PgRecord {
    /// Sequence number (from 1).
    pub seq: u64,
    /// Release tick of its first frame.
    pub tick_release: u64,
    /// PGN.
    pub pgn: Pgn,
    /// Priority of the group (not of its transport frames).
    pub priority: u8,
    /// Source address.
    pub sa: u8,
    /// Destination address (255 global).
    pub da: u8,
    /// 0 single frame, 1 BAM, 2 RTS/CTS.
    pub transport: u8,
    /// Payload length (bytes).
    pub length: u16,
    /// Payload.
    pub payload: [u8; MAX_PAYLOAD],
    /// 0 periodic, 1 request, 2 address claim, 3 change of state (`CAUSE_CHANGE`).
    pub cause: u8,
    /// SPN rows.
    pub spns: [SpnRecord; MAX_SPN_ROWS],
    /// Number of SPN rows.
    pub n_spns: usize,
}

impl PgRecord {
    /// The payload bytes.
    #[must_use]
    pub fn payload(&self) -> &[u8] {
        &self.payload[..usize::from(self.length)]
    }

    /// The SPN rows.
    #[must_use]
    pub fn spn_rows(&self) -> &[SpnRecord] {
        &self.spns[..self.n_spns]
    }
}

/// Node events for the event log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeEvent {
    /// Address Claimed sent from `sa`.
    AddressClaim {
        /// Address.
        sa: u8,
    },
    /// The engine lost its address to a lower NAME and sent Cannot Claim.
    CannotClaim {
        /// The address lost.
        sa: u8,
        /// The competitor's NAME.
        competitor: u64,
    },
    /// A request was received.
    RequestRx {
        /// Requested PGN.
        pgn: Pgn,
        /// Requester.
        from: u8,
        /// Destination of the request.
        da: u8,
    },
    /// A NACK was sent.
    NackTx {
        /// Requested PGN.
        pgn: Pgn,
        /// Requester.
        to: u8,
    },
    /// A transport session was aborted.
    TpAbort {
        /// PGN of the session.
        pgn: Pgn,
        /// Peer.
        peer: u8,
        /// Abort reason.
        reason: u8,
    },
    /// A frame addressed to the engine was ignored (incoming RTS or BAM, or an unknown
    /// TP.CM).
    RxFrameIgnored {
        /// Its identifier.
        id: u32,
    },
    /// A TP.DT packet of a BAM session was not sent (the `TpDrop` fault hook).
    TpDtDropped {
        /// PGN of the session.
        pgn: Pgn,
        /// Record sequence number of the group.
        seq: u64,
        /// Packet number not sent.
        packet: u8,
    },
    /// A DM1 or DM2 list exceeded [`MAX_DTCS`] (`63`, the 256-byte payload cap) and was truncated.
    DmTruncated {
        /// PGN (`PGN_DM1` or `PGN_DM2`).
        pgn: Pgn,
        /// Total DTCs supplied by the controller.
        total: usize,
        /// Number of DTCs encoded into the payload (`MAX_DTCS`).
        sent: usize,
    },
}

/// A datalink fault hook on one group (Section 7.9).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GroupFault {
    /// Stop broadcast while active.
    Stop,
    /// Drop each periodic instance with this probability (stream `j1939.<pgn>.drop`,
    /// counter = instance).
    Drop(f64),
    /// Freeze the payload: every periodic instance repeats the payload (and SPN rows) of
    /// the last instance sent before the fault.
    Freeze,
    /// Corrupt one byte of every periodic instance: payload byte `byte` (0-based) is
    /// XORed with `xor`. The SPN rows keep the encoder's input; the payload column holds
    /// the bytes sent.
    Corrupt {
        /// Byte index (0-based).
        byte: u8,
        /// XOR mask.
        xor: u8,
    },
    /// In every BAM session of the group, the TP.DT packet with this number (from 1) is
    /// not sent.
    TpDrop(u8),
}

#[derive(Clone, Copy, Debug)]
struct Sched {
    group: usize,
    period: u64,
    phase: u64,
    n: u64,
    next: u64,
    jitter: u64,
    jitter_stream: u64,
    drop_stream: u64,
}

#[derive(Clone, Copy, Debug)]
struct Bam {
    seq: u64,
    pgn: Pgn,
    len: usize,
    payload: [u8; MAX_PAYLOAD],
    packets: u8,
    sent: u8,
    next_tick: u64,
    /// Packet not sent (0 none), from the group's `TpDrop` hook.
    drop: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RtsState {
    WaitCts { deadline: u64 },
    WaitEom { deadline: u64 },
}

#[derive(Clone, Copy, Debug)]
struct Rts {
    seq: u64,
    pgn: Pgn,
    dest: u8,
    len: usize,
    payload: [u8; MAX_PAYLOAD],
    packets: u8,
    state: RtsState,
}

/// Node configuration: the message set and the run seed of the jitter and drop streams.
#[derive(Clone, Debug)]
pub struct NodeConfig {
    /// Message set.
    pub set: MessageSet,
    /// Run seed.
    pub seed: u64,
    /// Jitter `J` (ticks) per PGN; groups not listed have none (J14).
    pub jitter_ticks: Vec<(Pgn, u64)>,
}

/// Output buffers of one node tick, reused across ticks.
#[derive(Debug, Default)]
pub struct NodeOutput {
    /// Frames released this tick.
    pub tx: Vec<TxFrame>,
    /// Records started this tick.
    pub records: Vec<PgRecord>,
    /// Records that release no further frames.
    pub closed: Vec<u64>,
    /// Events.
    pub events: Vec<NodeEvent>,
    /// Services for the controller.
    pub services: Vec<Service>,
}

impl NodeOutput {
    /// Buffers with room for a busy tick.
    #[must_use]
    pub fn with_capacity() -> Self {
        Self {
            tx: Vec::with_capacity(256),
            records: Vec::with_capacity(32),
            closed: Vec::with_capacity(32),
            events: Vec::with_capacity(32),
            services: Vec::with_capacity(8),
        }
    }

    /// Empties every buffer, keeping capacity.
    pub fn clear(&mut self) {
        self.tx.clear();
        self.records.clear();
        self.closed.clear();
        self.events.clear();
        self.services.clear();
    }
}

/// The engine's J1939 node.
#[derive(Debug)]
pub struct Node {
    set: MessageSet,
    rng: Philox4x32,
    sa: u8,
    name: u64,
    lost: bool,
    lost_to: Option<u64>,
    claim_now: bool,
    sched: Vec<Sched>,
    /// Active datalink fault hook per group in `set.groups`.
    group_faults: Vec<Option<GroupFault>>,
    /// The last periodic instance of each scheduled group and its length (0 before the
    /// first), what a `Freeze` hook repeats.
    last: Vec<(PgRecord, usize)>,
    /// Bus-off: the node neither transmits nor receives.
    bus_off: bool,
    seq: u64,
    bam: Option<Bam>,
    bam_wait: VecDeque<(usize, u8)>,
    rts: Vec<Rts>,
    /// Queued RTS/CTS sessions waiting for the peer's current session to close: `(group, dest, cause)`.
    rts_wait: VecDeque<(usize, u8, u8)>,
    scratch: PgRecord,
    /// Requests waiting for the service cycle (J13): due tick, PGN, requester, destination.
    pending: Vec<(u64, Pgn, u8, u8)>,
    /// Whether the active fault list was non-empty at the last tick (the change to none
    /// sends the all-clear DM1 where the set asks for it, J20).
    had_active: bool,
}

fn empty_record() -> PgRecord {
    PgRecord {
        seq: 0,
        tick_release: 0,
        pgn: 0,
        priority: 0,
        sa: 0,
        da: 0,
        transport: 0,
        length: 0,
        payload: [0xFF; MAX_PAYLOAD],
        cause: 0,
        spns: [SpnRecord::default(); MAX_SPN_ROWS],
        n_spns: 0,
    }
}

impl Node {
    /// A node from its configuration; the address claim goes out at tick 0.
    #[must_use]
    pub fn new(cfg: &NodeConfig) -> Self {
        let set = cfg.set.clone();
        let start = set.broadcast_start_ticks;
        let rng = Philox4x32::new(cfg.seed);
        let mut sched = Vec::new();
        for (i, g) in set.groups.iter().enumerate() {
            if let Some(period) = g.period_ticks {
                let jitter = cfg
                    .jitter_ticks
                    .iter()
                    .find(|(p, _)| *p == g.pgn)
                    .map_or(0, |x| x.1);
                let mut s = Sched {
                    group: i,
                    period,
                    phase: start + g.phase_ticks,
                    n: 0,
                    next: 0,
                    jitter,
                    jitter_stream: stream_id(&format!("j1939.{}.jitter", g.pgn)),
                    drop_stream: stream_id(&format!("j1939.{}.drop", g.pgn)),
                };
                s.next = s.phase.saturating_add(delta(&rng, &s, 0));
                sched.push(s);
            }
        }
        let n_groups = set.groups.len();
        Self {
            sa: set.source_address,
            name: set.name.to_u64(),
            set,
            rng,
            lost: false,
            lost_to: None,
            claim_now: true,
            last: vec![(empty_record(), 0); sched.len()],
            group_faults: vec![None; n_groups],
            sched,
            bus_off: false,
            seq: 0,
            bam: None,
            bam_wait: VecDeque::with_capacity(8),
            rts: Vec::with_capacity(8),
            rts_wait: VecDeque::with_capacity(8),
            scratch: empty_record(),
            had_active: false,
            pending: Vec::with_capacity(8),
        }
    }

    /// The engine's source address.
    #[must_use]
    pub fn source_address(&self) -> u8 {
        self.sa
    }

    /// Whether the engine lost its address (Cannot Claim).
    #[must_use]
    pub fn cannot_claim(&self) -> bool {
        self.lost
    }

    /// Whether bus-off is active.
    #[must_use]
    pub fn is_bus_off(&self) -> bool {
        self.bus_off
    }

    /// Sets or clears the fault hook of group `pgn`. Periodic hooks (`Stop`, `Drop`,
    /// `Freeze`, `Corrupt`) require a periodic group; `TpDrop` and clearing (`None`) apply
    /// to any group in the message set. Returns `false` otherwise.
    pub fn set_group_fault(&mut self, pgn: Pgn, fault: Option<GroupFault>) -> bool {
        let Some(g) = self.set.groups.iter().position(|g| g.pgn == pgn) else {
            return false;
        };
        let is_periodic = self.set.groups[g].period_ticks.is_some();
        if !is_periodic && !matches!(fault, None | Some(GroupFault::TpDrop(_))) {
            return false;
        }
        self.group_faults[g] = fault;
        true
    }

    /// Sets or clears bus-off (Section 7.9, network hook): while off the node neither
    /// transmits nor receives; periodic schedules run on without releasing, and a
    /// transport session in progress is lost.
    pub fn set_bus_off(&mut self, on: bool) {
        self.bus_off = on;
    }

    /// The payload group `pgn` would carry with `p` (the bytes of a periodic release or a
    /// request answer); `None` for a PGN outside the message set.
    pub fn encode_group(&mut self, pgn: Pgn, p: &Published<'_>) -> Option<&[u8]> {
        let g = self.set.groups.iter().position(|g| g.pgn == pgn)?;
        let len = self.build(g, p, None);
        Some(&self.scratch.payload[..len])
    }

    fn next_seq(&mut self) -> u64 {
        self.seq += 1;
        self.seq
    }

    fn abort_transports(&mut self, out: &mut NodeOutput) {
        if let Some(b) = self.bam.take() {
            out.closed.push(b.seq);
        }
        self.bam_wait.clear();
        for s in self.rts.drain(..) {
            out.closed.push(s.seq);
        }
        self.rts_wait.clear();
    }

    /// One tick: the frames delivered at tick `k` in arrival order, then the claim,
    /// periodic releases and transport sessions due. Outputs go to `out` (cleared first).
    pub fn tick(&mut self, k: u64, rx: &[CanFrame], p: &Published<'_>, out: &mut NodeOutput) {
        out.clear();
        let healed = self.had_active && p.active.is_empty();
        self.had_active = !p.active.is_empty();
        if self.bus_off {
            self.abort_transports(out);
            self.pending.clear();
            for s in &mut self.sched {
                while s.next <= k {
                    s.n += 1;
                    let nominal = s.phase.saturating_add(s.n.saturating_mul(s.period));
                    s.next = nominal
                        .saturating_add(delta(&self.rng, s, s.n))
                        .max(k.saturating_add(1));
                }
            }
            return;
        }
        for f in rx {
            self.on_rx(k, f, p, out);
        }
        if self.claim_now {
            self.claim_now = false;
            self.send_claim(k, out);
        }
        if self.lost {
            self.pending.clear();
            return;
        }
        // Requests whose service cycle point is this tick, in arrival order (J13).
        let mut i = 0;
        while i < self.pending.len() {
            if self.pending[i].0 <= k {
                let (_, req, from, da) = self.pending.remove(i);
                self.answer_request(k, req, from, da, p, out);
            } else {
                i += 1;
            }
        }
        // The change to no active fault: one DM1 without codes where the set asks for it
        // (the alternative of J20); otherwise the engine just falls silent.
        if healed
            && self.set.dm1_only_when_active
            && self.set.dm1_all_clear_on_heal
            && k >= self.set.broadcast_start_ticks
            && let Some(g) = self
                .set
                .groups
                .iter()
                .position(|g| matches!(g.kind, GroupKind::Dm1))
        {
            self.send_group(k, g, GLOBAL, CAUSE_CHANGE, p, out);
        }
        for i in 0..self.sched.len() {
            if self.sched[i].next > k {
                continue;
            }
            let s = self.sched[i];
            let skip = match self.group_faults[s.group] {
                Some(GroupFault::Stop) => true,
                Some(GroupFault::Drop(prob)) => self.rng.uniform(s.drop_stream, s.n) <= prob,
                _ => false,
            };
            {
                let s = &mut self.sched[i];
                s.n += 1;
                let nominal = s.phase.saturating_add(s.n.saturating_mul(s.period));
                s.next = nominal
                    .saturating_add(delta(&self.rng, s, s.n))
                    .max(k.saturating_add(1));
            }
            // A set that sends DM1 only while a fault is active stays silent otherwise (J11).
            let quiet_dm1 = self.set.dm1_only_when_active
                && matches!(self.set.groups[s.group].kind, GroupKind::Dm1)
                && p.active.is_empty();
            if !skip && !quiet_dm1 {
                self.send_group(k, s.group, GLOBAL, 0, p, out);
            }
        }
        self.run_bam(k, p, out);
        self.run_rts_timeouts(k, p, out);
    }

    fn send_claim(&mut self, k: u64, out: &mut NodeOutput) {
        self.claim_now = false;
        let seq = self.next_seq();
        let sa = if self.lost { NULL_ADDRESS } else { self.sa };
        let bytes = self.name.to_le_bytes();
        let frame = CanFrame::from_bytes(make_id(6, PGN_ADDRESS_CLAIMED, GLOBAL, sa), bytes, 8);
        let mut r = empty_record();
        r.seq = seq;
        r.tick_release = k;
        r.pgn = PGN_ADDRESS_CLAIMED;
        r.priority = 6;
        r.sa = sa;
        r.da = GLOBAL;
        r.length = 8;
        r.payload[..8].copy_from_slice(&bytes);
        r.cause = 2;
        out.records.push(r);
        out.tx.push(TxFrame {
            frame,
            tick: k,
            seq,
        });
        out.closed.push(seq);
        if self.lost {
            out.events.push(NodeEvent::CannotClaim {
                sa: self.sa,
                competitor: self.lost_to.unwrap_or(0),
            });
        } else {
            out.events.push(NodeEvent::AddressClaim { sa });
        }
    }

    fn on_rx(&mut self, k: u64, f: &CanFrame, p: &Published<'_>, out: &mut NodeOutput) {
        if !f.extended {
            return;
        }
        let pgn = f.pgn();
        let da = f.da();
        if f.sa() == self.sa && pgn != PGN_ADDRESS_CLAIMED {
            return;
        }
        match pgn {
            PGN_ADDRESS_CLAIMED => {
                if f.sa() != self.sa || self.lost || f.len < 8 {
                    return;
                }
                let mut b = [0u8; 8];
                b.copy_from_slice(&f.data);
                let theirs = u64::from_le_bytes(b);
                if theirs < self.name {
                    self.lost = true;
                    self.lost_to = Some(theirs);
                    self.claim_now = false;
                    self.abort_transports(out);
                    let seq = self.next_seq();
                    let bytes = self.name.to_le_bytes();
                    let frame = CanFrame::from_bytes(
                        make_id(6, PGN_ADDRESS_CLAIMED, GLOBAL, NULL_ADDRESS),
                        bytes,
                        8,
                    );
                    let mut r = empty_record();
                    r.seq = seq;
                    r.tick_release = k;
                    r.pgn = PGN_ADDRESS_CLAIMED;
                    r.priority = 6;
                    r.sa = NULL_ADDRESS;
                    r.da = GLOBAL;
                    r.length = 8;
                    r.payload[..8].copy_from_slice(&bytes);
                    r.cause = 2;
                    out.records.push(r);
                    out.tx.push(TxFrame {
                        frame,
                        tick: k,
                        seq,
                    });
                    out.closed.push(seq);
                    out.events.push(NodeEvent::CannotClaim {
                        sa: self.sa,
                        competitor: theirs,
                    });
                } else {
                    self.send_claim(k, out);
                }
            }
            PGN_REQUEST => {
                if (da != self.sa && da != GLOBAL) || f.len < 3 {
                    return;
                }
                let req = u32::from(f.data[0])
                    | (u32::from(f.data[1]) << 8)
                    | (u32::from(f.data[2]) << 16);
                let from = f.sa();
                out.events.push(NodeEvent::RequestRx { pgn: req, from, da });
                if self.lost {
                    if req == PGN_ADDRESS_CLAIMED {
                        self.send_claim(k, out);
                    }
                    return;
                }
                // Requests other than for the address claim wait for the service cycle
                // where the set has one (J13).
                let cycle = self.set.request_cycle_ticks;
                if cycle > 0 && req != PGN_ADDRESS_CLAIMED {
                    self.pending.push(((k / cycle + 1) * cycle, req, from, da));
                } else {
                    self.answer_request(k, req, from, da, p, out);
                }
            }
            PGN_TP_CM => {
                if da != self.sa || f.len < 8 {
                    return;
                }
                self.on_tp_cm(k, f, p, out);
            }
            PGN_TP_DT if da == self.sa => {
                out.events.push(NodeEvent::RxFrameIgnored { id: f.id });
            }
            _ => {}
        }
    }

    fn answer_request(
        &mut self,
        k: u64,
        req: Pgn,
        from: u8,
        da: u8,
        p: &Published<'_>,
        out: &mut NodeOutput,
    ) {
        let specific = da != GLOBAL;
        if req == PGN_ADDRESS_CLAIMED {
            self.send_claim(k, out);
            return;
        }
        if req == PGN_DM3 || req == PGN_DM11 {
            out.services.push(if req == PGN_DM3 {
                Service::ClearPrevious
            } else {
                Service::ClearActive
            });
            if specific {
                self.send_ack(k, 0, req, from, out);
            }
            return;
        }
        let group = self.set.groups.iter().position(|g| g.pgn == req);
        match group {
            Some(g) => {
                let dest = if specific { from } else { GLOBAL };
                self.send_group(k, g, dest, 1, p, out);
            }
            None => {
                if specific {
                    self.send_ack(k, 1, req, from, out);
                    out.events.push(NodeEvent::NackTx { pgn: req, to: from });
                }
            }
        }
    }

    /// Acknowledgement (PGN 59392, SAE J1939-21 §5.4.4) with control byte `control` (0 ACK,
    /// 1 NACK), group function `FF`, bytes 3–4 `FF`, byte 5 Address Acknowledged (`to`),
    /// bytes 6–8 the PGN, sent to `GLOBAL` (`0xFF`).
    fn send_ack(&mut self, k: u64, control: u8, pgn: Pgn, to: u8, out: &mut NodeOutput) {
        let seq = self.next_seq();
        let data = [
            control,
            0xFF,
            0xFF,
            0xFF,
            to,
            (pgn & 0xFF) as u8,
            ((pgn >> 8) & 0xFF) as u8,
            ((pgn >> 16) & 0xFF) as u8,
        ];
        let frame = CanFrame::from_bytes(make_id(6, PGN_ACK, GLOBAL, self.sa), data, 8);
        let mut r = empty_record();
        r.seq = seq;
        r.tick_release = k;
        r.pgn = PGN_ACK;
        r.priority = 6;
        r.sa = self.sa;
        r.da = GLOBAL;
        r.length = 8;
        r.payload[..8].copy_from_slice(&data);
        r.cause = 1;
        out.records.push(r);
        out.tx.push(TxFrame {
            frame,
            tick: k,
            seq,
        });
        out.closed.push(seq);
    }

    /// Builds the payload and SPN rows of group `g` into the scratch record; returns its
    /// length.
    fn build(&mut self, g: usize, p: &Published<'_>, events: Option<&mut Vec<NodeEvent>>) -> usize {
        let r = &mut self.scratch;
        r.payload = [0xFF; MAX_PAYLOAD];
        r.n_spns = 0;
        let spec = &self.set.groups[g];
        match &spec.kind {
            GroupKind::Params(params) => {
                for ps in params {
                    let (si, status) = p.values[ps.quantity];
                    let x = to_j1939_unit(si, ps.layout.unit);
                    let (raw, state) = encode_param(
                        &ps.layout,
                        x,
                        status != ValueStatus::NotAvailable,
                        status == ValueStatus::Error,
                        &mut r.payload,
                    );
                    r.spns[r.n_spns] = SpnRecord {
                        spn: ps.layout.spn,
                        value: if state == EncodeState::NotAvailable {
                            f64::NAN
                        } else {
                            x
                        },
                        unit: ps.layout.unit.as_str(),
                        raw,
                        state: state as u8,
                    };
                    r.n_spns += 1;
                }
                usize::from(spec.len)
            }
            GroupKind::Dm1 | GroupKind::Dm2 => {
                let raw_list = if matches!(spec.kind, GroupKind::Dm1) {
                    p.active
                } else {
                    p.previous
                };
                if raw_list.len() > MAX_DTCS
                    && let Some(ev) = events
                {
                    ev.push(NodeEvent::DmTruncated {
                        pgn: spec.pgn,
                        total: raw_list.len(),
                        sent: MAX_DTCS,
                    });
                }
                let list = &raw_list[..raw_list.len().min(MAX_DTCS)];
                let mil = p.lamps.mil & 3;
                let rsl = p.lamps.rsl & 3;
                let awl = p.lamps.awl & 3;
                let protect = p.lamps.protect & 3;
                r.payload[0] = lamp_byte(mil, rsl, awl, protect);
                r.payload[1] = 0xFF;
                for (spn, v) in [(1213u32, mil), (623, rsl), (624, awl), (987, protect)] {
                    r.spns[r.n_spns] = SpnRecord {
                        spn,
                        value: f64::from(v),
                        unit: "state",
                        raw: u64::from(v),
                        state: match v {
                            2 => 2,
                            3 => 3,
                            _ => 0,
                        },
                    };
                    r.n_spns += 1;
                }
                if list.is_empty() {
                    r.payload[2..6].copy_from_slice(&[0, 0, 0, 0]);
                    return 8;
                }
                for (i, d) in list.iter().enumerate() {
                    r.payload[2 + 4 * i..6 + 4 * i].copy_from_slice(&dtc_bytes(d.spn, d.fmi, d.oc));
                    r.spns[r.n_spns] = SpnRecord {
                        spn: d.spn,
                        value: f64::from(d.fmi),
                        unit: "dtc",
                        raw: u64::from(d.oc.min(126)),
                        state: 0,
                    };
                    r.n_spns += 1;
                }
                if list.len() == 1 {
                    8
                } else {
                    2 + 4 * list.len()
                }
            }
        }
    }

    /// Sends group `g` to `dest` (global or a requester) with cause `cause`. A BAM or RTS
    /// that finds the session busy waits and is built when it starts (its content and
    /// release are those of its start).
    fn send_group(
        &mut self,
        k: u64,
        g: usize,
        dest: u8,
        cause: u8,
        p: &Published<'_>,
        out: &mut NodeOutput,
    ) {
        let mut len = self.build(g, p, Some(&mut out.events));
        let group_fault = self.group_faults[g];
        // Datalink fault hooks of a periodic release (Section 7.9).
        let si = if cause == 0 {
            self.sched.iter().position(|s| s.group == g)
        } else {
            None
        };
        let periodic_fault = si.and(group_fault);
        if let Some(i) = si {
            let (last, last_len) = &mut self.last[i];
            if matches!(periodic_fault, Some(GroupFault::Freeze)) && *last_len > 0 {
                self.scratch.payload = last.payload;
                self.scratch.spns = last.spns;
                self.scratch.n_spns = last.n_spns;
                len = *last_len;
            } else {
                last.payload = self.scratch.payload;
                last.spns = self.scratch.spns;
                last.n_spns = self.scratch.n_spns;
                *last_len = len;
            }
        }
        if let Some(GroupFault::Corrupt { byte, xor }) = periodic_fault
            && usize::from(byte) < len
        {
            self.scratch.payload[usize::from(byte)] ^= xor;
        }
        let tp_drop = match group_fault {
            Some(GroupFault::TpDrop(n)) => n,
            _ => 0,
        };
        if len > 8 && dest == GLOBAL && self.bam.is_some() {
            let entry = (g, cause);
            if !self.bam_wait.contains(&entry) {
                if self.bam_wait.len() >= MAX_TP_WAIT {
                    self.bam_wait.pop_front();
                }
                self.bam_wait.push_back(entry);
            }
            return;
        }
        if len > 8 && dest != GLOBAL && self.rts.iter().any(|x| x.dest == dest) {
            let entry = (g, dest, cause);
            if !self.rts_wait.contains(&entry) {
                if self.rts_wait.len() >= MAX_TP_WAIT {
                    self.rts_wait.pop_front();
                }
                self.rts_wait.push_back(entry);
            }
            return;
        }
        let seq = self.next_seq();
        let spec = &self.set.groups[g];
        let (pgn, prio) = (spec.pgn, spec.priority);
        let transport = if len <= 8 {
            0
        } else if dest == GLOBAL {
            1
        } else {
            2
        };
        let mut r = self.scratch;
        r.seq = seq;
        r.tick_release = k;
        r.pgn = pgn;
        r.priority = prio;
        r.sa = self.sa;
        r.da = if transport == 2 || (pgn >> 8) & 0xFF < 240 {
            dest
        } else {
            GLOBAL
        };
        r.transport = transport;
        r.length = len as u16;
        r.cause = cause;
        out.records.push(r);
        let packets = len.div_ceil(7) as u8;
        match transport {
            0 => {
                let mut d = [0u8; 8];
                let n = len.min(8);
                d[..n].copy_from_slice(&r.payload[..n]);
                let frame = CanFrame::from_bytes(make_id(prio, pgn, dest, self.sa), d, n as u8);
                out.tx.push(TxFrame {
                    frame,
                    tick: k,
                    seq,
                });
                out.closed.push(seq);
            }
            1 => {
                let b = Bam {
                    seq,
                    pgn,
                    len,
                    payload: r.payload,
                    packets,
                    sent: 0,
                    next_tick: k,
                    drop: tp_drop,
                };
                self.start_bam(k, b, out);
            }
            _ => {
                let s = Rts {
                    seq,
                    pgn,
                    dest,
                    len,
                    payload: r.payload,
                    packets,
                    state: RtsState::WaitCts { deadline: 0 },
                };
                self.start_rts(k, s, out);
            }
        }
    }

    /// A TP.CM frame: control byte and bytes 2–5 in `head`, the PGN in bytes 6–8.
    fn cm_frame(&self, head: [u8; 5], pgn: Pgn, dest: u8) -> CanFrame {
        let data = [
            head[0],
            head[1],
            head[2],
            head[3],
            head[4],
            (pgn & 0xFF) as u8,
            ((pgn >> 8) & 0xFF) as u8,
            ((pgn >> 16) & 0xFF) as u8,
        ];
        CanFrame::from_bytes(make_id(TP_PRIORITY, PGN_TP_CM, dest, self.sa), data, 8)
    }

    fn dt_frame(&self, payload: &[u8], len: usize, n: u8, dest: u8) -> CanFrame {
        let mut d = [0xFFu8; 8];
        d[0] = n;
        let start = (usize::from(n) - 1) * 7;
        let end = (start + 7).min(len);
        d[1..1 + end - start].copy_from_slice(&payload[start..end]);
        CanFrame::from_bytes(make_id(TP_PRIORITY, PGN_TP_DT, dest, self.sa), d, 8)
    }

    fn start_bam(&mut self, k: u64, mut b: Bam, out: &mut NodeOutput) {
        let size = b.len as u16;
        let f = self.cm_frame(
            [0x20, size as u8, (size >> 8) as u8, b.packets, 0xFF],
            b.pgn,
            GLOBAL,
        );
        out.tx.push(TxFrame {
            frame: f,
            tick: k,
            seq: b.seq,
        });
        b.next_tick = k + self.set.bam_interval_ticks;
        self.bam = Some(b);
    }

    fn run_bam(&mut self, k: u64, p: &Published<'_>, out: &mut NodeOutput) {
        let Some(mut b) = self.bam else {
            return;
        };
        if b.next_tick != k {
            return;
        }
        b.sent += 1;
        if b.sent == b.drop {
            out.events.push(NodeEvent::TpDtDropped {
                pgn: b.pgn,
                seq: b.seq,
                packet: b.sent,
            });
        } else {
            let f = self.dt_frame(&b.payload, b.len, b.sent, GLOBAL);
            out.tx.push(TxFrame {
                frame: f,
                tick: k,
                seq: b.seq,
            });
        }
        if b.sent == b.packets {
            out.closed.push(b.seq);
            self.bam = None;
            while self.bam.is_none()
                && let Some((g, cause)) = self.bam_wait.pop_front()
            {
                let quiet_dm1 = cause == 0
                    && self.set.dm1_only_when_active
                    && matches!(self.set.groups[g].kind, GroupKind::Dm1)
                    && p.active.is_empty();
                if !quiet_dm1 {
                    self.send_group(k, g, GLOBAL, cause, p, out);
                }
            }
        } else {
            b.next_tick = k + self.set.bam_interval_ticks;
            self.bam = Some(b);
        }
    }

    fn start_rts(&mut self, k: u64, mut s: Rts, out: &mut NodeOutput) {
        let size = s.len as u16;
        let f = self.cm_frame(
            [0x10, size as u8, (size >> 8) as u8, s.packets, 0xFF],
            s.pgn,
            s.dest,
        );
        out.tx.push(TxFrame {
            frame: f,
            tick: k,
            seq: s.seq,
        });
        s.state = RtsState::WaitCts {
            deadline: k + self.set.tp_timeouts_ticks[2],
        };
        self.rts.push(s);
    }

    fn close_rts(&mut self, i: usize, k: u64, p: &Published<'_>, out: &mut NodeOutput) {
        let s = self.rts.swap_remove(i);
        out.closed.push(s.seq);
        while !self.rts.iter().any(|x| x.dest == s.dest) {
            let Some(j) = self.rts_wait.iter().position(|w| w.1 == s.dest) else {
                break;
            };
            let Some((g, dest, cause)) = self.rts_wait.remove(j) else {
                break;
            };
            self.send_group(k, g, dest, cause, p, out);
        }
    }

    fn on_tp_cm(&mut self, k: u64, f: &CanFrame, p: &Published<'_>, out: &mut NodeOutput) {
        let d = f.data;
        let pgn = u32::from(d[5]) | (u32::from(d[6]) << 8) | (u32::from(d[7]) << 16);
        let peer = f.sa();
        let Some(i) = self.rts.iter().position(|s| s.dest == peer && s.pgn == pgn) else {
            out.events.push(NodeEvent::RxFrameIgnored { id: f.id });
            return;
        };
        match d[0] {
            0x11 => {
                let (count, next) = (d[1], d[2]);
                if count == 0 {
                    self.rts[i].state = RtsState::WaitCts {
                        deadline: k + self.set.tp_timeouts_ticks[3],
                    };
                    return;
                }
                let s = self.rts[i];
                if next == 0 || next > s.packets {
                    // SAE J1939-21 §5.10.3.4: abort reason 7 = bad sequence number.
                    self.abort(i, k, 7, p, out);
                    return;
                }
                let last = (u16::from(next) + u16::from(count) - 1).min(u16::from(s.packets)) as u8;
                for n in next..=last {
                    let fr = self.dt_frame(&s.payload, s.len, n, s.dest);
                    out.tx.push(TxFrame {
                        frame: fr,
                        tick: k,
                        seq: s.seq,
                    });
                }
                let deadline = k + self.set.tp_timeouts_ticks[2];
                self.rts[i].state = if last == s.packets {
                    RtsState::WaitEom { deadline }
                } else {
                    RtsState::WaitCts { deadline }
                };
            }
            0x13 => {
                let s = self.rts[i];
                let msg_size = usize::from(u16::from_le_bytes([d[1], d[2]]));
                let packets = d[3];
                if !matches!(s.state, RtsState::WaitEom { .. })
                    || msg_size != s.len
                    || packets != s.packets
                {
                    out.events.push(NodeEvent::RxFrameIgnored { id: f.id });
                    return;
                }
                self.close_rts(i, k, p, out);
            }
            0xFF => {
                out.events.push(NodeEvent::TpAbort {
                    pgn,
                    peer,
                    reason: d[1],
                });
                self.close_rts(i, k, p, out);
            }
            _ => out.events.push(NodeEvent::RxFrameIgnored { id: f.id }),
        }
    }

    fn abort(&mut self, i: usize, k: u64, reason: u8, p: &Published<'_>, out: &mut NodeOutput) {
        let s = self.rts[i];
        let f = self.cm_frame([0xFF, reason, 0xFF, 0xFF, 0xFF], s.pgn, s.dest);
        out.tx.push(TxFrame {
            frame: f,
            tick: k,
            seq: s.seq,
        });
        out.events.push(NodeEvent::TpAbort {
            pgn: s.pgn,
            peer: s.dest,
            reason,
        });
        self.close_rts(i, k, p, out);
    }

    fn run_rts_timeouts(&mut self, k: u64, p: &Published<'_>, out: &mut NodeOutput) {
        let mut i = 0;
        while i < self.rts.len() {
            let deadline = match self.rts[i].state {
                RtsState::WaitCts { deadline } | RtsState::WaitEom { deadline } => deadline,
            };
            if k >= deadline {
                self.abort(i, k, 3, p, out);
            } else {
                i += 1;
            }
        }
    }
}

/// Jitter of instance `n` (ticks): `floor(w0 (J + 1) / 2^32)`, uniform in `{0, …, J}`.
fn delta(rng: &Philox4x32, s: &Sched, n: u64) -> u64 {
    if s.jitter == 0 {
        return 0;
    }
    let w = u128::from(rng.block(s.jitter_stream, n)[0]);
    let span = u128::from(s.jitter) + 1;
    ((w * span) >> 32) as u64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::id::{CanFrame, GLOBAL, PGN_REQUEST, make_id};
    use crate::layout::MessageSet;

    const QUANTITIES: [&str; 24] = [
        "engine_speed",
        "torque_mode",
        "demand_torque",
        "actual_torque",
        "accelerator",
        "load",
        "friction_torque",
        "desired_speed",
        "coolant_temperature",
        "fuel_temperature",
        "oil_temperature",
        "fuel_delivery_pressure",
        "oil_pressure",
        "boost_pressure",
        "intake_manifold_temperature",
        "barometric_pressure",
        "rail_pressure",
        "fuel_rate",
        "battery_potential",
        "engine_hours",
        "engine_revolutions",
        "low_idle_speed",
        "high_idle_speed",
        "reference_torque",
    ];

    fn deere_set() -> MessageSet {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap();
        let layouts =
            std::fs::read_to_string(root.join("data/datalink/j1939-layouts.toml")).unwrap();
        let spec = std::fs::read_to_string(
            root.join("crates/esim-j1939/tests/fixtures/design-reference-set.toml"),
        )
        .unwrap();
        MessageSet::parse(&layouts, &spec, &QUANTITIES, 1_000_000).unwrap()
    }

    fn req_frame(pgn: Pgn, dest: u8, sa: u8) -> CanFrame {
        let d = [
            (pgn & 0xFF) as u8,
            ((pgn >> 8) & 0xFF) as u8,
            ((pgn >> 16) & 0xFF) as u8,
            0,
            0,
            0,
            0,
            0,
        ];
        CanFrame::from_bytes(make_id(6, PGN_REQUEST, dest, sa), d, 3)
    }

    #[test]
    fn bam_and_rts_wait_queues_deduplicate_and_stay_bounded() {
        let cfg = NodeConfig {
            set: deere_set(),
            seed: 1,
            jitter_ticks: Vec::new(),
        };
        let mut node = Node::new(&cfg);
        let values = vec![(0.0, ValueStatus::Valid); QUANTITIES.len()];
        // Three active DTCs force multi-packet (>8 byte) DM1/DM2 transport (2 + 3*4 = 14 bytes).
        let dtcs = [
            DtcEntry {
                spn: 100,
                fmi: 4,
                oc: 1,
            },
            DtcEntry {
                spn: 110,
                fmi: 3,
                oc: 2,
            },
            DtcEntry {
                spn: 190,
                fmi: 0,
                oc: 1,
            },
        ];
        let pub_data = Published {
            values: &values,
            active: &dtcs,
            previous: &dtcs,
            lamps: Lamps::default(),
        };
        let mut out = NodeOutput::default();
        // Tick 0: address claim; tick 300: past broadcast start.
        node.tick(0, &[], &pub_data, &mut out);

        // Flood 50 global DM2 requests while a BAM is active: must coalesce to 1 entry.
        let req_dm2_global = req_frame(PGN_DM2, GLOBAL, 0xF9);
        for k in 300..350 {
            node.tick(k, &[req_dm2_global], &pub_data, &mut out);
        }
        assert!(node.bam.is_some(), "expected an active BAM transfer");
        let dm2_queued = node
            .bam_wait
            .iter()
            .filter(|&&(g, _)| node.set.groups[g].pgn == PGN_DM2)
            .count();
        assert_eq!(
            dm2_queued, 1,
            "50 duplicate global DM2 requests must coalesce to 1 queued entry, got {dm2_queued}"
        );
        assert!(
            node.bam_wait.len() <= 3,
            "bam_wait must stay small under duplicate flood, got {}",
            node.bam_wait.len()
        );

        // Flood 50 destination-specific DM2 requests to SA 0 from tester 0xF9 while RTS is active.
        let req_dm2_dest = req_frame(PGN_DM2, 0x00, 0xF9);
        for k in 350..400 {
            node.tick(k, &[req_dm2_dest], &pub_data, &mut out);
        }
        assert!(!node.rts.is_empty(), "expected an active RTS session");
        assert!(
            node.rts_wait.len() <= 1,
            "duplicate RTS requests must coalesce, got rts_wait len {}",
            node.rts_wait.len()
        );

        // Distinct peers requesting RTS while busy are capped at MAX_TP_WAIT.
        for peer in 0x80u8..0xC0u8 {
            node.rts.push(Rts {
                seq: 1,
                pgn: PGN_DM2,
                dest: peer,
                len: 14,
                payload: [0xFF; MAX_PAYLOAD],
                packets: 2,
                state: RtsState::WaitCts { deadline: 10_000 },
            });
            let req = req_frame(PGN_DM2, 0x00, peer);
            node.tick(400 + u64::from(peer), &[req], &pub_data, &mut out);
        }
        assert!(
            node.rts_wait.len() <= MAX_TP_WAIT,
            "rts_wait must be capped at {MAX_TP_WAIT}, got {}",
            node.rts_wait.len()
        );
    }

    #[test]
    fn dm1_truncation_past_max_dtcs_emits_event() {
        let cfg = NodeConfig {
            set: deere_set(),
            seed: 1,
            jitter_ticks: Vec::new(),
        };
        let mut node = Node::new(&cfg);
        let values = vec![(0.0, ValueStatus::Valid); QUANTITIES.len()];
        let dtcs: Vec<DtcEntry> = (0..70u32)
            .map(|i| DtcEntry {
                spn: 100 + i,
                fmi: 4,
                oc: 1,
            })
            .collect();
        let pub_data = Published {
            values: &values,
            active: &dtcs,
            previous: &[],
            lamps: Lamps::default(),
        };
        let mut out = NodeOutput::default();
        node.tick(0, &[], &pub_data, &mut out);
        node.tick(300, &[], &pub_data, &mut out);
        assert!(
            out.events.contains(&NodeEvent::DmTruncated {
                pgn: 65226,
                total: 70,
                sent: MAX_DTCS,
            }),
            "expected DmTruncated event when active DTCs exceed {MAX_DTCS}, got {:?}",
            out.events
        );
    }
}
