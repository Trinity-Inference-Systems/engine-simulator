//! The engine's J1587 node (sensors design, Section 8.1): MID 128, the broadcast PIDs at
//! their printed update rates packed into messages of at most 21 characters, PID 194
//! sent periodically while codes are active and once more when a code becomes inactive,
//! the data request (PID 0), the component-specific request (PID 128), and the
//! diagnostic request PID 195 answered by PID 196; long parameters go out as PID 192
//! sections [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527]
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.530]
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548]
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549].
//!
//! The node knows nothing of sensors: the controller's published SI values and its code
//! table reach it as a [`Published`] view each tick. The periodic path does not allocate
//! after construction.

use serde::Deserialize;

use crate::codec::{MAX_MESSAGE, Message, Unit, encode_value, to_unit};
use crate::diag::{
    Code, Ident, PID_CODES, PID_REQUEST, PID_RESPONSE, RequestKind, parse_request, sectioned,
};

/// A message-set error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SetError {
    /// The TOML does not parse.
    Toml(String),
    /// A PID entry is inconsistent (length, period, quantity).
    BadPid(String),
}

impl std::fmt::Display for SetError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SetError::Toml(s) => write!(f, "J1587 message set: {s}"),
            SetError::BadPid(s) => write!(f, "J1587 message set: {s}"),
        }
    }
}

impl std::error::Error for SetError {}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SetFile {
    node: NodeFile,
    pid: Vec<PidFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct NodeFile {
    mid: u8,
    broadcast_priority: u8,
    diagnostic_priority: u8,
    response_priority: u8,
    diagnostic_period_ms: u64,
    #[serde(default)]
    assumptions: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PidFile {
    pid: u16,
    name: String,
    value: String,
    /// 0 for on request only.
    period_ms: u64,
    #[serde(default)]
    phase_ms: u64,
    bytes: usize,
    signed: bool,
    resolution: f64,
    unit: Unit,
    #[allow(dead_code)]
    basis: String,
    #[serde(default)]
    #[allow(dead_code)]
    assumptions: Vec<String>,
}

/// One parameter the node sends.
#[derive(Clone, Debug, PartialEq)]
pub struct PidSpec {
    /// PID (page 2 as 256–511).
    pub pid: u16,
    /// Name as printed.
    pub name: String,
    /// Index of the published quantity.
    pub value: usize,
    /// Period (ticks), 0 for on request only.
    pub period_ticks: u64,
    /// Phase (ticks).
    pub phase_ticks: u64,
    /// Data characters (the count of a variable-length PID excluded).
    pub bytes: usize,
    /// Two's complement.
    pub signed: bool,
    /// Resolution per bit in `unit`.
    pub resolution: f64,
    /// Unit.
    pub unit: Unit,
}

/// The node's message set.
#[derive(Clone, Debug, PartialEq)]
pub struct MessageSet {
    /// MID.
    pub mid: u8,
    /// Priority of the broadcasts (1–8).
    pub broadcast_priority: u8,
    /// Priority of PID 194 (1–8).
    pub diagnostic_priority: u8,
    /// Priority of request answers (1–8).
    pub response_priority: u8,
    /// Period of PID 194 while codes are active (ticks).
    pub diagnostic_period_ticks: u64,
    /// The parameters, in PID order.
    pub pids: Vec<PidSpec>,
}

impl MessageSet {
    /// Reads a message set (`<variant>.j1587.toml`), binding each PID to the index of its
    /// quantity in `quantities`, at a controller tick of `tick_ms` (ms).
    ///
    /// # Errors
    ///
    /// [`SetError`] for malformed files, unknown quantities, periods that are not whole
    /// ticks, or data lengths that do not fit the PID's class.
    pub fn parse(text: &str, quantities: &[&str], tick_ms: u64) -> Result<Self, SetError> {
        if tick_ms == 0 {
            return Err(SetError::BadPid("tick_ms must be > 0".into()));
        }
        let f: SetFile = toml::from_str(text).map_err(|e| SetError::Toml(e.to_string()))?;
        if f.node.mid < 128 {
            return Err(SetError::BadPid(format!("MID {} is below 128", f.node.mid)));
        }
        for (label, prio) in [
            ("broadcast_priority", f.node.broadcast_priority),
            ("diagnostic_priority", f.node.diagnostic_priority),
            ("response_priority", f.node.response_priority),
        ] {
            if !(1..=8).contains(&prio) {
                return Err(SetError::BadPid(format!("{label} {prio} is outside 1..=8")));
            }
        }
        let ticks = |ms: u64, what: &str| {
            if ms.is_multiple_of(tick_ms) {
                Ok(ms / tick_ms)
            } else {
                Err(SetError::BadPid(format!(
                    "{what}: {ms} ms is not a whole tick"
                )))
            }
        };
        let mut pids = Vec::with_capacity(f.pid.len());
        for p in &f.pid {
            if p.pid > 511 || p.pid % 256 == 255 {
                return Err(SetError::BadPid(format!(
                    "PID {} is outside 0..=511 or uses page-shift escape",
                    p.pid
                )));
            }
            if !p.resolution.is_finite() || p.resolution <= 0.0 {
                return Err(SetError::BadPid(format!(
                    "PID {}: resolution {} must be finite and > 0",
                    p.pid, p.resolution
                )));
            }
            let value = quantities
                .iter()
                .position(|q| *q == p.value)
                .ok_or_else(|| {
                    SetError::BadPid(format!("PID {}: no quantity {}", p.pid, p.value))
                })?;
            let page1 = p.pid % 256;
            let ok = match page1 {
                0..=127 => p.bytes == 1,
                128..=191 => p.bytes == 2,
                192..=253 => (1..=8).contains(&p.bytes),
                _ => false,
            };
            if !ok {
                return Err(SetError::BadPid(format!(
                    "PID {}: {} bytes",
                    p.pid, p.bytes
                )));
            }
            pids.push(PidSpec {
                pid: p.pid,
                name: p.name.clone(),
                value,
                period_ticks: ticks(p.period_ms, &p.name)?,
                phase_ticks: ticks(p.phase_ms, &p.name)?,
                bytes: p.bytes,
                signed: p.signed,
                resolution: p.resolution,
                unit: p.unit,
            });
        }
        pids.sort_by_key(|p| p.pid);
        let _ = &f.node.assumptions;
        Ok(Self {
            mid: f.node.mid,
            broadcast_priority: f.node.broadcast_priority,
            diagnostic_priority: f.node.diagnostic_priority,
            response_priority: f.node.response_priority,
            diagnostic_period_ticks: ticks(f.node.diagnostic_period_ms, "diagnostic period")?,
            pids,
        })
    }
}

/// One code of the controller's table as the node reads it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CodeState {
    /// PID or SID.
    pub ident: Ident,
    /// FMI.
    pub fmi: u8,
    /// Active now.
    pub active: bool,
    /// Logged (active now or before, count not cleared).
    pub logged: bool,
    /// Occurrence count.
    pub count: u8,
    /// Engine hours when first logged (h).
    pub first_h: f64,
    /// Engine hours when it last became active (h).
    pub last_h: f64,
    /// Seconds active in total (s).
    pub seconds_active: f64,
}

/// What the controller publishes at a tick.
#[derive(Clone, Copy, Debug)]
pub struct Published<'a> {
    /// Values in SI, indexed by the bound quantities; NaN for "not configured" (the PID is
    /// not sent).
    pub values: &'a [f64],
    /// The code table.
    pub codes: &'a [CodeState],
}

/// A service the controller must perform after a PID 195 request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// Clear the count of one code.
    ClearCount(Ident, u8),
    /// Clear every count.
    ClearAll,
}

/// A message released at a tick, before bus timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxMessage {
    /// The message.
    pub message: Message,
    /// Priority (1–8).
    pub priority: u8,
}

/// Output buffers of one tick, reused across ticks.
#[derive(Debug, Default)]
pub struct Output {
    /// Messages released this tick.
    pub tx: Vec<TxMessage>,
    /// Services for the controller.
    pub services: Vec<Service>,
}

impl Output {
    /// Buffers with room for a busy tick.
    #[must_use]
    pub fn with_capacity() -> Self {
        Self {
            tx: Vec::with_capacity(64),
            services: Vec::with_capacity(8),
        }
    }

    /// Empties the buffers, keeping their capacity.
    pub fn clear(&mut self) {
        self.tx.clear();
        self.services.clear();
    }
}

/// Largest code table the node handles.
pub const MAX_CODES: usize = 64;
/// Maximum PID 194 payload bytes that fit PID 192 sectioning (79 three-byte codes = 237 <= 239).
const MAX_PID194_BYTES: usize = 79 * 3;

/// A fault hook on one periodic J1587 PID (zero-allocation at runtime).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PidFault {
    /// Stop transmitting this PID while active.
    Stop,
    /// Drop each periodic instance with this probability (deterministic on seed + PID stream).
    Drop(f64),
    /// Freeze the encoded bytes to the last instance sent before the fault.
    Freeze,
    /// XOR byte `byte` (0-based within the PID's data bytes) with `xor`.
    Corrupt {
        /// Byte index (0-based).
        byte: u8,
        /// XOR mask.
        xor: u8,
    },
    /// Transmit the message carrying this PID with an inverted checksum.
    BadChecksum,
}

#[derive(Clone, Copy, Debug)]
struct PidRt {
    fault: Option<PidFault>,
    count: u64,
    stream: u64,
    last: [u8; MAX_MESSAGE],
    has_last: bool,
}

/// The node.
#[derive(Debug)]
pub struct Node {
    set: MessageSet,
    descriptions: Vec<(Ident, u8, String)>,
    was_active: Vec<(Ident, u8)>,
    code_buf: Vec<u8>,
    sections: Vec<Message>,
    pid_rt: Vec<PidRt>,
    diag_fault: Option<PidFault>,
    diag_count: u64,
    diag_stream: u64,
    diag_last: Vec<u8>,
    diag_has_last: bool,
    bus_off: bool,
    rng: esim_rng::Philox4x32,
}

impl Node {
    /// A node of `set`.
    #[must_use]
    pub fn new(set: MessageSet) -> Self {
        let pid_rt = set
            .pids
            .iter()
            .map(|p| PidRt {
                fault: None,
                count: 0,
                stream: esim_rng::stream_id(&format!("j1587.pid{}.drop", p.pid)),
                last: [0; MAX_MESSAGE],
                has_last: false,
            })
            .collect();
        Self {
            set,
            descriptions: Vec::new(),
            was_active: Vec::with_capacity(MAX_CODES),
            code_buf: Vec::with_capacity(MAX_PID194_BYTES),
            sections: Vec::with_capacity(32),
            pid_rt,
            diag_fault: None,
            diag_count: 0,
            diag_stream: esim_rng::stream_id("j1587.pid194.drop"),
            diag_last: Vec::with_capacity(MAX_PID194_BYTES),
            diag_has_last: false,
            bus_off: false,
            rng: esim_rng::Philox4x32::new(0),
        }
    }

    /// Sets the seed used for deterministic probabilistic drop faults.
    #[must_use]
    pub fn with_seed(mut self, seed: u64) -> Self {
        self.rng = esim_rng::Philox4x32::new(seed);
        self
    }

    /// Sets or clears a fault on `pid` (either a configured broadcast PID or PID 194);
    /// returns `false` if `pid` is neither PID 194 nor in the message set.
    pub fn set_pid_fault(&mut self, pid: u16, fault: Option<PidFault>) -> bool {
        if pid == PID_CODES {
            self.diag_fault = fault;
            return true;
        }
        if let Some(i) = self.set.pids.iter().position(|p| p.pid == pid) {
            self.pid_rt[i].fault = fault;
            return true;
        }
        false
    }

    /// Silences the node on the J1708 bus (neither transmits nor answers requests).
    pub fn set_bus_off(&mut self, on: bool) {
        self.bus_off = on;
    }

    /// Whether bus-off is active.
    #[must_use]
    pub fn is_bus_off(&self) -> bool {
        self.bus_off
    }

    /// Sets the ASCII descriptions PID 196 answers with, per code (PID or SID, FMI).
    pub fn set_descriptions(&mut self, d: Vec<(Ident, u8, String)>) {
        self.descriptions = d;
    }

    /// The message set.
    #[must_use]
    pub fn set(&self) -> &MessageSet {
        &self.set
    }

    /// One controller tick `k`: answers the requests in `rx` (messages from other
    /// devices), releases the broadcasts due and the diagnostic codes into `out`
    /// (cleared first).
    pub fn tick(&mut self, k: u64, rx: &[Message], p: &Published<'_>, out: &mut Output) {
        out.clear();
        if self.bus_off {
            self.was_active.clear();
            for c in p.codes.iter().filter(|c| c.active) {
                self.was_active.push((c.ident, c.fmi));
            }
            return;
        }
        for m in rx {
            if m.mid() == self.set.mid {
                continue;
            }
            for param in m.params().flatten() {
                match param.pid {
                    0 => {
                        if let Some(&pid) = param.data.first() {
                            self.respond(u16::from(pid), p, out);
                        }
                    }
                    256 => {
                        if let Some(&pid) = param.data.first() {
                            self.respond(256 + u16::from(pid), p, out);
                        }
                    }
                    128 => {
                        if let [pid, mid] = param.data
                            && *mid == self.set.mid
                        {
                            self.respond(u16::from(*pid), p, out);
                        }
                    }
                    384 => {
                        if let [pid, mid] = param.data
                            && *mid == self.set.mid
                        {
                            self.respond(256 + u16::from(*pid), p, out);
                        }
                    }
                    PID_REQUEST => {
                        if let Ok(req) = parse_request(param.data)
                            && req.mid == self.set.mid
                        {
                            self.diagnostic_request(&req, p, out);
                        }
                    }
                    _ => {}
                }
            }
        }
        self.broadcast(k, p, out);
        self.codes(k, p, out);
    }

    fn broadcast(&mut self, k: u64, p: &Published<'_>, out: &mut Output) {
        let mut msg = Message::new(self.set.mid);
        let mut any = false;
        for (i, spec) in self.set.pids.iter().enumerate() {
            if spec.period_ticks == 0
                || k < spec.phase_ticks
                || !(k - spec.phase_ticks).is_multiple_of(spec.period_ticks)
            {
                continue;
            }
            let Some(mut data) = encode(spec, p) else {
                continue;
            };
            let rt = &mut self.pid_rt[i];
            let instance = rt.count;
            rt.count = rt.count.wrapping_add(1);
            let mut bad_cs = false;
            match rt.fault {
                Some(PidFault::Stop) => continue,
                Some(PidFault::Drop(prob)) => {
                    if self.rng.uniform(rt.stream, instance) <= prob {
                        continue;
                    }
                }
                Some(PidFault::Freeze) => {
                    if rt.has_last {
                        data = rt.last;
                    } else {
                        rt.last = data;
                        rt.has_last = true;
                    }
                }
                Some(PidFault::Corrupt { byte, xor }) => {
                    let b = usize::from(byte);
                    if b < spec.bytes {
                        data[b] ^= xor;
                    }
                }
                Some(PidFault::BadChecksum) => {
                    bad_cs = true;
                }
                None => {}
            }
            if !matches!(rt.fault, Some(PidFault::Freeze)) {
                rt.last = data;
                rt.has_last = true;
            }
            let slice = &data[..spec.bytes];
            if bad_cs {
                if any {
                    out.tx.push(TxMessage {
                        message: msg,
                        priority: self.set.broadcast_priority,
                    });
                    msg = Message::new(self.set.mid);
                    any = false;
                }
                let mut solo = Message::new(self.set.mid);
                if solo.push(spec.pid, slice).is_ok() {
                    out.tx.push(TxMessage {
                        message: solo.with_bad_checksum(),
                        priority: self.set.broadcast_priority,
                    });
                }
                continue;
            }
            if msg.push(spec.pid, slice).is_err() {
                if any {
                    out.tx.push(TxMessage {
                        message: msg,
                        priority: self.set.broadcast_priority,
                    });
                }
                msg = Message::new(self.set.mid);
                let _ = msg.push(spec.pid, slice);
            }
            any = true;
        }
        if any {
            out.tx.push(TxMessage {
                message: msg,
                priority: self.set.broadcast_priority,
            });
        }
    }

    fn codes(&mut self, k: u64, p: &Published<'_>, out: &mut Output) {
        // Codes that became inactive since the last tick go out once.
        self.code_buf.clear();
        let mut newly_inactive = false;
        for c in p.codes {
            let was = self.was_active.contains(&(c.ident, c.fmi));
            if was && !c.active {
                newly_inactive = true;
                if self.code_buf.len() + 3 <= MAX_PID194_BYTES {
                    Code {
                        ident: c.ident,
                        fmi: c.fmi,
                        active: false,
                        count: Some(c.count),
                    }
                    .write(&mut self.code_buf);
                }
            }
        }
        if newly_inactive {
            self.send_codes_faulted(self.set.diagnostic_priority, out);
        }
        self.was_active.clear();
        for c in p.codes.iter().filter(|c| c.active) {
            self.was_active.push((c.ident, c.fmi));
        }
        let period = self.set.diagnostic_period_ticks;
        if !self.was_active.is_empty() && period > 0 && k.is_multiple_of(period) {
            self.code_buf.clear();
            for c in p.codes.iter().filter(|c| c.active) {
                if self.code_buf.len() + 3 > MAX_PID194_BYTES {
                    break;
                }
                Code {
                    ident: c.ident,
                    fmi: c.fmi,
                    active: true,
                    count: Some(c.count),
                }
                .write(&mut self.code_buf);
            }
            self.send_codes_faulted(self.set.diagnostic_priority, out);
        }
    }

    fn send_codes_faulted(&mut self, priority: u8, out: &mut Output) {
        let instance = self.diag_count;
        self.diag_count = self.diag_count.wrapping_add(1);
        let mut bad_cs = false;
        match self.diag_fault {
            Some(PidFault::Stop) => return,
            Some(PidFault::Drop(prob)) => {
                if self.rng.uniform(self.diag_stream, instance) <= prob {
                    return;
                }
            }
            Some(PidFault::Corrupt { byte, xor }) => {
                let b = usize::from(byte);
                if b < self.code_buf.len() {
                    self.code_buf[b] ^= xor;
                }
            }
            Some(PidFault::BadChecksum) => bad_cs = true,
            Some(PidFault::Freeze) => {
                if self.diag_has_last {
                    self.code_buf.clear();
                    self.code_buf.extend_from_slice(&self.diag_last);
                } else {
                    self.diag_last.clear();
                    self.diag_last.extend_from_slice(&self.code_buf);
                    self.diag_has_last = true;
                }
            }
            None => {}
        }
        if !matches!(self.diag_fault, Some(PidFault::Freeze)) {
            self.diag_last.clear();
            self.diag_last.extend_from_slice(&self.code_buf);
            self.diag_has_last = true;
        }
        self.sections.clear();
        let capped = &self.code_buf[..self.code_buf.len().min(MAX_PID194_BYTES)];
        if sectioned(self.set.mid, PID_CODES, capped, &mut self.sections).is_ok() {
            for m in &self.sections {
                let message = if bad_cs { m.with_bad_checksum() } else { *m };
                out.tx.push(TxMessage { message, priority });
            }
        }
    }

    fn send_codes(&mut self, priority: u8, out: &mut Output) {
        self.sections.clear();
        let capped = &self.code_buf[..self.code_buf.len().min(MAX_PID194_BYTES)];
        if sectioned(self.set.mid, PID_CODES, capped, &mut self.sections).is_ok() {
            for m in &self.sections {
                out.tx.push(TxMessage {
                    message: *m,
                    priority,
                });
            }
        }
    }

    /// Answers a data request for `pid`: the code table (active and inactive) for PID 194,
    /// a configured parameter's value, nothing otherwise.
    fn respond(&mut self, pid: u16, p: &Published<'_>, out: &mut Output) {
        if pid == PID_CODES {
            self.code_buf.clear();
            for c in p.codes.iter().filter(|c| c.logged || c.active) {
                if self.code_buf.len() + 3 > MAX_PID194_BYTES {
                    break;
                }
                Code {
                    ident: c.ident,
                    fmi: c.fmi,
                    active: c.active,
                    count: Some(c.count),
                }
                .write(&mut self.code_buf);
            }
            self.send_codes(self.set.response_priority, out);
            return;
        }
        let Some(spec) = self.set.pids.iter().find(|s| s.pid == pid) else {
            return;
        };
        let Some(data) = encode(spec, p) else {
            return;
        };
        let mut m = Message::new(self.set.mid);
        if m.push(spec.pid, &data[..spec.bytes]).is_ok() {
            out.tx.push(TxMessage {
                message: m,
                priority: self.set.response_priority,
            });
        }
    }

    fn diagnostic_request(
        &mut self,
        req: &crate::diag::Request,
        p: &Published<'_>,
        out: &mut Output,
    ) {
        let code = p
            .codes
            .iter()
            .find(|c| c.ident == req.ident && c.fmi == req.fmi);
        let sid = u8::from(matches!(req.ident, Ident::Sid(_)));
        let b = |action: u8| (req.fmi & 0x0F) | (sid << 4) | (1 << 5) | (action << 6);
        self.code_buf.clear();
        self.code_buf.push(req.ident.byte());
        match req.kind {
            RequestKind::Description => {
                let Some(text) = self
                    .descriptions
                    .iter()
                    .find(|d| d.0 == req.ident && d.1 == req.fmi)
                    .map(|d| d.2.as_bytes())
                else {
                    return;
                };
                self.code_buf.push(b(0));
                self.code_buf.extend_from_slice(text);
            }
            RequestKind::ClearCount => {
                let Some(c) = code else {
                    return;
                };
                if c.active || !c.logged {
                    return;
                }
                out.services.push(Service::ClearCount(req.ident, req.fmi));
                self.code_buf.push(b(1));
            }
            RequestKind::ClearAll => {
                out.services.push(Service::ClearAll);
                self.code_buf.push(b(2));
            }
            RequestKind::AdditionalInfo => {
                let Some(c) = code else { return };
                if !c.logged {
                    return;
                }
                self.code_buf.push(b(3));
                // c1–c5 ATA/VMRS code: not configured on this controller (0xFF).
                self.code_buf.extend_from_slice(&[0xFF; 5]);
                let h16 = |h: f64| (libm::floor(h).clamp(0.0, 65535.0) as u16).to_le_bytes();
                self.code_buf.extend_from_slice(&h16(c.first_h));
                // Calendar date and clock time: no clock module (0).
                self.code_buf.extend_from_slice(&[0; 4]);
                self.code_buf.extend_from_slice(&h16(c.last_h));
                self.code_buf.extend_from_slice(&[0; 4]);
                self.code_buf.extend_from_slice(&h16(c.seconds_active));
                // Stop Engine Override restarts while active: none.
                self.code_buf.push(0);
            }
        }
        self.sections.clear();
        if sectioned(
            self.set.mid,
            PID_RESPONSE,
            &self.code_buf,
            &mut self.sections,
        )
        .is_ok()
        {
            for m in &self.sections {
                out.tx.push(TxMessage {
                    message: *m,
                    priority: self.set.response_priority,
                });
            }
        }
    }
}

/// The raw characters of one parameter from the published values, `None` when the value
/// is not configured (NaN).
fn encode(spec: &PidSpec, p: &Published<'_>) -> Option<[u8; MAX_MESSAGE]> {
    let si = *p.values.get(spec.value)?;
    if si.is_nan() {
        return None;
    }
    let mut data = [0u8; MAX_MESSAGE];
    encode_value(
        to_unit(si, spec.unit),
        spec.resolution,
        spec.bytes,
        spec.signed,
        &mut data,
    );
    Some(data)
}
