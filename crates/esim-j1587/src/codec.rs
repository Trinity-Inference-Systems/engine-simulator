//! J1708 message framing and the J1587 parameter blocks ([datalink reference], Sections 3.1
//! and 3.2): a message is the MID, one or more parameter blocks and a checksum, at most 21
//! characters; the checksum is the two's complement of the 8-bit sum of MID and data. A
//! parameter's data length follows from its PID: 0–127 one byte, 128–191 two, 192–253 a
//! byte count then that many bytes; PID 254 is proprietary (the rest of the message);
//! PID 255 shifts the next PID to page 2 (256–511).
//!
//! [datalink reference]: ../../../docs/references/datalink.md

/// Most characters of a J1708 message, MID and checksum included.
pub const MAX_MESSAGE: usize = 21;
/// Most data characters of a message (between the MID and the checksum).
pub const MAX_DATA: usize = MAX_MESSAGE - 2;

/// A framing or parse error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodecError {
    /// Fewer than two characters (MID and checksum).
    TooShort,
    /// More than [`MAX_MESSAGE`] characters.
    TooLong,
    /// The characters do not sum to zero.
    Checksum,
    /// A parameter block runs past the end of the data.
    Truncated,
    /// The parameter does not fit the message.
    NoRoom,
    /// The MID is below 128 (not a J1587 MID).
    NotJ1587,
    /// The PID is outside `0..=511` or is a page-shift escape (`255` / `511`).
    InvalidPid,
    /// Expansion (page-2) diagnostic code is not supported.
    UnsupportedCode,
}

impl std::fmt::Display for CodecError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for CodecError {}

pub use crate::wire::{checksum, pid_fixed_len};

/// Data length of a PID on page 1 given the byte that follows it (the count of a
/// variable-length parameter): `None` for PID 254 (the rest) and 255 (page shift).
#[must_use]
pub fn data_len(pid: u8, next: Option<u8>) -> Option<usize> {
    match pid_fixed_len(pid) {
        0 => match pid {
            192..=253 => next.map(|n| 1 + usize::from(n)),
            _ => None,
        },
        n => Some(usize::from(n)),
    }
}

/// A complete message: MID, data and checksum, at most [`MAX_MESSAGE`] characters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message {
    buf: [u8; MAX_MESSAGE],
    len: usize,
    checksum_xor: u8,
}

impl Message {
    /// An empty message from `mid` (no data yet; [`Message::bytes`] adds the checksum).
    #[must_use]
    pub fn new(mid: u8) -> Self {
        let mut buf = [0; MAX_MESSAGE];
        buf[0] = mid;
        Self {
            buf,
            len: 1,
            checksum_xor: 0,
        }
    }

    /// Returns this message with an intentionally inverted checksum (fault injection).
    #[must_use]
    pub fn with_bad_checksum(mut self) -> Self {
        self.checksum_xor = 0xFF;
        self
    }

    /// The MID.
    #[must_use]
    pub fn mid(&self) -> u8 {
        self.buf[0]
    }

    /// The data characters (parameter blocks).
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.buf[1..self.len]
    }

    /// Room left for data characters.
    #[must_use]
    pub fn room(&self) -> usize {
        MAX_MESSAGE - 1 - self.len
    }

    /// Appends one parameter block: the PID (a page-2 PID gets the 255 prefix), the count
    /// for variable-length PIDs, and `data`.
    ///
    /// # Errors
    ///
    /// [`CodecError::InvalidPid`] when `pid > 511` or `pid` is a page-shift escape (`255` or
    /// `511`), [`CodecError::NoRoom`] when the block does not fit (nothing is appended), or
    /// [`CodecError::Truncated`] when `data` has the wrong length for a fixed-length PID.
    pub fn push(&mut self, pid: u16, data: &[u8]) -> Result<(), CodecError> {
        if pid > 511 || pid % 256 == 255 {
            return Err(CodecError::InvalidPid);
        }
        let (prefix, p) = if pid > 255 {
            (true, (pid - 256) as u8)
        } else {
            (false, pid as u8)
        };
        let fixed = match pid_fixed_len(p) {
            0 => None,
            n => Some(usize::from(n)),
        };
        if let Some(n) = fixed
            && n != data.len()
        {
            return Err(CodecError::Truncated);
        }
        let has_count = fixed.is_none() && p != 254;
        let need = usize::from(prefix) + 1 + usize::from(has_count) + data.len();
        if need > self.room() {
            return Err(CodecError::NoRoom);
        }
        if prefix {
            self.put(255);
        }
        self.put(p);
        if has_count {
            self.put(data.len() as u8);
        }
        for &b in data {
            self.put(b);
        }
        Ok(())
    }

    fn put(&mut self, b: u8) {
        self.buf[self.len] = b;
        self.len += 1;
    }

    /// The characters on the wire, checksum last, written into `out`; returns their
    /// number.
    pub fn write_to(&self, out: &mut [u8; MAX_MESSAGE]) -> usize {
        out[..self.len].copy_from_slice(&self.buf[..self.len]);
        out[self.len] = checksum(&self.buf[..self.len]) ^ self.checksum_xor;
        self.len + 1
    }

    /// The characters on the wire as a vector (for tests and logs).
    #[must_use]
    pub fn bytes(&self) -> Vec<u8> {
        let mut out = [0; MAX_MESSAGE];
        let n = self.write_to(&mut out);
        out[..n].to_vec()
    }

    /// Parses the characters of one message, checksum included.
    ///
    /// # Errors
    ///
    /// [`CodecError`] for a short, long or non-J1587 message or a bad checksum.
    pub fn parse(bytes: &[u8]) -> Result<Self, CodecError> {
        if bytes.len() < 2 {
            return Err(CodecError::TooShort);
        }
        if bytes.len() > MAX_MESSAGE {
            return Err(CodecError::TooLong);
        }
        if bytes.iter().fold(0u8, |a, &b| a.wrapping_add(b)) != 0 {
            return Err(CodecError::Checksum);
        }
        if bytes[0] < 128 {
            return Err(CodecError::NotJ1587);
        }
        let mut buf = [0; MAX_MESSAGE];
        let n = bytes.len() - 1;
        buf[..n].copy_from_slice(&bytes[..n]);
        Ok(Self {
            buf,
            len: n,
            checksum_xor: 0,
        })
    }

    /// The parameter blocks of the message.
    #[must_use]
    pub fn params(&self) -> Params<'_> {
        Params {
            data: self.data(),
            pos: 0,
        }
    }
}

/// One parameter block: the PID (page 2 as 256–511) and its data (the count of a
/// variable-length PID excluded).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Param<'a> {
    /// PID, 0–511.
    pub pid: u16,
    /// Data characters.
    pub data: &'a [u8],
}

/// Iterator over the parameter blocks of a message; ends at the first malformed block
/// (yielding the error once).
#[derive(Clone, Debug)]
pub struct Params<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Iterator for Params<'a> {
    type Item = Result<Param<'a>, CodecError>;

    fn next(&mut self) -> Option<Self::Item> {
        let d = self.data;
        if self.pos >= d.len() {
            return None;
        }
        let mut i = self.pos;
        let mut page = 0u16;
        if d[i] == 255 {
            page = 256;
            i += 1;
            if i >= d.len() {
                self.pos = d.len();
                return Some(Err(CodecError::Truncated));
            }
        }
        let pid = d[i];
        i += 1;
        if pid == 254 {
            // Proprietary: the rest of the message.
            self.pos = d.len();
            return Some(Ok(Param {
                pid: page + 254,
                data: &d[i..],
            }));
        }
        let (start, len) = match data_len(pid, d.get(i).copied()) {
            Some(n) if pid >= 192 => (i + 1, n - 1),
            Some(n) => (i, n),
            None => {
                self.pos = d.len();
                return Some(Err(CodecError::Truncated));
            }
        };
        if start + len > d.len() {
            self.pos = d.len();
            return Some(Err(CodecError::Truncated));
        }
        self.pos = start + len;
        Some(Ok(Param {
            pid: page + u16::from(pid),
            data: &d[start..start + len],
        }))
    }
}

/// True when `bytes` is one well-formed J1587 message: checksum zero, MID ≥ 128, at least
/// one parameter block, and parameter blocks that end exactly at the checksum.
#[must_use]
pub fn is_message(bytes: &[u8]) -> bool {
    Message::parse(bytes).is_ok_and(|m| !m.data().is_empty() && m.params().all(|p| p.is_ok()))
}

fn starts_valid_message(bytes: &[u8]) -> bool {
    let max_n = bytes.len().min(MAX_MESSAGE);
    (3..=max_n).any(|n| is_message(&bytes[..n]))
}

fn has_proprietary_pid(m: &Message) -> bool {
    m.params().flatten().any(|p| p.pid == 254 || p.pid == 510)
}

/// Splits a byte stream without timing (a pseudo-terminal) into messages, preferring
/// boundaries whose remainder begins another valid message (or consumes the full slice)
/// so multi-PID and PID 254 messages are not prematurely split on accidental zero-sum
/// prefixes. A position where no valid message starts drops one character once at least
/// [`MAX_MESSAGE`] characters are buffered. Returns the messages and the number of
/// characters consumed (a trailing incomplete message is left for the next call).
#[must_use]
pub fn split_stream(bytes: &[u8]) -> (Vec<Message>, usize) {
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        let rest = &bytes[i..];
        let max_n = rest.len().min(MAX_MESSAGE);
        let mut best_clean_std: Option<(usize, Message)> = None;
        let mut best_chain_254: Option<(usize, Message)> = None;
        let mut best_exact_254: Option<(usize, Message)> = None;
        let mut best_trailing_mid: Option<(usize, Message)> = None;
        let mut best_longest: Option<(usize, Message)> = None;
        for n in 3..=max_n {
            let Ok(m) = Message::parse(&rest[..n]) else {
                continue;
            };
            if m.data().is_empty() || !m.params().all(|p| p.is_ok()) {
                continue;
            }
            best_longest = Some((n, m));
            let tail = &rest[n..];
            let is_prop = has_proprietary_pid(&m);
            if tail.is_empty() {
                if is_prop {
                    best_exact_254 = Some((n, m));
                } else {
                    best_clean_std = Some((n, m));
                }
            } else if starts_valid_message(tail) {
                if is_prop {
                    if best_chain_254.is_none() {
                        best_chain_254 = Some((n, m));
                    }
                } else {
                    best_clean_std = Some((n, m));
                }
            } else if tail.len() < MAX_MESSAGE && tail[0] >= 128 {
                best_trailing_mid = Some((n, m));
            }
        }
        let chosen = best_clean_std
            .or(best_chain_254)
            .or(best_exact_254)
            .or(best_trailing_mid)
            .or(best_longest);
        match chosen {
            Some((n, m)) => {
                out.push(m);
                i += n;
            }
            None if rest.len() < MAX_MESSAGE => break,
            None => i += 1,
        }
    }
    (out, i)
}

/// Engineering units of J1587 parameters as DDEC IV prints them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Unit {
    /// rpm (SI rad/s).
    Rpm,
    /// Percent (SI fraction).
    Percent,
    /// Degrees Fahrenheit (SI K).
    DegF,
    /// psi (SI Pa, the published difference or absolute value).
    Psi,
    /// kPa (SI Pa).
    KPa,
    /// Miles per hour (SI m/s).
    Mph,
    /// US gallons per hour (SI m^3/s).
    GalPerH,
    /// lbf ft (SI N m).
    LbfFt,
    /// Volts.
    Volt,
    /// Hours (SI s).
    Hour,
    /// US gallons (SI m^3).
    Gallon,
    /// Revolutions (SI rev).
    Rev,
    /// Brake horsepower (SI W).
    Hp,
}

/// Converts an SI value to the parameter's unit (exact definitions: pound 0.45359237 kg,
/// foot 0.3048 m, inch 0.0254 m, US gallon 231 in^3, standard gravity 9.80665 m/s^2).
#[must_use]
pub fn to_unit(si: f64, unit: Unit) -> f64 {
    let lbf = 0.45359237 * 9.80665;
    let gal = 231.0 * 0.0254 * 0.0254 * 0.0254;
    match unit {
        Unit::Rpm => si * 30.0 / std::f64::consts::PI,
        Unit::Percent => si * 100.0,
        Unit::DegF => (si - 273.15) * 9.0 / 5.0 + 32.0,
        Unit::Psi => si * 0.0254 * 0.0254 / lbf,
        Unit::KPa => si / 1000.0,
        Unit::Mph => si * 3600.0 / 1609.344,
        Unit::GalPerH => si * 3600.0 / gal,
        Unit::LbfFt => si / (lbf * 0.3048),
        Unit::Volt | Unit::Rev => si,
        Unit::Hour => si / 3600.0,
        Unit::Gallon => si / gal,
        Unit::Hp => si / (550.0 * lbf * 0.3048),
    }
}

/// Encodes `value` (in the parameter's unit) at `resolution` per bit into `bytes` raw
/// characters, least significant first, signed as two's complement when `signed`:
/// round half up on the raw scale, clamped to the raw range. Returns whether it was
/// clamped.
pub fn encode_value(
    value: f64,
    resolution: f64,
    bytes: usize,
    signed: bool,
    out: &mut [u8],
) -> bool {
    let n = bytes.min(8);
    let bits = (8 * n) as u32;
    let (lo, hi): (i128, i128) = if bits == 0 {
        (0, 0)
    } else if signed {
        (-(1i128 << (bits - 1)), (1i128 << (bits - 1)) - 1)
    } else {
        (0, (1i128 << bits) - 1)
    };
    let raw = libm::floor(value / resolution + 0.5);
    let clamped = !(raw >= lo as f64 && raw <= hi as f64);
    let raw_i128 = if !raw.is_finite() {
        0
    } else if raw <= lo as f64 {
        lo
    } else if raw >= hi as f64 {
        hi
    } else {
        raw as i128
    };
    let u = raw_i128 as u64;
    for (i, o) in out.iter_mut().take(n).enumerate() {
        *o = (u >> (8 * i)) as u8;
    }
    clamped
}

/// Decodes `bytes` raw characters (least significant first, 1–8 bytes) at `resolution`
/// per bit; returns `0.0` if `data` is empty or longer than 8 bytes.
#[must_use]
pub fn decode_value(data: &[u8], resolution: f64, signed: bool) -> f64 {
    if data.is_empty() || data.len() > 8 {
        return 0.0;
    }
    let mut u: u64 = 0;
    for (i, &b) in data.iter().enumerate() {
        u |= u64::from(b) << (8 * i);
    }
    let bits = 8 * data.len() as u32;
    if signed {
        let raw = if bits < 64 && (u >> (bits - 1)) & 1 == 1 {
            u as i64 - (1i64 << bits)
        } else {
            u as i64
        };
        raw as f64 * resolution
    } else {
        u as f64 * resolution
    }
}
