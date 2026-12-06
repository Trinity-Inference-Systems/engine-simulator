//! The simulated CAN bus (sensors design, Section 7.8, J15) and candump log lines
//! (Section 9.3).
//!
//! One bus at 250 kbit/s (J1), bit time 4000 ns. An extended data frame occupies
//! `64 + 8N + s` bits from start of frame through end of frame, `s` the stuff bits
//! inserted after five equal bits from start of frame through the CRC sequence, computed
//! from the actual identifier, data and CRC-15 (generator 0x4599); 3 bits of
//! intermission separate frames. Frames waiting at the same time go in ascending
//! identifier order; a frame starts at `max(release, end of previous frame + 3 bits)`;
//! its timestamp is the end of its end-of-frame field. No errors or retransmissions.

use std::fmt::Write as _;

use crate::id::CanFrame;

/// Bit time at 250 kbit/s (ns) (J1).
pub const BIT_NS: u64 = 4000;
/// Intermission (bits).
pub const INTERMISSION_BITS: u64 = 3;

/// The bits of a data frame from start of frame through the CRC sequence, before
/// stuffing, written into `out`; returns their count (`54 + 8N` for extended, `34 + 8N`
/// for standard).
fn frame_bit_string(f: &CanFrame, out: &mut [u8; 54 + 64]) -> usize {
    let mut n = 0;
    fn push(out: &mut [u8], b: u8, n: &mut usize) {
        out[*n] = b;
        *n += 1;
    }
    push(out, 0, &mut n); // SOF
    if f.extended {
        let id = f.id & 0x1FFF_FFFF;
        let base = id >> 18;
        let ext = id & 0x3FFFF;
        for i in (0..11).rev() {
            push(out, ((base >> i) & 1) as u8, &mut n);
        }
        push(out, 1, &mut n); // SRR
        push(out, 1, &mut n); // IDE
        for i in (0..18).rev() {
            push(out, ((ext >> i) & 1) as u8, &mut n);
        }
        push(out, 0, &mut n); // RTR
        push(out, 0, &mut n); // r1
        push(out, 0, &mut n); // r0
    } else {
        let base = f.id & 0x7FF;
        for i in (0..11).rev() {
            push(out, ((base >> i) & 1) as u8, &mut n);
        }
        push(out, 0, &mut n); // RTR
        push(out, 0, &mut n); // IDE
        push(out, 0, &mut n); // r0
    }
    let dlc = f.len.min(8);
    for i in (0..4).rev() {
        push(out, (dlc >> i) & 1, &mut n);
    }
    for &byte in f.bytes() {
        for i in (0..8).rev() {
            push(out, (byte >> i) & 1, &mut n);
        }
    }
    let crc = crc15(&out[..n]);
    for i in (0..15).rev() {
        push(out, ((crc >> i) & 1) as u8, &mut n);
    }
    n
}

/// CRC-15 of CAN 2.0 over a bit sequence (generator 0x4599).
#[must_use]
pub fn crc15(bits: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in bits {
        let next = b ^ ((crc >> 14) & 1) as u8;
        crc = (crc << 1) & 0x7FFF;
        if next == 1 {
            crc ^= 0x4599;
        }
    }
    crc
}

/// Stuff bits of a frame: one after every run of five equal bits (the stuff bit starts
/// the next run) from start of frame through the CRC sequence.
#[must_use]
pub fn stuff_bits(f: &CanFrame) -> u32 {
    let mut buf = [0u8; 54 + 64];
    let n = frame_bit_string(f, &mut buf);
    let mut stuff = 0;
    let mut last = buf[0];
    let mut run = 1;
    for &b in &buf[1..n] {
        if b == last {
            run += 1;
        } else {
            last = b;
            run = 1;
        }
        if run == 5 {
            stuff += 1;
            last ^= 1;
            run = 1;
        }
    }
    stuff
}

/// Bits of a data frame from start of frame through end of frame:
/// `64 + 8N + stuff` for extended frames, `44 + 8N + stuff` for standard frames.
#[must_use]
pub fn frame_bits(f: &CanFrame) -> u32 {
    let overhead = if f.extended { 64 } else { 44 };
    overhead + 8 * u32::from(f.len.min(8)) + stuff_bits(f)
}

/// CAN 2.0 arbitration key: 11-bit base ID, then IDE (0 standard wins over 1 extended),
/// then 18-bit extended ID.
fn arb_key(f: &CanFrame) -> (u32, u8, u32) {
    if f.extended {
        ((f.id >> 18) & 0x7FF, 1, f.id & 0x3FFFF)
    } else {
        (f.id & 0x7FF, 0, 0)
    }
}

/// Who put a frame on the simulated bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// The engine's node.
    Tx,
}

/// A frame with its time on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimedFrame {
    /// The frame.
    pub frame: CanFrame,
    /// Release time (ns).
    pub release_ns: u64,
    /// Start of frame (ns).
    pub start_ns: u64,
    /// End of the end-of-frame field (ns); the capture timestamp.
    pub end_ns: u64,
    /// Tag of the parameter group record it belongs to (0 for none).
    pub seq: u64,
    /// Origin.
    pub origin: Origin,
}

#[derive(Clone, Copy, Debug)]
struct Pending {
    frame: CanFrame,
    release_ns: u64,
    seq: u64,
    order: u64,
}

/// The bus timing model: an ideal priority-ordered transmit queue (J15).
#[derive(Debug)]
pub struct BusModel {
    pending: Vec<Pending>,
    committed: Vec<TimedFrame>,
    t_free_ns: u64,
    order: u64,
}

impl BusModel {
    /// An idle bus with room for `capacity` waiting frames before it allocates.
    #[must_use]
    pub fn new(capacity: usize) -> Self {
        Self {
            pending: Vec::with_capacity(capacity),
            committed: Vec::with_capacity(capacity),
            t_free_ns: 0,
            order: 0,
        }
    }

    /// Queues `frame` released at `release_ns` with record tag `seq`. Frames must be
    /// queued in non-decreasing release time across calls to [`Self::advance`].
    pub fn push(&mut self, frame: CanFrame, release_ns: u64, seq: u64) {
        self.order += 1;
        self.pending.push(Pending {
            frame,
            release_ns,
            seq,
            order: self.order,
        });
    }

    /// Commits every frame that starts before `until_ns` (no frame released at or after
    /// `until_ns` can compete with it), then reports, in end-time order, the committed
    /// frames ending before `until_ns`, or at it with `inclusive`.
    pub fn advance(&mut self, until_ns: u64, inclusive: bool, sink: &mut dyn FnMut(&TimedFrame)) {
        while let Some(earliest) = self.pending.iter().map(|p| p.release_ns).min() {
            let start = earliest.max(self.t_free_ns);
            if start >= until_ns {
                break;
            }
            // Arbitration among the frames released by `start`: lowest identifier, then
            // queue order.
            let mut best: Option<usize> = None;
            for (i, p) in self.pending.iter().enumerate() {
                if p.release_ns <= start {
                    best = match best {
                        Some(j)
                            if (arb_key(&self.pending[j].frame), self.pending[j].order)
                                <= (arb_key(&p.frame), p.order) =>
                        {
                            Some(j)
                        }
                        _ => Some(i),
                    };
                }
            }
            let p = self.pending.swap_remove(best.unwrap_or(0));
            let end = start + u64::from(frame_bits(&p.frame)) * BIT_NS;
            self.t_free_ns = end + INTERMISSION_BITS * BIT_NS;
            self.committed.push(TimedFrame {
                frame: p.frame,
                release_ns: p.release_ns,
                start_ns: start,
                end_ns: end,
                seq: p.seq,
                origin: Origin::Tx,
            });
        }
        // Committed frames are in start order, hence in end order.
        let mut n = 0;
        for f in &self.committed {
            if f.end_ns < until_ns || (inclusive && f.end_ns == until_ns) {
                sink(f);
                n += 1;
            } else {
                break;
            }
        }
        self.committed.drain(..n);
    }
}

/// Appends the candump log line of `frame` at `t_ns` (a whole number of microseconds) on
/// `iface`: `(%010u.%06u) iface ID#DD…` with 8 uppercase hex digits for a 29-bit extended
/// identifier or 3 uppercase hex digits for an 11-bit standard identifier, followed by the
/// data as uppercase hex pairs and a newline.
pub fn candump_line(t_ns: u64, iface: &str, frame: &CanFrame, out: &mut String) {
    let us = t_ns / 1000;
    if frame.extended {
        let _ = write!(
            out,
            "({:010}.{:06}) {iface} {:08X}#",
            us / 1_000_000,
            us % 1_000_000,
            frame.id & 0x1FFF_FFFF
        );
    } else {
        let _ = write!(
            out,
            "({:010}.{:06}) {iface} {:03X}#",
            us / 1_000_000,
            us % 1_000_000,
            frame.id & 0x7FF
        );
    }
    for b in frame.bytes() {
        let _ = write!(out, "{b:02X}");
    }
    out.push('\n');
}

/// Parses a candump log line with an extended (8 hex digits) or standard (3 hex digits)
/// identifier: `(seconds.fraction) iface ID#DATA`, the fraction with 6 or 9 digits.
/// Returns the time (ns), interface and frame; `None` for anything else (comments, remote
/// frames, invalid lengths).
#[must_use]
pub fn parse_candump_line(line: &str) -> Option<(u64, &str, CanFrame)> {
    let line = line.trim();
    let rest = line.strip_prefix('(')?;
    let (ts, rest) = rest.split_once(')')?;
    let (secs, frac) = ts.split_once('.')?;
    if secs.is_empty()
        || !secs.bytes().all(|b| b.is_ascii_digit())
        || !frac.bytes().all(|b| b.is_ascii_digit())
    {
        return None;
    }
    let s: u64 = secs.parse().ok()?;
    let frac_ns: u64 = match frac.len() {
        6 => frac.parse::<u64>().ok()?.checked_mul(1000)?,
        9 => frac.parse().ok()?,
        _ => return None,
    };
    let t_ns = s.checked_mul(1_000_000_000)?.checked_add(frac_ns)?;
    let mut parts = rest.split_whitespace();
    let iface = parts.next()?;
    let fr = parts.next()?;
    let (id_str, data) = fr.split_once('#')?;
    if !id_str.is_ascii() || !id_str.bytes().all(|b| b.is_ascii_hexdigit()) || !data.is_ascii() {
        return None;
    }
    let extended = match id_str.len() {
        8 => true,
        3 => false,
        _ => return None,
    };
    if data.starts_with('R')
        || data.len() % 2 != 0
        || data.len() > 16
        || !data.bytes().all(|b| b.is_ascii_hexdigit())
    {
        return None;
    }
    let id = u32::from_str_radix(id_str, 16).ok()?;
    if extended {
        if id > 0x1FFF_FFFF {
            return None;
        }
    } else if id > 0x7FF {
        return None;
    }
    let mut buf = [0u8; 8];
    let n = data.len() / 2;
    for (i, b) in buf.iter_mut().enumerate().take(n) {
        *b = u8::from_str_radix(&data[2 * i..2 * i + 2], 16).ok()?;
    }
    let frame = if extended {
        CanFrame::from_bytes(id, buf, n as u8)
    } else {
        CanFrame::from_bytes_standard(id, buf, n as u8)
    };
    Some((t_ns, iface, frame))
}
