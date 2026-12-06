//! The J1708 link on the simulation clock and on a pseudo-terminal (sensors design,
//! Section 8.3): 9600 bit/s, 10-bit characters, a message's characters back to back, the
//! bus idle after 10 bit times, then the priority delay of `2 P` bit times before the next
//! message may start ([datalink reference], Section 3.1). The capture `j1708.log` has one
//! line per message with the simulation time of its first character, `(t) j1708 <hex>`.
//!
//! [datalink reference]: ../../../docs/references/datalink.md

use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::OwnedFd;
use std::path::PathBuf;

use nix::fcntl::{FcntlArg, OFlag, fcntl};
use nix::pty::openpty;
use nix::sys::termios::{SetArg, cfmakeraw, tcgetattr, tcsetattr};

/// Bit rate (bit/s).
pub const BIT_RATE: f64 = 9600.0;
/// Bits per character: start, eight data, stop.
pub const BITS_PER_CHAR: f64 = 10.0;
/// Bit times of silence that end a message.
pub const IDLE_BITS: f64 = 10.0;

/// One message on the bus.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Timed {
    /// Simulation time of the first character (s).
    pub t_start_s: f64,
    /// Simulation time of the end of the last character (s).
    pub t_end_s: f64,
}

/// The timing model of one transmitter on the bus.
#[derive(Clone, Copy, Debug)]
pub struct Bus {
    free_at_s: f64,
}

impl Default for Bus {
    fn default() -> Self {
        Self {
            free_at_s: f64::NEG_INFINITY,
        }
    }
}

impl Bus {
    /// Times a message of `len` characters with priority `p` (1–8), ready at `t_s`: it
    /// starts when the bus has been idle for 10 bit times plus `2 p` bit times after the
    /// previous message, and occupies `10 len` bit times.
    pub fn schedule(&mut self, t_s: f64, p: u8, len: usize) -> Timed {
        let bit = 1.0 / BIT_RATE;
        let start = t_s.max(self.free_at_s + (IDLE_BITS + 2.0 * f64::from(p)) * bit);
        let end = start + BITS_PER_CHAR * len as f64 * bit;
        self.free_at_s = end;
        Timed {
            t_start_s: start,
            t_end_s: end,
        }
    }

    /// Notes a received message occupying the bus until `t_end_s`.
    pub fn occupied_until(&mut self, t_end_s: f64) {
        if t_end_s.is_finite() {
            self.free_at_s = self.free_at_s.max(t_end_s);
        }
    }
}

/// The `j1708.log` line of a message: `(t) j1708 <hex>` with `t` in seconds to six
/// decimals and the characters as uppercase hex pairs.
#[must_use]
pub fn log_line(t_s: f64, bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut s = format!("({t_s:.6}) j1708 ");
    for b in bytes {
        let _ = write!(s, "{b:02X}");
    }
    s
}

/// Parses a `j1708.log` line into its time and characters.
#[must_use]
pub fn parse_log_line(line: &str) -> Option<(f64, Vec<u8>)> {
    let line = line.trim();
    let rest = line.strip_prefix('(')?;
    let (t, rest) = rest.split_once(')')?;
    let t_val: f64 = t.parse().ok()?;
    if !t_val.is_finite() || t_val < 0.0 {
        return None;
    }
    let hex = rest.trim().strip_prefix("j1708")?.trim();
    if !hex.is_ascii() || hex.len() % 2 != 0 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    let bytes = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).ok())
        .collect::<Option<Vec<u8>>>()?;
    Some((t_val, bytes))
}

/// The simulator's end of a pseudo-terminal pair: clients open [`Pty::slave_path`] as a
/// serial port. The slave is held open (raw mode) so the master never sees a hang-up
/// while no client is attached; reads and writes are non-blocking.
#[derive(Debug)]
pub struct Pty {
    master: File,
    _slave: OwnedFd,
    path: PathBuf,
    pending: Vec<u8>,
    pending_off: usize,
    dropped: u64,
}

impl Pty {
    /// Opens a new pair.
    ///
    /// # Errors
    ///
    /// The operating system's error when no pseudo-terminal can be opened.
    pub fn open() -> std::io::Result<Self> {
        let pair = openpty(None, None).map_err(std::io::Error::from)?;
        let mut t = tcgetattr(&pair.slave).map_err(std::io::Error::from)?;
        cfmakeraw(&mut t);
        tcsetattr(&pair.slave, SetArg::TCSANOW, &t).map_err(std::io::Error::from)?;
        let path = nix::unistd::ttyname(&pair.slave).map_err(std::io::Error::from)?;
        fcntl(&pair.master, FcntlArg::F_SETFL(OFlag::O_NONBLOCK)).map_err(std::io::Error::from)?;
        Ok(Self {
            master: File::from(pair.master),
            _slave: pair.slave,
            path,
            pending: Vec::with_capacity(64),
            pending_off: 0,
            dropped: 0,
        })
    }

    /// Path of the slave device.
    #[must_use]
    pub fn slave_path(&self) -> &std::path::Path {
        &self.path
    }

    /// Number of messages dropped because the non-blocking PTY buffer was full.
    #[must_use]
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Attempts to drain any partial tail left from a previous write; returns `Ok(true)`
    /// once the pending buffer is completely drained, `Ok(false)` if the PTY would block.
    fn flush_pending(&mut self) -> std::io::Result<bool> {
        while self.pending_off < self.pending.len() {
            match self.master.write(&self.pending[self.pending_off..]) {
                Ok(0) => return Ok(false),
                Ok(k) => self.pending_off += k,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => return Ok(false),
                Err(e) => return Err(e),
            }
        }
        self.pending.clear();
        self.pending_off = 0;
        Ok(true)
    }

    /// Writes the characters of one message without blocking. When the kernel PTY buffer
    /// is full (`WouldBlock`, e.g. no client is reading), the message is dropped and
    /// [`Pty::dropped`] is incremented instead of returning an error. If a partial write
    /// occurs, the remaining bytes of that message are held and completed before any new
    /// message is written so the stream stays frame-aligned.
    ///
    /// # Errors
    ///
    /// A write error other than `WouldBlock`.
    pub fn send(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        if bytes.is_empty() {
            return Ok(());
        }
        if !self.flush_pending()? {
            self.dropped = self.dropped.saturating_add(1);
            return Ok(());
        }
        loop {
            match self.master.write(bytes) {
                Ok(k) if k == bytes.len() => return Ok(()),
                Ok(0) => {
                    self.dropped = self.dropped.saturating_add(1);
                    return Ok(());
                }
                Ok(k) => {
                    self.pending.clear();
                    self.pending.extend_from_slice(&bytes[k..]);
                    self.pending_off = 0;
                    return Ok(());
                }
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    self.dropped = self.dropped.saturating_add(1);
                    return Ok(());
                }
                Err(e) => return Err(e),
            }
        }
    }

    /// Appends the characters available now to `buf`; returns their number.
    ///
    /// # Errors
    ///
    /// A read error other than "would block".
    pub fn receive(&mut self, buf: &mut Vec<u8>) -> std::io::Result<usize> {
        let mut chunk = [0u8; 256];
        let mut n = 0;
        loop {
            match self.master.read(&mut chunk) {
                Ok(0) => return Ok(n),
                Ok(k) => {
                    buf.extend_from_slice(&chunk[..k]);
                    n += k;
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => return Ok(n),
                Err(e) => return Err(e),
            }
        }
    }
}
