//! Live bus on Linux SocketCAN (sensors design, Section 9).
//!
//! The simulator opens an existing interface (normally `vcan0`; creating it needs network
//! administration rights) with one raw socket shared by a receive thread and a transmit
//! thread; `CAN_RAW_RECV_OWN_MSGS` stays off, so the simulator never receives its own
//! frames. Pacing happens only here:
//!
//! - [`LiveBus::wait_tick`] waits until wall time reaches `T0 + k Δt` (absolute deadlines,
//!   no accumulated sleep), so the simulation never runs ahead of wall time;
//! - the receive thread stamps each frame upon receipt with monotonic wall time as an
//!   offset from `T0`; [`LiveBus::drain_rx`] delivers, at tick `k`, every frame that
//!   arrived by the start of the tick, and journals it in candump format with the tick's
//!   time;
//! - the transmit thread holds each frame until wall time reaches `T0 + t_end` (its
//!   simulated end time) and writes it.
//!
//! Lateness of tick starts and frame writes is measured; it never changes results, only
//! the timing clients observe.
//!
//! # Waiting on a general-purpose kernel
//!
//! A sleeping thread is woken by the kernel's timer and then waits for a CPU; under
//! ordinary background load that wake-up occasionally takes longer than a tick. Both
//! waits therefore sleep only until [`SPIN_MARGIN`] before the deadline and spin, reading
//! the monotonic clock, for the rest: a late wake-up inside the margin costs nothing, and
//! the thread spends at most the margin per deadline on the CPU, which keeps it a light
//! task the scheduler favours on wake-up. Where the process may use real-time scheduling
//! (a nonzero `RLIMIT_RTPRIO`, or `CAP_SYS_NICE`), the operator can start the run under
//! `chrt --fifo`; the waits need no change for it, and nothing here asks for it, so a run
//! without that permission behaves the same.

#![forbid(unsafe_code)]

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use esim_j1939::{CanFrame, candump_line};
use socketcan::{CanSocket, EmbeddedFrame, ExtendedId, Socket, StandardId};

/// How long before a deadline a wait stops sleeping and starts spinning: a few times
/// the kernel's default timer slack (50 µs) plus a typical wake-up delay under load.
pub const SPIN_MARGIN: Duration = Duration::from_micros(300);

/// Waits until the monotonic clock reaches `deadline`: sleeps until [`SPIN_MARGIN`]
/// before it, then spins. Returns at once for a deadline already passed.
pub fn wait_until(deadline: Instant) {
    let now = Instant::now();
    if deadline <= now {
        return;
    }
    let left = deadline - now;
    if left > SPIN_MARGIN {
        std::thread::sleep(left - SPIN_MARGIN);
    }
    while Instant::now() < deadline {
        std::hint::spin_loop();
    }
}

/// Lateness statistics of a real-time run (ns).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Lateness {
    /// Samples.
    pub n: u64,
    /// Median (ns).
    pub p50_ns: u64,
    /// 99th percentile (ns).
    pub p99_ns: u64,
    /// Maximum (ns).
    pub max_ns: u64,
    /// Samples later than 1 ms.
    pub over_1ms: u64,
}

/// Linear buckets covering `0..128 ns` at 1 ns resolution.
const HIST_LINEAR: usize = 128;
/// Sub-buckets per power-of-2 octave (`64` -> <= 0.78% midpoint relative error).
const HIST_SUB: usize = 64;
/// Number of power-of-2 octaves covering `128..=u64::MAX` (`msb` 7..=63).
const HIST_OCTAVES: usize = 57;
/// Total fixed bucket count (`3776 * 8 = 30,208` bytes).
const HIST_BUCKETS: usize = HIST_LINEAR + HIST_OCTAVES * HIST_SUB;

/// O(1)-memory streaming lateness tracker using a fixed log-linear histogram.
///
/// Tracks exact sample count `n`, exact `min_ns`/`max_ns`, and exact `over_1ms` count,
/// while bounding memory strictly to ~30 KiB regardless of run duration and performing
/// zero heap allocations per sample.
struct LatenessTracker {
    buckets: Box<[u64]>,
    n: u64,
    min_ns: u64,
    max_ns: u64,
    over_1ms: u64,
}

impl LatenessTracker {
    fn new() -> Self {
        Self {
            buckets: vec![0u64; HIST_BUCKETS].into_boxed_slice(),
            n: 0,
            min_ns: u64::MAX,
            max_ns: 0,
            over_1ms: 0,
        }
    }

    fn bucket_of(ns: u64) -> usize {
        if ns < HIST_LINEAR as u64 {
            ns as usize
        } else {
            let msb = 63 - ns.leading_zeros() as usize; // 7..=63
            let octave = msb - 7; // 0..=56
            let shift = msb - 6; // 1..=57
            let sub = ((ns >> shift) & (HIST_SUB as u64 - 1)) as usize;
            HIST_LINEAR + octave * HIST_SUB + sub
        }
    }

    fn bucket_midpoint(idx: usize) -> u64 {
        if idx < HIST_LINEAR {
            idx as u64
        } else {
            let rel = idx - HIST_LINEAR;
            let octave = rel / HIST_SUB;
            let sub = rel % HIST_SUB;
            let shift = octave + 1;
            let lo = ((HIST_SUB + sub) as u64) << shift;
            let half_step = 1u64 << (shift - 1);
            lo.saturating_add(half_step)
        }
    }

    fn record(&mut self, ns: u64) {
        let idx = Self::bucket_of(ns);
        self.buckets[idx] = self.buckets[idx].saturating_add(1);
        self.n = self.n.saturating_add(1);
        if ns < self.min_ns {
            self.min_ns = ns;
        }
        if ns > self.max_ns {
            self.max_ns = ns;
        }
        if ns > 1_000_000 {
            self.over_1ms = self.over_1ms.saturating_add(1);
        }
    }

    fn quantile(&self, p: f64) -> u64 {
        if self.n == 0 {
            return 0;
        }
        let target = ((self.n - 1) as f64 * p).round() as u64;
        let mut acc = 0u64;
        for (idx, &count) in self.buckets.iter().enumerate() {
            if count == 0 {
                continue;
            }
            acc = acc.saturating_add(count);
            if acc > target {
                return Self::bucket_midpoint(idx).clamp(self.min_ns, self.max_ns);
            }
        }
        self.max_ns
    }

    fn finish(&self) -> Lateness {
        if self.n == 0 {
            return Lateness::default();
        }
        Lateness {
            n: self.n,
            p50_ns: self.quantile(0.5),
            p99_ns: self.quantile(0.99),
            max_ns: self.max_ns,
            over_1ms: self.over_1ms,
        }
    }
}

/// Linux `ENOBUFS` errno (transient kernel socket buffer exhaustion under burst).
const LINUX_ENOBUFS: i32 = 105;

/// A bus error.
#[derive(Debug)]
pub enum BusError {
    /// Socket or file error.
    Io(String),
}

impl std::fmt::Display for BusError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "live bus: {e}"),
        }
    }
}

impl std::error::Error for BusError {}

impl From<std::io::Error> for BusError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e.to_string())
    }
}

/// The live bus of a real-time run.
pub struct LiveBus {
    t0: Instant,
    rx: Receiver<(u64, CanFrame)>,
    pending: Vec<(u64, CanFrame)>,
    tx: Option<Sender<(u64, CanFrame)>>,
    stop: Arc<AtomicBool>,
    rx_err: Arc<Mutex<Option<String>>>,
    tx_drops: Arc<AtomicU64>,
    rx_thread: Option<JoinHandle<()>>,
    tx_thread: Option<JoinHandle<Lateness>>,
    journal: BufWriter<File>,
    iface_name: String,
    tick_lateness: LatenessTracker,
    line: String,
}

impl LiveBus {
    /// Opens `iface`, creates the receive journal at `journal` with the logical interface
    /// name `logical` (`esim0`), and starts the pacing clock `T0` and I/O threads.
    ///
    /// # Errors
    ///
    /// [`BusError::Io`] when the interface or the journal cannot be opened.
    pub fn open(iface: &str, journal: &Path, logical: &str) -> Result<Self, BusError> {
        let sock = CanSocket::open(iface).map_err(|e| BusError::Io(format!("{iface}: {e}")))?;
        sock.set_read_timeout(Duration::from_millis(50))?;
        // Create the journal file before spawning worker threads so a file-creation failure
        // never leaks background threads.
        let journal_file = File::create(journal)?;
        let sock = Arc::new(sock);
        let t0 = Instant::now();
        let stop = Arc::new(AtomicBool::new(false));
        let rx_err: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let tx_drops = Arc::new(AtomicU64::new(0));
        let (rx_send, rx) = channel();
        let rx_sock = Arc::clone(&sock);
        let rx_stop = Arc::clone(&stop);
        let rx_err_bg = Arc::clone(&rx_err);
        let rx_thread = std::thread::spawn(move || {
            while !rx_stop.load(Ordering::Acquire) {
                match rx_sock.read_frame() {
                    Ok(f) => {
                        if let socketcan::CanFrame::Data(d) = f {
                            let cf = match d.id() {
                                socketcan::Id::Extended(e) => {
                                    CanFrame::try_new(e.as_raw(), d.data())
                                }
                                socketcan::Id::Standard(s) => {
                                    CanFrame::try_new_standard(u32::from(s.as_raw()), d.data())
                                }
                            };
                            let Some(cf) = cf else {
                                continue;
                            };
                            let off =
                                Instant::now().saturating_duration_since(t0).as_nanos() as u64;
                            if rx_send.send((off, cf)).is_err() {
                                break;
                            }
                        }
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock
                                | std::io::ErrorKind::TimedOut
                                | std::io::ErrorKind::Interrupted
                        ) => {}
                    Err(e) if e.raw_os_error() == Some(LINUX_ENOBUFS) => {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    Err(e) => {
                        if let Ok(mut slot) = rx_err_bg.lock() {
                            *slot = Some(e.to_string());
                        }
                        break;
                    }
                }
            }
        });
        let (tx, tx_recv) = channel::<(u64, CanFrame)>();
        let tx_sock = Arc::clone(&sock);
        let tx_drops_bg = Arc::clone(&tx_drops);
        let tx_thread = std::thread::spawn(move || {
            let mut late = LatenessTracker::new();
            while let Ok((end_ns, f)) = tx_recv.recv() {
                let deadline = t0 + Duration::from_nanos(end_ns);
                wait_until(deadline);
                late.record(
                    Instant::now()
                        .saturating_duration_since(deadline)
                        .as_nanos() as u64,
                );
                let frame = if f.extended {
                    ExtendedId::new(f.id & 0x1FFF_FFFF)
                        .and_then(|id| socketcan::CanFrame::new(id, f.bytes()))
                } else {
                    StandardId::new((f.id & 0x7FF) as u16)
                        .and_then(|id| socketcan::CanFrame::new(id, f.bytes()))
                };
                match frame {
                    Some(frame) => {
                        if tx_sock.write_frame(&frame).is_err() {
                            tx_drops_bg.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    None => {
                        tx_drops_bg.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
            late.finish()
        });
        Ok(Self {
            t0,
            rx,
            pending: Vec::with_capacity(64),
            tx: Some(tx),
            stop,
            rx_err,
            tx_drops,
            rx_thread: Some(rx_thread),
            tx_thread: Some(tx_thread),
            journal: BufWriter::new(journal_file),
            iface_name: logical.to_string(),
            tick_lateness: LatenessTracker::new(),
            line: String::with_capacity(64),
        })
    }

    /// Number of transmit frames dropped due to socket write errors or closed channel.
    #[must_use]
    pub fn tx_drops(&self) -> u64 {
        self.tx_drops.load(Ordering::Relaxed)
    }

    fn check_rx_err(&self) -> Result<(), BusError> {
        if let Ok(slot) = self.rx_err.lock()
            && let Some(msg) = slot.as_deref()
        {
            return Err(BusError::Io(format!("rx socket error: {msg}")));
        }
        Ok(())
    }

    /// Waits until wall time reaches `T0 + k dt_ns`; returns the lateness of the tick
    /// start (ns).
    pub fn wait_tick(&mut self, k: u64, dt_ns: u64) -> u64 {
        let deadline = self.t0 + Duration::from_nanos(k.saturating_mul(dt_ns));
        wait_until(deadline);
        let late = Instant::now()
            .saturating_duration_since(deadline)
            .as_nanos() as u64;
        self.tick_lateness.record(late);
        late
    }

    /// Delivers into `out` (cleared first), in arrival order, every received frame that
    /// arrived by the start of tick `k`, and journals each with the tick's time.
    ///
    /// # Errors
    ///
    /// [`BusError::Io`] when the receive socket failed fatally or the journal cannot be
    /// written.
    pub fn drain_rx(
        &mut self,
        k: u64,
        dt_ns: u64,
        out: &mut Vec<CanFrame>,
    ) -> Result<(), BusError> {
        out.clear();
        self.check_rx_err()?;
        while let Ok(x) = self.rx.try_recv() {
            self.pending.push(x);
        }
        let start = k.saturating_mul(dt_ns);
        let mut i = 0;
        while i < self.pending.len() {
            if self.pending[i].0 <= start {
                let (_, f) = self.pending.remove(i);
                out.push(f);
                self.line.clear();
                candump_line(start, &self.iface_name, &f, &mut self.line);
                self.journal.write_all(self.line.as_bytes())?;
            } else {
                i += 1;
            }
        }
        Ok(())
    }

    /// Queues `frame` for writing at wall time `T0 + end_ns`.
    pub fn send(&mut self, end_ns: u64, frame: CanFrame) {
        match &self.tx {
            Some(tx) => {
                if tx.send((end_ns, frame)).is_err() {
                    self.tx_drops.fetch_add(1, Ordering::Relaxed);
                }
            }
            None => {
                self.tx_drops.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    fn shutdown(&mut self) -> Lateness {
        drop(self.tx.take());
        let writes = self
            .tx_thread
            .take()
            .and_then(|t| t.join().ok())
            .unwrap_or_default();
        self.stop.store(true, Ordering::Release);
        if let Some(t) = self.rx_thread.take() {
            let _ = t.join();
        }
        writes
    }

    /// Waits for the transmit queue to drain, stops the threads and returns the lateness
    /// of tick starts and frame writes.
    ///
    /// # Errors
    ///
    /// [`BusError::Io`] when the receive socket failed fatally or the journal cannot be
    /// flushed.
    pub fn finish(mut self) -> Result<(Lateness, Lateness), BusError> {
        let writes = self.shutdown();
        self.journal.flush()?;
        self.check_rx_err()?;
        Ok((self.tick_lateness.finish(), writes))
    }
}

impl Drop for LiveBus {
    fn drop(&mut self) {
        let _ = self.shutdown();
        let _ = self.journal.flush();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lateness_tracker_empty_and_constant() {
        let empty = LatenessTracker::new();
        assert_eq!(empty.finish(), Lateness::default());

        let mut constant = LatenessTracker::new();
        for _ in 0..1000 {
            constant.record(42_500);
        }
        let s = constant.finish();
        assert_eq!(s.n, 1000);
        assert_eq!(s.p50_ns, 42_500);
        assert_eq!(s.p99_ns, 42_500);
        assert_eq!(s.max_ns, 42_500);
        assert_eq!(s.over_1ms, 0);
    }

    #[test]
    fn lateness_tracker_bounded_memory_and_accurate_quantiles() {
        let mut tracker = LatenessTracker::new();
        let mut exact = Vec::with_capacity(200_000);
        for i in 0..200_000u64 {
            // Mix low-latency values with occasional >1ms spikes.
            let v = if i % 100 == 0 {
                1_000_001 + (i % 500_000)
            } else {
                (i * 13) % 800_000
            };
            tracker.record(v);
            exact.push(v);
        }
        // Strictly bounded bucket table (~30 KiB), never grows with n.
        assert_eq!(tracker.buckets.len(), HIST_BUCKETS);

        exact.sort_unstable();
        let exact_p50 = exact[((exact.len() - 1) as f64 * 0.5).round() as usize];
        let exact_p99 = exact[((exact.len() - 1) as f64 * 0.99).round() as usize];
        let exact_max = exact[exact.len() - 1];
        let exact_over = exact.iter().filter(|&&x| x > 1_000_000).count() as u64;

        let got = tracker.finish();
        assert_eq!(got.n, 200_000);
        assert_eq!(got.max_ns, exact_max);
        assert_eq!(got.over_1ms, exact_over);
        let rel_err = |a: u64, b: u64| a.abs_diff(b) as f64 / (b.max(1) as f64);
        assert!(
            rel_err(got.p50_ns, exact_p50) < 0.02,
            "p50 {} vs exact {}",
            got.p50_ns,
            exact_p50
        );
        assert!(
            rel_err(got.p99_ns, exact_p99) < 0.02,
            "p99 {} vs exact {}",
            got.p99_ns,
            exact_p99
        );
    }

    #[test]
    fn lateness_tracker_handles_extreme_boundaries() {
        let mut tracker = LatenessTracker::new();
        for v in [
            0u64,
            1,
            127,
            128,
            129,
            255,
            256,
            1_000_000,
            1_000_001,
            u64::MAX,
        ] {
            tracker.record(v);
        }
        let s = tracker.finish();
        assert_eq!(s.n, 10);
        assert_eq!(s.max_ns, u64::MAX);
        assert_eq!(s.over_1ms, 2);
        assert!(s.p50_ns <= s.p99_ns);
        assert!(s.p99_ns <= s.max_ns);
    }

    #[test]
    fn open_nonexistent_interface_fails_cleanly_without_spawning() {
        let dir = std::env::temp_dir().join(format!("esim-bus-test-{}", std::process::id()));
        let journal = dir.join("rx.log");
        let res = LiveBus::open("esim_nonexistent_can99", &journal, "esim0");
        assert!(res.is_err());
        // Journal file was not even created because socket open failed first.
        assert!(!journal.exists());
    }

    #[test]
    fn wait_until_past_deadline_returns_immediately() {
        let past = Instant::now() - Duration::from_millis(10);
        let start = Instant::now();
        wait_until(past);
        assert!(start.elapsed() < Duration::from_millis(50));
    }
}
