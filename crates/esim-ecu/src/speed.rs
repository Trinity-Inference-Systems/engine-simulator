//! Engine speed and wheel diagnostics from tooth-edge timestamps (sensors design, Sections
//! 4.7, 5.1, 5.3; Q14).
//!
//! The crank speed is `2π / (t_last − t_first)` over the edges of the last full revolution
//! (the same tooth one revolution earlier), updated at each edge. A tooth period more than
//! 2.5 times the mean of the last eight periods is the gap of the missing teeth. The pump
//! wheel's extra notch is the edge whose period is under 0.75 of the previous one.

use std::f64::consts::PI;

const RING: usize = 64;

/// A ring of edge timestamps (µs).
#[derive(Clone, Copy, Debug)]
struct Ring {
    t: [u64; RING],
    n: u64,
}

impl Ring {
    fn new() -> Self {
        Self { t: [0; RING], n: 0 }
    }
    fn push(&mut self, t: u64) {
        self.t[(self.n % RING as u64) as usize] = t;
        self.n += 1;
    }
    /// The edge `back` edges before the last (0 = last).
    fn back(&self, back: usize) -> Option<u64> {
        if (back as u64) < self.n && back < RING {
            Some(self.t[((self.n - 1 - back as u64) % RING as u64) as usize])
        } else {
            None
        }
    }
}

/// One wheel's edge processing.
#[derive(Clone, Copy, Debug)]
pub struct Wheel {
    ring: Ring,
    edges_per_rev: usize,
    /// Edges since the last marker (gap or extra notch); monotonic until the next marker.
    pub since_marker: usize,
    /// Edges since the last marker or missing-marker wrap (for missing-marker counting).
    since_expected: usize,
    /// Timestamp of the last accepted marker (µs).
    last_marker_t: Option<u64>,
    /// Last clean revolution period between markers (µs), for rejecting premature noise markers.
    rev_period_us: Option<u64>,
    /// Whether a marker has been seen.
    pub synced: bool,
    /// Consecutive revolutions without the marker where expected.
    pub missing_marker_revs: u32,
    /// The last revolution had more than 3 extra edges.
    pub extra_edges: bool,
    /// Edges of the other wheel since this wheel's last edge.
    pub other_edges_since: usize,
    pump: bool,
}

impl Wheel {
    /// A crank wheel (`pump` false) or pump wheel with `edges_per_rev` edges per
    /// revolution of the wheel.
    #[must_use]
    pub fn new(edges_per_rev: usize, pump: bool) -> Self {
        Self {
            ring: Ring::new(),
            edges_per_rev: edges_per_rev.max(1),
            since_marker: 0,
            since_expected: 0,
            last_marker_t: None,
            rev_period_us: None,
            synced: false,
            missing_marker_revs: 0,
            extra_edges: false,
            other_edges_since: 0,
            pump,
        }
    }

    /// Processes one edge at `t` (µs); returns whether it is the wheel's marker.
    pub fn edge(&mut self, t: u64) -> bool {
        let prev = self.ring.back(0);
        let prev2 = self.ring.back(1);
        self.ring.push(t);
        self.other_edges_since = 0;
        let (Some(p1), Some(p2)) = (prev, prev2) else {
            return false;
        };
        let stale_rev = self
            .last_marker_t
            .zip(self.rev_period_us)
            .is_some_and(|(t0, per)| t.saturating_sub(t0) > per.saturating_mul(4));
        let interval = t.saturating_sub(p1) as f64;
        let raw_marker = if self.pump {
            let before = p1.saturating_sub(p2) as f64;
            let notches = self.edges_per_rev.saturating_sub(1).max(1) as f64;
            let min_before = if stale_rev {
                0.0
            } else {
                self.rev_period_us
                    .map_or(0.0, |per| 0.5 * (per as f64) / notches)
            };
            before > 0.0 && before >= min_before && interval < 0.75 * before
        } else {
            // Use an upper-quartile (6th of 8) tooth period so bursts of short noise
            // intervals cannot drag the reference period down and turn normal teeth into
            // false gap markers, while a single prior gap sits at index 7.
            let mut periods = [0u64; 8];
            let mut n = 0usize;
            for j in 0..8 {
                if let (Some(a), Some(b)) = (self.ring.back(j + 1), self.ring.back(j + 2)) {
                    periods[n] = a.saturating_sub(b);
                    n += 1;
                } else {
                    break;
                }
            }
            periods[..n].sort_unstable();
            let ref_period = if n > 0 {
                periods[(n * 2) / 3] as f64
            } else {
                p1.saturating_sub(p2) as f64
            };
            ref_period > 0.0 && interval > 2.5 * ref_period
        };
        // Once synchronised, ignore premature marker triggers well short of a full
        // revolution (by both edge count and revolution time) so noise bursts mid-revolution
        // cannot reset `since_marker` before extra edges are counted.
        let time_ok = match (self.last_marker_t, self.rev_period_us) {
            (Some(t0), Some(per)) => t.saturating_sub(t0) >= (per * 7) / 10,
            _ => true,
        };
        let marker = raw_marker
            && (!self.synced
                || (self.since_marker + 1 >= self.edges_per_rev.saturating_sub(1) && time_ok));
        if marker {
            if self.synced {
                // Total edges in the completed revolution = non-marker edges + this marker.
                let extra = self.since_marker + 1 > self.edges_per_rev + 3;
                if !extra
                    && self.missing_marker_revs == 0
                    && let Some(t0) = self.last_marker_t
                {
                    let dt = t.saturating_sub(t0);
                    if dt > 0 {
                        self.rev_period_us = Some(dt);
                    }
                }
                self.extra_edges = extra;
                self.missing_marker_revs = 0;
            }
            self.last_marker_t = Some(t);
            self.synced = true;
            self.since_marker = 0;
            self.since_expected = 0;
        } else {
            self.since_marker += 1;
            self.since_expected += 1;
            if self.synced && self.since_expected > self.edges_per_rev + 3 {
                self.missing_marker_revs += 1;
                self.since_expected = 0;
            }
        }
        marker
    }

    /// Wheel speed (rad/s of the wheel) over the last revolution's edges at time `now`
    /// (µs), bounded by the time since the last edge (at most `max_gap_rad` per elapsed
    /// time); 0 before a full revolution.
    #[must_use]
    pub fn speed(&self, now: u64, max_gap_rad: f64) -> f64 {
        let (Some(last), Some(first)) = (self.ring.back(0), self.ring.back(self.edges_per_rev))
        else {
            return 0.0;
        };
        let span = last.saturating_sub(first);
        if span == 0 {
            return 0.0;
        }
        let w = 2.0 * PI / (span as f64 * 1e-6);
        let elapsed = now.saturating_sub(last) as f64 * 1e-6;
        if elapsed > 0.0 {
            w.min(max_gap_rad / elapsed)
        } else {
            w
        }
    }

    /// Whether a full revolution of edges has been seen (the speed is defined).
    #[must_use]
    pub fn valid(&self) -> bool {
        self.ring.n > self.edges_per_rev as u64
    }

    /// Timestamp of the last edge (µs).
    #[must_use]
    pub fn last(&self) -> Option<u64> {
        self.ring.back(0)
    }

    /// The period before the last edge (µs).
    #[must_use]
    pub fn last_period(&self) -> Option<u64> {
        Some(self.ring.back(0)?.saturating_sub(self.ring.back(1)?))
    }
}

/// Crank-segment accelerations from the tooth edges (crank-angle design, Section 7.3):
/// over the 176 degrees from the first tooth at or after each firing top dead centre, the
/// expansion stroke of the cylinder that fired there, the speed over its last tooth
/// spacings less the speed over its first three. The revolution of the cycle comes from
/// the pump wheel's extra notch, which falls in the first revolution. After each complete
/// cycle the four accelerations are reported relative to the cycle's mean speed and less
/// their mean: a misfiring or weak cylinder decelerates the crank in its own segment.
#[derive(Clone, Copy, Debug, Default)]
pub struct Segments {
    /// Revolution of the cycle (0 or 1) once known.
    rev: Option<u8>,
    /// Per firing slot: window start, third tooth after it, start of the end interval.
    marks: [[Option<u64>; 3]; 4],
    /// Per slot: speed change over the window (rad/s) and mean speed (rad/s).
    accel: [(f64, f64); 4],
    /// Slots completed in the current cycle.
    done: [bool; 4],
    /// Relative accelerations of the last complete cycle, by firing slot.
    dev: [f64; 4],
    /// Whether a complete cycle has been measured.
    ready: bool,
}

impl Segments {
    /// Processes a crank tooth with index `index` since the gap (0 is the first tooth
    /// after the gap) at `t` (µs), `step_rad` the tooth spacing, `teeth` the teeth and
    /// `positions` the tooth positions per revolution (the gap's missing teeth included).
    pub fn tooth(&mut self, index: usize, t: u64, step_rad: f64, teeth: usize, positions: usize) {
        let Some(rev) = self.rev else {
            return;
        };
        let n = positions / 2;
        if positions < 12 || teeth <= n + 3 || teeth > positions {
            return;
        }
        let rev = if index == 0 {
            let r = 1 - rev;
            self.rev = Some(r);
            r
        } else {
            rev
        };
        let r = usize::from(rev);
        if index == 0 {
            // Closes the slot opened at tooth n (180 deg) of the previous revolution; its
            // end interval runs from the last tooth before the gap across the missing teeth.
            let slot = if r == 0 { 3 } else { 1 };
            let span = positions.saturating_sub(n) as f64;
            let end = positions.saturating_sub(teeth - 1) as f64;
            self.close(slot, t, step_rad, span, end);
            if r == 0 && self.done.iter().all(|&d| d) {
                let mean_w = self.accel.iter().map(|a| a.1).sum::<f64>() / 4.0;
                let mean_a = self.accel.iter().map(|a| a.0).sum::<f64>() / 4.0;
                if mean_w > 0.0 && mean_w.is_finite() {
                    for (d, a) in self.dev.iter_mut().zip(&self.accel) {
                        *d = (a.0 - mean_a) / mean_w;
                    }
                    self.ready = true;
                }
                self.done = [false; 4];
            }
            self.marks[2 * r] = [Some(t), None, None];
        } else if index == 3 {
            self.marks[2 * r][1] = Some(t);
        } else if index == n - 3 {
            self.marks[2 * r][2] = Some(t);
        } else if index == n {
            // Closes the first half-revolution slot and symmetrically opens the second at
            // 180 deg (firing TDC of the next cylinder in firing order).
            self.close(2 * r, t, step_rad, n as f64, 3.0);
            self.marks[2 * r + 1] = [Some(t), None, None];
        } else if index == n + 3 {
            self.marks[2 * r + 1][1] = Some(t);
        } else if index == teeth - 1 {
            self.marks[2 * r + 1][2] = Some(t);
        }
    }

    /// Closes `slot` at `t`: the window spans `span` tooth spacings and its end interval
    /// `end` spacings.
    fn close(&mut self, slot: usize, t: u64, step_rad: f64, span: f64, end: f64) {
        let [Some(t0), Some(t3), Some(te)] = self.marks[slot] else {
            return;
        };
        self.marks[slot] = [None; 3];
        if !(t > te && te > t3 && t3 > t0) {
            return;
        }
        let w = |a: f64, dt_us: u64| a * step_rad / (dt_us as f64 * 1e-6);
        let w_start = w(3.0, t3 - t0);
        let w_end = w(end, t - te);
        self.accel[slot] = (w_end - w_start, w(span, t - t0));
        self.done[slot] = true;
    }

    /// The pump wheel's extra notch: the crank is in the first revolution of the cycle.
    pub fn cycle_reference(&mut self) {
        if self.rev != Some(0) {
            *self = Self {
                rev: Some(0),
                ..Self::default()
            };
        }
    }

    /// Loss of crank synchronisation.
    pub fn lose_sync(&mut self) {
        *self = Self::default();
    }

    /// Relative segment accelerations of the last complete cycle by firing slot (the
    /// cylinders in firing order), and whether one has been measured.
    #[must_use]
    pub fn deviations(&self) -> ([f64; 4], bool) {
        (self.dev, self.ready)
    }
}
