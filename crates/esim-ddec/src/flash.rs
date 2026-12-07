//! Flash codes (DDEC IV, Diagnostic Request Switch): while the switch is held with the
//! engine stopped or idling, the SEL flashes the active codes, most recent first, and the
//! CEL the inactive codes in numerical order; each code is its two digits as flash
//! counts, a short pause between the digits and a long pause between codes
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.289]. The flash length
//! is assumption DQ7.

/// A lamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lamp {
    /// Stop Engine Light (red).
    Sel,
    /// Check Engine Light (yellow).
    Cel,
}

/// The lamp sequence of one pass through the codes.
#[derive(Clone, Debug, PartialEq)]
pub struct FlashPlan {
    /// Lamp-on intervals `(lamp, start, end)` (s from the start of the pass).
    pub on: Vec<(Lamp, f64, f64)>,
    /// Length of one pass (s); the pass repeats.
    pub period_s: f64,
}

impl FlashPlan {
    /// The pass for `active` (most recent first) and `inactive` (any order; flashed in
    /// numerical order) flash codes, with timing `[on, off, digit pause, code pause]` (s).
    /// When both lists are empty, flashes code 25 ("No active or inactive codes") on the
    /// SEL [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.393].
    #[must_use]
    pub fn new(active: &[u8], inactive: &[u8], timing: [f64; 4]) -> Self {
        let non_neg = |x: f64| if x.is_finite() { x.max(0.0) } else { 0.0 };
        let on = non_neg(timing[0]);
        let off = non_neg(timing[1]);
        let digit = non_neg(timing[2]);
        let code = non_neg(timing[3]);
        let mut active_dedup = Vec::with_capacity(active.len());
        for &c in active {
            if !active_dedup.contains(&c) {
                active_dedup.push(c);
            }
        }
        let mut inactive = inactive.to_vec();
        inactive.sort_unstable();
        inactive.dedup();
        if active_dedup.is_empty() && inactive.is_empty() {
            active_dedup.push(25);
        }
        let mut t = 0.0;
        let mut out = Vec::new();
        let codes = active_dedup
            .iter()
            .map(|&c| (Lamp::Sel, c))
            .chain(inactive.iter().map(|&c| (Lamp::Cel, c)));
        for (lamp, c) in codes {
            let mut last_flashed = false;
            for (i, d) in [c / 10, c % 10].into_iter().enumerate() {
                if i == 1 {
                    // The digit pause replaces the last off time when the tens digit flashed.
                    t += if last_flashed {
                        (digit - off).max(0.0)
                    } else {
                        digit
                    };
                }
                last_flashed = d > 0;
                for _ in 0..d {
                    out.push((lamp, t, t + on));
                    t += on + off;
                }
            }
            t += if last_flashed {
                (code - off).max(0.0)
            } else {
                code
            };
        }
        Self {
            on: out,
            period_s: t,
        }
    }

    /// The lamp states (SEL, CEL) at `t_s` (s) from the start of flashing.
    #[must_use]
    pub fn lamps(&self, t_s: f64) -> (bool, bool) {
        if !self.period_s.is_finite() || self.period_s <= 0.0 || !t_s.is_finite() {
            return (false, false);
        }
        let tau = t_s.rem_euclid(self.period_s);
        let mut sel = false;
        let mut cel = false;
        for &(l, a, b) in &self.on {
            if tau >= a && tau < b {
                match l {
                    Lamp::Sel => sel = true,
                    Lamp::Cel => cel = true,
                }
            }
        }
        (sel, cel)
    }
}
