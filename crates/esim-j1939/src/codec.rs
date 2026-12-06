//! Parameter encoding (sensors design, Section 7.3), DTC bytes and diagnostic payloads
//! (Section 7.6).

use crate::layout::{ParamLayout, Unit};
pub use crate::wire::{dtc_bytes, lamp_byte, raw_max};

/// The state of one encoded parameter, as logged in `datalink_spn`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncodeState {
    /// Encoded from the value.
    Valid = 0,
    /// The raw value was outside `[0, raw_max]` and was clamped.
    Clamped = 1,
    /// The error indicator was sent.
    Error = 2,
    /// The not-available pattern was sent.
    NotAvailable = 3,
}

/// Converts an SI value to the J1939 unit of a layout (Section 7.3 rule 6). `rho_fuel`
/// (kg/m^3) is unused here: the controller publishes the fuel rate as a volume flow
/// (m^3/s), computed with its density (Q32).
#[must_use]
pub fn to_j1939_unit(si: f64, unit: Unit) -> f64 {
    match unit {
        Unit::Rpm => si * 60.0 / (2.0 * std::f64::consts::PI),
        Unit::DegC => si - 273.15,
        Unit::KPa => si / 1000.0,
        Unit::MPa => si / 1.0e6,
        Unit::Percent => si * 100.0,
        Unit::LitrePerHour => si * 3.6e6,
        Unit::Litre => si * 1000.0,
        Unit::Hour => si / 3600.0,
        Unit::Volt | Unit::NewtonMetre | Unit::Rev | Unit::State => si,
    }
}

/// Writes the raw value of a `bits`-bit field starting at 1-based `byte`, 1-based `bit`
/// into `out`, least significant byte first; other bits untouched.
fn put_bits(out: &mut [u8], byte: u16, bit: u8, bits: u8, raw: u64) {
    if byte == 0 || bit == 0 {
        return;
    }
    let start = (usize::from(byte) - 1) * 8 + usize::from(bit) - 1;
    for i in 0..usize::from(bits.min(64)) {
        let pos = start + i;
        let (b, k) = (pos / 8, pos % 8);
        if b >= out.len() {
            break;
        }
        if (raw >> i) & 1 == 1 {
            out[b] |= 1 << k;
        } else {
            out[b] &= !(1 << k);
        }
    }
}

/// Encodes one parameter of value `x` (J1939 unit) into the payload `out` (Section 7.3):
/// not available = all ones; error = most significant byte `FE`, the others `00` (fields
/// under a byte: all ones less one); valid = `floor((x − o)/r + 0.5)` clamped to
/// `[0, raw_max]`. A `NaN` value is encoded as the error indicator. Returns the raw value
/// written (for error and not available, the pattern) and the state.
pub fn encode_param(
    p: &ParamLayout,
    x: f64,
    available: bool,
    error: bool,
    out: &mut [u8],
) -> (u64, EncodeState) {
    let bits = p.bits;
    let ones = if bits >= 64 {
        u64::MAX
    } else {
        (1u64 << bits) - 1
    };
    if !available {
        put_bits(out, p.byte, p.bit, bits, ones);
        return (ones, EncodeState::NotAvailable);
    }
    let error_pattern = if bits >= 8 {
        0xFEu64 << (bits.min(64) - 8)
    } else {
        ones.saturating_sub(1)
    };
    if error || x.is_nan() {
        put_bits(out, p.byte, p.bit, bits, error_pattern);
        return (error_pattern, EncodeState::Error);
    }
    let r = libm::floor((x - p.offset) / p.resolution + 0.5);
    if r.is_nan() {
        put_bits(out, p.byte, p.bit, bits, error_pattern);
        return (error_pattern, EncodeState::Error);
    }
    let max = raw_max(bits);
    let (raw, state) = if r < 0.0 {
        (0, EncodeState::Clamped)
    } else if r > max as f64 {
        (max, EncodeState::Clamped)
    } else {
        (r as u64, EncodeState::Valid)
    };
    put_bits(out, p.byte, p.bit, bits, raw);
    (raw, state)
}
