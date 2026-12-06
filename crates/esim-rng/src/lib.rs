//! Counter-based random numbers for the simulator (sensors design, Section 4.8).
//!
//! The generator is Philox4x32-10 [Salmon et al. 2011, Random123], with the multipliers
//! `0xD2511F53`, `0xCD9E8D57` and the key increments `0x9E3779B9`, `0xBB67AE85` of the
//! reference implementation. A draw is a pure function of the run seed (the key), the
//! consumer's stream id and a counter (normally the tick), so no draw depends on the order
//! of calls or on which other consumers exist.
//!
//! The counter of a block is `(counter low, counter high, stream low, stream high)`; the
//! stream id is the first 8 bytes (little-endian) of SHA-256 over the consumer's UTF-8 id
//! (`sensor.ect.noise`, `wiring.map.intermittent`, `j1939.65262.jitter`). A consumer
//! needing more than four words per counter uses sub-ids (`sensor.ect.noise#1`).

#![forbid(unsafe_code)]

use sha2::{Digest, Sha256};

const M0: u32 = 0xD251_1F53;
const M1: u32 = 0xCD9E_8D57;
const W0: u32 = 0x9E37_79B9;
const W1: u32 = 0xBB67_AE85;

/// The raw Philox4x32-10 bijection: ten rounds on `ctr` with `key`, as the reference
/// implementation's `philox4x32(ctr, key)`.
#[must_use]
pub fn philox4x32_10(ctr: [u32; 4], key: [u32; 2]) -> [u32; 4] {
    let mut c = ctr;
    let mut k = key;
    for round in 0..10 {
        if round > 0 {
            k[0] = k[0].wrapping_add(W0);
            k[1] = k[1].wrapping_add(W1);
        }
        let p0 = u64::from(M0) * u64::from(c[0]);
        let p1 = u64::from(M1) * u64::from(c[2]);
        let (hi0, lo0) = ((p0 >> 32) as u32, p0 as u32);
        let (hi1, lo1) = ((p1 >> 32) as u32, p1 as u32);
        c = [hi1 ^ c[1] ^ k[0], lo1, hi0 ^ c[3] ^ k[1], lo0];
    }
    c
}

/// A generator keyed by the run seed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Philox4x32 {
    key: [u32; 2],
}

impl Philox4x32 {
    /// The generator of run seed `seed` (64 bits as two words, low word first).
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Self {
            key: [seed as u32, (seed >> 32) as u32],
        }
    }

    /// The four words of `stream` at `counter` (normally the tick): ten rounds on the
    /// counter `(counter low, counter high, stream low, stream high)`.
    #[must_use]
    pub fn block(&self, stream: u64, counter: u64) -> [u32; 4] {
        philox4x32_10(
            [
                counter as u32,
                (counter >> 32) as u32,
                stream as u32,
                (stream >> 32) as u32,
            ],
            self.key,
        )
    }

    /// A uniform draw in (0, 1] from the first two words of the block.
    #[must_use]
    pub fn uniform(&self, stream: u64, counter: u64) -> f64 {
        let b = self.block(stream, counter);
        uniform(b[0], b[1])
    }

    /// The first standard normal of the block's Box–Muller pair.
    #[must_use]
    pub fn normal(&self, stream: u64, counter: u64) -> f64 {
        normal_pair(self.block(stream, counter)).0
    }
}

/// The stream id of a consumer: the first 8 bytes of SHA-256 over its UTF-8 id, read
/// little-endian.
#[must_use]
pub fn stream_id(consumer: &str) -> u64 {
    let d = Sha256::digest(consumer.as_bytes());
    let mut b = [0u8; 8];
    b.copy_from_slice(&d[..8]);
    u64::from_le_bytes(b)
}

/// A uniform double in (0, 1] from two words: `((hi >> 5) 2^26 + (lo >> 6) + 1) 2^-53`.
#[must_use]
pub fn uniform(w_hi: u32, w_lo: u32) -> f64 {
    let m = (u64::from(w_hi >> 5) << 26) + u64::from(w_lo >> 6) + 1;
    m as f64 * (1.0 / 9_007_199_254_740_992.0)
}

/// Two independent standard normals by Box–Muller: `u1` from words 0–1, `u2` from words
/// 2–3, `z0 = sqrt(-2 ln u1) cos(2π u2)`, `z1 = sqrt(-2 ln u1) sin(2π u2)` (`libm`).
#[must_use]
pub fn normal_pair(block: [u32; 4]) -> (f64, f64) {
    let u1 = uniform(block[0], block[1]);
    let u2 = uniform(block[2], block[3]);
    let r = (-2.0 * libm::log(u1)).sqrt();
    let a = 2.0 * std::f64::consts::PI * u2;
    (r * libm::cos(a), r * libm::sin(a))
}
