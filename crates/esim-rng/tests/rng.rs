//! Generator tests RN1–RN3 of the sensors design (Section 13.1).

use esim_rng::{Philox4x32, normal_pair, philox4x32_10, stream_id, uniform};

/// RN1: the published known-answer vectors of Philox4x32-10 (Random123 `kat_vectors`).
#[test]
fn rn1_known_answers() {
    assert_eq!(
        philox4x32_10([0; 4], [0; 2]),
        [0x6627e8d5, 0xe169c58d, 0xbc57ac4c, 0x9b00dbd8]
    );
    assert_eq!(
        philox4x32_10([u32::MAX; 4], [u32::MAX; 2]),
        [0x408f276d, 0x41c83b0e, 0xa20bc7c6, 0x6d5451fd]
    );
    assert_eq!(
        philox4x32_10(
            [0x243f6a88, 0x85a308d3, 0x13198a2e, 0x03707344],
            [0xa4093822, 0x299f31d0]
        ),
        [0xd16cfe09, 0x94fdcceb, 0x5001e420, 0x24126ea1]
    );
}

/// RN2: a consumer's draws depend only on seed, stream and tick, not on how many other
/// consumers draw in between (plant assembly A14).
#[test]
fn rn2_stream_independence() {
    let g = Philox4x32::new(42);
    let ect = stream_id("sensor.ect.noise");
    let alone: Vec<f64> = (0..=10_000).map(|k| g.normal(ect, k)).collect();
    let others: Vec<u64> = (0..20)
        .map(|i| stream_id(&format!("sensor.x{i}.noise")))
        .collect();
    let mut mixed = Vec::new();
    for k in 0..=10_000 {
        for &s in &others[..10] {
            std::hint::black_box(g.normal(s, k));
        }
        mixed.push(g.normal(ect, k));
        for &s in &others[10..] {
            std::hint::black_box(g.uniform(s, k));
        }
    }
    assert_eq!(alone, mixed);
    assert_ne!(
        stream_id("sensor.ect.noise"),
        stream_id("sensor.ect.noise#1")
    );
}

/// RN3: mean and variance of 10^6 normal draws within 4 standard errors of 0 and 1, and
/// uniform draws stay in (0, 1].
#[test]
fn rn3_normal_moments() {
    let g = Philox4x32::new(7);
    let s = stream_id("test.normal");
    let n = 1_000_000u64;
    let (mut sum, mut sum2) = (0.0, 0.0);
    for k in 0..n / 2 {
        let (a, b) = normal_pair(g.block(s, k));
        sum += a + b;
        sum2 += a * a + b * b;
    }
    let nf = n as f64;
    let mean = sum / nf;
    let var = sum2 / nf - mean * mean;
    assert!(mean.abs() < 4.0 / nf.sqrt(), "mean {mean}");
    // Standard error of the sample variance of a normal: sqrt(2/n).
    assert!(
        (var - 1.0).abs() < 4.0 * (2.0 / nf).sqrt(),
        "variance {var}"
    );
    assert_eq!(uniform(0, 0), 1.0 / 9_007_199_254_740_992.0);
    assert_eq!(uniform(u32::MAX, u32::MAX), 1.0);
}
