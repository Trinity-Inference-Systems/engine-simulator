//! Property-based tests for `esim-j1587`: 8-bit modular checksum integrity (single-byte
//! error detection), PID framing round-trip, and fuzz resilience of `split_stream`.

use esim_j1587::{CodecError, Message, checksum, parse_log_line, split_stream};
use proptest::prelude::*;

proptest! {
    #[test]
    fn checksum_sums_to_zero_and_detects_every_single_byte_corruption(
        mid in 128u8..=255,
        payload in prop::collection::vec(any::<u8>(), 0..=18),
        corrupt_idx_raw in any::<usize>(),
        delta in 1u8..=255,
    ) {
        let mut wire = Vec::with_capacity(payload.len() + 2);
        wire.push(mid);
        wire.extend_from_slice(&payload);
        let csum = checksum(&wire);
        wire.push(csum);

        prop_assert_eq!(wire.iter().fold(0u8, |a, &b| a.wrapping_add(b)), 0);
        let parsed = Message::parse(&wire).expect("valid message");
        prop_assert_eq!(parsed.mid(), mid);
        prop_assert_eq!(parsed.data(), payload.as_slice());

        let idx = corrupt_idx_raw % wire.len();
        wire[idx] = wire[idx].wrapping_add(delta);
        prop_assert_eq!(Message::parse(&wire), Err(CodecError::Checksum));
    }

    #[test]
    fn message_push_and_parse_round_trip_fixed_and_variable_pids(
        mid in 128u8..=255,
        pid1 in 0u16..128,
        b1 in any::<u8>(),
        pid2 in 128u16..192,
        b2 in any::<[u8; 2]>(),
        pid3 in 192u16..254,
        var_data in prop::collection::vec(any::<u8>(), 0..=6),
    ) {
        let mut msg = Message::new(mid);
        msg.push(pid1, &[b1]).unwrap();
        msg.push(pid2, &b2).unwrap();
        msg.push(pid3, &var_data).unwrap();

        let wire = msg.bytes();
        let parsed = Message::parse(&wire).unwrap();
        let params: Vec<_> = parsed.params().collect::<Result<Vec<_>, _>>().unwrap();
        prop_assert_eq!(params.len(), 3);
        prop_assert_eq!(params[0].pid, pid1);
        prop_assert_eq!(params[0].data, &[b1]);
        prop_assert_eq!(params[1].pid, pid2);
        prop_assert_eq!(params[1].data, &b2);
        prop_assert_eq!(params[2].pid, pid3);
        prop_assert_eq!(params[2].data, var_data.as_slice());
    }

    #[test]
    fn split_stream_never_panics_on_arbitrary_bytes(stream in prop::collection::vec(any::<u8>(), 0..128)) {
        let (msgs, consumed) = split_stream(&stream);
        prop_assert!(consumed <= stream.len());
        for m in msgs {
            prop_assert!(m.mid() >= 128);
            prop_assert!(m.bytes().len() <= esim_j1587::MAX_MESSAGE);
        }
    }

    #[test]
    fn parse_log_line_never_panics_on_arbitrary_utf8(s in "\\PC{0,64}") {
        if let Some((t, _)) = parse_log_line(&s) {
            prop_assert!(t.is_finite() && t >= 0.0);
        }
    }
}
