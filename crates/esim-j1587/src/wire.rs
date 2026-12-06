//! Pure SAE J1587 / J1708 wire primitives (no external or crate dependencies).

/// The checksum of `bytes`: the two's complement of their 8-bit sum.
#[must_use]
pub fn checksum(bytes: &[u8]) -> u8 {
    let s = bytes.iter().fold(0u8, |a, &b| a.wrapping_add(b));
    s.wrapping_neg()
}

/// Fixed data-byte length of a page-1 SAE J1587 PID: `1` for `0..=127`, `2` for
/// `128..=191`, and `0` for variable-length (`192..=253`), proprietary (`254`), and
/// page-shift escape (`255`) PIDs.
#[must_use]
pub const fn pid_fixed_len(pid: u8) -> u8 {
    if pid <= 127 {
        1
    } else if pid <= 191 {
        2
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::{checksum, pid_fixed_len};

    #[test]
    fn pid_fixed_len_exhaustive_u8() {
        for pid in 0u8..=255 {
            let len = pid_fixed_len(pid);
            let expected = if pid < 128 {
                1
            } else if pid < 192 {
                2
            } else {
                0
            };
            assert_eq!(len, expected, "pid={pid}");
        }
    }

    #[test]
    fn checksum_completes_sum_to_zero_mod_256() {
        for b in 0u8..=255 {
            let msg = [128u8, b, b.wrapping_mul(3)];
            let c = checksum(&msg);
            let total = msg.iter().fold(c, |acc, &x| acc.wrapping_add(x));
            assert_eq!(total, 0);
        }
    }
}
