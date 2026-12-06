"""J1708/J1587 client state machine and seeded bugs."""

from __future__ import annotations

import pytest

from esim_busclient.j1587 import J1587_BUGS, J1587Client, Pid192Reassembler, codes, frame, parse

SPECS = {
    190: (0.25, False, 0.1),  # Engine Speed, 0.25 rpm/bit, 100 ms
    110: (1.0, False, 1.0),  # Coolant Temperature, 1 degF/bit, 1 s
}


def _rpm_msg(rpm: float, corrupt_cs: bool = False) -> bytes:
    raw_val = round(rpm / 0.25)
    msg = frame(128, bytes([190]) + raw_val.to_bytes(2, "little"))
    if corrupt_cs:
        msg = msg[:-1] + bytes([msg[-1] ^ 0xFF])
    return msg


def _code_msg(pid: int, fmi: int, active: bool, count: int = 1) -> bytes:
    char2 = (fmi & 0x0F) | (0 << 4) | (1 << 5) | ((0 if active else 1) << 6) | (1 << 7)
    return frame(128, bytes([194, 3, pid, char2, count]))


def test_clean_j1587_client_decodes_drops_bad_checksum_clears_codes_and_expires_stale() -> None:
    c = J1587Client(SPECS)
    # Valid speed message.
    r0 = c.feed(0.1, _rpm_msg(1500.0))
    assert r0 == [{"t": 0.1, "mid": 128, "pid": 190, "value": 1500.0, "status": "ok"}]
    # Corrupted checksum is rejected.
    assert c.feed(0.2, _rpm_msg(1800.0, corrupt_cs=True)) == []
    # PID 194 active then inactive clears active_codes.
    r1 = c.feed(0.3, _code_msg(110, 3, active=True))
    assert r1 == [{"t": 0.3, "mid": 128, "codes": [(False, 110, 3)]}]
    r2 = c.feed(0.4, _code_msg(110, 3, active=False))
    assert r2 == [{"t": 0.4, "mid": 128, "codes": []}]
    # After > 3 periods (0.3 s) without PID 190, it goes stale (preserving last value).
    assert c.check_stale(0.35) == []
    r3 = c.check_stale(0.5)
    assert r3 == [{"t": 0.5, "mid": 128, "pid": 190, "value": 1500.0, "status": "stale"}]


@pytest.mark.parametrize("bug", J1587_BUGS)
def test_each_seeded_j1587_bug_diverges_from_clean(bug: str) -> None:
    c = J1587Client(SPECS, bug=bug)
    if bug == "scaling":
        recs = c.feed(0.1, _rpm_msg(1500.0))
        assert recs[0]["value"] == pytest.approx(3000.0)
    elif bug == "checksum":
        recs = c.feed(0.2, _rpm_msg(1800.0, corrupt_cs=True))
        assert len(recs) == 1 and recs[0]["value"] == pytest.approx(1800.0)
    elif bug == "inactive_code":
        c.feed(0.3, _code_msg(110, 3, active=True))
        c.feed(0.4, _code_msg(110, 3, active=False))
        assert (False, 110, 3) in c.active_codes
    elif bug == "stale":
        c.feed(0.1, _rpm_msg(1500.0))
        assert c.check_stale(1.0) == []


def test_truncated_j1587_messages_do_not_crash_parse_or_codes() -> None:
    """Truncated fixed/variable parameters and truncated PID 194 entries raise ValueError
    rather than IndexError, and PID 254 (proprietary) reads to checksum with no length byte."""
    # 2-byte PID 190 with only 1 byte of data
    bad_fixed = frame(128, bytes([190, 0x01]))
    with pytest.raises(ValueError, match="truncated"):
        parse(bad_fixed)
    # Variable-length PID 194 claiming 10 bytes when only 2 bytes exist
    bad_var = frame(128, bytes([194, 10, 0x6E, 0xA3]))
    with pytest.raises(ValueError, match="truncated"):
        parse(bad_var)
    # PID 254 (proprietary) has no length byte: payload runs to checksum
    prop = frame(128, bytes([254, 172, 0x11, 0x22]))
    mid, params = parse(prop)
    assert mid == 128 and len(params) == 1
    assert params[0].pid == 254 and params[0].data == bytes([172, 0x11, 0x22])
    # Truncated PID 194 entry (count bit set, count byte missing)
    with pytest.raises(ValueError, match="truncated"):
        codes(bytes([110, 0xA3]))


def test_pid_192_multisection_reassembler_decodes_eight_dtcs() -> None:
    """An 8-DTC table (24 bytes) split across SAE J1587 PID 192 sections reassembles in
    `Pid192Reassembler` and `J1587Client` and yields every active code."""
    raw = bytearray()
    expected = []
    for i in range(8):
        pid = 100 + i
        fmi = i % 8
        char2 = (fmi & 0x0F) | (0 << 4) | (1 << 5) | (0 << 6) | (1 << 7)
        raw.extend((pid, char2, i + 1))
        expected.append((False, pid, fmi))
    # Section 0: [194, (cur=0 << 4) | (last=1), total=24, first 12 bytes] (15 bytes -> len=15)
    # Section 1: [194, (cur=1 << 4) | (last=1), next 12 bytes] (14 bytes -> len=14)
    sec0 = frame(128, bytes([192, 15, 194, (0 << 4) | 1, len(raw)]) + bytes(raw[:12]))
    sec1 = frame(128, bytes([192, 14, 194, (1 << 4) | 1]) + bytes(raw[12:]))

    r = Pid192Reassembler()
    assert r.feed(parse(sec0)[1][0].data) is None
    done = r.feed(parse(sec1)[1][0].data)
    assert done == (194, bytes(raw))

    client = J1587Client(SPECS)
    assert client.feed(1.0, sec0) == []
    out = client.feed(1.05, sec1)
    assert len(out) == 1
    assert out[0]["codes"] == expected
    assert client.active_codes == set(expected)


def test_j1587_orphan_byte_truncated_pid194_empty_clear_frame_limit_parse_log_and_timeout() -> None:
    from esim_busclient.j1587 import parse_log

    # Trailing orphan byte in PID 194 payload must raise ValueError("truncated").
    with pytest.raises(ValueError, match="truncated"):
        codes(bytes([110]))
    with pytest.raises(ValueError, match="truncated"):
        codes(bytes([110, 0x23, 0x99]))  # 2-byte entry (count bit clear) + 1 orphan byte

    # frame() rejects messages exceeding MAX_MESSAGE (21 bytes).
    with pytest.raises(ValueError, match="length"):
        frame(128, bytes(20))

    # J1587Client.feed() must survive a truncated PID 194 without crashing.
    bad_194 = frame(128, bytes([194, 2, 110, 0xA3]))  # count bit set, count byte missing
    c = J1587Client(SPECS)
    c.feed(0.1, _code_msg(110, 3, active=True))
    assert c.feed(0.2, bad_194) == []
    assert c.active_codes == {(False, 110, 3)}

    # Empty PID 194 clears active_codes on clean client, but not under bug="inactive_code".
    empty_194 = frame(128, bytes([194, 0]))
    cleared = c.feed(0.3, empty_194)
    assert cleared == [{"t": 0.3, "mid": 128, "codes": []}]
    assert c.active_codes == set()

    buggy = J1587Client(SPECS, bug="inactive_code")
    buggy.feed(0.1, _code_msg(110, 3, active=True))
    assert buggy.feed(0.2, empty_194) == []
    assert buggy.active_codes == {(False, 110, 3)}

    # parse_log skips blank lines and rejects malformed lines.
    msg_hex = _rpm_msg(1200.0).hex()
    parsed = parse_log(f"\n  \n(0.100000) j1708 {msg_hex}\n\n")
    assert len(parsed) == 1 and parsed[0][0] == 0.1
    with pytest.raises(ValueError, match="expected"):
        parse_log(f"(0.100000) can0 {msg_hex}\n")

    # Pid192Reassembler expires an abandoned section 0 so a later section 1 is not spliced.
    r = Pid192Reassembler(timeout_s=1.0)
    sec0 = bytes([194, (0 << 4) | 1, 6, 110, 0xA3, 1])
    sec1 = bytes([194, (1 << 4) | 1, 100, 0xA1, 1])
    assert r.feed(sec0, t=1.0) is None
    assert r.feed(sec1, t=5.0) is None  # timed out -> abandoned, not spliced!
