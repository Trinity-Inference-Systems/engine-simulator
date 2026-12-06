"""Sample client: protocol handling on hand-made frames (sensors design, 11.1)."""

from __future__ import annotations

from typing import Any

from esim_busclient.client import Client, run_frames
from esim_busclient.j1939 import make_id, parse_dtcs, split_id

CLAIM_0 = (0.0, 0x18EEFF00, bytes([1, 0, 0, 0, 0, 0, 0, 0]))


def feed(frames: list[tuple[float, int, bytes]], bug: str | None = None) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    run_frames(frames, Client(bug), out.append)
    return out


def test_identifiers() -> None:
    """PDU1 and PDU2 identifiers split and rebuild."""
    i = split_id(0x18EA00F9)
    assert (i.priority, i.pgn, i.da, i.sa) == (6, 59904, 0, 0xF9)
    i = split_id(0x0CF00400)
    assert (i.priority, i.pgn, i.da, i.sa) == (3, 61444, 0xFF, 0)
    assert make_id(6, 59904, 0, 0xF9) == 0x18EA00F9
    assert make_id(6, 65262, 0xFF, 0) == 0x18FEEE00


def test_values_error_and_not_available() -> None:
    """ET1 decodes coolant and fuel temperature; FE is `error`, FF.. `na`."""
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x18FEEE00, bytes.fromhex("8250FFFFFFFFFFFF")),
            (2.0, 0x18FEEE00, bytes.fromhex("FE50FFFFFFFFFFFF")),
        ]
    )
    ect = [r for r in out if r.get("spn") == 110]
    assert [(r["value"], r["status"]) for r in ect] == [(90.0, "ok"), (None, "error")]
    assert next(r for r in out if r.get("spn") == 175)["status"] == "na"


def test_bam_reassembly_and_dm1() -> None:
    """A two-packet DM1 BAM gives the two codes; the no-DTC single frame empties the list."""
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x1CECFF00, bytes.fromhex("200A0002FFCAFE00")),
            (1.05, 0x1CEBFF00, bytes.fromhex("01C7FF6E00030164")),
            (1.10, 0x1CEBFF00, bytes.fromhex("02001201FFFFFFFF")),
            (2.0, 0x18FECA00, bytes.fromhex("C3FF00000000FFFF")),
        ]
    )
    dm1 = [r for r in out if "dm1" in r]
    assert dm1[0]["dm1"] == [[110, 3, 1], [100, 18, 1]] and dm1[0]["lamps"] == {"awl": 1, "rsl": 0}
    assert dm1[1]["dm1"] == []


def test_bam_timeout_and_sequence() -> None:
    """A BAM whose packets stop for more than T1 (750 ms) is dropped; a packet out of the
    announced range aborts the session."""
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x1CECFF00, bytes.fromhex("200A0002FFCAFE00")),
            (1.05, 0x1CEBFF00, bytes.fromhex("01C7FF6E00030164")),
            (2.0, 0x1CEBFF00, bytes.fromhex("02001201FFFFFFFF")),
        ]
    )
    assert not [r for r in out if "dm1" in r]


def test_engine_found_by_name_at_any_address() -> None:
    """The engine is the node whose NAME has function 0, wherever it claims."""
    claim_1 = (0.0, 0x18EEFF01, bytes([1, 0, 0, 0, 0, 0, 0, 0]))
    out = feed([claim_1, (1.0, 0x18FEEE01, bytes.fromhex("8250FFFFFFFFFFFF"))])
    assert next(r for r in out if r.get("spn") == 110)["sa"] == 1


def test_dtc_parsing_edge_case() -> None:
    """SPN 524037 FMI 31 (middle bytes `FF FF`) is a code, not padding."""
    assert parse_dtcs(bytes.fromhex("C3FF05FFFF01FFFF")) == [(524037, 31, 1)]


def test_stale() -> None:
    """A value is `stale` after three periods without an instance."""
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x18FEEE00, bytes.fromhex("8250FFFFFFFFFFFF")),
            (4.5, 0x0CF00400, bytes.fromhex("F1D2D2E02EFFFFFF")),
        ]
    )
    assert any(r.get("spn") == 110 and r["status"] == "stale" for r in out)


def test_rts_timeout_and_late_dt() -> None:
    """An abandoned RTS/CTS session expires T1 (750 ms) after its last frame, like a BAM
    session: a TP.DT arriving later completes nothing and emits no group record, while a
    session finished within T1 does."""
    # PGN 61444 (EEC1), 8 bytes, 2 packets.
    rts = bytes.fromhex("10080002FF04F000")
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x1CECF900, rts),
            (1.05, 0x1CEBF900, bytes.fromhex("01" + "00" * 7)),
            (1.10, 0x1CEBF900, bytes.fromhex("02" + "00" * 7)),
            # A second session, abandoned after its first packet: its SPN 190 would report
            # 512 rpm if the session were still alive.
            (2.0, 0x1CECF900, rts),
            (2.05, 0x1CEBF900, bytes.fromhex("01" + "00000000100000")),
            # 1.45 s later: the stale session is gone; the late TP.DT completes nothing.
            (3.5, 0x1CEBF900, bytes.fromhex("02" + "00" * 7)),
        ]
    )
    speed = [r for r in out if r.get("spn") == 190 and r["status"] == "ok"]
    assert len(speed) == 1, "only the session finished within T1 reports"
    assert speed[0]["t"] == 1.1


def test_dm1_silence_clears_lit_lamp_even_without_dtcs() -> None:
    """When DM1 goes silent for more than three periods after lighting a lamp without any
    DTCs, staleness turns the lamp off."""
    # Single-frame DM1 with amber warning lamp lit (byte 0 = 0xC7) and no active DTCs.
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x18FECA00, bytes.fromhex("C7FF00000000FFFF")),
            (5.0, 0x0CF00400, bytes.fromhex("F1D2D2E02EFFFFFF")),
        ]
    )
    dm1 = [r for r in out if "dm1" in r]
    assert len(dm1) == 2
    assert dm1[0]["lamps"] == {"awl": 1, "rsl": 0}
    assert dm1[1]["dm1"] == [] and dm1[1]["lamps"] == {"awl": 0, "rsl": 0}


def test_lamps_empty_payload_and_short_dm1_do_not_crash() -> None:
    from esim_busclient.j1939 import lamps

    assert lamps(b"") == {"awl": 3, "rsl": 3}
    assert lamps(b"\x00") == {"awl": 3, "rsl": 3}
    # A 0-byte or 1-byte DM1 frame must not crash or emit corrupt state.
    out = feed([CLAIM_0, (1.0, 0x18FECA00, b""), (1.1, 0x18FECA00, b"\x00")])
    assert not [r for r in out if "dm1" in r]


def test_tp_cm_validation_multi_cts_and_abort_da_filter() -> None:
    c = Client()
    c.feed(*CLAIM_0)
    # Invalid BAM: size=0, packets=0, or size > 7*packets must be ignored.
    c.feed(1.0, 0x1CECFF00, bytes.fromhex("20000001FFCAFE00"))
    c.feed(1.0, 0x1CECFF00, bytes.fromhex("20080000FFCAFE00"))
    c.feed(1.0, 0x1CECFF00, bytes.fromhex("20100002FFCAFE00"))
    assert not c.bam

    # RTS of 3 packets (18 bytes) with max_packets_per_cts = 2 (byte 4 = 0x02) for DM2 (0xFECB).
    rts = bytes([0x10, 18, 0, 3, 2, 0xCB, 0xFE, 0x00])
    c.feed(2.0, 0x1CECF900, rts)
    assert len(c.outgoing) == 1
    assert c.outgoing[0][1][:3] == bytes([0x11, 2, 1])  # CTS grants 2 packets starting at 1
    c.outgoing.clear()

    # TP.Conn_Abort (0xFF) addressed to another node (DA=0x21) must NOT abort our session.
    c.feed(2.01, 0x1CEC2100, bytes([0xFF, 1, 0xFF, 0xFF, 0xFF, 0xCB, 0xFE, 0x00]))
    assert 0 in c.rts

    # Deliver packets 1 and 2 -> client must issue second CTS for remaining 1 packet at seq 3.
    c.feed(2.02, 0x1CEBF900, bytes([1]) + b"\xc7\xff\x6e\x00\x03\x01\x64")
    assert not c.outgoing
    c.feed(2.04, 0x1CEBF900, bytes([2]) + b"\x00\x12\x01\x6e\x00\x04\x01")
    assert len(c.outgoing) == 1
    assert c.outgoing[0][1][:3] == bytes([0x11, 1, 3])
    c.outgoing.clear()

    # Deliver packet 3 -> completes DM2 and sends EOM_ACK (0x13).
    out = c.feed(2.06, 0x1CEBF900, bytes([3]) + b"\x6e\x00\x05\x01\xff\xff\xff")
    assert len(out) == 1 and "dm2" in out[0]
    assert len(c.outgoing) == 1 and c.outgoing[0][1][0] == 0x13

    # TP.Conn_Abort addressed to OWN_ADDRESS (0xF9) DOES abort an active RTS session.
    c.feed(3.0, 0x1CECF900, rts)
    assert 0 in c.rts
    c.feed(3.01, 0x1CECF900, bytes([0xFF, 1, 0xFF, 0xFF, 0xFF, 0xCB, 0xFE, 0x00]))
    assert 0 not in c.rts


def test_tp_dt_rejects_out_of_order_duplicate_and_short_payloads() -> None:
    # Out-of-order seq 2 before seq 1 must abort BAM.
    out_ooo = feed(
        [
            CLAIM_0,
            (1.0, 0x1CECFF00, bytes.fromhex("200A0002FFCAFE00")),
            (1.05, 0x1CEBFF00, bytes.fromhex("02001201FFFFFFFF")),
            (1.10, 0x1CEBFF00, bytes.fromhex("01C7FF6E00030164")),
        ]
    )
    assert not [r for r in out_ooo if "dm1" in r]

    # Duplicate seq 1 must abort BAM.
    out_dup = feed(
        [
            CLAIM_0,
            (1.0, 0x1CECFF00, bytes.fromhex("200A0002FFCAFE00")),
            (1.05, 0x1CEBFF00, bytes.fromhex("01C7FF6E00030164")),
            (1.08, 0x1CEBFF00, bytes.fromhex("01C7FF6E00030164")),
            (1.10, 0x1CEBFF00, bytes.fromhex("02001201FFFFFFFF")),
        ]
    )
    assert not [r for r in out_dup if "dm1" in r]

    # Short TP.DT frame causing reassembled length < announced size must be dropped.
    out_short = feed(
        [
            CLAIM_0,
            (1.0, 0x1CECFF00, bytes.fromhex("200A0002FFCAFE00")),
            (1.05, 0x1CEBFF00, bytes.fromhex("01C7FF6E")),
            (1.10, 0x1CEBFF00, bytes.fromhex("02001201")),
        ]
    )
    assert not [r for r in out_short if "dm1" in r]


def test_eec2_learns_20ms_period_for_deere_staleness() -> None:
    """When EEC2 broadcasts at 20 ms (Deere), staleness fires after 60 ms, not 150 ms."""
    eec2_data = bytes([0xFF, 50, 40, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF])
    frames = [
        CLAIM_0,
        (0.00, 0x0CF00300, eec2_data),
        (0.02, 0x0CF00300, eec2_data),
        (0.04, 0x0CF00300, eec2_data),
        (0.06, 0x0CF00300, eec2_data),
        # Silence for 75 ms (> 3 * 20 ms = 60 ms, < 3 * 50 ms = 150 ms).
        (0.135, 0x0CF00400, bytes.fromhex("F1D2D2E02EFFFFFF")),
    ]
    out = feed(frames)
    assert any(r.get("spn") == 91 and r["status"] == "stale" for r in out)


def test_raw_value_honors_bit_offset() -> None:
    from esim_busclient.groups import Param
    from esim_busclient.j1939 import raw_value

    # Byte 1 = 0xA5 (binary 1010_0101): bits 1..4 = 0x5, bits 5..8 = 0xA.
    p_lo = Param(9991, byte=1, bits=4, resolution=1.0, offset=0.0, unit="state", bit=1)
    p_hi = Param(9992, byte=1, bits=4, resolution=1.0, offset=0.0, unit="state", bit=5)
    assert raw_value(bytes([0xA5]), p_lo) == 0x5
    assert raw_value(bytes([0xA5]), p_hi) == 0xA


def test_address_loss_purges_old_sa_state() -> None:
    out = feed(
        [
            CLAIM_0,
            (1.0, 0x18FEEE00, bytes.fromhex("8250FFFFFFFFFFFF")),
            # Engine loses its address claim (SA=0xFE with same NAME).
            (1.5, 0x18EEFFFE, bytes([1, 0, 0, 0, 0, 0, 0, 0])),
            # Later frame at t=10.0 must not emit stale records for old SA 0.
            (10.0, 0x0CF00401, bytes.fromhex("F1D2D2E02EFFFFFF")),
        ]
    )
    assert not any(r.get("spn") == 110 and r["status"] == "stale" for r in out)


def test_cli_run_file_emits_jsonl(tmp_path: Any, capsys: Any) -> None:
    import json

    from esim_busclient import cli

    log = tmp_path / "bus.log"
    log.write_text(
        "(0.000000) vcan0 18EEFF00#0100000000000000\n(1.000000) vcan0 18FEEE00#8250FFFFFFFFFFFF\n",
        encoding="utf-8",
    )
    cli.main(["--file", str(log)])
    rows = [json.loads(line) for line in capsys.readouterr().out.splitlines() if line.strip()]
    assert any(r.get("spn") == 110 and r["value"] == 90.0 for r in rows)
