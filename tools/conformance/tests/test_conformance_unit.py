"""Pure-Python unit tests for conformance roundtrip, timing, runner, and live helpers."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import pyarrow as pa
import pyarrow.parquet as pq
import pytest

from esim_busclient import j1587
from esim_conformance import live, roundtrip, runner, timing


def _write_parquet(path: Path, columns: dict[str, list[Any]]) -> None:
    table = pa.table(columns)
    pq.write_table(table, path)


def _minimal_pg_table(rows: list[dict[str, Any]]) -> dict[str, list[Any]]:
    cols: dict[str, list[Any]] = {
        "seq": [],
        "tick_release": [],
        "t_release_s": [],
        "t_first_end_s": [],
        "t_last_end_s": [],
        "pgn": [],
        "priority": [],
        "sa": [],
        "da": [],
        "transport": [],
        "length": [],
        "payload": [],
        "cause": [],
    }
    for r in rows:
        for k in cols:
            cols[k].append(r[k])
    return cols


def _minimal_spn_table(rows: list[dict[str, Any]]) -> dict[str, list[Any]]:
    cols: dict[str, list[Any]] = {
        "seq": [],
        "spn": [],
        "value": [],
        "unit": [],
        "raw": [],
        "state": [],
    }
    for r in rows:
        for k in cols:
            cols[k].append(r[k])
    return cols


def test_roundtrip_value_scientific_notation_and_malformed_strings() -> None:
    assert roundtrip._value("1.5e-05 [MPa]") == pytest.approx(1.5e-5)
    assert roundtrip._value("-2.5E+3 [rpm]") == pytest.approx(-2500.0)
    assert roundtrip._value(".5 [V]") == pytest.approx(0.5)
    assert roundtrip._value("-") == "-"
    assert roundtrip._value(".") == "."
    assert roundtrip._value("Error") == "Error"
    assert roundtrip._value("N/A") == "N/A"


def test_roundtrip_rejects_unparseable_dtc_and_oversized_payload(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Build a synthetic run with one DM1 frame and one single-frame ACK (J1939-21 §5.4.4).
    ack_payload = bytes([0x01, 0xFF, 0xFF, 0xFF, 0xF9, 0xEC, 0xFE, 0x00])
    dm1_payload = bytes.fromhex("C3FF00000000FFFF")
    (tmp_path / "bus.log").write_text(
        f"(0.100000) vcan0 18FECA00#{dm1_payload.hex().upper()}\n"
        f"(0.200000) vcan0 18E8FF00#{ack_payload.hex().upper()}\n",
        encoding="utf-8",
    )
    _write_parquet(
        tmp_path / "datalink_pg.parquet",
        _minimal_pg_table(
            [
                {
                    "seq": 1,
                    "tick_release": 100,
                    "t_release_s": 0.1,
                    "t_first_end_s": 0.1,
                    "t_last_end_s": 0.1,
                    "pgn": 65226,
                    "priority": 6,
                    "sa": 0,
                    "da": 255,
                    "transport": 0,
                    "length": 8,
                    "payload": dm1_payload,
                    "cause": 0,
                },
                {
                    "seq": 2,
                    "tick_release": 200,
                    "t_release_s": 0.2,
                    "t_first_end_s": 0.2,
                    "t_last_end_s": 0.2,
                    "pgn": 59392,
                    "priority": 6,
                    "sa": 0,
                    "da": 255,
                    "transport": 0,
                    "length": 8,
                    "payload": ack_payload,
                    "cause": 1,
                },
            ]
        ),
    )
    _write_parquet(tmp_path / "datalink_spn.parquet", _minimal_spn_table([]))
    run = runner.Run(tmp_path)

    # Clean check passes (including J1939-21 §5.4.4 DA=0xFF ACK).
    rep = roundtrip.check(run)
    assert rep.mismatches == []

    # Oversized decoded payload must fail even if prefix matches.
    orig_decode = roundtrip.decode_capture

    def oversized(lines: list[str], db: Path = roundtrip.DB) -> list[roundtrip.Decoded]:
        out = orig_decode(lines, db)
        out[0].payload = out[0].payload + b"\xff"
        return out

    monkeypatch.setattr(roundtrip, "decode_capture", oversized)
    rep_over = roundtrip.check(run)
    assert any("payload" in m for m in rep_over.mismatches)

    # Unparseable "DTC 1" field must fail even when want == [].
    def bad_dtc(lines: list[str], db: Path = roundtrip.DB) -> list[roundtrip.Decoded]:
        out = orig_decode(lines, db)
        out[0].fields["DTC 1"] = "GARBAGE DTC STRING"
        return out

    monkeypatch.setattr(roundtrip, "decode_capture", bad_dtc)
    rep_dtc = roundtrip.check(run)
    assert any("unparseable DTC field" in m for m in rep_dtc.mismatches)


def test_check_j1587_malformed_lines_pid192_194_and_extra_pids(tmp_path: Path) -> None:
    _write_parquet(
        tmp_path / "measured.parquet",
        {
            "t_s": [0.0, 1.0, 2.0],
            "ecu.speed_rad_per_s": [1500.0 * math.pi / 30.0] * 3,
            "cts.value": [363.15, 363.15, 363.15],  # 90 C = 194 F
            "cts.status": [0, 0, 0],
            "bat.value": [14.0, 14.0, 14.0],
            "bat.status": [0, 0, 0],
        },
    )
    _write_parquet(
        tmp_path / "events.parquet",
        {
            "tick": [500],
            "t_s": [0.5],
            "kind": ["dtc_active"],
            "source": ["110.3"],
            "payload": [json.dumps({"pid": 110, "fmi": 3, "count": 1})],
        },
    )

    rpm_ok = j1587.frame(128, bytes([190]) + round(1500.0 / 0.25).to_bytes(2, "little"))
    ect_ok = j1587.frame(128, bytes([110, 194]))
    bat_bad = j1587.frame(128, bytes([168]) + round(5.0 / 0.05).to_bytes(2, "little"))
    # Multi-section PID 192 carrying valid code PID 110 FMI 3 active + fabricated PID 100 FMI 1.
    code_ok = bytes([110, 0xA3, 1])
    code_fake = bytes([100, 0xA1, 1])
    sec0 = j1587.frame(128, bytes([192, 6, 194, (0 << 4) | 1, 6]) + code_ok)
    sec1 = j1587.frame(128, bytes([192, 5, 194, (1 << 4) | 1]) + code_fake)
    # Truncated PID 194 inside a valid-checksum J1708 frame.
    trunc_194 = j1587.frame(128, bytes([194, 2, 110, 0xA3]))

    (tmp_path / "j1708.log").write_text(
        f"(0.100000) j1708 {rpm_ok.hex()}\n"
        f"(0.200000) j1708 {ect_ok.hex()}\n"
        f"(0.300000) j1708 {bat_bad.hex()}\n"
        f"(0.600000) j1708 {sec0.hex()}\n"
        f"(0.620000) j1708 {sec1.hex()}\n"
        f"(0.700000) j1708 {trunc_194.hex()}\n"
        "(badtime) j1708 80be0000c2\n"
        "(0.800000) j1708 NOTHEX\n",
        encoding="utf-8",
    )
    rep = roundtrip.check_j1587(runner.Run(tmp_path))
    joined = "\n".join(rep.mismatches)
    assert rep.checked == 3  # PID 190, PID 110, PID 168
    assert rep.pid194_messages == 2  # reassembled PID 192->194 + truncated PID 194
    assert "PID 168" in joined
    assert "PID 100 FMI 1" in joined
    assert "PID 194 decode failed" in joined
    assert "invalid timestamp or hex" in joined


def test_check_rts_cts_supports_non_dm2_pgn(tmp_path: Path) -> None:
    # RTS/CTS delivery of EEC1 (PGN 61444, 8 bytes, 2 packets) with SPN 190 = 1500 rpm (raw 12000).
    payload = bytes([0xFF, 0xFF, 0xFF, 0xE0, 0x2E, 0xFF, 0xFF, 0xFF])
    (tmp_path / "bus.log").write_text(
        "(0.000500) vcan0 18EEFF00#0100000000000000\n"
        "(1.000000) vcan0 1CECF900#10080002FF04F000\n"
        "(1.020000) vcan0 1CEBF900#01FFFFFFE02EFFFF\n"
        "(1.040000) vcan0 1CEBF900#02FFFFFFFFFFFFFF\n",
        encoding="utf-8",
    )
    _write_parquet(
        tmp_path / "datalink_pg.parquet",
        _minimal_pg_table(
            [
                {
                    "seq": 1,
                    "tick_release": 1000,
                    "t_release_s": 1.0,
                    "t_first_end_s": 1.0,
                    "t_last_end_s": 1.04,
                    "pgn": 61444,
                    "priority": 3,
                    "sa": 0,
                    "da": 0xF9,
                    "transport": 2,
                    "length": 8,
                    "payload": payload,
                    "cause": 1,
                }
            ]
        ),
    )
    _write_parquet(
        tmp_path / "datalink_spn.parquet",
        _minimal_spn_table(
            [
                {
                    "seq": 1,
                    "spn": 190,
                    "value": 1500.0,
                    "unit": "rpm",
                    "raw": 12000,
                    "state": 0,
                }
            ]
        ),
    )
    assert roundtrip.check_rts_cts(runner.Run(tmp_path), [1]) == []


def test_timing_guards_empty_log_short_duration_dropped_bam_and_j1939_ack(tmp_path: Path) -> None:
    msg_set = tmp_path / "set.j1939.toml"
    msg_set.write_text(
        "[node]\n"
        "broadcast_start_ms = 250\n"
        "dm1_only_when_active = true\n"
        "request_cycle_ms = 0\n"
        "[[group]]\n"
        "pgn = 65262\n"
        "period_ms = 1000\n"
        "phase_ms = 50\n",
        encoding="utf-8",
    )

    # Empty log returns cleanly without IndexError.
    (tmp_path / "bus.log").write_text("", encoding="utf-8")
    _write_parquet(tmp_path / "datalink_pg.parquet", _minimal_pg_table([]))
    _write_parquet(
        tmp_path / "events.parquet",
        {"tick": [], "t_s": [], "kind": [], "source": [], "payload": []},
    )
    assert timing.check(runner.Run(tmp_path), 1.0, message_set=msg_set) == ["no engine frames"]

    # Short duration (280 ms: after broadcast_start 250 ms, before start+phase 300 ms):
    # expect_n must clamp to 0 (not negative), and a J1939-21 §5.4.4 NACK (DA=0xFF,
    # data[4]=requester SA) answers a specific request.
    ack_payload = bytes([0x01, 0xFF, 0xFF, 0xFF, 0xF9, 0xEC, 0xFE, 0x00])
    (tmp_path / "bus.log").write_text(
        "(0.000580) vcan0 18EEFF01#0100000000000000\n"
        "(0.270000) vcan0 18EA01F9#ECFE00\n"
        f"(0.270500) vcan0 18E8FF01#{ack_payload.hex().upper()}\n",
        encoding="utf-8",
    )
    _write_parquet(
        tmp_path / "datalink_pg.parquet",
        _minimal_pg_table(
            [
                {
                    "seq": 1,
                    "tick_release": 270,
                    "t_release_s": 0.27,
                    "t_first_end_s": 0.2705,
                    "t_last_end_s": 0.2705,
                    "pgn": 59392,
                    "priority": 6,
                    "sa": 1,
                    "da": 0xFF,
                    "transport": 0,
                    "length": 8,
                    "payload": ack_payload,
                    "cause": 1,
                }
            ]
        ),
    )
    assert timing.check(runner.Run(tmp_path), 0.28, message_set=msg_set, engine_sa=1) == []

    # Dropped trailing BAM TP.DT packet must be flagged.
    (tmp_path / "bus.log").write_text(
        "(0.000580) vcan0 18EEFF01#0100000000000000\n"
        "(0.250000) vcan0 1CECFF01#200A0002FFCAFE00\n"
        "(0.300500) vcan0 1CEBFF01#01C7FF6E00030164\n",
        encoding="utf-8",
    )
    _write_parquet(tmp_path / "datalink_pg.parquet", _minimal_pg_table([]))
    bad = timing.check(runner.Run(tmp_path), 0.2, message_set=msg_set, engine_sa=1)
    assert any("incomplete" in b for b in bad)


def test_runner_frames_and_live_can_filters() -> None:
    assert runner.frames(["(5) vcan0 18FEEE00#0102", ""]) == [
        (5_000_000_000, 0x18FEEE00, b"\x01\x02")
    ]
    with pytest.raises(ValueError, match="missing '#'"):
        runner.frames(["(1.0) vcan0 18FEEE00"])

    valid = live.CAN_FRAME.pack(0x18FEEE00 | live.CAN_EFF_FLAG, 8, b"\x01" * 8)
    assert live.decode_can_frame(valid) == (0x18FEEE00, b"\x01" * 8)
    # Standard 11-bit, RTR, ERR, dlc > 8, and truncated raw buffer are all rejected.
    assert live.decode_can_frame(live.CAN_FRAME.pack(0x123, 8, b"\x00" * 8)) is None
    assert (
        live.decode_can_frame(
            live.CAN_FRAME.pack(0x18FEEE00 | live.CAN_EFF_FLAG | live.CAN_RTR_FLAG, 8, b"\x00" * 8)
        )
        is None
    )
    assert (
        live.decode_can_frame(
            live.CAN_FRAME.pack(0x18FEEE00 | live.CAN_EFF_FLAG | live.CAN_ERR_FLAG, 8, b"\x00" * 8)
        )
        is None
    )
    assert (
        live.decode_can_frame(live.CAN_FRAME.pack(0x18FEEE00 | live.CAN_EFF_FLAG, 9, b"\x00" * 8))
        is None
    )
    assert live.decode_can_frame(b"\x00\x01") is None
