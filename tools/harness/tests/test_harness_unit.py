"""Pure-Python unit tests for harness scorers, matrix, runs, catalogue, and logs."""

from __future__ import annotations

import json
import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest

from esim_busclient import j1587
from esim_conformance import runner
from esim_harness import catalogue, clients, logs, matrix, methods, runs


def _write_parquet(path: Path, columns: dict[str, list[Any]]) -> None:
    pq.write_table(pa.table(columns), path)


def _pg_rows(rows: list[dict[str, Any]]) -> dict[str, list[Any]]:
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


def _spn_rows(rows: list[dict[str, Any]]) -> dict[str, list[Any]]:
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


def _empty_events(path: Path) -> None:
    _write_parquet(path, {"tick": [], "t_s": [], "kind": [], "source": [], "payload": []})


def test_clients_score_catches_missing_prefix_error_value_and_foreign_sa(tmp_path: Path) -> None:
    # ET1 (PGN 65262, SPN 110) transmitted at t = 1..5 s; t=5 s sends Error (state=2).
    pg = _pg_rows(
        [
            {
                "seq": i,
                "tick_release": i * 1000,
                "t_release_s": float(i),
                "t_first_end_s": float(i),
                "t_last_end_s": float(i),
                "pgn": 65262,
                "priority": 6,
                "sa": 0,
                "da": 255,
                "transport": 0,
                "length": 8,
                "payload": bytes(
                    [130 if i < 5 else 0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]
                ),
                "cause": 0,
            }
            for i in range(1, 6)
        ]
    )
    sp = _spn_rows(
        [
            {
                "seq": i,
                "spn": 110,
                "value": 90.0 if i < 5 else float("nan"),
                "unit": "degC",
                "raw": 130 if i < 5 else 0xFE,
                "state": 0 if i < 5 else 2,
            }
            for i in range(1, 6)
        ]
    )
    _write_parquet(tmp_path / "datalink_pg.parquet", pg)
    _write_parquet(tmp_path / "datalink_spn.parquet", sp)
    _empty_events(tmp_path / "events.parquet")
    run = runner.Run(tmp_path)

    # Late-reporting client misses t=1..4 and only emits at t=5 with bad value on status="error",
    # plus an unsolicited foreign-SA record.
    recs = [
        {"t": 5.0, "sa": 0, "spn": 110, "value": 214.0, "unit": "degC", "status": "error"},
        {"t": 2.0, "sa": 7, "spn": 110, "value": 90.0, "unit": "degC", "status": "ok"},
    ]
    findings = clients.score(run, recs, {110})
    kinds = {f.kind for f in findings}
    assert "silent" in kinds
    assert "value" in kinds
    assert "address" in kinds
    assert any("4 instances missed before first client report" in f.detail for f in findings)


def test_clients_score_dm1_lamp_only_silence_clear(tmp_path: Path) -> None:
    # Lamp-only DM1 (AWL=1, RSL=0, no DTCs) at t=1.0, followed by EEC1 frames through t=10.0.
    pg = _pg_rows(
        [
            {
                "seq": 1,
                "tick_release": 1000,
                "t_release_s": 1.0,
                "t_first_end_s": 1.0,
                "t_last_end_s": 1.0,
                "pgn": 65226,
                "priority": 6,
                "sa": 0,
                "da": 255,
                "transport": 0,
                "length": 8,
                "payload": bytes.fromhex("C7FF00000000FFFF"),
                "cause": 0,
            },
            {
                "seq": 2,
                "tick_release": 10000,
                "t_release_s": 10.0,
                "t_first_end_s": 10.0,
                "t_last_end_s": 10.0,
                "pgn": 61444,
                "priority": 3,
                "sa": 0,
                "da": 255,
                "transport": 0,
                "length": 8,
                "payload": bytes([0xFF] * 8),
                "cause": 0,
            },
        ]
    )
    _write_parquet(tmp_path / "datalink_pg.parquet", pg)
    _write_parquet(tmp_path / "datalink_spn.parquet", _spn_rows([]))
    _empty_events(tmp_path / "events.parquet")
    run = runner.Run(tmp_path)

    # Compliant client clears lit lamp after 3 s silence -> zero findings.
    compliant = [
        {"t": 1.0, "sa": 0, "dm1": [], "lamps": {"awl": 1, "rsl": 0}},
        {"t": 4.05, "sa": 0, "dm1": [], "lamps": {"awl": 0, "rsl": 0}},
    ]
    assert clients.score(run, compliant, set()) == []

    # Buggy client leaves lamp lit forever -> penalized.
    sticky = [{"t": 1.0, "sa": 0, "dm1": [], "lamps": {"awl": 1, "rsl": 0}}]
    bad = clients.score(run, sticky, set())
    assert any(f.kind == "dtc" and "not cleared" in f.detail for f in bad)


def test_clients_score_j1587_corrupted_pid194_truncated_and_foreign_mid(tmp_path: Path) -> None:
    bad_cs_194 = j1587.frame(128, bytes([194, 3, 110, 0xA3, 1]))
    bad_cs_194 = bad_cs_194[:-1] + bytes([bad_cs_194[-1] ^ 0xFF])
    trunc_194 = j1587.frame(128, bytes([194, 2, 110, 0xA3]))
    (tmp_path / "j1708.log").write_text(
        f"(1.000000) j1708 {bad_cs_194.hex()}\n(2.000000) j1708 {trunc_194.hex()}\n",
        encoding="utf-8",
    )
    recs = [
        {"t": 1.0, "mid": 128, "codes": [(False, 110, 3)]},
        {"t": 1.5, "mid": 130, "pid": 190, "value": 1000.0, "status": "ok"},
    ]
    findings = clients.score_j1587(runner.Run(tmp_path), recs, {190: (0.25, False, 0.1)}, mid=128)
    assert any(f.kind == "checksum" and f.spn == 194 for f in findings)
    assert any(f.kind == "address" for f in findings)


def test_methods_score_sticky_alarm_and_isolation_requires_detection() -> None:
    truth = methods.Truth("f1", 5.0)

    # Sticky false alarm active across onset -> detected at 0.0 s, 1 false alarm, isolated.
    s_sticky = methods.score(
        truth,
        [
            methods.Decision(1.0, True, frozenset({"f1"})),
            methods.Decision(6.0, True, frozenset({"f1"})),
        ],
    )
    assert s_sticky.detected and s_sticky.detection_s == 0.0
    assert s_sticky.false_alarms == 1 and s_sticky.isolated

    # Sticky false alarm with no decision after onset -> still detected at 0.0 s.
    s_sticky_only = methods.score(truth, [methods.Decision(1.0, True, frozenset({"f1"}))])
    assert s_sticky_only.detected and s_sticky_only.detection_s == 0.0 and s_sticky_only.isolated

    # Alarm cleared right AT onset -> NOT detected.
    s_cleared_at_onset = methods.score(
        truth, [methods.Decision(1.0, True, frozenset({"f1"})), methods.Decision(5.0, False)]
    )
    assert not s_cleared_at_onset.detected and not s_cleared_at_onset.isolated

    # Un-alarmed candidate smuggling -> NOT detected and NOT isolated.
    s_smuggle = methods.score(truth, [methods.Decision(65.0, False, frozenset({"f1"}))])
    assert not s_smuggle.detected and not s_smuggle.isolated

    # Alarm cleared before run end -> detected but NOT isolated.
    s_cleared = methods.score(
        truth,
        [
            methods.Decision(10.0, True, frozenset({"f1"})),
            methods.Decision(20.0, False, frozenset({"f1"})),
        ],
    )
    assert s_cleared.detected and not s_cleared.isolated


def test_methods_campaign_excludes_stopped_runs_and_dtc_silence_clears(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Verify RAMPABLE includes the newly added rampable hooks.
    assert {
        "response_factor",
        "displacement_factor",
        "fuel_factor",
        "leak_area",
        "soot_g",
        "ash_g",
    } <= methods.RAMPABLE

    # Verify J1939 dtc_method clears active DM1 after 3 s of silence.
    dm1_dir = tmp_path / "dm1_run"
    dm1_dir.mkdir()
    _write_parquet(
        dm1_dir / "datalink_pg.parquet",
        _pg_rows(
            [
                {
                    "seq": 1,
                    "tick_release": 1000,
                    "t_release_s": 1.0,
                    "t_first_end_s": 1.0,
                    "t_last_end_s": 1.0,
                    "pgn": 65226,
                    "priority": 6,
                    "sa": 0,
                    "da": 255,
                    "transport": 0,
                    "length": 8,
                    "payload": bytes.fromhex("C7FF6E000301FFFF"),
                    "cause": 0,
                },
                {
                    "seq": 2,
                    "tick_release": 10000,
                    "t_release_s": 10.0,
                    "t_first_end_s": 10.0,
                    "t_last_end_s": 10.0,
                    "pgn": 61444,
                    "priority": 3,
                    "sa": 0,
                    "da": 255,
                    "transport": 0,
                    "length": 8,
                    "payload": bytes([0xFF] * 8),
                    "cause": 0,
                },
            ]
        ),
    )
    _empty_events(dm1_dir / "events.parquet")
    decisions = methods.dtc_method(runner.Run(dm1_dir), {"110.3": frozenset({"ect_open"})})
    assert len(decisions) == 2
    assert decisions[0] == methods.Decision(1.0, True, frozenset({"ect_open"}))
    assert decisions[1] == methods.Decision(4.0, False, frozenset())

    # Verify methods.campaign marks invariant-stopped runs and excludes them from totals.
    cat = catalogue.load()
    pt = cat.points[0]
    f = cat.faults[0]
    row = catalogue.Row(f.id, f.layer, (f,))
    m = matrix.Matrix(
        [pt],
        [row],
        {(pt.id, row.id): matrix.Signature(row.id, pt.id, entries={"DTC": "110.3"})},
    )

    stopped_dir = tmp_path / "stopped"
    stopped_dir.mkdir()
    (stopped_dir / "summary.json").write_text(
        json.dumps({"violation": "energy balance"}), encoding="utf-8"
    )
    ok_dir = tmp_path / "ok"
    ok_dir.mkdir()
    (ok_dir / "summary.json").write_text(json.dumps({"ticks": 100}), encoding="utf-8")
    _empty_events(ok_dir / "events.parquet")
    _write_parquet(ok_dir / "datalink_pg.parquet", _pg_rows([]))

    fake_done = {
        f"m-{pt.id}--nominal": runner.Run(ok_dir),
        f"m-{pt.id}--{f.id}": runner.Run(stopped_dir),
    }
    monkeypatch.setattr(runs, "run_all", lambda _jobs, _out, _workers: fake_done)
    res = methods.campaign(m, tmp_path / "out", workers=1)
    stopped_rows = [r for r in res["rows"] if r["fault"] == f.id]
    assert len(stopped_rows) == 1 and stopped_rows[0]["stopped"] is True
    assert res["totals"][f.layer]["stopped"] == 1
    assert res["totals"][f.layer]["runs"] == 0
    assert res["totals"][f.layer]["detected"] == 0


def test_matrix_hold_tail_guard_bus_vs_ecu_and_residuals_alignment(tmp_path: Path) -> None:
    # Build nominal and faulted runs with 0.1 s step from 0..65 s; faulted has a single-sample
    # spike at the very last sample (index -1) which is < HOLD_S = 1.0 s!
    t = np.arange(0.0, 65.05, 0.1)
    ticks = np.round(t * 1000.0).astype(np.int64)
    profile = matrix.Profile(
        catalogue.VARIANT,
        (("ect.value", "ECT", 0.1),),
        ("ect",),
        {899: lambda m: np.zeros_like(m["t_s"])},  # 4-bit SPN 899 in EEC1
    )

    def make_run(name: str, spike_last: bool) -> runner.Run:
        d = tmp_path / name
        d.mkdir()
        (d / "summary.json").write_text(json.dumps({"ticks": len(t)}), encoding="utf-8")
        (d / "bus.log").write_text("", encoding="utf-8")
        _empty_events(d / "events.parquet")
        _write_parquet(d / "datalink_pg.parquet", _pg_rows([]))
        ect = np.full_like(t, 360.0)
        if spike_last:
            ect[-1] = 400.0
        _write_parquet(
            d / "measured.parquet",
            {"tick": ticks.tolist(), "t_s": t.tolist(), "ect.value": ect.tolist()},
        )
        _write_parquet(
            d / "truth.parquet",
            {"tick": ticks.tolist(), "t_s": t.tolist(), "loc.ect": ect.tolist()},
        )
        return runner.Run(d)

    nom = make_run("nom", False)
    flt = make_run("flt", True)
    pt = catalogue.load().points[0]
    row = catalogue.Row("tail_spike", "sensor", ())
    sig = matrix.signature(row, pt, flt, nom, profile=profile)
    assert "ECT" not in sig.detection, "single-sample tail spike must not satisfy HOLD_S"

    # bus_vs_ecu: (a) t_rel < t[0] does not wrap around to -1, (b) 4-bit SPN 899 with error=0x0E
    # or na=0x0F is skipped cleanly via classify(), (c) empty window returns set().
    d = tmp_path / "bus_edge"
    d.mkdir()
    _write_parquet(
        d / "measured.parquet",
        {"tick": [10000, 11000], "t_s": [10.0, 11.0], "ect.value": [360.0, 360.0]},
    )
    _write_parquet(
        d / "datalink_pg.parquet",
        _pg_rows(
            [
                # t_rel = 5.0 < t[0] = 10.0, inside window (0, 20): must skip i < 0.
                {
                    "seq": 1,
                    "tick_release": 5000,
                    "t_release_s": 5.0,
                    "t_first_end_s": 5.0,
                    "t_last_end_s": 5.0,
                    "pgn": 61444,
                    "priority": 3,
                    "sa": 0,
                    "da": 255,
                    "transport": 0,
                    "length": 8,
                    "payload": bytes([0x05, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]),
                    "cause": 0,
                },
                # t_rel = 10.5 with 4-bit SPN 899 = 0x0E (Error) -> must be skipped by classify().
                {
                    "seq": 2,
                    "tick_release": 10500,
                    "t_release_s": 10.5,
                    "t_first_end_s": 10.5,
                    "t_last_end_s": 10.5,
                    "pgn": 61444,
                    "priority": 3,
                    "sa": 0,
                    "da": 255,
                    "transport": 0,
                    "length": 8,
                    "payload": bytes([0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]),
                    "cause": 0,
                },
            ]
        ),
    )
    assert matrix.bus_vs_ecu(runner.Run(d), (0.0, 20.0), profile) == set()
    assert matrix.bus_vs_ecu(runner.Run(d), (50.0, 60.0), profile) == set()

    # residuals() rejects misaligned truth/measured ticks.
    bad_dir = tmp_path / "misaligned"
    bad_dir.mkdir()
    _write_parquet(
        bad_dir / "measured.parquet",
        {"tick": [0, 100], "t_s": [0.0, 0.1], "ect.value": [360.0, 360.0]},
    )
    _write_parquet(
        bad_dir / "truth.parquet", {"tick": [0, 50], "t_s": [0.0, 0.05], "loc.ect": [360.0, 360.0]}
    )
    with pytest.raises(ValueError, match="aligned"):
        matrix.residuals(runner.Run(bad_dir), runner.Run(bad_dir), profile)


def test_runs_default_binary_digest_and_interrupted_run_unlinks_stamp(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_bin = tmp_path / "esim-run"
    fake_bin.write_bytes(b"v1")
    monkeypatch.setattr(runner, "BINARY", fake_bin)
    data_dir = tmp_path / "data"
    data_dir.mkdir()
    (data_dir / "model.toml").write_text("x = 1\n", encoding="utf-8")
    monkeypatch.setattr(runs, "DATA_ROOTS", (data_dir,))

    calls = 0
    fail_next = False

    def fake_run(_path: Path, out: Path, *_extra: str) -> runner.Run:
        nonlocal calls
        calls += 1
        out.mkdir(parents=True, exist_ok=True)
        if fail_next:
            (out / "summary.json").write_text('{"corrupt": true}', encoding="utf-8")
            raise RuntimeError("interrupted")
        (out / "summary.json").write_text('{"ok": true}', encoding="utf-8")
        return runner.Run(out)

    monkeypatch.setattr(runner, "run", fake_run)
    out = tmp_path / "out"
    # Default binary="" must hash runner.BINARY automatically.
    runs.run_one("job", "a = 1\n", out)
    runs.run_one("job", "a = 1\n", out)
    assert calls == 1

    # Rebuilding binary invalidates cache even when caller omits `binary=`.
    fake_bin.write_bytes(b"v2")
    runs.run_one("job", "a = 1\n", out)
    assert calls == 2

    # An interrupted rerun must have unlinked the old stamp so reverting does NOT hit cache.
    fail_next = True
    fake_bin.write_bytes(b"v3")
    with pytest.raises(RuntimeError, match="interrupted"):
        runs.run_one("job", "a = 1\n", out)
    assert not (out / "job" / "scenario.sha256").exists()

    fail_next = False
    fake_bin.write_bytes(b"v2")  # revert back to v2
    runs.run_one("job", "a = 1\n", out)
    assert calls == 4, "reverted run after interrupted rerun must re-execute, not hit stale stamp"


def test_catalogue_escapes_toml_and_validates_range(tmp_path: Path) -> None:
    pt = catalogue.Point(
        id="p1",
        label='Line 1\n"quoted"',
        speed_rpm=1500.0,
        fuel_fraction=0.5,
        governor='all\n"speed"',
        lever=0.5,
        dyno='speed\t"dyno"',
        dyno_setpoint=1500.0,
    )
    text = catalogue.scenario(
        pt,
        [{"id": "f1", "layer": "sensor", "target": "ect", "hook": "bias", "text": "a\nb"}],
        seed=1,
        duration_s=5.0,
        level='crank\n"angle"',
    )
    parsed = tomllib.loads(text)
    assert parsed["description"] == 'Line 1\n"quoted"'
    assert parsed["run"]["level"] == 'crank\n"angle"'
    assert parsed["schedule"]["governor"] == 'all\n"speed"'
    assert parsed["schedule"]["dyno"] == 'speed\t"dyno"'
    assert parsed["fault"][0]["text"] == "a\nb"

    bad_range = tmp_path / "bad.faults.toml"
    bad_range.write_text(
        '[[fault]]\nid = "x"\nlayer = "sensor"\ntarget = "ect"\nhook = "bias"\n'
        'basis = "test"\nrange = [5.0, 1.0]\n',
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="invalid range"):
        catalogue.load(bad_range)


def test_logs_parse_dm_and_bus_frame_ids_robustness(tmp_path: Path) -> None:
    assert logs.parse_dm(b"") == ((), (3, 3))
    assert logs.parse_dm(b"\x00") == ((), (3, 3))
    # (0, 0, 1) is NOT skipped (matches esim_busclient.j1939.parse_dtcs: only (0,0,0) is no-DTC).
    assert logs.parse_dm(bytes([0xC3, 0xFF, 0x00, 0x00, 0x00, 0x01])) == (((0, 0, 1),), (0, 0))

    (tmp_path / "bus.log").write_text(
        "not a frame\n"
        "(bad) vcan0 18FEEE00#00\n"
        "(1.0) vcan0 123#00\n"  # standard 11-bit -> ignored
        "(1.1) vcan0 18FEEE00#R\n"  # RTR -> ignored
        "(5.0) vcan0 18FEEE00#00\n"  # outside window [0, 3)
        "(2.0) vcan0 0CF00400#00\n",  # out-of-order timestamp STILL in [0, 3)!
        encoding="utf-8",
    )
    assert logs.bus_frame_ids(runner.Run(tmp_path), (0.0, 3.0)) == [0x0CF00400]
