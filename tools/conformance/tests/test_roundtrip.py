"""Decoder round trip RT1 and the bundled-database check RT3 (sensors design, 13.4)."""

from __future__ import annotations

from pathlib import Path

import pretty_j1939.describe as pj

from esim_conformance import roundtrip, runner


def test_rt1_roundtrip_has_no_mismatch(rt_run: runner.Run) -> None:
    """RT1: every logged parameter of `m4-roundtrip` decodes, through pretty_j1939 and the
    hand-written database, to its value within half a resolution step (or the range end,
    Error, N/A); DM1/DM2 code lists and lamps agree; multi-packet payloads are equal byte for
    byte; every group appears exactly once."""
    rep = roundtrip.check(rt_run)
    assert rep.groups > 10_000
    assert rep.checked > 20_000
    assert rep.mismatches == [], rep.mismatches[:20]
    # The one destination-specific multi-packet answer (DM2 at 100 s) goes by RTS/CTS,
    # which the pinned pretty_j1939 cannot complete; the client's reassembly checks it.
    assert len(rep.rts_cts) == 1
    assert roundtrip.check_rts_cts(rt_run, rep.rts_cts) == []


def test_rt1_covers_error_na_clamp_and_transport(rt_run: runner.Run) -> None:
    """The round trip exercises what it claims: error indicators (coolant open circuit), not
    available values, DM1 by BAM, DM2 by RTS/CTS and the NACK."""
    sp = rt_run.table("datalink_spn")
    pg = rt_run.table("datalink_pg")
    states = set(sp["state"])
    assert {0, 2, 3} <= states
    assert any(s == 110 and st == 2 for s, st in zip(sp["spn"], sp["state"], strict=True))
    transports = {(p, t) for p, t in zip(pg["pgn"], pg["transport"], strict=True)}
    assert (65226, 1) in transports and (65227, 2) in transports and (65227, 1) in transports
    assert 59392 in set(pg["pgn"])


def test_rt3_bundled_database_decodes_vep1_wrongly(rt_run: runner.Run) -> None:
    """RT3: the unmodified bundled `J1939db.json` places SPN 168 at bytes 3-4, which this
    engine sends as not available, so it reports N/A; the project's database decodes the
    14.00 V of `datalink_spn`."""
    vep1 = next(line for line in rt_run.lines() if " 18FEF700#" in line)
    ident, data = vep1.split()[2].split("#")
    bundled = dict(pj.get_describer(include_na=True)(bytes.fromhex(data), int(ident, 16)))
    assert bundled["Battery Potential / Power Input 1"] == "N/A"
    ours = dict(roundtrip.describer()(bytes.fromhex(data), int(ident, 16)))
    sp = rt_run.table("datalink_spn")
    logged = next(v for s, v in zip(sp["spn"], sp["value"], strict=True) if s == 168)
    assert ours[
        "Battery Potential / Power Input 1"
    ] == f"{round(logged / 0.05) * 0.05:.2f} [V]".replace(".00 ", ".0 ")
    assert abs(logged - 14.0) < 0.05


def test_series_60_j1939_and_j1587_roundtrip(binary: Path, tmp_path: Path) -> None:
    """Engine 2 (Series 60 DDEC IV): both J1939 `bus.log` and J1708 `j1708.log` round-trip
    through independent decoders with zero mismatches."""
    del binary
    run = runner.run("ddc-s60/m7-coolant-protection.toml", tmp_path / "s60")
    rep = roundtrip.check(run)
    assert rep.groups > 100
    assert rep.checked > 200
    assert rep.mismatches == [], rep.mismatches[:20]
    jrep = roundtrip.check_j1587(run)
    assert jrep.messages > 50
    assert jrep.checked > 20
    assert jrep.pid194_messages >= 1
    assert jrep.mismatches == [], jrep.mismatches[:20]


def test_dt466_j1939_and_j1587_roundtrip(binary: Path, tmp_path: Path) -> None:
    """Engine 3 (Navistar DT 466 EPA04): both J1939 `bus.log` (including DM1) and J1708
    `j1708.log` round-trip through independent decoders with zero mismatches."""
    del binary
    run = runner.run("navistar-dt466/ops-faults-and-links.toml", tmp_path / "dt466")
    rep = roundtrip.check(run)
    assert rep.groups > 100
    assert rep.checked > 200
    assert rep.mismatches == [], rep.mismatches[:20]
    jrep = roundtrip.check_j1587(run)
    assert jrep.messages > 50
    assert jrep.checked > 20
    assert jrep.mismatches == [], jrep.mismatches[:20]
