"""Seeded client bugs CL1-CL8 (sensors design, 11.2, 13.4): each bug, fed its exposing
scenario's capture (file mode), produces the stated discrepancy; the correct client does
not."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from esim_busclient.client import Client, run_frames
from esim_busclient.j1939 import parse_candump
from esim_conformance import runner


def client(lines: list[str], bug: str | None = None) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    frames = [p for p in (parse_candump(line) for line in lines) if p is not None]
    run_frames(frames, Client(bug), out.append)
    return out


def spn(out: list[dict[str, Any]], n: int) -> list[dict[str, Any]]:
    return [r for r in out if r.get("spn") == n]


def dm1_at(out: list[dict[str, Any]], t: float) -> list[list[int]]:
    last: list[list[int]] = []
    for r in out:
        if "dm1" in r and r["t"] <= t:
            last = r["dm1"]
    return last


def logged(run: runner.Run, n: int) -> list[tuple[float, float, int]]:
    """(end time, value, state) of every logged instance of SPN `n`."""
    pg, sp = run.table("datalink_pg"), run.table("datalink_spn")
    end = dict(zip(pg["seq"], pg["t_last_end_s"], strict=True))
    return [
        (end[q], v, s)
        for q, s_, v, s in zip(sp["seq"], sp["spn"], sp["value"], sp["state"], strict=True)
        if s_ == n
    ]


@pytest.fixture(scope="module")
def sa1(binary: Path, tmp_path_factory: pytest.TempPathFactory) -> runner.Run:
    return runner.run("m4-source-address-1.toml", tmp_path_factory.mktemp("sa1"))


def test_cl1_stale(cold: runner.Run) -> None:
    """CL1 `stale`: after ET1 stops at 30 s the correct client reports coolant `stale`; the
    buggy one keeps the last value `ok` while the true coolant temperature rises."""
    lines = cold.lines()
    good = spn(client(lines), 110)
    # The last instance ends at 29.273 s; stale after three 1 s periods.
    assert good[-1]["status"] == "stale" and 32.273 < good[-1]["t"] < 32.3
    bad = spn(client(lines, "stale"), 110)
    assert bad[-1]["status"] == "ok" and bad[-1]["t"] < 30.1
    truth = cold.table("truth")
    rise = truth["thermal.t_coolant_k"][-1] - truth["thermal.t_coolant_k"][truth["t_s"].index(30.0)]
    assert rise > 1.0


def test_cl2_scaling(rt_run: runner.Run) -> None:
    """CL2 `scaling`: SPN 190 at 0.25 rpm/bit reports twice the speed."""
    good, bad = spn(client(rt_run.lines()), 190), spn(client(rt_run.lines(), "scaling"), 190)
    log = logged(rt_run, 190)
    assert abs(good[-1]["value"] - log[-1][1]) <= 0.0625 * (1 + 1e-9)
    assert abs(bad[-1]["value"] - 2 * good[-1]["value"]) < 1e-9


def test_cl3_offset(rt_run: runner.Run) -> None:
    """CL3 `offset`: coolant without the -40 °C offset reads 40 K high."""
    good, bad = spn(client(rt_run.lines()), 110), spn(client(rt_run.lines(), "offset"), 110)
    assert bad[0]["value"] - good[0]["value"] == 40.0


def test_cl4_dm1_clear(rt_run: runner.Run) -> None:
    """CL4 `dm1_clear`: after the coolant open circuit heals at 60 s the engine's DM1 is
    clear; the buggy client still reports 110.03 active."""
    lines = rt_run.lines()
    assert dm1_at(client(lines), 70.0) == []
    assert dm1_at(client(lines, "dm1_clear"), 70.0) == [[110, 3, 1]]


def test_cl5_bam_len(rt_run: runner.Run) -> None:
    """CL5 `bam_len`: a DM1 with two codes (10 bytes) reassembled as 14 bytes gives a
    phantom code SPN 524287 FMI 31 OC 127 from the padding."""
    lines = rt_run.lines()
    assert dm1_at(client(lines), 82.0) == [[100, 18, 1], [1569, 31, 1]]
    assert dm1_at(client(lines, "bam_len"), 82.0) == [
        [100, 18, 1],
        [1569, 31, 1],
        [524287, 31, 127],
    ]


def test_cl6_bam_seq(rt_run: runner.Run) -> None:
    """CL6 `bam_seq`: with one TP.DT of a DM1 BAM dropped (the M5 transport fault, applied
    to the capture), the correct client discards the session; the buggy one appends the
    packets in arrival order and reports wrong codes without an error."""
    lines = rt_run.lines()
    i = next(k for k, ln in enumerate(lines) if " 1CEBFF00#01" in ln and ln >= "(0000000081.3")
    dropped = lines[:i] + lines[i + 1 :]
    assert dm1_at(client(dropped), 82.0) == []
    bad = dm1_at(client(dropped, "bam_seq"), 82.0)
    assert bad not in ([], [[100, 18, 1], [1569, 31, 1]])


def test_cl7_address(sa1: runner.Run) -> None:
    """CL7 `address`: with the engine at source address 1 the correct client reports its
    values from SA 1; the buggy one, assuming SA 0, reports nothing and no error."""
    good = client(sa1.lines())
    assert good and all(r["sa"] == 1 for r in good)
    assert client(sa1.lines(), "address") == []


def test_cl8_error_value(rt_run: runner.Run) -> None:
    """CL8 `error_value`: the coolant open circuit's error indicator decoded as a number
    reports 214 °C `ok`; the correct client reports `error`."""
    good = [r for r in spn(client(rt_run.lines()), 110) if 41 < r["t"] < 61]
    bad = [r for r in spn(client(rt_run.lines(), "error_value"), 110) if 41 < r["t"] < 61]
    assert {r["status"] for r in good} == {"error"}
    assert any(r["value"] == 214.0 and r["status"] == "ok" for r in bad)
