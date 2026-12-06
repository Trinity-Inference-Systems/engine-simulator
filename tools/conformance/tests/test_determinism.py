"""Determinism DT1 and DT4 (sensors design, 10.4); the live cases DT2 and DT3 are in
`test_live.py`."""

from __future__ import annotations

from pathlib import Path

import pytest

from esim_conformance import runner


def test_dt1_identical_reruns(cold: runner.Run, binary: Path, tmp_path: Path) -> None:
    """DT1: two as-fast-as-possible runs of the 60 s scenario give identical `bus.log` and
    Parquet logs (SHA-256)."""
    again = runner.run("m4-cold-stale.toml", tmp_path / "again")
    for name in runner.OUTPUTS:
        assert cold.sha256(name) == again.sha256(name), name


@pytest.fixture(scope="module")
def noisy(binary: Path, tmp_path_factory: pytest.TempPathFactory) -> tuple[runner.Run, runner.Run]:
    base = (runner.SCENARIOS / "m4-source-address-1.toml").read_text()
    d = tmp_path_factory.mktemp("noisy")
    (d / "base.toml").write_text(base)
    extra = (
        '\n[[fault]]\nlayer = "sensor"\ntarget = "ect"\nhook = "noise"\nvalue = 0.5\nt_on_s = 0.0\n'
    )
    (d / "noisy.toml").write_text(base + extra)
    return runner.run(d / "base.toml", d / "base"), runner.run(d / "noisy.toml", d / "noisy")


def test_dt4_unrelated_noise_changes_nothing_else(noisy: tuple[runner.Run, runner.Run]) -> None:
    """DT4: added noise on the coolant chain (a channel the control does not use) leaves
    every other channel's measured values and every group's timing unchanged; the coolant
    channel itself does change."""
    a, b = noisy[0].table("measured"), noisy[1].table("measured")
    assert a.keys() == b.keys()
    changed = [c for c in a if a[c] != b[c]]
    assert changed and all(c.startswith("ect.") for c in changed), changed
    pa, pb = noisy[0].table("datalink_pg"), noisy[1].table("datalink_pg")
    assert pa["tick_release"] == pb["tick_release"] and pa["t_last_end_s"] == pb["t_last_end_s"]
