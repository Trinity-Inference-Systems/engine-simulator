"""Message timing TT1 and TT2 on the simulation clock (sensors design, 10.3, 13.4)."""

from __future__ import annotations

from pathlib import Path

import pytest

from esim_conformance import runner, timing


def _et1_first() -> int:
    """First ET1 release (ms): broadcast start after the claim plus ET1's phase."""
    return timing.node_settings()[0] + timing.periodic_groups()[65262][1]


def test_tt1_schedule_round_trip(rt_run: runner.Run) -> None:
    """TT1 on `m4-roundtrip`: claim first and alone before the broadcast start, releases
    exactly on schedule with the expected instance counts (DM1 only while a fault is
    active), frame end within 2 ms of release, intervals within P ± 2 ms, BAM packets 50 ms
    apart one session at a time, answers on the request service cycle."""
    assert timing.check(rt_run, 120.0) == []


def test_tt1_schedule_cold_start(cold: runner.Run) -> None:
    """TT1 on `m4-cold-stale` (ET1 stopped from 30 s by the datalink hook: its instances end
    there, every other group on schedule)."""
    bad = timing.check(cold, 60.0)
    assert [b for b in bad if not b.startswith("PGN 65262")] == []
    pg = cold.table("datalink_pg")
    et1 = [t for p, t in zip(pg["pgn"], pg["tick_release"], strict=True) if p == 65262]
    assert et1 == [_et1_first() + 1000 * n for n in range(30)]


@pytest.fixture(scope="module")
def jittered(
    binary: Path, tmp_path_factory: pytest.TempPathFactory
) -> tuple[runner.Run, runner.Run]:
    base = (runner.SCENARIOS / "m4-source-address-1.toml").read_text()
    d = tmp_path_factory.mktemp("jitter")
    (d / "base.toml").write_text(base)
    (d / "jit.toml").write_text(base + "\n[j1939]\njitter = [{ pgn = 65262, ticks = 3 }]\n")
    return runner.run(d / "base.toml", d / "base"), runner.run(d / "jit.toml", d / "jit")


def test_tt2_jitter(jittered: tuple[runner.Run, runner.Run]) -> None:
    """TT2: jitter of 3 ticks on ET1 releases instance n at φ + nP + δ_n with δ_n in {0…3}
    ms, without drift; every other group's releases and frame end times are unchanged."""
    base, jit = jittered
    a, b = base.table("datalink_pg"), jit.table("datalink_pg")
    et1 = [t for p, t in zip(b["pgn"], b["tick_release"], strict=True) if p == 65262]
    deltas = [t - (_et1_first() + 1000 * n) for n, t in enumerate(et1)]
    assert len(et1) == 20 and all(0 <= d <= 3 for d in deltas) and len(set(deltas)) > 1

    def others(t: dict[str, list[object]]) -> list[tuple[object, ...]]:
        return [
            (p, r, e)
            for p, r, e in zip(t["pgn"], t["tick_release"], t["t_last_end_s"], strict=True)
            if p != 65262
        ]

    assert others(a) == others(b)


@pytest.fixture(scope="module")
def all_clear(binary: Path, tmp_path_factory: pytest.TempPathFactory) -> runner.Run:
    base = (runner.SCENARIOS / "m4-roundtrip.toml").read_text()
    d = tmp_path_factory.mktemp("all_clear")
    (d / "s.toml").write_text(base + "\n[j1939]\ndm1_all_clear = true\n")
    return runner.run(d / "s.toml", d / "out")


def _empty_times(run: runner.Run) -> list[float]:
    """Times at which the controller's active list becomes empty."""
    ev = run.table("events")
    active: set[str] = set()
    out = []
    for t, k, s in zip(ev["t_s"], ev["kind"], ev["source"], strict=True):
        if k == "dtc_active":
            active.add(s)
        elif k == "dtc_healed" and s in active:
            active.discard(s)
            if not active:
                out.append(t)
    return out


def test_dm1_at_the_heal(rt_run: runner.Run, all_clear: runner.Run) -> None:
    """J20: nominally the engine sends no DM1 on the change to no active fault (no record of
    cause 3); with the scenario option `[j1939] dm1_all_clear` it sends one DM1 without
    codes at each such change, within one controller step, and nothing else changes on
    the schedule."""
    pg = rt_run.table("datalink_pg")
    assert 3 not in pg["cause"]
    alt, sp = all_clear.table("datalink_pg"), all_clear.table("datalink_spn")
    changes = [
        (r / 1000.0, q)
        for q, p, r, c in zip(
            alt["seq"], alt["pgn"], alt["tick_release"], alt["cause"], strict=True
        )
        if c == 3
    ]
    assert all(p == 65226 for p, c in zip(alt["pgn"], alt["cause"], strict=True) if c == 3)
    empties = _empty_times(all_clear)
    assert len(empties) >= 2 and len(changes) == len(empties)
    for (t, q), te in zip(changes, empties, strict=True):
        assert 0.0 <= t - te <= 0.011, (t, te)
        assert not [u for s, u in zip(sp["seq"], sp["unit"], strict=True) if s == q and u == "dtc"]
    periodic = [
        (p, r) for p, r, c in zip(pg["pgn"], pg["tick_release"], pg["cause"], strict=True) if c == 0
    ]
    alt_periodic = [
        (p, r)
        for p, r, c in zip(alt["pgn"], alt["tick_release"], alt["cause"], strict=True)
        if c == 0
    ]
    assert periodic == alt_periodic


def test_tt1_two_separate_single_frame_dm1_episodes(binary: Path, tmp_path: Path) -> None:
    """With DM1 sent only while a fault is active, two separate single-frame fault episodes
    separated by silence stay on the DM1 slot grid and pass `timing.check`."""
    base = (runner.SCENARIOS / "m4-source-address-1.toml").read_text()
    scenario = (
        base.replace("source_address = 1\n", "")
        + '\n[[fault]]\nlayer = "sensor"\ntarget = "ect"\nhook = "open_signal"\n'
        + "t_on_s = 2.0\nt_off_s = 5.0\n"
        + '\n[[fault]]\nlayer = "sensor"\ntarget = "ect"\nhook = "open_signal"\n'
        + "t_on_s = 12.0\nt_off_s = 15.0\n"
    )
    path = tmp_path / "two-episodes.toml"
    path.write_text(scenario)
    run = runner.run(path, tmp_path / "out")
    from itertools import pairwise

    pg = run.table("datalink_pg")
    dm1_ticks = [
        r
        for p, r, c in zip(pg["pgn"], pg["tick_release"], pg["cause"], strict=True)
        if p == 65226 and c == 0
    ]
    assert len(dm1_ticks) >= 4 and max(b - a for a, b in pairwise(dm1_ticks)) > 2000
    assert timing.check(run, 20.0) == []
