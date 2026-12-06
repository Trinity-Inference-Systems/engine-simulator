"""Live bus: RT2, TT3, LB1 and the real-time determinism cases DT2 and DT3 (sensors design,
10.3, 10.4, 13.4). Marked `vcan`; they run only when `ESIM_VCAN` names an existing
interface (see docs/live-bus.md)."""

from __future__ import annotations

import itertools
import json
import subprocess
import sys
import time
import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest

from esim_conformance import runner
from esim_conformance.live import J1939Listener, Recorder

pytestmark = pytest.mark.vcan
DURATION = 120.0


@dataclass
class Live:
    run: runner.Run
    recorded: list[tuple[int, int, bytes]]
    j1939: list[tuple[int, int, bytes]]
    client: list[dict[str, Any]]
    client_err: str
    client_rc: int


@pytest.fixture(scope="module")
def live(vcan: str, binary: Path, tmp_path_factory: pytest.TempPathFactory) -> Live:
    del binary
    out = tmp_path_factory.mktemp("live")
    rec = Recorder(vcan)
    try:
        j = J1939Listener(vcan)
    except BaseException:
        rec.sock.close()
        raise
    rec.start()
    j.start()
    client: subprocess.Popen[bytes] | None = None
    client_rc = 0
    try:
        # The client writes to files: a pipe nobody reads during the run fills and stops it.
        cout, cerr = out / "client.jsonl", out / "client.err"
        cmd = [sys.executable, "-m", "esim_busclient", "--iface", vcan]
        with cout.open("w", encoding="utf-8") as fo, cerr.open("w", encoding="utf-8") as fe:
            proc = subprocess.Popen([*cmd, "--duration", str(DURATION + 3.0)], stdout=fo, stderr=fe)
            client = proc
            time.sleep(1.0)
            run = runner.run("m4-roundtrip.toml", out, "--iface", vcan, "--realtime")
            proc.wait(timeout=DURATION + 30.0)
            client_rc = proc.returncode or 0
        time.sleep(0.2)
    finally:
        if client is not None and client.poll() is None:
            client.terminate()
            try:
                client.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                client.kill()
                client.wait()
        rec.stop()
        j.stop()
    records = [
        json.loads(line) for line in cout.read_text(encoding="utf-8").splitlines() if line.strip()
    ]
    return Live(
        run,
        rec.frames,
        j.messages,
        records,
        cerr.read_text(encoding="utf-8"),
        client_rc,
    )


ENGINE_SOURCES = (0x00, 0xFE)


def test_tt3_live_timing(live: Live) -> None:
    """TT3: the recorded frame sequence equals `bus.log` minus the received frames; EEC1
    intervals by kernel receive time within 2 ms of 20 ms at the 99th percentile and 10 ms at
    most; tick-start lateness p99 ≤ 1 ms."""
    mine = [(i, d) for _, i, d in live.recorded if i & 0xFF in ENGINE_SOURCES]
    logged = [(i, d) for _, i, d in runner.frames(live.run.lines()) if i & 0xFF in ENGINE_SOURCES]
    assert mine == logged
    eec1 = [t for t, i, _ in live.recorded if i == 0x0CF00400]
    dev = sorted(abs((b - a) / 1e6 - 20.0) for a, b in itertools.pairwise(eec1))
    p99 = dev[round(0.99 * (len(dev) - 1))]
    assert len(eec1) > 5900 and p99 <= 2.0 and dev[-1] <= 10.0, (p99, dev[-1])
    lat = live.run.summary()["lateness"]["tick_start"]
    assert lat["p99_ns"] <= 1_000_000, lat


def test_rt2_kernel_transport(live: Live) -> None:
    """RT2: the kernel's J1939 stack (promiscuous socket) receives every DM1 and engine
    configuration payload equal to the logged payload, and sees the engine's address claim
    with its NAME."""
    pg = live.run.table("datalink_pg")
    want = [
        (p, bytes(pl))
        for p, pl in zip(pg["pgn"], pg["payload"], strict=True)
        if p in (65226, 65251)
    ]
    got = [(p, d) for p, sa, d in live.j1939 if p in (65226, 65251) and sa == 0]
    assert got == want
    assert (60928, 0, configured_name().to_bytes(8, "little")) in live.j1939


def configured_name() -> int:
    """The engine's 64-bit NAME from its datalink set, packed as J1939-81 lays it out
    (identity in bits 0-20, manufacturer code in 21-31, and so on)."""
    path = runner.ROOT / "data/engines/deere-4045/model/deere-4045-hf285-t3.j1939.toml"
    n = tomllib.loads(path.read_text())["node"]["name"]
    return (
        (n["identity"] & 0x1F_FFFF)
        | (n["manufacturer"] & 0x7FF) << 21
        | (n["ecu_instance"] & 7) << 32
        | (n["function_instance"] & 0x1F) << 35
        | (n["function"] & 0xFF) << 40
        | (n["vehicle_system"] & 0x7F) << 49
        | (n["vehicle_system_instance"] & 0xF) << 56
        | (n["industry_group"] & 7) << 60
        | int(n["arbitrary_address_capable"]) << 63
    )


def test_lb1_live_client(live: Live) -> None:
    """LB1: the correct client on the live bus reports every value within the quantisation
    bound of the datalink value of its instance; coolant `error` from the first ET1 after
    110.03 is active until the first ET1 after it heals; its DM1 list changes within 1 s of
    the fault manager's activation; HOURS answers arrive; no client exceptions.

    At the heal the engine sends no DM1 (J11, J20: silent while no fault is active, no all-clear
    DM1 at the change), so the client cannot see the heal on the bus; it clears its list by
    its own rule, three missed one-second DM1 periods after the last DM1. The heal criterion
    is that rule: the list empties after the heal and within 3 s (plus 0.1 s) of the last
    DM1 sent before it."""
    assert live.client_rc == 0 and live.client_err == ""
    pg, sp = live.run.table("datalink_pg"), live.run.table("datalink_spn")
    end = dict(zip(pg["seq"], pg["t_last_end_s"], strict=True))
    by_spn: dict[int, list[tuple[float, float, int]]] = {}
    for q, s, v, st in zip(sp["seq"], sp["spn"], sp["value"], sp["state"], strict=True):
        by_spn.setdefault(s, []).append((end[q], v, st))
    # Align the client's kernel timestamps to the simulation clock on EEC1.
    first = next(r for r in live.client if r.get("spn") == 190)
    t190 = by_spn[190][0][0]
    offset = first["t"] - t190
    res = {
        190: 0.125,
        110: 1.0,
        100: 4.0,
        102: 2.0,
        105: 1.0,
        108: 0.5,
        157: 1 / 256,
        168: 0.05,
        183: 0.05,
        91: 0.4,
    }
    checked = 0
    for r in live.client:
        if "spn" not in r or r["spn"] not in res or r["status"] != "ok":
            continue
        t = r["t"] - offset
        inst = min(by_spn[r["spn"]], key=lambda x: abs(x[0] - t))
        assert abs(inst[0] - t) < 0.005, (r, inst)
        assert abs(r["value"] - inst[1]) <= res[r["spn"]] / 2 * (1 + 1e-9), (r, inst)
        checked += 1
    assert checked > 100
    ev = live.run.table("events")
    act = next(
        t
        for t, k, s in zip(ev["t_s"], ev["kind"], ev["source"], strict=True)
        if k == "dtc_active" and s == "110.3"
    )
    heal = next(
        t
        for t, k, s in zip(ev["t_s"], ev["kind"], ev["source"], strict=True)
        if k == "dtc_healed" and s == "110.3"
    )
    et1 = sorted(t for t, _, _ in by_spn[110])
    first_err = next(t for t in et1 if t > act)
    first_ok = next(t for t in et1 if t > heal)
    ect = [(r["t"] - offset, r["status"]) for r in live.client if r.get("spn") == 110]
    assert any(abs(t - first_err) < 0.005 and s == "error" for t, s in ect)
    assert any(abs(t - first_ok) < 0.005 and s == "ok" for t, s in ect)
    dm1 = [r["t"] - offset for r in live.client if "dm1" in r]
    assert any(0 <= d - act <= 1.0 + 0.1 for d in dm1), act
    dm1_ends = [e for p, e in zip(pg["pgn"], pg["t_last_end_s"], strict=True) if p == 65226]
    last = max(e for e in dm1_ends if e <= heal)
    cleared = [r["t"] - offset for r in live.client if r.get("dm1") == []]
    assert any(heal <= d <= last + 3.0 + 0.1 for d in cleared), (heal, last, cleared)
    assert any(r.get("spn") == 247 and r["status"] == "ok" for r in live.client)


def test_dt3_replay_reproduces_the_live_run(live: Live, tmp_path: Path) -> None:
    """DT3: an as-fast-as-possible run given the live run's receive journal reproduces its
    `bus.log` and logs byte for byte; the event log is equal but for the real-time lateness
    events, which only a real-time run has."""
    replay = runner.run(
        "m4-roundtrip.toml", tmp_path / "replay", "--replay", str(live.run.out / "rx.log")
    )
    assert any(" 18EA00F9#" in line for line in live.run.lines("rx.log"))
    # A parameter set or scenario edited between the two runs changes the identity, and
    # with it every Parquet file; that is not a determinism failure.
    assert replay.identity() == live.run.identity(), "inputs changed between the runs"
    for name in runner.OUTPUTS:
        if name != "events.parquet":
            assert replay.sha256(name) == live.run.sha256(name), name
    a, b = live.run.table("events"), replay.table("events")
    keep = [i for i, k in enumerate(a["kind"]) if k != "rt_lateness"]
    assert {c: [a[c][i] for i in keep] for c in a} == b


def test_dt2_realtime_equals_afap(vcan: str, binary: Path, tmp_path: Path) -> None:
    """DT2: a real-time run with no client input gives the same `bus.log` as the
    as-fast-as-possible run."""
    rt = runner.run("m4-source-address-1.toml", tmp_path / "rt", "--iface", vcan, "--realtime")
    afap = runner.run("m4-source-address-1.toml", tmp_path / "afap")
    assert rt.sha256("bus.log") == afap.sha256("bus.log")
