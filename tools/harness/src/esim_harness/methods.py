"""Scoring diagnostic methods (faults and harness design, Section 5.1): detection time,
false alarms and isolation correctness against the injected faults, with the controller's
own diagnosis (its DM1 on the bus, matched to a fault dictionary) as the reference method.

A method reads a run's measured and datalink logs and returns decisions in time order:
an alarm flag and the set of catalogue faults it cannot tell apart. The scorer needs only
the decisions and the ground truth in the run's event log."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from esim_busclient import j1587
from esim_conformance import runner

from . import clients, logs, runs
from .catalogue import CATALOGUES, VARIANT, Catalogue, load, scenario
from .matrix import DURATION_S, ONSET_S, Matrix, _code_key

SEED = 22
RAMP_S = 10.0
DM1_SILENCE_S = 3.0
# Hooks with a numeric magnitude that the runner ramps (faults and harness design, 4.2).
RAMPABLE = frozenset(
    {
        "area_factor",
        "fouling",
        "eta_factor",
        "flow_factor",
        "viscosity_factor",
        "response_factor",
        "displacement_factor",
        "fuel_factor",
        "leak_area",
        "soot_g",
        "ash_g",
        "offset",
        "bias",
        "gain",
        "series_resistance",
        "supply_offset",
        "adc_gain",
        "adc_offset",
        "location_offset",
        "noise",
    }
)


@dataclass(frozen=True)
class Decision:
    """A method's state from time `t` on."""

    t: float
    alarm: bool
    candidates: frozenset[str] = frozenset()


@dataclass(frozen=True)
class Truth:
    """The injected fault of a run (`None` for a fault-free run) and its onset (s)."""

    fault: str | None
    onset: float


@dataclass
class Score:
    """How a method did on one run."""

    detected: bool
    detection_s: float | None
    false_alarms: int
    isolated: bool
    candidates: list[str] = field(default_factory=list)


def truth_of(run: runner.Run) -> Truth:
    """The first injected fault of a run, from its `fault_on` event."""
    for e in logs.events(run):
        if e["kind"] == "fault_on":
            return Truth(e["payload"].get("id") or None, float(e["t"]))
    return Truth(None, float("inf"))


def score(truth: Truth, decisions: list[Decision]) -> Score:
    """Detection: alarm active at or after the onset (including a sticky false alarm that
    stays active past onset); false alarms: rising edges before the onset (every alarm of a
    fault-free run); isolation: detected, alarmed at end, and the final candidate set holds
    the injected fault."""
    false_alarms = 0
    detection: float | None = None
    previous = False
    for d in decisions:
        if d.t < truth.onset:
            if d.alarm and not previous:
                false_alarms += 1
        else:
            if previous and d.t > truth.onset and detection is None:
                detection = 0.0
            if d.alarm and detection is None:
                detection = d.t - truth.onset
        previous = d.alarm
    if previous and detection is None and math.isfinite(truth.onset):
        detection = 0.0
    final = decisions[-1] if decisions else Decision(0.0, False)
    isolated = (
        truth.fault is not None
        and detection is not None
        and final.alarm
        and truth.fault in final.candidates
    )
    return Score(
        detected=detection is not None,
        detection_s=detection,
        false_alarms=false_alarms,
        isolated=isolated,
        candidates=sorted(final.candidates),
    )


def dictionary(m: Matrix) -> dict[str, dict[str, frozenset[str]]]:
    """Per point, the fault dictionary of the DTC method: the set of codes each fault sets
    in the matrix runs, mapped to the faults that set exactly that set. A fault whose run
    the monitor stopped sets no codes and is left out."""
    out: dict[str, dict[str, frozenset[str]]] = {}
    for p in m.points:
        table: dict[str, set[str]] = {}
        for f in m.single():
            codes = m.at(p.id, f.id).entries.get("DTC", ".")
            if codes != ".":
                table.setdefault(codes, set()).add(f.id)
        out[p.id] = {k: frozenset(v) for k, v in table.items()}
    return out


def _j1587_mid_for(run: runner.Run, mid: int | None) -> int:
    if mid is not None:
        return mid
    if (run.out / "truth.parquet").is_file():
        variant = run.identity().get("esim.variant")
        if variant:
            try:
                return clients.j1587_specs(variant)[0]
            except ValueError:
                pass
    return 128


def _j1587_dtc_method(
    run: runner.Run, table: dict[str, frozenset[str]], mid: int | None = None
) -> list[Decision]:
    """Controller diagnosis as a J1587 client sees it from `j1708.log` PID 194 messages."""
    log = run.out / "j1708.log"
    if not log.is_file():
        return []
    want_mid = _j1587_mid_for(run, mid)
    out: list[Decision] = []
    active: set[str] = set()
    reasm = j1587.Pid192Reassembler()
    for t, raw in j1587.parse_log(log.read_text(encoding="utf-8")):
        try:
            msg_mid, params = j1587.parse(raw)
        except ValueError:
            continue
        if msg_mid != want_mid:
            continue
        for p in params:
            payload: bytes | None = None
            if p.pid == 194:
                payload = p.data
            elif p.pid == 192:
                done = reasm.feed(p.data, t)
                if done is not None and done[0] == 194:
                    payload = done[1]
            if payload is None:
                continue
            try:
                parsed = j1587.codes(payload)
            except ValueError:
                continue
            if not parsed:
                active.clear()
            else:
                for c in parsed:
                    name = f"{'s' if c.sid else 'p'}{c.ident}.{c.fmi}"
                    if c.active:
                        active.add(name)
                    else:
                        active.discard(name)
            key = " ".join(sorted(active, key=_code_key))
            out.append(Decision(t, bool(active), table.get(key, frozenset())))
    return out


def dtc_method(
    run: runner.Run, table: dict[str, frozenset[str]], mid: int | None = None
) -> list[Decision]:
    """The controller's diagnosis as a client sees it: from J1587 PID 194 when `j1708.log`
    exists (engines 2 and 3), else from delivered J1939 DM1 frames (engine 1), clearing an
    active J1939 DM1 list after 3 s of DM1 silence."""
    if (run.out / "j1708.log").is_file():
        return _j1587_dtc_method(run, table, mid=mid)
    dm1s = [d for d in logs.dm1_instances(run) if d.delivered]
    pg = run.table("datalink_pg")
    t_last_frame = max(pg["t_last_end_s"], default=0.0)
    out: list[Decision] = []
    for idx, d in enumerate(dm1s):
        codes = " ".join(
            sorted({f"{s}.{f}" for s, f, _ in d.dtcs}, key=lambda c: tuple(map(int, c.split("."))))
        )
        out.append(Decision(d.t_end, bool(d.dtcs), table.get(codes, frozenset())))
        if d.dtcs:
            next_t = dm1s[idx + 1].t_end if idx + 1 < len(dm1s) else t_last_frame
            clear_t = d.t_end + DM1_SILENCE_S
            if next_t > clear_t:
                out.append(Decision(clear_t, False))
    return out


def jobs(cat: Catalogue) -> dict[str, str]:
    """The test runs of the method campaign: every fault at every point, ramped on over
    `RAMP_S` where its hook ramps, with a seed the dictionary did not see, at the plant
    level the fault needs; one fault-free run per point and level."""
    out: dict[str, str] = {}
    levels = sorted({f.level for f in cat.faults} | {"mean_value"})
    for p in cat.points:
        for lv in levels:
            name = f"m-{p.id}--nominal" + ("-ca" if lv == "crank_angle" else "")
            out[name] = scenario(
                p, [], seed=SEED, duration_s=DURATION_S, level=lv, variant=cat.variant
            )
        for f in cat.faults:
            t = f.table()
            t["t_on_s"] = ONSET_S
            if f.hook in RAMPABLE:
                t["ramp_s"] = RAMP_S
            out[f"m-{p.id}--{f.id}"] = scenario(
                p, [t], seed=SEED, duration_s=DURATION_S, level=f.level, variant=cat.variant
            )
    return out


def campaign(m: Matrix, out: Path, workers: int = 8, variant: str = VARIANT) -> dict[str, Any]:
    """The DTC method on the campaign's runs for `variant`: per point and fault, detection,
    detection time, false alarms and isolation; totals per layer. Runs stopped by the
    invariant monitor are recorded as `stopped` and excluded from totals."""
    cat = load(CATALOGUES[variant])
    done = runs.run_all(jobs(cat), out, workers)
    table = dictionary(m)
    mid: int | None = None
    try:
        mid = clients.j1587_specs(variant)[0]
    except ValueError:
        mid = None
    rows: list[dict[str, Any]] = []
    for name, run in sorted(done.items()):
        point = name.removeprefix("m-").split("--")[0]
        fid = name.split("--")[1]
        layer = "none" if fid.startswith("nominal") else cat.fault(fid).layer
        if run.summary().get("violation"):
            rows.append(
                {
                    "point": point,
                    "fault": fid,
                    "layer": layer,
                    "stopped": True,
                    "detected": False,
                    "detection_s": None,
                    "false_alarms": 0,
                    "isolated": False,
                    "unique": False,
                    "candidates": [],
                }
            )
            continue
        s = score(truth_of(run), dtc_method(run, table[point], mid=mid))
        rows.append(
            {
                "point": point,
                "fault": fid,
                "layer": layer,
                "stopped": False,
                "detected": s.detected,
                "detection_s": s.detection_s,
                "false_alarms": s.false_alarms,
                "isolated": s.isolated,
                "unique": s.isolated and len(s.candidates) == 1,
                "candidates": s.candidates,
            }
        )
    totals: dict[str, dict[str, int]] = {}
    for r in rows:
        t = totals.setdefault(
            r["layer"],
            {
                "runs": 0,
                "stopped": 0,
                "detected": 0,
                "isolated": 0,
                "unique": 0,
                "false_alarms": 0,
            },
        )
        if r["stopped"]:
            t["stopped"] += 1
            continue
        t["runs"] += 1
        t["detected"] += int(r["detected"])
        t["isolated"] += int(r["isolated"])
        t["unique"] += int(r["unique"])
        t["false_alarms"] += r["false_alarms"]
    return {"rows": rows, "totals": totals}


def write_markdown(result: dict[str, Any], path: Path) -> None:
    """Totals per layer, then the detected runs with their times and candidates."""
    lines = [
        "| Layer | Runs | Stopped | Detected | Isolated | Uniquely | False alarms |",
        "|---|---|---|---|---|---|---|",
    ]
    for layer, t in result["totals"].items():
        lines.append(
            f"| {layer} | {t['runs']} | {t.get('stopped', 0)} | {t['detected']} "
            f"| {t['isolated']} | {t['unique']} | {t['false_alarms']} |"
        )
    lines += ["", "| Point | Fault | Detection (s) | Candidates |", "|---|---|---|---|"]
    for r in result["rows"]:
        if r["detected"]:
            lines.append(
                f"| {r['point']} | {r['fault']} | {r['detection_s']:.2f} | "
                f"{', '.join(r['candidates']) or 'none'} |"
            )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
