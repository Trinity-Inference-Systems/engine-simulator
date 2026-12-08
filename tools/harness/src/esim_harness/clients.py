"""Scoring client software against the engine's datalink and truth (faults and harness
design, Section 5.2): every value a client reports is checked against the instance of the
group it came from, every DTC list against the DM1 instances that reached the bus, and
silence and staleness against the broadcast schedule. A client is any program that turns a
capture into the JSON lines of the sample client (sensors design, Section 11.1)."""

from __future__ import annotations

import itertools
import statistics
import tomllib
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from esim_busclient.client import BUGS, Client, run_frames
from esim_busclient.groups import GROUPS
from esim_busclient.j1587 import (
    J1587_BUGS,
    J1587Client,
    Pid192Reassembler,
)
from esim_busclient.j1587 import (
    codes as parse_j1587_codes,
)
from esim_busclient.j1587 import (
    parse as parse_j1587_msg,
)
from esim_busclient.j1587 import (
    parse_log as parse_j1708_log,
)
from esim_busclient.j1587 import (
    value as j1587_value,
)
from esim_busclient.j1939 import parse_candump
from esim_conformance import runner

from . import catalogue, logs

# Time tolerance between a frame's capture timestamp (whole microseconds) and the logged
# end time of its group (s).
T_TOL = 2.0e-6
# Slack after three periods before a missing group must be reported stale (s): the client
# checks staleness at frame arrivals, at least every 20 ms on this engine.
STALE_SLACK_S = 0.1
STALE_PERIODS = 3.0

# Exposing scenarios of the seeded bugs (sensors design, Section 11.2); `m5-bam-seq` drops a
# TP.DT of the DM1 BAM with the M5 transport hook.
SCENARIOS = ("m4-roundtrip", "m4-cold-stale", "m4-source-address-1", "m5-bam-seq")
EXPOSING = {
    "stale": "m4-cold-stale",
    "scaling": "m4-roundtrip",
    "offset": "m4-roundtrip",
    "dm1_clear": "m4-roundtrip",
    "bam_len": "m4-roundtrip",
    "bam_seq": "m5-bam-seq",
    "address": "m4-source-address-1",
    "error_value": "m4-roundtrip",
}


@dataclass(frozen=True)
class Finding:
    """One discrepancy between a client's output and the engine."""

    kind: str
    t: float
    spn: int | None
    detail: str


def declared_spns() -> set[int]:
    """The SPNs the sample client decodes (its own group table)."""
    return {p.spn for g in GROUPS.values() for p in g.params}


def run_client(lines: list[str], bug: str | None = None) -> list[dict[str, Any]]:
    """The sample client's records for a capture (file mode)."""
    out: list[dict[str, Any]] = []
    frames = [p for p in (parse_candump(line) for line in lines) if p is not None]
    run_frames(frames, Client(bug), out.append)
    return out


def _latest(records: list[dict[str, Any]], t: float) -> dict[str, Any] | None:
    """The last record at or before `t` (records are in time order)."""
    lo, hi = 0, len(records)
    while lo < hi:
        mid = (lo + hi) // 2
        if records[mid]["t"] <= t + T_TOL:
            lo = mid + 1
        else:
            hi = mid
    return records[lo - 1] if lo else None


def _engine_sa(pg: dict[str, list[Any]]) -> int:
    counts: dict[int, int] = {}
    for sa, cause in zip(pg["sa"], pg["cause"], strict=True):
        if cause == 0:
            counts[sa] = counts.get(sa, 0) + 1
    if not counts:
        for sa in pg["sa"]:
            counts[sa] = counts.get(sa, 0) + 1
    return max(counts, key=lambda s: counts[s]) if counts else 0


def _dm1_active(d: logs.Dm1Instance) -> bool:
    return bool(d.dtcs or any(d.lamps))


def score(run: runner.Run, records: Iterable[dict[str, Any]], decoded: set[int]) -> list[Finding]:
    """Discrepancies of a client's `records` against `run`, for the SPNs in `decoded`."""
    records = list(records)
    pg, sp = run.table("datalink_pg"), run.table("datalink_spn")
    sa = _engine_sa(pg)
    lay = logs.layouts()
    info = {
        seq: (pgn, t_end, t_rel, cause)
        for seq, pgn, t_end, t_rel, cause in zip(
            pg["seq"], pg["pgn"], pg["t_last_end_s"], pg["t_release_s"], pg["cause"], strict=True
        )
    }
    params = {pgn: {p.spn: p for p in g.params} for pgn, g in lay.items()}
    by_spn: dict[int, list[dict[str, Any]]] = {}
    lists: list[dict[str, Any]] = []
    findings: list[Finding] = []
    for r in records:
        if "spn" in r:
            if r.get("sa") == sa:
                by_spn.setdefault(r["spn"], []).append(r)
            else:
                findings.append(
                    Finding(
                        "address",
                        float(r.get("t", 0.0)),
                        r.get("spn"),
                        f"unexpected source address {r.get('sa')}, engine is {sa}",
                    )
                )
        elif "dm1" in r:
            if r.get("sa") == sa:
                lists.append(r)
            else:
                findings.append(
                    Finding(
                        "address",
                        float(r.get("t", 0.0)),
                        None,
                        f"unexpected source address {r.get('sa')}, engine is {sa}",
                    )
                )
    for recs_list in by_spn.values():
        recs_list.sort(key=lambda r: float(r["t"]))
    lists.sort(key=lambda r: float(r["t"]))

    # Values: every logged instance of a decoded SPN.
    instances: dict[int, list[float]] = {}
    spn_pgn: dict[int, int] = {}
    missing_before_first: dict[int, tuple[float, int]] = {}
    for seq, spn, raw, state in zip(sp["seq"], sp["spn"], sp["raw"], sp["state"], strict=True):
        pgn, t_end, _, cause = info[seq]
        if spn not in decoded or spn not in params.get(pgn, {}):
            continue
        instances.setdefault(spn, []).append(t_end)
        if cause == 0:
            spn_pgn[spn] = pgn
        p = params[pgn][spn]
        rec = _latest(by_spn.get(spn, []), t_end)
        if rec is None:
            if spn not in missing_before_first:
                missing_before_first[spn] = (t_end, 1)
            else:
                t0, cnt = missing_before_first[spn]
                missing_before_first[spn] = (t0, cnt + 1)
            continue
        want = {0: "ok", 1: "ok", 2: "error", 3: "na"}[state]
        if rec["status"] != want:
            findings.append(
                Finding("status", t_end, spn, f"client {rec['status']}, engine sent {want}")
            )
        elif want == "ok":
            expected = raw * p.resolution + p.offset
            if rec["value"] is None or abs(rec["value"] - expected) > max(
                1e-9, 1e-6 * p.resolution
            ):
                findings.append(
                    Finding("value", t_end, spn, f"client {rec['value']}, engine sent {expected}")
                )
        elif rec["value"] is not None:
            findings.append(
                Finding(
                    "value",
                    t_end,
                    spn,
                    f"client reported value {rec['value']} with status {want}",
                )
            )
    for spn, ts in instances.items():
        if spn not in by_spn:
            findings.append(
                Finding("silent", ts[0], spn, f"{len(ts)} instances sent, none reported")
            )
        elif spn in missing_before_first:
            t0, cnt = missing_before_first[spn]
            findings.append(
                Finding("silent", t0, spn, f"{cnt} instances missed before first client report")
            )

    # Staleness: after three periods without an instance the value must not be `ok`.
    rel: dict[int, list[float]] = {}
    for pgn, _, t_rel, cause in info.values():
        if cause == 0:
            rel.setdefault(pgn, []).append(t_rel)
    period_of_pgn = {
        pgn: statistics.median(b - a for a, b in itertools.pairwise(sorted(ts)))
        for pgn, ts in rel.items()
        if len(ts) > 2
    }
    t_last_frame = max((t for _, t, _, _ in info.values()), default=0.0)
    for spn, ts in instances.items():
        period = period_of_pgn.get(spn_pgn.get(spn, -1), 0.0)
        if period <= 0.0:
            continue
        ends = [*sorted(ts), None]
        for a, b in itertools.pairwise(ends):
            assert a is not None
            due = a + STALE_PERIODS * period + STALE_SLACK_S
            if (b is None and due < t_last_frame) or (b is not None and b > due):
                rec = _latest(by_spn.get(spn, []), due)
                if rec is not None and rec["status"] == "ok":
                    findings.append(
                        Finding("stale", due, spn, f"no instance since {a:.3f} s, reported ok")
                    )

    # DTC lists: against the DM1 instances that reached the bus.
    dm1 = [d for d in logs.dm1_instances(run) if d.delivered]

    def as_client(d: logs.Dm1Instance) -> tuple[list[list[int]], dict[str, int]]:
        return [list(x) for x in d.dtcs], {"awl": d.lamps[0], "rsl": d.lamps[1]}

    # An engine may send no DM1 while no fault is active, so a fault list (or lit lamp) that is
    # not repeated for 3 DM1 periods has ended and the client must report it cleared.
    silence = STALE_PERIODS * 1.0
    cleared: tuple[list[list[int]], dict[str, int]] = ([], {"awl": 0, "rsl": 0})
    for d, nxt in itertools.pairwise([*dm1, None]):
        assert d is not None
        rec = _latest(lists, d.t_end)
        want = as_client(d)
        if rec is None or (rec["dm1"], rec["lamps"]) != want:
            got = None if rec is None else rec["dm1"]
            findings.append(Finding("dtc", d.t_end, None, f"client {got}, engine sent {want[0]}"))
        due = d.t_end + silence + STALE_SLACK_S
        if _dm1_active(d) and (
            (nxt is None and due < t_last_frame) or (nxt is not None and nxt.t_end > due)
        ):
            rec = _latest(lists, due)
            if rec is None or (rec["dm1"], rec["lamps"]) != cleared:
                findings.append(
                    Finding("dtc", due, None, f"no DM1 since {d.t_end:.3f} s, list not cleared")
                )
    for r in lists:
        prior = [d for d in dm1 if d.t_end <= r["t"] + T_TOL]
        ended = (
            bool(prior)
            and _dm1_active(prior[-1])
            and r["t"] - prior[-1].t_end > silence - T_TOL
            and (r["dm1"], r["lamps"]) == cleared
        )
        if not ended and (not prior or (r["dm1"], r["lamps"]) != as_client(prior[-1])):
            findings.append(
                Finding("dtc", r["t"], None, f"client reported {r['dm1']}, never delivered")
            )
    return sorted(findings, key=lambda f: f.t)


J1587_SCENARIOS = ("j1587-diag", "j1587-link")
J1587_EXPOSING = {
    "checksum": "j1587-link",
    "stale": "j1587-link",
    "scaling": "j1587-diag",
    "inactive_code": "j1587-diag",
}


def j1587_specs(variant: str) -> tuple[int, dict[int, tuple[float, bool, float]]]:
    """Loads `(mid, {pid: (resolution, signed, period_s)})` from `variant`'s J1587 sidecar."""
    if variant.startswith("ddc-s60"):
        path = runner.ROOT / "data" / "engines" / "ddc-s60" / "model" / f"{variant}.j1587.toml"
    elif variant.startswith("navistar-dt466"):
        path = (
            runner.ROOT
            / "data"
            / "engines"
            / "navistar-dt466"
            / "model"
            / "navistar-dt466.j1587.toml"
        )
    else:
        raise ValueError(f"{variant!r} has no J1587 message set")
    raw = tomllib.loads(path.read_text(encoding="utf-8"))
    mid = int(raw["node"]["mid"])
    specs: dict[int, tuple[float, bool, float]] = {}
    for p in raw["pid"]:
        specs[int(p["pid"])] = (
            float(p["resolution"]),
            bool(p["signed"]),
            float(p["period_ms"]) / 1000.0,
        )
    return mid, specs


def run_j1587_client(
    j1708_text: str,
    specs: dict[int, tuple[float, bool, float]],
    mid: int = 128,
    bug: str | None = None,
) -> list[dict[str, Any]]:
    """Feeds `j1708.log` text into [`J1587Client`] with periodic staleness checks."""
    client = J1587Client(specs, mid=mid, bug=bug)
    out: list[dict[str, Any]] = []
    for t, raw in parse_j1708_log(j1708_text):
        out.extend(client.check_stale(t))
        out.extend(client.feed(t, raw))
    return out


def score_j1587(
    run: runner.Run,
    records: Iterable[dict[str, Any]],
    specs: dict[int, tuple[float, bool, float]],
    mid: int = 128,
) -> list[Finding]:
    """Scores a J1587 client's records against `run`'s `j1708.log`."""
    recs = list(records)
    by_pid: dict[int, list[dict[str, Any]]] = {}
    code_recs: list[dict[str, Any]] = []
    findings: list[Finding] = []
    for r in recs:
        if r.get("mid") != mid:
            if "pid" in r or "codes" in r:
                findings.append(
                    Finding(
                        "address",
                        float(r.get("t", 0.0)),
                        int(r["pid"]) if "pid" in r else None,
                        f"unexpected MID {r.get('mid')}, engine is {mid}",
                    )
                )
            continue
        if "pid" in r:
            by_pid.setdefault(int(r["pid"]), []).append(r)
        elif "codes" in r:
            code_recs.append(r)
    for plist in by_pid.values():
        plist.sort(key=lambda r: float(r["t"]))
    code_recs.sort(key=lambda r: float(r["t"]))

    j1708_path = run.out / "j1708.log"
    frames = parse_j1708_log(j1708_path.read_text(encoding="utf-8"))
    valid_ts: dict[int, list[float]] = {}
    active_truth: set[tuple[bool, int, int]] = set()
    reasm = Pid192Reassembler()
    t_last = max((t for t, _ in frames), default=0.0)

    for t, raw in frames:
        try:
            msg_mid, params = parse_j1587_msg(raw)
        except ValueError:
            # Corrupted frame: a compliant client must drop it, never emit ok values or codes.
            for pid, plist in by_pid.items():
                if any(r["status"] == "ok" and abs(r["t"] - t) <= T_TOL for r in plist):
                    findings.append(
                        Finding("checksum", t, pid, "client decoded frame with invalid checksum")
                    )
            if any(abs(r["t"] - t) <= T_TOL for r in code_recs):
                findings.append(
                    Finding("checksum", t, 194, "client decoded PID 194 with invalid checksum")
                )
            continue
        if msg_mid != mid:
            continue
        for p in params:
            code_payload: bytes | None = None
            if p.pid == 194:
                code_payload = p.data
            elif p.pid == 192:
                done = reasm.feed(p.data, t)
                if done is not None and done[0] == 194:
                    code_payload = done[1]
            if code_payload is not None:
                try:
                    parsed_codes = parse_j1587_codes(code_payload)
                except ValueError:
                    continue
                if not parsed_codes:
                    active_truth.clear()
                else:
                    for c in parsed_codes:
                        key = (c.sid, c.ident, c.fmi)
                        if c.active:
                            active_truth.add(key)
                        else:
                            active_truth.discard(key)
                rec = _latest(code_recs, t)
                want = sorted(active_truth)
                got = [] if rec is None else [tuple(x) for x in rec["codes"]]
                if got != want:
                    findings.append(
                        Finding("dtc", t, 194, f"client codes {got}, bus active {want}")
                    )
            elif p.pid in specs:
                res, signed, _period = specs[p.pid]
                valid_ts.setdefault(p.pid, []).append(t)
                expected = j1587_value(p.data, res, signed)
                rec = _latest(by_pid.get(p.pid, []), t)
                if rec is None:
                    findings.append(Finding("silent", t, p.pid, "PID never reported"))
                elif rec["status"] != "ok":
                    findings.append(
                        Finding("status", t, p.pid, f"client {rec['status']}, valid frame sent")
                    )
                elif rec["value"] is None or abs(rec["value"] - expected) > max(1e-9, 1e-6 * res):
                    findings.append(
                        Finding("value", t, p.pid, f"client {rec['value']}, bus decoded {expected}")
                    )

    for pid, ts in valid_ts.items():
        period = specs[pid][2]
        if period <= 0.0:
            continue
        ends: list[float | None] = [*sorted(ts), None]
        for a, b in itertools.pairwise(ends):
            assert a is not None
            due = a + STALE_PERIODS * period + STALE_SLACK_S
            if (b is None and due < t_last) or (b is not None and b > due):
                rec = _latest(by_pid.get(pid, []), due)
                if rec is not None and rec["status"] == "ok":
                    findings.append(
                        Finding("stale", due, pid, f"no valid PID {pid} since {a:.3f} s")
                    )
    return sorted(findings, key=lambda f: f.t)


def jobs(variant: str = catalogue.VARIANT) -> dict[str, str]:
    """The exposing scenarios for `variant`, by name."""
    if variant == catalogue.VARIANT:
        return {n: (runner.SCENARIOS / f"{n}.toml").read_text(encoding="utf-8") for n in SCENARIOS}
    if variant == catalogue.IT4:
        return {
            n: (runner.SCENARIOS / f"{n}.toml")
            .read_text(encoding="utf-8")
            .replace(f'variant = "{catalogue.VARIANT}"', f'variant = "{catalogue.IT4}"')
            for n in SCENARIOS
        }
    cat = catalogue.load(catalogue.CATALOGUES[variant])
    pt = cat.points[0]
    coolant_target = "cts" if variant.startswith("ddc-s60") else "ect"
    diag_faults = [
        {
            "layer": "sensor",
            "target": coolant_target,
            "hook": "open_signal",
            "t_on_s": 0.5,
            "t_off_s": 2.5,
        }
    ]
    link_faults = [
        {
            "layer": "j1587",
            "target": "190",
            "hook": "bad_checksum",
            "t_on_s": 1.0,
            "t_off_s": 1.6,
        },
        {
            "layer": "j1587",
            "target": "190",
            "hook": "stop",
            "t_on_s": 2.5,
            "t_off_s": 4.5,
        },
    ]
    return {
        "j1587-diag": catalogue.scenario(pt, diag_faults, seed=1, duration_s=5.0, variant=variant),
        "j1587-link": catalogue.scenario(pt, link_faults, seed=1, duration_s=5.0, variant=variant),
    }


def campaign(runs: dict[str, runner.Run], variant: str = catalogue.VARIANT) -> dict[str, Any]:
    """The clean client and every seeded bug on every exposing scenario: findings by kind;
    a bug is detected when its exposing scenario yields a finding."""
    if variant not in (catalogue.VARIANT, catalogue.IT4):
        mid, specs = j1587_specs(variant)
        decoded_j1939 = declared_spns()
        table: dict[str, dict[str, dict[str, int]]] = {}
        examples: dict[str, dict[str, str]] = {}
        for bug in (None, *J1587_BUGS):
            name = bug or "clean"
            table[name] = {}
            for scn in J1587_SCENARIOS:
                run = runs[scn]
                j1708_text = (run.out / "j1708.log").read_text(encoding="utf-8")
                f = score_j1587(
                    run, run_j1587_client(j1708_text, specs, mid=mid, bug=bug), specs, mid=mid
                )
                if bug is None:
                    # Also verify the clean J1939 client on the same engine's CAN bus.
                    j1939_clean = score(run, run_client(run.lines()), decoded_j1939)
                    f = sorted([*f, *j1939_clean], key=lambda x: x.t)
                finding_counts: dict[str, int] = {}
                for x in f:
                    finding_counts[x.kind] = finding_counts.get(x.kind, 0) + 1
                table[name][scn] = finding_counts
                if f and (bug is None or J1587_EXPOSING[bug] == scn):
                    examples.setdefault(name, {})[scn] = (
                        f"{f[0].kind} at {f[0].t:.3f} s"
                        + (f" PID {f[0].spn}" if f[0].spn is not None else "")
                        + f": {f[0].detail}"
                    )
        detected = {b: bool(table[b][J1587_EXPOSING[b]]) for b in J1587_BUGS}
        clean_pass = all(not c for c in table["clean"].values())
        return {
            "variant": variant,
            "protocol": "j1587+j1939",
            "scenarios": list(J1587_SCENARIOS),
            "exposing": J1587_EXPOSING,
            "findings": table,
            "examples": examples,
            "detected": detected,
            "clean_passes": clean_pass,
        }

    decoded = declared_spns()
    table = {}
    examples = {}
    for bug in (None, *BUGS):
        name = bug or "clean"
        table[name] = {}
        for scn in SCENARIOS:
            f = score(runs[scn], run_client(runs[scn].lines(), bug), decoded)
            counts: dict[str, int] = {}
            for x in f:
                counts[x.kind] = counts.get(x.kind, 0) + 1
            table[name][scn] = counts
            if f and (bug is None or EXPOSING[bug] == scn):
                examples.setdefault(name, {})[scn] = (
                    f"{f[0].kind} at {f[0].t:.3f} s"
                    + (f" SPN {f[0].spn}" if f[0].spn is not None else "")
                    + f": {f[0].detail}"
                )
    detected = {b: bool(table[b][EXPOSING[b]]) for b in BUGS}
    clean_pass = all(not c for c in table["clean"].values())
    return {
        "variant": variant,
        "protocol": "j1939",
        "scenarios": list(SCENARIOS),
        "exposing": EXPOSING,
        "findings": table,
        "examples": examples,
        "detected": detected,
        "clean_passes": clean_pass,
    }


def write_markdown(result: dict[str, Any], path: Path) -> None:
    """Findings per client variant and scenario."""
    scns: list[str] = result["scenarios"]
    lines = ["| Client | " + " | ".join(scns) + " |", "|---|" + "---|" * len(scns)]
    for name, row in result["findings"].items():
        cells = []
        for s in scns:
            c = row[s]
            mark = ", ".join(f"{k} {v}" for k, v in sorted(c.items())) or "none"
            if name != "clean" and result["exposing"][name] == s:
                mark = f"**{mark}**"
            cells.append(mark)
        lines.append(f"| {name} | " + " | ".join(cells) + " |")
    lines.append("")
    for name, ex in result["examples"].items():
        for s, text in ex.items():
            lines.append(f"- {name} on {s}: {text}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
