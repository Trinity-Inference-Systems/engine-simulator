"""Message timing on the simulation clock (sensors design, Section 10.3)."""

from __future__ import annotations

import itertools
import json
import math
import tomllib
from collections import defaultdict
from pathlib import Path

from .runner import ROOT, Run, frames

SET = ROOT / "data" / "engines" / "deere-4045" / "model" / "deere-4045-hf285-t3.j1939.toml"
CLAIM_MS = 0
TICK_NS = 1_000_000
DM1 = 65226
ADDRESS_CLAIMED = 60928
PGN_ACK = 59392


def periodic_groups(path: Path = SET) -> dict[int, tuple[int, int]]:
    """Periodic groups of the message set: PGN → (period ms, phase ms)."""
    doc = tomllib.loads(path.read_text(encoding="utf-8"))
    return {
        g["pgn"]: (g["period_ms"], g.get("phase_ms", 0)) for g in doc["group"] if "period_ms" in g
    }


def supported_pgns(path: Path = SET) -> set[int]:
    """Every PGN the message set answers on request (its configured groups plus ACL)."""
    doc = tomllib.loads(path.read_text(encoding="utf-8"))
    return {int(g["pgn"]) for g in doc["group"]} | {ADDRESS_CLAIMED}


def node_settings(path: Path = SET) -> tuple[int, bool, int]:
    """The node's timing rules: broadcast start after the claim (ms), DM1 only while a fault
    is active, and the request service cycle (ms, 0 = answered in the delivery tick)."""
    node = tomllib.loads(path.read_text(encoding="utf-8"))["node"]
    return (
        node["broadcast_start_ms"],
        node.get("dm1_only_when_active", False),
        node.get("request_cycle_ms", 0),
    )


def _answers_request(pg: dict[str, list[object]], i: int, req: int, req_sa: int) -> bool:
    pgn = int(pg["pgn"][i])  # type: ignore[arg-type]
    if pgn == req:
        return True
    if pgn != PGN_ACK:
        return False
    payload = bytes(pg["payload"][i])  # type: ignore[arg-type]
    if len(payload) != 8 or payload[5:8] != req.to_bytes(3, "little"):
        return False
    da = int(pg["da"][i])  # type: ignore[arg-type]
    # J1939-21 §5.4.4 sends ACK with DA=0xFF (GLOBAL) and byte 5 (data[4]) = requester SA;
    # also allow DA == req_sa while older captures transition.
    return (da == 0xFF and payload[4] == req_sa) or da == req_sa


def check(
    run: Run,
    duration_s: float,
    jitter: dict[int, int] | None = None,
    message_set: Path = SET,
    engine_sa: int = 0,
) -> list[str]:
    """Every item of Section 10.3 on an as-fast-as-possible run, with the node rules of the
    message set (broadcast start, DM1 only while a fault is active, request service cycle);
    returns the failures."""
    jitter = jitter or {}
    start_ms, dm1_when_active, cycle_ms = node_settings(message_set)
    supported = supported_pgns(message_set)
    start = CLAIM_MS + start_ms
    bad: list[str] = []
    fr = frames(run.lines())
    engine = [f for f in fr if f[1] & 0xFF in (engine_sa, 0xFE)]
    if not engine:
        return ["no engine frames"]
    first = engine[0]
    expected_claim = 0x18EEFF00 | (engine_sa & 0xFF)
    if first[1] != expected_claim or not (0 < first[0] <= TICK_NS):
        bad.append(f"first frame {first[1]:08X} at {first[0]} ns")
    early = [f for f in engine[1:] if f[0] < start * TICK_NS and (f[1] >> 8) & 0xFFFF != 0xEEFF]
    if early:
        bad.append(f"{len(early)} engine frames before {start} ms")
    pg = run.table("datalink_pg")
    rows = defaultdict(list)
    for i in range(len(pg["seq"])):
        if pg["cause"][i] == 0:
            rows[pg["pgn"][i]].append(i)
    bam_busy: list[tuple[int, int]] = []
    for i in range(len(pg["seq"])):
        if pg["transport"][i] == 1:
            bam_busy.append((pg["tick_release"][i], round(pg["t_last_end_s"][i] * 1e3)))
    for pgn, (period, phase) in periodic_groups(message_set).items():
        idx = sorted(rows.get(pgn, []), key=lambda i: pg["seq"][i])
        if duration_s * 1000.0 + 1e-9 < start + phase:
            expect_n = 0
        else:
            expect_n = max(
                0,
                math.floor((duration_s - (start + phase) / 1000) / (period / 1000) + 1e-9) + 1,
            )
        # With DM1 only while a fault is active (J11), the instances are a subset of the
        # schedule, each on its slot.
        subset = pgn == DM1 and dm1_when_active
        if len(idx) != expect_n and not (subset and len(idx) <= expect_n):
            bad.append(f"PGN {pgn}: {len(idx)} instances, expected {expect_n}")
        j = jitter.get(pgn, 0)
        for n, i in enumerate(idx):
            rel = pg["tick_release"][i]
            slot = max(0, (rel - start - phase) // period) if subset else n
            sched = start + phase + slot * period
            ok = sched <= rel <= sched + j
            if not ok and pg["transport"][i] == 1:
                # A BAM waits for the session in progress and starts in the tick of its last
                # packet (J12): the release is that packet's tick.
                ok = any(a <= sched <= b and rel - 1 <= b <= rel + 1 for a, b in bam_busy)
            if not ok:
                bad.append(f"PGN {pgn} instance {n}: released at {rel} ms, scheduled {sched}")
            if pg["transport"][i] == 0:
                lat = pg["t_first_end_s"][i] - pg["t_release_s"][i]
                if lat > 0.002 + 1e-12:
                    bad.append(f"PGN {pgn} instance {n}: end - release {lat * 1e3:.3f} ms")
        # Intervals between successive single-frame instances. When DM1 is only sent while
        # active, separate fault episodes span multiple slots, so compare against the slot
        # separation rather than a single period.
        for a, b in itertools.pairwise(idx):
            if pg["transport"][a] or pg["transport"][b]:
                continue
            dt = pg["t_last_end_s"][b] - pg["t_last_end_s"][a]
            slots = (
                max(
                    1,
                    (pg["tick_release"][b] - start - phase) // period
                    - (pg["tick_release"][a] - start - phase) // period,
                )
                if subset
                else 1
            )
            if abs(dt - slots * period / 1000) > 0.002 + j / 1000 + 1e-12:
                bad.append(f"PGN {pgn}: interval {dt * 1e3:.3f} ms (slots {slots})")
    # BAM: TP.DT released 50 ms apart from the TP.CM's release (the record's), each ending
    # within 2 ms of its release; one session at a time, sequential 1..N, no dropped tail.
    sessions: list[list[int]] = []
    remaining = 0
    expected_seq = 1
    for t, ident, data in engine:
        pf, da = (ident >> 16) & 0xFF, (ident >> 8) & 0xFF
        if pf == 0xEC and da == 0xFF:
            if len(data) < 4:
                bad.append(f"short TP.CM frame at {t} ns (len {len(data)})")
                continue
            if data[0] == 0x20:
                if remaining > 0:
                    bad.append(f"BAM at {t} ns while another is open ({remaining} packets left)")
                if data[3] == 0:
                    bad.append(f"BAM at {t} ns announces 0 packets")
                sessions.append([])
                remaining = data[3]
                expected_seq = 1
        elif pf == 0xEB and da == 0xFF:
            if len(data) < 1:
                bad.append(f"short TP.DT frame at {t} ns")
                continue
            if not sessions or remaining <= 0:
                bad.append(f"orphan TP.DT at {t} ns without an open BAM")
                continue
            seq_num = data[0]
            if seq_num != expected_seq:
                bad.append(f"BAM TP.DT at {t} ns has seq {seq_num}, expected {expected_seq}")
            expected_seq += 1
            sessions[-1].append(t)
            remaining -= 1
    if remaining > 0:
        bad.append(f"BAM ended incomplete with {remaining} packets missing")
    bam_rel = sorted(
        pg["tick_release"][i] for i in range(len(pg["seq"])) if pg["transport"][i] == 1
    )
    if len(bam_rel) != len(sessions):
        bad.append(f"{len(sessions)} BAM sessions on the bus, {len(bam_rel)} logged")
    for r, dts in zip(bam_rel, sessions, strict=False):
        for n, t in enumerate(dts, start=1):
            rel_ns = (r + 50 * n) * TICK_NS
            if not rel_ns <= t <= rel_ns + 2 * TICK_NS:
                bad.append(f"BAM from tick {r}: packet {n} ends at {t} ns")
    # Answers to requests in the delivery tick, or at the next point of the request service
    # cycle where the set has one (J13); the address claim is answered at once.
    rx = [
        f
        for f in fr
        if (f[1] & 0xFF) != engine_sa
        and ((f[1] >> 16) & 0xFF) == 0xEA
        and ((f[1] >> 8) & 0xFF) in (engine_sa, 0xFF)
    ]
    for t, ident, data in rx:
        if len(data) < 3:
            bad.append(f"short request frame at {t} ns (len {len(data)})")
            continue
        k = t // TICK_NS
        req_sa = ident & 0xFF
        req = data[0] | data[1] << 8 | data[2] << 16
        due = (k // cycle_ms + 1) * cycle_ms if cycle_ms and req != ADDRESS_CLAIMED else k
        ans = [
            i
            for i in range(len(pg["seq"]))
            if pg["cause"][i] in (1, 2)
            and pg["tick_release"][i] == due
            and _answers_request(pg, i, req, req_sa)
        ]
        if not ans and not _unsupported_global(run, k, req, supported):
            bad.append(f"request for PGN {req} at tick {k} not answered at tick {due}")
    return bad


def _unsupported_global(run: Run, k: int, req: int, supported: set[int]) -> bool:
    if req in supported:
        return False
    ev = run.table("events")
    for i in range(len(ev["tick"])):
        if ev["tick"][i] != k or ev["kind"][i] != "request_rx":
            continue
        try:
            body = json.loads(ev["payload"][i])
        except (TypeError, ValueError):
            continue
        if body.get("da") == 0xFF and body.get("pgn") == req:
            return True
    return False
