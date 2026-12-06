"""Independent decoder round trip (sensors design, Section 10.2).

Every row of `datalink_spn` is compared with the value pretty_j1939 decodes from `bus.log`
for the same group instance, matched by order of appearance of PGN and source. The decoder
uses the project's database `data/deere-j1939db.json`, written by hand from the cited
layout pages, never generated from the encoder's tables.
"""

from __future__ import annotations

import json
import re
import tomllib
from collections import defaultdict
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path
from typing import Any

import pretty_j1939.describe as pj

from .runner import ROOT, Run, frames

DB = Path(__file__).resolve().parents[2] / "data" / "deere-j1939db.json"
LAMP = {"Off": 0, "On": 1, "Error": 2, "Not Available": 3}
LAMP_LABEL = {
    1213: "Malfunction Indicator Lamp Status",
    623: "Red Stop Lamp Status",
    624: "Amber Warning Lamp Status",
    987: "Protect Lamp Status",
}
DTC_RE = re.compile(r"SPN (\d+) \(.*\), FMI (\d+), OC (\d+)")
NUM_RE = re.compile(r"^(-?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)(?=\s|$)")
PA_PER_PSI = 0.45359237 * 9.80665 / (0.0254 * 0.0254)


def describer(db: Path | str = DB) -> Any:
    """A pretty_j1939 describer that renders error and not-available values."""
    return pj.get_describer(da_json=str(db), include_na=True, include_transport_rawdata=True)


def spn_db(db: Path = DB) -> dict[int, dict[str, Any]]:
    """The decoder database's SPN entries by SPN."""
    d = json.loads(db.read_text(encoding="utf-8"))
    return {int(k): v for k, v in d["J1939SPNdb"].items()}


@dataclass
class Decoded:
    """One complete group decoded from the capture."""

    pgn: int
    sa: int
    t_ns: int
    fields: dict[str, Any]
    payload: bytes


@dataclass
class Report:
    """Result of a round trip."""

    checked: int = 0
    mismatches: list[str] = field(default_factory=list)
    groups: int = 0
    rts_cts: list[int] = field(default_factory=list)


def decode_capture(lines: list[str], db: Path = DB) -> list[Decoded]:
    """Decodes every frame of a capture; returns the complete groups (single frames and
    reassembled transport payloads) in order of completion. Acknowledgements are link-layer
    frames to pretty_j1939: a second describer with the link layer on identifies them. A
    frame the decoder cannot parse raises."""
    d = describer(db)
    link = pj.get_describer(da_json=str(db), include_na=True, describe_link_layer=True)
    out: list[Decoded] = []
    for t_ns, ident, data in frames(lines):
        desc = dict(d(data, ident))
        if (ident >> 16) & 0xFF == 0xE8:
            desc = dict(link(data, ident))
        if "_pgn" not in desc:
            continue
        pgn = int(desc["_pgn"])
        raw = desc.get("Bytes")
        payload = bytes.fromhex(raw) if isinstance(raw, str) else data
        out.append(Decoded(pgn, int(desc.get("_sa", ident & 0xFF)), t_ns, desc, payload))
    return out


def _value(s: Any) -> float | str:
    if isinstance(s, str):
        if s in ("Error", "N/A"):
            return s
        m = NUM_RE.match(s)
        if m:
            try:
                return float(m.group(1))
            except ValueError:
                return s
        return s
    return float(s)


def check(run: Run, engine_sa: int = 0) -> Report:
    """The round trip of Section 10.2 over one run."""
    pg = run.table("datalink_pg")
    sp = run.table("datalink_spn")
    spns = spn_db()
    rows_by_seq: dict[int, list[dict[str, Any]]] = defaultdict(list)
    for i in range(len(sp["seq"])):
        rows_by_seq[sp["seq"][i]].append({k: sp[k][i] for k in sp})
    decoded = decode_capture(run.lines())
    by_key: dict[tuple[int, int], list[Decoded]] = defaultdict(list)
    for dcd in decoded:
        by_key[(dcd.pgn, dcd.sa)].append(dcd)
    records = sorted(range(len(pg["seq"])), key=lambda i: pg["seq"][i])
    seen: dict[tuple[int, int], int] = defaultdict(int)
    rep = Report()
    for i in records:
        pgn, sa, seq = pg["pgn"][i], pg["sa"][i], pg["seq"][i]
        key = (pgn, sa)
        rep.groups += 1
        if pg["transport"][i] == 2:
            # pretty_j1939 (pinned commit) keys an RTS/CTS session by (destination, source)
            # of the RTS and looks it up with those of the end-of-message acknowledgement,
            # which travels the other way: it never completes one. These records are checked
            # by `check_rts_cts` instead.
            rep.rts_cts.append(seq)
            continue
        n = seen[key]
        seen[key] += 1
        inst = by_key.get(key, [])
        if n >= len(inst):
            rep.mismatches.append(f"seq {seq}: PGN {pgn} from {sa} instance {n} not decoded")
            continue
        dcd = inst[n]
        want_payload = bytes(pg["payload"][i])
        if dcd.payload != want_payload:
            rep.mismatches.append(
                f"seq {seq}: PGN {pgn} payload {dcd.payload.hex()} != {want_payload.hex()}"
            )
        for r in rows_by_seq.get(seq, []):
            rep.checked += 1
            msg = _check_row(r, dcd, spns)
            if msg:
                rep.mismatches.append(f"seq {seq} PGN {pgn} SPN {r['spn']}: {msg}")
        if pgn in (65226, 65227):
            want = [
                (r["spn"], int(r["value"]), r["raw"])
                for r in rows_by_seq.get(seq, [])
                if r["unit"] == "dtc"
            ]
            got: list[tuple[int, int, int]] = []
            for k, v in dcd.fields.items():
                if not k.startswith("DTC "):
                    continue
                if not isinstance(v, str):
                    rep.mismatches.append(f"seq {seq} DM {pgn}: unparseable DTC field {k}: {v!r}")
                    continue
                m = DTC_RE.match(v)
                if m is None:
                    rep.mismatches.append(f"seq {seq} DM {pgn}: unparseable DTC field {k}: {v!r}")
                    continue
                got.append((int(m.group(1)), int(m.group(2)), int(m.group(3))))
            if want != got:
                rep.mismatches.append(f"seq {seq} DM {pgn}: {got} != {want}")
    for key, inst in by_key.items():
        if key[1] == engine_sa and seen.get(key, 0) != len(inst):
            rep.mismatches.append(
                f"PGN {key[0]} from {key[1]}: {len(inst)} decoded, {seen.get(key, 0)} logged"
            )
    return rep


def _check_row(r: dict[str, Any], dcd: Decoded, spns: dict[int, dict[str, Any]]) -> str | None:
    unit, spn, state = r["unit"], r["spn"], r["state"]
    if unit == "dtc":
        return None
    if unit == "state" and spn in LAMP_LABEL:
        got = dcd.fields.get(LAMP_LABEL[spn])
        return None if LAMP.get(str(got)) == int(r["value"]) else f"lamp {got} != {r['value']}"
    entry = spns.get(spn)
    if entry is None:
        return "SPN not in the decoder database"
    got = dcd.fields.get(entry["Name"])
    if got is None:
        return "not decoded"
    v = _value(got)
    if state == 3:
        return None if v == "N/A" else f"{v} for not available"
    if state == 2:
        return None if v == "Error" else f"{v} for error"
    if isinstance(v, str):
        return f"{v!r} for a value"
    res, off = float(entry["Resolution"]), float(entry["Offset"])
    if unit == "state":
        return None if v == r["raw"] else f"{v} != raw {r['raw']}"
    if state == 1:
        return (
            None
            if abs(v - (r["raw"] * res + off)) <= 1e-9 * max(1.0, abs(v))
            else f"{v} not the range end"
        )
    bound = res / 2 * (1 + 1e-9)
    return None if abs(v - r["value"]) <= bound else f"|{v} - {r['value']}| > {bound}"


@dataclass
class J1587Report:
    """Result of an independent J1708/J1587 capture round trip."""

    messages: int = 0
    checked: int = 0
    pid194_messages: int = 0
    mismatches: list[str] = field(default_factory=list)


def _load_j1587_dtc_events(
    run: Run,
) -> dict[tuple[bool, int, int], list[tuple[float, bool]]] | None:
    events_path = run.out / "events.parquet"
    if not events_path.is_file():
        return None
    ev = run.table("events")
    out: dict[tuple[bool, int, int], list[tuple[float, bool]]] = defaultdict(list)
    for t_s, kind, raw_payload in zip(ev["t_s"], ev["kind"], ev["payload"], strict=True):
        if kind not in ("dtc_active", "dtc_healed"):
            continue
        try:
            body = json.loads(raw_payload)
        except (TypeError, ValueError):
            continue
        if "fmi" not in body:
            continue
        if "pid" in body:
            key = (False, int(body["pid"]), int(body["fmi"]))
        elif "sid" in body:
            key = (True, int(body["sid"]), int(body["fmi"]))
        else:
            continue
        out[key].append((float(t_s), kind == "dtc_active"))
    for timeline in out.values():
        timeline.sort(key=lambda item: item[0])
    return out


def _code_matches_events(
    key: tuple[bool, int, int],
    active: bool,
    t: float,
    events: dict[tuple[bool, int, int], list[tuple[float, bool]]],
) -> bool:
    timeline = events.get(key)
    if not timeline:
        return False
    if not active:
        return any(not is_act and te <= t + 0.005 for te, is_act in timeline)
    state = False
    for te, is_act in timeline:
        if te > t + 0.005:
            break
        if te >= t - 0.1 and (state or is_act):
            return True
        state = is_act
    return state


@cache
def _s60_boost_zero_pa() -> float:
    path = ROOT / "data" / "engines" / "ddc-s60" / "model" / "ddc-s60-12.7-ddec4.params.toml"
    doc = tomllib.loads(path.read_text(encoding="utf-8"))
    return float(doc["groups"]["ddec"]["boost_range_pa"]["value"][0])


def _clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def _check_j1587_param(
    t: float,
    pid: int,
    data: bytes,
    meas: dict[str, list[Any]],
    idx: int,
) -> tuple[bool, str | None]:
    """Checks one broadcast J1587 PID against `measured.parquet` row `idx`.
    Returns `(checked, error_message)`."""
    import math

    from esim_busclient import j1587

    def channel(names: tuple[str, ...]) -> float | None:
        for ch in names:
            vcol, scol = f"{ch}.value", f"{ch}.status"
            if vcol in meas and scol in meas:
                if meas[scol][idx] != 0:
                    return None
                val = float(meas[vcol][idx])
                return val if math.isfinite(val) else None
        return None

    def expected_len(want: int) -> str | None:
        if len(data) != want:
            return f"t={t:.3f} PID {pid}: expected {want} bytes, got {len(data)}"
        return None

    if pid == 190:
        if err := expected_len(2):
            return True, err
        if "ecu.speed_rad_per_s" not in meas:
            return False, None
        bus = j1587.value(data, 0.25, signed=False)
        ecu = float(meas["ecu.speed_rad_per_s"][idx]) * 30.0 / math.pi
        if abs(bus - ecu) > 50.0:
            return True, f"t={t:.3f} PID 190: bus {bus:.2f} rpm != ecu {ecu:.2f} rpm"
        return True, None

    if pid == 110:
        if err := expected_len(1):
            return True, err
        raw_k = channel(("cts", "ect"))
        if raw_k is None:
            return False, None
        bus = j1587.value(data, 1.0, signed=False)
        ecu = _clamp((raw_k - 273.15) * 9.0 / 5.0 + 32.0, 0.0, 255.0)
        if abs(bus - ecu) > 5.0:
            return True, f"t={t:.3f} PID 110: bus {bus:.1f} degF != ecu {ecu:.1f} degF"
        return True, None

    if pid == 100:
        if err := expected_len(1):
            return True, err
        raw_pa = channel(("ops", "eop"))
        if raw_pa is None:
            return False, None
        bus = j1587.value(data, 0.5, signed=False)
        ecu = _clamp(raw_pa / PA_PER_PSI, 0.0, 127.5)
        if abs(bus - ecu) > 10.0:
            return True, f"t={t:.3f} PID 100: bus {bus:.1f} psi != ecu {ecu:.1f} psi"
        return True, None

    if pid == 102:
        if err := expected_len(1):
            return True, err
        tbs_pa = channel(("tbs",))
        if tbs_pa is not None:
            gauge_pa = max(tbs_pa - _s60_boost_zero_pa(), 0.0)
        else:
            map_pa, bap_pa = channel(("map",)), channel(("bap",))
            if map_pa is None or bap_pa is None:
                return False, None
            gauge_pa = max(map_pa - bap_pa, 0.0)
        bus = j1587.value(data, 0.125, signed=False)
        ecu = _clamp(gauge_pa / PA_PER_PSI, 0.0, 31.875)
        if abs(bus - ecu) > 5.0:
            return True, f"t={t:.3f} PID 102: bus {bus:.2f} psi != ecu {ecu:.2f} psi"
        return True, None

    if pid == 105:
        if err := expected_len(1):
            return True, err
        raw_k = channel(("mat",))
        if raw_k is None:
            return False, None
        bus = j1587.value(data, 1.0, signed=False)
        ecu = _clamp((raw_k - 273.15) * 9.0 / 5.0 + 32.0, 0.0, 255.0)
        if abs(bus - ecu) > 5.0:
            return True, f"t={t:.3f} PID 105: bus {bus:.1f} degF != ecu {ecu:.1f} degF"
        return True, None

    if pid == 108:
        if err := expected_len(1):
            return True, err
        raw_pa = channel(("bap",))
        if raw_pa is None:
            return False, None
        bus = j1587.value(data, 0.0625, signed=False)
        ecu = _clamp(raw_pa / PA_PER_PSI, 0.0, 15.9375)
        if abs(bus - ecu) > 1.0:
            return True, f"t={t:.3f} PID 108: bus {bus:.2f} psi != ecu {ecu:.2f} psi"
        return True, None

    if pid == 164:
        if err := expected_len(2):
            return True, err
        raw_pa = channel(("icp",))
        if raw_pa is None:
            return False, None
        bus = j1587.value(data, 3.90625, signed=False)
        ecu = _clamp(raw_pa / 1000.0, 0.0, 65535 * 3.90625)
        if abs(bus - ecu) > max(200.0, 0.05 * abs(ecu)):
            return True, f"t={t:.3f} PID 164: bus {bus:.1f} kPa != ecu {ecu:.1f} kPa"
        return True, None

    if pid == 168:
        if err := expected_len(2):
            return True, err
        raw_v = channel(("bat",))
        if raw_v is None:
            return False, None
        bus = j1587.value(data, 0.05, signed=False)
        if abs(bus - raw_v) > 0.5:
            return True, f"t={t:.3f} PID 168: bus {bus:.2f} V != ecu {raw_v:.2f} V"
        return True, None

    signed_temp_channels: dict[int, tuple[str, ...]] = {
        171: ("iat",),
        172: ("ats",),
        174: ("fts",),
        175: ("ots", "eot"),
    }
    if pid in signed_temp_channels:
        if err := expected_len(2):
            return True, err
        raw_k = channel(signed_temp_channels[pid])
        if raw_k is None:
            return False, None
        bus = j1587.value(data, 0.25, signed=True)
        ecu = (raw_k - 273.15) * 9.0 / 5.0 + 32.0
        if abs(bus - ecu) > 5.0:
            return True, f"t={t:.3f} PID {pid}: bus {bus:.2f} degF != ecu {ecu:.2f} degF"
        return True, None

    return False, None


def check_j1587(run: Run, mid: int = 128) -> J1587Report:
    """Checks `j1708.log` with `esim_busclient.j1587`: every line frames cleanly with a
    valid checksum, broadcast PIDs match `measured.parquet` within quantization plus slew,
    and PID 194 (including PID 192 multi-section) codes match ECU `events.parquet`."""
    import bisect

    from esim_busclient import j1587

    rep = J1587Report()
    log_path = run.out / "j1708.log"
    if not log_path.is_file():
        rep.mismatches.append("j1708.log missing")
        return rep
    meas = run.table("measured")
    mt: list[float] = list(meas["t_s"])
    dtc_events = _load_j1587_dtc_events(run)
    reasm = j1587.Pid192Reassembler()
    reported_empty_meas = False

    def verify_pid194(t: float, lineno: int, payload: bytes) -> None:
        rep.pid194_messages += 1
        try:
            decoded_codes = j1587.codes(payload)
        except ValueError as e:
            rep.mismatches.append(f"line {lineno}: PID 194 decode failed ({e})")
            return
        if dtc_events is None:
            return
        for c in decoded_codes:
            key = (c.sid, c.ident, c.fmi)
            if not _code_matches_events(key, c.active, t, dtc_events):
                kind = "SID" if c.sid else "PID"
                state = "active" if c.active else "inactive"
                rep.mismatches.append(
                    f"line {lineno} t={t:.3f}: PID 194 {kind} {c.ident} FMI {c.fmi} "
                    f"({state}) not consistent with events.parquet"
                )

    for lineno, line in enumerate(log_path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        parts = line.split()
        if (
            len(parts) != 3
            or not parts[0].startswith("(")
            or not parts[0].endswith(")")
            or parts[1] != "j1708"
        ):
            rep.mismatches.append(f"line {lineno}: malformed j1708 line")
            continue
        try:
            t = float(parts[0][1:-1])
            raw = bytes.fromhex(parts[2])
        except ValueError as e:
            rep.mismatches.append(f"line {lineno}: invalid timestamp or hex ({e})")
            continue
        try:
            msg_mid, params = j1587.parse(raw)
        except ValueError as e:
            rep.mismatches.append(f"line {lineno}: parse failed ({e})")
            continue
        rep.messages += 1
        if msg_mid != mid:
            continue
        for p in params:
            if p.pid == 192:
                done = reasm.feed(p.data, t)
                if done is not None and done[0] == 194:
                    verify_pid194(t, lineno, done[1])
            elif p.pid == 194:
                verify_pid194(t, lineno, p.data)
            else:
                if not mt:
                    if not reported_empty_meas:
                        rep.mismatches.append("measured.parquet has no rows")
                        reported_empty_meas = True
                    continue
                idx = max(0, bisect.bisect_right(mt, t) - 1)
                checked, err = _check_j1587_param(t, p.pid, p.data, meas, idx)
                if checked:
                    rep.checked += 1
                if err is not None:
                    rep.mismatches.append(err)
    return rep


def check_rts_cts(run: Run, seqs: list[int]) -> list[str]:
    """RTS/CTS answers decoded by the sample client's own reassembly and parsers (a code
    path independent of the encoder): DM1/DM2 code lists and data-PGN SPNs equal the logged
    rows."""
    from esim_busclient.client import Client, run_frames
    from esim_busclient.groups import GROUPS
    from esim_busclient.j1939 import parse_candump

    got: list[dict[str, Any]] = []
    fr = [p for p in (parse_candump(line) for line in run.lines()) if p is not None]
    run_frames(fr, Client(), got.append)
    pg = run.table("datalink_pg")
    sp = run.table("datalink_spn")
    rows_by_seq: dict[int, list[dict[str, Any]]] = defaultdict(list)
    for i in range(len(sp["seq"])):
        rows_by_seq[sp["seq"][i]].append({k: sp[k][i] for k in sp})
    bad: list[str] = []
    for seq in seqs:
        i = pg["seq"].index(seq)
        pgn = pg["pgn"][i]
        sa = pg["sa"][i]
        t_end = pg["t_last_end_s"][i]
        rows = rows_by_seq.get(seq, [])
        if pgn in (65226, 65227):
            key = "dm1" if pgn == 65226 else "dm2"
            want = [[r["spn"], int(r["value"]), r["raw"]] for r in rows if r["unit"] == "dtc"]
            match = [
                g for g in got if key in g and g.get("sa") == sa and abs(g["t"] - t_end) < 1e-5
            ]
            if not match and key == "dm1":
                prior = [
                    g for g in got if key in g and g.get("sa") == sa and g["t"] <= t_end + 1e-5
                ]
                if prior:
                    match = [prior[-1]]
            if not match or match[-1][key] != want:
                bad.append(f"seq {seq}: client {match} != {want}")
        elif pgn in GROUPS:
            params = {p.spn: p for p in GROUPS[pgn].params}
            for r in rows:
                spn = r["spn"]
                if spn not in params:
                    continue
                p = params[spn]
                prior = [
                    g
                    for g in got
                    if g.get("spn") == spn and g.get("sa") == sa and g["t"] <= t_end + 1e-5
                ]
                if not prior:
                    bad.append(f"seq {seq} PGN {pgn} SPN {spn}: not decoded by client")
                    continue
                rec = prior[-1]
                want_status = {0: "ok", 1: "ok", 2: "error", 3: "na"}[r["state"]]
                if rec["status"] != want_status:
                    bad.append(
                        f"seq {seq} PGN {pgn} SPN {spn}: status {rec['status']} != {want_status}"
                    )
                elif want_status == "ok":
                    expected = r["raw"] * p.resolution + p.offset
                    if p.unit == "state":
                        expected = float(r["raw"])
                    if rec["value"] is None or abs(rec["value"] - expected) > max(
                        1e-9, 1e-6 * p.resolution
                    ):
                        bad.append(
                            f"seq {seq} PGN {pgn} SPN {spn}: value {rec['value']} != {expected}"
                        )
        else:
            bad.append(f"seq {seq}: unsupported RTS/CTS PGN {pgn}")
    return bad
