"""Scenario runs started from the interface: `esim-run --live` in the background, its live
stream while it computes and its logs once it has finished (live bus: Run the simulator)."""

from __future__ import annotations

import io
import json
import math
import os
import re
import subprocess
import threading
import time
import tomllib
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from functools import cache
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.csv as pa_csv
import pyarrow.parquet as pq

from esim_busclient import j1587
from esim_conformance.runner import ROOT

from .validation import binary

SCENARIOS = ROOT / "data" / "scenarios"

LAYOUTS = ROOT / "data" / "datalink" / "j1939-layouts.toml"
RUN_ID = re.compile(r"^r\d{4}$")
# Points kept per series in a finished run's charts.
CHART_POINTS = 1500
# Frames returned per poll of the live traffic and in a finished run's result.
FRAME_TAIL = 60
RESULT_FRAME_TAIL = 200

# Curated one-click demo presets across all three engines and both plant fidelity levels.
DEMO_PRESETS: tuple[dict[str, Any], ...] = (
    {
        "id": "deere-ect-dm1",
        "title": "Deere 4045 T3 · ECT open-circuit & J1939 DM1",
        "engine": "John Deere 4045",
        "summary": (
            "120 s throttle ramp and load-step run: opens the coolant-temperature sensor at "
            "40 s (SPN 110 FMI 3 + derate SPN 1569 FMI 31), drops oil pressure at 80 s, and "
            "broadcasts DM1/DM2 over J1939."
        ),
        "base_key": "file:m4-roundtrip",
        "overrides": {},
    },
    {
        "id": "deere-it4-egr-dpf",
        "title": "Deere 4045 IT4 · Live cooled EGR, active DPF regen & J1939 DM1",
        "engine": "John Deere 4045 IT4",
        "summary": (
            "Runs the 4-valve IT4 PWX engine with live cooled EGR, sticks EGR closed "
            "(SPN 2791.7), loads 45 g DPF soot to trigger exhaust-throttle active regen + "
            "DOC HC dosing, and plugs the DPF past 17 kPa (SPN 3251.0)."
        ),
        "base_key": "file:it4-egr-dpf-faults",
        "overrides": {},
    },
    {
        "id": "s60-coolant-derate",
        "title": "Series 60 DDEC IV · Coolant protection & J1587 flash codes",
        "engine": "Detroit Diesel Series 60",
        "summary": (
            "Biases coolant temperature +15 K at 1 s under full load; watch the 30 s fuel "
            "protection rampdown complete across the 40 s run, SEL lamp, and J1708 / J1587 "
            "PID 194 flash code 44."
        ),
        "base_key": "file:m7-coolant-protection",
        "overrides": {},
    },
    {
        "id": "dt466-can2-loss",
        "title": "Navistar DT 466 · CAN 2 EGR module loss & open ECT",
        "engine": "Navistar DT 466",
        "summary": (
            "Drops the EGR drive module on CAN 2 (safe-state valve close, DTC 368), opens ECT "
            "(DTC 115), and responds to a J1587 MID 172 code-table request."
        ),
        "base_key": "file:ops-faults-and-links",
        "overrides": {},
    },
    {
        "id": "deere-crank-misfire",
        "title": "Deere 4045 T3 · Crank-angle cylinder 3 misfire",
        "engine": "John Deere 4045",
        "summary": (
            "Runs the cylinder-resolved crank-angle model at rated load and cuts cylinder 3 "
            "fuel to zero at 1 s; watch per-cylinder crank segment deviation separate."
        ),
        "base_key": "point:rated",
        "overrides": {
            "level": "crank_angle",
            "duration_s": 3.0,
            "faults": [
                {
                    "id": "misfire_cyl3",
                    "layer": "plant",
                    "target": "cyl3",
                    "hook": "fuel_factor",
                    "value": 0.0,
                    "t_on_s": 1.0,
                }
            ],
        },
    },
)

DOWNLOADABLE_FILES: dict[str, tuple[str, str, str]] = {
    "scenario.toml": ("scenario.toml", "text/plain; charset=utf-8", "Scenario TOML"),
    "summary.json": ("out/summary.json", "application/json", "Summary JSON"),
    "bus.log": ("out/bus.log", "text/plain; charset=utf-8", "J1939 candump"),
    "j1708.log": ("out/j1708.log", "text/plain; charset=utf-8", "J1708 / J1587 log"),
    "can2.log": ("out/can2.log", "text/plain; charset=utf-8", "CAN 2 log"),
    "truth.parquet": ("out/truth.parquet", "application/octet-stream", "Truth Parquet"),
    "measured.parquet": ("out/measured.parquet", "application/octet-stream", "Measured Parquet"),
    "events.parquet": ("out/events.parquet", "application/octet-stream", "Events Parquet"),
    "truth.csv": ("out/truth.parquet", "text/csv; charset=utf-8", "Truth CSV"),
    "measured.csv": ("out/measured.parquet", "text/csv; charset=utf-8", "Measured CSV"),
    "events.csv": ("out/events.parquet", "text/csv; charset=utf-8", "Events CSV"),
}


@dataclass(frozen=True)
class Channel:
    """A chart: the plant's value at the sensor location (truth) against the controller's
    processed value (measured), in one display unit."""

    id: str
    label: str
    unit: str
    truth: str | None
    measured: str | None
    scale: float = 1.0
    offset: float = 0.0


RAD_S_TO_RPM = 30.0 / math.pi
CHANNELS: tuple[Channel, ...] = (
    Channel("speed", "Engine speed", "rpm", "crank.omega_rad_per_s", "ecu.speed_rad_per_s",
            RAD_S_TO_RPM),
    Channel("torque", "Brake torque", "N·m", "crank.tq_brake_n_m", None),
    Channel("map", "Intake manifold pressure, absolute", "kPa", "loc.map", "map.value", 1e-3),
    Channel("mat", "Intake manifold air temperature", "°C", "loc.mat", "mat.value", 1.0,
            -273.15),
    Channel("ect", "Coolant temperature", "°C", "loc.ect", "ect.value", 1.0, -273.15),
    Channel("oil_p", "Oil pressure, gauge", "kPa", "loc.oil_p", "oil_p.value", 1e-3),
    Channel("rail_p", "Rail pressure", "MPa", "loc.rail_p", "rail_p.value", 1e-6),
    Channel("fuel", "Fuel command per stroke", "mg", None, "ecu.q_cmd_kg", 1e6),
    Channel("derate", "Derate", "%", None, "ecu.derate", 100.0),
)  # fmt: skip
# Deere Interim Tier 4 (4045HFC92 PWX): Engine 1 channels plus live EGR, exhaust throttle,
# DOC/DPF temperatures, DPF soot mass, and DPF differential pressure.
IT4_CHANNELS: tuple[Channel, ...] = (
    *CHANNELS[:7],
    Channel("egr_frac", "EGR fraction", "%", "at.egr_fraction", None, 100.0),
    Channel("dp_dpf", "DPF differential pressure", "kPa", "at.dp_dpf_pa", None, 1e-3),
    Channel("t_doc", "DOC substrate temperature", "°C", "at.t_doc_k", None, 1.0, -273.15),
    Channel("t_dpf", "DPF substrate temperature", "°C", "at.t_dpf_k", None, 1.0, -273.15),
    Channel("m_soot", "DPF soot mass", "g", "at.m_soot_g", None),
    Channel("exh_thr", "Exhaust throttle closure", "%", "at.u_exh_throttle", None, 100.0),
    *CHANNELS[7:],
)
# Engine 2 (Series 60 DDEC IV): its sensor chains (coolant, oil and air temperature
# thermistors, turbo boost and oil pressure) and controller.
S60_CHANNELS: tuple[Channel, ...] = (
    CHANNELS[0],
    CHANNELS[1],
    Channel("tbs", "Turbo boost, absolute", "kPa", "loc.tbs", "tbs.value", 1e-3),
    Channel("ats", "Intake air temperature (cooler outlet)", "°C", "loc.ats", "ats.value", 1.0,
            -273.15),
    Channel("cts", "Coolant temperature", "°C", "loc.cts", "cts.value", 1.0, -273.15),
    Channel("ots", "Oil temperature", "°C", "loc.ots", "ots.value", 1.0, -273.15),
    Channel("ops", "Oil pressure, gauge", "kPa", "loc.ops", "ops.value", 1e-3),
    Channel("fuel", "Fuel command per stroke", "mg", None, "ecu.q_cmd_kg", 1e6),
    Channel("derate", "Protection derate", "%", None, "ecu.derate", 100.0),
)  # fmt: skip
# Engine 3 (DT 466 EPA04): its sensor chains (manifold and exhaust back pressure, manifold air,
# coolant and oil temperature, oil and injection control pressure), the air path's VGT and EGR
# valve (commanded by the ECM against the plant's position) and the controller.
DT466_CHANNELS: tuple[Channel, ...] = (
    CHANNELS[0],
    CHANNELS[1],
    Channel("map", "Intake manifold pressure, absolute", "kPa", "loc.map", "map.value", 1e-3),
    Channel("ebp", "Exhaust back pressure, absolute", "kPa", "loc.ebp", "ebp.value", 1e-3),
    Channel("mat", "Intake manifold air temperature", "°C", "loc.mat", "mat.value", 1.0,
            -273.15),
    Channel("ect", "Coolant temperature", "°C", "loc.ect", "ect.value", 1.0, -273.15),
    Channel("eot", "Oil temperature", "°C", "loc.eot", "eot.value", 1.0, -273.15),
    Channel("eop", "Oil pressure, gauge", "kPa", "loc.eop", "eop.value", 1e-3),
    Channel("icp", "Injection control pressure", "MPa", "loc.icp", "icp.value", 1e-6),
    Channel("vgt", "VGT position (1 open)", "%", "vgt.x", "ecu.x_vgt", 100.0),
    Channel("egr", "EGR valve position", "%", "egr_valve.x", "ecu.egr_position", 100.0),
    Channel("fuel", "Fuel command per stroke", "mg", None, "ecu.q_cmd_kg", 1e6),
    Channel("derate", "Protection derate", "%", None, "ecu.derate", 100.0),
)  # fmt: skip


def segments_of(variant: str) -> tuple[str, ...]:
    """Candidate per-cylinder crank-segment deviation column names for `variant`
    (4 cylinders on Deere 4045, 6 on Series 60 and DT 466). Currently only Deere Level 16
    (`esim-ecu`) emits `seg.cyl*_dev` columns in `measured.parquet`; `live()` and `result()`
    filter to columns actually present in the run logs."""
    n = 6 if variant.startswith(("ddc-s60", "navistar-dt466")) else 4
    return tuple(f"seg.cyl{i}_dev" for i in range(1, n + 1))


@cache
def j1587_specs(variant: str) -> dict[int, dict[str, Any]]:
    """J1587 PID definitions of `variant` from its `<variant>.j1587.toml` sidecar, if any."""
    candidates: list[Path] = []
    if variant.startswith("ddc-s60"):
        candidates.append(ROOT / "data/engines/ddc-s60/model/ddc-s60-12.7-ddec4.j1587.toml")
    elif variant.startswith("navistar-dt466"):
        candidates.append(ROOT / "data/engines/navistar-dt466/model/navistar-dt466.j1587.toml")
    for path in candidates:
        if path.is_file():
            doc = tomllib.loads(path.read_text(encoding="utf-8"))
            return {int(p["pid"]): p for p in doc.get("pid", [])}
    return {}


def parse_j1708_line(line: str) -> tuple[float, bytes] | None:
    """One `j1708.log` line `(t) j1708 <hex>` as `(time s, raw bytes)`."""
    parts = line.split()
    if len(parts) < 3 or parts[1] != "j1708":
        return None
    try:
        return float(parts[0].strip("()")), bytes.fromhex(parts[2])
    except ValueError:
        return None


J1587_UNITS = {
    "percent": "%",
    "pct": "%",
    "k_pa": "kPa",
    "gal_per_h": "gal/h",
    "deg_f": "°F",
    "deg_c": "°C",
    "volt": "V",
    "hour": "h",
    "gallon": "gal",
}


def decode_j1708(
    t: float,
    raw: bytes,
    specs: dict[int, dict[str, Any]],
    reasm: j1587.Pid192Reassembler | None = None,
) -> dict[str, Any]:
    """Decodes one J1708/J1587 message using `esim_busclient.j1587` and `specs`."""
    try:
        mid, params = j1587.parse(raw)
    except ValueError as e:
        return {
            "t": t,
            "mid": raw[0] if raw else 0,
            "data": raw.hex().upper(),
            "error": str(e),
            "values": [],
        }
    values: list[dict[str, Any]] = []
    pids: list[int] = []
    for p in params:
        pids.append(p.pid)
        if p.pid == 0 and len(p.data) == 1:
            req = p.data[0]
            target = f"PID {req} ({specs[req]['name']})" if req in specs else f"PID {req}"
            values.append({"pid": 0, "name": "Request", "value": target, "unit": ""})
        elif p.pid == 192:
            done = reasm.feed(p.data) if reasm is not None else None
            if done is not None and done[0] == 194:
                cs = j1587.codes(done[1])
                formatted = ", ".join(
                    f"{'s' if c.sid else 'p'}{c.ident}.{c.fmi}"
                    f"({'act' if c.active else 'inact'}"
                    f"{'' if c.count is None else f'x{c.count}'})"
                    for c in cs
                )
                values.append(
                    {"pid": 194, "name": "DTCs (PID 192)", "value": formatted or "none", "unit": ""}
                )
            elif len(p.data) >= 2:
                cur, last = p.data[1] >> 4, p.data[1] & 0x0F
                values.append(
                    {
                        "pid": 192,
                        "name": f"Multi-section PID {p.data[0]}",
                        "value": f"section {cur + 1}/{last + 1}",
                        "unit": "",
                    }
                )
        elif p.pid == 194:
            cs = j1587.codes(p.data)
            formatted = ", ".join(
                f"{'s' if c.sid else 'p'}{c.ident}.{c.fmi}"
                f"({'act' if c.active else 'inact'}"
                f"{'' if c.count is None else f'x{c.count}'})"
                for c in cs
            )
            values.append({"pid": 194, "name": "DTCs", "value": formatted or "none", "unit": ""})
        elif p.pid in specs:
            sp = specs[p.pid]
            val = j1587.value(p.data, float(sp["resolution"]), bool(sp.get("signed", False)))
            raw_unit = str(sp["unit"])
            unit = J1587_UNITS.get(raw_unit, raw_unit)
            values.append({"pid": p.pid, "name": sp["name"], "value": val, "unit": unit})
        else:
            values.append(
                {"pid": p.pid, "name": f"PID {p.pid}", "value": p.data.hex().upper(), "unit": ""}
            )
    return {"t": t, "mid": mid, "pids": pids, "data": raw.hex().upper(), "values": values}


def channels_of(variant: str) -> tuple[Channel, ...]:
    """The chart channels of an engine variant (engine 1's for any other)."""
    if variant == "deere-4045-it4-below-130kw":
        return IT4_CHANNELS
    if variant.startswith("ddc-s60"):
        return S60_CHANNELS
    if variant.startswith("navistar-dt466"):
        return DT466_CHANNELS
    return CHANNELS


@dataclass(frozen=True)
class SpnLayout:
    """One parameter of a J1939 group layout, with the page that prints it."""

    spn: int
    name: str
    byte: int
    bit: int
    bits: int
    resolution: float
    offset: float
    unit: str
    source: str
    page: int


@cache
def layouts() -> dict[int, tuple[str, str, tuple[SpnLayout, ...]]]:
    """Group layouts by PGN: acronym, name and parameters."""
    doc = tomllib.loads(LAYOUTS.read_text(encoding="utf-8"))
    out: dict[int, tuple[str, str, tuple[SpnLayout, ...]]] = {}
    for g in doc["group"]:
        params = tuple(
            SpnLayout(
                p["spn"], p["name"], p["byte"], p.get("bit", 1), p["bits"], p["resolution"],
                p["offset"], p["unit"], p.get("source", g.get("source", "")),
                p.get("page", g.get("page", 0)),
            )
            for p in g.get("param", [])
        )  # fmt: skip
        out[g["pgn"]] = (g["acronym"], g.get("name", ""), params)
    return out


SPECIAL_PGNS = {
    60416: ("TP.CM", "Transport protocol, connection management"),
    60160: ("TP.DT", "Transport protocol, data transfer"),
    60928: ("ACL", "Address claimed"),
    59904: ("RQST", "Request"),
    59392: ("ACK", "Acknowledgement"),
    65226: ("DM1", "Active diagnostic trouble codes"),
    65227: ("DM2", "Previously active diagnostic trouble codes"),
}


def pgn_of(ident: int) -> int:
    """The PGN of a 29-bit identifier (PDU1 groups without their destination)."""
    pgn = (ident >> 8) & 0x3FFFF
    if (pgn >> 8) & 0xFF < 240:
        pgn &= 0x3FF00
    return pgn


def group_name(pgn: int) -> str:
    """The acronym of a group, its PGN when it has none."""
    if pgn in SPECIAL_PGNS:
        return SPECIAL_PGNS[pgn][0]
    g = layouts().get(pgn)
    return g[0] if g else str(pgn)


def decode(ident: int, data: bytes) -> dict[str, Any]:
    """A frame's group and, for a broadcast group with a layout, its parameters in the
    J1939 unit; a parameter whose bits are all ones is not available."""
    pgn = pgn_of(ident)
    out: dict[str, Any] = {"pgn": pgn, "sa": ident & 0xFF, "acronym": str(pgn), "values": []}
    if pgn in SPECIAL_PGNS:
        out["acronym"], out["name"] = SPECIAL_PGNS[pgn]
        return out
    g = layouts().get(pgn)
    if g is None:
        return out
    out["acronym"], out["name"] = g[0], g[1]
    word = int.from_bytes(data, "little")
    for p in g[2]:
        start = (p.byte - 1) * 8 + (p.bit - 1)
        if (start + p.bits + 7) // 8 > len(data):
            continue
        raw = (word >> start) & ((1 << p.bits) - 1)
        # J1939-71: above 0xFA in the top byte (8 bits and wider) or all ones (narrower
        # status fields) is an error or not-available indication, not a value.
        special = raw >> (p.bits - 8) > 0xFA if p.bits >= 8 else raw == (1 << p.bits) - 1
        value = None if special else raw * p.resolution + p.offset
        out["values"].append(
            {"spn": p.spn, "name": p.name, "value": value, "unit": p.unit,
             "source": p.source, "page": p.page}
        )  # fmt: skip
    return out


def parse_frame(line: str) -> tuple[float, int, bytes] | None:
    """One candump line as (time s, identifier, data)."""
    parts = line.split()
    if len(parts) < 3 or "#" not in parts[2]:
        return None
    ident, _, data = parts[2].partition("#")
    try:
        return float(parts[0].strip("()")), int(ident, 16), bytes.fromhex(data)
    except ValueError:
        return None


def scenarios() -> list[dict[str, Any]]:
    """The runnable scenario files of every engine, with their description and settings."""
    out = []
    for p in sorted(SCENARIOS.glob("*/*.toml")):
        text = p.read_text(encoding="utf-8")
        doc = tomllib.loads(text)
        out.append(
            {
                "name": p.stem,
                "path": p.relative_to(ROOT).as_posix(),
                "description": doc.get("description", ""),
                "comment": _leading_comment(text),
                "variant": doc.get("variant", ""),
                "text": text,
                "scenario": doc,
            }
        )
    return out


def _leading_comment(text: str) -> str:
    lines = []
    for line in text.splitlines():
        if not line.startswith("#"):
            break
        lines.append(line.lstrip("#").strip())
    return " ".join(lines)


def vcan_available(iface: str) -> bool:
    """Whether a SocketCAN interface of that name exists and is up."""
    flags = Path(f"/sys/class/net/{iface}/flags")
    return flags.is_file() and int(flags.read_text(encoding="utf-8").strip(), 16) & 1 == 1


class ArtifactNotReady(RuntimeError):
    """Raised when a run artifact is not finalized yet (for example while the run is active)."""


def validate_scenario_meta(doc: dict[str, Any]) -> dict[str, Any]:
    """Validates the top-level and `[run]` metadata fields `Store.start` records, returning
    normalized values or raising `ValueError` before any run directory is created."""
    description = doc.get("description", "")
    if not isinstance(description, str):
        raise ValueError("description must be a string")
    variant = doc.get("variant", "")
    if not isinstance(variant, str):
        raise ValueError("variant must be a string")
    run_sec = doc.get("run", {})
    if not isinstance(run_sec, dict):
        raise ValueError("[run] must be a table")
    level = run_sec.get("level", "mean_value")
    if not isinstance(level, str):
        raise ValueError("run.level must be a string")
    raw_dur = run_sec.get("duration_s", 0.0)
    if isinstance(raw_dur, bool) or not isinstance(raw_dur, (int, float)):
        raise ValueError("run.duration_s must be a number")
    duration_s = float(raw_dur)
    if not math.isfinite(duration_s):
        raise ValueError("run.duration_s must be finite")
    seed = run_sec.get("seed")
    if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int)):
        raise ValueError("run.seed must be an integer")
    return {
        "description": description,
        "variant": variant,
        "level": level,
        "duration_s": duration_s,
        "seed": seed,
    }


def _atomic_write(path: Path, content: str) -> None:
    tmp = path.with_name(f"{path.name}.tmp")
    tmp.write_text(content, encoding="utf-8")
    tmp.replace(path)


def _prime_j1708_reasm(path: Path, limit_bytes: int, reasm: j1587.Pid192Reassembler) -> None:
    """Feeds PID 192 multi-section blocks from complete lines in `path[:limit_bytes]`."""
    if limit_bytes <= 0 or not path.is_file():
        return
    with path.open("rb") as f:
        chunk = f.read(limit_bytes)
    end = chunk.rfind(b"\n")
    if end < 0:
        return
    for line in chunk[: end + 1].decode(errors="replace").splitlines():
        parsed = parse_j1708_line(line)
        if parsed is None:
            continue
        try:
            _, params = j1587.parse(parsed[1])
        except ValueError:
            continue
        for p in params:
            if p.pid == 192:
                reasm.feed(p.data)


class Store:
    """Runs under `<root>/runs/<id>/`: `scenario.toml`, `meta.json` and the outputs in
    `out/`."""

    def __init__(self, root: Path) -> None:
        self.root = root / "runs"
        self.root.mkdir(parents=True, exist_ok=True)
        self._procs: dict[str, subprocess.Popen[bytes]] = {}
        self._j1708_state: dict[str, tuple[int, j1587.Pid192Reassembler]] = {}
        self._lock = threading.Lock()

    def _dir(self, rid: str) -> Path:
        if not RUN_ID.match(rid) or not (self.root / rid).is_dir():
            raise KeyError(rid)
        return self.root / rid

    def _is_running(self, rid: str) -> bool:
        with self._lock:
            proc = self._procs.get(rid)
        return proc is not None and proc.poll() is None

    def start(self, text: str, name: str, iface: str | None = None) -> str:
        """Starts a run of scenario `text`; with `iface`, in real time on that interface.
        Rejects a scenario with malformed metadata before creating its run directory."""
        doc = tomllib.loads(text)
        parsed_meta = validate_scenario_meta(doc)
        with self._lock:
            n = 1 + max((int(p.name[1:]) for p in self.root.glob("r[0-9][0-9][0-9][0-9]")),
                        default=0)  # fmt: skip
            rid = f"r{n:04d}"
            d = self.root / rid
            d.mkdir()
        _atomic_write(d / "scenario.toml", text)
        meta = {
            "id": rid,
            "name": name,
            **parsed_meta,
            "iface": iface,
            "started": time.time(),
        }
        _atomic_write(d / "meta.json", json.dumps(meta, indent=1))
        cmd = [str(binary("esim-run")), "--scenario", str(d / "scenario.toml"),
               "--out", str(d / "out"), "--live"]  # fmt: skip
        if iface:
            cmd += ["--iface", iface, "--realtime"]
        with (d / "stderr.log").open("wb") as log:
            proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        with self._lock:
            self._procs[rid] = proc
        return rid

    def status(self, rid: str) -> dict[str, Any]:
        """`running`, `finished`, `stopped` (an invariant violation) or `failed`, with the
        metadata and, once finished, the summary."""
        d = self._dir(rid)
        meta_path = d / "meta.json"
        meta_error = ""
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            if not isinstance(meta, dict):
                raise ValueError("meta.json is not a JSON object")
        except (OSError, ValueError) as exc:
            meta_error = f"missing or corrupt run metadata ({exc})"
            meta = {
                "id": rid,
                "name": "",
                "description": "",
                "variant": "",
                "level": "mean_value",
                "duration_s": 0.0,
                "seed": None,
                "iface": None,
                "started": None,
            }
        with self._lock:
            proc = self._procs.get(rid)
        code = proc.poll() if proc else None
        summary_path = d / "out" / "summary.json"
        if proc is not None and code is None:
            state = "running"
        elif summary_path.is_file():
            summary = json.loads(summary_path.read_text(encoding="utf-8"))
            meta["summary"] = summary
            state = "stopped" if summary.get("violation") else "finished"
        else:
            # Exited without a summary, or its process belonged to an earlier server.
            state = "failed"
        meta["state"] = state
        if state == "failed":
            log = d / "stderr.log"
            err_text = (
                log.read_text(encoding="utf-8", errors="replace").strip()[-2000:]
                if log.exists()
                else ""
            )
            meta["error"] = err_text or meta_error
        return meta

    def list(self) -> list[dict[str, Any]]:
        """Every run, newest first."""
        ids = sorted((p.name for p in self.root.iterdir() if RUN_ID.match(p.name)), reverse=True)
        return [self.status(i) for i in ids]

    def scenario_text(self, rid: str) -> str:
        """The scenario file of a run."""
        p = self._dir(rid) / "scenario.toml"
        return p.read_text(encoding="utf-8") if p.is_file() else ""

    def scenario_doc(self, rid: str) -> dict[str, Any]:
        """The parsed scenario TOML of a run (for cloning and editing)."""
        text = self.scenario_text(rid)
        return tomllib.loads(text) if text else {}

    def out(self, rid: str) -> Path:
        """The output directory of a run."""
        return self._dir(rid) / "out"

    def live(
        self,
        rid: str,
        live_offset: int,
        bus_offset: int,
        variant: str = "",
        j1708_offset: int = 0,
    ) -> dict[str, Any]:
        """Streams new live data for `rid`, preserving J1587 PID 192 reassembly across polls."""
        out_dir = self.out(rid)
        with self._lock:
            cached = self._j1708_state.get(rid)
            reasm = cached[1] if cached is not None and cached[0] == j1708_offset else None
        if reasm is None:
            reasm = j1587.Pid192Reassembler()
            if j1708_offset > 0:
                _prime_j1708_reasm(out_dir / "j1708.log", j1708_offset, reasm)
        data = live(out_dir, live_offset, bus_offset, variant, j1708_offset, j1708_reasm=reasm)
        with self._lock:
            self._j1708_state[rid] = (int(data["offsets"]["j1708"]), reasm)
        return data

    def files(self, rid: str) -> list[dict[str, Any]]:
        """Downloadable artifacts currently ready for run `rid`. Parquet and derived CSV
        files are held back until the run stops writing them."""
        d = self._dir(rid)
        running = self._is_running(rid)
        out: list[dict[str, Any]] = []
        for name, (rel, _, label) in DOWNLOADABLE_FILES.items():
            if running and rel.endswith(".parquet"):
                continue
            src = d / rel
            if src.is_file():
                out.append(
                    {
                        "name": name,
                        "label": label,
                        "size": None if name.endswith(".csv") else src.stat().st_size,
                    }
                )
        return out

    def download(self, rid: str, filename: str) -> tuple[bytes, str]:
        """Reads an allowlisted artifact for `rid`, converting `.parquet` to `.csv` on demand."""
        if filename not in DOWNLOADABLE_FILES:
            raise KeyError(filename)
        rel, media, _ = DOWNLOADABLE_FILES[filename]
        d = self._dir(rid)
        if rel.endswith(".parquet") and self._is_running(rid):
            raise ArtifactNotReady(f"{filename} is not available while run {rid} is running")
        src = d / rel
        if not src.is_file():
            raise KeyError(filename)
        if filename.endswith(".csv"):
            try:
                tbl = pq.read_table(src)
            except pa.ArrowInvalid as exc:
                raise ArtifactNotReady(f"{filename} is not finalized yet") from exc
            buf = io.BytesIO()
            pa_csv.write_csv(tbl, buf)
            return buf.getvalue(), media
        return src.read_bytes(), media

    def stop(self, rid: str) -> bool:
        """Terminates a running simulation subprocess; returns True if it was active."""
        self._dir(rid)
        with self._lock:
            proc = self._procs.get(rid)
        if proc is None or proc.poll() is not None:
            return False
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2.0)
        return True

    def wait(self, rid: str, timeout: float) -> None:
        """Waits for a run's process (tests and the command line)."""
        with self._lock:
            proc = self._procs.get(rid)
        if proc is not None:
            proc.wait(timeout)

    def stop_all(self) -> None:
        """Terminates every running process."""
        with self._lock:
            procs = list(self._procs.values())
        for p in procs:
            if p.poll() is None:
                p.terminate()


def _read_from(path: Path, offset: int) -> tuple[list[str], int]:
    """Complete lines of `path` from byte `offset`, and the offset after them."""
    if not path.is_file():
        return [], offset
    with path.open("rb") as f:
        f.seek(offset)
        chunk = f.read()
    end = chunk.rfind(b"\n")
    if end < 0:
        return [], offset
    return chunk[: end + 1].decode().splitlines(), offset + end + 1


def _convert(ch: Channel) -> Callable[[float | None], float | None]:
    def f(v: float | None) -> float | None:
        return None if v is None else v * ch.scale + ch.offset

    return f


def _header(path: Path) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    with path.open("rb") as f:
        first = f.readline()
    return json.loads(first) if first.endswith(b"\n") else None


def _decode_j1708_lines(
    j_lines: list[str],
    specs: dict[int, dict[str, Any]],
    j_reasm: j1587.Pid192Reassembler,
    tail_size: int,
) -> tuple[dict[str, int], list[dict[str, Any]]]:
    """Counts all J1587 PIDs in `j_lines`, feeds every PID 192 block into `j_reasm`, and
    decodes the last `tail_size` valid messages with continuous multi-section state."""
    j_counts: dict[str, int] = {}
    j_tail: list[dict[str, Any]] = []
    tail_start = max(0, len(j_lines) - tail_size)
    for idx, line in enumerate(j_lines):
        parsed = parse_j1708_line(line)
        if parsed is None:
            continue
        try:
            _, params = j1587.parse(parsed[1])
            for p in params:
                if p.pid == 0:
                    label = "PID 0 (Request)"
                elif p.pid == 194:
                    label = "PID 194 (DTCs)"
                elif p.pid in specs:
                    label = f"PID {p.pid} ({specs[p.pid]['name']})"
                else:
                    label = f"PID {p.pid}"
                j_counts[label] = j_counts.get(label, 0) + 1
                if idx < tail_start and p.pid == 192:
                    j_reasm.feed(p.data)
        except ValueError:
            j_counts["bad_checksum"] = j_counts.get("bad_checksum", 0) + 1
        if idx >= tail_start:
            j_tail.append(decode_j1708(parsed[0], parsed[1], specs, j_reasm))
    return j_counts, j_tail


def live(
    out: Path,
    live_offset: int,
    bus_offset: int,
    variant: str = "",
    j1708_offset: int = 0,
    j1708_reasm: j1587.Pid192Reassembler | None = None,
) -> dict[str, Any]:
    """What a running (or finished) run of `variant` wrote since the given byte offsets of
    `live.jsonl`, `bus.log` and `j1708.log`: chart points per channel, events, the newest
    frames decoded and frame counts per group/PID, and the offsets to ask from next."""
    chans = channels_of(variant)
    segs = segments_of(variant)
    path = out / "live.jsonl"
    header = _header(path)
    lines, live_next = _read_from(path, live_offset)
    if live_offset == 0 and lines:
        lines = lines[1:]
    truth: dict[str, list[float | None]] = {"t": []}
    measured: dict[str, list[float | None]] = {"t": []}
    events: list[dict[str, Any]] = []
    if header is not None:
        ti = {n: i for i, n in enumerate(header["truth"])}
        mi = {n: i for i, n in enumerate(header["measured"])}
        t_time_idx = ti.get("t_s", 1)
        m_time_idx = mi.get("t_s", 1)
        for line in lines:
            rec = json.loads(line)
            if rec["k"] == "truth":
                v = rec["v"]
                truth["t"].append(v[t_time_idx])
                for ch in chans:
                    if ch.truth and ch.truth in ti:
                        truth.setdefault(ch.id, []).append(_convert(ch)(v[ti[ch.truth]]))
            elif rec["k"] == "measured":
                v = rec["v"]
                measured["t"].append(v[m_time_idx])
                for ch in chans:
                    if ch.measured and ch.measured in mi:
                        measured.setdefault(ch.id, []).append(_convert(ch)(v[mi[ch.measured]]))
                for s in segs:
                    if s in mi:
                        measured.setdefault(s, []).append(v[mi[s]])
            elif rec["k"] == "event":
                events.append({k: rec[k] for k in ("t", "kind", "source", "payload")})
    frames, bus_next = _read_from(out / "bus.log", bus_offset)
    tail = []
    for line in frames[-FRAME_TAIL:]:
        f = parse_frame(line)
        if f is None:
            continue
        t, ident, data = f
        frame = {"t": t, "id": f"{ident:08X}", "data": data.hex().upper()}
        tail.append({**frame, **decode(ident, data)})
    counts: dict[str, int] = {}
    for line in frames:
        f = parse_frame(line)
        if f is not None:
            name = group_name(pgn_of(f[1]))
            counts[name] = counts.get(name, 0) + 1
    j_path = out / "j1708.log"
    j_lines, j_next = _read_from(j_path, j1708_offset)
    specs = j1587_specs(variant)
    if j1708_reasm is None:
        j_reasm = j1587.Pid192Reassembler()
        if j1708_offset > 0:
            _prime_j1708_reasm(j_path, j1708_offset, j_reasm)
    else:
        j_reasm = j1708_reasm
    j_counts, j_tail = _decode_j1708_lines(j_lines, specs, j_reasm, FRAME_TAIL)
    return {
        "offsets": {"live": live_next, "bus": bus_next, "j1708": j_next},
        "truth": truth,
        "measured": measured,
        "events": events,
        "frames": tail,
        "frame_counts": counts,
        "j1708_frames": j_tail,
        "j1708_counts": j_counts,
    }


def _decimate(t: np.ndarray, n: int) -> np.ndarray:
    if len(t) <= n:
        return np.arange(len(t))
    return np.unique(np.linspace(0, len(t) - 1, n).round().astype(int))


def _clean(a: np.ndarray) -> list[float | None]:
    return [float(x) if math.isfinite(x) else None for x in a.tolist()]


def result(out: Path, variant: str = "") -> dict[str, Any]:
    """A finished run's logs for the charts and tables: every channel of `variant`
    decimated to about `CHART_POINTS` points, every event, DTC changes, frame counts per
    group and the run identity of the logs."""
    truth = pq.read_table(out / "truth.parquet")
    measured = pq.read_table(out / "measured.parquet")
    meta = pq.read_metadata(out / "truth.parquet").metadata or {}
    identity = {
        k.decode(): v.decode()
        for k, v in meta.items()
        if k.startswith(b"esim.") and k != b"esim.units"
    }
    tt = truth.column("t_s").to_numpy()
    ti = _decimate(tt, CHART_POINTS)
    mt = measured.column("t_s").to_numpy()
    mi = _decimate(mt, CHART_POINTS)
    tser: dict[str, list[float | None]] = {"t": _clean(tt[ti])}
    mser: dict[str, list[float | None]] = {"t": _clean(mt[mi])}
    for ch in channels_of(variant):
        if ch.truth and ch.truth in truth.column_names:
            a = truth.column(ch.truth).to_numpy()[ti] * ch.scale + ch.offset
            tser[ch.id] = _clean(a)
        if ch.measured and ch.measured in measured.column_names:
            a = measured.column(ch.measured).to_numpy()[mi].astype(float) * ch.scale + ch.offset
            mser[ch.id] = _clean(a)
    for s in segments_of(variant):
        if s in measured.column_names:
            mser[s] = _clean(measured.column(s).to_numpy()[mi].astype(float))
    ev = pq.read_table(out / "events.parquet").to_pydict()
    events = [
        {"t": t, "kind": k, "source": s, "payload": json.loads(p)}
        for t, k, s, p in zip(ev["t_s"], ev["kind"], ev["source"], ev["payload"], strict=True)
    ]
    counts: dict[str, int] = {}
    recent: deque[tuple[float, int, bytes]] = deque(maxlen=RESULT_FRAME_TAIL)
    with (out / "bus.log").open(encoding="utf-8") as f:
        for line in f:
            fr = parse_frame(line)
            if fr is not None:
                name = group_name(pgn_of(fr[1]))
                counts[name] = counts.get(name, 0) + 1
                recent.append(fr)
    tail = [
        {"t": t, "id": f"{ident:08X}", "data": data.hex().upper(), **decode(ident, data)}
        for t, ident, data in recent
    ]
    j_counts: dict[str, int] = {}
    j_tail: list[dict[str, Any]] = []
    j_path = out / "j1708.log"
    if j_path.is_file():
        specs = j1587_specs(variant)
        j_lines = j_path.read_text(encoding="utf-8").splitlines()
        j_counts, j_tail = _decode_j1708_lines(
            j_lines, specs, j1587.Pid192Reassembler(), RESULT_FRAME_TAIL
        )
    return {
        "identity": identity,
        "truth": tser,
        "measured": mser,
        "events": events,
        "frames": tail,
        "frame_counts": counts,
        "j1708_counts": j_counts,
        "j1708_frames": j_tail,
        "duration_s": float(tt[-1]) if len(tt) else 0.0,
    }


def channels(variant: str = "") -> list[dict[str, Any]]:
    """The chart channels of `variant` as plain data."""
    return [
        {"id": c.id, "label": c.label, "unit": c.unit, "truth": c.truth, "measured": c.measured}
        for c in channels_of(variant)
    ]


def default_iface() -> str:
    """The interface a real-time run uses (`ESIM_VCAN`, else `vcan0`)."""
    return os.environ.get("ESIM_VCAN", "vcan0")
