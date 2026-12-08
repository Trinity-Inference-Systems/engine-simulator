"""Reading a run's logs into arrays, and the datalink facts the scorers need: the layouts of
the engine's groups, the groups' periods, the DM1 instances that reached the bus."""

from __future__ import annotations

import json
import tomllib
from dataclasses import dataclass
from functools import cache
from typing import Any

import numpy as np
import pyarrow.parquet as pq

from esim_busclient import j1939
from esim_conformance import runner

from .catalogue import CATALOGUES, DT466, MODEL_DIR, S60, VARIANT

LAYOUTS = runner.ROOT / "data" / "datalink" / "j1939-layouts.toml"
PGN_DM1 = 65226
PGN_TP_CM = 60416
PGN_TP_DT = 60160


def columns(run: runner.Run, name: str, cols: list[str] | None = None) -> dict[str, np.ndarray]:
    """Columns of a Parquet log as arrays (all columns when `cols` is `None`)."""
    t = pq.read_table(run.out / f"{name}.parquet", columns=cols)
    return {c: t.column(c).to_numpy(zero_copy_only=False) for c in t.column_names}


def events(run: runner.Run) -> list[dict[str, Any]]:
    """The event log: tick, time, kind, source and the decoded payload."""
    e = run.table("events")
    return [
        {"tick": k, "t": t, "kind": kind, "source": s, "payload": json.loads(p)}
        for k, t, kind, s, p in zip(
            e["tick"], e["t_s"], e["kind"], e["source"], e["payload"], strict=True
        )
    ]


@dataclass(frozen=True)
class ParamLayout:
    """One parameter of a group layout."""

    spn: int
    byte: int
    bit: int
    bits: int
    resolution: float
    offset: float
    unit: str


@dataclass(frozen=True)
class GroupLayout:
    """One group layout: acronym and parameters."""

    pgn: int
    acronym: str
    params: tuple[ParamLayout, ...]


@cache
def layouts() -> dict[int, GroupLayout]:
    """The protocol layouts by PGN."""
    doc = tomllib.loads(LAYOUTS.read_text(encoding="utf-8"))
    out: dict[int, GroupLayout] = {}
    for g in doc["group"]:
        params = tuple(
            ParamLayout(
                p["spn"],
                p["byte"],
                p.get("bit", 1),
                p["bits"],
                p["resolution"],
                p["offset"],
                p["unit"],
            )
            for p in g.get("param", [])
        )
        out[g["pgn"]] = GroupLayout(g["pgn"], g["acronym"], params)
    return out


def acronym(pgn: int) -> str:
    """The acronym of `pgn` (transport, claim, request and DM groups included)."""
    special = {
        PGN_TP_CM: "TP.CM",
        PGN_TP_DT: "TP.DT",
        60928: "ACL",
        59904: "RQST",
        PGN_DM1: "DM1",
        65227: "DM2",
    }
    if pgn in special:
        return special[pgn]
    g = layouts().get(pgn)
    return g.acronym if g is not None else str(pgn)


def raw_of(payload: bytes, p: ParamLayout) -> int | None:
    """The raw value of `p` in `payload`, `None` when the payload is too short."""
    start = (p.byte - 1) * 8 + (p.bit - 1)
    if (start + p.bits + 7) // 8 > len(payload):
        return None
    return (int.from_bytes(payload, "little") >> start) & ((1 << p.bits) - 1)


@cache
def params(variant: str) -> dict[str, Any]:
    """The parameter set's groups of `variant`."""
    path = CATALOGUES[variant].parent / f"{variant}.params.toml"
    return tomllib.loads(path.read_text(encoding="utf-8"))["groups"]


def leaf(variant: str, group: str, key: str) -> Any:
    """The value of one parameter of `variant`."""
    return params(variant)[group][key]["value"]


# Engine 2's channels and the DDEC IV element time constant each takes (the channel table
# of `esim_ddec::spec`); DDEC IV has no input filter.
S60_ELEMENT = {
    "cts": "tau_liquid_s",
    "ots": "tau_liquid_s",
    "fts": "tau_liquid_s",
    "ats": "tau_air_s",
    "tbs": "tau_pressure_s",
    "ops": "tau_pressure_s",
}
# Engine 3's analog channels with a truth location and the `ecm` element time constant each
# takes (the channel table of `esim_navistar::spec`); the DT 466 ECM has no input filter.
DT466_ELEMENT = {
    "ect": "tau_liquid_s",
    "eot": "tau_liquid_s",
    "iat": "tau_air_s",
    "mat": "tau_air_s",
    "map": "tau_pressure_s",
    "ebp": "tau_pressure_s",
    "bap": "tau_pressure_s",
    "eop": "tau_pressure_s",
    "icp": "tau_pressure_s",
}


@cache
def channel_lags(variant: str = VARIANT) -> dict[str, tuple[float, float]]:
    """Per analog channel of the channel table, the element time constant and the input
    filter time constant (s) of the parameter set (sensors design, Q8 and Q13; DDEC IV
    design, DQ15)."""
    if variant == S60:
        return {ch: (float(leaf(S60, "ddec", k)), 0.0) for ch, k in S60_ELEMENT.items()}
    if variant == DT466:
        return {ch: (float(leaf(DT466, "ecm", k)), 0.0) for ch, k in DT466_ELEMENT.items()}
    io = tomllib.loads((MODEL_DIR / f"{variant}.io.toml").read_text(encoding="utf-8"))
    out: dict[str, tuple[float, float]] = {}
    for c in io["channel"]:
        el = c.get("element", "none")
        fi = c.get("filter", "none")
        tau = float(leaf(variant, "sensor", f"tau_{el}_s")) if el != "none" else 0.0
        tf = float(leaf(variant, "ecu", f"filter_{fi}_s")) if fi != "none" else 0.0
        out[c["id"]] = (tau, tf)
    return out


def lag(x: np.ndarray, dt: float, tau: float) -> np.ndarray:
    """`x` through a first-order lag of time constant `tau`, exact for samples held over
    `dt`, starting settled at `x[0]`."""
    if tau <= 0.0 or len(x) == 0:
        return x.copy()
    a = 1.0 - np.exp(-dt / tau)
    y = np.empty_like(x)
    y[0] = x[0]
    for i in range(1, len(x)):
        y[i] = y[i - 1] + a * (x[i] - y[i - 1])
    return y


@dataclass(frozen=True)
class Dm1Instance:
    """A DM1 instance as released: when it finished on the bus, its codes and lamps, and
    whether every frame reached the bus."""

    seq: int
    t_end: float
    dtcs: tuple[tuple[int, int, int], ...]
    lamps: tuple[int, int]
    delivered: bool


def parse_dm(payload: bytes) -> tuple[tuple[tuple[int, int, int], ...], tuple[int, int]]:
    """Codes `(spn, fmi, oc)` and lamps `(awl, rsl)` of a DM1/DM2 payload (J1939-73 DTC
    layout: SPN 19 bits, FMI 5 bits, conversion method bit, OC 7 bits)."""
    if len(payload) < 2:
        return (), (3, 3)
    lamp = j1939.lamps(payload)
    return tuple(j1939.parse_dtcs(payload)), (lamp["awl"], lamp["rsl"])


def dm1_instances(run: runner.Run) -> list[Dm1Instance]:
    """The engine's DM1 instances; those with a TP.DT dropped by a datalink fault are not
    delivered."""
    pg = run.table("datalink_pg")
    dropped = {e["payload"]["seq"] for e in events(run) if e["kind"] == "tp_dt_dropped"}
    out: list[Dm1Instance] = []
    for seq, pgn, t_end, payload in zip(
        pg["seq"], pg["pgn"], pg["t_last_end_s"], pg["payload"], strict=True
    ):
        if pgn != PGN_DM1:
            continue
        dtcs, lamps = parse_dm(bytes(payload))
        out.append(Dm1Instance(seq, t_end, dtcs, lamps, seq not in dropped))
    out.sort(key=lambda d: d.t_end)
    return out


def bus_frame_ids(run: runner.Run, window: tuple[float, float]) -> list[int]:
    """Extended non-RTR CAN identifiers of frames in `bus.log` whose timestamp falls in
    `[window[0], window[1])`, avoiding hex-decoding payloads when only frame counts are needed."""
    w0, w1 = window
    ids: list[int] = []
    for line in (run.out / "bus.log").read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        ts = parts[0]
        if not (ts.startswith("(") and ts.endswith(")")):
            continue
        try:
            t = float(ts[1:-1])
        except ValueError:
            continue
        if not w0 <= t < w1:
            continue
        ident, sep, data = parts[2].partition("#")
        if sep != "#" or len(ident) != 8 or data.startswith("R"):
            continue
        try:
            ids.append(int(ident, 16))
        except ValueError:
            continue
    return ids
