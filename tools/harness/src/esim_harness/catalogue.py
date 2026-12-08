"""The fault catalogues and operating points of the engines, and scenario files built from
them (faults and harness design, Sections 3, 4 and 6.1)."""

from __future__ import annotations

import json
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from esim_conformance.runner import ROOT

MODEL_DIR = ROOT / "data" / "engines" / "deere-4045" / "model"
CATALOGUE = MODEL_DIR / "deere-4045-hf285-t3.faults.toml"
VARIANT = "deere-4045-hf285-t3"
IT4 = "deere-4045-it4-below-130kw"
S60 = "ddc-s60-12.7-ddec4"
DT466 = "navistar-dt466-epa04"
# Each engine's catalogue; a catalogue file names its variant (engine 1's is the default).
CATALOGUES = {
    VARIANT: CATALOGUE,
    IT4: MODEL_DIR / f"{IT4}.faults.toml",
    S60: ROOT / "data" / "engines" / "ddc-s60" / "model" / f"{S60}.faults.toml",
    DT466: ROOT / "data" / "engines" / "navistar-dt466" / "model" / f"{DT466}.faults.toml",
}
# The `[ecu]` table of a matrix scenario per engine: Deere variants start with the
# controller's run timer past the start-up enables; DDEC IV and DT 466 have no such timer.
ECU_TABLE: dict[str, tuple[str, ...]] = {
    VARIANT: ("t_run_s = 200.0",),
    IT4: ("t_run_s = 200.0",),
}
# Extra `[run]` settings per engine. The pins of engines 2 and 3 carry unfiltered noise
# (neither controller has an input filter), so the bus-versus-controller check compares the
# bus with the measured row of the release tick itself: the measured log at every tick.
RUN_TABLE: dict[str, tuple[str, ...]] = {
    S60: ("measured_every_ticks = 1",),
    DT466: ("measured_every_ticks = 1",),
}

# Hook fields a catalogue entry passes through to the scenario's [[fault]] table.
HOOK_FIELDS = ("value", "text", "tau_on_s", "tau_off_s", "byte", "mask", "packet")


@dataclass(frozen=True)
class Point:
    """An operating point: the steady start and the constant schedule that holds it."""

    id: str
    label: str
    speed_rpm: float
    fuel_fraction: float
    governor: str
    lever: float
    dyno: str
    dyno_setpoint: float


@dataclass(frozen=True)
class Fault:
    """One catalogued fault: the hook it drives and its magnitudes."""

    id: str
    layer: str
    target: str
    hook: str
    basis: str
    fields: dict[str, Any] = field(default_factory=dict)
    range: tuple[float, float] | None = None
    sound: float | str | None = None
    matrix: float | None = None
    # Plant level the fault needs: "crank_angle" for per-cylinder faults.
    level: str = "mean_value"

    def table(self, magnitude: float | None = None) -> dict[str, Any]:
        """The scenario [[fault]] fields of this fault at `magnitude` (default: the matrix
        magnitude; hooks without a magnitude ignore it)."""
        t: dict[str, Any] = {
            "id": self.id,
            "layer": self.layer,
            "target": self.target,
            "hook": self.hook,
        }
        t.update(self.fields)
        m = self.matrix if magnitude is None else magnitude
        if m is not None:
            t["value"] = float(m)
        return t


@dataclass(frozen=True)
class Row:
    """A row of the matrix: one fault, or catalogued faults injected together."""

    id: str
    layer: str
    faults: tuple[Fault, ...]

    @property
    def level(self) -> str:
        """The plant level the row runs at: crank-angle when any of its faults needs it."""
        return "crank_angle" if any(f.level == "crank_angle" for f in self.faults) else "mean_value"


@dataclass(frozen=True)
class Catalogue:
    """The points, faults and combinations of the catalogue file."""

    points: tuple[Point, ...]
    faults: tuple[Fault, ...]
    combinations: tuple[tuple[str, tuple[str, ...]], ...] = ()
    variant: str = VARIANT

    def fault(self, fid: str) -> Fault:
        """The fault with id `fid`."""
        for f in self.faults:
            if f.id == fid:
                return f
        raise KeyError(fid)

    def point(self, pid: str) -> Point:
        """The point with id `pid`."""
        for p in self.points:
            if p.id == pid:
                return p
        raise KeyError(pid)

    def rows(self) -> list[Row]:
        """Every fault alone, then every combination."""
        out = [Row(f.id, f.layer, (f,)) for f in self.faults]
        for cid, ids in self.combinations:
            fs = tuple(self.fault(i) for i in ids)
            out.append(Row(cid, "+".join(sorted({f.layer for f in fs})), fs))
        return out


def load(path: Path = CATALOGUE) -> Catalogue:
    """Reads the catalogue; rejects duplicate ids, a matrix magnitude outside the range, and
    a combination of unknown faults."""
    doc = tomllib.loads(path.read_text(encoding="utf-8"))
    variant = str(doc.get("variant", VARIANT))
    points = tuple(Point(**p) for p in doc.get("point", []))
    faults: list[Fault] = []
    for f in doc.get("fault", []):
        f = dict(f)
        fid = f.pop("id")
        rng = f.pop("range", None)
        parsed_range: tuple[float, float] | None = None
        if rng is not None:
            if not isinstance(rng, list) or len(rng) != 2:
                raise ValueError(f"fault {fid}: range must have exactly 2 entries")
            lo, hi = float(rng[0]), float(rng[1])
            if not (math.isfinite(lo) and math.isfinite(hi)) or lo > hi:
                raise ValueError(f"fault {fid}: invalid range {rng!r}")
            parsed_range = (lo, hi)
        fault = Fault(
            id=fid,
            layer=f.pop("layer"),
            target=f.pop("target"),
            hook=f.pop("hook"),
            basis=f.pop("basis"),
            range=parsed_range,
            sound=f.pop("sound", None),
            matrix=f.pop("matrix", None),
            level=f.pop("level", "mean_value"),
            fields={k: f.pop(k) for k in HOOK_FIELDS if k in f},
        )
        if f:
            raise ValueError(f"fault {fault.id}: unknown fields {sorted(f)}")
        if (
            fault.range is not None
            and fault.matrix is not None
            and not fault.range[0] <= fault.matrix <= fault.range[1]
        ):
            raise ValueError(f"fault {fault.id}: matrix magnitude outside its range")
        faults.append(fault)
    combos = tuple((c["id"], tuple(c["faults"])) for c in doc.get("combination", []))
    for kind, ids in (
        ("point", [p.id for p in points]),
        ("fault or combination", [f.id for f in faults] + [c for c, _ in combos]),
    ):
        if len(set(ids)) != len(ids):
            raise ValueError(f"duplicate {kind} ids")
    cat = Catalogue(points, tuple(faults), combos, variant)
    for _, ids in combos:
        for i in ids:
            cat.fault(i)
    return cat


def _toml_value(v: Any) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            raise ValueError(f"non-finite float cannot be written to TOML: {v!r}")
        return repr(v)
    if isinstance(v, str):
        return json.dumps(v, ensure_ascii=False)
    raise TypeError(f"no TOML form for {v!r}")


def scenario(
    point: Point,
    faults: list[dict[str, Any]],
    *,
    seed: int,
    duration_s: float,
    description: str = "",
    level: str = "mean_value",
    variant: str = VARIANT,
) -> str:
    """A scenario file of `variant` holding `point` for `duration_s` with the [[fault]]
    tables `faults` (each with `t_on_s` and optionally `t_off_s`, `ramp_s`)."""
    ecu = ECU_TABLE.get(variant, ())
    lines = [
        f"description = {_toml_value(description or point.label)}",
        f"variant = {_toml_value(variant)}",
        "",
        "[run]",
        f"seed = {seed}",
        f"duration_s = {_toml_value(float(duration_s))}",
        *([f"level = {_toml_value(level)}"] if level != "mean_value" else []),
        *RUN_TABLE.get(variant, ()),
        "",
        "[start]",
        f"speed_rpm = {_toml_value(float(point.speed_rpm))}",
        f"fuel_fraction = {_toml_value(float(point.fuel_fraction))}",
        "",
        *(["[ecu]", *ecu, ""] if ecu else []),
        "[schedule]",
        f"governor = {_toml_value(point.governor)}",
        f"lever = [[0.0, {_toml_value(float(point.lever))}]]",
        f"dyno = {_toml_value(point.dyno)}",
        f"dyno_setpoint = [[0.0, {_toml_value(float(point.dyno_setpoint))}]]",
    ]
    for f in faults:
        lines += ["", "[[fault]]"]
        lines += [f"{k} = {_toml_value(v)}" for k, v in f.items()]
    return "\n".join(lines) + "\n"
