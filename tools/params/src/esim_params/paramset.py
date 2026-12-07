"""Parameter sets: SI leaves with provenance, and their deterministic TOML form.

Every leaf is `{ value, unit, class, facts | assumptions | derivation | note }` (plant
assembly design, section 2.3). `class` is one of the architecture's provenance classes:
`fact` (converted from one fact or one value of a published parameter file), `derived`
(computed from facts and assumptions by a stated formula), `calibrated` (written by the
calibration, never by this build), or one of the four labels of a labelled assumption:
`literature` (the value itself is printed in a cited source, for a similar engine, part
or fluid, not for this engine), `estimated` (no printed value; a cited or derived range
bounds it, and the sensitivity study tests both ends), `assumed` (no source was found;
the entry lists where we looked) or `setting` (not a property of the engine or its
parts: a numerical setting, a property of the simulated test rig, or a scenario or cost
input).
"""

from __future__ import annotations

import json
import math
import tomllib
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

Number = float | list[float] | list[list[float]]

CLASSES = frozenset(
    {"fact", "derived", "calibrated", "literature", "estimated", "assumed", "setting"}
)
# The four labels of a labelled assumption, weakest first: a leaf citing several
# assumptions takes the weakest of their kinds.
KINDS = ("assumed", "estimated", "literature", "setting")


class ParamError(ValueError):
    """An invalid leaf or assumption."""


@dataclass(frozen=True)
class Leaf:
    """One SI value with its provenance."""

    value: Number
    unit: str
    cls: str
    facts: tuple[str, ...] = ()
    assumptions: tuple[str, ...] = ()
    derivation: str = ""
    note: str = ""

    def __post_init__(self) -> None:
        if self.cls not in CLASSES:
            raise ParamError(f"unknown class {self.cls!r}")
        if self.cls == "fact" and not self.facts:
            raise ParamError("a fact leaf needs its fact references")
        if self.cls in KINDS and not self.assumptions:
            raise ParamError(f"a {self.cls} leaf needs its assumption ids")
        if self.cls == "derived" and not self.derivation:
            raise ParamError("a derived leaf needs its derivation")
        for v in _flat(self.value):
            if not math.isfinite(v):
                raise ParamError(f"non-finite value {v!r}")


def _flat(value: Number) -> list[float]:
    if isinstance(value, list):
        out: list[float] = []
        for v in value:
            out.extend(_flat(v))
        return out
    return [value]


@dataclass
class Group:
    """A parameter group: its component `type` and its leaves."""

    type: str
    leaves: dict[str, Leaf] = field(default_factory=dict)


@dataclass
class ParamSet:
    """A parameter set: run metadata and groups, written in a fixed order."""

    meta: dict[str, str]
    groups: dict[str, Group] = field(default_factory=dict)
    header: str = ""

    def group(self, name: str, type_: str) -> Group:
        if name in self.groups:
            raise ParamError(f"group {name} declared twice")
        g = Group(type_)
        self.groups[name] = g
        return g

    def to_toml(self) -> str:
        lines: list[str] = [f"# {h}".rstrip() for h in self.header.splitlines()]
        if lines:
            lines.append("")
        lines.append("[meta]")
        lines += [f"{k} = {_string(v)}" for k, v in sorted(self.meta.items())]
        for name in sorted(self.groups):
            g = self.groups[name]
            lines += ["", f"[groups.{name}]", f"type = {_string(g.type)}"]
            for key in sorted(g.leaves):
                leaf = g.leaves[key]
                lines += ["", f"[groups.{name}.{key}]", f"value = {_number(leaf.value)}"]
                lines.append(f"unit = {_string(leaf.unit)}")
                lines.append(f"class = {_string(leaf.cls)}")
                if leaf.facts:
                    lines.append(f"facts = [{', '.join(_string(f) for f in leaf.facts)}]")
                if leaf.assumptions:
                    ids = ", ".join(_string(a) for a in leaf.assumptions)
                    lines.append(f"assumptions = [{ids}]")
                if leaf.derivation:
                    lines.append(f"derivation = {_string(leaf.derivation)}")
                if leaf.note:
                    lines.append(f"note = {_string(leaf.note)}")
        return "\n".join(lines) + "\n"


def _string(s: str) -> str:
    return json.dumps(s, ensure_ascii=False)


def numeric_vec(value: Any, name: str) -> list[float]:
    """Converts a list of numbers to floats, rejecting booleans and non-numeric items."""
    if not isinstance(value, list):
        raise ParamError(f"{name}: expected list of numbers, got {type(value).__name__}")
    out: list[float] = []
    for i, x in enumerate(value):
        if isinstance(x, bool) or not isinstance(x, int | float):
            raise ParamError(f"{name}[{i}]: expected number, got {x!r}")
        fx = float(x)
        if not math.isfinite(fx):
            raise ParamError(f"{name}[{i}]: non-finite value {x!r}")
        out.append(fx)
    return out


def numeric_table(value: Any, name: str) -> list[list[float]]:
    """Converts a list of numeric rows to lists of floats, rejecting booleans/non-numbers."""
    if not isinstance(value, list):
        raise ParamError(f"{name}: expected table, got {type(value).__name__}")
    return [numeric_vec(row, f"{name}[{i}]") for i, row in enumerate(value)]


def _number(v: Number) -> str:
    if isinstance(v, list):
        return "[" + ", ".join(_number(x) for x in v) + "]"
    # Shortest round-trip decimal; always with a decimal point or exponent, so TOML
    # reads every value as a float.
    r = repr(float(v))
    return r if ("." in r or "e" in r or "inf" in r or "nan" in r) else r + ".0"


@dataclass(frozen=True)
class Assumption:
    """One labelled assumption: value in SI, its unit, its sensitivity range, its audit
    kind and where we looked."""

    id: str
    name: str
    value: Number
    unit: str
    range: tuple[float, float] | None
    statement: str
    kind: str = "assumed"
    searched: tuple[str, ...] = ()


def load_assumptions(path: Path) -> dict[str, Assumption]:
    """The assumptions file of an engine model, by id."""
    with path.open("rb") as f:
        doc = tomllib.load(f)
    out: dict[str, Assumption] = {}
    for t in doc.get("assumption", []):
        kind = t.get("kind", "assumed")
        if kind not in KINDS:
            raise ParamError(f"assumption {t['id']}: unknown kind {kind!r}")
        searched = t.get("searched", [])
        if not isinstance(searched, list) or not all(isinstance(s, str) for s in searched):
            raise ParamError(f"assumption {t['id']}: searched must be a list of strings")
        raw_range = t.get("range")
        parsed_range: tuple[float, float] | None = None
        if raw_range is not None:
            rvec = numeric_vec(raw_range, f"assumption {t['id']}.range")
            if len(rvec) != 2:
                raise ParamError(
                    f"assumption {t['id']}: range must have 2 finite numbers, got {len(rvec)}"
                )
            parsed_range = (rvec[0], rvec[1])
        a = Assumption(
            id=t["id"],
            name=t["name"],
            value=t["value"],
            unit=t["unit"],
            range=parsed_range,
            statement=t["statement"],
            kind=kind,
            searched=tuple(searched),
        )
        if a.id in out:
            raise ParamError(f"assumption {a.id} declared twice")
        if a.range is not None and not a.range[0] <= a.range[1]:
            raise ParamError(f"assumption {a.id}: range {a.range} is not ordered")
        out[a.id] = a
    return out


def relabel(ps: ParamSet, kinds: Mapping[str, str]) -> None:
    """Relabels the assumed leaves of `ps` by the audit kinds of their assumptions: each
    leaf takes the weakest kind among its assumption ids, weakest first in `KINDS`."""
    for g in ps.groups.values():
        for key, leaf in g.leaves.items():
            if leaf.cls != "assumed":
                continue
            for aid in leaf.assumptions:
                if aid not in kinds:
                    raise ParamError(f"assumption {aid} has no kind")
            weakest = kinds[leaf.assumptions[0]]
            for aid in leaf.assumptions[1:]:
                if KINDS.index(kinds[aid]) < KINDS.index(weakest):
                    weakest = kinds[aid]
            g.leaves[key] = replace(leaf, cls=weakest)
