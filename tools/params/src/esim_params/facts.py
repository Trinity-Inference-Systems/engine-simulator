"""Facts of one engine, selected by key, variant and condition."""

from __future__ import annotations

import hashlib
import tomllib
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any


class FactError(LookupError):
    """No fact, or more than one that disagree, for a lookup."""


@dataclass(frozen=True)
class Fact:
    """One `[[fact]]` table; `value` keeps the source's type and unit."""

    key: str
    variant: str
    value: Any
    unit: str | None
    units: tuple[str, ...] | None
    columns: tuple[str, ...] | None
    pressure_ref: str | None
    source: str
    page: int | None
    condition: str
    canonical: bool
    verification: str = "quote"

    def ref(self) -> str:
        """The provenance string written into a parameter set: key, source and page."""
        page = f" p.{self.page}" if self.page is not None else ""
        return f"{self.key} [{self.source}{page}]"

    def number(self) -> float:
        """The value as a float; facts with text or table values are rejected."""
        if isinstance(self.value, bool) or not isinstance(self.value, int | float):
            raise FactError(f"{self.ref()} is not a number: {self.value!r}")
        return float(self.value)

    def column(self, name: str) -> list[Any]:
        """One column of a table fact."""
        if self.columns is None or name not in self.columns:
            raise FactError(f"{self.ref()} has no column {name!r}")
        i = self.columns.index(name)
        return [row[i] for row in self.value]

    def column_unit(self, name: str) -> str:
        """The unit of one column of a table fact."""
        if self.columns is None or self.units is None or name not in self.columns:
            raise FactError(f"{self.ref()} has no column {name!r}")
        return self.units[self.columns.index(name)]


class FactBase:
    """All facts of one engine directory (`data/engines/<engine>/facts/*.toml`)."""

    def __init__(self, facts_dir: Path) -> None:
        self.paths = sorted(facts_dir.glob("*.toml"))
        if not self.paths:
            raise FactError(f"no fact files in {facts_dir}")
        self.facts: list[Fact] = []
        for path in self.paths:
            with path.open("rb") as f:
                doc = tomllib.load(f)
            for t in doc.get("fact", []):
                self.facts.append(
                    Fact(
                        key=t["key"],
                        variant=t["variant"],
                        value=t["value"],
                        unit=t.get("unit"),
                        units=tuple(t["units"]) if "units" in t else None,
                        columns=tuple(t["columns"]) if "columns" in t else None,
                        pressure_ref=t.get("pressure_ref"),
                        source=t["source"],
                        page=t.get("page"),
                        condition=t.get("condition", ""),
                        canonical=bool(t.get("canonical", False)),
                        verification=str(t.get("verification", "quote")),
                    )
                )

    def digest(self) -> str:
        """SHA-256 over the fact files' bytes in path order, as `sha256:<hex>`."""
        h = hashlib.sha256()
        for path in self.paths:
            h.update(path.name.encode())
            h.update(path.read_bytes())
        return "sha256:" + h.hexdigest()

    def all(
        self,
        key: str,
        variant: str | tuple[str, ...],
        *,
        condition: str | None = None,
        exact_condition: str | None = None,
        source: str | None = None,
        unit: str | None = None,
        predicate: Callable[[Fact], bool] | None = None,
    ) -> list[Fact]:
        """All verified (`verification != 'none'`) facts matching the given filters."""
        variants = (variant,) if isinstance(variant, str) else variant
        found = [f for f in self.facts if f.key == key and f.variant in variants]
        if condition is not None:
            found = [f for f in found if condition in f.condition]
        if exact_condition is not None:
            found = [f for f in found if f.condition == exact_condition]
        if source is not None:
            found = [f for f in found if f.source == source]
        if unit is not None:
            found = [f for f in found if f.unit == unit]
        if predicate is not None:
            found = [f for f in found if predicate(f)]
        if not found:
            return []
        verified = [f for f in found if f.verification != "none"]
        if not verified:
            refs = ", ".join(f.ref() for f in found)
            raise FactError(
                f"fact {key} for {variant} has only unverified entries "
                f"(verification = 'none'): {refs}"
            )
        return verified

    def get(
        self,
        key: str,
        variant: str | tuple[str, ...],
        condition: str | None = None,
        source: str | None = None,
        *,
        exact_condition: str | None = None,
        unit: str | None = None,
        predicate: Callable[[Fact], bool] | None = None,
    ) -> Fact:
        """The verified fact for `key` and `variant`, narrowed by optional filters.
        Several remaining facts are accepted when they agree in value, type, unit,
        table units/columns, and pressure_ref (the first is returned); otherwise the
        single fact marked canonical, else an error."""
        found = self.all(
            key,
            variant,
            condition=condition,
            exact_condition=exact_condition,
            source=source,
            unit=unit,
            predicate=predicate,
        )
        if not found:
            raise FactError(f"no fact {key} for {variant} (condition {condition!r})")
        first = found[0]

        def _sig(
            f: Fact,
        ) -> tuple[
            Any, bool, str | None, tuple[str, ...] | None, tuple[str, ...] | None, str | None
        ]:
            return (
                f.value,
                type(f.value) is bool,
                f.unit,
                f.units,
                f.columns,
                f.pressure_ref,
            )

        first_sig = _sig(first)
        if all(_sig(f) == first_sig for f in found):
            return first
        canonical = [f for f in found if f.canonical]
        if len(canonical) == 1:
            return canonical[0]
        values = ", ".join(
            f"{f.value!r} {f.unit} ref={f.pressure_ref!r} ({f.condition})" for f in found
        )
        raise FactError(f"facts {key} for {variant} disagree: {values}")
