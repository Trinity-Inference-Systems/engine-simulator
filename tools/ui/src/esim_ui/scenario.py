"""Scenario files from the interface's form: the scenario as plain data (the shape
`tomllib` reads a scenario file into) written back as TOML for `esim-run`."""

from __future__ import annotations

import math
import re
from typing import Any

BARE_KEY = re.compile(r"^[A-Za-z0-9_-]+$")
# Top-level keys first, then tables in the order of the scenario files.
TABLE_ORDER = ("run", "start", "ecu", "aux", "schedule", "j1939", "obd2", "wear")

_STRING_ESCAPES = {
    "\\": "\\\\",
    '"': '\\"',
    "\b": "\\b",
    "\t": "\\t",
    "\n": "\\n",
    "\f": "\\f",
    "\r": "\\r",
}


def _escape_str(s: str) -> str:
    out: list[str] = []
    for ch in s:
        esc = _STRING_ESCAPES.get(ch)
        if esc is not None:
            out.append(esc)
        elif ord(ch) < 0x20 or ord(ch) == 0x7F:
            out.append(f"\\u{ord(ch):04X}")
        else:
            out.append(ch)
    return '"' + "".join(out) + '"'


def _value(v: Any) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            raise ValueError(f"non-finite number {v}")
        return repr(v)
    if isinstance(v, str):
        return _escape_str(v)
    if isinstance(v, list):
        return "[" + ", ".join(_value(x) for x in v) + "]"  # pyright: ignore[reportUnknownVariableType]
    raise TypeError(f"no TOML form for {v!r}")


def _key(k: str) -> str:
    if not isinstance(k, str) or not BARE_KEY.match(k):  # pyright: ignore[reportUnnecessaryIsInstance]
        raise ValueError(f"key {k!r}")
    return k


def _is_table_array(v: Any) -> bool:
    return isinstance(v, list) and bool(v) and all(isinstance(x, dict) for x in v)  # pyright: ignore[reportUnknownVariableType]


def _scalars(d: dict[str, Any]) -> list[str]:
    return [
        f"{_key(k)} = {_value(v)}"
        for k, v in d.items()
        if not isinstance(v, dict) and not _is_table_array(v)
    ]


def _array_item_scalars(header: str, item: dict[str, Any]) -> list[str]:
    lines: list[str] = []
    for k, v in item.items():
        if isinstance(v, dict) or _is_table_array(v):
            raise ValueError(f"nested table in array {header}.{k}")
        lines.append(f"{_key(k)} = {_value(v)}")
    return lines


def _emit_table(path: list[str], d: dict[str, Any], lines: list[str]) -> None:
    if path:
        if lines:
            lines.append("")
        lines.append("[" + ".".join(_key(p) for p in path) + "]")
    lines.extend(_scalars(d))
    subtables = [k for k, v in d.items() if isinstance(v, dict)]
    if not path:
        subtables.sort(key=lambda k: TABLE_ORDER.index(k) if k in TABLE_ORDER else len(TABLE_ORDER))
    for k in subtables:
        _emit_table([*path, k], d[k], lines)
    for k, v in d.items():
        if _is_table_array(v):
            header = ".".join(_key(p) for p in [*path, k])
            for item in v:
                if lines:
                    lines.append("")
                lines.append(f"[[{header}]]")
                lines.extend(_array_item_scalars(header, item))


def to_toml(doc: dict[str, Any]) -> str:
    """The scenario `doc` as a TOML file: top-level keys, nested tables (such as
    `[schedule.vehicle]` and `[schedule.genset]`), and arrays of tables (`[[fault]]`,
    `[[bus_input]]`). Nested tables inside an array-of-tables element are rejected."""
    if not isinstance(doc, dict):  # pyright: ignore[reportUnnecessaryIsInstance]
        raise TypeError("a scenario is a table")
    lines: list[str] = []
    _emit_table([], doc, lines)
    return "\n".join(lines) + "\n"
