"""Reading the Markdown tables the report binaries print (`esim-report`, `esim-dt466`,
`esim-maint`) into sections of rows, so the interface shows the binaries' own numbers."""

from __future__ import annotations

import re
from dataclasses import dataclass, field

SEP_CELL = re.compile(r"^:?-+:?$")


@dataclass
class Table:
    """One Markdown table, under the last heading printed before it, with the prose lines
    printed between that heading and the next one."""

    heading: str
    columns: list[str]
    rows: list[list[str]] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    def records(self) -> list[dict[str, str]]:
        """The rows as `column: cell` mappings."""
        return [dict(zip(self.columns, r, strict=False)) for r in self.rows]


def _cells(line: str) -> list[str]:
    s = line.strip()
    if s.startswith("|"):
        s = s[1:]
    if s.endswith("|"):
        s = s[:-1]
    return [c.strip() for c in s.split("|")]


def _is_separator(line: str, expected_cols: int) -> bool:
    s = line.strip()
    if not s.startswith("|"):
        return False
    cells = _cells(s)
    return len(cells) == expected_cols and all(SEP_CELL.match(c) is not None for c in cells)


def _normalize_row(cells: list[str], width: int) -> list[str]:
    if len(cells) < width:
        return [*cells, *([""] * (width - len(cells)))]
    return cells[:width]


def parse(text: str) -> list[Table]:
    """Every table of `text` in order. A table starts at a `| … |` header row followed by a
    Markdown separator row (`|---|---|`, `| --- | :---: |`, etc.); ragged data rows are
    padded with empty strings or truncated to the header width. Prose after a table (until
    the next heading or table) is kept as that table's notes."""
    tables: list[Table] = []
    heading = ""
    lines = text.splitlines()
    i = 0
    current: Table | None = None
    while i < len(lines):
        line = lines[i].strip()
        if line.startswith("#"):
            heading = line.lstrip("#").strip()
            current = None
        elif line.startswith("|") and i + 1 < len(lines):
            cols = _cells(line)
            if any(cols) and _is_separator(lines[i + 1], len(cols)):
                current = Table(heading, cols)
                tables.append(current)
                i += 2
                while i < len(lines) and lines[i].strip().startswith("|"):
                    current.rows.append(_normalize_row(_cells(lines[i]), len(cols)))
                    i += 1
                continue
            if current is not None:
                current.notes.append(line)
        elif line and current is not None:
            current.notes.append(line)
        i += 1
    return tables
