"""Builders for throwaway repositories used by the tests."""

from __future__ import annotations

import datetime as dt
import json
import shutil
from pathlib import Path
from typing import Any

import pytest

from srcdb.repo import Repo

needs_poppler = pytest.mark.skipif(
    shutil.which("pdftotext") is None or shutil.which("pdftoppm") is None,
    reason="needs poppler-utils",
)

REGISTRY = """\
[engines.acme-100]
name = "Acme 100"
status = "selected"

[[engines.acme-100.variants]]
id = "acme-100-2004"
description = "2004, 250 hp"
"""


def make_repo(root: Path) -> Repo:
    (root / "data" / "engines").mkdir(parents=True)
    (root / "data" / "engines" / "registry.toml").write_text(REGISTRY, encoding="utf-8")
    (root / "sources" / "records").mkdir(parents=True)
    return Repo(root)


def toml_table(data: dict[str, Any]) -> str:
    """TOML body of a flat table; None values are left out."""
    lines: list[str] = []
    for key, value in data.items():
        if value is None:
            continue
        text = value.isoformat() if isinstance(value, dt.date) else json.dumps(value)
        lines.append(f"{key} = {text}")
    return "\n".join(lines) + "\n"


def record(**overrides: Any) -> dict[str, Any]:
    data: dict[str, Any] = {
        "id": "acme-manual",
        "title": "Model 100 Service Manual",
        "publisher": "Acme",
        "kind": "service-manual",
        "engines": ["acme-100"],
        "topics": ["geometry"],
        "url": "https://example.com/m100.pdf",
        "retrieved": dt.date(2026, 12, 1),
        "access": "open",
        "fetched": True,
        "evidence": "Model 100 General Specifications",
    }
    data.update(overrides)
    return data


def write_record(repo: Repo, data: dict[str, Any], name: str | None = None) -> Path:
    path = repo.records_dir / f"{name or data['id']}.toml"
    path.write_text(toml_table(data), encoding="utf-8")
    return path


def fact(**overrides: Any) -> dict[str, Any]:
    data: dict[str, Any] = {
        "key": "geometry.bore",
        "variant": "acme-100-2004",
        "value": 107,
        "unit": "mm",
        "source": "acme-manual",
        "page": 1,
        "locator": "p. 1-6, General Specifications",
        "quote": "Bore 107 mm",
        "confidence": "A",
        "verification": "quote",
    }
    data.update(overrides)
    return data


def unverified_fact(**overrides: Any) -> dict[str, Any]:
    base = {"verification": "none", "confidence": "C", "page": None, "quote": None}
    return fact(**{**base, **overrides})


def write_facts(repo: Repo, facts: list[dict[str, Any]], topic: str = "geometry") -> Path:
    directory = repo.engines_dir / "acme-100" / "facts"
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{topic}.toml"
    path.write_text("\n".join("[[fact]]\n" + toml_table(f) for f in facts), encoding="utf-8")
    return path


def make_pdf(pages: list[list[str]]) -> bytes:
    """A minimal PDF with one Helvetica text line per string; ASCII text only."""
    objects = [
        b"<< /Type /Catalog /Pages 2 0 R >>",
        b"",  # page tree, written once the page objects are numbered
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>",
    ]
    kids: list[str] = []
    for lines in pages:
        page_id, content_id = len(objects) + 1, len(objects) + 2
        kids.append(f"{page_id} 0 R")
        ops = ["BT", "/F1 12 Tf", "14 TL", "72 720 Td"]
        for line in lines:
            escaped = line.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
            ops.append(f"({escaped}) Tj T*")
        ops.append("ET")
        stream = "\n".join(ops).encode("ascii")
        objects.append(
            b"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 612 792] "
            b"/Resources << /Font << /F1 3 0 R >> >> /Contents %d 0 R >>" % content_id
        )
        objects.append(b"<< /Length %d >>\nstream\n%s\nendstream" % (len(stream), stream))
    objects[1] = b"<< /Type /Pages /Kids [%s] /Count %d >>" % (
        " ".join(kids).encode(),
        len(pages),
    )
    out = bytearray(b"%PDF-1.4\n")
    offsets: list[int] = []
    for number, body in enumerate(objects, start=1):
        offsets.append(len(out))
        out += b"%d 0 obj\n%s\nendobj\n" % (number, body)
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objects) + 1)
    for offset in offsets:
        out += b"%010d 00000 n \n" % offset
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (
        len(objects) + 1,
        xref,
    )
    return bytes(out)
