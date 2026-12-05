"""Fixtures shared by the srcdb tests."""

from __future__ import annotations

from pathlib import Path

import pytest

from helpers import make_pdf, make_repo, record, write_record
from srcdb.blobs import store
from srcdb.repo import Repo

PDF_PAGES = [
    [
        "Model 100 General Specifications",
        "Bore 107 mm [4.21 in]",
        "Stroke 124 mm",
        "Boost pressure 200 kPa",
    ],
    [
        "Table 2-4 Coolant temperature sensor",
        "Temperature degC Resistance ohm",
        "0 5000",
        "25 2000",
        "100 180",
    ],
]


@pytest.fixture
def repo(tmp_path: Path) -> Repo:
    return make_repo(tmp_path / "repo")


@pytest.fixture
def pdf_repo(repo: Repo, tmp_path: Path) -> Repo:
    """A repository holding one stored two-page PDF, recorded as acme-manual."""
    src = tmp_path / "manual.pdf"
    src.write_bytes(make_pdf(PDF_PAGES))
    sha, ext = store(repo, src)
    write_record(repo, record(blob=f"sha256:{sha}", blob_ext=ext, pages=2))
    return repo
