"""The simulator binary, built once per session."""

from __future__ import annotations

from pathlib import Path

import pytest

from esim_conformance import runner


@pytest.fixture(scope="session")
def binary() -> Path:
    return runner.build()
