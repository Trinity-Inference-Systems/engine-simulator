"""Shared runs of the conformance tests: the simulator is built once and each scenario run
once per session."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from esim_conformance import runner


@pytest.fixture(scope="session")
def binary() -> Path:
    return runner.build()


@pytest.fixture(scope="session")
def rt_run(binary: Path, tmp_path_factory: pytest.TempPathFactory) -> runner.Run:
    return runner.run("m4-roundtrip.toml", tmp_path_factory.mktemp("roundtrip"))


@pytest.fixture(scope="session")
def cold(binary: Path, tmp_path_factory: pytest.TempPathFactory) -> runner.Run:
    return runner.run("m4-cold-stale.toml", tmp_path_factory.mktemp("cold"))


@pytest.fixture(scope="session")
def vcan() -> str:
    iface = os.environ.get("ESIM_VCAN", "")
    if not iface or not Path(f"/sys/class/net/{iface}").exists():
        pytest.skip("live bus tests need ESIM_VCAN naming an existing interface")
    return iface
