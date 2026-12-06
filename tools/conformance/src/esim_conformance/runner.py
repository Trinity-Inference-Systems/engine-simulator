"""Running the simulator's `esim-run` binary and reading its outputs (sensors design,
Section 12.3)."""

from __future__ import annotations

import hashlib
import json
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pyarrow.parquet as pq

ROOT = Path(__file__).resolve().parents[4]
SCENARIOS_ROOT = ROOT / "data" / "scenarios"
SCENARIOS = SCENARIOS_ROOT / "deere-4045"
BINARY = ROOT / "target" / "release" / "esim-run"
OUTPUTS = (
    "truth.parquet",
    "measured.parquet",
    "events.parquet",
    "datalink_pg.parquet",
    "datalink_spn.parquet",
    "bus.log",
)


def build() -> Path:
    """Builds `esim-run` (release) and returns the binary's path. The target directory is
    given explicitly: with `CARGO_TARGET_DIR` set, cargo would otherwise build elsewhere and
    leave a stale binary at the path this module runs."""
    subprocess.run(
        [
            "cargo", "build", "--release", "-q", "--target-dir", str(ROOT / "target"),
            "-p", "esim-run", "--bin", "esim-run",
        ],
        cwd=ROOT,
        check=True,
    )  # fmt: skip
    return BINARY


@dataclass
class Run:
    """The outputs of one run."""

    out: Path

    def table(self, name: str) -> dict[str, list[Any]]:
        """A Parquet log as columns."""
        return pq.read_table(self.out / f"{name}.parquet").to_pydict()

    def lines(self, name: str = "bus.log") -> list[str]:
        """The lines of a capture or journal."""
        return (self.out / name).read_text(encoding="utf-8").splitlines()

    def summary(self) -> dict[str, Any]:
        """`summary.json`."""
        return json.loads((self.out / "summary.json").read_text(encoding="utf-8"))

    def identity(self) -> dict[str, str]:
        """The run identity (`esim.*` metadata of `truth.parquet` but the units)."""
        meta = pq.read_metadata(self.out / "truth.parquet").metadata or {}
        return {
            k.decode(): v.decode()
            for k, v in meta.items()
            if k.startswith(b"esim.") and k != b"esim.units"
        }

    def sha256(self, name: str) -> str:
        """SHA-256 of an output file."""
        return hashlib.sha256((self.out / name).read_bytes()).hexdigest()


def run(scenario: Path | str, out: Path, *extra: str) -> Run:
    """Runs a scenario (an absolute path, a path relative to `data/scenarios/` such as
    `ddc-s60/m7-coolant-protection.toml`, or a file name under `data/scenarios/deere-4045`).

    A run the invariant monitor stopped exits 3 after writing its outputs; it is returned
    as a `Run` whose `summary()` carries the violation. Any other non-zero exit raises.
    """
    path = Path(scenario)
    if not path.is_absolute():
        candidate = SCENARIOS_ROOT / path
        path = candidate if candidate.is_file() else SCENARIOS / path
    proc = subprocess.run(
        [str(BINARY), "--scenario", str(path), "--out", str(out), *extra],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    if proc.returncode not in (0, 3):
        raise RuntimeError(f"esim-run failed ({proc.returncode}): {proc.stderr}{proc.stdout}")
    return Run(out)


def frames(lines: list[str]) -> list[tuple[int, int, bytes]]:
    """candump lines → (time ns, identifier, data)."""
    out: list[tuple[int, int, bytes]] = []
    for lineno, line in enumerate(lines, start=1):
        parts = line.split()
        if not parts:
            continue
        if len(parts) < 3 or not parts[0].startswith("(") or not parts[0].endswith(")"):
            raise ValueError(f"line {lineno}: malformed candump line {line!r}")
        ts = parts[0][1:-1]
        if "." in ts:
            sec, frac = ts.split(".", 1)
            t_ns = int(sec) * 1_000_000_000 + int(frac.ljust(9, "0")[:9])
        else:
            t_ns = int(ts) * 1_000_000_000
        ident, sep, data = parts[2].partition("#")
        if sep != "#" or not ident:
            raise ValueError(f"line {lineno}: missing '#' in {parts[2]!r}")
        out.append((t_ns, int(ident, 16), bytes.fromhex(data)))
    return out
