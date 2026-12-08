"""Running batches of scenarios through `esim-run`, in parallel, reusing the outputs of a
scenario whose text, binary and engine data have not changed."""

from __future__ import annotations

import hashlib
import re
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from esim_conformance import runner


def _binary_digest() -> str:
    return hashlib.sha256(runner.BINARY.read_bytes()).hexdigest()


# The engine data a run reads and whose edits change its outputs: every engine's model and
# facts, the referenced parameter files and the datalink layouts. Hashed into the run's
# cache key so that editing them invalidates the cached outputs.
DATA_ROOTS = (
    runner.ROOT / "data" / "engines",
    runner.ROOT / "data" / "reference",
    runner.ROOT / "data" / "datalink",
)


def _data_digest() -> str:
    """SHA-256 over every engine data file under `DATA_ROOTS`, sorted by path, so that
    editing the model, parameters or layouts changes the run's cache key."""
    h = hashlib.sha256()
    for root in DATA_ROOTS:
        for p in sorted(root.rglob("*")):
            if p.is_file():
                h.update(p.relative_to(root).as_posix().encode())
                h.update(b"\0")
                h.update(p.read_bytes())
                h.update(b"\0")
    return h.hexdigest()


def run_one(name: str, text: str, out: Path, binary: str = "", data_digest: str = "") -> runner.Run:
    """Runs scenario `text` as `out/<name>.toml` into `out/<name>/`; reuses the outputs
    when the same text ran to completion before with the same binary and engine data
    (`binary` defaults to `_binary_digest()`, `data_digest` to `_data_digest()`).
    Both output paths are resolved to absolute, so a relative `out` works from any
    working directory."""
    out.mkdir(parents=True, exist_ok=True)
    path = (out / f"{name}.toml").resolve()
    run_dir = (out / name).resolve()
    bin_dig = binary or _binary_digest()
    dd = data_digest or _data_digest()
    digest = hashlib.sha256(f"{bin_dig}\0{dd}\0{text}".encode()).hexdigest()
    stamp = run_dir / "scenario.sha256"
    if (
        path.exists()
        and path.read_text(encoding="utf-8") == text
        and stamp.exists()
        and stamp.read_text(encoding="utf-8") == digest
        and (run_dir / "summary.json").exists()
    ):
        return runner.Run(run_dir)
    # Remove any prior stamp before overwriting outputs so an interrupted run never hits cache.
    stamp.unlink(missing_ok=True)
    path.write_text(text, encoding="utf-8")
    result = runner.run(path, run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        dir=run_dir,
        prefix=".scenario.sha256.",
        suffix=".tmp",
        delete=False,
    ) as f:
        tmp = Path(f.name)
        try:
            f.write(digest)
        except BaseException:
            tmp.unlink(missing_ok=True)
            raise
    try:
        tmp.replace(stamp)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    return result


def run_all(jobs: dict[str, str], out: Path, workers: int) -> dict[str, runner.Run]:
    """Runs every `name: scenario text` of `jobs` with `workers` processes at a time."""
    runner.build()
    binary = _binary_digest()
    data_digest = _data_digest()
    with ThreadPoolExecutor(max_workers=max(1, workers)) as pool:
        order = sorted(jobs, key=lambda n: -expected_cost(jobs[n]))
        futures = {n: pool.submit(run_one, n, jobs[n], out, binary, data_digest) for n in order}
        return {n: futures[n].result() for n in jobs}


# Relative cost of a simulated second at the crank-angle level (eight air-path substeps per
# tick) against the mean-value level, from the M9 measurements.
CRANK_ANGLE_COST = 8.0


def expected_cost(text: str) -> float:
    """The expected run time of a scenario, in mean-value simulated seconds: its duration,
    weighted by the cost of its plant level. Longest runs are started first, so the slowest
    runs do not end a campaign alone; the order changes no result."""
    m = re.search(r"^duration_s\s*=\s*([0-9.eE+-]+)", text, re.MULTILINE)
    duration = float(m.group(1)) if m else 0.0
    level = re.search(r'^level\s*=\s*"crank_angle"', text, re.MULTILINE)
    return duration * (CRANK_ANGLE_COST if level else 1.0)
