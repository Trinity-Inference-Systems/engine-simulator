"""`esim-harness`: fault campaigns.

    esim-harness matrix  --out DIR [--jobs N] [--variant V]   isolability matrix of V's catalogue
    esim-harness clients --out DIR [--jobs N] [--variant V]   seeded client bugs (J1939 / J1587)
    esim-harness methods --out DIR [--jobs N] [--variant V]   the controller's own diagnosis, scored

Each writes `<command>.json` and `<command>.md` into DIR next to the runs; `--variant`
selects the engine (`deere-4045-hf285-t3`, `deere-4045-it4-below-130kw`,
`ddc-s60-12.7-ddec4`, `navistar-dt466-epa04`).
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

from . import catalogue, clients, matrix, methods, runs


def _matrix(out: Path, jobs: int, variant: str = catalogue.VARIANT) -> matrix.Matrix:
    cat = catalogue.load(catalogue.CATALOGUES[variant])
    done = runs.run_all(matrix.jobs(cat), out / "runs", jobs)
    return matrix.compute(cat, done, workers=jobs)


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(prog="esim-harness", description=__doc__)
    ap.add_argument("command", choices=("matrix", "clients", "methods"))
    ap.add_argument("--out", required=True, type=Path, help="output directory")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel runs")
    ap.add_argument(
        "--variant",
        default=catalogue.VARIANT,
        choices=sorted(catalogue.CATALOGUES),
        help="engine variant to run",
    )
    a = ap.parse_args(argv)
    out: Path = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if a.command == "matrix":
        m = _matrix(out, a.jobs, a.variant)
        (out / "matrix.json").write_text(
            json.dumps(matrix.to_json(m), indent=1) + "\n", encoding="utf-8"
        )
        matrix.write_markdown(m, out / "matrix.md")
    elif a.command == "clients":
        done = runs.run_all(clients.jobs(a.variant), out / "runs", a.jobs)
        result = clients.campaign(done, a.variant)
        (out / "clients.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
        clients.write_markdown(result, out / "clients.md")
    else:
        m = _matrix(out, a.jobs, a.variant)
        result = methods.campaign(m, out / "runs", a.jobs, a.variant)
        (out / "methods.json").write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
        methods.write_markdown(result, out / "methods.md")
