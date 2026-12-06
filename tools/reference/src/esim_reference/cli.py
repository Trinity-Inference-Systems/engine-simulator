"""Command line interface: uv run esim-ref <command>."""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from srcdb.repo import SrcdbError, find_repo

from . import liu, tcdi, thermo


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="esim-ref", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser(
        "thermo",
        help="generate the esim-thermo species table and its Cantera reference fixtures",
    )
    commands.add_parser(
        "liu-diesel2",
        help="run the original LiU Diesel 2 code in Octave and write the esim-liu fixtures",
    )
    commands.add_parser(
        "liu-tcdi-egr-vgt",
        help="write the LiU EGR/VGT model's parameter file as JSON (DT 466 VGT and actuators)",
    )
    args = parser.parse_args(argv)
    generators = {
        "thermo": thermo.generate,
        "liu-diesel2": liu.generate,
        "liu-tcdi-egr-vgt": tcdi.generate,
    }
    try:
        repo = find_repo(Path.cwd())
        for path in generators[args.command](repo):
            print(repo.rel(path))
        return 0
    except SrcdbError as e:
        print(f"esim-ref: {e}", file=sys.stderr)
        return 2
