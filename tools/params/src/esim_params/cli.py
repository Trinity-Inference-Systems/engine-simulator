"""Command line interface: uv run esim-params <command> <variant>."""

from __future__ import annotations

import argparse
import functools
import sys
from collections.abc import Callable, Sequence
from pathlib import Path

from srcdb.repo import SrcdbError, find_repo

from .engines import ddc_s60, deere_4045, deere_4045_it4, navistar_dt466
from .facts import FactError
from .paramset import ParamError, ParamSet, load_assumptions, relabel
from .units import UnitError

# Variant -> build, which returns its parameter sets by repository-relative path.
BUILDS: dict[str, Callable[[Path], dict[str, ParamSet]]] = {
    deere_4045.VARIANT: deere_4045.build,
    deere_4045_it4.VARIANT: deere_4045_it4.build,
    ddc_s60.VARIANT: ddc_s60.build,
    navistar_dt466.VARIANT: functools.partial(navistar_dt466.build, variant=navistar_dt466.VARIANT),
    navistar_dt466.VARIANT_245: functools.partial(
        navistar_dt466.build, variant=navistar_dt466.VARIANT_245
    ),
}


def _relabel_from_meta(root: Path, ps: ParamSet) -> None:
    """Relabels `ps` by the audit kinds of the assumptions files its `[meta]` `assumptions`
    entry names: repo-root relative, separated by a comma and a space, merged by id."""
    entry = ps.meta.get("assumptions")
    if not entry:
        return
    kinds: dict[str, str] = {}
    for path in entry.split(", "):
        for aid, a in load_assumptions(root / path).items():
            if aid in kinds:
                raise ParamError(f"assumption {aid} declared twice")
            kinds[aid] = a.kind
    relabel(ps, kinds)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="esim-params", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text in [
        ("build", "build the parameter sets from facts and assumptions and write them"),
        ("check", "fail when a written parameter set differs from a fresh build"),
    ]:
        p = commands.add_parser(name, help=text)
        p.add_argument("variant", nargs="?", choices=sorted(BUILDS))
    args = parser.parse_args(argv)
    try:
        repo = find_repo(Path.cwd())
        variants = [args.variant] if args.variant else sorted(BUILDS)
        outputs: dict[str, ParamSet] = {}
        for vid in variants:
            outputs.update(BUILDS[vid](repo.root))
        for ps in outputs.values():
            _relabel_from_meta(repo.root, ps)
        stale = []
        for rel, ps in outputs.items():
            path = repo.root / rel
            text = ps.to_toml()
            if args.command == "build":
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf-8")
                print(rel)
            elif not path.is_file() or path.read_text(encoding="utf-8") != text:
                stale.append(rel)
        for rel in stale:
            print(f"esim-params: {rel} is out of date; run build", file=sys.stderr)
        return 1 if stale else 0
    except (SrcdbError, FactError, ParamError, UnitError) as e:
        print(f"esim-params: {e}", file=sys.stderr)
        return 2
