"""Command line interface: uv run srcdb <command>."""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Callable, Sequence
from pathlib import Path

from .blobs import store
from .catalog import build_catalog, search
from .cite import check_citations
from .corpus import Record, load, validate
from .extract import load_pages, render_page
from .repo import Repo, SrcdbError, find_repo
from .text import canonical, prep
from .verify import PageIndex, verify


def _record(repo: Repo, record_id: str) -> Record:
    corpus, load_report = load(repo)
    if load_report.errors:
        raise SrcdbError("cannot load records:\n" + "\n".join(load_report.errors))
    record = corpus.records.get(record_id)
    if record is None:
        raise SrcdbError(f"no record {record_id!r} in {repo.rel(repo.records_dir)}")
    return record


def _stored(repo: Repo, record: Record) -> tuple[str, str]:
    stored = record.stored
    if stored is None:
        raise SrcdbError(f"record {record.id} names no stored file (blob, blob_ext)")
    if not repo.blob_path(*stored).is_file():
        raise SrcdbError(f"the file of {record.id} is not stored locally; srcdb add <file>")
    return stored


def _cmd_add(repo: Repo, args: argparse.Namespace) -> int:
    sha, ext = store(repo, args.file)
    print(f'blob = "sha256:{sha}"')
    print(f'blob_ext = "{ext}"')
    flow = load_pages(repo, sha, ext).get("flow")
    if ext == "pdf" and flow is not None:
        with_text = sum(1 for page in flow if len(page.strip()) >= 20)
        print(f"pages = {len(flow)}")
        print(f"# text on {with_text} of {len(flow)} pages", end="")
        print("; pages without text need verification = visual" if with_text < len(flow) else "")
    corpus, _ = load(repo)
    users = [r.id for r in corpus.records.values() if r.stored and r.stored[0] == sha]
    if users:
        print(f"# records naming this file: {', '.join(users)}")
    return 0


def _context(index: PageIndex, page: int, text: str) -> str:
    chars = [c for c in prep(text).casefold() if not c.isspace()]
    if not chars:
        return ""
    sep = r"(?:-[ \t]*\r?\n[ \t]*|\s*)"
    pattern = re.compile(sep.join(re.escape(c) for c in chars))
    for raw in index.raw(page):
        prepped = prep(raw)
        folded = prepped.casefold()
        match = pattern.search(folded)
        if match:
            source = prepped if len(folded) == len(prepped) else folded
            start, end = max(0, match.start() - 60), min(len(source), match.end() + 60)
            return " ".join(source[start:end].split())
    return ""


def _cmd_find(repo: Repo, args: argparse.Namespace) -> int:
    record = _record(repo, args.id)
    index = PageIndex(load_pages(repo, *_stored(repo, record)))
    text = " ".join(args.text)
    needle = canonical(text)
    if not needle:
        raise SrcdbError("empty search text")
    hits = index.pages_with(needle)
    for page in hits:
        print(f"page {page}: {_context(index, page, text)}")
    print(f"found on {len(hits)} of {index.page_count} pages")
    return 0 if hits else 1


def _cmd_render(repo: Repo, args: argparse.Namespace) -> int:
    record = _record(repo, args.id)
    sha, ext = _stored(repo, record)
    if ext != "pdf":
        raise SrcdbError(f"{record.id} is {ext}; only PDF pages render")
    print(repo.rel(render_page(repo, record.id, sha, args.page, args.dpi)))
    return 0


def _cmd_search(repo: Repo, args: argparse.Namespace) -> int:
    hits = search(repo, args.query, args.limit, args.engine)
    for source_id, page, snippet in hits:
        print(f"{source_id} p.{page}: {' '.join(snippet.split())}")
    print(f"{len(hits)} hits")
    return 0 if hits else 1


def _cmd_validate(repo: Repo, args: argparse.Namespace) -> int:
    report = validate(repo, allow_missing_blobs=args.allow_missing_blobs)
    for message in report.errors:
        print(f"ERROR {message}")
    for message in report.warnings:
        print(f"WARN {message}")
    print(f"errors: {len(report.errors)}")
    print(f"warnings: {len(report.warnings)}")
    if report.missing_blobs:
        print(f"missing_blobs: {len(report.missing_blobs)}")
    return 1 if report.errors or (args.strict and report.warnings) else 0


def _cmd_verify(repo: Repo, args: argparse.Namespace) -> int:
    report = verify(repo)
    for label, messages in (
        ("FAIL", report.failed),
        ("EVIDENCE", report.evidence_failed),
        ("SKIP", report.skipped),
        ("WARN", report.warnings),
        ("VISUAL", report.visual),
        ("VISUAL-EVIDENCE", report.evidence_visual),
    ):
        for message in messages:
            print(f"{label} {message}")
    print(f"passed: {report.passed}")
    print(f"failed: {len(report.failed)}")
    print(f"skipped: {len(report.skipped)}")
    print(f"visual: {len(report.visual)}")
    print(f"unverified: {report.unverified}")
    print(f"warnings: {len(report.warnings)}")
    print(f"evidence checked: {report.evidence_checked}")
    print(f"evidence failed: {len(report.evidence_failed)}")
    print(f"evidence visual: {len(report.evidence_visual)}")
    failed = report.failed or report.evidence_failed
    return 1 if failed or (args.strict and report.skipped) else 0


def _cmd_build(repo: Repo, args: argparse.Namespace) -> int:
    stats = build_catalog(repo)
    print(f"sources: {stats.sources}")
    print(f"pages: {stats.pages}")
    print(f"facts: {stats.facts}")
    print(f"wrote {repo.rel(repo.catalog_path)}")
    return 0


def _cmd_cite_check(repo: Repo, args: argparse.Namespace) -> int:
    report = check_citations(repo, args.paths)
    for message in report.unresolved:
        print(f"UNRESOLVED {message}")
    print(f"files: {report.files}")
    print(f"citations: {report.citations}")
    print(f"unresolved: {len(report.unresolved)}")
    return 1 if report.unresolved else 0


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="srcdb", description="Source database; see sources/README.md"
    )
    parser.add_argument("--root", type=Path, help="repository root; default: search upward")
    commands = parser.add_subparsers(dest="command", required=True)

    def command(name: str, handler: Callable[[Repo, argparse.Namespace], int], summary: str):
        sub = commands.add_parser(name, help=summary, description=summary)
        sub.set_defaults(handler=handler)
        return sub

    command("add", _cmd_add, "store a document and print its record lines").add_argument(
        "file", type=Path
    )
    find = command("find", _cmd_find, "pages of a stored document containing the text")
    find.add_argument("id")
    find.add_argument("text", nargs="+")
    render = command("render", _cmd_render, "write a PNG of one PDF page to sources/scratch/")
    render.add_argument("id")
    render.add_argument("page", type=int)
    render.add_argument("--dpi", type=int, default=150)
    found = command("search", _cmd_search, "full-text search over all stored pages")
    found.add_argument("query", nargs="+")
    found.add_argument("--limit", type=int, default=20)
    found.add_argument("--engine", help="only documents that list this engine id")
    val = command("validate", _cmd_validate, "check the registry, records and facts")
    val.add_argument("--strict", action="store_true", help="treat warnings as failures")
    val.add_argument(
        "--allow-missing-blobs",
        action="store_true",
        help="allow missing local document files (fresh clone / CI) while keeping strict checks",
    )
    ver = command("verify", _cmd_verify, "check every quoted fact against its source text")
    ver.add_argument(
        "--strict", action="store_true", help="treat skipped verifications as failures"
    )
    command("build", _cmd_build, "write sources/catalog.sqlite")
    command("cite-check", _cmd_cite_check, "check citations and links in Markdown").add_argument(
        "paths", nargs="+", type=Path
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        repo = Repo(args.root.resolve()) if args.root else find_repo(Path.cwd())
        return args.handler(repo, args)
    except SrcdbError as e:
        print(f"srcdb: {e}", file=sys.stderr)
        return 2
