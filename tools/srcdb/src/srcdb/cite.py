"""Checks [src:<id>] citations and relative links in Markdown files."""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import unquote

from .repo import Repo, SrcdbError

_CITATION = re.compile(r"\[src:[^\]]*\]")
_CITED_ID = re.compile(r"src:([^\]\s,;]+)")
_LINK = re.compile(r"!?\[[^\]]*\]\(\s*<?([^)\s>]+)>?(?:\s+[\"'(][^)]*)?\)")
_FENCE = re.compile(r"^\s*(`{3,}|~{3,})(.*)$")
_CODE_SPAN = re.compile(r"(`+).*?\1")


@dataclass
class CiteReport:
    files: int = 0
    citations: int = 0
    unresolved: list[str] = field(default_factory=list)


def _markdown_files(paths: list[Path]) -> list[Path]:
    files: list[Path] = []
    for path in paths:
        if path.is_dir():
            files.extend(sorted(path.rglob("*.md")))
        elif path.is_file():
            files.append(path)
        else:
            raise SrcdbError(f"{path}: no such file or directory")
    return files


def check_citations(repo: Repo, paths: list[Path]) -> CiteReport:
    known = {p.stem for p in repo.records_dir.glob("*.toml")}
    report = CiteReport()
    for md in _markdown_files(paths):
        report.files += 1
        fence: tuple[str, int] | None = None
        for number, line in enumerate(md.read_text(encoding="utf-8").splitlines(), start=1):
            marker = _FENCE.match(line)
            if marker:
                marks, rest = marker.group(1), marker.group(2)
                char, length = marks[0], len(marks)
                if fence is None:
                    # CommonMark forbids backticks in the info string of a backtick fence;
                    # a line like ```code``` [src:x] starts with an inline code span instead.
                    if not (char == "`" and "`" in rest):
                        fence = (char, length)
                        continue
                else:
                    if char == fence[0] and length >= fence[1] and not rest.strip():
                        fence = None
                    continue
            if fence is not None:
                continue
            text = _CODE_SPAN.sub("", line)
            where = f"{repo.rel(md)}:{number}"
            for citation in _CITATION.finditer(text):
                cited_ids = list(_CITED_ID.finditer(citation.group()))
                if not cited_ids:
                    report.unresolved.append(f"{where}: empty citation {citation.group()!r}")
                    continue
                for cited in cited_ids:
                    report.citations += 1
                    if cited.group(1) not in known:
                        report.unresolved.append(f"{where}: unknown source {cited.group(1)!r}")
            for link in _LINK.finditer(text):
                target = link.group(1)
                if "://" in target or target.startswith(("#", "mailto:")):
                    continue
                path = unquote(target.split("#", 1)[0].split("?", 1)[0])
                if not path:
                    continue
                resolved = (
                    repo.root / path.lstrip("/") if path.startswith("/") else md.parent / path
                )
                if not resolved.exists():
                    report.unresolved.append(f"{where}: missing link target {target!r}")
    return report
