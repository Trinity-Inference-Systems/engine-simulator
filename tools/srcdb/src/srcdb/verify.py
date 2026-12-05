"""Mechanical check of quoted facts against the text of their stored source files."""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import Any

from .corpus import Corpus, Fact, Record, load
from .extract import load_pages
from .repo import Repo
from .schema import PRESSURE_REF_HINTS, TEXT_EXTS, UNIT_ALIASES
from .text import canonical, has_number, numbers_in, page_forms


class PageIndex:
    """Comparison forms and printed numbers of each page of one file, computed on demand."""

    def __init__(self, pages_by_mode: dict[str, list[str]]) -> None:
        self._modes = list(pages_by_mode.values())
        self.page_count = max((len(pages) for pages in self._modes), default=0)
        self._forms: dict[int, tuple[str, ...]] = {}
        self._numbers: dict[int, set[float]] = {}
        self._has_text: bool | None = None

    def raw(self, page: int) -> list[str]:
        """The page's text in each extraction mode; empty outside the document."""
        if not 1 <= page <= self.page_count:
            return []
        return [pages[page - 1] for pages in self._modes if page <= len(pages)]

    def forms(self, page: int) -> tuple[str, ...]:
        if page not in self._forms:
            forms: dict[str, None] = {}
            for text in self.raw(page):
                forms.update(dict.fromkeys(page_forms(text)))
            self._forms[page] = tuple(forms)
        return self._forms[page]

    def numbers(self, page: int) -> set[float]:
        if page not in self._numbers:
            found: set[float] = set()
            for text in self.raw(page):
                found |= numbers_in(text)
            self._numbers[page] = found
        return self._numbers[page]

    def contains(self, page: int, needle: str) -> bool:
        return any(needle in form for form in self.forms(page))

    def pages_with(self, needle: str) -> list[int]:
        return [p for p in range(1, self.page_count + 1) if self.contains(p, needle)]

    def anywhere(self, needle: str) -> bool:
        return any(self.contains(p, needle) for p in range(1, self.page_count + 1))

    @property
    def has_text(self) -> bool:
        if self._has_text is None:
            self._has_text = any(text.strip() for pages in self._modes for text in pages)
        return self._has_text


@dataclass
class VerifyReport:
    passed: int = 0
    failed: list[str] = field(default_factory=list)
    skipped: list[str] = field(default_factory=list)
    visual: list[str] = field(default_factory=list)
    unverified: int = 0
    warnings: list[str] = field(default_factory=list)
    evidence_checked: int = 0
    evidence_failed: list[str] = field(default_factory=list)
    evidence_visual: list[str] = field(default_factory=list)


# Evidence may elide text between fragments with an ellipsis.
_ELISION = re.compile(r"\.\.\.|\u2026")


def _index(repo: Repo, indexes: dict[tuple[str, str], PageIndex], sha: str, ext: str) -> PageIndex:
    key = (sha, ext)
    index = indexes.get(key)
    if index is None:
        index = indexes[key] = PageIndex(load_pages(repo, sha, ext))
    return index


def verify(repo: Repo) -> VerifyReport:
    corpus, load_report = load(repo)
    report = VerifyReport()
    report.failed.extend(load_report.errors)
    indexes: dict[tuple[str, str], PageIndex] = {}
    for fact in corpus.facts:
        mode = fact.data.get("verification")
        if mode == "none":
            report.unverified += 1
        elif mode == "visual":
            report.visual.append(fact.where)
        elif mode != "quote":
            report.failed.append(f"{fact.where}: verification must be quote, visual or none")
        else:
            _verify_quote(repo, corpus, fact, indexes, report)
    for record in corpus.records.values():
        _verify_evidence(repo, record, indexes, report)
    return report


def _verify_evidence(
    repo: Repo,
    record: Record,
    indexes: dict[tuple[str, str], PageIndex],
    report: VerifyReport,
) -> None:
    """Checks that every fragment of a record's evidence is in its stored file, when the
    file is stored locally."""
    stored, evidence = record.stored, record.data.get("evidence")
    if stored is None or not isinstance(evidence, str) or not evidence.strip():
        return
    if record.data.get("evidence_verification") == "visual":
        report.evidence_visual.append(record.file)
        return
    sha, ext = stored
    if ext not in TEXT_EXTS or not repo.blob_path(sha, ext).is_file():
        return
    index = _index(repo, indexes, sha, ext)
    if not index.has_text:
        report.evidence_failed.append(
            f'{record.file}: the file has no extractable text; use evidence_verification = "visual"'
        )
        return
    needles = [
        (fragment, needle)
        for fragment in _ELISION.split(evidence)
        if len(needle := canonical(fragment)) >= 3
    ]
    if not needles:
        report.evidence_failed.append(f"{record.file}: evidence has no verifiable text fragment")
        return
    report.evidence_checked += 1
    for fragment, needle in needles:
        if not index.anywhere(needle):
            shown = " ".join(fragment.split())[:80]
            report.evidence_failed.append(f"{record.file}: evidence not in the file: {shown!r}")
            return


def _verify_quote(
    repo: Repo,
    corpus: Corpus,
    fact: Fact,
    indexes: dict[tuple[str, str], PageIndex],
    report: VerifyReport,
) -> None:
    data, where = fact.data, fact.where
    source = data.get("source")
    record = corpus.records.get(source) if isinstance(source, str) else None
    if record is None:
        report.failed.append(f"{where}: unknown source {source!r}")
        return
    stored = record.stored
    if stored is None:
        report.failed.append(f"{where}: source {record.id} has no stored file (blob)")
        return
    sha, ext = stored
    if ext not in TEXT_EXTS:
        report.failed.append(f"{where}: source {record.id} is {ext}, which has no text to quote")
        return
    if not repo.blob_path(sha, ext).is_file():
        report.skipped.append(f"{where}: the file of {record.id} is not stored locally")
        return
    page, quote = data.get("page"), data.get("quote")
    if not isinstance(page, int) or isinstance(page, bool) or not isinstance(quote, str):
        report.failed.append(f"{where}: page or quote missing or malformed")
        return
    index = _index(repo, indexes, sha, ext)
    problem = _quote_problem(index, page, quote)
    if problem is None and data.get("derived") is not True:
        problem = _value_problem(data.get("value"), quote, index, page)
    if problem is not None:
        report.failed.append(f"{where}: {problem}")
        return
    report.passed += 1
    report.warnings.extend(f"{where}: {w}" for w in _unit_warnings(data, quote, index, page))


def _page_list(pages: list[int]) -> str:
    shown = ", ".join(str(p) for p in pages[:10])
    return shown + (" and more" if len(pages) > 10 else "")


def _quote_problem(index: PageIndex, page: int, quote: str) -> str | None:
    if not index.has_text:
        return 'the file has no extractable text; use verification = "visual"'
    if not 1 <= page <= index.page_count:
        return f"page {page} is outside 1..{index.page_count}"
    needle = canonical(quote)
    if not needle:
        return "quote is empty"
    if index.contains(page, needle):
        return None
    elsewhere = index.pages_with(needle)
    if elsewhere:
        return f"quote is on page {_page_list(elsewhere)}, not page {page}"
    return "quote not found in the file"


def _cell_in(cell: Any, numbers: set[float], text: str) -> bool:
    if isinstance(cell, bool):
        return False
    if isinstance(cell, int | float):
        return has_number(numbers, cell)
    if isinstance(cell, str):
        needle = canonical(cell)
        return bool(needle) and needle in text
    return False


def _value_problem(value: Any, quote: str, index: PageIndex, page: int) -> str | None:
    if isinstance(value, bool):
        return None
    numbers, text = numbers_in(quote), canonical(quote)
    if isinstance(value, int | float | str):
        return None if _cell_in(value, numbers, text) else f"value {value!r} not in quote"
    if not isinstance(value, list) or not value:
        return "value has an unsupported shape"
    if not all(isinstance(row, list) for row in value):
        missing = [x for x in value if not _cell_in(x, numbers, text)]
        return f"array elements not in quote: {missing}" if missing else None
    if not any(all(_cell_in(c, numbers, text) for c in row) for row in value):
        return "no table row has all of its cells in the quote"
    nearby = index.numbers(page) | index.numbers(page + 1)
    absent = sorted(
        {
            c
            for row in value
            for c in row
            if isinstance(c, int | float) and not isinstance(c, bool) and not has_number(nearby, c)
        }
    )
    if absent:
        return f"table cells not on page {page} or {page + 1}: {absent}"
    nearby_forms = index.forms(page) + index.forms(page + 1)
    absent_strings = sorted(
        {
            c
            for row in value
            for c in row
            if isinstance(c, str)
            and (needle := canonical(c))
            and not any(needle in form for form in nearby_forms)
        }
    )
    if absent_strings:
        return f"table string cells not on page {page} or {page + 1}: {absent_strings}"
    return None


def _unit_warnings(data: dict[str, Any], quote: str, index: PageIndex, page: int) -> list[str]:
    unit, units = data.get("unit"), data.get("units")
    if isinstance(unit, str):
        names = [unit]
    elif isinstance(units, list):
        names = [u for u in units if isinstance(u, str)]
    else:
        names = []
    text = canonical(quote)
    around = [form for p in (page - 1, page, page + 1) for form in index.forms(p)]
    warnings: list[str] = []
    for name in names:
        aliases = UNIT_ALIASES.get(name)
        if aliases and not any(a in text or any(a in form for form in around) for a in aliases):
            warnings.append(f"unit {name} appears in neither the quote nor the page")
    ref = data.get("pressure_ref")
    if isinstance(ref, str):
        for other, hints in PRESSURE_REF_HINTS.items():
            if other != ref and any(h in text for h in hints):
                warnings.append(f"pressure_ref is {ref} but the quote reads {other}")
    return warnings
