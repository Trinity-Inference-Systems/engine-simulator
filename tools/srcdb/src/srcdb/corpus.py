"""Loading and schema validation of the registry, source records and facts."""

from __future__ import annotations

import datetime as dt
import json
import math
import tomllib
from collections import defaultdict
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, TypeGuard

from .blobs import sha256_file
from .repo import Repo
from .schema import (
    ACCESS,
    BLOB_EXTS,
    BLOB_REF,
    CONFIDENCE,
    ENGINE_ID,
    EVIDENCE_MODES,
    FACT_KEY,
    HTTP_URL,
    KEY_ROOTS,
    KINDS,
    NON_NUMERIC_UNITS,
    PRESSURE_REFS,
    PRESSURE_UNITS,
    PUBLISHED,
    RECORD_ID,
    STATUSES,
    TEXT_EXTS,
    TOPICS,
    UNITS,
    VARIANT_ID,
    VERIFICATION,
)

_STR = "a string"
_BOOL = "a boolean"
_INT = "an integer"
_DATE = "an unquoted date"
_STRS = "an array of strings"
_TABLES = "an array of tables"
_ANY = "a value"


def _is_int(value: Any) -> TypeGuard[int]:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_date(value: Any) -> TypeGuard[dt.date]:
    return isinstance(value, dt.date) and not isinstance(value, dt.datetime)


_IS: dict[str, Callable[[Any], bool]] = {
    _STR: lambda v: isinstance(v, str),
    _BOOL: lambda v: isinstance(v, bool),
    _INT: _is_int,
    _DATE: _is_date,
    _STRS: lambda v: isinstance(v, list) and all(isinstance(x, str) for x in v),
    _TABLES: lambda v: isinstance(v, list) and all(isinstance(x, dict) for x in v),
    _ANY: lambda v: True,
}

type Spec = dict[str, tuple[str, bool]]

_ENGINE_SPEC: Spec = {
    "name": (_STR, True),
    "status": (_STR, True),
    "variants": (_TABLES, False),
    "notes": (_STR, False),
}
_VARIANT_SPEC: Spec = {"id": (_STR, True), "description": (_STR, True), "notes": (_STR, False)}
_RECORD_SPEC: Spec = {
    "id": (_STR, True),
    "title": (_STR, True),
    "publisher": (_STR, True),
    "kind": (_STR, True),
    "engines": (_STRS, True),
    "topics": (_STRS, True),
    "url": (_STR, True),
    "retrieved": (_DATE, True),
    "access": (_STR, True),
    "fetched": (_BOOL, True),
    "evidence": (_STR, True),
    "evidence_verification": (_STR, False),
    "authors": (_STRS, False),
    "doc_number": (_STR, False),
    "published": (_STR, False),
    "landing_url": (_STR, False),
    "archive_url": (_STR, False),
    "doi": (_STR, False),
    "license": (_STR, False),
    "pages": (_INT, False),
    "blob": (_STR, False),
    "blob_ext": (_STR, False),
    "variants": (_STRS, False),
    "notes": (_STR, False),
}
_FACT_SPEC: Spec = {
    "key": (_STR, True),
    "variant": (_STR, True),
    "value": (_ANY, True),
    "unit": (_STR, False),
    "columns": (_STRS, False),
    "units": (_STRS, False),
    "pressure_ref": (_STR, False),
    "source": (_STR, True),
    "page": (_INT, False),
    "locator": (_STR, True),
    "quote": (_STR, False),
    "confidence": (_STR, True),
    "verification": (_STR, True),
    "condition": (_STR, False),
    "derived": (_BOOL, False),
    "derivation": (_STR, False),
    "canonical": (_BOOL, False),
    "notes": (_STR, False),
}
# Non-numeric value shapes and the only unit each accepts.
_UNIT_FOR_SHAPE = {"bool": "bool", "string": "text", "strings": "text"}


@dataclass(frozen=True)
class Engine:
    id: str
    status: str
    variants: frozenset[str]


@dataclass(frozen=True)
class Record:
    id: str
    file: str
    data: dict[str, Any]

    @property
    def stored(self) -> tuple[str, str] | None:
        """(sha256 hex digest, extension) of the stored file the record names, if well formed."""
        blob, ext = self.data.get("blob"), self.data.get("blob_ext")
        if not isinstance(blob, str) or not isinstance(ext, str) or ext not in BLOB_EXTS:
            return None
        match = BLOB_REF.fullmatch(blob)
        return (match.group(1), ext) if match else None


@dataclass(frozen=True)
class Fact:
    engine: str
    file: str
    index: int
    data: dict[str, Any]

    @property
    def where(self) -> str:
        return f"{self.file}#{self.index} {self.data.get('key', '?')}"


@dataclass
class Corpus:
    repo: Repo
    engines: dict[str, Engine]
    records: dict[str, Record]
    facts: list[Fact]


@dataclass
class Report:
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    missing_blobs: list[str] = field(default_factory=list)

    def error(self, where: str, message: str) -> None:
        self.errors.append(f"{where}: {message}")

    def warn(self, where: str, message: str) -> None:
        self.warnings.append(f"{where}: {message}")

    def missing_blob(self, where: str, message: str) -> None:
        self.missing_blobs.append(f"{where}: {message}")


def load(repo: Repo) -> tuple[Corpus, Report]:
    """Parses the registry, records and fact files; parse failures land in the report."""
    report = Report()
    engines = _load_registry(repo, report)
    records: dict[str, Record] = {}
    for path in sorted(repo.records_dir.glob("*.toml")):
        data = _read_toml(repo, path, report)
        if data is not None:
            records[path.stem] = Record(path.stem, repo.rel(path), data)
    facts: list[Fact] = []
    for path in sorted(repo.engines_dir.glob("*/facts/*.toml")):
        data = _read_toml(repo, path, report)
        if data is None:
            continue
        file = repo.rel(path)
        extra = sorted(set(data) - {"fact"})
        if extra:
            report.error(file, f"only [[fact]] tables are allowed, found {', '.join(extra)}")
        items = data.get("fact", [])
        if not isinstance(items, list):
            report.error(file, "fact must be an array of tables")
            continue
        for index, item in enumerate(items, start=1):
            if isinstance(item, dict):
                facts.append(Fact(path.parent.parent.name, file, index, item))
            else:
                report.error(f"{file}#{index}", "fact must be a table")
    return Corpus(repo, engines, records, facts), report


def validate(repo: Repo, *, allow_missing_blobs: bool = False) -> Report:
    corpus, report = load(repo)
    today = dt.date.today()
    for record in corpus.records.values():
        _check_record(record, corpus, report, today, allow_missing_blobs=allow_missing_blobs)
    _check_duplicates(corpus.records, report)
    for fact in corpus.facts:
        _check_fact(fact, corpus, report)
    _check_conflicts(corpus.facts, report)
    return report


def _read_toml(repo: Repo, path: Path, report: Report) -> dict[str, Any] | None:
    try:
        with path.open("rb") as f:
            return tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError) as e:
        report.error(repo.rel(path), f"cannot parse: {e}")
        return None


def _check_types(data: dict[str, Any], spec: Spec, where: str, report: Report) -> None:
    for key in sorted(set(data) - set(spec)):
        report.error(where, f"unknown key {key!r}")
    for key, (kind, required) in spec.items():
        if key not in data:
            if required:
                report.error(where, f"missing {key!r}")
        elif not _IS[kind](data[key]):
            report.error(where, f"{key!r} must be {kind}")


def _check_enum(
    data: dict[str, Any], key: str, allowed: frozenset[str], where: str, report: Report
) -> None:
    value = data.get(key)
    if isinstance(value, str) and value not in allowed:
        report.error(where, f"{key} {value!r} is not one of {', '.join(sorted(allowed))}")


def _load_registry(repo: Repo, report: Report) -> dict[str, Engine]:
    file = repo.rel(repo.registry_path)
    data = _read_toml(repo, repo.registry_path, report)
    if data is None:
        return {}
    extra = sorted(set(data) - {"engines"})
    if extra:
        report.error(file, f"unknown top-level keys: {', '.join(extra)}")
    if "engines" not in data:
        report.error(file, "missing 'engines' table")
        return {}
    table = data["engines"]
    if not isinstance(table, dict):
        report.error(file, "engines must be a table")
        return {}
    engines: dict[str, Engine] = {}
    seen: set[str] = set()
    for engine_id, body in table.items():
        where = f"{file} engines.{engine_id}"
        if not ENGINE_ID.fullmatch(engine_id):
            report.error(where, "id must be lowercase letters, digits and single hyphens")
        if not isinstance(body, dict):
            report.error(where, "must be a table")
            continue
        _check_types(body, _ENGINE_SPEC, where, report)
        _check_enum(body, "status", STATUSES, where, report)
        variants: set[str] = set()
        raw = body.get("variants", [])
        for n, variant in enumerate(raw if isinstance(raw, list) else [], start=1):
            vwhere = f"{where}.variants[{n}]"
            if not isinstance(variant, dict):
                continue
            _check_types(variant, _VARIANT_SPEC, vwhere, report)
            vid = variant.get("id")
            if not isinstance(vid, str):
                continue
            if not VARIANT_ID.fullmatch(vid):
                report.error(vwhere, "id must be lowercase letters, digits, '.' and '-'")
            elif not vid.startswith(engine_id + "-"):
                report.error(vwhere, f"id must start with {engine_id}-")
            if vid in seen:
                report.error(vwhere, f"variant id {vid!r} is used twice")
            seen.add(vid)
            variants.add(vid)
        status = body.get("status")
        if status == "selected" and not variants:
            report.warn(where, "selected but has no variants")
        engines[engine_id] = Engine(
            engine_id, status if isinstance(status, str) else "", frozenset(variants)
        )
    return engines


def _check_record(
    record: Record,
    corpus: Corpus,
    report: Report,
    today: dt.date,
    *,
    allow_missing_blobs: bool = False,
) -> None:
    data, where = record.data, record.file
    _check_types(data, _RECORD_SPEC, where, report)
    if not RECORD_ID.fullmatch(record.id) or len(record.id) > 80:
        report.error(
            where,
            "file name must be lowercase letters, digits and single hyphens, at most 80 long",
        )
    if "id" in data and data["id"] != record.id:
        report.error(where, f"id {data['id']!r} differs from the file name {record.id!r}")
    _check_enum(data, "kind", KINDS, where, report)
    _check_enum(data, "access", ACCESS, where, report)
    topics = data.get("topics")
    if isinstance(topics, list):
        if not topics:
            report.error(where, "topics is empty")
        for topic in topics:
            if topic not in TOPICS:
                report.error(where, f"topic {topic!r} is not in the topic list")
    engines = data.get("engines")
    if isinstance(engines, list):
        for engine in engines:
            if engine not in corpus.engines:
                report.error(where, f"engine {engine!r} is not in the registry")
    for key in ("topics", "engines", "authors", "variants"):
        values = data.get(key)
        if isinstance(values, list) and len({str(v) for v in values}) != len(values):
            report.error(where, f"{key} has duplicates")
    url = data.get("url")
    if isinstance(url, str):
        if not url and data.get("access") != "offline":
            report.error(where, "url is empty but access is not offline")
        elif url and not HTTP_URL.fullmatch(url):
            report.error(where, "url must be an http(s) URL")
    for key in ("landing_url", "archive_url"):
        value = data.get(key)
        if isinstance(value, str) and not HTTP_URL.fullmatch(value):
            report.error(where, f"{key} must be an http(s) URL")
    fetched, evidence = data.get("fetched"), data.get("evidence")
    if isinstance(fetched, bool) and isinstance(evidence, str):
        if fetched and not evidence.strip():
            report.error(where, "fetched = true needs evidence copied from the document")
        if not fetched and evidence:
            report.error(where, "evidence must be empty when fetched = false")
        if len(evidence) > 300:
            report.error(where, f"evidence has {len(evidence)} characters; at most 300")
    _check_enum(data, "evidence_verification", EVIDENCE_MODES, where, report)
    if data.get("evidence_verification") == "visual" and "blob" not in data:
        report.error(where, "evidence_verification = visual needs a stored file (blob)")
    published = data.get("published")
    if isinstance(published, str) and not PUBLISHED.fullmatch(published):
        report.error(where, "published must be YYYY, YYYY-MM or YYYY-MM-DD")
    retrieved = data.get("retrieved")
    if _is_date(retrieved) and retrieved > today + dt.timedelta(days=1):
        report.error(where, f"retrieved {retrieved} is in the future")
    pages = data.get("pages")
    if _is_int(pages) and pages < 1:
        report.error(where, "pages must be at least 1")
    _check_blob(record, corpus.repo, report, allow_missing_blobs=allow_missing_blobs)


def _check_blob(
    record: Record,
    repo: Repo,
    report: Report,
    *,
    allow_missing_blobs: bool = False,
) -> None:
    data, where = record.data, record.file
    blob, ext = data.get("blob"), data.get("blob_ext")
    if blob is None and ext is None:
        return
    if blob is None or ext is None:
        report.error(where, "blob and blob_ext go together")
        return
    if isinstance(blob, str) and not BLOB_REF.fullmatch(blob):
        report.error(where, "blob must be 'sha256:' followed by 64 lowercase hex digits")
    _check_enum(data, "blob_ext", BLOB_EXTS, where, report)
    stored = record.stored
    if stored is None:
        return
    path = repo.blob_path(*stored)
    if not path.is_file():
        if allow_missing_blobs:
            report.missing_blob(where, "file not stored locally (srcdb add <file>)")
        else:
            report.warn(where, "file not stored locally (srcdb add <file>)")
    elif sha256_file(path) != stored[0]:
        report.error(where, f"stored file {path.name} does not match its hash")


def _check_duplicates(records: dict[str, Record], report: Report) -> None:
    seen: dict[tuple[str, str], str] = {}
    for record in records.values():
        for key in ("url", "doi", "blob"):
            value = record.data.get(key)
            if not isinstance(value, str) or not value:
                continue
            normalized = value.lower() if key == "doi" else value.rstrip("/")
            first = seen.setdefault((key, normalized), record.id)
            if first != record.id:
                report.error(record.file, f"same {key} as record {first!r}")


def _is_number(value: Any) -> bool:
    return isinstance(value, int | float) and not isinstance(value, bool) and math.isfinite(value)


def _value_shape(value: Any) -> str | None:
    """bool, number, string, numbers, strings or table; None for anything else."""
    if isinstance(value, bool):
        return "bool"
    if isinstance(value, int | float):
        return "number" if math.isfinite(value) else None
    if isinstance(value, str):
        return "string"
    if not isinstance(value, list) or not value:
        return None
    if all(isinstance(row, list) for row in value):
        width = len(value[0])
        rows_ok = all(
            len(row) == width and all(_is_number(c) or isinstance(c, str) for c in row)
            for row in value
        )
        return "table" if width and rows_ok else None
    if all(_is_number(x) for x in value):
        return "numbers"
    if all(isinstance(x, str) for x in value):
        return "strings"
    return None


def _check_fact_units(data: dict[str, Any], shape: str | None, where: str, report: Report) -> None:
    unit, columns, units = data.get("unit"), data.get("columns"), data.get("units")
    used: list[str] = []
    if shape == "table":
        rows = data["value"]
        width = len(rows[0])
        if unit is not None:
            report.error(where, "a table takes units, not unit")
        for key, values in (("columns", columns), ("units", units)):
            if values is None:
                report.error(where, f"a table needs {key}")
            elif isinstance(values, list) and len(values) != width:
                report.error(where, f"{key} has {len(values)} entries for {width} columns")
        if isinstance(columns, list) and len({str(c) for c in columns}) != len(columns):
            report.error(where, "columns has duplicates")
        if isinstance(units, list):
            used = [u for u in units if isinstance(u, str)]
            if len(units) == width and all(isinstance(u, str) for u in units):
                col_names = columns if isinstance(columns, list) and len(columns) == width else None
                for col_idx, col_unit in enumerate(units):
                    col_label = (
                        f"column {col_names[col_idx]!r}"
                        if col_names is not None
                        else f"column {col_idx}"
                    )
                    if col_unit == "bool":
                        report.error(
                            where,
                            f"{col_label} cannot use unit 'bool'; tables hold numbers and strings",
                        )
                    elif col_unit == "text":
                        if any(not isinstance(row[col_idx], str) for row in rows):
                            report.error(
                                where,
                                f"{col_label} has unit 'text' but contains non-string cells",
                            )
                    elif col_unit in UNITS and any(not _is_number(row[col_idx]) for row in rows):
                        report.error(
                            where,
                            f"{col_label} has numeric unit {col_unit!r} "
                            "but contains non-numeric cells",
                        )
    elif shape is not None:
        for key, values in (("columns", columns), ("units", units)):
            if values is not None:
                report.error(where, f"{key} is only for tables")
        if unit is None:
            report.error(where, "missing 'unit'")
        elif isinstance(unit, str):
            used = [unit]
            required = _UNIT_FOR_SHAPE.get(shape)
            if required is not None and unit != required:
                report.error(where, f"a {shape} value takes unit = {required!r}")
            elif required is None and unit in NON_NUMERIC_UNITS:
                report.error(where, f"unit {unit!r} is for non-numeric values")
    for name in used:
        if name not in UNITS:
            report.error(where, f"unit {name!r} is not in the unit list")
    is_pressure = any(name in PRESSURE_UNITS for name in used)
    ref = data.get("pressure_ref")
    if is_pressure and ref is None:
        report.error(where, "a pressure unit needs pressure_ref (absolute, gauge or differential)")
    elif ref is not None and not is_pressure:
        report.error(where, "pressure_ref without a pressure unit")
    _check_enum(data, "pressure_ref", PRESSURE_REFS, where, report)


def _check_fact(fact: Fact, corpus: Corpus, report: Report) -> None:
    data, where = fact.data, fact.where
    _check_types(data, _FACT_SPEC, where, report)
    engine = corpus.engines.get(fact.engine)
    if engine is None:
        report.error(where, f"engine directory {fact.engine!r} is not in the registry")
    key = data.get("key")
    if isinstance(key, str):
        if not FACT_KEY.fullmatch(key):
            report.error(where, "key must be dotted lowercase segments, like geometry.bore")
        elif key.split(".", 1)[0] not in KEY_ROOTS:
            report.error(where, f"key must start with one of {', '.join(sorted(KEY_ROOTS))}")
    variant = data.get("variant")
    if engine is not None and isinstance(variant, str) and variant not in engine.variants:
        report.error(where, f"unknown variant {variant!r} for engine {fact.engine}")
    shape = None
    if "value" in data:
        shape = _value_shape(data["value"])
        if shape is None:
            report.error(
                where,
                "value must be a finite number, a string, a boolean, a non-empty array of "
                "numbers or of strings, or a table of equal-length rows of numbers and strings",
            )
    _check_fact_units(data, shape, where, report)
    _check_enum(data, "confidence", CONFIDENCE, where, report)
    _check_enum(data, "verification", VERIFICATION, where, report)

    source = data.get("source")
    record = corpus.records.get(source) if isinstance(source, str) else None
    if isinstance(source, str) and record is None:
        report.error(where, f"unknown source {source!r}")
    if record is not None:
        listed = record.data.get("engines")
        if isinstance(listed, list) and fact.engine not in listed:
            report.error(where, f"source {record.id} does not list engine {fact.engine}")

    verification = data.get("verification")
    page, quote = data.get("page"), data.get("quote")
    if verification in ("quote", "visual"):
        for name, value in (("page", page), ("quote", quote)):
            if value is None:
                report.error(where, f"missing {name!r}")
        if record is not None:
            stored = record.stored
            if stored is None:
                report.error(
                    where, f"verification = {verification!r} needs the source file stored (blob)"
                )
            elif verification == "quote" and stored[1] not in TEXT_EXTS:
                report.error(where, f"source {record.id} is {stored[1]}; quotes need text")
    elif verification == "none" and data.get("confidence") in ("A", "B"):
        report.error(where, "verification = 'none' allows confidence C or D only")
    if _is_int(page):
        pages = record.data.get("pages") if record is not None else None
        if page < 1:
            report.error(where, "page must be at least 1")
        elif _is_int(pages) and page > pages:
            report.error(where, f"page {page} is beyond the document's {pages} pages")
    if isinstance(quote, str):
        if not quote.strip():
            report.error(where, "quote is empty")
        elif len(quote) > 600:
            report.error(where, f"quote has {len(quote)} characters; at most 600")
    locator = data.get("locator")
    if isinstance(locator, str) and not locator.strip():
        report.error(where, "locator is empty")
    derived, derivation = data.get("derived"), data.get("derivation")
    if derived is True and not (isinstance(derivation, str) and derivation.strip()):
        report.error(where, "derived = true needs a derivation")
    elif derivation is not None and derived is not True:
        report.error(where, "derivation without derived = true")
    if data.get("canonical") is True and data.get("confidence") == "D":
        report.error(where, "confidence D facts cannot be canonical")


def _fact_signature(data: dict[str, Any]) -> str:
    return json.dumps(
        [
            data.get("value"),
            data.get("unit"),
            data.get("units"),
            data.get("columns"),
            data.get("pressure_ref"),
        ],
        default=str,
    )


def _check_conflicts(facts: list[Fact], report: Report) -> None:
    groups: defaultdict[tuple[str, str, str, str], list[Fact]] = defaultdict(list)
    for fact in facts:
        data = fact.data
        variant, key, condition = data.get("variant"), data.get("key"), data.get("condition", "")
        if isinstance(variant, str) and isinstance(key, str) and isinstance(condition, str):
            groups[(fact.engine, variant, key, condition)].append(fact)
    for (_, variant, key, condition), group in groups.items():
        signatures = {_fact_signature(f.data) for f in group}
        marked = sum(f.data.get("canonical") is True for f in group)
        context = f"{variant}, {condition}" if condition else variant
        if len(signatures) >= 2:
            if marked != 1:
                report.error(
                    ", ".join(f.where for f in group),
                    f"{len(group)} facts give different values for {key} ({context}); "
                    f"mark exactly one canonical (marked: {marked})",
                )
        elif marked > 1:
            report.error(
                ", ".join(f.where for f in group),
                f"{len(group)} facts for {key} ({context}) mark more than one canonical "
                f"(marked: {marked})",
            )
