"""SQLite catalog of records, facts and page text, with full-text search over pages."""

from __future__ import annotations

import json
import sqlite3
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .corpus import load
from .extract import load_pages
from .repo import Repo, SrcdbError

_SOURCE_FIELDS = (
    "title", "publisher", "kind", "url", "access", "retrieved", "published", "doc_number",
    "pages", "blob", "blob_ext", "fetched", "notes",
)  # fmt: skip

_SCHEMA = """
CREATE TABLE source (
    id TEXT PRIMARY KEY,
    title TEXT,
    publisher TEXT,
    kind TEXT,
    url TEXT,
    access TEXT,
    retrieved TEXT,
    published TEXT,
    doc_number TEXT,
    pages INTEGER,
    blob TEXT,
    blob_ext TEXT,
    fetched INTEGER,
    notes TEXT,
    record TEXT NOT NULL
);
CREATE TABLE source_engine (
    source_id TEXT NOT NULL REFERENCES source (id),
    engine_id TEXT NOT NULL,
    PRIMARY KEY (source_id, engine_id)
);
CREATE TABLE source_topic (
    source_id TEXT NOT NULL REFERENCES source (id),
    topic TEXT NOT NULL,
    PRIMARY KEY (source_id, topic)
);
CREATE TABLE fact (
    id INTEGER PRIMARY KEY,
    engine TEXT NOT NULL,
    variant TEXT,
    key TEXT,
    value TEXT NOT NULL,
    unit TEXT,
    columns TEXT,
    units TEXT,
    pressure_ref TEXT,
    source_id TEXT,
    page INTEGER,
    locator TEXT,
    quote TEXT,
    confidence TEXT,
    verification TEXT,
    condition TEXT,
    derived INTEGER,
    derivation TEXT,
    canonical INTEGER,
    notes TEXT,
    file TEXT NOT NULL
);
CREATE TABLE page (
    id INTEGER PRIMARY KEY,
    source_id TEXT NOT NULL REFERENCES source (id),
    page INTEGER NOT NULL,
    text TEXT NOT NULL,
    UNIQUE (source_id, page)
);
CREATE VIRTUAL TABLE page_fts USING fts5 (
    text, content = 'page', content_rowid = 'id', tokenize = 'porter unicode61 remove_diacritics 2'
);
"""


@dataclass(frozen=True)
class BuildStats:
    sources: int
    pages: int
    facts: int


def _scalar(value: Any) -> Any:
    """Column value for a record field: TOML scalars as is, anything else as JSON."""
    if value is None or isinstance(value, str | int | float):
        return value
    return json.dumps(value, default=str)


def build_catalog(repo: Repo) -> BuildStats:
    corpus, load_report = load(repo)
    if load_report.errors:
        raise SrcdbError("cannot build catalog:\n" + "\n".join(load_report.errors))
    target = repo.catalog_path
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=target.parent, prefix=f".{target.name}.", suffix=".tmp", delete=False
    ) as f:
        tmp = Path(f.name)
    page_count = 0
    try:
        con = sqlite3.connect(tmp)
        try:
            con.executescript(_SCHEMA)
            for record in corpus.records.values():
                d = record.data
                con.execute(
                    "INSERT INTO source VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                    (
                        record.id,
                        *(_scalar(d.get(k)) for k in _SOURCE_FIELDS),
                        json.dumps(d, default=str, sort_keys=True),
                    ),
                )
                for table, key in (("source_engine", "engines"), ("source_topic", "topics")):
                    values = d.get(key)
                    if isinstance(values, list):
                        con.executemany(
                            f"INSERT OR IGNORE INTO {table} VALUES (?, ?)",
                            [(record.id, str(v)) for v in values],
                        )
                stored = record.stored
                if stored is not None and repo.blob_path(*stored).is_file():
                    flow = load_pages(repo, *stored).get("flow", [])
                    con.executemany(
                        "INSERT INTO page (source_id, page, text) VALUES (?, ?, ?)",
                        [(record.id, n, text) for n, text in enumerate(flow, start=1)],
                    )
                    page_count += len(flow)
            for fact in corpus.facts:
                d = fact.data
                con.execute(
                    "INSERT INTO fact (engine, variant, key, value, unit, columns, units, "
                    "pressure_ref, source_id, page, locator, quote, confidence, verification, "
                    "condition, derived, derivation, canonical, notes, file) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                    (
                        fact.engine,
                        _scalar(d.get("variant")),
                        _scalar(d.get("key")),
                        json.dumps(d.get("value"), default=str),
                        _scalar(d.get("unit")),
                        _scalar(d.get("columns")),
                        _scalar(d.get("units")),
                        _scalar(d.get("pressure_ref")),
                        _scalar(d.get("source")),
                        _scalar(d.get("page")),
                        _scalar(d.get("locator")),
                        _scalar(d.get("quote")),
                        _scalar(d.get("confidence")),
                        _scalar(d.get("verification")),
                        _scalar(d.get("condition")),
                        _scalar(d.get("derived")),
                        _scalar(d.get("derivation")),
                        _scalar(d.get("canonical")),
                        _scalar(d.get("notes")),
                        fact.file,
                    ),
                )
            con.execute("INSERT INTO page_fts (page_fts) VALUES ('rebuild')")
            con.commit()
        finally:
            con.close()
        tmp.replace(target)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    return BuildStats(len(corpus.records), page_count, len(corpus.facts))


def search(
    repo: Repo, terms: list[str], limit: int, engine: str | None
) -> list[tuple[str, int, str]]:
    """Pages matching every term, best first, as (source id, page, snippet)."""
    if limit < 1:
        raise SrcdbError(f"limit must be at least 1, got {limit}")
    if not repo.catalog_path.is_file():
        raise SrcdbError("no catalog; run srcdb build first")
    query = " ".join('"' + t.replace('"', '""') + '"' for t in terms if t.strip())
    if not query:
        raise SrcdbError("empty query")
    params: list[Any] = []
    join = ""
    if engine is not None:
        join = " JOIN source_engine e ON e.source_id = p.source_id AND e.engine_id = ?"
        params.append(engine)
    params += [query, limit]
    sql = (
        "SELECT p.source_id, p.page, snippet(page_fts, 0, '[', ']', ' … ', 16)"
        " FROM page_fts JOIN page p ON p.id = page_fts.rowid"
        f"{join} WHERE page_fts MATCH ? ORDER BY rank LIMIT ?"
    )
    con = sqlite3.connect(repo.catalog_path.resolve().as_uri() + "?mode=ro", uri=True)
    try:
        return [(str(r[0]), int(r[1]), str(r[2])) for r in con.execute(sql, params)]
    finally:
        con.close()
