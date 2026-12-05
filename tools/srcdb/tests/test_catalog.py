"""Catalog build, full-text search, and citation checks."""

from __future__ import annotations

from helpers import needs_poppler, record, write_record
from srcdb.catalog import build_catalog, search
from srcdb.cite import check_citations
from srcdb.repo import Repo


@needs_poppler
def test_build_and_search(pdf_repo: Repo) -> None:
    stats = build_catalog(pdf_repo)
    assert (stats.sources, stats.pages) == (1, 2)
    hits = search(pdf_repo, ["coolant", "sensor"], limit=5, engine=None)
    assert [(source, page) for source, page, _ in hits] == [("acme-manual", 2)]
    assert search(pdf_repo, ["coolant"], limit=5, engine="other-engine") == []
    assert search(pdf_repo, ["coolant"], limit=5, engine="acme-100") != []


def test_cite_check(repo: Repo) -> None:
    write_record(repo, record())
    docs = repo.root / "docs"
    docs.mkdir()
    (docs / "exists.md").write_text("# Exists\n", encoding="utf-8")
    (docs / "notes.md").write_text(
        "Bore per [src:acme-manual p.3] and [src:ghost-doc].\n"
        "Inline `[src:in-code]` is not a citation.\n"
        "```\n[src:in-fence]\n```\n"
        "See [ok](exists.md), [top](#top), [web](https://example.com), [bad](missing.md#x).\n",
        encoding="utf-8",
    )
    report = check_citations(repo, [docs])
    unresolved = "\n".join(report.unresolved)
    assert report.files == 2
    assert report.citations == 2
    assert len(report.unresolved) == 2
    assert "'ghost-doc'" in unresolved
    assert "'missing.md#x'" in unresolved


def test_cite_check_fences_empty_citation_and_root_links(repo: Repo) -> None:
    write_record(repo, record())
    docs = repo.root / "docs"
    docs.mkdir()
    (docs / "exists.md").write_text("# Exists\n", encoding="utf-8")
    (docs / "edge.md").write_text(
        "````markdown\n"
        "```\n"
        "[src:nested-in-4-backtick]\n"
        "```\n"
        "[src:still-in-4-backtick]\n"
        "````\n"
        "```inline``` [src:caught-after-inline]\n"
        "Empty citation [src:].\n"
        "Root ok [ok](/docs/exists.md), root bad [bad](/etc/passwd).\n",
        encoding="utf-8",
    )
    report = check_citations(repo, [docs / "edge.md"])
    unresolved = "\n".join(report.unresolved)
    assert "'nested-in-4-backtick'" not in unresolved
    assert "'still-in-4-backtick'" not in unresolved
    assert "'caught-after-inline'" in unresolved
    assert "empty citation '[src:]'" in unresolved
    assert "'/etc/passwd'" in unresolved
    assert "'/docs/exists.md'" not in unresolved


@needs_poppler
def test_catalog_stores_derivation_column(pdf_repo: Repo) -> None:
    import sqlite3

    from helpers import fact, write_facts

    write_facts(pdf_repo, [fact(derived=True, derivation="bore from table")])
    build_catalog(pdf_repo)
    con = sqlite3.connect(pdf_repo.catalog_path)
    try:
        rows = con.execute("SELECT derived, derivation FROM fact").fetchall()
    finally:
        con.close()
    assert rows == [(1, "bore from table")]
