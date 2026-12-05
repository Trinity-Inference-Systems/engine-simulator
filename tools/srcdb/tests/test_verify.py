"""Quote verification against stored files, and the commands built on it."""

from __future__ import annotations

from pathlib import Path

import pytest

from helpers import fact, make_pdf, needs_poppler, write_facts, write_record
from srcdb.blobs import store
from srcdb.cli import main
from srcdb.corpus import load, validate
from srcdb.extract import load_pages
from srcdb.repo import Repo, SrcdbError
from srcdb.verify import verify

TABLE = {
    "key": "sensor.coolant_temp.resistance_table",
    "unit": None,
    "columns": ["temperature", "resistance"],
    "units": ["degC", "ohm"],
    "page": 2,
    "locator": "Table 2-4",
    "quote": "25 2000",
}


@needs_poppler
def test_verify_checks_page_quote_and_value(pdf_repo: Repo) -> None:
    write_facts(
        pdf_repo,
        [
            fact(),
            fact(key="geometry.stroke", value=124, page=2, quote="Stroke 124 mm"),
            fact(key="geometry.stroke", value=125, quote="Stroke 124 mm", condition="typo"),
            fact(**TABLE, value=[[0, 5000], [25, 2000], [100, 180]]),
            fact(**TABLE, value=[[25, 2000], [130, 90]], condition="invented row"),
            fact(
                key="air.boost_pressure",
                value=200,
                unit="psi",
                pressure_ref="gauge",
                quote="Boost pressure 200 kPa",
            ),
        ],
    )
    assert validate(pdf_repo).errors == []
    report = verify(pdf_repo)
    failed = "\n".join(report.failed)
    assert report.passed == 3
    assert len(report.failed) == 3
    assert "geometry.stroke: quote is on page 1, not page 2" in failed
    assert "value 125 not in quote" in failed
    assert "table cells not on page 2 or 3: [90, 130]" in failed
    assert any("unit psi appears in neither" in w for w in report.warnings)


@needs_poppler
def test_verify_checks_record_evidence(pdf_repo: Repo) -> None:
    report = verify(pdf_repo)
    assert (report.evidence_checked, report.evidence_failed) == (1, [])
    data = dict(load(pdf_repo)[0].records["acme-manual"].data)
    data["evidence"] = "Model 100 General ... Stroke 124 mm"
    write_record(pdf_repo, data)
    assert verify(pdf_repo).evidence_failed == []
    data["evidence"] = "Model 100 General ... Stroke 125 mm"
    write_record(pdf_repo, data)
    failed = verify(pdf_repo).evidence_failed
    assert len(failed) == 1
    assert "Stroke 125 mm" in failed[0]


@needs_poppler
def test_visual_evidence_is_listed_not_checked(pdf_repo: Repo) -> None:
    data = dict(load(pdf_repo)[0].records["acme-manual"].data)
    data["evidence"] = "text read from the page image, absent from the text layer"
    data["evidence_verification"] = "visual"
    write_record(pdf_repo, data)
    assert validate(pdf_repo).errors == []
    report = verify(pdf_repo)
    assert (report.evidence_checked, report.evidence_failed) == (0, [])
    assert report.evidence_visual == ["sources/records/acme-manual.toml"]


@needs_poppler
def test_find_render_and_add_commands(
    pdf_repo: Repo, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    root = ["--root", str(pdf_repo.root)]
    assert main([*root, "find", "acme-manual", "coolant", "temperature"]) == 0
    assert "page 2: Table 2-4 Coolant temperature sensor" in capsys.readouterr().out
    assert main([*root, "find", "acme-manual", "turbine", "speed"]) == 1
    assert main([*root, "render", "acme-manual", "1"]) == 0
    png = pdf_repo.scratch_dir / "acme-manual-p1.png"
    assert png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    capsys.readouterr()
    other = tmp_path / "other.pdf"
    other.write_bytes(make_pdf([["A one page document"]]))
    assert main([*root, "add", str(other)]) == 0
    out = capsys.readouterr().out
    assert 'blob_ext = "pdf"' in out
    assert "pages = 1" in out


def test_store_rejects_error_page_saved_as_pdf(repo: Repo, tmp_path: Path) -> None:
    src = tmp_path / "manual.pdf"
    src.write_bytes(b"<!DOCTYPE html><html><body>Access denied</body></html>")
    with pytest.raises(SrcdbError, match="HTML page"):
        store(repo, src)


def test_html_text_skips_scripts_and_styles(repo: Repo, tmp_path: Path) -> None:
    src = tmp_path / "page.html"
    src.write_text(
        "<html><head><title>T</title><style>p {color: red}</style></head><body>"
        "<p>Oil pressure 40&nbsp;psi</p><script>var hidden = 1;</script></body></html>",
        encoding="utf-8",
    )
    sha, ext = store(repo, src)
    [page] = load_pages(repo, sha, ext)["flow"]
    assert "Oil pressure 40\u00a0psi" in page
    assert "hidden" not in page
    assert "color" not in page


def test_html5_omitted_head_end_tag_and_mismatched_end_tags(repo: Repo, tmp_path: Path) -> None:
    src = tmp_path / "html5.html"
    src.write_text(
        "<!doctype html><html><head><title>T</title><body>"
        "<p>Bore 107 mm</p><svg><g>hidden</style>still-hidden</svg><p>Stroke 124 mm</p>"
        "</body></html>",
        encoding="utf-8",
    )
    sha, ext = store(repo, src)
    [page] = load_pages(repo, sha, ext)["flow"]
    assert "Bore 107 mm" in page
    assert "Stroke 124 mm" in page
    assert "hidden" not in page
    assert "still-hidden" not in page


def test_text_cache_key_includes_extension(repo: Repo, tmp_path: Path) -> None:
    raw = "<html><body><p>Bore 107 mm</p></body></html>"
    html_src = tmp_path / "doc.html"
    txt_src = tmp_path / "doc.txt"
    html_src.write_text(raw, encoding="utf-8")
    txt_src.write_text(raw, encoding="utf-8")
    sha_h, ext_h = store(repo, html_src)
    sha_t, ext_t = store(repo, txt_src)
    assert sha_h == sha_t
    [html_page] = load_pages(repo, sha_h, ext_h)["flow"]
    [txt_page] = load_pages(repo, sha_t, ext_t)["flow"]
    assert "<p>" not in html_page
    assert "<p>" in txt_page


def test_broken_toml_fails_verify_build_and_find(
    repo: Repo, capsys: pytest.CaptureFixture[str]
) -> None:
    from srcdb.catalog import build_catalog

    (repo.records_dir / "broken.toml").write_text("id = [unterminated\n", encoding="utf-8")
    report = verify(repo)
    assert any("cannot parse" in msg for msg in report.failed)
    with pytest.raises(SrcdbError, match="cannot parse"):
        build_catalog(repo)
    root = ["--root", str(repo.root)]
    assert main([*root, "find", "broken", "anything"]) == 2
    assert "cannot parse" in capsys.readouterr().err


@needs_poppler
def test_evidence_fails_on_scanned_pdf_and_short_fragments(pdf_repo: Repo, tmp_path: Path) -> None:
    from helpers import record

    # Scanned (empty text layer) PDF without evidence_verification = "visual" must fail.
    blank_pdf = tmp_path / "scan.pdf"
    blank_pdf.write_bytes(make_pdf([[]]))
    sha, ext = store(pdf_repo, blank_pdf)
    write_record(
        pdf_repo,
        record(
            id="scanned-manual",
            url="https://example.com/scan.pdf",
            blob=f"sha256:{sha}",
            blob_ext=ext,
            pages=1,
            evidence="Text visible only in scan",
        ),
    )
    rep = verify(pdf_repo)
    assert any(
        "scanned-manual.toml" in msg and 'evidence_verification = "visual"' in msg
        for msg in rep.evidence_failed
    )

    # Evidence whose fragments are all < 3 canonical chars must fail and not count as checked.
    data = dict(load(pdf_repo)[0].records["acme-manual"].data)
    data["evidence"] = "ab...cd"
    write_record(pdf_repo, data)
    rep2 = verify(pdf_repo)
    assert rep2.evidence_checked == 0
    assert any(
        "acme-manual.toml" in msg and "no verifiable text fragment" in msg
        for msg in rep2.evidence_failed
    )


def test_verify_checks_table_string_cells_across_rows(repo: Repo, tmp_path: Path) -> None:
    from helpers import record

    src = tmp_path / "codes.txt"
    src.write_text("P0110 Coolant high\nP0115 Sensor open\n", encoding="utf-8")
    sha, ext = store(repo, src)
    write_record(
        repo,
        record(
            blob=f"sha256:{sha}",
            blob_ext=ext,
            evidence="P0110 Coolant high",
        ),
    )
    table = {
        "key": "ecu.dtc_list",
        "unit": None,
        "columns": ["code", "description"],
        "units": ["text", "text"],
        "page": 1,
        "locator": "DTC list",
        "quote": "P0110 Coolant high",
    }
    write_facts(
        repo,
        [
            fact(**table, value=[["P0110", "Coolant high"], ["P0115", "Sensor open"]]),
            fact(
                **table,
                value=[["P0110", "Coolant high"], ["P9999", "Fabricated fault"]],
                condition="fabricated",
            ),
        ],
    )
    rep = verify(repo)
    assert rep.passed == 1
    assert len(rep.failed) == 1
    assert "table string cells not on page 1 or 2" in rep.failed[0]
    assert "P9999" in rep.failed[0]


def test_context_matches_hyphenated_and_casefolded_text() -> None:
    from srcdb.cli import _context
    from srcdb.verify import PageIndex

    idx = PageIndex({"flow": ["Coolant tempera-\nture sensor and Große Straße 10"]})
    assert "tempera- ture" in _context(idx, 1, "coolant temperature")
    assert "strasse" in _context(idx, 1, "grosse strasse").casefold()


@needs_poppler
def test_cli_bounds_for_render_and_search(
    pdf_repo: Repo, capsys: pytest.CaptureFixture[str]
) -> None:
    root = ["--root", str(pdf_repo.root)]
    assert main([*root, "render", "acme-manual", "0"]) == 2
    assert "page must be at least 1" in capsys.readouterr().err
    assert main([*root, "render", "acme-manual", "1", "--dpi", "0"]) == 2
    assert "dpi must be positive" in capsys.readouterr().err
    assert main([*root, "build"]) == 0
    assert main([*root, "search", "coolant", "--limit", "0"]) == 2
    assert "limit must be at least 1" in capsys.readouterr().err
    assert main([*root, "search", "coolant", "--limit", "-1"]) == 2
    assert "limit must be at least 1" in capsys.readouterr().err
