"""Documentation and corpus sync checks against live compiled validation results and sources.

Every expected number is computed live from `esim_py.validate_variant(...)`, the source
corpus, and `it4-assumptions.toml` (no hard-coded expected count literals), so docs and
compiled outputs stay aligned if the model improves or changes.
"""

from __future__ import annotations

import re
import tomllib
from pathlib import Path
from typing import Any

import esim_py  # type: ignore[import-not-found]
from srcdb.corpus import load
from srcdb.repo import Repo

ROOT = Path(__file__).resolve().parent.parent

# A pass/total count as the docs print it, optionally in Markdown bold, never the tail of a
# longer number.
_N = r"(?<![\d/])\**(\d+/\d+)\**"

# Each count's phrases: every match in a document must carry the live count, so a stale
# copy in the same phrasing fails too, and `15/10` can never satisfy `5/10`.
_ANCHORS: dict[str, tuple[str, ...]] = {
    "deere": (rf"{_N}\s+clean\s+held-out\s+checks",),
    "it4_curves": (rf"{_N}\s+(?:cross-curve\s+ratings|curves\s+\()",),
    "it4_rows": (
        rf"{_N}\s+(?:checks\s+at\s+56|checks\s+across\s+10|checks\)\s+pass"
        r"|rows\s+across\s+11\s+curves)",
    ),
    "s60": (rf"{_N}\s+(?:rows[),]|held-out\s+standard-power)",),
    "s60_reported_fail": (rf"{_N}\s+(?:reported(?:\s+non-standard)?\s+torque\s+rows|fail\s+±3)",),
    "dt_boost": (rf"{_N}\s+(?:boost\s+\(EBP|held-out\s+boost)",),
    "dt_torque": (
        rf"0D\s+(?:model|sim)\s+passes\s+{_N}",
        rf"(?<!baseline passes ){_N}\s+(?:torque\s+\(±3|held-out\s+torque)",
    ),
}


def _read(rel: str) -> str:
    return (ROOT / rel).read_text(encoding="utf-8")


def test_it4_i6_matches_docs() -> None:
    """Assumption `I6` in `it4-assumptions.toml` matches docs with zero stale `0.22` copy."""
    data: dict[str, Any] = tomllib.loads(
        _read("data/engines/deere-4045/model/it4-assumptions.toml")
    )
    i6 = next(a for a in data["assumption"] if a["id"] == "I6")
    rated_egr = float(i6["value"][0])
    expected = f"I6 = {rated_egr:.2f}"

    for rel in ("README.md", "docs/reports/assumption-audit.md", "docs/validation.md"):
        text = _read(rel)
        assert expected in text, f"{rel} missing {expected!r}"
        assert "I6 = 0.22" not in text, f"{rel} still mentions stale 'I6 = 0.22'"


def test_live_validation_counts_match_docs() -> None:
    """Live `esim_py.validate_variant` held-out and reported counts match docs directly."""
    deere = esim_py.validate_variant("deere-4045-hf285-t3")
    deere_held = [r for r in deere["rows"] if r["role"] == "held_out" and r["thresholded"]]
    assert deere_held, "Deere T3 must have thresholded held-out rows"
    deere_str = f"{sum(1 for r in deere_held if r['passed'])}/{len(deere_held)}"

    it4 = esim_py.validate_variant("deere-4045-it4-below-130kw")
    it4_held = [r for r in it4["rows"] if r["role"] == "held_out" and r["thresholded"]]
    assert it4_held, "Deere IT4 must have thresholded held-out rows"
    it4_rows_str = f"{sum(1 for r in it4_held if r['passed'])}/{len(it4_held)}"
    it4_curves = len({r["label"].split()[1] for r in it4_held})
    it4_curves_pass = sum(
        1
        for c in {r["label"].split()[1] for r in it4_held}
        if all(r["passed"] for r in it4_held if r["label"].split()[1] == c)
    )
    it4_curves_str = f"{it4_curves_pass}/{it4_curves}"

    s60 = esim_py.validate_variant("ddc-s60-12.7-ddec4")
    s60_tq = [
        r
        for r in s60["rows"]
        if r["role"] == "held_out" and r["thresholded"] and r["label"].endswith("torque")
    ]
    assert s60_tq, "Series 60 must have held-out torque rows"
    s60_str = f"{sum(1 for r in s60_tq if r['passed'])}/{len(s60_tq)}"
    s60_rep_tq = [
        r
        for r in s60["rows"]
        if r["role"] == "reported" and r["thresholded"] and r["label"].endswith("torque")
    ]
    s60_rep_fail_str = f"{sum(1 for r in s60_rep_tq if not r['passed'])}/{len(s60_rep_tq)}"

    dt_rows: list[dict[str, Any]] = []
    for vid in ("navistar-dt466-epa04", "navistar-dt466-epa04-245hp"):
        dt_rows.extend(esim_py.validate_variant(vid)["rows"])
    dt_boost = [r for r in dt_rows if r["role"] == "held_out" and r["label"].endswith("boost")]
    dt_tq = [
        r
        for r in dt_rows
        if r["role"] == "held_out" and r["label"].endswith("torque at published fuel")
    ]
    assert dt_boost and dt_tq, "DT 466 must have held-out boost and torque rows"
    dt_boost_str = f"{sum(1 for r in dt_boost if r['passed'])}/{len(dt_boost)}"
    dt_tq_str = f"{sum(1 for r in dt_tq if r['passed'])}/{len(dt_tq)}"

    live = {
        "deere": deere_str,
        "it4_curves": it4_curves_str,
        "it4_rows": it4_rows_str,
        "s60": s60_str,
        "s60_reported_fail": s60_rep_fail_str,
        "dt_boost": dt_boost_str,
        "dt_torque": dt_tq_str,
    }
    for rel in ("README.md", "docs/validation.md", "docs/reports/assumption-audit.md"):
        text = _read(rel)
        for name, patterns in _ANCHORS.items():
            found = [m for p in patterns for m in re.findall(p, text)]
            assert found, f"{rel}: no {name} count in its anchored phrasing"
            stale = [f for f in found if f != live[name]]
            assert not stale, f"{rel}: {name} {stale} differs from live {live[name]!r}"


def test_cited_source_count_matches_docs() -> None:
    """README states the live count of source records actually cited by facts."""
    corpus, _ = load(Repo(ROOT))
    cited = len({str(f.data.get("source")) for f in corpus.facts if f.data.get("source")})
    total = len(corpus.records)
    readme = _read("README.md")
    assert str(cited) in readme, f"README.md missing live cited source count {cited}"
    assert str(total) in readme, f"README.md missing live catalogued source count {total}"


def test_no_stale_counts_or_removed_tooling_in_docs_and_ui() -> None:
    """Rejects stale padded counts and removed Lean/DST branding across docs and UI."""
    forbidden = (
        "9/9",
        "9 of 9",
        "13/13",
        "I6 = 0.22",
        "Google Anneal",
        "Lean 4 MIR",
        "Antithesis",
    )
    targets = (
        "README.md",
        "docs/validation.md",
        "docs/reports/assumption-audit.md",
        "docs/reports/audit-deere-4045.md",
        "tools/ui/src/esim_ui/validation.py",
        "tools/ui/src/esim_ui/verification_view.py",
        "tools/ui/src/esim_ui/static/app.js",
    )
    for rel in targets:
        text = _read(rel)
        for bad in forbidden:
            assert bad not in text, f"{rel} still contains stale string {bad!r}"
