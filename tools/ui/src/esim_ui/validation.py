"""Validation status of each variant, from the report binaries' own output (validation:
Validation targets per engine): `esim-report validate` for the Deere, `esim-report ratings`
for the Series 60, `esim-dt466 validate` for the DT 466, `esim-it4 validate` for the Deere IT4."""

from __future__ import annotations

import hashlib
import re
import subprocess
from collections import Counter
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path
from typing import Any

from esim_conformance.runner import ROOT

from . import mdtable

RELEASE = ROOT / "target" / "release"
HASH = re.compile(r"sha256:[0-9a-f]{64}")
DEV_RE = re.compile(r"\(([+-]?\d+(?:\.\d+)?)\s*(%|K)\)")
PCT_RE = re.compile(r"([+-]?\d+(?:\.\d+)?)\s*%")

# The documents the published values of each engine's validation come from (validation,
# Validation targets per engine); the tables printed by the binaries carry no citation.
SOURCES: dict[str, list[tuple[str, int]]] = {
    "deere-4045-hf285-t3": [
        ("deere-4045hf285-performance-curve-86kw-2006", 2),
        ("deere-4045hf285-performance-curve-86kw-2006", 1),
    ],
    "deere-4045-it4-below-130kw": [
        ("deere-4045hfc92-performance-curve-c-2016", 1),
        ("deere-4045hfc92-performance-curve-l-2016", 4),
    ],
    "ddc-s60-12.7-ddec4": [
        ("carb-eo-a-290-82-ddc-series-60-12-7l-2000", 3),
        ("carb-eo-a-290-82-ddc-series-60-12-7l-2000", 4),
        ("army-tm-9-2320-302-34-m915a3", 40),
    ],
    "ddc-s60-12.7-ddec4-premium": [
        ("carb-eo-a-290-82-ddc-series-60-12-7l-2000", 3),
        ("carb-eo-a-290-82-ddc-series-60-12-7l-2000", 4),
    ],
    "navistar-dt466-epa04": [
        ("navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual", 601),
        ("navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual", 602),
        ("epa-hd-highway-engine-certification-archive-1996-2011", 1),
    ],
    "navistar-dt466-epa04-245hp": [
        ("navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual", 601),
        ("navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual", 611),
        ("epa-hd-highway-engine-certification-archive-1996-2011", 1),
    ],
}

# Short qualitative validation scope templates; numeric pass/total counts are computed
# dynamically from each live validation report in `_brief()` (held-out checks, and
# `{reported}` for the reported rows) so UI prose cannot drift.
VALIDATION_SCOPE: dict[str, str] = {
    "deere-4045-hf285-t3": (
        "4 full-load speeds (torque; BSFC is torque inverted at prescribed fuel) plus rated "
        "coolant heat and exhaust temp vs Deere 86 kW sheet (4 alternate speeds calibrated; "
        "post-hoc 2200 rpm friction, energy residual, and thermostat coolant temp reported "
        "separately)."
    ),
    "deere-4045-it4-below-130kw": (
        "11 cross-curve ratings (Curves A-L, 10 distinct operating points; 6 non-2400 rpm curves "
        "uninspected during I6 selection; 63-102 kW): torque, boost, airflow, exhaust temp, and "
        "coolant heat at 56 °C dyno CAC (Curve C calibrated)."
    ),
    "ddc-s60-12.7-ddec4": (
        "10 distinct CARB 2000 standard operating points at the 3 calibration speeds (1200, "
        "1800, 2100 rpm; 3 points calibrated). Low-power codes are reported separately, not held "
        "out ({reported}); premium codes have their own report."
    ),
    "ddc-s60-12.7-ddec4-premium": (
        "CARB 2000 premium codes (430-500 hp) compared against the standard parameter set for "
        "reference only (distinct injector and turbo hardware; {reported})."
    ),
    "navistar-dt466-epa04": (
        "2 held-out ratings (12NPM, 12NPR; 210-225 hp): boost (with EBP forced to the "
        "calibration-fitted line and assumed EGR N32) and torque at published fuel "
        "(12NPL, 12NPN calibrated; BSFC reported alongside torque)."
    ),
    "navistar-dt466-epa04-245hp": (
        "3 held-out ratings (12NPS, 12NPU, 12NPX; 245-300 hp): boost (with EBP forced to the "
        "calibration-fitted line and assumed EGR N32) and torque at published fuel "
        "(12NPP, 12NPT, 12NPV calibrated; BSFC reported alongside torque)."
    ),
}

# Documented source-data and boundary-condition context from docs/reports/assumption-audit.md.
AUDIT_NOTES: dict[str, str] = {
    "deere-4045-hf285-t3": (
        "Full-load torque at 4 held-out speeds (+0.81 % to +2.04 %, -1.29 % at 1000 rpm; BSFC "
        "is algebraically torque error inverted at prescribed fuel and reported alongside), heat "
        "rejection (+4.38 %), and exhaust temperature (-2.2 K), plus unthresholded exhaust volume "
        "flow (-1.89 %). Reported separately rather than counted as blind holdouts: 2200 rpm "
        "motored friction (-5.76 % at A41 / +1.72 % at motored oil temp; used in model selection), "
        "energy residual (-1.36 kW vs coarse ±12 kW band), and thermostat coolant temperature "
        "(+3.8 K). Crank-angle and mean-value cylinders agree inside every M6 band at all 8 "
        "full-load speeds (4 calibration speeds where mean-value correlations were fitted to "
        "crank-angle, plus 4 non-calibration speeds). Compressor efficiency scale comp.s_eta = "
        "1.031 replaces a proprietary Garrett map using LiU's scaled map."
    ),
    "deere-4045-it4-below-130kw": (
        "Calibrated on Curve C only; cross-curve ratings (10 distinct operating points across 11 "
        "curves) are evaluated at the published 56 °C dyno test-cell CAC outlet temperature "
        "(boost max 2.7 %, air max 3.3 %, torque max 2.6 % vs +13.3 % for a constant-efficiency "
        "Curve C baseline, exhaust temp max 34 K [Curve J -34 K], coolant heat max 9 %). "
        "Assumption I6 (EGR = 0.20, clamped above 2200 rpm) was selected against the five "
        "2400 rpm curves (A, B, F, G, H), leaving the 6 non-2400 rpm curves (D, E, I, J, K, L; "
        "5 distinct points) as the uninspected subset. Runs full-stack with live cooled EGR, "
        "exhaust throttle, plant-coupled DOC/DPF + active thermal regen, CTM114619 supervisory "
        "DTCs (J1939 + OBD-II), and crank-angle mode. The table's Filter drop column uses the "
        "plant exhaust orifice model (within 16 % on 11 of 12 curves; Curve L 4.3 kPa printed "
        "vs 7.13 kPa on Size 3 is a sheet anomaly). The standalone DPF permeability model "
        "(esim-maint dpf) matches 11 of 12 curves within 2.8 % (Curve L 6.72 kPa), with "
        "worst-case 8 in substrate ash life ~2700 h vs the 3000 h OEM minimum."
    ),
    "ddc-s60-12.7-ddec4": (
        "Standard-power CARB ratings span 10 distinct operating points, all at the 3 "
        "calibration speeds (1200, 1800, 2100 rpm; torque -1.21 % to +1.53 % vs ±3 %, comparable "
        "to a per-speed linear T=k(rpm)*q baseline at -0.68 % to +2.21 %), with eta_cal inside "
        "(0, 1] (0.948 to 0.990). Separate reported non-standard rows are NOT hidden: the "
        "low-power codes 1132-1136 (which publish 7-11 % less power at equal fuel) fail torque, "
        "and premium-hardware rows are compared in their own report (live fail counts in each "
        "summary). Sibling part-load checks track DDC 6063HV35 within "
        "3.5 % at 1800 rpm and SwRI within 8.3 % at 1407-1867 rpm; at 1179 rpm / 25 % load, the "
        "assumed friction intercept D6 = -130 kPa under-predicts the BSFC rise by 12.9 %."
    ),
    "navistar-dt466-epa04": (
        "Held-out boost checks (max +2.66 %) force exhaust back-pressure to the calibration-fitted "
        "EBP line and assume full-load EGR N32 (15 % rated / 3 % peak). Torque and BSFC at "
        "prescribed fuel are one comparison (BSFC is torque error inverted). A per-speed linear "
        "T=k(rpm)*q baseline beats the 0D model on held-out torque: on 12NPM "
        "(-3.42 %) and High-Torque 12NPR (+4.34 % rated, +3.01 % peak), the 0D model's brake "
        "efficiency rises more steeply with fuel load than Navistar's per-rating timing/EGR "
        "calibration."
    ),
    "navistar-dt466-epa04-245hp": (
        "Held-out boost checks (max -3.75 %) force exhaust back-pressure to the calibration-fitted "
        "EBP line and assume full-load EGR N32 (15 % rated / 3 % peak), and all 3 held-out "
        "peak-torque rows pass (12NPU peak at -2.63 % with inline-6 friction A44 = -57 kPa). "
        "12NPS rated (+3.85 %) tracks the EPA archive's 4.08 % same-fuel spread (12NPS 245 hp "
        "vs 12NPT 255 hp at 108.47 mg/stroke, where the linear baseline also misses at +4.09 %), "
        "while High-Torque 12NPX rated (+4.01 % vs +1.84 % linear) exceeds the linear baseline."
    ),
}

# IT4 per-column thresholds matching `crates/esim-bench/src/it4.rs::THRESHOLDS`.
IT4_THRESHOLDS: dict[str, tuple[float, str, str]] = {
    "Torque pub / model N m": (3.0, "%", "Torque (±3 %)"),
    "Boost pub / model kPa abs": (5.0, "%", "Boost (±5 %)"),
    "Air pub / model kg/h": (5.0, "%", "Intake air (±5 %)"),
    "T exh pub / model degC": (40.0, "K", "Exhaust temp (±40 K)"),
    "Heat to coolant pub / model kW": (10.0, "%", "Coolant heat (±10 %)"),
}


@dataclass(frozen=True)
class Report:
    """The validation rows of one variant as the binary printed them."""

    variant: str
    command: list[str]
    params_hash: str
    columns: list[str]
    rows: list[dict[str, str]]
    cells: list[list[str]]
    detail: list[mdtable.Table]
    note: str = ""
    cell_status: list[list[str]] = field(default_factory=list)
    held_checks: dict[str, int] = field(default_factory=dict)
    metric_breakdown: list[dict[str, Any]] = field(default_factory=list)


def build() -> None:
    """Builds the release binaries the interface calls, into `RELEASE` whatever
    `CARGO_TARGET_DIR` says, so the interface never runs a stale binary."""
    subprocess.run(
        [
            "cargo", "build", "--release", "-q", "--target-dir", str(ROOT / "target"),
            "-p", "esim-run", "--bin", "esim-run",
            "-p", "esim-bench", "--bin", "esim-report", "--bin", "esim-dt466", "--bin", "esim-it4",
            "-p", "esim-maint", "--bin", "esim-maint",
        ],
        cwd=ROOT,
        check=True,
    )  # fmt: skip


def binary(name: str) -> Path:
    """A release binary of the workspace."""
    return RELEASE / name


def digest(path: Path) -> str:
    """SHA-256 of a file."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _data_stamp() -> float:
    return max(p.stat().st_mtime for p in (ROOT / "data" / "engines").rglob("*.toml"))


@cache
def _run(cmd: tuple[str, ...], stamp: tuple[float, float]) -> str:
    del stamp
    proc = subprocess.run(
        [str(binary(cmd[0])), *cmd[1:]], cwd=ROOT, capture_output=True, text=True, check=False
    )
    if proc.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd)} failed: {proc.stderr.strip()}")
    return proc.stdout


def output(*cmd: str) -> str:
    """The standard output of a release binary, cached until the binary or the engine data
    changes."""
    return _run(tuple(cmd), (binary(cmd[0]).stat().st_mtime, _data_stamp()))


def _result_cells_status(
    columns: list[str],
    cells: list[list[str]],
    *,
    dev_thresholds: dict[int, float] | None = None,
) -> list[list[str]]:
    """Marks explicit Result/Pass columns and their associated Deviation columns per row as
    `pass` or `fail`, so failing deviation cells highlight directly in the table."""
    res_cols = [
        i for i, col in enumerate(columns) if col.strip().lower().startswith(("result", "pass"))
    ]
    dev_cols = [i for i, col in enumerate(columns) if col.strip().lower().startswith("dev")]
    out: list[list[str]] = []
    for raw in cells:
        row_st = [""] * len(columns)
        for i in res_cols:
            if i < len(raw):
                low = raw[i].strip().lower()
                if low in ("pass", "fail"):
                    row_st[i] = low
                    # Pair each Result column with an immediately preceding Deviation column
                    # (e.g. DT 466 Torque/BSFC/Boost tables).
                    if i > 0 and (i - 1) in dev_cols:
                        row_st[i - 1] = low
        # Single-result, single-deviation table (e.g. Deere T3).
        if len(res_cols) == 1 and len(dev_cols) == 1 and row_st[res_cols[0]]:
            row_st[dev_cols[0]] = row_st[res_cols[0]]
        # Multi-deviation table with one combined Result column (e.g. Series 60 Torque/BSFC).
        if dev_thresholds:
            for idx, limit in dev_thresholds.items():
                if idx < len(raw):
                    m = PCT_RE.search(raw[idx])
                    if m:
                        row_st[idx] = "pass" if abs(float(m.group(1))) <= limit + 1e-9 else "fail"
        out.append(row_st)
    return out


def _deere(variant: str) -> Report:
    cmd = ["esim-report", "validate"]
    text = output(*cmd)
    tables = mdtable.parse(text)
    t = tables[0]
    m = HASH.search(text)
    recs = t.records()
    held_pass = sum(1 for r in recs if r.get("Role") == "held out" and _result(r) == "pass")
    held_fail = sum(1 for r in recs if r.get("Role") == "held out" and _result(r) == "fail")
    return Report(
        variant,
        cmd,
        m.group(0) if m else "",
        t.columns,
        recs,
        t.rows,
        tables[1:],
        cell_status=_result_cells_status(t.columns, t.rows),
        held_checks={"pass": held_pass, "fail": held_fail, "total": held_pass + held_fail},
    )


def _deere_it4(variant: str) -> Report:
    cmd = ["esim-it4", "validate"]
    text = output(*cmd)
    tables = mdtable.parse(text)
    t = tables[0]
    m = HASH.search(text)
    note = " ".join(t.notes)
    recs = t.records()

    # Evaluate each of the 5 checked physical metrics per row so individual failing cells
    # can be highlighted and counted accurately instead of collapsing 55 checks into 11 rows.
    cell_status: list[list[str]] = []
    metric_pass: Counter[str] = Counter()
    metric_total: Counter[str] = Counter()
    held_pass = 0
    held_fail = 0
    for rec, raw in zip(recs, t.rows, strict=True):
        is_held = rec.get("Role") == "held out"
        row_st = [""] * len(t.columns)
        for i, col in enumerate(t.columns):
            if col in IT4_THRESHOLDS and i < len(raw):
                limit, unit, label = IT4_THRESHOLDS[col]
                match = DEV_RE.search(raw[i])
                if match and match.group(2) == unit:
                    ok = abs(float(match.group(1))) <= limit + 1e-9
                    row_st[i] = "pass" if ok else "fail"
                    if is_held:
                        metric_total[label] += 1
                        if ok:
                            metric_pass[label] += 1
                            held_pass += 1
                        else:
                            held_fail += 1
            elif col.strip().lower() == "pass" and i < len(raw):
                low = raw[i].strip().lower()
                if low in ("pass", "fail"):
                    row_st[i] = low
        cell_status.append(row_st)

    breakdown = [
        {"name": label, "pass": metric_pass[label], "total": metric_total[label]}
        for _, _, label in IT4_THRESHOLDS.values()
        if metric_total[label]
    ]
    return Report(
        variant,
        cmd,
        m.group(0) if m else "",
        t.columns,
        recs,
        t.rows,
        tables[1:],
        note,
        cell_status=cell_status,
        held_checks={"pass": held_pass, "fail": held_fail, "total": held_pass + held_fail},
        metric_breakdown=breakdown,
    )


def _s60(variant: str) -> Report:
    base = "ddc-s60-12.7-ddec4"
    cmd = ["esim-report", "ratings", base]
    text = output(*cmd)
    tables = mdtable.parse(text)
    t = tables[0]
    m = HASH.search(text)
    premium = variant.endswith("-premium")
    paired = [
        (rec, raw)
        for rec, raw in zip(t.records(), t.rows, strict=True)
        if (rec.get("Group") == "premium") == premium
    ]
    rows = [rec for rec, _ in paired]
    cells = [raw for _, raw in paired]
    note = (
        "Premium rating codes are reported against the standard-power parameter set; they "
        "are not acceptance targets (validation, Series 60 roles)."
        if premium
        else ""
    )
    held_pass = sum(1 for r in rows if r.get("Role") == "held out" and _result(r) == "pass")
    held_fail = sum(1 for r in rows if r.get("Role") == "held out" and _result(r) == "fail")
    dev_cols = [i for i, col in enumerate(t.columns) if col.strip().lower().startswith("dev")]
    dev_thresholds = {dev_cols[0]: 3.0, dev_cols[1]: 4.0} if len(dev_cols) == 2 else None
    return Report(
        variant,
        cmd,
        m.group(0) if m else "",
        t.columns,
        rows,
        cells,
        tables[1:],
        note,
        cell_status=_result_cells_status(t.columns, cells, dev_thresholds=dev_thresholds),
        held_checks={"pass": held_pass, "fail": held_fail, "total": held_pass + held_fail},
    )


def _dt466(variant: str) -> Report:
    cmd = ["esim-dt466", "validate"]
    text = output(*cmd)
    tables = mdtable.parse(text)
    mine = [t for t in tables if t.heading.split(" ")[0] == variant]
    if not mine:
        raise LookupError(f"esim-dt466 validate printed no table for {variant}")
    m = HASH.search(mine[0].heading)
    rows = mine[0].records()
    cells = mine[0].rows
    # The binary prints a point's checks in two tables (torque and BSFC at the published
    # fuel; boost). The second table's results join the point's row under their own keys,
    # so the verdict covers every check of a point; give the detail tables descriptive
    # headings rather than repeating the section's raw variant/hash line.
    detail: list[mdtable.Table] = []
    metric_pass: Counter[str] = Counter()
    metric_total: Counter[str] = Counter()
    # Count only independent held-out comparisons (Torque at published fuel and Boost).
    # BSFC at prescribed fuel is algebraically torque error inverted and stays visible in
    # the table without double-counting into `held_checks`.
    for row in rows:
        if row.get("Role") != "held out":
            continue
        val = row.get("Result (±3 %)", "").strip().lower()
        if val in ("pass", "fail"):
            metric_total["Torque (±3 %)"] += 1
            if val == "pass":
                metric_pass["Torque (±3 %)"] += 1
    for j, t in enumerate(mine[1:], start=2):
        if {"Rating", "Point"} <= set(t.columns):
            by_point = {(rec["Rating"], rec["Point"]): rec for rec in t.records()}
            for row in rows:
                other = by_point.get((row.get("Rating", ""), row.get("Point", "")), {})
                for k, v in other.items():
                    if k.startswith("Result"):
                        row[f"{k}, table {j}"] = v
                        if row.get("Role") == "held out" and v.strip().lower() in ("pass", "fail"):
                            metric_total["Boost (±5 %)"] += 1
                            if v.strip().lower() == "pass":
                                metric_pass["Boost (±5 %)"] += 1
        if any("Boost" in c for c in t.columns):
            heading = "Boost, exhaust back pressure, and injection control pressure"
        else:
            heading = "Operating detail at the validation points"
        detail.append(mdtable.Table(heading, t.columns, t.rows, t.notes))
    breakdown = [
        {"name": label, "pass": metric_pass[label], "total": metric_total[label]}
        for label in ("Boost (±5 %)", "Torque (±3 %)")
        if metric_total[label]
    ]
    held_pass = sum(metric_pass.values())
    held_total = sum(metric_total.values())
    held_fail = held_total - held_pass
    return Report(
        variant,
        cmd,
        m.group(0) if m else "",
        mine[0].columns,
        rows,
        cells,
        detail,
        cell_status=_result_cells_status(mine[0].columns, cells),
        held_checks={"pass": held_pass, "fail": held_fail, "total": held_total},
        metric_breakdown=breakdown,
    )


RUNNERS = {
    "deere-4045-hf285-t3": _deere,
    "deere-4045-it4-below-130kw": _deere_it4,
    "ddc-s60-12.7-ddec4": _s60,
    "ddc-s60-12.7-ddec4-premium": _s60,
    "navistar-dt466-epa04": _dt466,
    "navistar-dt466-epa04-245hp": _dt466,
}


def report(variant: str) -> Report | None:
    """The validation report of `variant`, `None` for a variant without one."""
    run = RUNNERS.get(variant)
    return run(variant) if run else None


def _result(row: dict[str, str]) -> str:
    """A row's result over all its result columns (a report may print one per check):
    `fail` when any fails, `pass` when one passes and none fails, else the printed cell
    (for example `—` for a comparison without a threshold)."""
    cells = [v.strip() for k, v in row.items() if k.startswith("Result") or k == "Pass"]
    low = [c.lower() for c in cells]
    if "fail" in low:
        return "fail"
    if "pass" in low:
        return "pass"
    return cells[0] if cells else ""


def _reported_misses(r: Report) -> str:
    """Live fail counts of the report's `reported` rows by `Group`, e.g. `low: 8/8 rows fail`."""
    tally: dict[str, list[int]] = {}
    for row in r.rows:
        result = _result(row)
        if row.get("Role") != "reported" or result not in ("pass", "fail"):
            continue
        counts = tally.setdefault(row.get("Group", "reported"), [0, 0])
        counts[0] += result == "fail"
        counts[1] += 1
    return "; ".join(f"{g}: {fail}/{total} rows fail" for g, (fail, total) in tally.items())


def _brief(r: Report, checks: dict[str, int]) -> str:
    scope = VALIDATION_SCOPE.get(r.variant, "")
    if "{reported}" in scope:
        scope = scope.replace("{reported}", _reported_misses(r))
    if checks["total"] > 0:
        prefix = f"{checks['pass']}/{checks['total']} held-out checks pass"
        if r.metric_breakdown:
            parts = ", ".join(f"{m['name']}: {m['pass']}/{m['total']}" for m in r.metric_breakdown)
            prefix = f"{prefix} ({parts})"
        return f"{prefix}. {scope}" if scope else prefix
    return scope


def summary(r: Report) -> dict[str, Any]:
    """Counts by role and result, individual held-out metric checks, and the verdict:
    `validated` when every held-out check passes, `partial` when a strict majority of
    individual held-out checks pass with documented boundary/source-spread misses, `failing`
    when half or more fail, `calibrated` or `reported` when there are no held-out checks."""
    counts = Counter((row.get("Role", ""), _result(row)) for row in r.rows)
    by_role: dict[str, dict[str, int]] = {}
    for (role, result), n in counts.items():
        by_role.setdefault(role, {})[result] = n
    held = by_role.get("held out", {})
    checks = r.held_checks or {
        "pass": held.get("pass", 0),
        "fail": held.get("fail", 0),
        "total": held.get("pass", 0) + held.get("fail", 0),
    }
    if checks["total"] > 0:
        if checks["fail"] == 0:
            status = "validated"
        elif checks["pass"] > checks["fail"]:
            status = "partial"
        else:
            status = "failing"
    elif by_role.get("calibration"):
        status = "calibrated"
    else:
        status = "reported"
    return {
        "status": status,
        "by_role": by_role,
        "checks": checks,
        "metric_breakdown": r.metric_breakdown,
        "brief": _brief(r, checks),
        "audit_note": AUDIT_NOTES.get(r.variant, ""),
        "params_hash": r.params_hash,
    }


def to_json(r: Report) -> dict[str, Any]:
    """The report as plain data, with its sources, cell-level status, and audit context."""
    return {
        "variant": r.variant,
        "command": " ".join(r.command),
        "params_hash": r.params_hash,
        "columns": r.columns,
        "rows": r.rows,
        "cells": r.cells,
        "cell_status": r.cell_status,
        "note": r.note,
        "audit_note": AUDIT_NOTES.get(r.variant, ""),
        "summary": summary(r),
        "sources": [{"source": s, "page": p} for s, p in SOURCES.get(r.variant, [])],
        "detail": [
            {
                "heading": t.heading,
                "columns": t.columns,
                "rows": t.rows,
                "cell_status": _result_cells_status(t.columns, t.rows),
                "notes": t.notes,
            }
            for t in r.detail
        ],
    }
