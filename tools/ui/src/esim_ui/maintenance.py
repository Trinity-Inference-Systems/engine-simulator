"""Maintenance results for Engines 1, 2, and 3 against manufacturer intervals, from
`esim-maint`: recovery of printed oil intervals (`oem`) and fleet optimisation per item
and policy (`optimise`, cached on disk per variant, binary, and wear data)."""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
import tempfile
import threading
from pathlib import Path
from typing import Any

from esim_conformance.runner import ROOT

from . import mdtable
from .validation import binary, digest, output

DUTY = re.compile(r"Duty (?P<id>\w+): OEM schedule (?P<cost>[0-9.]+) ± (?P<sd>[0-9.]+) CU/h"
                  r" \((?P<units>\d+) units, (?P<hours>\d+) h each\)")  # fmt: skip
DEFAULT_VARIANT = "deere-4045-hf285-t3"
VARIANT_META: dict[str, dict[str, Any]] = {
    "deere-4045-hf285-t3": {
        "engine": "deere-4045",
        "label": "John Deere 4045HF285 (Tier 3)",
        "assumptions": (
            "Costs are assumptions MC1 to MC15; duties ISO 8178 C1 and D2 (DG40 to DG45)."
        ),
        "oil_note": (
            "The printed oil change interval recovered under the manufacturer's own assumptions "
            "(rated continuous duty, Plus-50 II oil, nominal engine), per fuel sulfur band and "
            "oil fill."
        ),
        "sources": [
            {
                "source": "deere-omrg37407-powertech-e-operators-manual-2018",
                "page": 91,
                "label": "operator's manual p.91",
            }
        ],
    },
    "ddc-s60-12.7-ddec4": {
        "engine": "ddc-s60",
        "label": "Detroit Diesel Series 60 12.7 L (DDEC IV)",
        "assumptions": (
            "Verified 6SE483 oil/service limits with assumptions SDG1 to SDG17 and SMC1 to SMC4."
        ),
        "oil_note": (
            "The printed oil change interval recovered under rated continuous duty (nominal "
            "engine), per fuel sulfur band and oil fill."
        ),
        "sources": [
            {
                "source": "ddc-7se270-lubricating-oil-fuel-filters-2007",
                "page": 21,
                "label": "7SE270 p.21",
            },
            {
                "source": "ddc-6se483-series-60-service-manual-2004",
                "page": 1333,
                "label": "6SE483 p.1333",
            },
        ],
    },
    "navistar-dt466-epa04": {
        "engine": "navistar-dt466",
        "label": "Navistar DT 466 EPA04 (210-225 hp)",
        "assumptions": (
            "Verified EGES-265 geometry/limits with assumptions NDG1 to NDG17 and NMC1 to NMC4."
        ),
        "oil_note": (
            "The printed oil change interval recovered under rated continuous duty (nominal "
            "engine), per fuel sulfur band and oil fill."
        ),
        "sources": [
            {
                "source": "international-cge-533-2-dt466-dt530-brochure-2002",
                "page": 2,
                "label": "DT 466E brochure p.2",
            }
        ],
    },
    "navistar-dt466-epa04-245hp": {
        "engine": "navistar-dt466",
        "label": "Navistar DT 466 EPA04 (245-300 hp)",
        "assumptions": (
            "Verified EGES-265 geometry/limits with assumptions NDG1 to NDG17 and NMC1 to NMC4."
        ),
        "oil_note": (
            "The printed oil change interval recovered under rated continuous duty (nominal "
            "engine), per fuel sulfur band and oil fill."
        ),
        "sources": [
            {
                "source": "international-cge-533-2-dt466-dt530-brochure-2002",
                "page": 2,
                "label": "DT 466E brochure p.2",
            }
        ],
    },
}
VARIANT_MODELS: dict[str, tuple[str, str]] = {
    vid: (meta["engine"], meta["assumptions"]) for vid, meta in VARIANT_META.items()
}


def _check_variant(variant: str) -> tuple[str, str]:
    if variant not in VARIANT_MODELS:
        raise KeyError(variant)
    return VARIANT_MODELS[variant]


def oem(variant: str = DEFAULT_VARIANT) -> dict[str, Any]:
    """The OEM oil interval recovered under the manufacturer's assumptions, per fuel sulfur
    band and oil fill: time to limit, recovered and printed interval, role."""
    _check_variant(variant)
    meta = VARIANT_META[variant]
    args = ("oem",) if variant == DEFAULT_VARIANT else ("oem", "--variant", variant)
    text = output("esim-maint", *args)
    t = mdtable.parse(text)[0]
    return {
        "variant": variant,
        "variants": [{"id": vid, "label": m["label"]} for vid, m in VARIANT_META.items()],
        "label": meta["label"],
        "oil_note": meta["oil_note"],
        "sources": meta["sources"],
        "command": "esim-maint " + " ".join(args),
        "heading": t.heading,
        "columns": t.columns,
        "rows": t.records(),
        "notes": t.notes,
    }


def parse_optimise(text: str, variant: str = DEFAULT_VARIANT) -> dict[str, Any]:
    """The tables of `esim-maint optimise`: one per duty with its OEM schedule cost."""
    _, assumptions = _check_variant(variant)
    duties = []
    for t in mdtable.parse(text):
        m = DUTY.search(t.heading)
        if m is None:
            continue
        duties.append(
            {
                "duty": m["id"],
                "oem_cost": float(m["cost"]),
                "oem_cost_sd": float(m["sd"]),
                "units": int(m["units"]),
                "hours": int(m["hours"]),
                "heading": t.heading,
                "columns": t.columns,
                "rows": t.records(),
                "notes": t.notes,
            }
        )
    cmd = (
        "esim-maint optimise"
        if variant == DEFAULT_VARIANT
        else f"esim-maint optimise --variant {variant}"
    )
    return {"variant": variant, "command": cmd, "duties": duties, "assumptions": assumptions}


class Optimiser:
    """One background `esim-maint optimise` per variant at a time; results are cached on
    disk under a key of the variant, binary, and wear data."""

    def __init__(self, root: Path) -> None:
        self.dir = root / "maintenance"
        self.dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._threads: dict[str, threading.Thread] = {}
        self._procs: dict[str, subprocess.Popen[str]] = {}
        self._errors: dict[str, str] = {}

    def _key(self, variant: str) -> str:
        eng, _ = _check_variant(variant)
        h = hashlib.sha256(digest(binary("esim-maint")).encode())
        h.update(variant.encode())
        model = ROOT / "data" / "engines" / eng / "model"
        for suffix in (".wear.toml", ".wear-calibration.toml"):
            h.update((model / f"{variant}{suffix}").read_bytes())
        return h.hexdigest()[:16]

    def _path(self, variant: str) -> Path:
        return self.dir / f"optimise-{variant}-{self._key(variant)}.json"

    def _status_locked(self, variant: str) -> dict[str, Any]:
        p = self._path(variant)
        if p.is_file():
            return {"state": "finished", "result": json.loads(p.read_text(encoding="utf-8"))}
        t = self._threads.get(variant)
        if t is not None and t.is_alive():
            return {"state": "running"}
        if err := self._errors.get(variant):
            return {"state": "failed", "error": err}
        return {"state": "idle"}

    def status(self, variant: str = DEFAULT_VARIANT) -> dict[str, Any]:
        """`idle`, `running`, `finished` with the result, or `failed`."""
        _check_variant(variant)
        with self._lock:
            return self._status_locked(variant)

    def start(self, variant: str = DEFAULT_VARIANT) -> dict[str, Any]:
        """Starts the optimisation for `variant` unless it runs or its result is current."""
        _check_variant(variant)
        with self._lock:
            s = self._status_locked(variant)
            if s["state"] in ("running", "finished"):
                return s
            self._errors[variant] = ""
            path = self._path(variant)

            def work() -> None:
                proc: subprocess.Popen[str] | None = None
                try:
                    cmd = [str(binary("esim-maint")), "optimise"]
                    if variant != DEFAULT_VARIANT:
                        cmd.extend(["--variant", variant])
                    proc = subprocess.Popen(
                        cmd,
                        cwd=ROOT,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        text=True,
                    )
                    with self._lock:
                        self._procs[variant] = proc
                    stdout, stderr = proc.communicate()
                    if proc.returncode != 0:
                        with self._lock:
                            self._errors[variant] = stderr.strip() or f"exit {proc.returncode}"
                        return
                    parsed = parse_optimise(stdout, variant)
                    fd, tmp_name = tempfile.mkstemp(
                        prefix=f".{path.stem}-", suffix=".tmp", dir=self.dir
                    )
                    tmp = Path(tmp_name)
                    try:
                        with os.fdopen(fd, "w", encoding="utf-8") as f:
                            f.write(json.dumps(parsed, indent=1))
                        tmp.replace(path)
                    except BaseException:
                        tmp.unlink(missing_ok=True)
                        raise
                except Exception as exc:
                    with self._lock:
                        self._errors[variant] = f"{type(exc).__name__}: {exc}"
                finally:
                    with self._lock:
                        if self._procs.get(variant) is proc:
                            self._procs.pop(variant, None)

            t = threading.Thread(target=work, daemon=True)
            self._threads[variant] = t
            t.start()
            return {"state": "running"}

    def wait(self, timeout: float, variant: str = DEFAULT_VARIANT) -> None:
        """Waits for the optimisation of `variant` (tests)."""
        with self._lock:
            t = self._threads.get(variant)
        if t is not None:
            t.join(timeout)

    def stop_all(self) -> None:
        """Terminates any running `esim-maint` subprocesses during shutdown."""
        with self._lock:
            procs = list(self._procs.values())
        for p in procs:
            if p.poll() is None:
                p.terminate()
