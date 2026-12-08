"""Fault campaigns from the interface: the isolability matrix of `esim-harness` over a chosen
subset of the catalogue's points and faults (faults and harness design, Section 6), run in
the background with progress."""

from __future__ import annotations

import hashlib
import json
import os
import re
import threading
import time
import tomllib
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from pathlib import Path
from typing import Any

from esim_conformance import runner
from esim_harness import catalogue, matrix, runs

CAMPAIGN_ID = re.compile(r"^c\d{4}$")


class NotReady(RuntimeError):
    """Raised when a campaign's matrix is requested before it has finished."""


def _write_json(path: Path, data: Any, indent: int | None = None) -> None:
    tmp = path.with_name(f"{path.name}.tmp")
    tmp.write_text(json.dumps(data, indent=indent), encoding="utf-8")
    tmp.replace(path)


def catalogue_json(variant: str = catalogue.VARIANT) -> dict[str, Any]:
    """The fault catalogue of `variant` and its matrix's operating points as plain data, with
    the `[run]` and `[ecu]` settings a steady run of the engine starts with."""
    cat = catalogue.load(catalogue.CATALOGUES[variant])
    return {
        "variant": variant,
        "variants": sorted(catalogue.CATALOGUES),
        "max_workers": max(1, os.cpu_count() or 1),
        "run": tomllib.loads("\n".join(catalogue.RUN_TABLE.get(variant, ()))),
        "ecu": tomllib.loads("\n".join(catalogue.ECU_TABLE.get(variant, ()))),
        "points": [asdict(p) for p in cat.points],
        "faults": [
            {
                "id": f.id,
                "layer": f.layer,
                "target": f.target,
                "hook": f.hook,
                "basis": f.basis,
                "range": list(f.range) if f.range else None,
                "sound": f.sound,
                "matrix": f.matrix,
                "level": f.level,
                "fields": f.fields,
            }
            for f in cat.faults
        ],
        "combinations": [{"id": c, "faults": list(ids)} for c, ids in cat.combinations],
        "columns": list(matrix.PROFILES[variant].diagnosis),
        "window_s": list(matrix.WINDOW_S),
        "onset_s": matrix.ONSET_S,
        "duration_s": matrix.DURATION_S,
        "seed": matrix.SEED,
    }


def subset(
    points: list[str], faults: list[str], variant: str = catalogue.VARIANT
) -> catalogue.Catalogue:
    """The catalogue of `variant` reduced to the given points and faults (all when a list is
    empty), with the combinations whose faults are all included."""
    cat = catalogue.load(catalogue.CATALOGUES[variant])
    ps = tuple(p for p in cat.points if not points or p.id in points)
    fs = tuple(f for f in cat.faults if not faults or f.id in faults)
    keep = {f.id for f in fs}
    unknown = (set(points) - {p.id for p in cat.points}) | (set(faults) - keep)
    if unknown:
        raise KeyError(", ".join(sorted(unknown)))
    combos = tuple((c, ids) for c, ids in cat.combinations if set(ids) <= keep)
    return catalogue.Catalogue(ps, fs, combos, variant=cat.variant)


class Store:
    """Campaigns under `<root>/campaigns/<id>/`: `request.json`, `progress.json`,
    `matrix.json`; runs are namespaced per variant under `<root>/campaigns/runs/<variant>/`
    and reused when their scenario, binary and engine data are unchanged."""

    def __init__(self, root: Path) -> None:
        self.root = root / "campaigns"
        self.runs = self.root / "runs"
        self.runs.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._threads: dict[str, threading.Thread] = {}
        self._job_locks: dict[tuple[str, str], threading.Lock] = {}
        self._stop = threading.Event()

    def _dir(self, cid: str) -> Path:
        if not CAMPAIGN_ID.match(cid) or not (self.root / cid).is_dir():
            raise KeyError(cid)
        return self.root / cid

    def _job_lock(self, variant: str, name: str) -> threading.Lock:
        with self._lock:
            return self._job_locks.setdefault((variant, name), threading.Lock())

    def start(
        self,
        points: list[str],
        faults: list[str],
        workers: int,
        variant: str = catalogue.VARIANT,
    ) -> str:
        """Starts a campaign over a subset of `variant`'s catalogue."""
        cat = subset(points, faults, variant)
        jobs = matrix.jobs(cat)
        with self._lock:
            n = 1 + max((int(p.name[1:]) for p in self.root.glob("c[0-9][0-9][0-9][0-9]")),
                        default=0)  # fmt: skip
            cid = f"c{n:04d}"
            d = self.root / cid
            d.mkdir()
            request = {
                "id": cid,
                "variant": variant,
                "points": [p.id for p in cat.points],
                "faults": [f.id for f in cat.faults],
                "runs": len(jobs),
                "workers": workers,
                "started": time.time(),
            }
            _write_json(d / "request.json", request, indent=1)
            self._progress(d, 0, len(jobs), "running")
            t = threading.Thread(target=self._work, args=(d, cat, jobs, workers), daemon=True)
            self._threads[cid] = t
            t.start()
        return cid

    @staticmethod
    def _progress(d: Path, done: int, total: int, state: str, error: str = "") -> None:
        _write_json(
            d / "progress.json",
            {"done": done, "total": total, "state": state, "error": error},
        )

    def _work(self, d: Path, cat: catalogue.Catalogue, jobs: dict[str, str], workers: int) -> None:
        try:
            binary = hashlib.sha256(runner.BINARY.read_bytes()).hexdigest()
            data_digest = runs._data_digest()
            variant_runs = self.runs / cat.variant
            variant_runs.mkdir(parents=True, exist_ok=True)
            done: dict[str, runner.Run] = {}
            lock = threading.Lock()

            def one(name: str) -> None:
                if self._stop.is_set():
                    raise RuntimeError("campaign stopped during shutdown")
                with self._job_lock(cat.variant, name):
                    if self._stop.is_set():
                        raise RuntimeError("campaign stopped during shutdown")
                    r = runs.run_one(name, jobs[name], variant_runs, binary, data_digest)
                with lock:
                    done[name] = r
                    self._progress(d, len(done), len(jobs), "running")

            order = sorted(jobs, key=lambda n: -runs.expected_cost(jobs[n]))
            with ThreadPoolExecutor(max_workers=max(1, workers)) as pool:
                futures = [pool.submit(one, n) for n in order]
                for f in futures:
                    f.result()
            m = matrix.compute(cat, done)
            _write_json(d / "matrix.json", matrix.to_json(m), indent=1)
            self._progress(d, len(jobs), len(jobs), "finished")
        except Exception as e:  # reported to the interface, which shows the failure
            self._progress(d, 0, len(jobs), "failed", f"{type(e).__name__}: {e}")

    def status(self, cid: str) -> dict[str, Any]:
        """Request, progress and, once finished, the matrix."""
        d = self._dir(cid)
        out = json.loads((d / "request.json").read_text(encoding="utf-8"))
        out["progress"] = json.loads((d / "progress.json").read_text(encoding="utf-8"))
        with self._lock:
            t = self._threads.get(cid)
        if out["progress"]["state"] == "running" and (t is None or not t.is_alive()):
            out["progress"]["state"] = "failed"
            out["progress"]["error"] = "the campaign was interrupted"
        mp = d / "matrix.json"
        if mp.is_file():
            out["matrix"] = json.loads(mp.read_text(encoding="utf-8"))
        return out

    def result(self, cid: str) -> matrix.Matrix:
        """The finished matrix of a campaign as the harness's object, rebuilt from its
        request and `matrix.json`."""
        d = self._dir(cid)
        mp = d / "matrix.json"
        if not mp.is_file():
            st = self.status(cid)["progress"]["state"]
            raise NotReady(f"campaign {cid} is {st}")
        req = json.loads((d / "request.json").read_text(encoding="utf-8"))
        data = json.loads(mp.read_text(encoding="utf-8"))
        variant = req.get("variant", catalogue.VARIANT)
        cat = subset(req["points"], req["faults"], variant)
        cols = tuple(data.get("columns", matrix.PROFILES[variant].diagnosis))
        sigs = {
            (s["point"], s["row"]): matrix.Signature(
                s["row"],
                s["point"],
                s["entries"],
                s["residual"],
                s["detection_s"],
                s["stopped"],
                columns=cols,
            )
            for s in data["signatures"]
        }
        return matrix.Matrix(list(cat.points), cat.rows(), sigs, cols)

    def pair(self, cid: str, a: str, b: str) -> dict[str, Any]:
        """Whether rows `a` and `b` can be told apart (faults design, Section 6): the
        points that isolate them and, per point, the diagnosis signals that differ."""
        m = self.result(cid)
        ids = {r.id for r in m.rows}
        for r in (a, b):
            if r not in ids:
                raise KeyError(r)
        return {
            "a": a,
            "b": b,
            "isolable_at": m.isolable(a, b),
            "points": [p.id for p in m.points],
            "separating": {p.id: m.separating(a, b, p.id) for p in m.points},
        }

    def list(self) -> list[dict[str, Any]]:
        """Every campaign, newest first, without the matrices."""
        ids = sorted(
            (p.name for p in self.root.iterdir() if CAMPAIGN_ID.match(p.name)), reverse=True
        )
        out = []
        for i in ids:
            s = self.status(i)
            s.pop("matrix", None)
            out.append(s)
        return out

    def wait(self, cid: str, timeout: float) -> None:
        """Waits for a campaign's thread (tests)."""
        with self._lock:
            t = self._threads.get(cid)
        if t is not None:
            t.join(timeout)

    def stop_all(self) -> None:
        """Signals active campaigns not to launch further jobs during shutdown."""
        self._stop.set()
