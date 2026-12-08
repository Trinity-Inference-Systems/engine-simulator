"""`esim-ui`: the local backend of the interface and its static front end.

    esim-ui [--host 127.0.0.1] [--port 8765] [--store DIR] [--no-build]

The backend calls the release binaries (`esim-run`, `esim-report`, `esim-dt466`,
`esim-maint`) and the harness, reads their outputs and the engine data, and serves JSON
under `/api/`. Runs, campaigns and cached results live in the store directory, by default
`target/esim-ui/`.
"""

from __future__ import annotations

import argparse
import contextlib
import functools
import math
import os
import tomllib
from collections.abc import AsyncIterator, Callable
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

import anyio
from starlette.applications import Starlette
from starlette.exceptions import HTTPException
from starlette.middleware import Middleware
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse, Response
from starlette.routing import Mount, Route
from starlette.staticfiles import StaticFiles
from starlette.types import ASGIApp, Receive, Scope, Send

from esim_conformance.runner import ROOT
from esim_harness.catalogue import CATALOGUES

from . import campaigns, maintenance, provenance, runs, validation, verification_view
from .scenario import to_toml

STATIC = Path(__file__).parent / "static"
STATUS_ORDER = {"selected": 0, "reference": 1, "candidate": 2, "rejected": 3}
ENGINE_CARDS: dict[str, dict[str, str]] = {
    "deere-4045": {
        "displacement": "4.5 L I4",
        "architecture": "Common-Rail · Fixed turbo (T3) / Wastegated + EGR + DPF (IT4)",
        "datalinks": "SAE J1939 · OBD-II (11-bit)",
        "primary_variant": "deere-4045-hf285-t3",
        "demo_preset": "deere-ect-dm1",
    },
    "ddc-s60": {
        "displacement": "12.7 L I6",
        "architecture": "EUI (DDEC IV) · Wastegated turbo + CAC",
        "datalinks": "SAE J1939 · J1708 / J1587 · OBD-II",
        "primary_variant": "ddc-s60-12.7-ddec4",
        "demo_preset": "s60-coolant-derate",
    },
    "navistar-dt466": {
        "displacement": "7.6 L I6",
        "architecture": "HEUI · VGT + Cooled EGR + Dual-module CAN 2",
        "datalinks": "SAE J1939 · J1708 / J1587 · CAN 2 · OBD-II (29-bit)",
        "primary_variant": "navistar-dt466-epa04",
        "demo_preset": "dt466-can2-loss",
    },
}


def _json(data: Any, status: int = 200) -> JSONResponse:
    return JSONResponse(data, status_code=status)


def _finite(x: Any) -> Any:
    """Replaces non-finite floats (not valid JSON) by `None`."""
    if isinstance(x, float) and not math.isfinite(x):
        return None
    if isinstance(x, list):
        return [_finite(v) for v in x]  # pyright: ignore[reportUnknownVariableType]
    if isinstance(x, dict):
        return {k: _finite(v) for k, v in x.items()}  # pyright: ignore[reportUnknownVariableType]
    return x


SyncHandler = Callable[[Request], Response]


def _guard(fn: SyncHandler) -> SyncHandler:
    """Maps lookups of things that do not exist to 404 with the reason.

    Keeping guarded handlers synchronous lets Starlette run them in AnyIO's worker thread
    pool automatically so blocking subprocess/file I/O never stalls the asyncio event loop.
    """

    @functools.wraps(fn)
    def wrapped(request: Request) -> Response:
        try:
            return fn(request)
        except (KeyError, provenance.NotFound) as e:
            raise HTTPException(404, f"not found: {e.args[0] if e.args else e}") from e

    return wrapped


def _validation_summary(variant: str) -> dict[str, Any] | None:
    r = validation.report(variant)
    return validation.summary(r) if r else None


def engines(_: Request) -> Response:
    reg = provenance.registry()["engines"]
    out = []
    # Status first, then registry order (engine 1, 2, 3 of the charter).
    for eid, e in sorted(reg.items(), key=lambda kv: STATUS_ORDER.get(kv[1]["status"], 9)):
        variants = []
        for v in e.get("variants", []):
            model = provenance.has_model(v["id"])
            variants.append(
                {
                    "id": v["id"],
                    "description": v["description"],
                    "model": model,
                    "runnable": v["id"] in CATALOGUES,
                    "classes": provenance.class_counts(v["id"]) if model else None,
                    "validation": _validation_summary(v["id"]),
                }
            )
        out.append(
            {
                "id": eid,
                "name": e["name"],
                "status": e["status"],
                "card": ENGINE_CARDS.get(eid),
                "variants": variants,
            }
        )
    return _json(out)


@_guard
def variant(request: Request) -> Response:
    vid = request.path_params["variant"]
    eid = provenance.engine_of(vid)
    e = provenance.registry()["engines"][eid]
    desc = next(v["description"] for v in e["variants"] if v["id"] == vid)
    model = provenance.has_model(vid)
    rep = validation.report(vid)
    return _json(
        _finite(
            {
                "id": vid,
                "engine": eid,
                "engine_name": e["name"],
                "engine_status": e["status"],
                "description": desc,
                "model": model,
                "runnable": vid in CATALOGUES,
                "classes": provenance.class_counts(vid) if model else None,
                "validation": validation.to_json(rep) if rep else None,
                "params": provenance.variant_summaries(vid) if model else [],
            }
        )
    )


@_guard
def provenance_by_class(request: Request) -> Response:
    cls = request.path_params["cls"]
    vid = request.query_params.get("variant") or None
    return _json(_finite(provenance.by_class(cls, vid)))


@_guard
def param(request: Request) -> Response:
    pp = request.path_params
    return _json(_finite(provenance.trace(pp["variant"], pp["group"], pp["name"])))


@_guard
def source(request: Request) -> Response:
    sid = request.path_params["source"]
    rec = provenance.record_summary(sid)
    facts = [
        {"key": f.data.get("key"), "variant": f.data.get("variant"), "page": f.data.get("page"),
         "value": f.data.get("value"), "unit": f.data.get("unit")}
        for f in provenance.corpus().facts
        if f.data.get("source") == sid
    ]  # fmt: skip
    return _json(_finite({**rec, "facts": facts}))


@_guard
def source_page(request: Request) -> Response:
    pp = request.path_params
    return _json(_finite(provenance.page(pp["source"], int(pp["page"]))))


@_guard
def source_page_image(request: Request) -> Response:
    pp = request.path_params
    return FileResponse(provenance.page_image(pp["source"], int(pp["page"])))


def scenarios(_: Request) -> Response:
    iface = runs.default_iface()
    return _json(
        {
            "scenarios": runs.scenarios(),
            "presets": list(runs.DEMO_PRESETS),
            "channels": runs.channels(),
            "iface": iface,
            "iface_up": runs.vcan_available(iface),
            "catalogues": {v: campaigns.catalogue_json(v) for v in CATALOGUES},
        }
    )


def _run_store(request: Request) -> runs.Store:
    return request.app.state.runs


async def run_start(request: Request) -> Response:
    try:
        body = await request.json()
    except (ValueError, TypeError) as e:
        return _json({"error": f"invalid JSON: {e}"}, 400)
    if not isinstance(body, dict):
        return _json({"error": "request body must be a JSON object"}, 400)
    try:
        text = to_toml(body["scenario"])
        doc = tomllib.loads(text)
        runs.validate_scenario_meta(doc)
    except (KeyError, TypeError, ValueError) as e:
        return _json({"error": f"scenario: {e}"}, 400)
    iface = None
    if body.get("realtime"):
        iface = runs.default_iface()
        if not await anyio.to_thread.run_sync(runs.vcan_available, iface):
            return _json({"error": f"interface {iface} is not up"}, 409)
    raw_name = body.get("name")
    name = "" if raw_name is None else str(raw_name)
    rid = await anyio.to_thread.run_sync(_run_store(request).start, text, name, iface)
    return _json({"id": rid}, 201)


def run_list(request: Request) -> Response:
    return _json(_finite(_run_store(request).list()))


@_guard
def run_status(request: Request) -> Response:
    store = _run_store(request)
    rid = request.path_params["run"]
    s = store.status(rid)
    s["scenario_text"] = store.scenario_text(rid)
    s["scenario"] = store.scenario_doc(rid)
    s["channels"] = runs.channels(s["variant"])
    s["files"] = store.files(rid)
    return _json(_finite(s))


@_guard
def run_stop(request: Request) -> Response:
    store = _run_store(request)
    rid = request.path_params["run"]
    stopped = store.stop(rid)
    if not stopped:
        return _json({"error": f"run {rid} is not running"}, 409)
    return _json({"id": rid, "stopped": True})


@_guard
def run_download(request: Request) -> Response:
    store = _run_store(request)
    rid = request.path_params["run"]
    filename = request.path_params["file"]
    try:
        data, media = store.download(rid, filename)
    except runs.ArtifactNotReady as e:
        return _json({"error": str(e)}, 409)
    return Response(
        content=data,
        media_type=media,
        headers={
            "Content-Disposition": f'attachment; filename="{rid}-{filename}"',
            "Cache-Control": "no-cache",
        },
    )


@_guard
def run_live(request: Request) -> Response:
    store = _run_store(request)
    rid = request.path_params["run"]
    q = request.query_params
    try:
        live_off = int(q.get("live", 0))
        bus_off = int(q.get("bus", 0))
        j1708_off = int(q.get("j1708", 0))
    except ValueError:
        return _json({"error": "live, bus and j1708 offsets must be integers"}, 400)
    if live_off < 0 or bus_off < 0 or j1708_off < 0:
        return _json({"error": "live, bus and j1708 offsets must be non-negative"}, 400)
    s = store.status(rid)
    data = store.live(rid, live_off, bus_off, s["variant"], j1708_off)
    data["state"] = s["state"]
    return _json(_finite(data))


@_guard
def run_result(request: Request) -> Response:
    store = _run_store(request)
    rid = request.path_params["run"]
    s = store.status(rid)
    if s["state"] not in ("finished", "stopped"):
        return _json({"error": f"run {rid} is {s['state']}"}, 409)
    return _json(_finite(runs.result(store.out(rid), s["variant"])))


@_guard
def catalogue(request: Request) -> Response:
    vid = request.query_params.get("variant")
    if vid is None:
        return _json(_finite(campaigns.catalogue_json()))
    if vid not in CATALOGUES:
        raise KeyError(vid)
    return _json(_finite(campaigns.catalogue_json(vid)))


def _campaign_store(request: Request) -> campaigns.Store:
    return request.app.state.campaigns


async def campaign_start(request: Request) -> Response:
    try:
        body = await request.json()
    except (ValueError, TypeError) as e:
        return _json({"error": f"invalid JSON: {e}"}, 400)
    if not isinstance(body, dict):
        return _json({"error": "request body must be a JSON object"}, 400)
    raw_vid = body.get("variant")
    vid = next(iter(CATALOGUES)) if raw_vid is None else raw_vid
    if not isinstance(vid, str) or vid not in CATALOGUES:
        return _json({"error": f"unknown variant: {vid}"}, 400)
    max_workers = max(1, os.cpu_count() or 1)
    raw_workers = body.get("workers", max_workers)
    if isinstance(raw_workers, (bool, float)):
        return _json({"error": "workers must be an integer"}, 400)
    try:
        workers = int(raw_workers)
    except (TypeError, ValueError):
        return _json({"error": "workers must be an integer"}, 400)
    if not (1 <= workers <= max_workers):
        return _json({"error": f"workers must be in 1..={max_workers}"}, 400)
    points = body.get("points", [])
    faults = body.get("faults", [])
    if (
        not isinstance(points, list)
        or not isinstance(faults, list)
        or not all(isinstance(x, str) for x in points)
        or not all(isinstance(x, str) for x in faults)
    ):
        return _json({"error": "points and faults must be lists of strings"}, 400)
    try:
        cid = await anyio.to_thread.run_sync(
            _campaign_store(request).start, list(points), list(faults), workers, vid
        )
    except KeyError as e:
        return _json({"error": f"unknown point or fault: {e.args[0]}"}, 400)
    return _json({"id": cid}, 201)


def campaign_list(request: Request) -> Response:
    return _json(_campaign_store(request).list())


@_guard
def campaign_status(request: Request) -> Response:
    return _json(_finite(_campaign_store(request).status(request.path_params["campaign"])))


@_guard
def campaign_pair(request: Request) -> Response:
    q = request.query_params
    a = q.get("a")
    b = q.get("b")
    if not a or not b:
        return _json({"error": "query parameters 'a' and 'b' are required"}, 400)
    try:
        return _json(_campaign_store(request).pair(request.path_params["campaign"], a, b))
    except campaigns.NotReady as e:
        return _json({"error": str(e)}, 409)


@_guard
def maint_oem(request: Request) -> Response:
    vid = request.query_params.get("variant", maintenance.DEFAULT_VARIANT)
    return _json(maintenance.oem(vid))


@_guard
def maint_optimise(request: Request) -> Response:
    vid = request.query_params.get("variant", maintenance.DEFAULT_VARIANT)
    opt: maintenance.Optimiser = request.app.state.optimiser
    if request.method == "POST":
        return _json(opt.start(vid), 202)
    return _json(opt.status(vid))


def verification_info(request: Request) -> Response:
    runner: verification_view.Runner = request.app.state.verification
    data = verification_view.overview()
    data["run"] = runner.status()
    return _json(_finite(data))


def verification_run(request: Request) -> Response:
    runner: verification_view.Runner = request.app.state.verification
    if request.method == "POST":
        return _json(_finite(runner.start()), 202)
    return _json(_finite(runner.status()))


_MUTATING_METHODS = frozenset({"POST", "PUT", "DELETE", "PATCH"})
_LOOPBACK_HOSTS = frozenset({"127.0.0.1", "localhost", "::1"})


def _is_loopback_origin(url: str, host_header: str) -> bool:
    parsed = urlsplit(url)
    if parsed.scheme not in {"http", "https"}:
        return False
    if parsed.hostname not in _LOOPBACK_HOSTS:
        return False
    if host_header:
        return parsed.netloc.lower() == host_header.lower()
    return True


def _host_hostname(host_header: str) -> str | None:
    if not host_header:
        return None
    return urlsplit(f"http://{host_header}").hostname


class _LocalOriginGuardMiddleware:
    """Rejects DNS-rebinding Host headers on all HTTP requests and cross-origin writes."""

    def __init__(self, app: ASGIApp) -> None:
        self.app = app

    async def __call__(self, scope: Scope, receive: Receive, send: Send) -> None:
        if scope["type"] == "http":
            headers = {
                k.decode("latin-1").lower(): v.decode("latin-1").strip()
                for k, v in scope.get("headers", ())
            }
            host = headers.get("host", "")
            host_name = _host_hostname(host)
            if host_name and host_name not in _LOOPBACK_HOSTS:
                resp = _json({"error": "non-loopback Host header rejected"}, 403)
                await resp(scope, receive, send)
                return
            if scope.get("method", "").upper() in _MUTATING_METHODS:
                sec_fetch_site = headers.get("sec-fetch-site", "").lower()
                if sec_fetch_site and sec_fetch_site not in {"same-origin", "none"}:
                    resp = _json({"error": "cross-site request rejected"}, 403)
                    await resp(scope, receive, send)
                    return
                origin = headers.get("origin")
                if origin is not None:
                    if not _is_loopback_origin(origin, host):
                        resp = _json({"error": "cross-origin request rejected"}, 403)
                        await resp(scope, receive, send)
                        return
                else:
                    referer = headers.get("referer")
                    if referer is not None and not _is_loopback_origin(referer, host):
                        resp = _json({"error": "cross-origin referer rejected"}, 403)
                        await resp(scope, receive, send)
                        return
        await self.app(scope, receive, send)


class _NoCacheStaticFiles(StaticFiles):
    """Serves static UI assets with `Cache-Control: no-cache` so browser edits reload."""

    async def get_response(self, path: str, scope: Any) -> Response:
        resp = await super().get_response(path, scope)
        resp.headers["Cache-Control"] = "no-cache"
        return resp


def index(_: Request) -> Response:
    return FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-cache"})


def create_app(store: Path) -> Starlette:
    """The application with its stores under `store`."""

    @contextlib.asynccontextmanager
    async def lifespan(app: Starlette) -> AsyncIterator[None]:
        yield
        app.state.runs.stop_all()
        app.state.campaigns.stop_all()
        app.state.optimiser.stop_all()
        app.state.verification.stop_all()

    app = Starlette(
        routes=[
            Route("/", index),
            Route("/api/engines", engines),
            Route("/api/variants/{variant}", variant),
            Route("/api/provenance/{cls}", provenance_by_class),
            Route("/api/params/{variant}/{group}/{name}", param),
            Route("/api/sources/{source}", source),
            Route("/api/sources/{source}/pages/{page:int}", source_page),
            Route("/api/sources/{source}/pages/{page:int}/image", source_page_image),
            Route("/api/scenarios", scenarios),
            Route("/api/runs", run_list, methods=["GET"]),
            Route("/api/runs", run_start, methods=["POST"]),
            Route("/api/runs/{run}", run_status),
            Route("/api/runs/{run}/stop", run_stop, methods=["POST"]),
            Route("/api/runs/{run}/download/{file}", run_download),
            Route("/api/runs/{run}/live", run_live),
            Route("/api/runs/{run}/result", run_result),
            Route("/api/catalogue", catalogue),
            Route("/api/campaigns", campaign_list, methods=["GET"]),
            Route("/api/campaigns", campaign_start, methods=["POST"]),
            Route("/api/campaigns/{campaign}", campaign_status),
            Route("/api/campaigns/{campaign}/pair", campaign_pair),
            Route("/api/maintenance/oem", maint_oem),
            Route("/api/maintenance/optimise", maint_optimise, methods=["GET", "POST"]),
            Route("/api/verification", verification_info),
            Route("/api/verification/run", verification_run, methods=["GET", "POST"]),
            Mount("/static", _NoCacheStaticFiles(directory=STATIC), name="static"),
        ],
        middleware=[Middleware(_LocalOriginGuardMiddleware)],
        lifespan=lifespan,
    )
    app.state.runs = runs.Store(store)
    app.state.campaigns = campaigns.Store(store)
    app.state.optimiser = maintenance.Optimiser(store)
    app.state.verification = verification_view.Runner()
    return app


def main(argv: list[str] | None = None) -> None:
    import uvicorn

    ap = argparse.ArgumentParser(prog="esim-ui", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)  # fmt: skip
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--store", type=Path, default=ROOT / "target" / "esim-ui")
    ap.add_argument("--no-build", action="store_true", help="use the release binaries as built")
    a = ap.parse_args(argv)
    if not a.no_build:
        validation.build()
    uvicorn.run(create_app(a.store.resolve()), host=a.host, port=a.port, log_level="warning")
