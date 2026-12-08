"""The parts of the interface's backend a user relies on without seeing them: the live stream
is the logs' own values and changes no output, scenarios survive the form's round trip, and
a running run can be followed to its end."""

from __future__ import annotations

import json
import time
import tomllib
from pathlib import Path
from typing import Any

import pyarrow.parquet as pq

from esim_conformance import runner
from esim_ui import provenance, runs
from esim_ui.scenario import to_toml

SHORT = """
description = "live stream check"
variant = "deere-4045-hf285-t3"

[run]
seed = 3
duration_s = 6.0

[start]
speed_rpm = 1500.0
fuel_fraction = 0.5

[schedule]
governor = "all_speed"
lever = [[0.0, 0.4375]]
dyno = "torque"
dyno_setpoint = [[0.0, 200.0], [3.0, 200.0], [3.001, 300.0]]

[[fault]]
id = "map_gain"
layer = "sensor"
target = "map"
hook = "gain"
value = 0.8
t_on_s = 2.0
t_off_s = 4.0
"""


def test_live_stream_is_the_logs_and_changes_no_output(built: None, tmp_path: Path) -> None:
    scenario = tmp_path / "s.toml"
    scenario.write_text(SHORT)
    plain = runner.run(scenario, tmp_path / "plain")
    live = runner.run(scenario, tmp_path / "live", "--live")
    assert live.summary()["sha256"] == plain.summary()["sha256"]
    lines = (tmp_path / "live" / "live.jsonl").read_text().splitlines()
    header = json.loads(lines[0])
    truth = pq.read_table(tmp_path / "live" / "truth.parquet").to_pydict()
    measured = pq.read_table(tmp_path / "live" / "measured.parquet").to_pydict()
    row_of = {int(t): i for i, t in enumerate(truth["tick"])}
    mrow_of = {int(t): i for i, t in enumerate(measured["tick"])}
    seen = {"truth": 0, "measured": 0, "event": 0}
    for line in lines[1:]:
        rec = json.loads(line)
        seen[rec["k"]] += 1
        if rec["k"] == "event":
            continue
        names = header[rec["k"]]
        log, rows = (truth, row_of) if rec["k"] == "truth" else (measured, mrow_of)
        i = rows[int(rec["v"][0])]
        for name, v in zip(names, rec["v"], strict=True):
            want = log[name][i]
            assert (v is None and want != want) or v == want, (name, rec["v"][0])
    # One truth and one measured row every 100 ms of simulated time.
    every = header["every_ticks"]
    assert every == 100
    assert seen["truth"] == seen["measured"] == sum(1 for k in truth["tick"] if k % every == 0)
    assert seen["event"] == len(pq.read_table(tmp_path / "live" / "events.parquet"))


def test_scenario_files_survive_the_form(built: None) -> None:
    for path in sorted((runner.ROOT / "data" / "scenarios").rglob("*.toml")):
        doc = tomllib.loads(path.read_text())
        assert tomllib.loads(to_toml(doc)) == doc, path.name


def test_a_running_run_can_be_followed_to_its_end(built: None, tmp_path: Path) -> None:
    store = runs.Store(tmp_path)
    rid = store.start(SHORT, "follow")
    offsets = {"live": 0, "bus": 0}
    t: list[float] = []
    events: list[str] = []
    frames = 0
    states = []
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        state = store.status(rid)["state"]
        d = runs.live(store.out(rid), offsets["live"], offsets["bus"])
        offsets = d["offsets"]
        t += d["truth"]["t"]
        events += [e["kind"] for e in d["events"]]
        frames += sum(d["frame_counts"].values())
        states.append(state)
        if state != "running":
            break
        time.sleep(0.02)
    assert states[-1] == "finished"
    out = store.out(rid)
    logged = pq.read_table(out / "truth.parquet", columns=["tick", "t_s"]).to_pydict()
    assert t == [ts for k, ts in zip(logged["tick"], logged["t_s"], strict=True) if k % 100 == 0]
    assert "running" in states
    assert events.count("fault_on") == 1 and events.count("fault_off") == 1
    assert frames == sum(1 for _ in (out / "bus.log").open())


def test_a_series_60_run_charts_its_own_channels(built: None, tmp_path: Path) -> None:
    """A Series 60 scenario file from the list runs from the interface: its result carries
    the DDEC IV channels (boost, coolant), the coolant code it sets and the J1939 groups of
    its printed table, without DM1."""
    files = {s["name"]: s for s in runs.scenarios()}
    s60 = files["m7-coolant-protection"]
    assert s60["variant"] == "ddc-s60-12.7-ddec4"
    text = to_toml(s60["scenario"]).replace("duration_s = 40.0", "duration_s = 6.0")
    store = runs.Store(tmp_path)
    rid = store.start(text, "s60")
    store.wait(rid, 120)
    st = store.status(rid)
    assert st["state"] == "finished", st
    assert {c["id"] for c in runs.channels(st["variant"])} >= {"speed", "tbs", "cts"}
    r = runs.result(store.out(rid), st["variant"])
    assert r["measured"]["tbs"] and r["truth"]["cts"]
    assert any(e["kind"] == "dtc_active" and e["source"] == "p110.0" for e in r["events"])
    assert "EEC1" in r["frame_counts"] and "DM1" not in r["frame_counts"]
    assert r["j1708_counts"] and r["j1708_frames"]
    assert len(runs.segments_of(st["variant"])) == 6


def _run_coro(coro: Any) -> Any:
    """Runs an ASGI coroutine even if Playwright's sync fixture holds a loop on this thread."""
    import asyncio
    from concurrent.futures import ThreadPoolExecutor

    try:
        asyncio.get_running_loop()
    except RuntimeError:
        return asyncio.run(coro)
    with ThreadPoolExecutor(max_workers=1) as pool:
        return pool.submit(asyncio.run, coro).result()


def _asgi_request(app: Any, method: str, target: str, body: bytes = b"") -> tuple[int, bytes]:
    """Invokes an ASGI HTTP app directly without requiring httpx/TestClient."""
    path, _, qs = target.partition("?")
    sent = False
    status = 500
    chunks: list[bytes] = []

    async def receive() -> dict[str, Any]:
        nonlocal sent
        if not sent:
            sent = True
            return {"type": "http.request", "body": body, "more_body": False}
        return {"type": "http.disconnect"}

    async def send(msg: dict[str, Any]) -> None:
        nonlocal status
        if msg["type"] == "http.response.start":
            status = int(msg["status"])
        elif msg["type"] == "http.response.body":
            chunks.append(bytes(msg.get("body", b"")))

    scope = {
        "type": "http",
        "asgi": {"version": "3.0"},
        "http_version": "1.1",
        "method": method,
        "scheme": "http",
        "path": path,
        "raw_path": path.encode(),
        "query_string": qs.encode(),
        "headers": [(b"content-type", b"application/json")],
    }
    _run_coro(app(scope, receive, send))
    return status, b"".join(chunks)


def test_ui_catalogue_supports_all_full_stack_engines(tmp_path: Path) -> None:
    """`/api/catalogue` returns engine-specific catalogues for all four full-stack engines."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    for vid in (
        "deere-4045-hf285-t3",
        "deere-4045-it4-below-130kw",
        "ddc-s60-12.7-ddec4",
        "navistar-dt466-epa04",
    ):
        status, raw = _asgi_request(app, "GET", f"/api/catalogue?variant={vid}")
        assert status == 200
        body = json.loads(raw)
        assert body["variant"] == vid
        assert body["points"] and body["faults"]
    status, _ = _asgi_request(app, "GET", "/api/catalogue?variant=unknown")
    assert status == 404


def test_ui_maintenance_supports_all_three_engines(tmp_path: Path) -> None:
    """`/api/maintenance/oem` returns OEM recovery tables for Engines 1, 2, and 3."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    for vid in ("deere-4045-hf285-t3", "ddc-s60-12.7-ddec4", "navistar-dt466-epa04"):
        status, raw = _asgi_request(app, "GET", f"/api/maintenance/oem?variant={vid}")
        assert status == 200
        body = json.loads(raw)
        assert body["variant"] == vid
        assert body["rows"]
    status, _ = _asgi_request(app, "GET", "/api/maintenance/oem?variant=unknown")
    assert status == 404


def test_unverified_oil_cap_is_traced_as_assumption() -> None:
    """`ecm.oil_p_cap_pa` traces to assumption N44 rather than an unverified fact."""
    t = provenance.trace("navistar-dt466-epa04", "ecm", "oil_p_cap_pa")
    assert t["facts"] == []
    assert any(a["id"] == "N44" for a in t["assumptions"])


def test_it4_trace_merges_both_assumption_files() -> None:
    """The Interim Tier 4 set names two assumptions files; `act_egr.tau_s` cites I8 from
    the second, `it4-assumptions.toml`."""
    t = provenance.trace("deere-4045-it4-below-130kw", "act_egr", "tau_s")
    a = next(a for a in t["assumptions"] if a["id"] == "I8")
    assert a["assumption"] is not None
    assert a["assumption"]["name"] == "actuator_tau_s"


def test_server_rejects_malformed_requests_with_400(tmp_path: Path) -> None:
    """Malformed JSON, negative poll offsets and out-of-range worker counts return HTTP 400."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    assert _asgi_request(app, "POST", "/api/runs", b"{bad")[0] == 400
    assert _asgi_request(app, "POST", "/api/campaigns", b"not-json")[0] == 400
    assert (
        _asgi_request(
            app,
            "POST",
            "/api/campaigns",
            json.dumps({"workers": 0, "points": [], "faults": []}).encode(),
        )[0]
        == 400
    )
    assert (
        _asgi_request(
            app,
            "POST",
            "/api/campaigns",
            json.dumps({"workers": 99999, "points": [], "faults": []}).encode(),
        )[0]
        == 400
    )
    # Seed a minimal run directory so /live parses offsets without spawning a binary.
    d = tmp_path / "runs" / "r0001"
    d.mkdir(parents=True, exist_ok=True)
    (d / "meta.json").write_text(json.dumps({"id": "r0001", "variant": "deere-4045-hf285-t3"}))
    assert _asgi_request(app, "GET", "/api/runs/r0001/live?live=-1&bus=0")[0] == 400
    assert _asgi_request(app, "GET", "/api/runs/r0001/live?live=abc&bus=0")[0] == 400


def test_finished_run_result_includes_recent_j1939_frames(built: None, tmp_path: Path) -> None:
    """Reopening a finished run returns decoded J1939 traffic frames as well as counts."""
    store = runs.Store(tmp_path)
    rid = store.start(SHORT, "frames")
    store.wait(rid, 120)
    r = runs.result(store.out(rid), "deere-4045-hf285-t3")
    assert r["frames"] and all("acronym" in f and "t" in f for f in r["frames"])


def test_validation_preserves_duplicate_deviation_columns_and_includes_it4(built: None) -> None:
    """Series 60 and DT 466 validation preserve distinct torque vs BSFC deviations in
    `cells`, and Interim Tier 4 reports its validation table."""
    from esim_ui import validation

    s60 = validation.report("ddc-s60-12.7-ddec4")
    assert s60 is not None
    r1132 = next(c for c in s60.cells if c[0] == "1132" and c[2] == "peak power")
    dev_idx = [i for i, col in enumerate(s60.columns) if col == "Dev."]
    assert len(dev_idx) == 2 and r1132[dev_idx[0]] != r1132[dev_idx[1]]
    assert r1132[dev_idx[0]].startswith("+") and r1132[dev_idx[1]].startswith("-")

    dt = validation.report("navistar-dt466-epa04-245hp")
    assert dt is not None
    r12npp = next(c for c in dt.cells if c[0] == "12NPP" and c[1] == "rated")
    dev_idx = [i for i, col in enumerate(dt.columns) if col == "Deviation"]
    assert len(dev_idx) == 2 and r12npp[dev_idx[0]] != r12npp[dev_idx[1]]

    it4 = validation.report("deere-4045-it4-below-130kw")
    assert it4 is not None and len(it4.cells) == 12
    assert it4.params_hash.startswith("sha256:")
    it4_summary = validation.summary(it4)
    assert it4_summary["status"] == "validated"
    assert it4_summary["checks"]["total"] == 55
    assert it4_summary["checks"]["pass"] == 55
    assert it4_summary["checks"]["fail"] == 0
    assert "Curves A-L" in it4_summary["brief"]
    assert len(it4.cell_status) == 12
    assert all("fail" not in row for row in it4.cell_status)
    expected_totals = {
        "deere-4045-hf285-t3": 6,
        "deere-4045-it4-below-130kw": 55,
        "ddc-s60-12.7-ddec4": 25,
        "navistar-dt466-epa04": 8,
        "navistar-dt466-epa04-245hp": 12,
    }
    for vid in validation.RUNNERS:
        rep = validation.report(vid)
        assert rep is not None
        summ = validation.summary(rep)
        assert summ["brief"], vid
        if vid in expected_totals:
            assert summ["checks"]["total"] == expected_totals[vid], (vid, summ["checks"])


def test_verification_endpoint_reports_all_layers(tmp_path: Path) -> None:
    """`/api/verification` reports all 6 verification layers, corpus facts, and the TLA+ spec."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    status, raw = _asgi_request(app, "GET", "/api/verification")
    assert status == 200
    body = json.loads(raw)
    assert len(body["layers"]) == 6
    assert all("AGENTS.md" not in layer["artifacts"] for layer in body["layers"])
    assert body["corpus"]["facts"] > 1000
    assert body["rust"]["unsafe_code"] == "forbid"
    assert "MODULE EcuFaultMachine" in body["tla_spec"]


def test_provenance_by_class_returns_summary_and_assumptions(tmp_path: Path) -> None:
    """`/api/provenance/<cls>` returns class summary metadata, variant counts, parameter
    basis strings, and tracked assumption logs."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    status, raw = _asgi_request(app, "GET", "/api/provenance/assumed")
    assert status == 200
    body = json.loads(raw)
    assert body["class"] == "assumed"
    assert body["meta"]["label"] == "Assumed" and body["meta"]["summary"]
    assert body["total"] > 100 and body["assumptions"]
    assert any(it["how"] and it["why"] for it in body["items"])

    status, raw = _asgi_request(app, "GET", "/api/provenance/fact?variant=deere-4045-hf285-t3")
    assert status == 200
    fbody = json.loads(raw)
    assert fbody["variant"] == "deere-4045-hf285-t3"
    assert all(it["variant"] == "deere-4045-hf285-t3" for it in fbody["items"])
    assert any(it["verification"] for it in fbody["items"])

    assert _asgi_request(app, "GET", "/api/provenance/not-a-class")[0] == 404


def test_run_downloads_csv_and_rejects_unlisted_files(built: None, tmp_path: Path) -> None:
    """`/api/runs/{id}/download/{file}` serves allowlisted artifacts, converts Parquet to
    CSV on demand, and returns 404 for arbitrary filenames."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    rid = app.state.runs.start(SHORT, "dl")
    app.state.runs.wait(rid, 120)

    status, raw = _asgi_request(app, "GET", f"/api/runs/{rid}/download/truth.csv")
    assert status == 200
    header = raw.decode().splitlines()[0]
    assert "t_s" in header and "crank.omega_rad_per_s" in header

    status, raw = _asgi_request(app, "GET", f"/api/runs/{rid}/download/scenario.toml")
    assert status == 200 and b"deere-4045-hf285-t3" in raw

    status, _ = _asgi_request(app, "GET", f"/api/runs/{rid}/download/..%2Fmeta.json")
    assert status == 404
    status, _ = _asgi_request(app, "GET", f"/api/runs/{rid}/download/stderr.log")
    assert status == 404
    # Stopping an already finished run returns 409.
    assert _asgi_request(app, "POST", f"/api/runs/{rid}/stop")[0] == 409


def test_reference_table_fact_resolves_in_provenance_trace() -> None:
    """Deere `sensor.fuel_table_t_k` cites a reference TOML table and resolves cleanly."""
    t = provenance.trace("deere-4045-hf285-t3", "sensor", "fuel_table_t_k")
    assert len(t["facts"]) == 1
    assert t["facts"][0]["fact"] is not None
    assert t["facts"][0]["fact"]["verification"] == "reference table"


def test_campaign_pair_works_for_non_deere_variants(tmp_path: Path) -> None:
    """Pair comparison reconstructs Signatures with the engine's own columns (not Deere's)."""
    from esim_harness import matrix as hmatrix
    from esim_ui import campaigns

    store = campaigns.Store(tmp_path)
    for vid, point_id, faults in (
        ("navistar-dt466-epa04", "rated", ["air_filter_restriction", "charge_air_leak"]),
        ("ddc-s60-12.7-ddec4", "rated", ["air_filter_restriction", "charge_air_leak"]),
    ):
        cols = list(hmatrix.PROFILES[vid].diagnosis)
        cid = f"c000{1 if vid.startswith('navistar') else 2}"
        d = store.root / cid
        d.mkdir(parents=True)
        (d / "request.json").write_text(
            json.dumps({"id": cid, "variant": vid, "points": [point_id], "faults": faults})
        )
        (d / "progress.json").write_text(
            json.dumps({"done": 3, "total": 3, "state": "finished", "error": ""})
        )
        sigs = [
            {
                "point": point_id,
                "row": faults[0],
                "entries": {cols[0]: "+"},
                "residual": [],
                "detection_s": {},
                "stopped": False,
            },
            {
                "point": point_id,
                "row": faults[1],
                "entries": {cols[0]: "-"},
                "residual": [],
                "detection_s": {},
                "stopped": False,
            },
        ]
        (d / "matrix.json").write_text(
            json.dumps({"columns": cols, "points": [point_id], "rows": faults, "signatures": sigs})
        )
        pair = store.pair(cid, faults[0], faults[1])
        assert pair["isolable_at"] == [point_id]
        assert pair["separating"][point_id] == [cols[0]]


def test_static_assets_send_no_cache_header(tmp_path: Path) -> None:
    """Index HTML and static JS/CSS send `Cache-Control: no-cache` so updates reload."""
    from collections.abc import MutableMapping

    from esim_ui.server import create_app

    app = create_app(tmp_path)

    def fetch(target: str) -> tuple[int, dict[str, str]]:
        headers: dict[str, str] = {}
        status = 500
        sent = False

        async def receive() -> dict[str, Any]:
            nonlocal sent
            if not sent:
                sent = True
                return {"type": "http.request", "body": b"", "more_body": False}
            return {"type": "http.disconnect"}

        async def send(msg: MutableMapping[str, Any]) -> None:
            nonlocal status
            if msg["type"] == "http.response.start":
                status = int(msg["status"])
                for k, v in msg.get("headers", []):
                    headers[k.decode().lower()] = v.decode()

        scope = {
            "type": "http",
            "asgi": {"version": "3.0"},
            "http_version": "1.1",
            "method": "GET",
            "scheme": "http",
            "path": target,
            "raw_path": target.encode(),
            "query_string": b"",
            "headers": [],
        }
        _run_coro(app(scope, receive, send))
        return status, headers

    for target in ("/", "/static/app.js", "/static/style.css"):
        status, headers = fetch(target)
        assert status == 200, target
        assert headers.get("cache-control") == "no-cache", (target, headers)


def test_campaigns_namespace_by_variant_precompute_digest_and_lock_per_job(
    tmp_path: Path, monkeypatch: Any
) -> None:
    """Concurrent campaigns namespace run caches per variant, compute `_data_digest()` once
    per campaign, and serialize identical `(variant, job)` executions."""
    import threading

    from esim_harness import matrix as hmatrix
    from esim_harness import runs as hruns
    from esim_ui import campaigns

    digest_calls = 0
    seen_dirs: list[tuple[str, Path, str]] = []
    active: set[tuple[Path, str]] = set()
    overlaps: list[tuple[Path, str]] = []
    guard = threading.Lock()
    barrier = threading.Barrier(2, timeout=5.0)

    def fake_digest() -> str:
        nonlocal digest_calls
        with guard:
            digest_calls += 1
        return "fixed-data-digest"

    def fake_run_one(
        name: str, text: str, out: Path, binary: str = "", data_digest: str = ""
    ) -> runner.Run:
        del text, binary
        key = (out, name)
        with guard:
            if key in active:
                overlaps.append(key)
            active.add(key)
            seen_dirs.append((name, out, data_digest))
        time.sleep(0.03)
        run_dir = out / name
        run_dir.mkdir(parents=True, exist_ok=True)
        with guard:
            active.discard(key)
        return runner.Run(run_dir)

    def fake_compute(cat: Any, done: dict[str, runner.Run]) -> hmatrix.Matrix:
        del done
        cols = hmatrix.PROFILES[cat.variant].diagnosis
        sigs = {
            (p.id, r.id): hmatrix.Signature(r.id, p.id, {}, [], {}, False, columns=cols)
            for p in cat.points
            for r in cat.rows()
        }
        return hmatrix.Matrix(list(cat.points), cat.rows(), sigs, cols)

    monkeypatch.setattr(hruns, "_data_digest", fake_digest)
    monkeypatch.setattr(hruns, "run_one", fake_run_one)
    monkeypatch.setattr(hmatrix, "compute", fake_compute)

    store = campaigns.Store(tmp_path)
    # Two different variants with overlapping job names (`rated--nominal`, etc.) must not collide.
    c1 = store.start(["rated"], ["air_filter_restriction"], 2, "deere-4045-hf285-t3")
    c2 = store.start(["rated"], ["air_filter_restriction"], 2, "ddc-s60-12.7-ddec4")
    store.wait(c1, 10)
    store.wait(c2, 10)
    assert store.status(c1)["progress"]["state"] == "finished"
    assert store.status(c2)["progress"]["state"] == "finished"
    assert digest_calls == 2
    assert {out.name for _, out, _ in seen_dirs} == {
        "deere-4045-hf285-t3",
        "ddc-s60-12.7-ddec4",
    }
    assert all(dd == "fixed-data-digest" for _, _, dd in seen_dirs)

    # Concurrent campaigns on the same variant/job serialize through the per-(variant, job) lock.
    cids: list[str] = []

    def launch() -> None:
        barrier.wait()
        cid = store.start(["rated"], ["air_filter_restriction"], 2, "deere-4045-hf285-t3")
        with guard:
            cids.append(cid)

    threads = [threading.Thread(target=launch), threading.Thread(target=launch)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(10)
    for cid in cids:
        store.wait(cid, 10)
        assert store.status(cid)["progress"]["state"] == "finished"
    assert overlaps == []


def test_malformed_run_rejected_before_mkdir_and_orphan_dir_safe(
    tmp_path: Path, monkeypatch: Any
) -> None:
    """Malformed `[run]` metadata returns HTTP 400 before creating a run directory, `name: null`
    does not become `'None'`, and an orphan run directory without `meta.json` does not brick
    `GET /api/runs`."""
    import subprocess

    from esim_ui.server import create_app

    app = create_app(tmp_path)
    bad_payloads: list[dict[str, Any]] = [
        {"scenario": {"run": {"duration_s": "bad"}}},
        {"scenario": {"run": 123}},
        {"scenario": {"run": {"duration_s": True}}},
        {"scenario": {"run": {"seed": "not-an-int"}}},
        {"scenario": {"description": 42, "run": {"duration_s": 5.0}}},
    ]
    for payload in bad_payloads:
        status, _ = _asgi_request(app, "POST", "/api/runs", json.dumps(payload).encode())
        assert status == 400, payload
    assert list((tmp_path / "runs").iterdir()) == []

    # `name: null` must serialize as "" rather than literal "None".
    class _DoneProc:
        def poll(self) -> int:
            return 0

    monkeypatch.setattr(subprocess, "Popen", lambda *_a, **_kw: _DoneProc())
    good_doc = tomllib.loads(SHORT)
    status, raw = _asgi_request(
        app, "POST", "/api/runs", json.dumps({"scenario": good_doc, "name": None}).encode()
    )
    assert status == 201
    rid = json.loads(raw)["id"]
    assert app.state.runs.status(rid)["name"] == ""

    # An orphan directory without meta.json must not brick GET /api/runs or /api/runs/{id}.
    orphan = tmp_path / "runs" / "r0099"
    orphan.mkdir(parents=True)
    status, raw = _asgi_request(app, "GET", "/api/runs")
    assert status == 200
    items = json.loads(raw)
    assert any(it["id"] == "r0099" and it["state"] == "failed" for it in items)
    status, raw = _asgi_request(app, "GET", "/api/runs/r0099")
    assert status == 200 and json.loads(raw)["state"] == "failed"


def test_live_run_download_returns_409_for_parquet_and_csv(tmp_path: Path) -> None:
    """Active runs hide unfinalized Parquet/CSV files and return HTTP 409 on download."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    d = tmp_path / "runs" / "r0001"
    (d / "out").mkdir(parents=True)
    (d / "scenario.toml").write_text(SHORT)
    (d / "meta.json").write_text(
        json.dumps({"id": "r0001", "name": "live", "variant": "deere-4045-hf285-t3"})
    )
    (d / "out" / "truth.parquet").write_bytes(b"PAR1partial")

    class _FakeProc:
        def __init__(self, code: int | None) -> None:
            self._code = code

        def poll(self) -> int | None:
            return self._code

    proc = _FakeProc(None)
    app.state.runs._procs["r0001"] = proc  # type: ignore[assignment]
    names = {f["name"] for f in app.state.runs.files("r0001")}
    assert "scenario.toml" in names
    assert "truth.parquet" not in names and "truth.csv" not in names
    assert _asgi_request(app, "GET", "/api/runs/r0001/download/truth.csv")[0] == 409
    assert _asgi_request(app, "GET", "/api/runs/r0001/download/truth.parquet")[0] == 409
    assert _asgi_request(app, "GET", "/api/runs/r0001/download/scenario.toml")[0] == 200

    # Even once exited, corrupt/unfinalized Parquet bytes yield 409 instead of 500 on .csv.
    proc._code = 0
    assert _asgi_request(app, "GET", "/api/runs/r0001/download/truth.csv")[0] == 409


def test_demo_presets_j1587_units_and_pid192_reassembly_across_boundaries(
    tmp_path: Path,
) -> None:
    """Demo presets match their scenario timings, J1587 units map `percent` and `k_pa`, and
    multi-section PID 192 reassembles across tail and live-poll boundaries."""
    from esim_busclient import j1587

    by_id = {p["id"]: p for p in runs.DEMO_PRESETS}
    assert "40 s" in by_id["deere-ect-dm1"]["summary"]
    assert "2 s" not in by_id["deere-ect-dm1"]["summary"]
    assert by_id["s60-coolant-derate"]["overrides"].get("duration_s") is None

    dt_specs = runs.j1587_specs("navistar-dt466-epa04")
    thr_msg = j1587.frame(128, bytes([91, 125]))
    icp_msg = j1587.frame(128, bytes([164, 0x0A, 0x00]))
    dec_thr = runs.decode_j1708(0.1, thr_msg, dt_specs)
    dec_icp = runs.decode_j1708(0.2, icp_msg, dt_specs)
    assert dec_thr["values"][0]["unit"] == "%"
    assert dec_icp["values"][0]["unit"] == "kPa"

    # Build a 2-section PID 192 transport of a PID 194 payload (2 DTCs with counts = 6 bytes).
    dtc_payload = bytes([110, 0xA0, 1, 100, 0xA1, 2])
    sec0 = j1587.frame(128, bytes([192, 6, 194, 0x01, len(dtc_payload), *dtc_payload[:3]]))
    sec1 = j1587.frame(128, bytes([192, 5, 194, 0x11, *dtc_payload[3:]]))
    filler = j1587.frame(128, bytes([91, 50]))

    # Live poll boundary: section 0 in poll 1, section 1 in poll 2.
    out = tmp_path / "jout"
    out.mkdir()
    jlog = out / "j1708.log"
    jlog.write_text(f"(0.100000) j1708 {sec0.hex().upper()}\n")
    d1 = runs.live(out, 0, 0, "navistar-dt466-epa04", 0)
    assert d1["j1708_frames"][0]["values"][0]["value"] == "section 1/2"
    with jlog.open("a") as f:
        f.write(f"(0.200000) j1708 {sec1.hex().upper()}\n")
    d2 = runs.live(out, 0, 0, "navistar-dt466-epa04", d1["offsets"]["j1708"])
    assert d2["j1708_frames"][0]["values"][0]["name"] == "DTCs (PID 192)"
    assert "p110.0(actx1)" in d2["j1708_frames"][0]["values"][0]["value"]
    assert "p100.1(actx2)" in d2["j1708_frames"][0]["values"][0]["value"]

    # Tail boundary: section 0 before tail_size window, section 1 inside tail window.
    lines = [
        f"(0.100000) j1708 {sec0.hex().upper()}",
        *[f"({0.2 + i * 0.01:.6f}) j1708 {filler.hex().upper()}" for i in range(10)],
        f"(0.500000) j1708 {sec1.hex().upper()}",
    ]
    _, tail = runs._decode_j1708_lines(lines, dt_specs, j1587.Pid192Reassembler(), tail_size=5)
    assert tail[-1]["values"][0]["name"] == "DTCs (PID 192)"
    assert "p110.0(actx1)" in tail[-1]["values"][0]["value"]

    # Header-indexed timestamp in live(): `t_s` at index 2 instead of hardcoded index 1.
    (out / "live.jsonl").write_text(
        json.dumps({"k": "header", "truth": ["tick", "extra", "t_s"], "measured": ["tick", "t_s"]})
        + "\n"
        + json.dumps({"k": "truth", "v": [10, 999.0, 1.25]})
        + "\n"
    )
    dl = runs.live(out, 0, 0, "deere-4045-hf285-t3", 0)
    assert dl["truth"]["t"] == [1.25]


def test_campaign_api_rejects_bad_types_and_pre_finish_pair_returns_409(tmp_path: Path) -> None:
    """`/api/campaigns` rejects non-string list elements and bool workers with 400; `/pair`
    returns 400 on missing params and 409 before `matrix.json` exists."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    for bad in (
        {"points": [{}], "faults": []},
        {"points": [], "faults": [123]},
        {"workers": True, "points": [], "faults": []},
        {"workers": 1.5, "points": [], "faults": []},
    ):
        assert _asgi_request(app, "POST", "/api/campaigns", json.dumps(bad).encode())[0] == 400

    # Seed a running campaign without matrix.json.
    d = tmp_path / "campaigns" / "c0001"
    d.mkdir(parents=True)
    (d / "request.json").write_text(
        json.dumps({"id": "c0001", "variant": "deere-4045-hf285-t3", "points": [], "faults": []})
    )
    (d / "progress.json").write_text(
        json.dumps({"done": 0, "total": 2, "state": "running", "error": ""})
    )
    assert _asgi_request(app, "GET", "/api/campaigns/c0001/pair")[0] == 400
    assert _asgi_request(app, "GET", "/api/campaigns/c0001/pair?a=map_gain")[0] == 400
    assert _asgi_request(app, "GET", "/api/campaigns/c0001/pair?a=map_gain&b=ect_open")[0] == 409

    status, raw = _asgi_request(app, "GET", "/api/catalogue")
    assert status == 200 and json.loads(raw)["max_workers"] >= 1


def test_scenario_to_toml_supports_nested_tables_control_chars_and_rejects_array_tables() -> None:
    """`to_toml` emits `[schedule.vehicle]` / `[schedule.genset]`, escapes control characters,
    and raises `ValueError` instead of dropping nested dicts in table arrays."""
    import pytest

    doc: dict[str, Any] = {
        "description": "tab\there\r\nctrl\x00\x08\x0c\x1f\x7f",
        "variant": "deere-4045-hf285-t3",
        "run": {"seed": 1, "duration_s": 5.0},
        "schedule": {
            "governor": "pedal",
            "lever": [[0.0, 0.5]],
            "dyno": "vehicle",
            "dyno_setpoint": [[0.0, 0.02]],
            "vehicle": {
                "m_kg": 8000.0,
                "c_rr": 0.008,
                "cd_a_m2": 5.5,
                "r_wheel_m": 0.5,
                "i_gear": 1.0,
                "i_axle": 3.5,
                "eta_drive": 0.92,
            },
        },
        "fault": [{"id": "f1", "layer": "sensor", "target": "ect", "hook": "bias", "value": 5.0}],
    }
    text = to_toml(doc)
    assert "[schedule.vehicle]" in text
    assert tomllib.loads(text) == doc

    with pytest.raises(ValueError, match="nested table in array"):
        to_toml({"fault": [{"id": "f1", "nested": {"x": 1}}]})


def test_mdtable_spaced_separators_and_ragged_rows() -> None:
    """`mdtable.parse` handles spaced/aligned separators, empty edge cells, and normalizes
    ragged rows to the header width."""
    from esim_ui import mdtable

    text = (
        "## Sample\n\n"
        "| Col A | Col B | Col C |\n"
        "| --- | :---: | ---: |\n"
        "| 1 | 2 | 3 |\n"
        "| short |\n"
        "| x | y | z | extra |\n"
        "| edge ||\n"
    )
    tables = mdtable.parse(text)
    assert len(tables) == 1
    t = tables[0]
    assert t.columns == ["Col A", "Col B", "Col C"]
    assert t.rows == [
        ["1", "2", "3"],
        ["short", "", ""],
        ["x", "y", "z"],
        ["edge", "", ""],
    ]


def test_maintenance_optimiser_locking_error_capture_and_245hp(
    tmp_path: Path, monkeypatch: Any
) -> None:
    """`navistar-dt466-epa04-245hp` is supported, concurrent `Optimiser.start` calls do not
    double-spawn, and worker exceptions transition state to `failed` instead of `idle`."""
    import subprocess
    import threading

    from esim_ui import maintenance
    from esim_ui.server import create_app

    assert "navistar-dt466-epa04-245hp" in maintenance.VARIANT_META
    app = create_app(tmp_path)
    status, raw = _asgi_request(
        app, "GET", "/api/maintenance/oem?variant=navistar-dt466-epa04-245hp"
    )
    assert status == 200 and json.loads(raw)["rows"]

    opt = maintenance.Optimiser(tmp_path)
    spawns = 0
    lock = threading.Lock()
    release = threading.Event()

    class _SlowFailProc:
        returncode = 0

        def communicate(self) -> tuple[str, str]:
            release.wait(5.0)
            raise OSError("boom during communicate")

        def poll(self) -> int | None:
            return None if not release.is_set() else 1

        def terminate(self) -> None:
            release.set()

    def fake_popen(*_args: Any, **_kwargs: Any) -> _SlowFailProc:
        nonlocal spawns
        with lock:
            spawns += 1
        return _SlowFailProc()

    monkeypatch.setattr(subprocess, "Popen", fake_popen)
    s1 = opt.start("deere-4045-hf285-t3")
    s2 = opt.start("deere-4045-hf285-t3")
    assert s1["state"] == "running" and s2["state"] == "running"
    release.set()
    opt.wait(5.0, "deere-4045-hf285-t3")
    assert spawns == 1
    final = opt.status("deere-4045-hf285-t3")
    assert final["state"] == "failed" and "boom during communicate" in final["error"]


def test_provenance_scoped_counts_and_page_bounds(tmp_path: Path) -> None:
    """Scoped `/api/provenance/<cls>?variant=...` returns variant-scoped counts, and both
    `page()` and `page_image()` reject out-of-range page numbers with 404."""
    from esim_ui.server import create_app

    app = create_app(tmp_path)
    vid = "deere-4045-hf285-t3"
    status, raw = _asgi_request(app, "GET", f"/api/provenance/assumed?variant={vid}")
    assert status == 200
    body = json.loads(raw)
    assert body["variant_counts"] == provenance.class_counts(vid)
    assert sum(body["variant_counts"].values()) < sum(body["all_counts"].values())

    # Page 0 and out-of-range pages must 404 for both stored and unstored records.
    corpus = provenance.corpus()
    stored_pdf = next(
        sid
        for sid, rec in corpus.records.items()
        if rec.stored is not None
        and rec.stored[1] == "pdf"
        and isinstance(rec.data.get("pages"), int)
    )
    assert _asgi_request(app, "GET", f"/api/sources/{stored_pdf}/pages/0")[0] == 404
    assert _asgi_request(app, "GET", f"/api/sources/{stored_pdf}/pages/999999")[0] == 404
    assert _asgi_request(app, "GET", f"/api/sources/{stored_pdf}/pages/0/image")[0] == 404
    assert _asgi_request(app, "GET", f"/api/sources/{stored_pdf}/pages/999999/image")[0] == 404

    unstored = next((sid for sid, rec in corpus.records.items() if rec.stored is None), None)
    if unstored is not None:
        assert _asgi_request(app, "GET", f"/api/sources/{unstored}/pages/0")[0] == 404


def test_validation_highlights_failing_deviations_and_it4_note(built: None) -> None:
    """DT 466 and Series 60 highlight failing Deviation cells accurately, and IT4 `AUDIT_NOTES`
    distinguishes the plant exhaust orifice column from the standalone DPF permeability model."""
    from esim_ui import validation

    dt = validation.report("navistar-dt466-epa04")
    assert dt is not None
    dev_cols = [i for i, c in enumerate(dt.columns) if c == "Deviation"]
    # 12NPM rated fails Torque (-3.42 % vs ±3 %) and passes BSFC (+3.54 % vs ±4 %).
    idx_npm = next(i for i, row in enumerate(dt.cells) if row[0] == "12NPM" and row[1] == "rated")
    assert dt.cell_status[idx_npm][dev_cols[0]] == "fail"
    assert dt.cell_status[idx_npm][dev_cols[1]] == "pass"

    s60p = validation.report("ddc-s60-12.7-ddec4-premium")
    assert s60p is not None
    s60_devs = [i for i, c in enumerate(s60p.columns) if c == "Dev."]
    # 1152 peak power fails Torque (+3.28 % vs ±3 %) while BSFC (-3.17 % vs ±4 %) passes.
    idx_1152 = next(
        i for i, row in enumerate(s60p.cells) if row[0] == "1152" and row[2] == "peak power"
    )
    assert s60p.cell_status[idx_1152][s60_devs[0]] == "fail"
    assert s60p.cell_status[idx_1152][s60_devs[1]] == "pass"

    it4_note = validation.AUDIT_NOTES["deere-4045-it4-below-130kw"]
    assert "esim-maint dpf" in it4_note and "7.13 kPa" in it4_note


def test_verification_truthful_counts_and_stage_error_isolation(monkeypatch: Any) -> None:
    """Verification overview reports accurate workspace counts without fabricated run results,
    and `Runner` isolates stage `OSError` / `TimeoutExpired` without aborting remaining stages."""
    import subprocess

    from esim_ui import verification_view

    ov = verification_view.overview()
    assert ov["rust"]["crate_count"] <= ov["rust"]["total_crate_count"]
    assert ov["mutants"] > 0
    assert ov["fuzz_replay_tests"] >= 2
    assert len(ov["layers"]) == 6
    l4_metrics = " ".join(ov["layers"][3]["metrics"])
    assert "single DTC" in l4_metrics
    assert "standalone Python Z3" in l4_metrics

    r = verification_view.Runner()
    monkeypatch.setattr(
        r,
        "_commands",
        lambda: [
            ("Stage 1 missing binary", ["nonexistent-tool-xyz"], "deny"),
            ("Stage 2 passes", ["ok-tool"], "deny"),
            ("Stage 3 times out", ["slow-tool"], "deny"),
        ],
    )

    class _OkProc:
        returncode = 0

        def communicate(self, timeout: float | None = None) -> tuple[str, str]:
            del timeout
            return "ok", ""

        def poll(self) -> int | None:
            return 0

    class _TimeoutProc:
        returncode = -9

        def __init__(self) -> None:
            self.killed = False

        def communicate(self, timeout: float | None = None) -> tuple[str, str]:
            if timeout is not None:
                raise subprocess.TimeoutExpired(["slow-tool"], timeout)
            return "", ""

        def kill(self) -> None:
            self.killed = True

        def poll(self) -> int | None:
            return -9 if self.killed else None

    def fake_popen(cmd: list[str], **_kwargs: Any) -> Any:
        if cmd[0] == "nonexistent-tool-xyz":
            raise FileNotFoundError("not installed")
        if cmd[0] == "slow-tool":
            return _TimeoutProc()
        return _OkProc()

    monkeypatch.setattr(subprocess, "Popen", fake_popen)
    r._run()
    st = r.status()
    assert st["state"] == "failed"
    assert len(st["stages"]) == 3
    assert st["stages"][0]["ok"] is False and "FileNotFoundError" in st["stages"][0]["tail"]
    assert st["stages"][1]["ok"] is True and st["stages"][1]["passed"] == 1
    assert st["stages"][2]["ok"] is False and "timed out" in st["stages"][2]["tail"]


def test_engine_cards_s60_architecture_and_datalinks() -> None:
    """Series 60 overview card accurately reports its wastegated turbocharger and OBD-II link."""
    from esim_ui.server import ENGINE_CARDS

    s60 = ENGINE_CARDS["ddc-s60"]
    assert "wastegated" in s60["architecture"].lower()
    assert "OBD-II" in s60["datalinks"]


def test_mutating_endpoints_reject_cross_origin_and_dns_rebinding(base_url: str) -> None:
    """State-changing POST routes reject cross-origin, cross-site, and non-loopback requests."""
    import urllib.error
    import urllib.request

    def _status(method: str, path: str, headers: dict[str, str], body: bytes | None = None) -> int:
        req = urllib.request.Request(f"{base_url}{path}", data=body, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                return int(resp.status)
        except urllib.error.HTTPError as e:
            return int(e.code)

    # Cross-origin Origin header
    assert _status("POST", "/api/verification/run", {"Origin": "https://evil.example"}, b"") == 403

    # Opaque null origin (sandboxed iframe / file://)
    assert (
        _status("POST", "/api/runs", {"Origin": "null", "Content-Type": "application/json"}, b"{}")
        == 403
    )

    # Cross-site Sec-Fetch-Site header
    assert (
        _status(
            "POST",
            "/api/campaigns",
            {"Sec-Fetch-Site": "cross-site", "Content-Type": "application/json"},
            b"{}",
        )
        == 403
    )

    # Cross-origin Referer when Origin is absent
    assert (
        _status(
            "POST",
            "/api/maintenance/optimise",
            {"Referer": "https://evil.example/attack.html"},
            b"",
        )
        == 403
    )

    # Non-loopback Host header (DNS rebinding)
    assert (
        _status(
            "POST",
            "/api/runs",
            {
                "Host": "evil.example:8765",
                "Origin": base_url,
                "Content-Type": "application/json",
            },
            b"{}",
        )
        == 403
    )

    # Matching localhost Host + Origin passes the guard (reaches route validation -> 400).
    assert (
        _status(
            "POST",
            "/api/runs",
            {
                "Origin": base_url,
                "Sec-Fetch-Site": "same-origin",
                "Content-Type": "application/json",
            },
            b"{}",
        )
        != 403
    )

    # DNS rebinding via non-loopback Host header is rejected on GET as well as POST,
    # and no `"testserver"` exemption exists in production middleware.
    assert _status("GET", "/api/runs", {"Host": "evil.example:8765"}) == 403
    assert _status("GET", "/api/runs", {"Host": "testserver"}) == 403

    # Read-only GET requests with a loopback Host header remain unaffected.
    assert _status("GET", "/api/runs", {"Origin": "https://evil.example"}) == 200


def test_blocking_routes_do_not_stall_event_loop(tmp_path: Path, monkeypatch: Any) -> None:
    """Blocking subprocess/file routes run in Starlette's thread pool so concurrent polling
    requests complete without waiting on slow handlers."""
    import asyncio
    import threading

    from esim_ui import validation
    from esim_ui.server import create_app

    started = threading.Event()
    release = threading.Event()

    def slow_report(vid: str) -> Any:
        del vid
        started.set()
        release.wait(timeout=5.0)
        return None

    monkeypatch.setattr(validation, "report", slow_report)
    app = create_app(tmp_path)

    async def invoke(path: str) -> int:
        status = 500
        sent = False

        async def receive() -> dict[str, Any]:
            nonlocal sent
            if not sent:
                sent = True
                return {"type": "http.request", "body": b"", "more_body": False}
            return {"type": "http.disconnect"}

        async def send(msg: Any) -> None:
            nonlocal status
            if msg["type"] == "http.response.start":
                status = int(msg["status"])

        scope = {
            "type": "http",
            "asgi": {"version": "3.0"},
            "http_version": "1.1",
            "method": "GET",
            "scheme": "http",
            "path": path,
            "raw_path": path.encode(),
            "query_string": b"",
            "headers": [(b"host", b"127.0.0.1:8765")],
        }
        await app(scope, receive, send)
        return status

    async def run() -> tuple[int, int]:
        slow_task = asyncio.create_task(invoke("/api/engines"))
        # Wait briefly on the event loop until the worker thread enters slow_report.
        for _ in range(50):
            if started.is_set():
                break
            await asyncio.sleep(0.01)
        assert started.is_set(), "blocking handler never started"
        # Concurrent poll must finish promptly even while slow_report is still blocked.
        poll_status = await asyncio.wait_for(invoke("/api/runs"), timeout=1.0)
        release.set()
        slow_status = await asyncio.wait_for(slow_task, timeout=2.0)
        return poll_status, slow_status

    poll_st, slow_st = _run_coro(run())
    assert poll_st == 200
    assert slow_st == 200
