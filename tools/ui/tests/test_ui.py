"""End-to-end tests of the interface in a headless browser: each screen's main task, checked
against what the simulator, the harness and the data files say independently of the
interface. Set `ESIM_UI_SHOTS=<dir>` to keep a full-page screenshot of every screen."""

from __future__ import annotations

import json
import os
import re
import subprocess
import tomllib
from pathlib import Path

import pyarrow.parquet as pq
import pytest
from playwright.sync_api import Page, expect

from esim_conformance import runner
from esim_harness import catalogue, matrix

ROOT = runner.ROOT
RELEASE = ROOT / "target" / "release"
pytestmark = pytest.mark.browser
RUN_TIMEOUT_MS = 180_000
MAINT_TIMEOUT_MS = 420_000 if os.environ.get("CI") == "true" else RUN_TIMEOUT_MS


def go(page: Page, route: str) -> None:
    page.goto(f"/#{route}")
    page.wait_for_function("r => document.body.dataset.ready === r", arg=f"#{route}")


def shot(page: Page, name: str) -> None:
    d = os.environ.get("ESIM_UI_SHOTS")
    if d:
        Path(d).mkdir(parents=True, exist_ok=True)
        page.screenshot(path=str(Path(d) / f"{name}.png"), full_page=True)


def stdout(*cmd: str) -> str:
    return subprocess.run(
        [str(RELEASE / cmd[0]), *cmd[1:]], cwd=ROOT, capture_output=True, text=True, check=True
    ).stdout


def cells(line: str) -> list[str]:
    return [c.strip() for c in line.strip().strip("|").split("|")]


def held_out(text: str) -> list[list[str]]:
    """The held-out rows of the Markdown tables a validation binary prints."""
    return [
        cells(line) for line in text.splitlines() if line.startswith("|") and "| held out |" in line
    ]


def any_fail(rows: list[list[str]]) -> bool:
    """Whether any check of the rows failed, in either spelling the binaries print."""
    return any(c.lower() == "fail" for r in rows for c in r)


def readout(page: Page, channel: str) -> dict[str, float]:
    """The values a chart's readout shows at the end of the run."""
    text = page.locator(f'figure[data-channel="{channel}"] .readout').inner_text()
    return {k: float(v) for k, v in re.findall(r"(truth|meas\.) (-?[0-9.]+)", text)}


def run_dir(store: Path, page: Page) -> Path:
    rid = page.url.rsplit("/", 1)[1]
    return store / "runs" / rid / "out"


def test_overview_schematic_and_reference_guide(page: Page) -> None:
    """Overview is the first tab (`#/`): interactive architecture schematic updates live
    module detail on click and links straight into engines, provenance, runs, and proofs."""
    go(page, "/")
    expect(page.locator("g.arch-node")).to_have_count(9)
    expect(page.locator(".arch-detail h3")).to_have_text("Thermodynamic and air-path plant")
    page.locator('g.arch-node[data-node="sources"]').click()
    expect(page.locator(".arch-detail h3")).to_have_text("Source corpus")
    expect(page.locator(".arch-detail")).to_contain_text("facts across")
    page.locator('g.arch-node[data-node="verify"]').click()
    expect(page.locator(".arch-detail h3")).to_have_text(
        "Determinism, proptest, TLC replay, and static checks"
    )
    expect(page.locator(".arch-detail")).to_contain_text("SHA-256 replay")
    expect(page.locator(".arch-detail")).to_contain_text("TLA+ TLC")
    expect(page.locator(".guide-body")).to_contain_text("Provenance classes")
    expect(page.locator(".cmd-table")).to_contain_text("uv run esim-ui")
    shot(page, "overview")


def test_engines_show_the_binaries_verdicts(page: Page) -> None:
    go(page, "/engines")
    deere = held_out(stdout("esim-report", "validate"))
    passed = sum(1 for c in deere if c[-1] == "pass")
    failed = sum(1 for c in deere if c[-1] == "fail")
    checked = passed + failed
    row = page.locator("tr", has=page.locator('a[href="#/variant/deere-4045-hf285-t3"]'))
    if failed == 0:
        verdict = f"validated · {passed}/{checked} held-out pass"
    elif passed > failed:
        verdict = f"partial · {passed}/{checked} held-out pass"
    else:
        verdict = f"failing · {failed}/{checked} held-out fail"
    expect(row.locator(".pill")).to_have_text(verdict)
    if checked < len(deere):
        expect(row).to_contain_text(f"+{len(deere) - checked} held out without threshold")
    dt466 = stdout("esim-dt466", "validate")
    fails = {
        v: any_fail(held_out(dt466.split(f"### {v} ")[1].split("###")[0]))
        for v in ("navistar-dt466-epa04", "navistar-dt466-epa04-245hp")
    }
    fails["ddc-s60-12.7-ddec4"] = any_fail(
        held_out(stdout("esim-report", "ratings", "ddc-s60-12.7-ddec4"))
    )
    for v, failing in fails.items():
        r = page.locator("tr", has=page.locator(f'a[href="#/variant/{v}"]'))
        if failing:
            expect(r.locator(".pill")).to_contain_text(re.compile(r"^(partial|failing) ·"))
            expect(r.locator(".val-metrics")).to_contain_text("Boost")
        else:
            expect(r.locator(".pill")).to_contain_text("validated ·")
        expect(r.locator(".val-brief")).to_be_visible()
    expect(row.locator(".val-brief")).to_contain_text("Deere 86 kW sheet")
    sibling = page.locator("tr", has=page.locator('a[href="#/variant/deere-4045-tf285-t3"]'))
    expect(sibling).to_contain_text("documented only, not modelled")
    shot(page, "engines")


def test_validation_rows_are_the_binary_rows(page: Page) -> None:
    go(page, "/variant/navistar-dt466-epa04")
    text = stdout("esim-dt466", "validate")
    section = text.split("### navistar-dt466-epa04 ")[1].split("###")[0]
    # The comparison table, not the operating detail printed after it.
    first = next(c for c in section.split("\n\n") if c.lstrip().startswith("| Rating"))
    rows = [cells(line) for line in first.splitlines() if line.startswith("| 12NP")]
    table = page.locator("table.validation tbody tr")
    expect(table).to_have_count(len(rows))
    for i, r in enumerate(rows):
        tds = table.nth(i).locator("td")
        expect(tds.nth(0)).to_have_text(r[0])
        expect(tds.nth(7)).to_have_text(r[7])
    expect(page.locator(".pill").first).to_contain_text(
        re.compile(r"partial|failing") if any_fail(held_out(section)) else "validated"
    )
    expect(page.locator(".audit-note")).to_be_visible()


def test_verification_screen_runs_live_proofs(page: Page) -> None:
    go(page, "/verification")
    expect(page.locator("tr.layer-row")).to_have_count(6)
    expect(page.locator(".case-study")).to_have_count(3)
    expect(page.locator(".live-proofs")).to_have_count(0)
    expect(page.locator("#rail-context")).to_be_hidden()
    page.get_by_role("button", name="Run checks").click()
    page.wait_for_selector(".proof-stage", timeout=RUN_TIMEOUT_MS)
    expect(page.locator(".proof-stage .pill-pass").first).to_be_visible(timeout=RUN_TIMEOUT_MS)
    expect(page.locator(".proof-items .pill-pass").first).to_contain_text(
        "passed", timeout=RUN_TIMEOUT_MS
    )
    shot(page, "verification")


def test_rail_provenance_controls_are_interactive_and_contextual(page: Page) -> None:
    """Clicking a parameter source class in the rail opens the What/How/Why Provenance
    Explorer with assumption/search observability; on a Variant view it filters parameters
    with inline basis explanations, and on non-parameter screens it hides."""
    go(page, "/engines")
    rail = page.locator("#rail-context")
    expect(rail).to_be_visible()
    # Direct in-page links on Engines open the Parameters section scoped to that variant/class.
    deere_row = page.locator("tr", has=page.locator('a[href="#/variant/deere-4045-hf285-t3"]'))
    deere_row.locator('.classcounts a[data-cls="assumed"]').click()
    page.wait_for_function(
        "() => document.body.dataset.ready === '#/provenance/assumed?variant=deere-4045-hf285-t3'"
    )
    expect(page.locator('a[data-nav="parameters"]')).to_have_attribute("aria-current", "page")

    go(page, "/engines")
    rail.get_by_role("button", name=re.compile(r"^assumed\b")).click()
    page.wait_for_function("() => document.body.dataset.ready === '#/provenance/assumed'")
    expect(page.locator('a[data-nav="parameters"]')).to_have_attribute("aria-current", "page")
    expect(page.locator(".lede")).to_contain_text("assumptions.toml")
    expect(page.locator("table.params tbody tr").first).to_be_visible()
    # Open a parameter trace drawer directly from Parameters and close via Escape.
    page.locator("table.params tbody tr").first.click()
    expect(page.locator("#trace")).to_be_visible()
    page.keyboard.press("Escape")
    expect(page.locator("#trace")).to_be_hidden()
    # Switch to Assumptions tab and capture screenshot.
    page.get_by_role("tab", name=re.compile(r"^Assumptions \(")).click()
    expect(page.locator("table.params tbody tr").first).to_be_visible()
    shot(page, "provenance-assumed")

    go(page, "/variant/deere-4045-hf285-t3")
    expect(rail).to_be_visible()
    expect(page.locator("table.params thead")).to_contain_text("Source / basis")
    before = page.locator("table.params tbody tr").count()
    rail.get_by_role("button", name=re.compile(r"^fact\b")).click()
    after = page.locator("table.params tbody tr").count()
    assert after < before
    rail.get_by_role("button", name="Reset").click()
    assert page.locator("table.params tbody tr").count() == before

    go(page, "/run")
    expect(rail).to_be_hidden()


def test_parameter_traces_to_fact_quote_and_page(page: Page) -> None:
    variant = "deere-4045-hf285-t3"
    go(page, f"/variant/{variant}")
    page.get_by_role("searchbox").fill("p_amb")
    page.locator('tr[data-param="conditions.p_amb_pa"] a').click()
    trace = page.locator("#trace")
    expect(trace).to_be_visible()
    facts = tomllib.loads((ROOT / "data/engines/deere-4045/facts/rating.toml").read_text())["fact"]
    fact = next(f for f in facts if f["key"] == "rating.test_barometer" and f["variant"] == variant)
    expect(trace).to_contain_text("rating.test_barometer")
    expect(trace.locator("blockquote")).to_have_text(fact["quote"])
    expect(trace).to_contain_text("99000")
    shot(page, "trace-fact")
    trace.get_by_role("link", name=re.compile(r"^Open ")).click()
    page.wait_for_url(f"**/#/source/{fact['source']}/{fact['page']}")
    page.wait_for_function("() => document.body.dataset.ready.startsWith('#/source/')")
    expect(page.locator("table")).to_contain_text("rating.test_barometer")
    record = tomllib.loads((ROOT / f"sources/records/{fact['source']}.toml").read_text())
    blob = ROOT / "sources/blobs" / f"{record['blob'].split(':')[1]}.{record['blob_ext']}"
    if blob.is_file():
        expect(page.locator(".page-text mark").first).to_be_visible()
        expect(page.locator("img.page-img")).to_be_visible()
    shot(page, "source-page")


def test_assumed_parameter_shows_its_assumption(page: Page) -> None:
    """A parameter taken from an assumption shows the assumption's label, its statement and
    where a published value was looked for."""
    go(page, "/variant/deere-4045-hf285-t3/param/air_filter/cd")
    doc = tomllib.loads((ROOT / "data/engines/deere-4045/model/assumptions.toml").read_text())
    e5 = next(a for a in doc["assumption"] if a["id"] == "E5")
    kind: str = e5.get("kind", "assumed")
    label = "from literature" if kind == "literature" else kind
    trace = page.locator("#trace")
    expect(trace).to_contain_text(label)
    expect(trace).to_contain_text(e5["statement"])
    if e5.get("searched"):
        expect(trace).to_contain_text("Where we looked")
        expect(trace).to_contain_text(e5["searched"][0])


def test_run_streams_and_ends_with_the_logs(page: Page, store: Path) -> None:
    go(page, "/run")
    expect(page.locator("#base")).to_have_value("file:m4-roundtrip")
    page.get_by_role("button", name="Start run").click()
    page.wait_for_url(re.compile(r".*#/runs/r\d{4}$"))
    page.wait_for_selector("#run-state .pill-running, #run-state .pill-finished")
    expect(page.locator('figure[data-channel="speed"] .readout')).to_contain_text("truth")
    shot(page, "run-live")
    page.wait_for_selector("#run-state .pill-finished", timeout=RUN_TIMEOUT_MS)
    out = run_dir(store, page)
    events = page.locator(".events")
    expect(events).to_contain_text("Fault on: ect")
    expect(events).to_contain_text("DTC active 110.3")
    expect(events).to_contain_text("DTC active 1569.31")
    # The frame count per group is the capture's.
    eec1 = sum(1 for line in (out / "bus.log").open() if " 0CF00400#" in line)
    row = page.locator("#group-counts tr", has=page.get_by_role("cell", name="EEC1", exact=True))
    expect(row.locator("td.num")).to_have_text(str(eec1))
    # The readout at the end is the last row of the logs, in the display unit.
    truth = pq.read_table(out / "truth.parquet", columns=["loc.ect"]).column("loc.ect")
    measured = pq.read_table(out / "measured.parquet", columns=["ect.value"]).column("ect.value")
    ect = readout(page, "ect")
    assert ect["truth"] == pytest.approx(truth[-1].as_py() - 273.15, abs=0.06)
    assert ect["meas."] == pytest.approx(measured[-1].as_py() - 273.15, abs=0.06)
    identity = pq.read_metadata(out / "truth.parquet").metadata or {}
    expect(page.locator(".identity").nth(1)).to_contain_text(
        identity[b"esim.params_hash"].decode()[:23]
    )
    shot(page, "run-finished")


def test_sensor_fault_departs_from_truth(page: Page) -> None:
    go(page, "/run")
    page.locator("#base").select_option("point:part")
    page.locator("#duration").fill("12")
    page.locator("#duration").dispatch_event("change")
    page.get_by_label("Fault to add").select_option("map_gain")
    page.get_by_role("button", name="Add fault").click()
    page.get_by_label("On at (s)").fill("2")
    page.get_by_label("On at (s)").dispatch_event("change")
    page.get_by_role("button", name="Start run").click()
    page.wait_for_selector("#run-state .pill-finished", timeout=RUN_TIMEOUT_MS)
    expect(page.locator(".events")).to_contain_text("Fault on: map_gain")
    gain = catalogue.load().fault("map_gain").matrix
    assert gain is not None
    m = readout(page, "map")
    assert m["meas."] / m["truth"] == pytest.approx(gain, rel=0.01)
    shot(page, "run-sensor-fault")


def test_crank_angle_run(page: Page) -> None:
    go(page, "/run")
    page.locator("#base").select_option("point:rated")
    page.get_by_label(re.compile("^Crank-angle")).check()
    page.locator("#duration").fill("2")
    page.locator("#duration").dispatch_event("change")
    page.get_by_role("button", name="Start run").click()
    page.wait_for_selector("#run-state .pill-finished", timeout=RUN_TIMEOUT_MS)
    expect(page.locator(".identity").first).to_contain_text("crank-angle")
    expect(page.get_by_text("Crank segment deviation per cylinder")).to_be_visible()


def test_failed_run_names_the_problem(page: Page, base_url: str) -> None:
    scenario = tomllib.loads((runner.SCENARIOS / "m4-roundtrip.toml").read_text())
    scenario["run"]["bogus"] = 1
    r = page.request.post(f"{base_url}/api/runs", data=json.dumps({"scenario": scenario}),
                          headers={"content-type": "application/json"})  # fmt: skip
    assert r.status == 201
    go(page, f"/runs/{r.json()['id']}")
    page.wait_for_selector("#run-state .pill-failed", timeout=RUN_TIMEOUT_MS)
    expect(page.get_by_role("alert")).to_contain_text("bogus")
    go(page, "/runs/r9999")
    expect(page.get_by_role("alert")).to_contain_text("not found")


def test_campaign_tells_sensor_from_engine_fault(page: Page, store: Path) -> None:
    go(page, "/faults")
    for p in catalogue.load().points:
        if p.id != "part":
            page.locator(f'input[name="point"][value="{p.id}"]').uncheck()
    for layer in ("plant", "sensor", "ecu", "datalink"):
        page.get_by_role("button", name=f"No {layer} faults").click()
    for f in ("map_gain", "charge_air_leak"):
        page.locator(f'input[name="fault"][value="{f}"]').check()
    page.locator("#workers").fill(str(min(3, os.cpu_count() or 1)))
    page.get_by_role("button", name="Run campaign").click()
    page.wait_for_selector("table.matrix", timeout=RUN_TIMEOUT_MS)
    # Signatures recomputed by the harness from the campaign's own runs.
    cat = catalogue.load()
    point = cat.point("part")
    runs_dir = store / "campaigns" / "runs" / cat.variant
    nominal = runner.Run(runs_dir / matrix.twin_name(point))
    sigs = {}
    for fid in ("map_gain", "charge_air_leak"):
        row = catalogue.Row(fid, cat.fault(fid).layer, (cat.fault(fid),))
        sigs[fid] = matrix.signature(row, point, runner.Run(runs_dir / matrix.run_name(point, row)),
                                     nominal)  # fmt: skip
    header = page.locator("table.matrix thead th")
    cols = [header.nth(i).inner_text() for i in range(header.count())]
    for fid, sig in sigs.items():
        tr = page.locator(f'tr[data-row="{fid}"]')
        for col, want in zip(matrix.DIAGNOSIS, sig.diagnosis(), strict=True):
            shown = tr.locator("td").nth(cols.index(col) - 1).inner_text()
            assert shown.replace("\u2212", "-") == want, (fid, col)
    page.locator('tr[data-row="map_gain"]').click()
    page.locator('tr[data-row="charge_air_leak"]').click()
    differs = sigs["map_gain"].diagnosis() != sigs["charge_air_leak"].diagnosis()
    expect(page.locator(".pill-pass" if differs else ".pill-fail").last).to_be_visible()
    if differs:
        sep = [
            c for c, a, b in zip(matrix.DIAGNOSIS, sigs["map_gain"].diagnosis(),
                                 sigs["charge_air_leak"].diagnosis(), strict=True) if a != b
        ]  # fmt: skip
        expect(page.locator('li[data-point="part"]')).to_contain_text(", ".join(sep))
    shot(page, "campaign-matrix")


def test_maintenance_against_oem_intervals(page: Page) -> None:
    go(page, "/maintenance")
    rows = [
        cells(line) for line in stdout("esim-maint", "oem").splitlines()
        if line.startswith("| ") and "mg/kg" in line
    ]  # fmt: skip
    table = page.locator("table").first.locator("tbody tr")
    expect(table).to_have_count(len(rows))
    for i, r in enumerate(rows):
        tds = table.nth(i).locator("td")
        expect(tds.nth(4)).to_contain_text(r[4])
        expect(tds.nth(6)).to_have_text(r[6])
    page.get_by_role("button", name="Run fleet optimisation").click()
    page.get_by_role("heading", name=re.compile("^Duty C1")).wait_for(timeout=MAINT_TIMEOUT_MS)
    oil = page.locator("section[aria-label='Duty c1'] tr", has_text="oil and filter, age")
    expect(oil.locator("td").nth(1)).to_have_text("500 h")
    expect(page.locator("svg.ivplot")).to_have_count(2)
    shot(page, "maintenance")


def test_frontend_audit_regressions(page: Page) -> None:
    """Verifies JS frontend fixes in a real browser: IT4 dual pub/model glyphs, DT 466 failing
    deviation cell highlighting, scoped provenance rail counts, citation clicks not popping the
    trace drawer, route-error chrome cleanup, maintenance 245hp hash sync, and New Run edits."""
    # 1. IT4 "pub / model" columns show both fact and simulated glyphs.
    go(page, "/variant/deere-4045-it4-below-130kw")
    tq_th = page.locator("table.validation thead th", has_text="Torque pub / model")
    expect(tq_th.locator("i.pv-fact")).to_have_count(1)
    expect(tq_th.locator("i.pv-simulated")).to_have_count(1)

    # 2. DT 466 failing Torque deviation cell gets `.cell-fail`, while passing BSFC does not.
    go(page, "/variant/navistar-dt466-epa04")
    npm_rated = page.locator("table.validation tbody tr", has_text="12NPM").first
    expect(npm_rated.locator("td.cell-fail")).to_have_count(1)
    expect(npm_rated.locator("td.cell-fail")).to_contain_text("-3.42 %")

    # 3. Navigating from a variant with rail + trace open to a 404 route cleans up UI chrome.
    go(page, "/variant/deere-4045-hf285-t3/param/conditions/p_amb_pa")
    expect(page.locator("#rail-context")).to_be_visible()
    expect(page.locator("#trace")).to_be_visible()
    go(page, "/runs/r9999")
    expect(page.get_by_role("alert")).to_contain_text("not found")
    expect(page.locator("#rail-context")).to_be_hidden()
    expect(page.locator("#trace")).to_be_hidden()

    # 4. Scoped Provenance Explorer displays variant-scoped rail counts (not global totals),
    # and clicking a citation link navigates to the source without opening #trace.
    go(page, "/provenance/assumed")
    global_assumed = int(
        page.locator("#rail-context .rail-filter", has_text="assumed")
        .locator(".rf-count")
        .inner_text()
    )
    go(page, "/provenance/assumed?variant=deere-4045-hf285-t3")
    scoped_assumed = int(
        page.locator("#rail-context .rail-filter", has_text="assumed")
        .locator(".rf-count")
        .inner_text()
    )
    assert 0 < scoped_assumed < global_assumed
    page.get_by_role("tab", name=re.compile(r"^Assumptions \(")).click()
    # Value & range cell must never double-render "—" alongside a present value.
    val_cells = page.locator("table.params tbody td.val-cell")
    for idx in range(val_cells.count()):
        txt = val_cells.nth(idx).inner_text().strip()
        if "—" in txt:
            assert txt == "—", f"unexpected value + dash in val-cell: {txt!r}"
    # Clicking <summary> or a link inside a clickable row must not pop open #trace.
    page.locator("table.params tbody td.basis-cell summary").first.click()
    expect(page.locator("#trace")).to_be_hidden()
    page.locator("table.params tbody a[href^='#/variant/']").first.click()
    page.wait_for_function("() => document.body.dataset.ready.startsWith('#/variant/')")
    expect(page.locator("#trace")).to_be_hidden()

    # 5. Maintenance variant selector includes 245hp and syncs location.hash on change.
    go(page, "/maintenance")
    page.locator("#maint-variant").select_option("navistar-dt466-epa04-245hp")
    page.wait_for_function("() => location.hash === '#/maintenance/navistar-dt466-epa04-245hp'")
    expect(page.locator("table").first).to_contain_text("navistar-dt466-epa04-245hp")

    # 6. New Run allows editing eec1_drop magnitude and rejects cleared numeric inputs cleanly.
    go(page, "/run")
    page.locator("#base").select_option("point:rated")
    page.get_by_label("Fault to add").select_option("eec1_drop")
    page.get_by_role("button", name="Add fault").click()
    expect(page.get_by_label("Magnitude of eec1_drop")).to_be_visible()
    page.locator("#duration").fill("")
    page.locator("#duration").dispatch_event("change")
    page.get_by_role("button", name="Start run").click()
    expect(page.get_by_role("alert")).to_contain_text("Duration must be a positive number")


@pytest.mark.vcan
def test_real_time_run_on_the_live_interface(page: Page, store: Path) -> None:
    iface = os.environ.get("ESIM_VCAN", "")
    if not iface or not Path(f"/sys/class/net/{iface}").exists():
        pytest.skip("live bus tests need ESIM_VCAN naming an existing interface")
    go(page, "/run")
    page.locator("#base").select_option("point:idle")
    page.locator("#duration").fill("3")
    page.locator("#duration").dispatch_event("change")
    page.get_by_label(re.compile(f"^Real time on {iface}")).check()
    page.get_by_role("button", name="Start run").click()
    page.wait_for_selector("#run-state .pill-finished", timeout=RUN_TIMEOUT_MS)
    expect(page.locator(".identity").first).to_contain_text(f"Real time on {iface}")
    summary = json.loads((run_dir(store, page) / "summary.json").read_text())
    # A paced run reports its lateness; an as-fast-as-possible run reports none.
    assert summary["ticks"] == 3000
    assert summary["lateness"]["tick_start"]["n"] > 0
