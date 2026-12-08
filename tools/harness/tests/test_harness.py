"""Fault harness: the catalogue's magnitudes, the DM1 decoding the scorers rely on, the
method scorer's metrics, the client scorer against every seeded bug in its exposing
scenario, and the run mechanism: relative output paths, the cache key and stopped runs
(faults and harness design, Sections 3, 5, 6 and 8)."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from esim_busclient.client import BUGS
from esim_conformance import runner
from esim_harness import catalogue, clients, logs, matrix, methods, runs


def test_catalogue_is_complete_and_consistent() -> None:
    """Every layer has faults, every plant and sensor magnitude lies in its stated range, and
    every fault names its basis; the matrix scenarios carry one onset per fault."""
    cat = catalogue.load()
    assert {f.layer for f in cat.faults} == {"plant", "sensor", "ecu", "datalink"}
    for f in cat.faults:
        assert f.basis
        if f.range is not None:
            assert f.matrix is not None and f.range[0] <= f.matrix <= f.range[1]
    text = catalogue.scenario(
        cat.points[0],
        [{**cat.fault("charge_air_leak").table(), "t_on_s": 5.0}],
        seed=1,
        duration_s=10.0,
    )
    assert 'hook = "area_factor"' in text and "value = 1.0" in text and "t_on_s = 5.0" in text


def test_series_60_catalogue_is_complete_and_consistent() -> None:
    """Engine 2's catalogue names its variant, covers the plant, unit injector, sensor,
    controller and J1939 layers with magnitudes in their ranges and a basis each, and its
    matrix scenarios are Series 60 scenarios without engine 1's run timer."""
    cat = catalogue.load(catalogue.CATALOGUES[catalogue.S60])
    assert cat.variant == catalogue.S60
    assert {f.layer for f in cat.faults} == {"plant", "injector", "sensor", "ecu", "datalink"}
    for f in cat.faults:
        assert f.basis
        if f.range is not None:
            assert f.matrix is not None and f.range[0] <= f.matrix <= f.range[1]
    jobs = matrix.jobs(cat)
    assert len(jobs) == len(cat.points) * (1 + len(cat.rows()))
    text = jobs[matrix.run_name(cat.point("peak"), cat.rows()[0])]
    assert f'variant = "{catalogue.S60}"' in text and "[ecu]" not in text


def test_series_60_signature_of_an_open_coolant_sensor(binary: Path, tmp_path: Path) -> None:
    """At peak torque an open coolant sensor shows on the coolant reading, as code
    PID 110 FMI 3 and as a truth residual on the coolant channel only; the J1939 groups
    keep their rates."""
    cat = catalogue.load(catalogue.CATALOGUES[catalogue.S60])
    point = cat.point("peak")
    row = next(r for r in cat.rows() if r.id == "cts_open")
    jobs = matrix.jobs(cat)
    done = {
        n: runs.run_one(n, jobs[n], tmp_path, binary="t")
        for n in (matrix.twin_name(point), matrix.run_name(point, row))
    }
    sig = matrix.signature(
        row,
        point,
        done[matrix.run_name(point, row)],
        done[matrix.twin_name(point)],
        matrix.PROFILES[catalogue.S60],
    )
    assert not sig.stopped
    assert sig.entries["DTC"] == "p110.3"
    assert sig.entries["CTS"] != "."
    assert sig.entries["Bus rate"] == "."
    assert sig.residual == ["CTS"]


def test_dm1_payload_decoding() -> None:
    """The DM1 payloads of the sensors design's worked frames: no code, one code, two codes
    by BAM, with the amber lamp."""
    assert logs.parse_dm(bytes.fromhex("C3FF00000000FFFF")) == ((), (0, 0))
    assert logs.parse_dm(bytes.fromhex("C7FF6E000301FFFF")) == (((110, 3, 1),), (1, 0))
    two = bytes.fromhex("C7FF6E00030164001201")
    assert logs.parse_dm(two) == (((110, 3, 1), (100, 18, 1)), (1, 0))


def test_method_score() -> None:
    """An alarm before the onset is a false alarm; the first alarm after it sets the
    detection time; isolation needs the injected fault among the final candidates."""
    truth = methods.Truth("charge_air_leak", 5.0)
    d = [
        methods.Decision(1.0, True),
        methods.Decision(2.0, False),
        methods.Decision(10.5, True, frozenset({"charge_air_leak", "map_gain"})),
    ]
    s = methods.score(truth, d)
    assert s.false_alarms == 1 and s.detection_s == pytest.approx(5.5) and s.isolated
    silent = methods.score(truth, [methods.Decision(1.0, False)])
    assert not silent.detected and not silent.isolated and silent.false_alarms == 0


@pytest.fixture(scope="module")
def exposing(binary: Path, tmp_path_factory: pytest.TempPathFactory) -> dict[str, runner.Run]:
    out = tmp_path_factory.mktemp("exposing")
    return {n: runner.run(f"{n}.toml", out / n) for n in clients.SCENARIOS}


def test_seeded_bugs_are_detected(exposing: dict[str, runner.Run]) -> None:
    """The scorer flags every seeded bug in its exposing scenario and finds nothing wrong
    with the correct client in any of them."""
    decoded = clients.declared_spns()
    for scn, run in exposing.items():
        clean = clients.score(run, clients.run_client(run.lines()), decoded)
        assert clean == [], (scn, clean[:3])
    for bug in BUGS:
        run = exposing[clients.EXPOSING[bug]]
        assert clients.score(run, clients.run_client(run.lines(), bug), decoded), bug


def test_relative_out_runs_a_scenario(
    binary: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A relative output directory runs a scenario: `run_one` resolves the scenario file
    and the run directory to absolute paths, so the runner does not misresolve them under
    the scenario directory (faults and harness design, Section 8)."""
    monkeypatch.chdir(tmp_path)
    cat = catalogue.load()
    text = catalogue.scenario(cat.points[0], [], seed=1, duration_s=5.0)
    run = runs.run_one("rel_point", text, Path("rel_out"), binary="b")
    assert (tmp_path / "rel_out" / "rel_point" / "summary.json").exists()
    assert run.summary()["ticks"] > 0


def test_stopped_run_is_a_failed_run_not_a_signature(binary: Path, tmp_path: Path) -> None:
    """A run the invariant monitor stopped is a failed run, not a signature: it carries no
    diagnosis, is excluded from the detection and isolation counts, and is reported as a
    failed run (faults and harness design, Section 6)."""
    cat = catalogue.load()
    point = cat.points[0]
    # An injector flow factor of 1000 breaks the turbocharger shaft energy balance: the
    # monitor stops the run (esim-run exits 3) and `runner.run` returns it with the
    # violation recorded in its summary.
    fault = {**cat.fault("injector_wear").table(), "value": 1000.0, "t_on_s": 5.0}
    stopped_src = tmp_path / "stopped.toml"
    stopped_src.write_text(catalogue.scenario(point, [fault], seed=1, duration_s=10.0))
    stopped = runner.run(stopped_src, tmp_path / "stopped")
    assert stopped.summary().get("violation"), "expected the monitor to stop the run"
    nominal_src = tmp_path / "nominal.toml"
    nominal_src.write_text(catalogue.scenario(point, [], seed=1, duration_s=10.0))
    nominal = runner.run(nominal_src, tmp_path / "nominal")
    assert not nominal.summary().get("violation")

    row = catalogue.Row("injector_extreme", "plant", (cat.fault("injector_wear"),))
    sig = matrix.signature(row, point, stopped, nominal)
    assert sig.stopped
    assert sig.entries == {}
    assert not sig.detected()

    # A detected single-fault row at the same point, for the isolation check.
    other = catalogue.Row("map_gain", "sensor", (cat.fault("map_gain"),))
    sig_other = matrix.Signature("map_gain", point.id, entries={"MAP": "-"}, detection={})
    m = matrix.Matrix(
        [point], [row, other], {(point.id, row.id): sig, (point.id, other.id): sig_other}
    )
    assert m.failed() == [(point.id, "injector_extreme")]
    assert m.undetected() == []
    assert m.isolable("injector_extreme", "map_gain") == []


def test_changed_model_file_invalidates_cache(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The run cache key covers the engine's model and parameter files: editing one changes
    the key, so the cached outputs are not reused and the run runs again (the harness must
    measure the current engine)."""
    calls: list[Path] = []

    def fake_run(path: Path, out: Path, *extra: str) -> runner.Run:
        calls.append(out)
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.json").write_text("{}")
        return runner.Run(out)

    monkeypatch.setattr(runner, "run", fake_run)
    data = tmp_path / "engine"
    shutil.copytree(runner.ROOT / "data" / "engines" / "deere-4045", data)
    monkeypatch.setattr(runs, "DATA_ROOTS", (data,))
    out = tmp_path / "runs"
    text = 'description = "test"\n'
    runs.run_one("p", text, out, binary="b")
    runs.run_one("p", text, out, binary="b")
    assert len(calls) == 1, "an unchanged run is reused from the cache"
    model = data / "model" / "deere-4045-hf285-t3.plant.toml"
    model.write_text(model.read_text() + "\n# edited\n")
    runs.run_one("p", text, out, binary="b")
    assert len(calls) == 2, "a changed model file invalidates the cache"


def test_series_60_j1587_clients_and_methods(binary: Path, tmp_path: Path) -> None:
    """Engine 2 J1587 client scoring catches every seeded J1587 bug while clean passes,
    and `methods.dtc_method` decodes PID 194 from `j1708.log`."""
    variant = catalogue.S60
    done = {
        name: runs.run_one(name, text, tmp_path / "s60", binary="t")
        for name, text in clients.jobs(variant).items()
    }
    res = clients.campaign(done, variant)
    assert res["clean_passes"], res["findings"]["clean"]
    assert all(res["detected"].values()), res["detected"]
    # Methods: PID 194 on j1587-diag reports active p110.3 and clears on heal.
    decisions = methods.dtc_method(done["j1587-diag"], {"p110.3": frozenset({"cts_open"})})
    assert any(d.alarm and "cts_open" in d.candidates for d in decisions)
    assert decisions[-1].alarm is False


def test_dt466_and_it4_catalogues_are_complete_and_signatures_run(
    binary: Path, tmp_path: Path
) -> None:
    """Both Engine 3 (DT 466) and Deere Interim Tier 4 have complete fault catalogues and
    produce non-stopped fault signatures with expected DTCs through `esim-harness`."""
    # DT 466 catalogue + open ECT signature.
    dt_cat = catalogue.load(catalogue.CATALOGUES[catalogue.DT466])
    assert dt_cat.variant == catalogue.DT466
    assert {"plant", "sensor", "ecu", "datalink", "actuator", "can2"} <= {
        f.layer for f in dt_cat.faults
    }
    for f in dt_cat.faults:
        assert f.basis
        if f.range is not None:
            assert f.matrix is not None and f.range[0] <= f.matrix <= f.range[1]
    dt_pt = dt_cat.points[0]
    dt_row = next(r for r in dt_cat.rows() if r.id == "ect_open")
    dt_jobs = matrix.jobs(dt_cat)
    dt_done = {
        n: runs.run_one(n, dt_jobs[n], tmp_path / "dt466", binary="t")
        for n in (matrix.twin_name(dt_pt), matrix.run_name(dt_pt, dt_row))
    }
    dt_sig = matrix.signature(
        dt_row,
        dt_pt,
        dt_done[matrix.run_name(dt_pt, dt_row)],
        dt_done[matrix.twin_name(dt_pt)],
        matrix.PROFILES[catalogue.DT466],
    )
    assert not dt_sig.stopped
    assert "p110.3" in dt_sig.entries["DTC"]

    # Deere IT4 catalogue + EGR valve stuck closed signature (SPN 2791 FMI 7).
    it4_cat = catalogue.load(catalogue.CATALOGUES[catalogue.IT4])
    assert it4_cat.variant == catalogue.IT4
    assert {"plant", "sensor", "ecu", "datalink", "actuator", "aftertreatment"} <= {
        f.layer for f in it4_cat.faults
    }
    for f in it4_cat.faults:
        assert f.basis
        if f.range is not None:
            assert f.matrix is not None and f.range[0] <= f.matrix <= f.range[1]
    it4_pt = it4_cat.points[0]
    it4_row = next(r for r in it4_cat.rows() if r.id == "egr_stuck_closed")
    it4_jobs = matrix.jobs(it4_cat)
    it4_done = {
        n: runs.run_one(n, it4_jobs[n], tmp_path / "it4", binary="t")
        for n in (matrix.twin_name(it4_pt), matrix.run_name(it4_pt, it4_row))
    }
    it4_sig = matrix.signature(
        it4_row,
        it4_pt,
        it4_done[matrix.run_name(it4_pt, it4_row)],
        it4_done[matrix.twin_name(it4_pt)],
        matrix.PROFILES[catalogue.IT4],
    )
    assert not it4_sig.stopped
    assert "2791.7" in it4_sig.entries["DTC"]
