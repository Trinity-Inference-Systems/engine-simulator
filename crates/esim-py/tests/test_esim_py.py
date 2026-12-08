"""Integration tests for the `esim_py` small PyO3 extension module."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

import esim_py
from esim_conformance import runner

ROOT = Path(__file__).resolve().parents[3]


def test_steady_point_all_engines() -> None:
    """`steady_point` solves mean-value points across Deere T3, Deere IT4, Series 60, and DT 466."""
    deere = esim_py.steady_point("deere-4045-hf285-t3", 2200.0, 75.8)
    assert deere["power_w"] > 75_000.0
    assert deere["p_im_pa"] > 180_000.0
    assert 190.0 < deere["bsfc_g_per_kwh"] < 280.0

    it4 = esim_py.steady_point("deere-4045-it4-below-130kw", 2200.0, 86.0)
    assert it4["power_w"] > 90_000.0
    assert it4["p_im_pa"] > 180_000.0

    s60 = esim_py.steady_point("ddc-s60-12.7-ddec4", 2100.0, 180.0)
    assert s60["power_w"] > 250_000.0
    assert s60["p_im_pa"] > 200_000.0

    dt = esim_py.steady_point("navistar-dt466-epa04", 2300.0, 95.0)
    assert dt["power_w"] > 120_000.0
    assert dt["p_im_pa"] > 170_000.0

    with pytest.raises(ValueError):
        esim_py.steady_point("deere-4045-hf285-t3", -100.0, 50.0)


def test_sim_session_interactive_stepping_all_engines() -> None:
    """`SimSession` steps Deere T3, Deere IT4, Series 60, and DT 466 in memory with zero disk
    I/O, responds to pedal, and shows EGR heating (`im.t_k > cac.t_out_k`) on EGR variants."""
    for variant, rpm, has_egr in (
        ("deere-4045-hf285-t3", 1800.0, False),
        ("deere-4045-it4-below-130kw", 2000.0, True),
        ("ddc-s60-12.7-ddec4", 1800.0, False),
        ("navistar-dt466-epa04", 1800.0, True),
    ):
        sess = esim_py.SimSession(variant, rpm, 0.4, cold=False, duration_s=2.0)
        low = sess.step("speed", rpm, "pedal", 0.35, steps=100)
        assert low["violation"] is None
        assert abs(low["rpm"] - rpm) < 50.0

        high = sess.step("speed", rpm, "pedal", 0.85, steps=200)
        assert high["violation"] is None
        assert high["torque_brake_n_m"] > low["torque_brake_n_m"] + 20.0
        assert high["p_im_pa"] > low["p_im_pa"] + 2_000.0

        sigs = sess.signals()
        assert "im.p_pa" in sigs and "em.p_pa" in sigs
        assert sigs["im.p_pa"] > 100_000.0
        if has_egr:
            assert sigs["im.t_k"] > sigs["cac.t_out_k"] + 1.0, (
                variant,
                sigs["im.t_k"],
                sigs["cac.t_out_k"],
            )


def test_run_scenario_matches_cli_bit_identically(tmp_path: Path) -> None:
    """In-process `esim_py.run_scenario` reproduces `esim-run` CLI hashes bit for bit."""
    toml_text = """\
description = "PyO3 parity check"
variant = "deere-4045-hf285-t3"

[run]
seed = 42
duration_s = 1.0

[start]
speed_rpm = 1800.0
fuel_fraction = 0.5

[schedule]
governor = "pedal"
lever = [[0.0, 0.5], [1.0, 0.5]]
dyno = "speed"
dyno_setpoint = [[0.0, 1800.0], [1.0, 1800.0]]
"""
    scn_file = tmp_path / "scenario.toml"
    scn_file.write_text(toml_text)
    out_py = tmp_path / "out_py"
    out_cli = tmp_path / "out_cli"

    rep = esim_py.run_scenario(toml_text, str(out_py))
    assert rep["violation"] is None
    assert rep["ticks"] == 1000
    assert "bus.log" in rep["files"]

    cli_bin = runner.build()
    proc = subprocess.run(
        [str(cli_bin), "--scenario", str(scn_file), "--out", str(out_cli)],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr
    assert (out_py / "bus.log").read_bytes() == (out_cli / "bus.log").read_bytes()


def test_validate_variant_in_process() -> None:
    """`validate_variant` returns the validation tables of Deere T3, Deere IT4, Series 60 and
    DT 466: Deere T3 and Series 60 pass every checked row, Deere IT4 reports all 4 published
    curves with explicit thresholds, and DT 466 EPA04 passes every boost row."""
    expected_failures = {
        "deere-4045-hf285-t3": set(),
        "ddc-s60-12.7-ddec4": set(),
        "navistar-dt466-epa04": {
            "12NPL Peak torque at published fuel",
            "12NPM Rated torque at published fuel",
            "12NPN Peak torque at published fuel",
            "12NPR Rated torque at published fuel",
            "12NPR Rated BSFC",
            "12NPR Peak torque at published fuel",
        },
    }
    for vid, failing in expected_failures.items():
        res = esim_py.validate_variant(vid)
        assert res["variant"] == vid
        assert len(res["rows"]) >= 4
        found = {r["label"] for r in res["rows"] if not r["passed"] and r["role"] != "reported"}
        assert found == failing, (vid, found)
        assert res["passed"] is (not failing), res

    it4_val = esim_py.validate_variant("deere-4045-it4-below-130kw")
    assert it4_val["variant"] == "deere-4045-it4-below-130kw"
    assert len(it4_val["rows"]) == 60  # 12 curves (A-L) x 5 checks each
    assert it4_val["passed"] is True
    assert all(
        any(r["label"].lower().startswith(f"curve {c}") for r in it4_val["rows"])
        for c in ("a", "c", "j", "l")
    )


def test_run_scenario_deere_it4_in_process(tmp_path: Path) -> None:
    """`esim_py.run_scenario` executes Deere IT4 full-stack scenarios with live EGR/DPF."""
    scn = (ROOT / "data" / "scenarios" / "deere-4045" / "it4-egr-dpf-faults.toml").read_text()
    rep = esim_py.run_scenario(scn, str(tmp_path / "it4_py"))
    assert rep["violation"] is None
    assert rep["ticks"] > 0
    assert "bus.log" in rep["files"]


def test_esim_py_input_validation_and_dt466_bsfc_units(tmp_path: Path) -> None:
    """Rejects NaN/Inf inputs cleanly, reports DT 466 BSFC in g/kWh (not kg/J), and maps
    malformed scenario specs to `ValueError`."""
    with pytest.raises(ValueError):
        esim_py.steady_point("deere-4045-hf285-t3", float("nan"), 50.0)
    with pytest.raises(ValueError):
        esim_py.steady_point("deere-4045-hf285-t3", 1800.0, float("inf"))

    sess = esim_py.SimSession("deere-4045-hf285-t3", 1800.0, 0.5, cold=False, duration_s=1.0)
    with pytest.raises(ValueError):
        sess.step("speed", float("nan"), "pedal", 0.5, steps=10)
    with pytest.raises(ValueError):
        sess.step("speed", 1800.0, "pedal", float("inf"), steps=10)

    dt_val = esim_py.validate_variant("navistar-dt466-epa04")
    bsfc_rows = [r for r in dt_val["rows"] if "BSFC" in r["label"]]
    assert bsfc_rows, "expected DT 466 BSFC validation rows"
    for r in bsfc_rows:
        assert 150.0 < r["published"] < 350.0, r
        assert 150.0 < r["model"] < 350.0, r

    with pytest.raises(ValueError):
        esim_py.run_scenario("not valid toml = [", str(tmp_path / "bad_scn"))


def test_it4_sim_session_uses_shared_overrides() -> None:
    """Interactive Deere IT4 `SimSession` runs the shared `esim_run::it4` controller and
    honours stuck-actuator and `k_pump` / `dpf_area_base` overrides identically to CLI runs."""
    sess_nom = esim_py.SimSession(
        "deere-4045-it4-below-130kw", 2000.0, 0.5, cold=False, duration_s=5.0
    )
    nom_sample = sess_nom.step("speed", 2000.0, "pedal", 0.6, steps=2000)
    nom_sigs = sess_nom.signals()

    sess_stuck = esim_py.SimSession(
        "deere-4045-it4-below-130kw", 2000.0, 0.5, cold=False, duration_s=5.0
    )
    sess_stuck.set_it4_overrides(egr_stuck=0.0, doc_dosing_off=True, k_pump=0.1, dpf_area_base=0.6)
    stuck_sample = sess_stuck.step("speed", 2000.0, "pedal", 0.6, steps=2000)
    stuck_sigs = sess_stuck.signals()

    assert nom_sigs["egr_valve.x"] > 0.05
    assert stuck_sigs["egr_valve.x"] < 0.02
    assert stuck_sigs["egr.mdot_kg_per_s"] < nom_sigs["egr.mdot_kg_per_s"] * 0.25
    assert stuck_sigs["tt.p_pa"] > nom_sigs["tt.p_pa"] + 1_000.0
    # k_pump scales the main engine coolant pump as well as the EGR cooler, so a degraded pump
    # raises engine coolant temperature noticeably relative to the healthy twin.
    assert stuck_sample["t_coolant_k"] > nom_sample["t_coolant_k"] + 0.1

    t3 = esim_py.SimSession("deere-4045-hf285-t3", 1800.0, 0.5, cold=False, duration_s=1.0)
    with pytest.raises(ValueError):
        t3.set_it4_overrides(egr_stuck=0.0)
