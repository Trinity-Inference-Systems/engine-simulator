"""The Deere 4045HF285 parameter build: provenance on every leaf, the committed parameter set
in step with the facts, and derived values equal to the design documents' worked numbers."""

from __future__ import annotations

import math
import tomllib
from pathlib import Path

import pytest

from esim_params.engines import deere_4045
from esim_params.engines.deere_4045 import MODEL_DIR, REFERENCE_PATH
from esim_params.facts import FactBase, FactError
from esim_params.paramset import ParamSet, load_assumptions, relabel
from srcdb.repo import find_repo

ROOT = find_repo(Path(__file__).resolve()).root


@pytest.fixture(scope="module")
def outputs() -> dict[str, ParamSet]:
    """The sets as `esim-params build` writes them: built, then relabelled by the audit
    kinds of the assumptions file."""
    built = deere_4045.build(ROOT)
    kinds = {
        aid: a.kind for aid, a in load_assumptions(ROOT / MODEL_DIR / "assumptions.toml").items()
    }
    for ps in built.values():
        if ps.meta.get("assumptions"):
            relabel(ps, kinds)
    return built


@pytest.fixture(scope="module")
def params(outputs: dict[str, ParamSet]) -> ParamSet:
    return outputs[f"{MODEL_DIR}/{deere_4045.VARIANT}.params.toml"]


def leaf(ps: ParamSet, group: str, key: str) -> float:
    v = ps.groups[group].leaves[key].value
    assert isinstance(v, float)
    return v


def test_committed_parameter_sets_match_a_fresh_build(outputs: dict[str, ParamSet]) -> None:
    """The parameter sets the kernel reads are the ones the facts and assumptions give
    today; an edited fact or assumption without a rebuild fails here."""
    for rel, ps in outputs.items():
        assert (ROOT / rel).read_text() == ps.to_toml(), rel


def test_liu_values_stay_in_the_lgpl_reference_file(outputs: dict[str, ParamSet]) -> None:
    """LiU Diesel 2 values (LGPL) appear only in the reference file, which carries the
    licence notice; the Deere parameter set names it and holds none of its values."""
    for rel, ps in outputs.items():
        cites_liu = any(
            "liu-diesel2-software-2018" in f
            for g in ps.groups.values()
            for lf in g.leaves.values()
            for f in lf.facts
        )
        assert cites_liu == (rel == REFERENCE_PATH), rel
    ref = outputs[REFERENCE_PATH].to_toml()
    assert "LGPL-3.0-or-later" in ref and "Ekberg" in ref
    deere = outputs[f"{MODEL_DIR}/{deere_4045.VARIANT}.params.toml"]
    assert deere.meta["references"] == REFERENCE_PATH


def test_every_leaf_traces_to_facts_or_assumptions(params: ParamSet) -> None:
    """Every value names its facts, assumptions or derivation, and every assumption it names
    exists in the one assumptions file; every assumption of that file is used."""
    assumptions = load_assumptions(ROOT / "data/engines/deere-4045/model/assumptions.toml")
    used: set[str] = set()
    for group in params.groups.values():
        for leaf_ in group.leaves.values():
            assert leaf_.facts or leaf_.assumptions or leaf_.derivation
            for aid in leaf_.assumptions:
                assert aid in assumptions
                used.add(aid)
    assert "assumptions_not_in_parameters" not in params.meta
    doc = tomllib.loads(params.to_toml())
    assert doc["meta"]["variant"] == "deere-4045-hf285-t3"


def test_derived_values_match_the_design_worked_numbers(params: ParamSet) -> None:
    """Friction slopes (Chen-Flynn Eq. 2.31), metal capacity, fan-blast surface
    conductance (A45) and pump power (thermal design) equal the derived values:
    the build applies the formulas the designs state."""
    assert math.isclose(leaf(params, "crank", "a_c_pa_s_per_m"), 16200.0, rel_tol=1e-6)
    assert leaf(params, "crank", "a_cc_pa_s2_per_m2") == 0.0
    assert math.isclose(leaf(params, "thermal", "c_metal_j_per_k"), 154.7e3, rel_tol=1e-3)
    assert math.isclose(leaf(params, "thermal", "g_sa_w_per_k"), 73.56, rel_tol=1e-3)
    assert math.isclose(leaf(params, "thermal", "pump_p_ref_w"), 690.0, rel_tol=1e-3)
    assert math.isclose(leaf(params, "rated", "p_im_pa"), 234800.0, rel_tol=1e-12)


def test_full_load_table_splits_calibration_and_held_out_speeds(params: ParamSet) -> None:
    """The calibration speeds are 2200, 1800, 1500 and 1200 rpm; the held-out speeds are the
    alternate 2000, 1600 and 1400 rpm and, since the fixed turbocharger is sized on the
    rated boost, 1000 rpm, which carries the smoke hypothesis (E16) as a check only."""
    g = params.groups["full_load"].leaves
    omega = g["omega_rad_per_s"].value
    cal = g["calibration"].value
    air = g["air_constraint"].value
    assert isinstance(omega, list) and isinstance(cal, list) and isinstance(air, list)
    rpm = [round(float(w) * 30.0 / math.pi) for w in omega]  # type: ignore[arg-type]
    assert [r for r, c in zip(rpm, cal, strict=True) if c == 1.0] == [2200, 1800, 1500, 1200]
    assert [r for r, c in zip(rpm, cal, strict=True) if c == 0.0] == [2000, 1600, 1400, 1000]
    assert [r for r, a in zip(rpm, air, strict=True) if a == 1.0] == [1000]


def test_engine_1_has_no_wastegate_and_the_alternative_carries_it(
    outputs: dict[str, ParamSet], params: ParamSet
) -> None:
    """The fitted turbocharger has no wastegate (fact), so the engine's set has no bypass
    or regulator; the wastegated configuration exists only as the named alternative of the
    sensitivity study, carrying unsourced hardware assumptions (`assumed`) and the orifice
    linearisation threshold (`setting`)."""
    assert "wg" not in params.groups and "wg_reg" not in params.groups
    assert "wg_area_factor" not in params.groups["turbo_base"].leaves
    alt = outputs[f"{MODEL_DIR}/{deere_4045.VARIANT}.{deere_4045.ALT_WASTEGATED}.params.toml"]
    assert set(alt.groups) == {"wg", "wg_reg", "turbo_base"}
    assert {leaf_.cls for g in alt.groups.values() for leaf_ in g.leaves.values()} == {
        "assumed",
        "setting",
    }


def test_audited_facts_replace_their_assumptions(params: ParamSet) -> None:
    """Values the audit found printed are read from the facts, converted in code: the
    reciprocating mass, the inertia of the stated flywheel and pulley options, the fan of
    the industrial rating at its drive ratio, the crank wheel of 45 teeth and a three-tooth
    gap on 48 positions, and the running threshold."""
    assert leaf(params, "ca", "m_rec_kg") == 2.687
    assert params.groups["ca"].leaves["m_rec_kg"].cls == "fact"
    assert math.isclose(leaf(params, "crank", "j_kg_m2"), 0.17777 + 0.8530596 + 0.0125)
    assert leaf(params, "thermal", "fan_p_ref_w") == 2000.0
    assert leaf(params, "thermal", "fan_drive_ratio") == 0.92
    assert math.isclose(leaf(params, "thermal", "fan_omega_ref_rad_per_s"), 2024.0 * math.pi / 30.0)
    assert leaf(params, "sensor", "crank_positions") == 48.0
    assert leaf(params, "sensor", "crank_missing") == 3.0
    assert math.isclose(leaf(params, "ecu", "running_rad_per_s"), 400.0 * math.pi / 30.0)
    assert params.groups["sensor"].leaves["supply_of_rail_map_oil_thr"].value == [1, 2, 2, 3]


def test_thermistor_inputs_stay_inside_their_limits_over_the_table(params: ParamSet) -> None:
    """With the pull-up of the Level 16 inputs (one value on every thermistor input, Q3)
    every tabulated temperature reads inside the 0.1 to 4.9 V limits, so a healthy sensor
    sets no out-of-range code; the fuel table runs down to -30 degC."""
    s = params.groups["sensor"].leaves
    lo, hi = params.groups["ecu"].leaves["thermistor_limits_volt"].value  # type: ignore[misc]
    r_up = s["r_pull_up_ohm"].value
    assert isinstance(r_up, float)
    for table in ("ect_table", "mat_table", "fuel_table"):
        t_k = s[f"{table}_t_k"].value
        r_ohm = s[f"{table}_r_ohm"].value
        assert isinstance(t_k, list) and isinstance(r_ohm, list)
        for t, r in zip(t_k, r_ohm, strict=True):
            assert isinstance(t, float) and isinstance(r, float)
            v = 5.0 * r / (r + r_up)
            assert lo < v < hi, (table, t, v)  # type: ignore[operator]


def test_sibling_data_only_where_the_design_names_it(params: ParamSet) -> None:
    """Sibling facts enter only where a design or the audit names them: the Interim Tier 4
    thermistor tables (Q1; the fuel table only as the alternative) and the rail pressure
    input limits of the Level 11 controller, which carries the same sensor part (Q6); every
    other fact reference (including the 1800 rpm = 13 kW friction calibration point) is the
    4045HF285's own."""
    facts = FactBase(ROOT / "data/engines/deere-4045/facts")
    own_refs = {f.ref() for f in facts.facts if f.variant == deere_4045.VARIANT}
    sibling_refs = {f.ref() for f in facts.facts if f.variant != deere_4045.VARIANT} - own_refs
    used = {
        (name, key)
        for name, group in params.groups.items()
        for key, leaf_ in group.leaves.items()
        if any(r in sibling_refs for r in leaf_.facts)
    }
    assert used == {
        ("sensor", "ect_table_t_k"),
        ("sensor", "ect_table_r_ohm"),
        ("sensor", "mat_table_t_k"),
        ("sensor", "mat_table_r_ohm"),
        ("sensor", "fuel_alt_table_t_k"),
        ("sensor", "fuel_alt_table_r_ohm"),
        ("ecu", "rail_limits_volt"),
    }


def test_disagreeing_facts_need_a_condition() -> None:
    """Two facts of one key that disagree (here the 13 and 22 kW friction powers belong to
    different variants, and the thermostat full-open 94 and 95 degC to different documents)
    are not silently merged."""
    facts = FactBase(ROOT / "data/engines/deere-4045/facts")
    with pytest.raises(FactError):
        facts.get("cooling.thermostat.full_open", deere_4045.VARIANT)
    assert facts.get("lube.oil_viscosity", deere_4045.VARIANT, condition="40 degC").value == 128
