"""The Deere 4045 Interim Tier 4 (PWX) parameter build: committed parameter set matches
a fresh build from facts and assumptions, and the audit's narrowing of what the variant
borrows from engine 1."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from esim_params.engines import deere_4045_it4
from esim_params.engines.deere_4045 import MODEL_DIR
from esim_params.paramset import ParamSet, load_assumptions, relabel
from srcdb.repo import find_repo

ROOT = find_repo(Path(__file__).resolve()).root


@pytest.fixture(scope="module")
def outputs() -> dict[str, ParamSet]:
    """The sets as `esim-params build` writes them: built, then relabelled by the audit
    kinds of the two assumptions files."""
    built = deere_4045_it4.build(ROOT)
    kinds = {
        aid: a.kind
        for name in ("assumptions.toml", "it4-assumptions.toml")
        for aid, a in load_assumptions(ROOT / MODEL_DIR / name).items()
    }
    for ps in built.values():
        relabel(ps, kinds)
    return built


def test_committed_it4_parameter_set_matches_a_fresh_build(outputs: dict[str, ParamSet]) -> None:
    """The IT4 parameter set stays in sync with its facts and assumptions."""
    for rel, ps in outputs.items():
        assert (ROOT / rel).read_text() == ps.to_toml()


def test_it4_carries_its_own_wastegate_and_mass(outputs: dict[str, ParamSet]) -> None:
    """Engine 1 has no wastegate, so the IT4 variant's bypass, actuator span and opening
    pressure come from its own facts and assumptions (I25, I26, CTM114619 000102.16); its
    reciprocating mass is its own printed fact, not a borrowed value."""
    ps = outputs[f"{MODEL_DIR}/{deere_4045_it4.VARIANT}.params.toml"]
    assert ps.groups["wg_reg"].leaves["p_span_pa"].assumptions == ("I26",)
    assert ps.groups["wg_reg"].leaves["p_crack_pa"].value == pytest.approx(149_000.0)
    assert ps.groups["wg_reg"].leaves["p_crack_pa"].assumptions == ("I25", "I26")
    assert ps.groups["turbo_base"].leaves["wg_area_factor"].assumptions == ("I25",)
    assert ps.groups["turbo_base"].leaves["w_kg_per_s"].value == pytest.approx(0.434)
    assert ps.groups["turbo_base"].leaves["w_kg_per_s"].assumptions == ("I27",)
    assert ps.groups["egr_design"].leaves["fraction_rated"].value == pytest.approx(0.20)
    assert ps.groups["rated"].leaves["p_mot_sibling_w"].value == pytest.approx(22_000.0)
    assert "omega_mot_sibling_rad_per_s" not in ps.groups["rated"].leaves
    mass = ps.groups["ca"].leaves["m_rec_kg"]
    assert mass.cls == "fact" and mass.value == 2.687 and "I1" not in mass.assumptions


def test_it4_valve_events_come_from_the_four_valve_sibling(outputs: dict[str, ParamSet]) -> None:
    """Valve head diameters and lifts come from CTM114619 p.1930 scaled by sqrt(2) for the
    exact equivalent single valve of a 4-valve pair (no I1); digitised lift profiles, timing
    angles and the throat-to-head converted exhaust discharge coefficient come from the
    4-valve sibling (I1)."""
    ca = outputs[f"{MODEL_DIR}/{deere_4045_it4.VARIANT}.params.toml"].groups["ca"].leaves
    r2 = math.sqrt(2.0)
    assert ca["d_iv_m"].value == pytest.approx(r2 * 36.50e-3)
    assert ca["d_ev_m"].value == pytest.approx(r2 * 35.50e-3)
    assert ca["l_iv_m"].value == pytest.approx(r2 * 9.57e-3)
    assert ca["l_ev_m"].value == pytest.approx(r2 * 9.98e-3)
    assert all("I1" not in ca[k].assumptions for k in ("d_iv_m", "d_ev_m", "l_iv_m", "l_ev_m"))
    assert ca["ivo_deg"].value == pytest.approx(324.66)
    assert ca["ivc_deg"].value == pytest.approx(584.66)
    iv_shape = ca["iv_lift_shape"].value
    ev_shape = ca["ev_lift_shape"].value
    assert isinstance(iv_shape, list) and len(iv_shape) == 65
    assert isinstance(ev_shape, list) and len(ev_shape) == 65
    assert ca["cd_ev"].value == pytest.approx(0.6373, rel=1e-3)
    assert all(
        "I1" in ca[k].assumptions
        for k in ("ivo_deg", "evc_deg", "iv_lift_shape", "ev_lift_shape", "cd_ev")
    )


def test_it4_nox_per_fuel_follows_the_certified_levels(outputs: dict[str, ParamSet]) -> None:
    """Engine-out NOx per fuel is derived from the family's certified NOx and CO2 (no NOx
    aftertreatment): 9.6 g per kg of fuel, not the 14 g/kg assumed before the audit."""
    at = outputs[f"{MODEL_DIR}/{deere_4045_it4.VARIANT}.aftertreatment.toml"]
    leaf = at.groups["soot"].leaves["nox_per_fuel"]
    assert leaf.cls == "derived" and leaf.value == 0.0096


def test_it4_uses_its_own_verified_thermal_oil_ecu_and_sensor_facts(
    outputs: dict[str, ParamSet],
) -> None:
    """IT4 must never silently discard its own verified facts in favour of Tier 3 values:
    thermostat (85/97 degC), rated oil pressure (327 kPa), CTM114619 coolant derates
    (114/116 degC), and CTM114619 ECT/MAT/fuel thermistor tables."""
    from esim_params.facts import FactBase

    ps = outputs[f"{MODEL_DIR}/{deere_4045_it4.VARIANT}.params.toml"]
    th = ps.groups["thermal"].leaves
    assert th["t_open_k"].value == pytest.approx(358.15)
    assert th["t_open_k"].cls == "fact" and "I1" not in th["t_open_k"].assumptions
    assert th["t_full_k"].value == pytest.approx(370.15)
    assert th["t_full_k"].cls == "fact" and "I1" not in th["t_full_k"].assumptions

    sens = ps.groups["sensor"].leaves
    assert sens["oil_p_ref_pa"].value == pytest.approx(327_000.0)
    assert "I1" not in sens["oil_p_ref_pa"].assumptions
    for prefix in ("ect_table", "mat_table", "fuel_table"):
        for suffix in ("t_k", "r_ohm"):
            lf = sens[f"{prefix}_{suffix}"]
            assert lf.cls == "fact"
            assert not lf.assumptions
            assert any("ctm114619" in ref for ref in lf.facts)
    assert "fuel_alt_table_t_k" not in sens

    ecu = ps.groups["ecu"].leaves
    assert ecu["derate_coolant_16"].cls == "fact"
    assert "I1" not in ecu["derate_coolant_16"].assumptions
    assert ecu["derate_coolant_00"].cls == "fact"
    assert "I1" not in ecu["derate_coolant_00"].assumptions
    assert ecu["coolant_k"].value == pytest.approx([383.15, 387.15, 389.15])

    # Guard against future regressions: no I1-borrowed leaf may cite a fact key that has a
    # verified own IT4 fact (except explicitly allowlisted engineering overrides).
    fb = FactBase(ROOT / "data/engines/deere-4045/facts")
    own_keys = {
        f.key for f in fb.facts if f.variant == deere_4045_it4.VARIANT and f.verification != "none"
    }
    allowlisted = {
        "rating.friction_power",  # 4045HFC92 33 kW exceeds Willans line; intentional I1 twin
    }
    for gname, g in ps.groups.items():
        for lname, lf in g.leaves.items():
            if "I1" not in lf.assumptions:
                continue
            for ref in lf.facts:
                key = ref.split(" [", 1)[0]
                if key in own_keys and key not in allowlisted and not deere_4045_it4._own(ref):
                    pytest.fail(
                        f"{gname}.{lname} borrows Tier 3 fact {ref!r} even though IT4 has own "
                        f"verified fact(s) for {key!r}"
                    )


def test_params_edge_cases_and_escaping(tmp_path: Path) -> None:
    """FactBase rejects mismatched pressure_ref/units, _string escapes control chars,
    numeric_vec rejects booleans, _interp_table clamps low and rejects duplicate knots,
    and NozzleFlow.psi returns finite 0.0 for pi_t >= 1.0."""
    import tomllib

    from esim_params.engines.ddc_s60_turbo import NozzleFlow
    from esim_params.facts import FactBase, FactError
    from esim_params.paramset import Leaf, ParamError, numeric_vec

    # 1. FactBase.get() rejects identical value/unit with conflicting pressure_ref
    (tmp_path / "p.toml").write_text(
        '[[fact]]\nkey = "k"\nvariant = "v"\nvalue = 100\nunit = "kPa"\n'
        'pressure_ref = "gauge"\nsource = "s1"\nverification = "quote"\n'
        '[[fact]]\nkey = "k"\nvariant = "v"\nvalue = 100\nunit = "kPa"\n'
        'pressure_ref = "absolute"\nsource = "s2"\nverification = "quote"\n',
        encoding="utf-8",
    )
    fb = FactBase(tmp_path)
    with pytest.raises(FactError, match="disagree"):
        fb.get("k", "v")

    # 2. ParamSet.to_toml() escapes newlines/tabs cleanly into valid TOML
    ps = ParamSet(meta={"variant": "test"})
    ps.group("g", "t").leaves["x"] = Leaf(
        1.0, "1", "derived", derivation='line1\nline2\t"quoted"', note="a\rb"
    )
    parsed = tomllib.loads(ps.to_toml())
    assert parsed["groups"]["g"]["x"]["derivation"] == 'line1\nline2\t"quoted"'
    assert parsed["groups"]["g"]["x"]["note"] == "a\rb"

    # 3. numeric_vec rejects booleans and non-numeric items
    with pytest.raises(ParamError):
        numeric_vec([1.0, True], "x")
    with pytest.raises(ParamError):
        numeric_vec([1.0, "bad"], "x")

    # 4. _interp_table clamps low to first knot (not last!) and rejects non-increasing knots
    rows = [[0.1, 0.2], [0.4, 0.8]]
    assert deere_4045_it4._interp_table(rows, 0.0) == pytest.approx(0.2)
    assert deere_4045_it4._interp_table(rows, 0.25) == pytest.approx(0.5)
    assert deere_4045_it4._interp_table(rows, 1.0) == pytest.approx(0.8)
    with pytest.raises(ValueError, match="strictly increasing"):
        deere_4045_it4._interp_table([[0.1, 0.2], [0.1, 0.3]], 0.1)

    # 5. NozzleFlow.psi never returns a complex number for pi_t >= 1.0
    nf = NozzleFlow(c00=1e-5, k1=1.5, k2=0.5)
    assert nf.psi(1.0) == 0.0
    assert nf.psi(1.5) == 0.0
    assert isinstance(nf.psi(1.5), float)
