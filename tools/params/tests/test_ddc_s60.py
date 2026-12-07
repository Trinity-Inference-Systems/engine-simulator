"""The Series 60 12.7 L parameter build: the committed set in step with the facts, sibling
data confined to the labelled design point, and the validation roles fixed by the build."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from esim_params.engines import ddc_s60
from esim_params.engines.ddc_s60 import MODEL_DIR, SIBLING
from esim_params.paramset import ParamSet, load_assumptions, relabel
from srcdb.repo import find_repo

ROOT = find_repo(Path(__file__).resolve()).root


@pytest.fixture(scope="module")
def params() -> ParamSet:
    """The set as `esim-params build` writes it: built, then relabelled by the audit kinds
    of the assumptions file."""
    ps = ddc_s60.build(ROOT)[f"{MODEL_DIR}/{ddc_s60.VARIANT}.params.toml"]
    kinds = {
        aid: a.kind for aid, a in load_assumptions(ROOT / MODEL_DIR / "assumptions.toml").items()
    }
    relabel(ps, kinds)
    return ps


def vec(ps: ParamSet, group: str, key: str) -> list[float]:
    v = ps.groups[group].leaves[key].value
    assert isinstance(v, list)
    return [float(x) for x in v]  # pyright: ignore[reportArgumentType]


def test_committed_parameter_set_matches_a_fresh_build(params: ParamSet) -> None:
    """The set the kernel reads is the one today's facts and assumptions give."""
    path = ROOT / MODEL_DIR / f"{ddc_s60.VARIANT}.params.toml"
    assert path.read_text() == params.to_toml()


def test_sibling_data_enters_only_the_labelled_design_point(params: ParamSet) -> None:
    """Generator-set values may inform the rated design point (D9, D11) and nothing else;
    a sibling fact anywhere else would make it an acceptance quantity in disguise. The
    compressor outlet temperature no longer comes from the sibling: the maker's map gives
    it."""
    allowed = {("rated", "vdot_air_m3_per_s"), ("rated", "q_rej_w")}
    for name, g in params.groups.items():
        for key, leaf in g.leaves.items():
            uses_sibling = any(SIBLING in f for f in leaf.facts) or any(
                "6063hv35" in f for f in leaf.facts
            )
            if uses_sibling:
                assert (name, key) in allowed, (name, key)
                assert "sibling" in leaf.derivation


def test_ratings_roles_are_fixed_before_fitting(params: ParamSet) -> None:
    """Calibration rows are exactly the points of cal_points (same speed, torque and
    fuel); the low-power group and the premium group are only reported; every other point
    is held out; 28 codes with two points each."""
    w = vec(params, "ratings", "omega_rad_per_s")
    t = vec(params, "ratings", "torque_n_m")
    group = vec(params, "ratings", "group")
    role = vec(params, "ratings", "role")
    b = vec(params, "ratings", "bsfc_kg_per_j")
    cal = set(
        zip(
            vec(params, "cal_points", "omega_rad_per_s"),
            vec(params, "cal_points", "torque_n_m"),
            vec(params, "cal_points", "bsfc_kg_per_j"),
            strict=True,
        )
    )
    assert len(w) == 56
    for wi, ti, bi, gi, ri in zip(w, t, b, group, role, strict=True):
        if gi != 1.0:
            assert ri == 2.0
        elif (wi, ti, bi) in cal:
            assert ri == 1.0
        else:
            assert ri == 0.0


def test_turbocharger_map_is_read_at_its_own_reference_conditions(params: ParamSet) -> None:
    """The maker's corrected flow refers to 545 degR (85 degF) and 13.95 psi, not to
    sea-level standard conditions, which would understate the flow by 7.9 %; the largest
    stored flow, 84.27 lb/min, is 0.6371 kg/s; the transfer factors are leaves of the set
    at 1 (the map as read), not calibrated values."""
    comp = params.groups["comp"].leaves
    assert math.isclose(float(comp["t_ref_k"].value), 302.594, abs_tol=1e-3)  # pyright: ignore[reportArgumentType]
    assert math.isclose(float(comp["p_ref_pa"].value), 96181.9, rel_tol=1e-5)  # pyright: ignore[reportArgumentType]
    assert math.isclose(float(comp["w_corr_max_kg_per_s"].value), 0.63707, rel_tol=1e-4)  # pyright: ignore[reportArgumentType]
    turb = params.groups["turb"].leaves
    for leaf, aid in (
        (comp["s_w"], "D16"),
        (comp["s_pi"], "D17"),
        (comp["s_eta"], "D10"),
        (turb["s_w_t"], "D18"),
    ):
        assert leaf.value == 1.0
        assert leaf.assumptions == (aid,)
        assert leaf.cls == "estimated"


def test_turbocharger_fit_stays_close_to_the_stored_chart() -> None:
    """The fitted compressor and turbine models follow the stored chart points: speed
    lines within 1 % rms of the map's span, efficiency within 2 points rms, turbine flow
    within 1.5 % rms; and a point in the middle of the 78 % island reads 78 % within 3
    points."""
    fit = ddc_s60._turbo_fit(ddc_s60.Builder(ROOT))  # pyright: ignore[reportPrivateUsage]
    assert fit.err_distance[0] < 0.01
    assert fit.err_efficiency[0] < 0.02
    assert fit.err_turbine[0] < 0.015
    lb_per_min = 0.45359237 / 60.0
    eta, n = fit.efficiency(58.0 * lb_per_min, 2.6)
    assert abs(eta - 0.78) < 0.03
    assert 0.75 < n < 0.85


def test_published_values_replace_the_assumptions_the_audit_closed(params: ParamSet) -> None:
    """Rod length, timing wheel pulses and coolant concentration come from facts: 269.3 mm
    (not the assumed 258 mm), 36 pulses per revolution, 50 % antifreeze by volume as
    52.7 % by mass; the overspeed limit is the printed 2310 rpm and the no-load speed
    2225 rpm."""
    rod = params.groups["cyl"].leaves["rod_m"]
    assert math.isclose(float(rod.value), 0.2693, abs_tol=1e-9)  # pyright: ignore[reportArgumentType]
    assert rod.cls == "derived" and len(rod.facts) == 2
    teeth = params.groups["ddec"].leaves["trs_teeth"]
    assert teeth.value == 36.0 and teeth.cls == "fact"
    assert params.groups["thermal"].leaves["glycol_mass_percent"].value == 52.7
    rpm = 30.0 / math.pi
    overspeed = float(params.groups["ddec"].leaves["overspeed_rad_per_s"].value)  # pyright: ignore[reportArgumentType]
    high_idle = float(params.groups["crank"].leaves["omega_high_idle_rad_per_s"].value)  # pyright: ignore[reportArgumentType]
    assert math.isclose(overspeed * rpm, 2310.0, abs_tol=0.5)
    assert math.isclose(high_idle * rpm, 2225.0, abs_tol=0.01)


def test_reference_rating_converts_to_si(params: ParamSet) -> None:
    """The M915A3 rating: 430 hp at 2100 rpm is 1458.1 N m; 1450 lb-ft at 1200 rpm is
    1965.9 N m at 189.8 g/kWh from 103.4 lb/h."""
    t = vec(params, "full_load", "torque_n_m")
    b = vec(params, "full_load", "bsfc_kg_per_j")
    assert math.isclose(t[0], 1458.09, rel_tol=1e-5)
    assert math.isclose(t[1], 1965.936, rel_tol=1e-6)
    assert math.isclose(b[1] * 3.6e9, 189.85, rel_tol=1e-3)


def test_code_table_matches_the_published_code_list() -> None:
    """Every code the controller model implements carries the flash code and text of the
    DDEC III/IV code list fact, so PID 194, PID 196 and the flash codes say what DDC
    prints."""
    import tomllib

    from esim_params.facts import FactBase

    facts = FactBase(ROOT / "data/engines/ddc-s60/facts")
    # Army TM 9-2320-302-20 prints "d004 0" verbatim for s004 0 (noted in facts/ecu.toml).
    published = {
        ("s004 0" if str(r[0]) == "d004 0" else str(r[0])): (str(r[1]), str(r[2]))
        for f in facts.facts
        if f.key == "ecu.dtc_list" and f.variant == ddc_s60.VARIANT
        for r in f.value
    }
    with (ROOT / MODEL_DIR / f"{ddc_s60.VARIANT}.codes.toml").open("rb") as fh:
        codes = tomllib.load(fh)["code"]
    assert len(codes) >= 20
    for c in codes:
        assert published[c["code"]] == (str(c["flash"]), c["text"]), c["code"]
