"""The DT 466 EPA04 parameter build: both variant sets in step with the facts, the
calibration and held-out ratings fixed by the build, the LGPL reference values kept in
their own set, and the uncited full-load EGR fraction carried as a labelled assumption."""

from __future__ import annotations

from pathlib import Path

import pytest

from esim_params.engines import navistar_dt466
from esim_params.engines.navistar_dt466 import MODEL_DIR, VARIANT, VARIANT_245, VARIANTS
from esim_params.paramset import ParamSet, load_assumptions, relabel
from srcdb.repo import find_repo

ROOT = find_repo(Path(__file__).resolve()).root


@pytest.fixture(scope="module")
def built() -> dict[str, ParamSet]:
    """The sets as `esim-params build` writes them: built, then relabelled by the audit
    kinds of the assumptions file."""
    out = navistar_dt466.build(ROOT)
    kinds = {
        aid: a.kind for aid, a in load_assumptions(ROOT / MODEL_DIR / "assumptions.toml").items()
    }
    for ps in out.values():
        if ps.meta.get("assumptions"):
            relabel(ps, kinds)
    return out


def variant(built: dict[str, ParamSet], v: str) -> ParamSet:
    return built[f"{MODEL_DIR}/{v}.params.toml"]


def vec(ps: ParamSet, group: str, key: str) -> list[float]:
    x = ps.groups[group].leaves[key].value
    assert isinstance(x, list)
    return [float(y) for y in x]  # pyright: ignore[reportArgumentType]


@pytest.mark.parametrize("v", VARIANTS)
def test_committed_parameter_sets_match_a_fresh_build(built: dict[str, ParamSet], v: str) -> None:
    """The sets the kernel reads are the ones today's facts and assumptions give."""
    assert (ROOT / MODEL_DIR / f"{v}.params.toml").read_text() == variant(built, v).to_toml()


@pytest.mark.parametrize(
    ("v", "codes", "cal"),
    [
        (VARIANT, "12NPL, 12NPM, 12NPN, 12NPR", [1.0, 0.0, 1.0, 0.0]),
        (
            VARIANT_245,
            "12NPP, 12NPS, 12NPT, 12NPU, 12NPV, 12NPX",
            [1.0, 0.0, 1.0, 0.0, 1.0, 0.0],
        ),
    ],
)
def test_calibration_and_held_out_ratings_are_fixed_by_the_build(
    built: dict[str, ParamSet], v: str, codes: str, cal: list[float]
) -> None:
    """Alternate ratings calibrate, starting at the lowest; the others are held out, so
    their boost is a validation quantity no fit sees."""
    ps = variant(built, v)
    assert ps.meta["ratings"] == codes
    assert vec(ps, "ratings", "calibration") == cal


@pytest.mark.parametrize("v", VARIANTS)
def test_full_load_egr_fraction_is_a_labelled_assumption(
    built: dict[str, ParamSet], v: str
) -> None:
    """No source gives the full-load EGR fraction: the controller leaves trace to N32
    only, inside its stated range."""
    g = variant(built, v).groups["controller"]
    for key in ("egr_fraction_rated", "egr_fraction_peak"):
        leaf = g.leaves[key]
        assert leaf.cls == "assumed"
        assert leaf.assumptions == ("N32",)
        assert not leaf.facts
        assert 0.0 <= float(leaf.value) <= 0.25  # pyright: ignore[reportArgumentType]


@pytest.mark.parametrize("v", VARIANTS)
def test_lgpl_reference_values_stay_in_the_reference_set(
    built: dict[str, ParamSet], v: str
) -> None:
    """The LiU EGR/VGT coefficients are named by reference, never copied into a variant
    set."""
    ps = variant(built, v)
    assert "liu-tcdi-egr-vgt.params.toml" in ps.meta["references"]
    for key in ("c_f1", "c_f2"):
        assert key not in ps.groups["turb"].leaves


def test_unverified_facts_are_rejected_and_oil_cap_is_assumed(built: dict[str, ParamSet]) -> None:
    """Facts with verification = 'none' cannot enter a parameter set."""
    from esim_params.facts import FactBase, FactError

    fb = FactBase(ROOT / "data/engines/navistar-dt466/facts")
    with pytest.raises(FactError, match="unverified"):
        fb.get("lube.oil_pressure.max", VARIANT)
    for v in VARIANTS:
        leaf = variant(built, v).groups["ecm"].leaves["oil_p_cap_pa"]
        assert leaf.cls == "assumed"
        assert leaf.assumptions == ("N44",)
        assert not leaf.facts


def test_full_load_fuel_is_the_declared_certification_fuel_rate(
    built: dict[str, ParamSet],
) -> None:
    """The controller's full-load fuel is the mass rate the manufacturer declared, per
    injection: 83.0 lb/h at 2300 rpm in six cylinders is 90.94 mg, and each rating takes
    the row with its own power and peak torque (12NPN and 12NPR share 225 hp)."""
    g = variant(built, VARIANT).groups["controller"]
    q = float(g.leaves["q_rated_12npl_kg"].value)  # pyright: ignore[reportArgumentType]
    assert q == pytest.approx(83.0 * 0.45359237 / 3600.0 / (6 * 2300 / 120.0), rel=1e-12)
    assert q == pytest.approx(90.94e-6, rel=1e-4)
    npn = float(g.leaves["q_peak_12npn_kg"].value)  # pyright: ignore[reportArgumentType]
    npr = float(g.leaves["q_peak_12npr_kg"].value)  # pyright: ignore[reportArgumentType]
    assert npn == pytest.approx(52.4 * 0.45359237 / 3600.0 / 70.0, rel=1e-12)
    assert npr == pytest.approx(61.0 * 0.45359237 / 3600.0 / 70.0, rel=1e-12)
    for leaf in (g.leaves["q_rated_12npl_kg"], g.leaves["q_peak_12npr_kg"]):
        assert leaf.cls == "derived"
        assert not leaf.assumptions
        assert any("rating.certification_fuel_rate" in f for f in leaf.facts)


@pytest.mark.parametrize("v", VARIANTS)
def test_values_printed_for_the_engine_are_read_from_facts(
    built: dict[str, ParamSet], v: str
) -> None:
    """Fuel density, the ICP cranking minimum, the EGR cooler's arrangement and core
    length and the used-oil limits come from facts, with no assumption behind them; the
    longer cooler of the 245 to 300 hp ratings has 17.0/11.5 of the conductance."""
    ps = variant(built, v)
    rho = ps.groups["cyl"].leaves["rho_ref_kg_per_m3"]
    assert (rho.value, rho.assumptions) == (844.0, ())
    start = ps.groups["icp"].leaves["p_start_pa"]
    assert (start.value, start.cls, start.assumptions) == (5.0e6, "fact", ())
    hx = ps.groups["egr_hx"].leaves
    assert hx["counterflow"].value == 1.0 and "mixed_hot" not in hx
    ratio = ps.groups["egr_design"].leaves["conductance_ratio"].value
    assert ratio == pytest.approx(1.0 if v == VARIANT else 17.0 / 11.5)
    wear = built[f"{MODEL_DIR}/{v}.wear.toml"]
    oil = wear.groups["oil"].leaves
    assert oil["limit_tbn"].value == pytest.approx(3.5e-3)
    assert oil["limit_soot"].value == pytest.approx(0.04)
    assert oil["limit_nu100_m2_per_s"].value == pytest.approx(12.0e-6)
    for key in ("limit_tbn", "limit_soot", "limit_nu100_m2_per_s"):
        assert oil[key].cls == "fact"
    valve = wear.groups["valve"].leaves
    assert (valve["seat_angle_deg"].value, valve["seat_angle_exhaust_deg"].value) == (60.0, 45.0)
