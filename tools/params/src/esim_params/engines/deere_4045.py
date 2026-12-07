"""Parameter build of engine 1, John Deere PowerTech E 4045HF285 (`deere-4045-hf285-t3`).

Facts and labelled assumptions become SI leaves with provenance. Quantities that need the
kernel's own equations (gas and coolant properties, orifice inversion, exchanger design
points, turbocharger map scaling) and the calibrated quantities are not computed here: the
calibration (`esim-calibrate`, crate `esim-bench`) writes them into the calibration overlay
with their own provenance. The groups the kernel builds components from follow the topology
`data/engines/deere-4045/model/deere-4045-hf285-t3.plant.toml`; the `conditions`, `rated`,
`full_load`, `*_design`, `turbo_base`, `controller` and `dyno` groups are inputs of the
calibration, the controller and the test bench; `sensor` and `ecu` those of the sensor
chains and the controller's input processing and diagnostics (sensors design, Section 12).
"""

from __future__ import annotations

import json
import math
import re
import tomllib
from pathlib import Path
from typing import Any

from ..facts import Fact, FactBase, FactError
from ..paramset import Assumption, Group, Leaf, ParamSet, load_assumptions
from ..units import to_si

VARIANT = "deere-4045-hf285-t3"
SIBLING_IT4 = "deere-4045-it4-below-130kw"
LIU_SOURCE = "liu-diesel2-software-2018"
LIU_FILE = "crates/esim-liu/tests/fixtures/ice_param.json"

# Specific heat of grey cast iron (J/(kg K)) of the thermal design's capacities (A19, A23)
# [lienhard-2024-a-heat-transfer-textbook-6e p.753 Table A.1].
C_CAST_IRON_J_PER_KG_K = 420.0
# Density of water at 15.5 degC (kg/m3), the reference of specific gravity (cylinder design,
# Fuel table).
RHO_WATER_REF_KG_PER_M3 = 999.0

# Configuration of the modelled unit. The documents print the value of every option
# (facts); which oil pan, flywheel and crankshaft pulley a given 4045HF285 of the 86 kW
# rating carries is settled by no document, so the choice is stated here by option code.
OIL_PAN_OPTION = "1903"
FLYWHEEL_OPTION = "1503"
PULLEY_OPTION = "1333"
# The fan Deere pairs with the industrial ratings, at the drive ratio whose power the
# audit adopts (condition of the fact `cooling.fan.power`).
FAN_CONDITION = "fan drive ratio 0.92"
# Sibling controller whose manual prints input limits for the same sensor parts.
SIBLING_L11 = "deere-4045-level11-t2"
DENSO_SOURCE = "denso-tg00400010e-hp3-l200-triton-service-manual-2005"
DENSO_FILE = f"data/reference/{DENSO_SOURCE}/sensor-characteristics.toml"


def option_row(f: Fact, option: str) -> list[Any]:
    """The row of an option table fact (`option code, ..., value`) for one option code."""
    rows = [r for r in f.value if r[0] == option]
    if len(rows) != 1:
        raise FactError(f"{f.ref()}: {len(rows)} rows for option {option}")
    return rows[0]


class Builder:
    """Collects leaves with provenance; facts and assumptions are looked up by key and id."""

    variant: str = VARIANT

    def __init__(self, repo_root: Path) -> None:
        self.root = repo_root
        model_dir = repo_root / "data" / "engines" / "deere-4045" / "model"
        self.facts = FactBase(repo_root / "data" / "engines" / "deere-4045" / "facts")
        self.assumptions = load_assumptions(model_dir / "assumptions.toml")
        with (repo_root / LIU_FILE).open(encoding="utf-8") as f:
            self.liu: dict[str, Any] = json.load(f)
        self.used: set[str] = set()
        baro = self.fact("rating.test_barometer")
        assert baro.unit is not None
        self.p_baro_pa = to_si(baro.number(), baro.unit, baro.pressure_ref)[0]

    # ---- lookups -------------------------------------------------------------------

    def fact(self, key: str, condition: str | None = None, variant: str = VARIANT) -> Fact:
        return self.facts.get(key, variant, condition=condition)

    def thermostat_start_open(self) -> Fact:
        return self.facts.get("cooling.thermostat.start_open", VARIANT, exact_condition="")

    def thermostat_full_open(self) -> Fact:
        return self.facts.get(
            "cooling.thermostat.full_open",
            VARIANT,
            predicate=lambda f: f.source.startswith("deere-4045hf285-performance-curve"),
        )

    def oil_pressure_ref(self) -> Fact:
        return self.fact("lube.oil_pressure", condition="tolerance")

    def coolant_derate_16(self) -> Fact:
        return self.fact("ecu.derate.coolant_temp", condition="000110.16 at 111")

    def coolant_derate_00(self) -> Fact:
        return self.fact("ecu.derate.coolant_temp", condition="000110.00 at 113")

    def si(self, fact: Fact) -> float:
        """A scalar fact in SI; gauge pressures refer to the test barometer."""
        assert fact.unit is not None
        value, _ = to_si(fact.number(), fact.unit, fact.pressure_ref, self.p_baro_pa)
        return value

    def a(self, aid: str) -> Assumption:
        self.used.add(aid)
        return self.assumptions[aid]

    def a_num(self, aid: str, index: int | None = None) -> float:
        v = self.a(aid).value
        if index is None:
            assert isinstance(v, float | int)
            return float(v)
        assert isinstance(v, list)
        x = v[index]
        assert isinstance(x, float | int)
        return float(x)

    def liu_value(self, path: str) -> Any:
        node: Any = self.liu
        for part in path.split("."):
            node = node[part]
        return node

    # ---- leaf constructors -----------------------------------------------------------

    def fact_leaf(self, fact: Fact, note: str = "") -> Leaf:
        assert fact.unit is not None
        value, unit = to_si(fact.number(), fact.unit, fact.pressure_ref, self.p_baro_pa)
        return Leaf(value, unit, "fact", facts=(fact.ref(),), note=note)

    def liu_leaf(self, path: str, scale: float = 1.0, unit: str = "1", note: str = "") -> Leaf:
        raw = self.liu_value(path)
        value = [scale * float(x) for x in raw] if isinstance(raw, list) else scale * float(raw)
        ref = f"{LIU_FILE}:{path} [{LIU_SOURCE}]"
        return Leaf(value, unit, "fact", facts=(ref,), note=note)

    def assumed(self, aid: str, value: float | list[float], unit: str, note: str = "") -> Leaf:
        self.a(aid)
        return Leaf(value, unit, "assumed", assumptions=(aid,), note=note)

    def derived(
        self,
        value: float | list[float] | list[list[float]],
        unit: str,
        derivation: str,
        facts: tuple[Fact, ...] = (),
        assumptions: tuple[str, ...] = (),
    ) -> Leaf:
        for aid in assumptions:
            self.a(aid)
        return Leaf(
            value,
            unit,
            "derived",
            facts=tuple(dict.fromkeys(f.ref() for f in facts)),
            assumptions=assumptions,
            derivation=derivation,
        )


def _midpoint(b: Builder, key: str) -> tuple[float, tuple[Fact, Fact]]:
    lo, hi = b.fact(key + ".min"), b.fact(key + ".max")
    return 0.5 * (b.si(lo) + b.si(hi)), (lo, hi)


MODEL_DIR = "data/engines/deere-4045/model"
REFERENCE_PATH = "data/reference/liu-diesel2/liu-diesel2.params.toml"

LGPL_HEADER = """\
LiU Diesel 2 turbocharger base maps and cylinder gamma coefficients, in SI, as groups
that merge into an engine parameter set (the engine's parameter set names this file in
meta.references). The values are those of the LiU Diesel 2 parameter file
(record liu-diesel2-software-2018), unit-converted only.

LiU Diesel 2 is Copyright 2018 Kristoffer Ekberg, Viktor Leek and Lars Eriksson; its
compressor model is LiU_CPgui, Copyright 2017 Xavier Llamas. These values are
distributed under the GNU Lesser General Public License, version 3 or later
(LGPL-3.0-or-later), as the model release is; they are kept apart from the engine
parameter sets, which carry only scale factors and their provenance.

Generated by `uv run esim-params build deere-4045-hf285-t3`; do not edit."""


# The wastegated alternative of the sensitivity study (E17): groups that merge into the
# parameter set together with the alternative topology.
ALT_WASTEGATED = "alt-wastegated"


def build(repo_root: Path) -> dict[str, ParamSet]:
    """The parameter set of `deere-4045-hf285-t3`, the LiU reference set it merges, the
    wastegated alternative of the sensitivity study and the degradation set, by
    repository-relative output path."""
    b = Builder(repo_root)
    ps = ParamSet(
        meta={
            "variant": VARIANT,
            "facts_digest": b.facts.digest(),
            "builder": "esim_params 0.1.0",
            "assumptions": f"{MODEL_DIR}/assumptions.toml",
            "references": REFERENCE_PATH,
        }
    )
    ref = ParamSet(
        meta={
            "source": LIU_SOURCE,
            "license": "LGPL-3.0-or-later",
            "builder": "esim_params 0.1.0",
        },
        header=LGPL_HEADER,
    )
    _gas(b, ps.group("gas", "gas"))
    _conditions(b, ps.group("conditions", "conditions"))
    _rated(b, ps.group("rated", "targets"))
    _full_load(b, ps.group("full_load", "table"))
    _volumes(b, ps)
    _orifices(b, ps)
    _cac(b, ps.group("cac_hx", "heat_exchanger"), ps.group("cac_design", "design"))
    _wall(b, ps.group("wall_em", "wall"), ps.group("manifold_design", "design"))
    _turbo(b, ps, ref)
    _cylinders(b, ps.group("cyl", "cylinders"), ref.group("cyl", "cylinders"))
    _crank(b, ps.group("crank", "crank"))
    _crank_angle(b, ps.group("ca", "crank_angle"))
    _thermal(b, ps.group("thermal", "thermal"), ps.group("thermal_design", "design"))
    _controller(b, ps.group("controller", "controller"))
    _dyno(b, ps.group("dyno", "dyno"))
    _sensor(b, ps.group("sensor", "sensor"))
    _ecu(b, ps.group("ecu", "ecu"))
    # The degradation and maintenance set shares the builder, so its assumptions count as
    # used (imported here: it builds on this module's builder).
    from .deere_4045_wear import WEAR_PATH, build_wear

    wear = build_wear(b, b.facts.digest())
    alt = _wastegated_alternative(b)
    unused = sorted(set(b.assumptions) - b.used)
    if unused:
        ps.meta["assumptions_not_in_parameters"] = ", ".join(unused)
    return {
        f"{MODEL_DIR}/{VARIANT}.params.toml": ps,
        REFERENCE_PATH: ref,
        f"{MODEL_DIR}/{VARIANT}.{ALT_WASTEGATED}.params.toml": alt,
        WEAR_PATH: wear,
    }


def _wastegated_alternative(b: Builder) -> ParamSet:
    """The groups of the wastegated alternative (E17): a bypass and its regulator. The
    fitted engine has no wastegate (fact `air.turbocharger.wastegate.present`); the
    sensitivity study merges these groups and the alternative topology to show what the
    pre-audit configuration would give."""
    alt = ParamSet(
        meta={
            "variant": VARIANT,
            "alternative": ALT_WASTEGATED,
            "builder": "esim_params 0.1.0",
            "assumptions": f"{MODEL_DIR}/assumptions.toml",
        }
    )
    _wastegate(b, alt, "E17", b.a_num("E17", 0), b.a_num("E17", 1), "E17")
    return alt


def _wastegate(
    b: Builder, ps: ParamSet, area_aid: str, area_factor: float, span_pa: float, span_aid: str
) -> None:
    """A wastegate from the exhaust manifold to the turbine outlet with its pneumatic
    regulator: the scaled LiU bypass area times `area_factor`, actuator span `span_pa`."""
    wg = ps.group("wg", "orifice")
    wg.leaves["cd"] = b.assumed(area_aid, 1.0, "1", note="LiU's wastegate C_d")
    wg.leaves["pi_lin"] = b.assumed("E6", b.a_num("E6"), "1")
    reg = ps.group("wg_reg", "regulator")
    reg.leaves["p_span_pa"] = b.assumed(span_aid, span_pa, "Pa")
    base = ps.groups.get("turbo_base") or ps.group("turbo_base", "design")
    base.leaves["wg_area_factor"] = b.assumed(
        area_aid, area_factor, "1", note="factor on the scaled LiU wastegate area"
    )


def _gas(b: Builder, g: Group) -> None:
    g.leaves["fuel_h_per_c"] = b.assumed("K1", b.a_num("K1"), "1")
    g.leaves["fuel_o_per_c"] = b.assumed("K1", 0.0, "1", note="no oxygen in the fuel")


def _conditions(b: Builder, g: Group) -> None:
    g.leaves["p_amb_pa"] = b.fact_leaf(b.fact("rating.test_barometer"))
    g.leaves["t_amb_k"] = b.fact_leaf(b.fact("rating.test_air_temp"))
    g.leaves["dp_intake_pa"] = b.fact_leaf(b.fact("rating.test_intake_restriction"))
    g.leaves["dp_exhaust_pa"] = b.fact_leaf(b.fact("rating.test_exhaust_backpressure"))
    g.leaves["t_fuel_k"] = b.fact_leaf(b.fact("rating.test_fuel_temp"))


def _rated(b: Builder, g: Group) -> None:
    rated = "rating 86 kW (115 hp) gross at 2200 rpm"
    g.leaves["omega_rad_per_s"] = b.fact_leaf(b.fact("rating.rated_speed"))
    g.leaves["power_w"] = b.fact_leaf(b.fact("rating.power", condition="gross power"))
    g.leaves["vdot_air_m3_per_s"] = b.fact_leaf(
        b.fact("air.intake_flow"),
        note="actual volume flow at the sheet's standard conditions, 25 degC and 99 kPa "
        "(fact air.engine_air_flow.definition)",
    )
    g.leaves["p_im_pa"] = b.fact_leaf(
        b.fact("air.intake_manifold_pressure", condition=rated),
        note="gauge value referred to the test barometer rating.test_barometer",
    )
    g.leaves["p_im_min_pa"] = b.fact_leaf(b.fact("air.intake_manifold_pressure.min"))
    g.leaves["p_im_max_pa"] = b.fact_leaf(b.fact("air.intake_manifold_pressure.max"))
    g.leaves["t_co_k"] = b.fact_leaf(b.fact("air.compressor_outlet_temp"))
    g.leaves["dp_cac_pa"] = b.fact_leaf(
        b.fact("air.cac.pressure_drop.max"), note="used as the rated drop (A9)"
    )
    b.a("A9")
    g.leaves["t_cac_out_max_k"] = b.fact_leaf(
        b.fact("air.cac.outlet_temp.max", condition="25 degC ambient"),
        note="at 25 degC ambient; reported against the model's cooler outlet",
    )
    g.leaves["q_rej_w"] = b.fact_leaf(b.fact("cooling.heat_rejection"))
    g.leaves["q_cac_w"] = b.fact_leaf(b.fact("cooling.cac_heat_rejection"))
    g.leaves["t_exh_k"] = b.fact_leaf(b.fact("air.exhaust_temp"), note="held out: validation only")
    g.leaves["vdot_exh_m3_per_s"] = b.fact_leaf(
        b.fact("air.exhaust_flow"), note="held out: validation only"
    )
    b.a("A40")
    g.leaves["p_fric_w"] = b.fact_leaf(
        b.fact("rating.friction_power", condition="2200"),
        note="4045HF285, without the fan and with nothing connected "
        "(fact rating.friction_power.definition; hot motoring assumed, A40); held out: "
        "validation only",
    )
    f_mot_1800 = b.fact("rating.friction_power", condition="1800", variant=VARIANT)
    g.leaves["p_mot_sibling_w"] = b.fact_leaf(
        f_mot_1800,
        note=(
            "4045HF285 at 1800 rpm: calibrates the friction constant a0; "
            "2200 rpm (22 kW) stays held out"
        ),
    )
    g.leaves["omega_mot_sibling_rad_per_s"] = b.derived(
        to_si(1800.0, "rpm")[0],
        "rad/s",
        "speed of the 1800 rpm 4045HF285 friction-power calibration point (condition)",
        facts=(f_mot_1800,),
    )
    g.leaves["mdot_fuel_kg_per_s"] = b.fact_leaf(b.fact("fuel.consumption"))
    g.leaves["air_fuel_ratio"] = b.fact_leaf(b.fact("air.air_fuel_ratio"))
    g.leaves["t_top_tank_max_k"] = b.fact_leaf(b.fact("cooling.coolant_temp.max"))
    band = b.fact("cooling.coolant_temp", condition="normal operating range")
    assert band.unit is not None and isinstance(band.value, list)
    g.leaves["t_coolant_range_k"] = Leaf(
        [to_si(float(v), band.unit)[0] for v in band.value],
        "K",
        "fact",
        facts=(band.ref(),),
        note="validation only: the rated coolant temperature is compared with this range",
    )
    g.leaves["t_air_to_boil_k"] = b.fact_leaf(b.fact("cooling.air_to_boil.min"))
    g.leaves["vdot_coolant_m3_per_s"] = b.fact_leaf(b.fact("cooling.coolant_flow"))


def _full_load(b: Builder, g: Group) -> None:
    f = b.fact("rating.full_load_curve")
    speed = [to_si(float(v), f.column_unit("speed"))[0] for v in f.column("speed")]
    torque = [to_si(float(v), f.column_unit("torque_nm"))[0] for v in f.column("torque_nm")]
    bsfc = [to_si(float(v), f.column_unit("bsfc_g_per_kwh"))[0] for v in f.column("bsfc_g_per_kwh")]
    g.leaves["omega_rad_per_s"] = Leaf(speed, "rad/s", "fact", facts=(f.ref(),))
    g.leaves["torque_n_m"] = Leaf(torque, "N m", "fact", facts=(f.ref(),))
    g.leaves["bsfc_kg_per_j"] = Leaf(bsfc, "kg/J", "fact", facts=(f.ref(),))
    # Calibration and held-out speeds (docs/validation.md): alternate points, starting at
    # rated: 2200, 1800, 1500, 1200 rpm calibrate; 2000, 1600, 1400 and 1000 rpm are held
    # out. The fixed turbocharger is sized on the rated boost; the 1000 rpm point carries
    # the smoke hypothesis (E16) as a check only.
    rpm = [float(v) for v in f.column("speed")]
    cal = [1.0 if r in (2200.0, 1800.0, 1500.0, 1200.0) else 0.0 for r in rpm]
    g.leaves["calibration"] = b.derived(
        cal,
        "1",
        "1 for the calibration speeds 2200, 1800, 1500, 1200 rpm, 0 for the held-out "
        "speeds 2000, 1600, 1400 and 1000 rpm (docs/validation.md, cylinder design)",
        facts=(f,),
    )
    # The smoke hypothesis (E16): where the published fuel is compared with the
    # controller's smoke-limited fuel. It sizes the turbine only in a parameter set with
    # a wastegate whose opening is fitted (the alternative E17).
    w_air = b.a_num("E16")
    g.leaves["air_constraint"] = b.derived(
        [1.0 if math.isclose(w, w_air, rel_tol=1e-9) else 0.0 for w in speed],
        "1",
        "1 at the speed of the smoke hypothesis, 1000 rpm (E16), 0 elsewhere",
        facts=(f,),
        assumptions=("E16",),
    )


def _volumes(b: Builder, ps: ParamSet) -> None:
    for i, name in enumerate(["ci", "co", "im", "em", "to"]):
        g = ps.group(f"vol_{name}", "volume")
        g.leaves["v_m3"] = b.assumed("P1", b.a_num("P1", i), "m3")


def _orifices(b: Builder, ps: ParamSet) -> None:
    for name in ["air_filter", "cac", "exhaust"]:
        g = ps.group(name, "orifice")
        g.leaves["cd"] = b.assumed("E5", b.a_num("E5"), "1")
        g.leaves["pi_lin"] = b.assumed("E6", b.a_num("E6"), "1")


def _cac(b: Builder, hx: Group, design: Group) -> None:
    hx.leaves["mixed_hot"] = b.assumed(
        "A3", b.a_num("A3"), "1", note="0: crossflow with the cooling air (cold side) mixed"
    )
    hx.leaves["beta_hot"] = b.assumed("A6", b.a_num("A6", 0), "1")
    hx.leaves["n_hot"] = b.assumed("A4", b.a_num("A4"), "1")
    hx.leaves["n_cold"] = b.assumed("A4", b.a_num("A4"), "1")
    design.leaves["cooling_air_dt_k"] = b.assumed("A2", b.a_num("A2"), "K")


def _wall(b: Builder, wall: Group, design: Group) -> None:
    d, length, area = (b.a_num("A19", i) for i in range(3))
    mass = b.fact("air.exhaust_manifold.mass")
    wall.leaves["c_j_per_k"] = b.derived(
        b.si(mass) * C_CAST_IRON_J_PER_KG_K,
        "J/K",
        "casting mass x 420 J/(kg K), cast iron (thermal design, Wall node)",
        facts=(mass,),
    )
    h_nat = b.a_num("A21")
    wall.leaves["ha_out_w_per_k"] = b.derived(
        h_nat * area,
        "W/K",
        "natural convection coefficient x outer area",
        assumptions=("A21", "A19"),
    )
    wall.leaves["emissivity"] = b.assumed("A20", b.a_num("A20"), "1")
    wall.leaves["area_out_m2"] = b.assumed("A19", area, "m2")
    wall.leaves["exponent"] = b.derived(
        0.8,
        "1",
        "turbulent pipe flow, Nu proportional to Re^0.8, thermal design (W1)",
    )
    design.leaves["d_m"] = b.assumed("A19", d, "m")
    design.leaves["l_m"] = b.assumed("A19", length, "m")
    design.leaves["mu_pa_s"] = b.assumed("A13", b.a_num("A13", 0), "Pa s")
    design.leaves["k_w_per_m_k"] = b.assumed("A13", b.a_num("A13", 1), "W/(m K)")


def _turbo(
    b: Builder, ps: ParamSet, ref: ParamSet, wastegate: tuple[str, str] | None = None
) -> None:
    """Turbocharger groups. `wastegate` names the assumptions of the bypass area factor
    and of the actuator span for an engine that has one; engine 1 has none."""
    c = ref.group("comp", "compressor")
    for key, path in [
        ("w_corr_max_kg_per_s", "comp.Wc_max_map"),
        ("pi_max", "comp.PI_max_map"),
        ("delta_h_max_j_per_kg", "comp.Delta_h_max"),
        ("c_loss", "comp.C_loss"),
        ("rho_ref_kg_per_m3", "comp.rho1"),
        ("d2_m", "comp.D_2"),
        ("p_ref_pa", "comp.p_ref"),
        ("t_ref_k", "comp.T_ref"),
        ("gamma_surge", "comp.Gamma_PIcs"),
    ]:
        unit = {
            "w_corr_max_kg_per_s": "kg/s",
            "delta_h_max_j_per_kg": "J/kg",
            "rho_ref_kg_per_m3": "kg/m3",
            "d2_m": "m",
            "p_ref_pa": "Pa",
            "t_ref_k": "K",
        }.get(key, "1")
        c.leaves[key] = b.liu_leaf(path, unit=unit)
    c.leaves["omega_corr_max_rad_per_s"] = b.liu_leaf(
        "comp.Nc_max_map", scale=math.pi / 30.0, unit="rad/s"
    )
    for key, path in [
        ("c_wch", "comp.C_Wch"),
        ("c_pich", "comp.C_PIch"),
        ("c_pizs", "comp.C_PIzs"),
        ("c_cur", "comp.C_cur"),
        ("c_b", "comp.C_b"),
        ("c_a", "comp.C_a"),
    ]:
        c.leaves[key] = b.liu_leaf(path)
    wzs = b.liu_value("comp.C_Wzs")
    wzs_ref = f"{LIU_FILE}:comp.C_Wzs [{LIU_SOURCE}]"
    c.leaves["c_wzs1_kg_per_s"] = Leaf(float(wzs[0]), "kg/s", "fact", facts=(wzs_ref,))
    c.leaves["c_wzs2"] = Leaf(float(wzs[1]), "1", "fact", facts=(wzs_ref,))
    kt, k0, x_sw, u_cap = (b.a_num("E4", i) for i in range(4))
    c = ps.group("comp", "compressor")
    c.leaves["k_reverse_t"] = b.assumed("E4", kt, "1")
    c.leaves["k_reverse_0"] = b.assumed("E4", k0, "1")
    c.leaves["x_sw"] = b.assumed("E4", x_sw, "1")
    c.leaves["u_cap"] = b.assumed("E4", u_cap, "1")
    c.leaves["duct_length_m"] = b.assumed("E3", b.a_num("E3"), "m")

    t = ref.group("turb", "turbine")
    k0 = b.liu_value("turb.k0")
    k1 = b.liu_value("turb.k1")
    k2 = b.liu_value("turb.k2")
    names = [
        ("c00", k0[0] / 1000.0, "turb.k0"),
        ("c02", k0[1] / 1000.0, "turb.k0"),
        ("c10", k1[0], "turb.k1"),
        ("c11", k1[1], "turb.k1"),
        ("c20", k2[0], "turb.k2"),
        ("c21", k2[1], "turb.k2"),
        ("c22", k2[2], "turb.k2"),
    ]
    for key, value, path in names:
        note = "LiU flow in kg/s K^0.5/kPa: divided by 1000 (turbomachinery design 3.2)"
        t.leaves[key] = Leaf(
            float(value),
            "1",
            "fact",
            facts=(f"{LIU_FILE}:{path} [{LIU_SOURCE}]",),
            note=note if path == "turb.k0" else "",
        )
    for key, path in [
        ("eta_max0", "turb.c_eta0"),
        ("eta_max1", "turb.c_eta1"),
        ("eta_max2", "turb.c_eta2"),
        ("bsr_opt0", "turb.c_BSR0"),
        ("bsr_opt1", "turb.c_BSR1"),
        ("bsr_opt2", "turb.c_BSR2"),
    ]:
        t.leaves[key] = b.liu_leaf(path, note="Form Z polynomial taken from LiU's Form Q (E9)")
    b.a("E9")
    t = ps.group("turb", "turbine")
    t.leaves["pi_lin"] = b.assumed("E6", b.a_num("E6"), "1")
    s_pi_t, s_eta_t = b.a_num("S3", 0), b.a_num("S3", 1)
    t.leaves["s_pi_t"] = b.assumed("S3", s_pi_t, "1")
    t.leaves["s_eta_t"] = b.assumed("S3", s_eta_t, "1")

    s = ps.group("tc", "shaft")
    s.leaves["c_visc_n_m_s"] = b.assumed("E2", b.a_num("E2"), "N m s")

    base = ps.group("turbo_base", "design")
    w, p2, omega, t_em = (b.a_num("E1", i) for i in range(4))
    base.leaves["w_kg_per_s"] = b.assumed("E1", w, "kg/s")
    base.leaves["p_out_pa"] = b.assumed("E1", p2, "Pa")
    base.leaves["omega_rad_per_s"] = b.assumed("E1", omega, "rad/s")
    base.leaves["t_em_k"] = b.assumed("E1", t_em, "K")
    if wastegate is not None:
        area_aid, span_aid = wastegate
        _wastegate(b, ps, area_aid, b.a_num(area_aid), b.a_num(span_aid), span_aid)
    base = ref.group("turbo_base", "design")
    base.leaves["p_amb_pa"] = b.liu_leaf("p_amb", unit="Pa")
    base.leaves["t_amb_k"] = b.liu_leaf("T_amb", unit="K")
    base.leaves["j_kg_m2"] = b.liu_leaf("J_tc", unit="kg m2")
    base.leaves["r_t_m"] = b.liu_leaf("turb.R_t", unit="m")
    base.leaves["a_wg_m2"] = b.liu_leaf("wastegate.A", unit="m2")
    base.leaves["c_max0"] = b.liu_leaf("turb.c_max0")
    base.leaves["c_max1"] = b.liu_leaf("turb.c_max1")
    b.a("S1")


def _cylinders(b: Builder, g: Group, liu: Group) -> None:
    bore = b.fact("geometry.bore")
    stroke = b.fact("geometry.stroke")
    g.leaves["bore_m"] = b.fact_leaf(bore)
    g.leaves["stroke_m"] = b.fact_leaf(stroke)
    rod, rod_facts = _midpoint(b, "geometry.connecting_rod_length")
    g.leaves["rod_m"] = b.derived(rod, "m", "centre of the new-part range", facts=rod_facts)
    g.leaves["n_cyl"] = b.fact_leaf(b.fact("general.cylinders"))
    g.leaves["r_c"] = b.fact_leaf(b.fact("geometry.compression_ratio"))
    g.leaves["lhv_j_per_kg"] = b.assumed("K2", b.a_num("K2"), "J/kg")
    g.leaves["cp_liquid_j_per_kg_k"] = b.assumed("K3", b.a_num("K3"), "J/(kg K)")
    sg = b.fact("fuel.specific_gravity")
    g.leaves["rho_ref_kg_per_m3"] = b.derived(
        sg.number() * RHO_WATER_REF_KG_PER_M3,
        "kg/m3",
        "specific gravity x 999.0 kg/m3, water at 15.5 degC (cylinder design, Fuel)",
        facts=(sg,),
    )
    g.leaves["t_rho_ref_k"] = b.derived(
        to_si(15.5, "degC")[0],
        "K",
        "reference temperature 15.5 degC of the specific gravity (fact condition)",
        facts=(sg,),
    )
    g.leaves["beta_per_k"] = b.assumed("K4", b.a_num("K4"), "1/K")
    g.leaves["residual_correction"] = b.derived(
        1.0, "1", "residual-gas factor (A4) of the cylinder design applied (flag)"
    )
    g.leaves["dt_charge_k"] = b.assumed("K5", b.a_num("K5"), "K")
    for i, key in enumerate(["comb_a_c", "comb_b_c", "comb_p"]):
        g.leaves[key] = b.assumed("K7", b.a_num("K7", i), "1")
    liu.leaves["c_gamma"] = b.liu_leaf("c_gamma", note="transfer from LiU Diesel 2 (K9)")
    b.a("K9")
    g.leaves["c_q1"] = b.derived(
        [0.0, 0.0], "1", "no fuel parabola: c_q2 = 0 for engine 1 (cylinder design, I4)"
    )
    g.leaves["c_q2"] = b.derived(
        [0.0, 0.0, 0.0], "1", "no fuel parabola: c_q2 = 0 for engine 1 (cylinder design, I4)"
    )
    g.leaves["k_theta_per_deg2"] = b.assumed("K10", b.a_num("K10"), "1/deg2")
    g.leaves["c_p1"] = b.derived(1.0, "1", "ideal gas-exchange loop (cylinder design P1)")
    # The volumetric-efficiency speed polynomial, the pumping constant and valve-loss
    # coefficients, the constant-volume fraction of the peak pressure and the wall-heat
    # level are generated from the crank-angle level by the calibration (crank-angle
    # design, Section 8); they are leaves of the calibration overlay.
    g.leaves["n_c"] = b.assumed("K11", b.a_num("K11"), "1")
    g.leaves["lambda_smoke"] = b.assumed("K8", b.a_num("K8"), "1")
    g.leaves["omega_eps_rad_per_s"] = b.assumed("K17", b.a_num("K17"), "rad/s")


def _crank(b: Builder, g: Group) -> None:
    g.leaves["j_kg_m2"] = _engine_inertia(b)
    g.leaves["omega_eps_rad_per_s"] = b.assumed("K17", b.a_num("K17"), "rad/s")
    g.leaves["omega_high_idle_rad_per_s"] = b.fact_leaf(b.fact("rating.high_idle_speed"))
    g.leaves["a_p"] = b.derived(
        b.a_num("A37", 0),
        "1",
        "Chen-Flynn heavy-duty diesel slope on peak cylinder pressure (Larsen Eq. 2.31, A37)",
        assumptions=("A37",),
    )
    g.leaves["a_c_pa_s_per_m"] = b.derived(
        b.a_num("A37", 1),
        "Pa s/m",
        "Chen-Flynn heavy-duty diesel slope on mean piston speed (Larsen Eq. 2.31, A37)",
        assumptions=("A37",),
    )
    g.leaves["a_cc_pa_s2_per_m2"] = b.derived(
        b.a_num("A37", 2),
        "Pa s2/m2",
        "Chen-Flynn heavy-duty diesel quadratic speed term (Larsen Eq. 2.31, A37)",
        assumptions=("A37",),
    )
    nu40 = b.fact("lube.oil_viscosity", condition="40 degC")
    nu100 = b.fact("lube.oil_viscosity", condition="100 degC")
    g.leaves["nu_a_m2_per_s"] = b.fact_leaf(nu40)
    g.leaves["t_a_k"] = b.derived(to_si(40.0, "degC")[0], "K", "40 degC (fact condition)", (nu40,))
    g.leaves["nu_b_m2_per_s"] = b.fact_leaf(nu100)
    g.leaves["t_b_k"] = b.derived(
        to_si(100.0, "degC")[0], "K", "100 degC (fact condition)", (nu100,)
    )
    g.leaves["t_ref_k"] = b.assumed("A41", b.a_num("A41"), "K")
    g.leaves["n_v"] = b.assumed("A39", b.a_num("A39"), "1")
    g.leaves["fmep_floor_pa"] = b.assumed("C12", b.a_num("C12", 0), "Pa")
    g.leaves["fmep_floor_eps_pa"] = b.assumed("C12", b.a_num("C12", 1), "Pa")


def _crank_angle(b: Builder, g: Group) -> None:
    """The crank-angle level (crank-angle design): valve geometry from the facts, timing,
    heat release, wall heat and crank assumptions. The intake discharge coefficient and the
    mixing-controlled burn duration are calibrated (overlay)."""
    order = b.fact("general.firing_order")
    seq = [int(c) for c in str(order.value).split("-")]
    tdc = [0.0] * len(seq)
    for k, c in enumerate(seq):
        tdc[c - 1] = k * 720.0 / len(seq)
    g.leaves["tdc_deg"] = b.derived(
        tdc,
        "deg",
        "firing top dead centre of each cylinder by number, equal intervals of 720/z deg "
        "in the firing order",
        facts=(order,),
    )
    for valve, tag in [("intake", "iv"), ("exhaust", "ev")]:
        d, d_facts = _midpoint(b, f"geometry.valve_head_diameter.{valve}")
        lift, l_facts = _midpoint(b, f"geometry.valve_lift.{valve}")
        g.leaves[f"d_{tag}_m"] = b.derived(d, "m", "centre of the new-part range", facts=d_facts)
        g.leaves[f"l_{tag}_m"] = b.derived(
            lift, "m", "centre of the new-part range", facts=l_facts, assumptions=("C2",)
        )
    for i, key in enumerate(["ivo_deg", "ivc_deg", "evo_deg", "evc_deg"]):
        g.leaves[key] = b.assumed("C1", b.a_num("C1", i), "deg")
    g.leaves["cd_ev"] = b.assumed("K12", b.a_num("K12"), "1")
    woschni = (
        "woschni_c1",
        "woschni_c2_ge",
        "woschni_c2_cv",
        "woschni_c3_m_per_s_k",
        "woschni_n",
        "woschni_scale",
    )
    for i, key in enumerate(woschni):
        unit = "m/(s K)" if key.endswith("_m_per_s_k") else "1"
        g.leaves[key] = b.assumed("C3", b.a_num("C3", i), unit)
    g.leaves["woschni_lift_blend_m"] = b.assumed("C4", b.a_num("C4", 0), "m")
    g.leaves["woschni_eps_pa"] = b.assumed("C4", b.a_num("C4", 1), "Pa")
    g.leaves["crown_factor"] = b.assumed("C5", b.a_num("C5"), "1")
    for i, key in enumerate(["wiebe_m_p", "wiebe_dur_p_deg", "wiebe_m_d"]):
        g.leaves[key] = b.assumed("C6", b.a_num("C6", i), "deg" if key.endswith("_deg") else "1")
    g.leaves["wiebe_beta"] = b.assumed("C7", b.a_num("C7"), "1")
    g.leaves["soi_deg"] = b.assumed("C8", b.a_num("C8"), "deg")
    g.leaves["cetane"] = b.assumed("C9", b.a_num("C9"), "1")
    g.leaves["m_rec_kg"] = b.fact_leaf(
        b.fact("geometry.reciprocating_mass"),
        note="piston, rings, pin and retainers and the small end of the rod",
    )
    g.leaves["step_deg"] = b.assumed("C11", b.a_num("C11"), "deg")


def _thermal(b: Builder, g: Group, design: Group) -> None:
    dry = b.fact("general.dry_weight")
    g.leaves["c_metal_j_per_k"] = b.derived(
        b.a_num("A23") * b.si(dry) * C_CAST_IRON_J_PER_KG_K,
        "J/K",
        "phi_m x dry mass x 420 J/(kg K) (thermal design, Nodes)",
        facts=(dry,),
        assumptions=("A23",),
    )
    rho_o, c_o = b.a_num("A15", 0), b.a_num("A15", 1)
    oil = b.fact("lube.oil_capacity")
    assert oil.units is not None
    v_oil = to_si(float(option_row(oil, OIL_PAN_OPTION)[1]), oil.units[1])[0]
    g.leaves["c_oil_j_per_k"] = b.derived(
        rho_o * c_o * v_oil,
        "J/K",
        f"oil density x specific heat x oil fill of pan option {OIL_PAN_OPTION} (stated "
        "configuration)",
        facts=(oil,),
        assumptions=("A15",),
    )
    cap = b.fact("cooling.coolant_capacity")
    g.leaves["coolant_volume_m3"] = b.derived(
        b.si(cap) * (1.0 + b.a_num("A24")),
        "m3",
        "engine coolant capacity plus the external volume (radiator, hoses)",
        facts=(cap,),
        assumptions=("A24",),
    )
    g.leaves["glycol_mass_percent"] = b.assumed("A14", b.a_num("A14"), "1")
    g.leaves["g_mo_w_per_k"] = b.assumed("A30", b.a_num("A30"), "W/K")
    dims = [b.fact(f"general.{k}") for k in ("length", "width", "height")]
    ln, w, h = (b.si(f) for f in dims)
    area = 2.0 * (ln * w + ln * h + w * h)
    g.leaves["area_engine_m2"] = b.derived(
        area, "m2", "envelope area 2 (LW + LH + WH)", facts=tuple(dims)
    )
    fan_flow = b.fact("cooling.fan.airflow")
    c_turb, nu_air, k_air, pr_air = (b.a_num("A45", i) for i in range(4))
    u_fan = b.si(fan_flow) / (w * h)
    re_l = u_fan * ln / nu_air
    nu_l = c_turb * (pr_air**0.6) * (re_l**0.8)
    h_forced = nu_l * k_air / ln
    g.leaves["g_sa_w_per_k"] = b.derived(
        h_forced * area,
        "W/K",
        f"fan-blast forced convection h = {h_forced:.2f} W/(m2 K) x envelope area: "
        f"RE532346 suction fan airflow / (W x H) = {u_fan:.2f} m/s, turbulent flat plate "
        "Nu_L = 0.037 Pr^0.6 Re_L^0.8 at 350 K air (Lienhard Eq. 6.120, Table A.6, A45)",
        facts=(*dims, fan_flow),
        assumptions=("A45",),
    )
    g.leaves["emissivity"] = b.assumed("A20", b.a_num("A20"), "1")
    g.leaves["x_pc"] = b.assumed("A27", b.a_num("A27"), "1")
    g.leaves["x_fo"] = b.assumed("A28", b.a_num("A28"), "1")
    dt_mc, dt_oc = b.a_num("A29", 0), b.a_num("A29", 1)
    design.leaves["dt_metal_k"] = b.assumed("A29", dt_mc, "K")
    design.leaves["dt_oil_k"] = b.assumed("A29", dt_oc, "K")
    design.leaves["radiator_oversize"] = b.assumed("A35", b.a_num("A35"), "1")
    g.leaves["coolant_enthalpy_state"] = b.derived(
        1.0,
        "1",
        "coolant node holds its energy, exact conservation with temperature-dependent "
        "rho c_p (thermal network option, flag)",
    )
    g.leaves["manifold_to_coolant"] = b.derived(
        0.0,
        "1",
        "dry exhaust manifold: the water-cooled manifold belongs to the 4045TF285 marine "
        "build (thermal design, Wall node)",
    )
    g.leaves["rad_mixed_hot"] = b.derived(
        1.0, "1", "crossflow radiator, coolant mixed (thermal design, Radiator and fan)"
    )
    g.leaves["rad_beta_hot"] = b.assumed("A6", b.a_num("A6", 1), "1")
    g.leaves["rad_n_hot"] = b.assumed("A4", b.a_num("A4"), "1")
    g.leaves["rad_n_cold"] = b.assumed("A4", b.a_num("A4"), "1")
    fan = b.fact("cooling.fan.power", condition=FAN_CONDITION)
    m_ratio = re.search(r"fan drive ratio ([0-9.]+) \(fan ([0-9.]+) rpm\)", fan.condition)
    if m_ratio is None:
        raise FactError(f"{fan.ref()}: no drive ratio and fan speed in the condition")
    g.leaves["fan_p_ref_w"] = b.fact_leaf(
        fan,
        note="Deere 22 in suction fan of the industrial ratings at engine speed 2200 rpm; "
        "the same row prints 1.5 kW at ratio 0.83 and 2.5 kW at 1.00, the range",
    )
    g.leaves["fan_omega_ref_rad_per_s"] = b.derived(
        to_si(float(m_ratio.group(2)), "rpm")[0],
        "rad/s",
        "fan speed of the fan power fact (condition)",
        facts=(fan,),
    )
    g.leaves["fan_drive_ratio"] = b.derived(
        float(m_ratio.group(1)), "1", "drive ratio of the fan power fact (condition)", (fan,)
    )
    dp, eta = b.a_num("A31", 0), b.a_num("A31", 1)
    flow = b.fact("cooling.coolant_flow")
    g.leaves["pump_p_ref_w"] = b.derived(
        dp * b.si(flow) / eta,
        "W",
        "dp_ref x rated coolant volume flow / eta_wp (thermal design, Coolant pump)",
        facts=(flow,),
        assumptions=("A31",),
    )
    g.leaves["pump_omega_ref_rad_per_s"] = b.fact_leaf(b.fact("rating.rated_speed"))
    g.leaves["t_open_k"] = b.fact_leaf(b.thermostat_start_open())
    g.leaves["t_full_k"] = b.fact_leaf(b.thermostat_full_open())
    g.leaves["hysteresis_k"] = b.assumed("A32", b.a_num("A32"), "K")
    g.leaves["leak_fraction"] = b.assumed("A33", b.a_num("A33"), "1")
    g.leaves["tau_wax_s"] = b.assumed("A25", b.a_num("A25"), "s")


def _controller(b: Builder, g: Group) -> None:
    kp, ki = b.a_num("E10", 0), b.a_num("E10", 1)
    g.leaves["kp_kg_s_per_rad"] = b.assumed("E10", kp, "kg s/rad")
    g.leaves["ki_per_s"] = b.assumed("E10", ki, "1/s")
    g.leaves["omega_low_idle_rad_per_s"] = b.fact_leaf(b.fact("rating.low_idle_speed"))
    g.leaves["omega_high_idle_rad_per_s"] = b.fact_leaf(b.fact("rating.high_idle_speed"))
    w, tq, bsfc = (b.a_num("E12", i) for i in range(3))
    g.leaves["low_omega_rad_per_s"] = b.assumed("E12", w, "rad/s")
    g.leaves["low_torque_n_m"] = b.assumed("E12", tq, "N m")
    g.leaves["low_bsfc_kg_per_j"] = b.assumed("E12", to_si(bsfc, "g_per_kWh")[0], "kg/J")
    g.leaves["lambda_smoke"] = b.assumed("K8", b.a_num("K8"), "1")
    b.a("E13")


def _dyno(b: Builder, g: Group) -> None:
    kp, ki, tau, tq, j = (b.a_num("E11", i) for i in range(5))
    g.leaves["kp_n_m_s_per_rad"] = b.assumed("E11", kp, "N m s/rad")
    g.leaves["ki_n_m_per_rad"] = b.assumed("E11", ki, "N m/rad")
    g.leaves["tau_aw_s"] = b.assumed("E11", tau, "s")
    g.leaves["tq_max_n_m"] = b.assumed("E11", tq, "N m")
    g.leaves["j_kg_m2"] = b.assumed("E11", j, "kg m2")


def _celsius_table(b: Builder, key: str) -> tuple[list[list[float]], Fact]:
    """A thermistor table as (T K, R Ohm) rows, converting from the table's declared units."""
    f = b.fact(key, variant=SIBLING_IT4)
    t_unit = (
        f.column_unit("temp")
        if f.columns and "temp" in f.columns
        else (f.units[0] if f.units else "degC")
    )
    r_unit = (
        f.column_unit("resistance")
        if f.columns and "resistance" in f.columns
        else (f.units[2] if f.units and len(f.units) >= 3 else "ohm")
    )
    rows = [[to_si(float(t), t_unit)[0], to_si(float(r), r_unit)[0]] for t, _, r in f.value]
    return rows, f


def _sensor(b: Builder, g: Group) -> None:
    """Sensor chains (sensors design, Section 4)."""
    own_it4 = b.variant == SIBLING_IT4
    for name, (rows, f) in (
        ("ect_table", _celsius_table(b, "sensor.coolant_temp.resistance_table")),
        ("mat_table", _celsius_table(b, "sensor.intake_manifold_temp.resistance_table")),
    ):
        for col, suffix, unit in ((0, "t_k", "K"), (1, "r_ohm", "ohm")):
            if own_it4:
                g.leaves[f"{name}_{suffix}"] = Leaf(
                    [r[col] for r in rows],
                    unit,
                    "fact",
                    facts=(f.ref(),),
                )
            else:
                g.leaves[f"{name}_{suffix}"] = Leaf(
                    [r[col] for r in rows],
                    unit,
                    "assumed",
                    facts=(f.ref(),),
                    assumptions=("Q1", "Q2"),
                    note="sibling table (Interim Tier 4) used for the Tier 3 engine",
                )
    alt_rows, alt = _celsius_table(b, "sensor.fuel_temp.resistance_table")
    if own_it4:
        for col, suffix, unit in ((0, "t_k", "K"), (1, "r_ohm", "ohm")):
            g.leaves[f"fuel_table_{suffix}"] = Leaf(
                [r[col] for r in alt_rows],
                unit,
                "fact",
                facts=(alt.ref(),),
            )
    else:
        denso = _denso(b)
        ft = denso["fuel_temperature_sensor"]["table"]
        ref = f"{DENSO_FILE}:fuel_temperature_sensor.table [{DENSO_SOURCE} p.17]"
        note = "pump maker's table for the fuel temperature sensor of the HP3 pump (Q1)"
        for values, suffix, unit in (
            ([to_si(float(r[0]), "degC")[0] for r in ft], "t_k", "K"),
            ([to_si(float(r[1]), "kohm")[0] for r in ft], "r_ohm", "ohm"),
        ):
            g.leaves[f"fuel_table_{suffix}"] = Leaf(
                values, unit, "assumed", facts=(ref,), assumptions=("Q1", "Q2"), note=note
            )
        for col, suffix, unit in ((0, "t_k", "K"), (1, "r_ohm", "ohm")):
            g.leaves[f"fuel_alt_table_{suffix}"] = Leaf(
                [r[col] for r in alt_rows],
                unit,
                "assumed",
                facts=(alt.ref(),),
                assumptions=("Q1", "Q2"),
                note="the alternative of Q1: sibling table (Interim Tier 4); not used by a run",
            )
    g.leaves["r_pull_up_ohm"] = b.assumed(
        "Q3",
        b.a_num("Q3"),
        "ohm",
        note="coolant, manifold air, fuel and controller-internal temperature inputs",
    )
    g.leaves["r_pull_down_ohm"] = b.assumed(
        "Q7", b.a_num("Q7"), "ohm", note="throttle, oil pressure, manifold pressure, level"
    )
    g.leaves["rail_r_pull_up_ohm"] = b.assumed(
        "Q7", b.a_num("Q7"), "ohm", note="rail pressure input, pulled to the 5 V reference"
    )
    for i, n in enumerate(("r_series_ohm", "r_source_ohm", "r_supply_wire_ohm")):
        g.leaves[n] = b.assumed("Q9", b.a_num("Q9", i), "ohm")
    g.leaves["clamp_volt"] = b.assumed("Q9", b.a_num("Q9", 3), "V")
    g.leaves["r_short_ohm"] = b.assumed("Q9", b.a_num("Q9", 4), "ohm")
    g.leaves["adc_bits"] = b.assumed("Q10", b.a_num("Q10", 0), "1")
    g.leaves["v_ref_volt"] = b.assumed("Q10", b.a_num("Q10", 1), "V")
    g.leaves["monitor_supply_ratio"] = b.assumed("Q10", b.a_num("Q10", 2), "1")
    g.leaves["monitor_battery_ratio"] = b.assumed("Q10", b.a_num("Q10", 3), "1")
    g.leaves["supply_volt"] = b.fact_leaf(b.fact("sensor.supply_voltage"))
    g.leaves["supply_r_out_ohm"] = b.assumed("Q35", b.a_num("Q35", 0), "ohm")
    g.leaves["supply_i_limit_amp"] = b.assumed("Q35", b.a_num("Q35", 1), "A")
    supplies = [
        b.fact("sensor.rail_pressure.supply"),
        b.fact("sensor.intake_manifold_pressure.supply"),
        b.fact("sensor.oil_pressure.supply"),
        b.fact("sensor.accelerator_pedal.supply"),
    ]
    g.leaves["supply_of_rail_map_oil_thr"] = Leaf(
        [_supply_number(f) for f in supplies],
        "1",
        "fact",
        facts=tuple(f.ref() for f in supplies),
        note="1-based regulator numbers",
    )
    for i, n in enumerate(("tau_liquid_s", "tau_air_s", "tau_ecu_s", "tau_pressure_s")):
        g.leaves[n] = b.assumed("Q8", b.a_num("Q8", i), "s")
    g.leaves["ratiometric_lo"] = b.assumed("Q5", b.a_num("Q5", 0), "1")
    g.leaves["ratiometric_span"] = b.assumed("Q5", b.a_num("Q5", 1), "1")
    for i, n in enumerate(("map", "oil", "rail", "bap")):
        g.leaves[f"{n}_range_pa"] = b.assumed(
            "Q5", [b.a_num("Q5", 2 + 2 * i), b.a_num("Q5", 3 + 2 * i)], "Pa"
        )
    g.leaves["rail_ratiometric_lo"] = b.assumed("Q5", b.a_num("Q5", 10), "1")
    g.leaves["rail_ratiometric_span"] = b.assumed("Q5", b.a_num("Q5", 11), "1")
    lo = b.fact("sensor.accelerator_pedal.signal_range.min")
    hi = b.fact("sensor.accelerator_pedal.signal_range.max")
    assert lo.unit is not None and hi.unit is not None
    lo_si = b.si(lo)
    span_si = (
        to_si(hi.number() - lo.number(), hi.unit)[0] if lo.unit == hi.unit else b.si(hi) - lo_si
    )
    g.leaves["throttle_lo"] = b.derived(
        lo_si,
        "1",
        "default 0 % throttle setpoint as a fraction of the supply",
        (lo,),
    )
    g.leaves["throttle_span"] = b.derived(
        span_si,
        "1",
        "default 100 % minus 0 % setpoint as a fraction of the supply",
        (lo, hi),
    )
    g.leaves["wif_dry_volt"] = b.assumed("Q17", b.a_num("Q17", 1), "V")
    g.leaves["wif_wet_volt"] = b.assumed("Q17", b.a_num("Q17", 2), "V")
    g.leaves["battery_volt"] = b.assumed("Q17", b.a_num("Q17", 0), "V")
    g.leaves["noise_volt"] = b.assumed("Q12", b.a_num("Q12", 0), "V")
    g.leaves["tolerance_pressure_fs"] = b.assumed("Q12", b.a_num("Q12", 1), "1")
    g.leaves["tolerance_thermistor_k"] = b.assumed(
        "Q12", [b.a_num("Q12", 2), b.a_num("Q12", 3)], "K", note="at 25 and 100 degC"
    )
    teeth = b.fact("sensor.crank_position.teeth")
    g.leaves["crank_positions"] = b.derived(
        teeth.number() + b.a_num("Q14", 0),
        "1",
        "45 evenly spaced teeth plus the gap of 3 positions: 48 positions of 7.5 deg (Q14)",
        (teeth,),
        ("Q14",),
    )
    g.leaves["crank_missing"] = b.assumed("Q14", b.a_num("Q14", 0), "1")
    g.leaves["pump_notches"] = b.fact_leaf(b.fact("sensor.cam_position.teeth"))
    g.leaves["timer_s"] = b.assumed("Q14", b.a_num("Q14", 1), "s")
    p_ref = b.oil_pressure_ref()
    assert p_ref.unit is not None
    g.leaves["oil_p_ref_pa"] = b.derived(
        to_si(p_ref.number(), p_ref.unit, "differential")[0],
        "Pa",
        "gauge oil pressure at rated speed and full load (Q15)",
        (p_ref,),
        ("Q15",),
    )
    t_ref = b.fact("lube.oil_pressure.min", condition="105 degC")
    g.leaves["oil_t_ref_k"] = b.derived(
        to_si(105.0, "degC")[0],
        "K",
        "oil temperature of the rated full-load minimum (fact condition) (Q15)",
        (t_ref,),
        ("Q15",),
    )
    cap = b.fact("lube.oil_pressure.max")
    assert cap.unit is not None
    g.leaves["oil_p_cap_pa"] = b.derived(
        to_si(cap.number(), cap.unit, "differential")[0],
        "Pa",
        "highest normal gauge reading, the regulating valve's cap (Q15)",
        (cap,),
        ("Q15",),
    )
    g.leaves["rail_tau_s"] = b.assumed("Q16", b.a_num("Q16", 1), "s")


def _ecu(b: Builder, g: Group) -> None:
    """Controller input processing, diagnostics and reactions (sensors design, Section 5)."""
    g.leaves["thermistor_limits_volt"] = b.assumed("Q4", [b.a_num("Q4", 0), b.a_num("Q4", 1)], "V")
    g.leaves["ratiometric_limits_volt"] = b.assumed("Q6", [b.a_num("Q6", 0), b.a_num("Q6", 1)], "V")
    g.leaves["throttle_limits"] = b.assumed("Q6", [b.a_num("Q6", 2), b.a_num("Q6", 3)], "1")
    rail_lo = b.fact("ecu.dtc.rail_pressure.out_of_range_low", variant=SIBLING_L11)
    rail_hi = b.fact("ecu.dtc.rail_pressure.out_of_range_high", variant=SIBLING_L11)
    g.leaves["rail_limits_volt"] = Leaf(
        [b.si(rail_lo), b.si(rail_hi)],
        "V",
        "assumed",
        facts=(rail_lo.ref(), rail_hi.ref()),
        assumptions=("Q6",),
        note="sibling controller (Level 11) with the same rail pressure sensor part",
    )
    hi = b.fact("ecu.dtc.sensor_supply.high_voltage", condition="#1")
    lo = b.fact("ecu.dtc.sensor_supply.low_voltage", condition="#1")
    g.leaves["supply_limits_volt"] = Leaf(
        [b.si(lo), b.si(hi)], "V", "fact", facts=(lo.ref(), hi.ref())
    )

    def temps(keys: list[tuple[str, str]]) -> Leaf:
        fs = [b.fact(k, condition=c) for k, c in keys]
        return Leaf([b.si(f) for f in fs], "K", "fact", facts=tuple(f.ref() for f in fs))

    g.leaves["coolant_k"] = temps(
        [
            ("ecu.dtc.coolant_temp.slightly_high", ""),
            ("ecu.dtc.coolant_temp.moderately_high", "at or above 75 %"),
            ("ecu.dtc.coolant_temp.extremely_high", "at or above 75 %"),
        ]
    )
    g.leaves["mat_k"] = temps(
        [
            ("ecu.dtc.intake_manifold_temp.slightly_high", ""),
            ("ecu.dtc.intake_manifold_temp.moderately_high", ""),
            ("ecu.dtc.intake_manifold_temp.extremely_high", ""),
        ]
    )
    g.leaves["fuel_k"] = temps(
        [("ecu.dtc.fuel_temp.moderately_high", ""), ("ecu.dtc.fuel_temp.extremely_high", "")]
    )
    g.leaves["ecu_k"] = temps(
        [("ecu.dtc.ecu_temp.moderately_high", ""), ("ecu.dtc.ecu_temp.extremely_high", "")]
    )
    for name, cond in (("oil_moderately_low", "000100.18"), ("oil_extremely_low", "000100.01")):
        f = b.fact("ecu.derate.oil_pressure.trigger_table", condition=cond)
        n_unit = f.units[0] if f.units else "rpm"
        p_unit = f.units[1] if f.units and len(f.units) > 1 else "kPa"
        note = "linear interpolation between points, held beyond (Q19)"
        g.leaves[f"{name}_omega_rad_per_s"] = Leaf(
            [to_si(float(n), n_unit)[0] for n, _ in f.value],
            "rad/s",
            "fact",
            facts=(f.ref(),),
            assumptions=("Q19",),
            note=note,
        )
        g.leaves[f"{name}_p_pa"] = Leaf(
            [to_si(float(p), p_unit, "differential")[0] for _, p in f.value],
            "Pa",
            "fact",
            facts=(f.ref(),),
            assumptions=("Q19",),
            note="gauge pressure; " + note,
        )
    stp = [b.a_num("Q26", i) for i in range(5)]
    g.leaves["bap_map_stopped_pa"] = b.assumed("Q26", stp[0], "Pa")
    g.leaves["bap_range_pa"] = b.assumed("Q26", [stp[1], stp[2]], "Pa")
    g.leaves["oil_stopped_pa"] = b.assumed("Q26", stp[3], "Pa")
    g.leaves["stopped_check_s"] = b.assumed("Q26", stp[4], "s")
    g.leaves["map_model_diff_pa"] = b.assumed("Q27", b.a_num("Q27", 0), "Pa")
    g.leaves["map_model_time_s"] = b.assumed("Q27", b.a_num("Q27", 1), "s")
    g.leaves["map_model_steady_per_s"] = b.assumed("Q27", b.a_num("Q27", 2), "1/s")
    mm = b.fact("ecu.dtc.rail_pressure.mismatch")
    g.leaves["rail_mismatch_pa"] = b.fact_leaf(mm)
    g.leaves["wif_threshold_volt"] = b.assumed("Q17", b.a_num("Q17", 3), "V")
    g.leaves["wif_debounce_s"] = b.assumed("Q17", b.a_num("Q17", 4), "s")
    g.leaves["battery_low_volt"] = b.assumed("Q29", b.a_num("Q29"), "V")
    g.leaves["battery_low_s"] = b.fact_leaf(b.fact("ecu.dtc.injector_supply.low.debounce"))
    fast = b.fact("rating.high_idle_speed")
    g.leaves["overspeed_rad_per_s"] = b.derived(
        [b.si(fast) * b.a_num("Q21", 0), b.si(fast) * b.a_num("Q21", 1)],
        "rad/s",
        "110 % and 115 % of fast idle",
        (fast,),
        ("Q21",),
    )
    g.leaves["pump_ref_tol_rad"] = b.assumed("Q14", to_si(b.a_num("Q14", 2), "deg")[0], "rad")
    q19 = [b.a_num("Q19", i) for i in range(5)]
    g.leaves["mature_s"] = b.assumed("Q19", q19[0], "s")
    g.leaves["heal_s"] = b.assumed("Q19", q19[1], "s")
    g.leaves["hysteresis_k"] = b.assumed("Q19", q19[2], "K")
    g.leaves["hysteresis_pa"] = b.assumed("Q19", q19[3], "Pa")
    g.leaves["hysteresis_speed"] = b.assumed("Q19", q19[4], "1")
    run = b.fact("ecu.dtc.enable.running_time", condition="110.15")
    g.leaves["run_enable_s"] = b.fact_leaf(run)
    for name, key, cond in (
        ("default_coolant_k", "ecu.dtc.coolant_temp.default", None),
        ("default_mat_k", "ecu.dtc.intake_manifold_temp.default", None),
        ("default_fuel_k", "ecu.dtc.fuel_temp.default", None),
        ("default_bap_pa", "ecu.dtc.barometric_pressure.default", None),
        ("default_rail_pa", "ecu.dtc.rail_pressure.default", None),
    ):
        f = b.fact(key, condition=cond)
        if f.unit in ("kPa", "MPa"):
            g.leaves[name] = Leaf(
                to_si(f.number(), f.unit, "absolute" if "baro" in key else "differential")[0],
                "Pa",
                "fact",
                facts=(f.ref(),),
            )
        else:
            g.leaves[name] = b.fact_leaf(f)

    def pct_fact(f: Fact) -> Leaf:
        assert f.unit is not None
        val, unit = to_si(f.number(), f.unit)
        return Leaf(val, unit, "fact", facts=(f.ref(),))

    def pct(key: str, cond: str | None = None) -> Leaf:
        return pct_fact(b.fact(key, condition=cond))

    g.leaves["derate_coolant_16"] = pct_fact(b.coolant_derate_16())
    g.leaves["derate_coolant_00"] = pct_fact(b.coolant_derate_00())
    g.leaves["derate_mat_16"] = pct("ecu.derate.intake_manifold_temp", "000105.16")
    g.leaves["derate_mat_00"] = pct("ecu.derate.intake_manifold_temp", "000105.00")
    g.leaves["derate_fuel_00"] = pct("ecu.derate.fuel_temp")
    g.leaves["derate_oil_18"] = pct("ecu.derate.oil_pressure", "000100.18")
    g.leaves["derate_oil_01"] = pct("ecu.derate.oil_pressure", "000100.01")
    g.leaves["derate_rail"] = pct("ecu.derate.rail_pressure")
    g.leaves["derate_wif"] = pct("ecu.derate.water_in_fuel")
    g.leaves["derate_crank"] = pct("ecu.derate.crank_position")
    g.leaves["derate_rate_per_s"] = b.assumed("Q23", b.a_num("Q23"), "1/s")
    g.leaves["speed_limit_rad_per_s"] = b.fact_leaf(b.fact("ecu.dtc.ecu_temp.speed_limit"))
    g.leaves["shutdown_lead_s"] = b.fact_leaf(b.fact("ecu.shutdown.warning_lead"))
    g.leaves["protection"] = b.assumed("Q24", b.a_num("Q24"), "1")
    g.leaves["cranking_rad_per_s"] = b.assumed("Q20", to_si(b.a_num("Q20"), "rpm")[0], "rad/s")
    running = b.fact("ecu.engine_state.running_speed")
    g.leaves["running_rad_per_s"] = b.fact_leaf(running, note="cranking to running")
    g.leaves["stopped_rad_per_s"] = b.fact_leaf(running, note="no longer running below")
    f13 = [b.a_num("Q13", i) for i in range(3)]
    g.leaves["filter_temperature_s"] = b.assumed("Q13", f13[0], "s")
    g.leaves["filter_pressure_s"] = b.assumed("Q13", f13[1], "s")
    g.leaves["filter_throttle_s"] = b.assumed("Q13", f13[2], "s")
    rmin = b.fact("fuel.rail_pressure.min", condition="low idle")
    assert rmin.unit is not None
    g.leaves["rail_set_lo_pa"] = Leaf(
        to_si(rmin.number(), rmin.unit, "differential")[0],
        "Pa",
        "fact",
        facts=(rmin.ref(),),
        note="gauge",
    )
    g.leaves["rail_set_hi_pa"] = b.assumed(
        "Q16", b.a_num("Q16", 0), "Pa", note="gauge, at rated speed and full fuel"
    )
    g.leaves["rail_set_speeds_rad_per_s"] = Leaf(
        [b.si(b.fact("rating.low_idle_speed")), b.si(b.fact("rating.rated_speed"))],
        "rad/s",
        "fact",
        facts=(b.fact("rating.low_idle_speed").ref(), b.fact("rating.rated_speed").ref()),
    )
    tref = b.fact("rating.peak_torque")
    g.leaves["t_ref_n_m"] = b.fact_leaf(tref, note="reference torque (SPN 544)")
    g.leaves["friction_oil_t_k"] = b.assumed("Q31", b.a_num("Q31"), "K")
    sg = b.fact("fuel.specific_gravity")
    g.leaves["rho_fuel_kg_per_m3"] = b.derived(
        sg.number() * RHO_WATER_REF_KG_PER_M3,
        "kg/m3",
        "specific gravity x density of water at 15.5 degC (Q32)",
        (sg,),
        ("Q32",),
    )
    g.leaves["rho_fuel_t_ref_k"] = b.derived(
        to_si(15.5, "degC")[0],
        "K",
        "reference temperature 15.5 degC of the specific gravity (fact condition) (Q32)",
        (sg,),
        ("Q32",),
    )
    g.leaves["rho_fuel_beta_per_k"] = Leaf(
        b.a_num("K4"),
        "1/K",
        "assumed",
        assumptions=("K4", "Q32"),
        note="the controller's fuel density correction with the measured fuel temperature",
    )
    b.a("Q32")
    # Q1/Q2 enter through the thermistor tables; F2 enters through *.fault-edges.toml;
    # the J assumptions are applied in the message set (deere-4045-hf285-t3.j1939.toml).
    for aid in ("F2", "Q1", "Q2", "Q11", "Q15", "Q33", *(f"J{i}" for i in range(1, 21))):
        b.a(aid)


def _denso(b: Builder) -> dict[str, Any]:
    """The sensor characteristics the rail maker prints for its HP3 system."""
    with (b.root / DENSO_FILE).open("rb") as f:
        return tomllib.load(f)


def _supply_number(f: Fact) -> float:
    """The regulator number in a sensor-supply text fact ("Power Supply #1", "Fused
    Output 2", "Sensor Supply #3")."""
    m = re.search(r"([123])\s*$", str(f.value))
    if m is None:
        raise FactError(f"{f.ref()}: no supply number in {f.value!r}")
    return float(m.group(1))


def _engine_inertia(b: Builder) -> Leaf:
    """Rotating inertia referred to the crankshaft: the printed crank train plus the
    flywheel and crankshaft pulley of the stated configuration."""
    crank = b.fact("geometry.crankshaft_inertia")
    fly = b.fact("geometry.flywheel_inertia.options")
    pulley = b.fact("geometry.crank_pulley_inertia.options")
    assert crank.unit is not None and fly.units is not None and pulley.units is not None
    j = (
        sum(to_si(float(x), crank.unit)[0] for x in crank.value)
        + to_si(float(option_row(fly, FLYWHEEL_OPTION)[2]), fly.units[2])[0]
        + to_si(float(option_row(pulley, PULLEY_OPTION)[2]), pulley.units[2])[0]
    )
    return b.derived(
        j,
        "kg m2",
        "crank train (sum of the six printed inertias, effective inertia of the "
        f"reciprocating parts included) + flywheel option {FLYWHEEL_OPTION} + crankshaft "
        f"pulley option {PULLEY_OPTION}; the options are the stated configuration, 0.64 to "
        "1.44 kg m2 over the listed options",
        facts=(crank, fly, pulley),
    )
