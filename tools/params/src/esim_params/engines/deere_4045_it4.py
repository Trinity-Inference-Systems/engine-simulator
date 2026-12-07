"""Parameter build of the Interim Tier 4 PWX variant (`deere-4045-it4-below-130kw`).

The IT4 engine shares engine 1's block, bore, stroke and fuel system family; its own facts
(CTM114619, the twelve 4045HFC92 performance curves of March 2016, the 4045HFC92 spec sheet)
replace engine 1's wherever they exist, and every other value is engine 1's, marked with
the sibling-borrowing assumption I1 (`it4-assumptions.toml`). The plant adds cooled EGR, an
exhaust throttle and the exhaust filter (DOC + DPF) to engine 1's topology
(`deere-4045-it4-below-130kw.plant.toml`).

The calibration rating is 4045HFC92_C (Heavy Duty, 86 kW at 2200 rpm, engine 1's rating);
the other eleven curves are held out (`ratings` group). The aftertreatment set
(`<variant>.aftertreatment.toml`) carries the DOC/DPF, soot, ash and service parameters of
the slow-clock filter model in `esim-wear`.
"""

from __future__ import annotations

import dataclasses
import itertools
import math
import re
import tomllib
from pathlib import Path

from ..facts import Fact, FactError
from ..paramset import Group, Leaf, ParamSet, load_assumptions
from ..units import to_si
from . import deere_4045 as e1

VARIANT = "deere-4045-it4-below-130kw"
MODEL_DIR = e1.MODEL_DIR
ASSUMPTIONS = f"{MODEL_DIR}/it4-assumptions.toml"
CAL = "4045HFC92_C"
CAL_CURVE = "C"
CURVES = "ABCDEFGHIJKL"
# The 4-valve sibling (4045HF485) whose valve timing, lift and flow coefficients stand in
# for the 4-valve Interim Tier 4 head, and the Final Tier 4 sibling (4045HFC04) whose
# exhaust throttle characteristic gives the shape of the IT4 throttle (I1, I4).
SIBLING_4V = "deere-4045-4v-vgt-egr-t3"
SIBLING_FT4 = "deere-4045-hfc04-ft4"
SIBLING_LIFT_PATH = (
    "data/reference/zheng-2009-tamu-msc-biodiesel-cycle-simulation-jd4045/valve_lift.toml"
)
LIFT_SHAPE_KNOTS = 65
# Mass of CO2 per mass of fuel burned with which the certified CO2 gives the fuel of the
# certification tests (the figure of the audit ledger, I17).
CO2_PER_FUEL = 3.16
# Sources that document the IT4 variant itself; a leaf citing any other Deere source carries
# engine 1's value (I1).
IT4_SOURCES = (
    "deere-ctm114619-4045-it4-below-130kw-2015",
    "deere-4045hfc92-",
    # Documents that print rows of the 4045HFC92 or of its engine family: mass elastic
    # data, the exhaust system guideline, the family's certification record.
    "deere-ag26-mass-elastic-",
    "deere-ag17-exhaust-system-",
    "epa-nonroad-ci-certification-2011-present-deere-4045",
)
# Molar mass of air (kg/mol), for the test density.
M_AIR_KG_PER_MOL = 0.0289647
R_U_J_PER_MOL_K = 8.314462618


def _own(ref: str) -> bool:
    return any(f"[{s}" in ref for s in IT4_SOURCES) or "liu-diesel2" in ref


class It4Builder(e1.Builder):
    """Engine 1's builder with the IT4 facts first and engine 1's as the labelled fallback."""

    variant: str = VARIANT

    def __init__(self, repo_root: Path) -> None:
        self.it4_assumptions = load_assumptions(repo_root / ASSUMPTIONS)
        super().__init__(repo_root)
        for aid, a in self.it4_assumptions.items():
            if aid in self.assumptions:
                raise FactError(f"assumption {aid} in both assumption files")
            self.assumptions[aid] = a

    def fact(self, key: str, condition: str | None = None, variant: str = e1.VARIANT) -> Fact:
        """The IT4 fact for `key` (the calibration curve's where the curves disagree), else
        engine 1's; another explicit variant is looked up as asked. Always routes through
        `FactBase.get` so `verification != 'none'`, canonical selection, and unit/pressure_ref
        agreement are enforced."""
        if variant != e1.VARIANT:
            return self.facts.get(key, variant, condition=condition)
        # First check whether IT4 has any facts matching `key` and `condition` (raises immediately
        # if only unverified entries exist).
        own = self.facts.all(key, VARIANT, condition=condition)
        if own:
            # Prefer calibration curve if present among IT4 facts.
            cal_pred = lambda f: CAL in f.condition  # noqa: E731
            cal_matches = [f for f in own if cal_pred(f)]
            if cal_matches:
                return self.facts.get(key, VARIANT, condition=condition, predicate=cal_pred)
            try:
                return self.facts.get(key, VARIANT, condition=condition)
            except FactError:
                pass
        return self.facts.get(key, e1.VARIANT, condition=condition)

    def thermostat_start_open(self) -> Fact:
        return self.facts.get("cooling.thermostat.start_open", VARIANT, exact_condition="")

    def thermostat_full_open(self) -> Fact:
        return self.facts.get("cooling.thermostat.full_open", VARIANT, exact_condition="")

    def oil_pressure_ref(self) -> Fact:
        return self.facts.get("lube.oil_pressure", VARIANT, condition="rated speed")

    def coolant_derate_16(self) -> Fact:
        return self.facts.get("ecu.derate.coolant_temp", VARIANT, condition="000110.16")

    def coolant_derate_00(self) -> Fact:
        return self.facts.get("ecu.derate.coolant_temp", VARIANT, condition="000110.00")

    def it4(self, key: str, curve: str = CAL_CURVE) -> Fact:
        return self.facts.get(key, VARIANT, condition=f"4045HFC92_{curve}")

    def own(self, key: str) -> Fact:
        return self.facts.get(key, VARIANT)


def build(repo_root: Path) -> dict[str, ParamSet]:
    """The parameter set and the aftertreatment set of the IT4 variant, by path."""
    b = It4Builder(repo_root)
    ps = ParamSet(
        meta={
            "variant": VARIANT,
            "facts_digest": b.facts.digest(),
            "builder": "esim_params 0.1.0",
            "assumptions": f"{MODEL_DIR}/assumptions.toml, {ASSUMPTIONS}",
            "references": e1.REFERENCE_PATH,
        }
    )
    # The LiU reference set is engine 1's file; the groups written into it here are dropped.
    ref = ParamSet(meta={})
    e1._gas(b, ps.group("gas", "gas"))
    e1._conditions(b, ps.group("conditions", "conditions"))
    e1._rated(b, ps.group("rated", "targets"))
    e1._full_load(b, ps.group("full_load", "table"))
    e1._volumes(b, ps)
    e1._orifices(b, ps)
    e1._cac(b, ps.group("cac_hx", "heat_exchanger"), ps.group("cac_design", "design"))
    e1._wall(b, ps.group("wall_em", "wall"), ps.group("manifold_design", "design"))
    e1._turbo(b, ps, ref, wastegate=("I25", "I26"))
    _turbo_base_it4(b, ps.groups["turbo_base"])
    _wastegate_crack(b, ps.groups["wg_reg"])
    e1._cylinders(b, ps.group("cyl", "cylinders"), ref.group("cyl", "cylinders"))
    e1._crank(b, ps.group("crank", "crank"))
    e1._crank_angle(b, ps.group("ca", "crank_angle"))
    _valves_4v(b, ps.groups["ca"])
    e1._thermal(b, ps.group("thermal", "thermal"), ps.group("thermal_design", "design"))
    e1._controller(b, ps.group("controller", "controller"))
    e1._dyno(b, ps.group("dyno", "dyno"))
    e1._sensor(b, ps.group("sensor", "sensor"))
    e1._ecu(b, ps.group("ecu", "ecu"))
    _ecu_it4(b, ps.groups["ecu"])
    _rated_it4(b, ps.groups["rated"])
    _exhaust_line(b, ps)
    _egr(b, ps)
    _ratings(b, ps.group("ratings", "table"))
    _mark_borrowed(ps)
    at = _aftertreatment(b)
    _mark_borrowed(at)
    unused = sorted(set(b.it4_assumptions) - b.used)
    if unused:
        ps.meta["assumptions_not_in_parameters"] = ", ".join(unused)
    return {
        f"{MODEL_DIR}/{VARIANT}.params.toml": ps,
        f"{MODEL_DIR}/{VARIANT}.aftertreatment.toml": at,
    }


def _mark_borrowed(ps: ParamSet) -> None:
    """Leaves that carry an engine 1 (or other sibling) fact become I1 assumptions: class
    `fact` turns into `assumed` with the reference kept; `derived` gains I1."""
    for g in ps.groups.values():
        for key, leaf in list(g.leaves.items()):
            foreign = [f for f in leaf.facts if not _own(f)]
            if not foreign:
                continue
            if leaf.cls == "fact":
                note = "engine 1 value, sibling borrowing (I1)"
                g.leaves[key] = dataclasses.replace(
                    leaf,
                    cls="assumed",
                    assumptions=(*leaf.assumptions, "I1"),
                    note=f"{leaf.note}; {note}" if leaf.note else note,
                )
            elif "I1" not in leaf.assumptions:
                g.leaves[key] = dataclasses.replace(leaf, assumptions=(*leaf.assumptions, "I1"))


def _turbo_base_it4(b: It4Builder, base: Group) -> None:
    """LiU Diesel 2 steady-state point B as the IT4 scaling base point (I27)."""
    for i, (key, unit) in enumerate(
        (
            ("w_kg_per_s", "kg/s"),
            ("p_out_pa", "Pa"),
            ("omega_rad_per_s", "rad/s"),
            ("t_em_k", "K"),
        )
    ):
        base.leaves[key] = b.assumed("I27", b.a_num("I27", i), unit)


def _cond_deg_c(f: Fact) -> float:
    m = re.search(r"at ([0-9.]+) degC", f.condition)
    if m is None:
        raise FactError(f"{f.ref()}: no temperature in condition {f.condition!r}")
    return to_si(float(m.group(1)), "degC")[0]


def _ecu_it4(b: It4Builder, g: Group) -> None:
    """Replaces the borrowed Tier 3 coolant protection temperatures (111/113 degC) with
    CTM114619's own IT4 derate/shutdown temperatures (114/116 degC)."""
    f15 = b.fact("ecu.dtc.coolant_temp.slightly_high")
    f16 = b.coolant_derate_16()
    f00 = b.coolant_derate_00()
    g.leaves["coolant_k"] = b.derived(
        [b.si(f15), _cond_deg_c(f16), _cond_deg_c(f00)],
        "K",
        "110 degC slightly high (Tier 3 CTM502, I1), 114 degC moderately high (000110.16) "
        "and 116 degC extremely high (000110.00) from CTM114619",
        facts=(f15, f16, f00),
    )


def _rated_it4(b: It4Builder, g: Group) -> None:
    """Rated targets of the calibration curve that engine 1's builder takes from other keys:
    power from the curve's table, the air flow from its mass flow, the clean filter drop,
    and engine 1's 22 kW at 2200 rpm friction power (I1) rather than the 4045HFC92 sheet's
    33 kW (which is incompatible with the 12-curve Willans line as rubbing friction)."""
    table = b.it4("rating.full_load_curve")
    cols = table.columns or ()
    power = to_si(float(table.value[0][cols.index("power_kw")]), table.column_unit("power_kw"))[0]
    g.leaves["power_w"] = Leaf(power, "W", "fact", facts=(table.ref(),), note="rated row")
    mdot = b.it4("air.intake_mass_flow")
    baro, t_air = b.fact("rating.test_barometer"), b.fact("rating.test_air_temp")
    rho = b.si(baro) * M_AIR_KG_PER_MOL / (R_U_J_PER_MOL_K * b.si(t_air))
    g.leaves["vdot_air_m3_per_s"] = b.derived(
        b.si(mdot) / rho,
        "m3/s",
        "published air mass flow / dry-air density at the test barometer and air temperature: "
        "the volume flow at the test conditions that the calibration converts back",
        facts=(mdot, baro, t_air),
    )
    g.leaves["dp_filter_clean_pa"] = b.fact_leaf(
        b.it4("aftertreatment.exhaust_filter.pressure_drop_clean"),
        note="clean exhaust filter (DOC + DPF) at the rated exhaust flow",
    )
    f_mot_2200 = b.facts.get("rating.friction_power", e1.VARIANT, condition="2200")
    g.leaves["p_mot_sibling_w"] = b.fact_leaf(
        f_mot_2200,
        note="4045HF285 86 kW / 2200 rpm calibration-twin friction power (I1): calibrates a0 "
        "at rated speed because the 4045HFC92 printed 33 kW exceeds the 12-curve Willans-line "
        "loss",
    )
    g.leaves.pop("omega_mot_sibling_rad_per_s", None)


def _exhaust_line(b: It4Builder, ps: ParamSet) -> None:
    """Exhaust throttle, exhaust filter and their volumes; areas are derived by the
    calibration from the rated exhaust flow."""
    for i, name in enumerate(["tt", "fo"]):
        g = ps.group(f"vol_{name}", "volume")
        g.leaves["v_m3"] = b.assumed("I9", b.a_num("I9", i), "m3")
    for name in ["exh_throttle", "dpf"]:
        g = ps.group(name, "orifice")
        g.leaves["cd"] = b.assumed("E5", b.a_num("E5"), "1")
        g.leaves["pi_lin"] = b.assumed("E6", b.a_num("E6"), "1")
    f_closed = b.a_num("I4")
    ps.groups["exh_throttle"].leaves["closed_area_fraction"] = b.assumed("I4", f_closed, "1")
    # Area against command from the sibling's measured characteristic: the command runs
    # from fully open (0) to the position whose effective area is the fraction I4 (1).
    curve = b.facts.get("air.exhaust_throttle.discharge_coefficient", SIBLING_FT4)
    pos = [float(r[0]) for r in curve.value]
    cd = [float(r[1]) for r in curve.value]
    target = f_closed * cd[-1]
    p_closed = pos[0]
    points = list(zip(pos, cd, strict=True))
    for (p0, c0), (p1, c1) in itertools.pairwise(points):
        if c0 <= target < c1:
            p_closed = p0 + (p1 - p0) * (target - c0) / (c1 - c0)
    knots = [((1.0 - p) / (1.0 - p_closed), c / cd[-1]) for p, c in points if p > p_closed]
    knots = [*sorted(knots), (1.0, f_closed)]
    for i, (key, what) in enumerate((("area_curve_cmd", "command"), ("area_curve_scale", "area"))):
        ps.groups["exh_throttle"].leaves[key] = b.derived(
            [k[i] for k in knots],
            "1",
            f"{what} at the points of the sibling's throttle characteristic (effective "
            "area over fully open against position), the command running linearly in "
            "position from fully open to the position whose area fraction is I4",
            facts=(curve,),
            assumptions=("I4",),
        )
    d = ps.group("exhaust_design", "design")
    d.leaves["dp_throttle_open_pa"] = b.assumed("I3", b.a_num("I3"), "Pa")
    d.leaves["filter_in_test_backpressure"] = b.assumed("I2", b.a_num("I2"), "1")
    act = ps.group("act_exh_throttle", "actuator")
    act.leaves["tau_s"] = b.assumed("I8", b.a_num("I8", 1), "s")
    act.leaves["x_min"] = b.derived(0.0, "1", "throttle open (command 0)")
    act.leaves["x_max"] = b.derived(1.0, "1", "throttle at its most closed position (I4)")


def _lift_shape(
    points: list[list[float]], n: int = LIFT_SHAPE_KNOTS
) -> tuple[float, float, list[float]]:
    """Resamples a digitised `(angle_deg, lift_mm)` curve onto `n` uniform fractions of
    its open duration, normalised to peak 1 with exact zero end points."""
    a0, a1 = float(points[0][0]), float(points[-1][0])
    span = a1 - a0
    peak = max(float(p[1]) for p in points)
    xs = [float(p[0]) for p in points]
    ys = [float(p[1]) for p in points]
    knots: list[float] = []
    j = 0
    for i in range(n):
        if i == 0 or i == n - 1:
            knots.append(0.0)
            continue
        ang = a0 + span * i / (n - 1)
        while j + 2 < len(xs) and xs[j + 1] < ang:
            j += 1
        t = (ang - xs[j]) / (xs[j + 1] - xs[j])
        knots.append(max(0.0, (ys[j] + t * (ys[j + 1] - ys[j])) / peak))
    m = max(knots)
    return a0, a1, [v / m for v in knots]


def _interp_table(rows: list[list[float]], x: float) -> float:
    """Linear interpolation in a two-column strictly increasing table; clamps outside bounds."""
    if not rows:
        raise ValueError("empty interpolation table")
    pts = [(float(r[0]), float(r[1])) for r in rows]
    for (x0, _), (x1, _) in itertools.pairwise(pts):
        if x1 <= x0:
            raise ValueError(f"table knots are not strictly increasing: {x0} >= {x1}")
    if x <= pts[0][0]:
        return pts[0][1]
    for (x0, y0), (x1, y1) in itertools.pairwise(pts):
        if x0 <= x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return pts[-1][1]


def _wastegate_crack(b: It4Builder, wg_reg: Group) -> None:
    """PWX wastegate opening pressure from CTM114619's overboost fault limit (000102.16).

    CTM114619 p.862 states that DTC 000102.16 (160 kPa gauge intake manifold pressure,
    p.1985) is intended to identify a problem or incorrect adjustment of the wastegate
    turbocharger actuator. Adding the rated CAC pressure drop gives the compressor outlet
    gauge pressure at full wastegate opening; subtracting the actuator travel span (I26)
    gives the opening (crack) pressure.
    """
    p_hi = b.own("ecu.dtc.intake_manifold_pressure.moderately_high")
    p_amb = b.fact("rating.test_barometer")
    dp_cac = b.fact("air.cac.pressure_drop.max")
    p_span = b.a_num("I26")
    # `b.si(p_hi)` converts the gauge fact to absolute using the test barometer; `wg_reg`
    # senses compressor outlet gauge pressure (`co - amb`), so subtract `p_amb` back out.
    wg_reg.leaves["p_crack_pa"] = b.derived(
        b.si(p_hi) - b.si(p_amb) + b.si(dp_cac) - p_span,
        "Pa",
        "PWX moderately high boost fault limit (000102.16, 160 kPa gauge) plus rated "
        "CAC drop minus wastegate actuator travel span (I26): full opening at the "
        "overboost fault threshold",
        facts=(p_hi, p_amb, dp_cac),
        assumptions=("I25", "I26"),
    )


def _valves_4v(b: It4Builder, g: Group) -> None:
    """4-valve head geometry from CTM114619 (own facts, scaled by sqrt(2) for the exact
    equivalent single valve of a pair), paired with the 4-valve sibling's digitised lift
    profiles and throat-referenced exhaust flow curve (I1)."""
    valves = b.own("geometry.valves_per_cylinder")
    r2 = math.sqrt(2.0)
    dims: dict[str, tuple[float, tuple[Fact, ...]]] = {}
    for valve, tag in (("intake", "iv"), ("exhaust", "ev")):
        d_lo = b.own(f"geometry.valve_head_diameter.{valve}.min")
        d_hi = b.own(f"geometry.valve_head_diameter.{valve}.max")
        d_one = 0.5 * (b.si(d_lo) + b.si(d_hi))
        l_lo = b.own(f"geometry.valve_lift.{valve}.min")
        l_hi = b.own(f"geometry.valve_lift.{valve}.max")
        l_one = 0.5 * (b.si(l_lo) + b.si(l_hi))
        dims[f"d_{tag}"] = (d_one, (d_lo, d_hi))
        dims[f"l_{tag}"] = (l_one, (l_lo, l_hi))
        g.leaves[f"d_{tag}_m"] = b.derived(
            r2 * d_one,
            "m",
            f"sqrt(2) x midpoint of CTM114619 {valve} valve head diameter "
            f"({d_lo.number()}-{d_hi.number()} mm): exact equivalent single valve of a pair",
            facts=(valves, d_lo, d_hi),
        )
        g.leaves[f"l_{tag}_m"] = b.derived(
            r2 * l_one,
            "m",
            f"sqrt(2) x midpoint of CTM114619 {valve} valve lift "
            f"({l_lo.number()}-{l_hi.number()} mm): exact equivalent single valve of a pair",
            facts=(valves, l_lo, l_hi),
        )
    events = b.facts.get("geometry.valve_events", SIBLING_4V)
    lift_doc = tomllib.loads((b.root / SIBLING_LIFT_PATH).read_text(encoding="utf-8"))
    for valve, tag in (("intake", "iv"), ("exhaust", "ev")):
        a0, a1, shape = _lift_shape(lift_doc[valve]["points"])
        g.leaves[f"{tag}o_deg"] = b.derived(
            a0,
            "deg",
            f"start angle of the 4-valve sibling's digitised {valve} lift curve "
            f"({SIBLING_LIFT_PATH}), after firing top dead centre",
            facts=(events,),
        )
        g.leaves[f"{tag}c_deg"] = b.derived(
            a1,
            "deg",
            f"closing angle of the 4-valve sibling's digitised {valve} lift curve "
            f"({SIBLING_LIFT_PATH}), after firing top dead centre",
            facts=(events,),
        )
        g.leaves[f"{tag}_lift_shape"] = b.derived(
            shape,
            "1",
            f"normalised {valve} lift profile of the 4-valve sibling resampled onto "
            f"{LIFT_SHAPE_KNOTS} uniform knots ({SIBLING_LIFT_PATH})",
            facts=(events,),
        )
    # Zheng (2009) Table 16 prints GT-Power's valve-seat-area flow coefficient C_f(L/D_seat)
    # (peak L/D_seat = 9.98 / 28.50 = 0.350 lies inside Table 16's 0..0.403 domain). Convert
    # peak-lift effective area C_f * pi * D_seat^2 / 4 onto esim-cycle's head-referenced
    # harmonic curtain/port formula C_d * pi * D_head * L / sqrt(1 + (4 L / D_head)^2).
    flow = b.facts.get("air.valve_flow_coefficient.exhaust", SIBLING_4V)
    s_lo = b.own("geometry.valve_seat_insert_id.exhaust.min")
    s_hi = b.own("geometry.valve_seat_insert_id.exhaust.max")
    d_seat_ev = 0.5 * (b.si(s_lo) + b.si(s_hi))
    d_ev_one, d_ev_facts = dims["d_ev"]
    l_ev_one, l_ev_facts = dims["l_ev"]
    cf_peak = _interp_table(flow.value, l_ev_one / d_seat_ev)
    a_seat = math.pi * d_seat_ev * d_seat_ev / 4.0
    a_geom = math.pi * d_ev_one * l_ev_one / math.hypot(1.0, 4.0 * l_ev_one / d_ev_one)
    g.leaves["cd_ev"] = b.derived(
        cf_peak * a_seat / a_geom,
        "1",
        f"4-valve sibling exhaust flow coefficient C_f = {cf_peak:.4f} at peak "
        f"L/D_seat = {l_ev_one / d_seat_ev:.4f} (Table 16) converted from seat throat area "
        f"(28.50 mm ID) to head-referenced curtain/port area (35.50 mm head, 9.98 mm lift)",
        facts=(flow, s_lo, s_hi, *d_ev_facts, *l_ev_facts),
    )


def _egr(b: It4Builder, ps: ParamSet) -> None:
    g = ps.group("egr", "orifice")
    g.leaves["area_m2"] = b.assumed("I5", b.a_num("I5"), "m2")
    g.leaves["cd"] = b.assumed("E5", b.a_num("E5"), "1")
    g.leaves["pi_lin"] = b.assumed("E6", b.a_num("E6"), "1")
    hx = ps.group("egr_hx", "heat_exchanger")
    hx.leaves["mixed_hot"] = b.assumed("A3", b.a_num("A3"), "1")
    hx.leaves["beta_hot"] = b.assumed("A6", b.a_num("A6", 0), "1")
    hx.leaves["n_hot"] = b.assumed("A4", b.a_num("A4"), "1")
    hx.leaves["n_cold"] = b.assumed("A4", b.a_num("A4"), "1")
    d = ps.group("egr_design", "design")
    d.leaves["eps"] = b.assumed("I10", b.a_num("I10", 0), "1")
    d.leaves["coolant_fraction"] = b.assumed("I10", b.a_num("I10", 1), "1")
    d.leaves["fraction_rated"] = b.assumed("I6", b.a_num("I6", 0), "1")
    d.leaves["fraction_low"] = b.assumed("I6", b.a_num("I6", 1), "1")
    d.leaves["omega_low_rad_per_s"] = b.assumed("I6", b.a_num("I6", 2), "rad/s")
    d.leaves["u_ref_rated"] = b.assumed("I7", b.a_num("I7"), "1")
    act = ps.group("act_egr", "actuator")
    act.leaves["tau_s"] = b.assumed("I8", b.a_num("I8", 0), "s")
    act.leaves["x_min"] = b.derived(0.0, "1", "valve closed (normally closed valve, fact)")
    act.leaves["x_max"] = b.derived(1.0, "1", "valve fully open")
    b.own("air.egr.valve_default")


def _ratings(b: It4Builder, g: Group) -> None:
    """The twelve rated points: calibration curve C and eleven held-out curves."""
    cols: dict[str, list[float]] = {
        k: []
        for k in (
            "omega_rad_per_s",
            "torque_n_m",
            "bsfc_kg_per_j",
            "power_w",
            "p_im_pa",
            "w_air_kg_per_s",
            "w_fuel_kg_per_s",
            "t_exh_k",
            "t_co_k",
            "dp_filter_pa",
            "filter_size",
            "q_rej_w",
            "q_cac_w",
            "calibration",
        )
    }
    refs_by_col: dict[str, list[str]] = {k: [] for k in cols}
    for c in CURVES:
        t = b.it4("rating.full_load_curve", c)
        row = t.value[0]
        cols_t = t.columns or ()
        rpm = float(row[cols_t.index("speed")])
        cols["omega_rad_per_s"].append(to_si(rpm, t.column_unit("speed"))[0])
        cols["torque_n_m"].append(
            to_si(float(row[cols_t.index("torque_nm")]), t.column_unit("torque_nm"))[0]
        )
        cols["bsfc_kg_per_j"].append(
            to_si(
                float(row[cols_t.index("bsfc_g_per_kwh")]),
                t.column_unit("bsfc_g_per_kwh"),
            )[0]
        )
        cols["power_w"].append(
            to_si(float(row[cols_t.index("power_kw")]), t.column_unit("power_kw"))[0]
        )
        for col in ("omega_rad_per_s", "torque_n_m", "bsfc_kg_per_j", "power_w"):
            refs_by_col[col].append(t.ref())
        for key, col in (
            ("air.intake_manifold_pressure", "p_im_pa"),
            ("air.intake_mass_flow", "w_air_kg_per_s"),
            ("fuel.consumption", "w_fuel_kg_per_s"),
            ("air.exhaust_temp", "t_exh_k"),
            ("air.compressor_outlet_temp", "t_co_k"),
            ("aftertreatment.exhaust_filter.pressure_drop_clean", "dp_filter_pa"),
            ("cooling.heat_rejection", "q_rej_w"),
            ("cooling.cac_heat_rejection", "q_cac_w"),
        ):
            f = b.it4(key, c)
            cols[col].append(b.si(f))
            refs_by_col[col].append(f.ref())
        size = b.it4("aftertreatment.exhaust_filter.size", c)
        cols["filter_size"].append(size.number())
        refs_by_col["filter_size"].append(size.ref())
        cols["calibration"].append(1.0 if c == CAL_CURVE else 0.0)
    for k, v in cols.items():
        if k == "calibration":
            g.leaves[k] = b.derived(
                v, "1", f"1 for the calibration curve {CAL}, 0 for the eleven held-out curves"
            )
        elif k == "filter_size":
            g.leaves[k] = Leaf(v, "1", "fact", facts=tuple(refs_by_col[k]))
        else:
            unit = {
                "omega_rad_per_s": "rad/s",
                "torque_n_m": "N m",
                "bsfc_kg_per_j": "kg/J",
                "power_w": "W",
                "p_im_pa": "Pa",
                "w_air_kg_per_s": "kg/s",
                "w_fuel_kg_per_s": "kg/s",
                "t_exh_k": "K",
                "t_co_k": "K",
                "dp_filter_pa": "Pa",
                "q_rej_w": "W",
                "q_cac_w": "W",
            }[k]
            note = "curves A-L in order; gauge pressures referred to the test barometer"
            g.leaves[k] = Leaf(v, unit, "fact", facts=tuple(refs_by_col[k]), note=note)


def _aftertreatment(b: It4Builder) -> ParamSet:
    """DOC/DPF, soot, ash, regeneration and service parameters of the filter model."""
    at = ParamSet(
        meta={
            "variant": VARIANT,
            "facts_digest": b.facts.digest(),
            "builder": "esim_params 0.1.0",
            "assumptions": f"{MODEL_DIR}/assumptions.toml, {ASSUMPTIONS}",
        }
    )
    f = at.group("filter", "design")
    d_m, l_m = b.a_num("I11", 0), b.a_num("I11", 1)
    f.leaves["d_m"] = b.assumed("I11", d_m, "m")
    f.leaves["l_m"] = b.assumed("I11", l_m, "m")
    f.leaves["cells_per_m2"] = b.assumed("I12", b.a_num("I12", 0), "1/m2")
    f.leaves["wall_m"] = b.assumed("I12", b.a_num("I12", 1), "m")
    f.leaves["cell_m"] = b.assumed("I12", b.a_num("I12", 2), "m")
    f.leaves["friction_factor"] = b.assumed("I13", b.a_num("I13"), "1")
    mu, t_mu, n_mu = (b.a_num("I24", i) for i in range(3))
    f.leaves["mu_ref_pa_s"] = b.assumed("I24", mu, "Pa s")
    f.leaves["t_mu_ref_k"] = b.assumed("I24", t_mu, "K")
    f.leaves["mu_exponent"] = b.assumed("I24", n_mu, "1")
    dia = b.own("aftertreatment.exhaust_filter.diameter")
    length = b.own("aftertreatment.exhaust_filter.length")
    f.leaves["canister_d_m"] = b.fact_leaf(dia, note="size 2 canister, checks I11")
    f.leaves["canister_l_m"] = b.fact_leaf(length, note="size 2 canister, checks I11")
    f.leaves["inlet_temp_drop_max_k"] = b.fact_leaf(
        b.own("aftertreatment.exhaust_filter.inlet_temp_drop.max"),
        note="engine to filter; the model takes none (upper bound of the error)",
    )
    f.leaves["exhaust_restriction_max_pa"] = b.fact_leaf(
        b.own("air.exhaust_restriction.max"),
        note="maximum allowable exhaust restriction: the functional limit of a loaded filter",
    )
    s = at.group("soot", "design")
    k_cake, rho_pm, s_p = (b.a_num("I14", i) for i in range(3))
    s.leaves["k_cake_m2"] = b.assumed("I14", k_cake, "m2")
    s.leaves["rho_kg_per_m3"] = b.assumed("I14", rho_pm, "kg/m3")
    s.leaves["s_p_per_m"] = b.assumed("I14", s_p, "1/m")
    for i, (key, unit) in enumerate(
        [
            ("a_o2_m_per_s_k", "m/(s K)"),
            ("e_o2_j_per_mol", "J/mol"),
            ("a_no2_m_per_s_k", "m/(s K)"),
            ("e_no2_j_per_mol", "J/mol"),
            ("alpha_o2", "1"),
            ("alpha_no2", "1"),
        ]
    ):
        s.leaves[key] = b.assumed("I15", b.a_num("I15", i), unit)
    s.leaves["soot_per_fuel"] = b.assumed("I16", b.a_num("I16"), "1")
    nox = [
        b.facts.get("combustion.certified_nox", VARIANT, condition=c)
        for c in ("steady-state", "transient")
    ]
    co2 = [
        b.facts.get("combustion.certified_co2", VARIANT, condition=c)
        for c in ("steady-state", "transient")
    ]
    per_fuel = [CO2_PER_FUEL * n.number() / c.number() for n, c in zip(nox, co2, strict=True)]
    s.leaves["nox_per_fuel"] = b.derived(
        round(sum(per_fuel) / len(per_fuel), 4),
        "1",
        "certified NOx over the fuel of the same test (certified CO2 / 3.16 g CO2 per g "
        "fuel), mean of the steady-state and the transient test, rounded to 0.1 g/kg; the "
        "family has no NOx aftertreatment, so certified NOx is engine-out NOx; cycle "
        "averages applied at every mode",
        facts=(*nox, *co2),
    )
    doc = at.group("doc", "design")
    doc.leaves["no2_fraction_max"] = b.assumed("I18", b.a_num("I18", 0), "1")
    doc.leaves["no2_t_k"] = b.assumed(
        "I18", [to_si(b.a_num("I18", i), "degC")[0] for i in range(1, 5)], "K"
    )
    tmin = b.own("aftertreatment.regeneration.doc_temp.min")
    doc.leaves["t_dosing_min_k"] = b.fact_leaf(
        tmin, note="dosing starts above this DOC temperature"
    )
    r = at.group("regen", "design")
    trig, end, deep, t_reg, eta, dur = (b.a_num("I19", i) for i in range(6))
    r.leaves["trigger_kg_per_m3"] = b.assumed("I19", trig, "kg/m3", note="4 g/L")
    r.leaves["end_kg_per_m3"] = b.assumed("I19", end, "kg/m3")
    r.leaves["end_deep_kg_per_m3"] = b.assumed("I19", deep, "kg/m3")
    r.leaves["t_k"] = b.assumed("I19", to_si(t_reg, "degC")[0], "K")
    r.leaves["eta_dosing"] = b.assumed("I19", eta, "1")
    r.leaves["duration_max_s"] = b.assumed("I19", dur, "s")
    r.leaves["interval_max_s"] = b.fact_leaf(
        b.own("aftertreatment.regeneration.max_interval"),
        note="time-based backstop: a regeneration at the latest this long after the last",
    )
    lo, hi = b.own("aftertreatment.dpf.regen_temp.min"), b.own("aftertreatment.dpf.regen_temp.max")
    r.leaves["t_min_k"] = b.fact_leaf(lo)
    r.leaves["t_max_k"] = b.fact_leaf(hi)
    every = b.facts.get("aftertreatment.regeneration.deep_clean_every", VARIANT)
    r.leaves["deep_every"] = Leaf(every.number(), "1", "fact", facts=(every.ref(),))
    r.leaves["estimator_dp_based"] = b.assumed("I20", b.a_num("I20"), "1")
    a = at.group("ash", "design")
    sa = b.facts.get("lube.oil_sulfated_ash.max", VARIANT)
    assert sa.unit is not None
    a.leaves["sulfated_ash_fraction"] = b.derived(
        to_si(sa.number(), sa.unit)[0],
        "1",
        "the oil's largest permitted sulfated ash (percent / 100)",
        facts=(sa,),
    )
    retained, fuel_ash, cv = (b.a_num("I21", i) for i in range(3))
    a.leaves["retained_fraction"] = b.assumed("I21", retained, "1")
    a.leaves["fuel_ash_per_fuel"] = b.assumed("I21", fuel_ash, "1")
    a.leaves["consumption_cv"] = b.assumed("I21", cv, "1")
    a.leaves["consumption_per_fuel"] = b.assumed("DG3", b.a_num("DG3"), "1")
    b.a("I1")
    rho_a, k_a, plug = (b.a_num("I22", i) for i in range(3))
    a.leaves["rho_kg_per_m3"] = b.assumed("I22", rho_a, "kg/m3")
    a.leaves["k_layer_m2"] = b.assumed("I22", k_a, "m2")
    a.leaves["plug_share"] = b.assumed("I22", plug, "1")
    sv = at.group("service", "costs")
    oem = b.own("maintenance.dpf_ash_clean.interval")
    sv.leaves["oem_interval_s"] = b.fact_leaf(oem, note="at least, engines below 130 kW")
    parts, t_s, factor, t_fail = (b.a_num("I23", i) for i in range(4))
    sv.leaves["clean_parts"] = b.assumed("I23", parts, "1")
    sv.leaves["clean_time_s"] = b.assumed("I23", t_s, "s")
    sv.leaves["failure_factor"] = b.assumed("I23", factor, "1")
    sv.leaves["failure_time_s"] = b.assumed("I23", t_fail, "s")
    sv.leaves["labour_per_s"] = b.assumed("MC1", b.a_num("MC1"), "1/s")
    sv.leaves["downtime_per_s"] = b.assumed("MC2", b.a_num("MC2"), "1/s")
    sv.leaves["fuel_price"] = b.assumed("MC14", b.a_num("MC14"), "1")
    sv.leaves["lost_output_per_joule"] = b.assumed("MC15", b.a_num("MC15"), "1")
    return at
