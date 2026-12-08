"""The isolability matrix (faults and harness design, Section 6): every catalogued fault and
combination at every operating point, against a fault-free twin with the same seed; the
signature of each in the measured, diagnostic and datalink signals against noise; isolable
pairs; and the truth residuals that tell a sensor fault from an engine fault."""

from __future__ import annotations

import math
import os
import re
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from esim_busclient.j1939 import classify, split_id
from esim_conformance import runner

from . import logs
from .catalogue import DT466, IT4, S60, VARIANT, Catalogue, Point, Row, scenario

SEED = 21
ONSET_S = 5.0
DURATION_S = 65.0
WINDOW_S = (45.0, 65.0)
# A signal responds when |Δ| exceeds its bound in this share of the window's samples (the
# sign is then the signal's entry); a smaller share above the bound is intermittent.
SHARE = 0.8
SHARE_INTERMITTENT = 0.2
NOISE_K = 4.0
# A detection holds for this long (s).
HOLD_S = 1.0

# The signals a diagnostic method sees in the measured log: (column, label, floor), the floor
# being about one ADC step in the processed unit (sensors design, Section 4.4); the fuel
# command's floor is relative to its value at the point.
MEASURED: tuple[tuple[str, str, float], ...] = (
    ("ect.value", "ECT", 0.1),
    ("fuel_t.value", "FuelT", 0.1),
    ("mat.value", "MAT", 0.1),
    ("map.value", "MAP", 200.0),
    ("oil_p.value", "OilP", 500.0),
    ("rail_p.value", "Rail", 1.0e5),
    ("bap.value", "BAP", 100.0),
    ("sup1.value", "Sup1", 3.0e-3),
    ("sup2.value", "Sup2", 3.0e-3),
    ("sup3.value", "Sup3", 3.0e-3),
    ("ecu.speed_rad_per_s", "Speed", 0.01),
    ("ecu.q_cmd_kg", "Fuel", 1.0e-3),
    ("ecu.derate", "Derate", 1.0e-3),
)
# Channels with a truth location, for the residuals.
RESIDUAL_CHANNELS = (
    "ect",
    "fuel_t",
    "mat",
    "map",
    "oil_p",
    "rail_p",
    "bap",
    "sup1",
    "sup2",
    "sup3",
)
# Crank-segment accelerations by cylinder in firing order (crank-angle design, 7.3).
SEGMENT_FLOOR = 1.0e-3
DIAGNOSIS = (*(label for _, label, _ in MEASURED), "Crank", "DTC", "Bus rate", "Bus vs ECU")


def _celsius(m: dict[str, np.ndarray], ch: str) -> np.ndarray:
    return m[f"{ch}.value"] - 273.15


# Published SPNs and the controller's value they carry (sensors design, Section 5.8), in the
# J1939 unit, for the bus-versus-controller check.
BUS_VALUES = {
    110: lambda m: _celsius(m, "ect"),
    174: lambda m: _celsius(m, "fuel_t"),
    105: lambda m: _celsius(m, "mat"),
    102: lambda m: np.maximum(m["map.value"] - m["bap.value"], 0.0) / 1.0e3,
    100: lambda m: m["oil_p.value"] / 1.0e3,
    108: lambda m: m["bap.value"] / 1.0e3,
    157: lambda m: m["rail_p.value"] / 1.0e6,
    190: lambda m: m["ecu.speed_rad_per_s"] * 30.0 / math.pi,
}


@dataclass(frozen=True)
class Profile:
    """What the matrix reads of one engine: the measured signals `(column, label, floor)`,
    the channels with a truth location for the residuals, and the published SPNs with the
    controller's value they carry for the bus-versus-controller check."""

    variant: str
    measured: tuple[tuple[str, str, float], ...]
    residual: tuple[str, ...]
    bus_values: dict[int, Callable[[dict[str, np.ndarray]], np.ndarray]]

    @property
    def label(self) -> dict[str, str]:
        """Label by channel id."""
        return {c.split(".")[0]: lb for c, lb, _ in self.measured if not c.startswith("ecu.")}

    @property
    def floor(self) -> dict[str, float]:
        """Floor by label."""
        return {lb: f for _, lb, f in self.measured}

    @property
    def diagnosis(self) -> tuple[str, ...]:
        """The diagnosis columns."""
        return (*(lb for _, lb, _ in self.measured), "Crank", "DTC", "Bus rate", "Bus vs ECU")


ENGINE1 = Profile(VARIANT, MEASURED, RESIDUAL_CHANNELS, BUS_VALUES)


def _s60_boost_gauge_kpa(m: dict[str, np.ndarray]) -> np.ndarray:
    """Engine 2's published boost (SPN 102): the reading above the sensor's zero, which is
    vented to the barometer (DQ2), as the bus carries it (no negative boost)."""
    zero = float(logs.leaf(S60, "ddec", "boost_range_pa")[0])
    return np.maximum(m["tbs.value"] - zero, 0.0) / 1.0e3


# Engine 2 (DDEC IV): the analog channels in processed SI units; floors about one ADC step
# (12 bits on 5 V: 1.2 mV, about 105 Pa of boost, 135 Pa of oil pressure, 10 mV of battery
# behind the 1/8 divider; thermistors 0.1 K as engine 1). The throttle channel is left out:
# the scenario holds the pedal.
S60_MEASURED: tuple[tuple[str, str, float], ...] = (
    ("cts.value", "CTS", 0.1),
    ("ots.value", "OTS", 0.1),
    ("fts.value", "FTS", 0.1),
    ("ats.value", "ATS", 0.1),
    ("tbs.value", "Boost", 105.0),
    ("ops.value", "OilP", 135.0),
    ("bat.value", "Batt", 0.01),
    ("ecu.speed_rad_per_s", "Speed", 0.01),
    ("ecu.q_cmd_kg", "Fuel", 1.0e-3),
    ("ecu.derate", "Derate", 1.0e-3),
)
ENGINE2 = Profile(
    S60,
    S60_MEASURED,
    ("cts", "ots", "fts", "ats", "tbs", "ops"),
    {
        110: lambda m: _celsius(m, "cts"),
        175: lambda m: _celsius(m, "ots"),
        174: lambda m: _celsius(m, "fts"),
        105: lambda m: _celsius(m, "ats"),
        102: _s60_boost_gauge_kpa,
        100: lambda m: m["ops.value"] / 1.0e3,
        168: lambda m: m["bat.value"],
        190: lambda m: m["ecu.speed_rad_per_s"] * 30.0 / math.pi,
    },
)


def _dt466_step(ch: str) -> float:
    """One ADC count of engine 3's pressure channel `ch` in Pa: the volt of a count
    (`ecm.v_ref_volt` over 2^`adc_bits`) through the channel's printed pressure line."""
    count_v = float(logs.leaf(DT466, "ecm", "v_ref_volt")) / 2 ** int(
        logs.leaf(DT466, "ecm", "adc_bits")
    )
    p = logs.leaf(DT466, "ecm", f"{ch}_p_pa")
    v = logs.leaf(DT466, "ecm", f"{ch}_volt")
    return count_v * (p[1] - p[0]) / (v[1] - v[0])


def _dt466_boost_gauge_kpa(m: dict[str, np.ndarray]) -> np.ndarray:
    """Engine 3's published boost (SPN 102): MAP above BAP, as the ECM publishes it, no
    negative boost on the bus."""
    return np.maximum(m["map.value"] - m["bap.value"], 0.0) / 1.0e3


# Engine 3 (DT 466 ECM): the analog channels in processed SI units, floors one ADC step of the
# channel (thermistors 0.1 K as engines 1 and 2; battery one step behind its divider); the
# accelerator channel is left out (the scenario holds the pedal). The ECM's VGT command and
# the EGR position the drive module reports over CAN 2 are the air path's diagnosis signals.
DT466_MEASURED: tuple[tuple[str, str, float], ...] = (
    ("ect.value", "ECT", 0.1),
    ("eot.value", "EOT", 0.1),
    ("iat.value", "IAT", 0.1),
    ("mat.value", "MAT", 0.1),
    ("map.value", "MAP", _dt466_step("map")),
    ("ebp.value", "EBP", _dt466_step("ebp")),
    ("bap.value", "BAP", _dt466_step("bap")),
    ("eop.value", "OilP", _dt466_step("eop")),
    ("icp.value", "ICP", _dt466_step("icp")),
    (
        "bat.value",
        "Batt",
        float(logs.leaf(DT466, "ecm", "v_ref_volt"))
        / 2 ** int(logs.leaf(DT466, "ecm", "adc_bits"))
        / float(logs.leaf(DT466, "ecm", "battery_ratio")),
    ),
    ("ecu.x_vgt", "VGT", 1.0e-3),
    ("ecu.egr_position", "EGR", 1.0e-3),
    ("ecu.speed_rad_per_s", "Speed", 0.01),
    ("ecu.q_cmd_kg", "Fuel", 1.0e-3),
    ("ecu.derate", "Derate", 1.0e-3),
)
ENGINE3 = Profile(
    DT466,
    DT466_MEASURED,
    ("ect", "eot", "iat", "mat", "map", "ebp", "bap", "eop", "icp"),
    {
        110: lambda m: _celsius(m, "ect"),
        175: lambda m: _celsius(m, "eot"),
        105: lambda m: _celsius(m, "mat"),
        102: _dt466_boost_gauge_kpa,
        100: lambda m: m["eop.value"] / 1.0e3,
        108: lambda m: m["bap.value"] / 1.0e3,
        168: lambda m: m["bat.value"],
        190: lambda m: m["ecu.speed_rad_per_s"] * 30.0 / math.pi,
    },
)
ENGINE1_IT4 = Profile(IT4, MEASURED, RESIDUAL_CHANNELS, BUS_VALUES)
PROFILES = {VARIANT: ENGINE1, IT4: ENGINE1_IT4, S60: ENGINE2, DT466: ENGINE3}


def twin_name(point: Point, level: str = "mean_value") -> str:
    """Run name of the fault-free twin at `point` at plant `level`."""
    return f"{point.id}--nominal" + ("-ca" if level == "crank_angle" else "")


def run_name(point: Point, row: Row) -> str:
    """Run name of `row` at `point`."""
    return f"{point.id}--{row.id}"


def jobs(cat: Catalogue) -> dict[str, str]:
    """Every scenario of the matrix: one twin per point and every row at every point, its
    faults stepped on at `ONSET_S` at their matrix magnitudes."""
    out: dict[str, str] = {}
    levels = {r.level for r in cat.rows()}
    for p in cat.points:
        for lv in sorted(levels | {"mean_value"}):
            out[twin_name(p, lv)] = scenario(
                p, [], seed=SEED, duration_s=DURATION_S, level=lv, variant=cat.variant
            )
        for r in cat.rows():
            tables = []
            for f in r.faults:
                t = f.table()
                t["t_on_s"] = ONSET_S
                tables.append(t)
            out[run_name(p, r)] = scenario(
                p,
                tables,
                seed=SEED,
                duration_s=DURATION_S,
                description=f"{p.label}; {r.id}",
                level=r.level,
                variant=cat.variant,
            )
    return out


@dataclass
class Signature:
    """The signature of one row at one point."""

    row: str
    point: str
    entries: dict[str, str] = field(default_factory=dict)
    residual: list[str] = field(default_factory=list)
    detection: dict[str, float] = field(default_factory=dict)
    # Whether the invariant monitor stopped the run: a failed run, not a diagnosis.
    stopped: bool = False
    # The diagnosis columns of the engine.
    columns: tuple[str, ...] = DIAGNOSIS

    def diagnosis(self) -> tuple[str, ...]:
        """The entries a diagnostic method sees, in column order."""
        return tuple(self.entries.get(c, ".") for c in self.columns)

    def detected(self) -> bool:
        """Whether any diagnosis signal responds; a stopped run is not a detection."""
        return not self.stopped and any(v != "." for v in self.diagnosis())


def _sign(delta: np.ndarray, bound: float) -> str:
    if len(delta) == 0:
        return "."
    pos = float(np.mean(delta > bound))
    neg = float(np.mean(delta < -bound))
    if pos >= SHARE:
        return "+"
    if neg >= SHARE:
        return "-"
    if pos + neg >= SHARE_INTERMITTENT:
        return "~"
    return "."


def _bound(base: np.ndarray, floor: float) -> float:
    return max(NOISE_K * float(np.std(base - np.mean(base))), floor)


def active_codes(run: runner.Run, t0: float) -> set[str]:
    """Codes active at some time from `t0` on."""
    active: set[str] = set()
    on: set[str] = set()
    for e in logs.events(run):
        if e["kind"] == "dtc_active":
            on.add(e["source"])
        elif e["kind"] in ("dtc_healed", "dtc_cleared"):
            if e["t"] >= t0 and e["source"] in on:
                active.add(e["source"])
            on.discard(e["source"])
        if e["kind"] == "dtc_active" and e["t"] >= t0:
            active.add(e["source"])
    return active | on


def _code_key(c: str) -> tuple[str, int, int]:
    """Sort key of a code: engine 1's `SPN.FMI`, engine 2's `p<PID>.<FMI>`/`s<SID>.<FMI>`."""
    m = re.fullmatch(r"([a-z]*)(\d+)\.(\d+)", c)
    if m is None:
        raise ValueError(f"code {c!r}")
    return (m.group(1), int(m.group(2)), int(m.group(3)))


def _frame_counts(run: runner.Run, window: tuple[float, float]) -> dict[int, int]:
    counts: dict[int, int] = {}
    for ident in logs.bus_frame_ids(run, window):
        pgn = split_id(ident).pgn
        counts[pgn] = counts.get(pgn, 0) + 1
    return counts


def bus_vs_ecu(
    run: runner.Run,
    window: tuple[float, float],
    profile: Profile = ENGINE1,
    measured: dict[str, np.ndarray] | None = None,
) -> set[str]:
    """Groups whose decoded values disagree with the controller's own values at release
    (more than one resolution step plus the measured value's noise): bytes that do not
    carry what the controller published."""
    m = measured if measured is not None else logs.columns(run, "measured")
    t = m["t_s"]
    win = (t >= window[0]) & (t < window[1])
    if len(t) == 0 or not np.any(win):
        return set()
    pg = run.table("datalink_pg")
    lay = logs.layouts()
    # Precompute each SPN's controller series and noise margin once per run instead of
    # recomputing `np.std(series[win])` on every transmitted frame.
    spn_cache: dict[int, tuple[np.ndarray, float]] = {}
    out: set[str] = set()
    for pgn, t_rel, payload, cause in zip(
        pg["pgn"], pg["t_release_s"], pg["payload"], pg["cause"], strict=True
    ):
        g = lay.get(pgn)
        if g is None or cause != 0 or not window[0] <= t_rel < window[1]:
            continue
        i = int(np.searchsorted(t, t_rel, side="right")) - 1
        if i < 0:
            continue
        for p in g.params:
            f = profile.bus_values.get(p.spn)
            raw = logs.raw_of(bytes(payload), p)
            if f is None or raw is None or classify(raw, p.bits) != "ok":
                continue
            cached = spn_cache.get(p.spn)
            if cached is None:
                series = f(m)
                cached = (series, NOISE_K * float(np.std(series[win])))
                spn_cache[p.spn] = cached
            series, noise_margin = cached
            tol = p.resolution + noise_margin
            if abs(raw * p.resolution + p.offset - float(series[i])) > tol:
                out.add(g.acronym)
    return out


@dataclass(frozen=True)
class _NominalCache:
    """Pre-parsed nominal twin arrays and datalink summaries reused across all faults at
    the same operating point and plant level."""

    measured: dict[str, np.ndarray]
    truth: dict[str, np.ndarray]
    codes: set[str]
    frame_counts: dict[int, int]
    bad_bus: set[str]


def _load_nominal(nominal: runner.Run, profile: Profile) -> _NominalCache:
    mn = logs.columns(nominal, "measured")
    tn = logs.columns(nominal, "truth")
    return _NominalCache(
        measured=mn,
        truth=tn,
        codes=active_codes(nominal, ONSET_S),
        frame_counts=_frame_counts(nominal, WINDOW_S),
        bad_bus=bus_vs_ecu(nominal, WINDOW_S, profile, measured=mn),
    )


def signature(
    row: Row,
    point: Point,
    faulted: runner.Run,
    nominal: runner.Run,
    profile: Profile = ENGINE1,
    nom_cache: _NominalCache | None = None,
) -> Signature:
    """The signature of `row` at `point` from the faulted run and its twin. A run the
    invariant monitor stopped is a failed run: it is recorded as `stopped` with no
    signature, never as a detection or an isolating one."""
    sig = Signature(row.id, point.id, columns=profile.diagnosis)
    if faulted.summary().get("violation"):
        sig.stopped = True
        return sig
    w0, w1 = WINDOW_S
    mf = logs.columns(faulted, "measured")
    mn = nom_cache.measured if nom_cache is not None else logs.columns(nominal, "measured")
    t = mn["t_s"]
    if len(t) < 2 or len(mf["t_s"]) != len(t):
        sig.stopped = True
        return sig
    dt = float(t[1] - t[0])
    if not math.isfinite(dt) or dt <= 0.0:
        sig.stopped = True
        return sig
    win = (t >= w0) & (t < w1)
    after = t >= ONSET_S
    hold = max(1, round(HOLD_S / dt))
    for col, label, floor in profile.measured:
        base = mn[col][win]
        if label == "Fuel":
            floor *= abs(float(np.mean(base))) if len(base) else 0.0
        bound = _bound(base, floor) if len(base) else floor
        sig.entries[label] = _sign(mf[col][win] - base, bound)
        over = np.abs(mf[col] - mn[col]) > bound
        for i in np.flatnonzero(after & over):
            if i + hold <= len(over) and bool(np.all(over[i : i + hold])):
                sig.detection[label] = float(t[i] - ONSET_S)
                break
    seg = []
    for col in sorted(c for c in mn if c.startswith("seg.cyl")):
        base = mn[col][win]
        s = _sign(mf[col][win] - base, _bound(base, SEGMENT_FLOOR))
        if s != ".":
            seg.append(f"{col[len('seg.cyl') : -len('_dev')]}{s}")
    sig.entries["Crank"] = " ".join(seg) or "."
    nom_codes = nom_cache.codes if nom_cache is not None else active_codes(nominal, ONSET_S)
    codes = active_codes(faulted, ONSET_S) ^ nom_codes
    sig.entries["DTC"] = " ".join(sorted(codes, key=_code_key)) or "."
    cf = _frame_counts(faulted, WINDOW_S)
    cn = nom_cache.frame_counts if nom_cache is not None else _frame_counts(nominal, WINDOW_S)
    rate = []
    for pgn in sorted(set(cf) | set(cn)):
        d = cf.get(pgn, 0) - cn.get(pgn, 0)
        if d:
            rate.append(f"{logs.acronym(pgn)}{'+' if d > 0 else '-'}")
    sig.entries["Bus rate"] = " ".join(rate) or "."
    nom_bad = (
        nom_cache.bad_bus
        if nom_cache is not None
        else bus_vs_ecu(nominal, WINDOW_S, profile, measured=mn)
    )
    bad = sorted(bus_vs_ecu(faulted, WINDOW_S, profile, measured=mf) - nom_bad)
    sig.entries["Bus vs ECU"] = " ".join(bad) or "."
    sig.residual = residuals(
        faulted,
        nominal,
        profile,
        mf=mf,
        mn=mn,
        tn=nom_cache.truth if nom_cache is not None else None,
    )
    return sig


def residuals(
    faulted: runner.Run,
    nominal: runner.Run,
    profile: Profile = ENGINE1,
    mf: dict[str, np.ndarray] | None = None,
    mn: dict[str, np.ndarray] | None = None,
    tn: dict[str, np.ndarray] | None = None,
) -> list[str]:
    """Channels whose truth residual leaves its bound in the window: the change of the
    processed value against the twin minus the change of the true location passed through
    the sound chain's lags (sensors design, Section 6.5). The measured rows are taken at
    the truth rows' ticks (a measured log may be denser)."""
    w0, w1 = WINDOW_S
    tf = logs.columns(faulted, "truth")
    tn = tn if tn is not None else logs.columns(nominal, "truth")
    mf = mf if mf is not None else logs.columns(faulted, "measured")
    mn = mn if mn is not None else logs.columns(nominal, "measured")
    t = tn["t_s"]
    if len(t) < 2:
        return []
    dt = float(t[1] - t[0])
    if not math.isfinite(dt) or dt <= 0.0:
        return []
    if len(tf["tick"]) != len(tn["tick"]) or not np.array_equal(tf["tick"], tn["tick"]):
        raise ValueError("faulted and nominal truth logs have mismatched ticks")
    if len(mf["tick"]) != len(mn["tick"]) or not np.array_equal(mf["tick"], mn["tick"]):
        raise ValueError("faulted and nominal measured logs have mismatched ticks")
    at = np.searchsorted(mn["tick"], tn["tick"])
    if (
        len(mn["tick"]) == 0
        or bool(np.any(at >= len(mn["tick"])))
        or not np.array_equal(mn["tick"][at], tn["tick"])
    ):
        raise ValueError("truth ticks are not aligned with measured ticks")
    win = (t >= w0) & (t < w1)
    if not np.any(win):
        return []
    lags = logs.channel_lags(profile.variant)
    label, floor = profile.label, profile.floor
    out: list[str] = []
    for ch in profile.residual:
        tau, tau_f = lags.get(ch, (0.0, 0.0))
        d_loc = tf[f"loc.{ch}"] - tn[f"loc.{ch}"]
        expected = logs.lag(logs.lag(d_loc, dt, tau), dt, tau_f)
        r = (mf[f"{ch}.value"][at] - mn[f"{ch}.value"][at] - expected)[win]
        bound = _bound(mn[f"{ch}.value"][at][win], floor[label[ch]])
        slack = 0.05 * np.abs(expected[win])
        if float(np.mean(np.abs(r) > bound + slack)) >= 0.5:
            out.append(label[ch])
    return out


@dataclass
class Matrix:
    """Signatures by point and row, in catalogue order."""

    points: list[Point]
    rows: list[Row]
    sigs: dict[tuple[str, str], Signature]
    # The diagnosis columns of the engine.
    columns: tuple[str, ...] = DIAGNOSIS

    def at(self, point: str, row: str) -> Signature:
        """The signature of `row` at `point`."""
        return self.sigs[(point, row)]

    def isolable(self, a: str, b: str) -> list[str]:
        """The points at which rows `a` and `b` have different diagnosis signatures with at
        least one of them detected. A point where either row's run stopped isolates
        nothing."""
        out = []
        for p in self.points:
            sa, sb = self.at(p.id, a), self.at(p.id, b)
            if sa.stopped or sb.stopped:
                continue
            if (sa.detected() or sb.detected()) and sa.diagnosis() != sb.diagnosis():
                out.append(p.id)
        return out

    def separating(self, a: str, b: str, point: str) -> list[str]:
        """The diagnosis signals whose entries differ between `a` and `b` at `point`."""
        sa, sb = self.at(point, a).diagnosis(), self.at(point, b).diagnosis()
        return [c for c, x, y in zip(self.columns, sa, sb, strict=True) if x != y]

    def single(self) -> list[Row]:
        """The single-fault rows."""
        return [r for r in self.rows if len(r.faults) == 1]

    def undetected(self) -> list[str]:
        """Single faults that no diagnosis signal shows at any point that ran to
        completion. A fault whose runs all stopped is a failed run, not undetected."""
        out = []
        for r in self.single():
            ran = [p for p in self.points if not self.at(p.id, r.id).stopped]
            if ran and not any(self.at(p.id, r.id).detected() for p in ran):
                out.append(r.id)
        return out

    def failed(self) -> list[tuple[str, str]]:
        """The (point, row) runs the invariant monitor stopped."""
        return sorted((s.point, s.row) for s in self.sigs.values() if s.stopped)

    def not_isolable(self) -> list[tuple[str, str]]:
        """Pairs of detected single faults that no point isolates."""
        det = [
            r.id for r in self.single() if any(self.at(p.id, r.id).detected() for p in self.points)
        ]
        return [(a, b) for i, a in enumerate(det) for b in det[i + 1 :] if not self.isolable(a, b)]


def compute(cat: Catalogue, runs: dict[str, runner.Run], workers: int | None = None) -> Matrix:
    """The matrix from the runs of `jobs(cat)`, read with the profile of the catalogue's
    engine."""
    profile = PROFILES[cat.variant]
    rows = cat.rows()
    twins = {twin_name(p, r.level) for p in cat.points for r in rows}
    n_workers = max(1, workers if workers is not None else (os.cpu_count() or 1))
    with ThreadPoolExecutor(max_workers=n_workers) as pool:
        nom_futures = {t: pool.submit(_load_nominal, runs[t], profile) for t in sorted(twins)}
        nom_cache = {t: f.result() for t, f in nom_futures.items()}
        sig_futures = {
            (p.id, r.id): pool.submit(
                signature,
                r,
                p,
                runs[run_name(p, r)],
                runs[twin_name(p, r.level)],
                profile,
                nom_cache[twin_name(p, r.level)],
            )
            for p in cat.points
            for r in rows
        }
        sigs = {k: f.result() for k, f in sig_futures.items()}
    return Matrix(list(cat.points), rows, sigs, profile.diagnosis)


def to_json(m: Matrix) -> dict[str, object]:
    """The matrix as plain data."""
    return {
        "columns": list(m.columns),
        "points": [p.id for p in m.points],
        "rows": [r.id for r in m.rows],
        "signatures": [
            {
                "point": s.point,
                "row": s.row,
                "entries": s.entries,
                "residual": s.residual,
                "detection_s": s.detection,
                "stopped": s.stopped,
            }
            for s in m.sigs.values()
        ],
        "undetected": m.undetected(),
        "failed_runs": [list(x) for x in m.failed()],
        "not_isolable": [list(x) for x in m.not_isolable()],
    }


def write_markdown(m: Matrix, path: Path) -> None:
    """One table per point: rows against diagnosis signals, plus the residual channels. A
    run the invariant monitor stopped is marked `(stopped)` and listed at the end."""
    lines: list[str] = []
    for p in m.points:
        lines += [f"### {p.label}", ""]
        head = ["Fault", *m.columns, "Truth residual"]
        lines.append("| " + " | ".join(head) + " |")
        lines.append("|" + "---|" * len(head))
        for r in m.rows:
            s = m.at(p.id, r.id)
            rid = f"{r.id} (stopped)" if s.stopped else r.id
            cells = [rid, *s.diagnosis(), " ".join(s.residual) or "."]
            lines.append("| " + " | ".join(cells) + " |")
        lines.append("")
    failed = m.failed()
    if failed:
        lines += ["### Failed runs", ""]
        lines += [f"- {point}: {row}" for point, row in failed]
        lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")
