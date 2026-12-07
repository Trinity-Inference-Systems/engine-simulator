"""Turbocharger of engine 2 from the maker's catalogue map (Garrett GT4294, 731376-1).

The stored chart points (`data/reference/garrett-gt4294-731376-1-catalog-sheet-2005/maps.toml`)
are fitted with the simulator's own component models, the same equations as
`crates/esim-plant/src/turbo/compressor.rs` and `turbine.rs`:

- compressor flow: the parametric Ellipse speed lines (13 coefficients) by least squares on
  the first-order orthogonal distance of every stored speed-line point to its model speed
  line, in the plane (W/W_max, (Pi - 1)/(Pi_max - 1)), the model's branch left of its
  zero-slope point included, so that this point does not lie right of the chart's surge
  line. The chart's speed lines end far above
  the choke-line pressure ratio, which they therefore do not determine: its two factors are
  kept non-negative and its exponent is fixed at 1;
- compressor work: Euler work less the flow term plus the loss term (4 coefficients) by
  least squares on the isentropic efficiency at every stored point of the efficiency
  contours, the speed of each point taken from the fitted flow model;
- turbine flow: the nozzle law without speed dependence (3 coefficients) by least squares
  on the relative flow at every stored point of the 1.28 A/R curve.

The fits are Levenberg-Marquardt with a forward-difference Jacobian, in pure Python and in a
fixed order of operations, so a build repeats bit for bit. The map's own reference
conditions apply (545 degR and 13.95 psi for the compressor, 519 degR and 14.7 psi for the
turbine: facts `air.turbocharger.*_map.*`); corrected speed uses the compressor reference
temperature, which the maker does not print for speed.

What the map is and is not is recorded in `transfer.toml` next to it: the same rotating
assembly as one of the units fitted under Detroit Diesel 23522188 (Garrett GTA4294 714788),
in the catalogue's compressor cover and free-float turbine housings, not the fitted cover
and wastegated housing; two other units (Garrett GT4294JNS 702015, BorgWarner K31) are
possible on an engine of this rating.
"""

from __future__ import annotations

import math
import tomllib
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path

from ..units import to_si

MAP_DIR = "data/reference/garrett-gt4294-731376-1-catalog-sheet-2005"
MAP_SOURCE = "garrett-gt4294-731376-1-catalog-sheet-2005"
# Housing of the turbine flow curve fitted (the seller's A/R of the fitted housing 451911-27;
# the neighbouring curves bound the flow factor, assumption D18).
TURBINE_A_R = 1.28
# Dry air as a perfect gas for the isentropic work of the fit: the maker's efficiency is a
# gas-stand figure whose property model is not printed.
GAMMA_AIR = 1.4
R_AIR_J_PER_KG_K = 8.314462618 / 0.0289647
CP_AIR_J_PER_KG_K = GAMMA_AIR * R_AIR_J_PER_KG_K / (GAMMA_AIR - 1.0)
K_AIR = (GAMMA_AIR - 1.0) / GAMMA_AIR
# Beyond-choke switch of the Ellipse model (assumption E4), needed to evaluate a speed line.
LB_PER_MIN = "lb_per_h"


def _flow_si(lb_per_min: float) -> float:
    return to_si(60.0 * lb_per_min, LB_PER_MIN)[0]


# ---- map data ------------------------------------------------------------------------


@dataclass(frozen=True)
class MapData:
    """The stored chart points in SI."""

    # (corrected speed rad/s, [(corrected flow kg/s, pressure ratio)]) per speed line.
    speed_lines: tuple[tuple[float, tuple[tuple[float, float], ...]], ...]
    # (corrected flow kg/s, pressure ratio, efficiency) of every contour point.
    efficiency: tuple[tuple[float, float, float], ...]
    # (pressure ratio p4/p3, corrected flow kg/s) per housing A/R.
    turbine: dict[float, tuple[tuple[float, float], ...]]

    @property
    def w_max(self) -> float:
        return max(w for _, pts in self.speed_lines for w, _ in pts)

    @property
    def pi_max(self) -> float:
        return max(p for _, pts in self.speed_lines for _, p in pts)

    @property
    def omega_max(self) -> float:
        return max(s for s, _ in self.speed_lines)


def load_map(repo_root: Path) -> MapData:
    with (repo_root / MAP_DIR / "maps.toml").open("rb") as f:
        doc = tomllib.load(f)
    units = doc["meta"]["units"]
    if (units["flow"], units["speed"], units["efficiency"]) != ("lb_per_min", "rpm", "percent"):
        raise ValueError(f"unexpected map units {units}")
    lines = tuple(
        (
            to_si(float(sl["speed"]), "rpm")[0],
            tuple((_flow_si(w), float(p)) for w, p in sl["points"]),
        )
        for sl in doc["compressor"]["speed_line"]
    )
    eff = tuple(
        (_flow_si(w), float(p), to_si(float(c["efficiency"]), "percent")[0])
        for c in doc["compressor"]["efficiency_contour"]
        for w, p in c["points"]
    )
    turb = {
        float(c["a_r"]): tuple((1.0 / float(er), _flow_si(w)) for er, w in c["points"])
        for c in doc["turbine"]["flow_curve"]
    }
    return MapData(lines, eff, turb)


# ---- least squares -------------------------------------------------------------------


def _solve(a: list[list[float]], b: list[float]) -> list[float] | None:
    n = len(b)
    a = [row[:] for row in a]
    b = b[:]
    for c in range(n):
        p = max(range(c, n), key=lambda i: abs(a[i][c]))
        if a[p][c] == 0.0:
            return None
        a[c], a[p] = a[p], a[c]
        b[c], b[p] = b[p], b[c]
        for r in range(c + 1, n):
            f = a[r][c] / a[c][c]
            for k in range(c, n):
                a[r][k] -= f * a[c][k]
            b[r] -= f * b[c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = sum(a[r][k] * x[k] for k in range(r + 1, n))
        x[r] = (b[r] - s) / a[r][r]
    return x


def levenberg_marquardt(
    residuals: Callable[[Sequence[float]], list[float] | None],
    x0: Sequence[float],
    iterations: int = 200,
) -> list[float]:
    """Minimises the sum of squared residuals from `x0`; `residuals` returns `None` for an
    inadmissible parameter vector. Forward-difference Jacobian, multiplicative damping."""
    x = list(x0)
    r = residuals(x)
    if r is None:
        raise ValueError("inadmissible start of the fit")
    cost = sum(v * v for v in r)
    lam = 1.0e-3
    n = len(x)
    for _ in range(iterations):
        jac: list[list[float]] = []
        for j in range(n):
            h = 1.0e-6 * max(abs(x[j]), 1.0e-3)
            xj = x[:]
            xj[j] += h
            rj = residuals(xj)
            if rj is None:
                xj[j] = x[j] - h
                rj = residuals(xj)
                if rj is None:
                    raise ValueError("no admissible difference step")
                h = -h
            jac.append([(a - b) / h for a, b in zip(rj, r, strict=True)])
        jtj = [
            [sum(u * v for u, v in zip(jac[i], jac[k], strict=True)) for k in range(n)]
            for i in range(n)
        ]
        jtr = [sum(u * v for u, v in zip(jac[i], r, strict=True)) for i in range(n)]
        improved = False
        for _ in range(30):
            a = [
                [
                    jtj[i][k] + (lam * (jtj[i][i] if jtj[i][i] > 0.0 else 1.0) if i == k else 0.0)
                    for k in range(n)
                ]
                for i in range(n)
            ]
            step = _solve(a, [-v for v in jtr])
            if step is not None:
                xn = [u + v for u, v in zip(x, step, strict=True)]
                rn = residuals(xn)
                if rn is not None:
                    cn = sum(v * v for v in rn)
                    if cn < cost:
                        rel = (cost - cn) / cost
                        x, r, cost = xn, rn, cn
                        lam = max(lam / 3.0, 1.0e-12)
                        improved = rel > 1.0e-12
                        break
            lam *= 4.0
        if not improved:
            break
    return x


# ---- compressor: Ellipse flow model --------------------------------------------------


@dataclass(frozen=True)
class EllipseFlow:
    """Flow coefficients of the Ellipse model, the names of `EllipseParams` in the kernel."""

    w_max: float
    pi_max: float
    omega_max: float
    c_wch: tuple[float, float, float, float]
    c_pich: tuple[float, float, float]
    c_wzs: tuple[float, float]
    c_pizs: tuple[float, float]
    c_cur: tuple[float, float, float]
    x_sw: float
    gamma_surge: float

    def speed_functions(self, n: float) -> tuple[float, float, float, float, float]:
        """(W_Ch, Pi_Ch, W_ZS, Pi_ZS, CUR) at normalized corrected speed `n`."""
        w_ch = self.w_max * (
            self.c_wch[0] + self.c_wch[1] * math.atan(self.c_wch[2] * n - self.c_wch[3])
        )
        pi_ch = self.pi_max * (self.c_pich[0] + self.c_pich[1] * n ** self.c_pich[2])
        w_zs = self.w_max * self.c_wzs[0] * n ** self.c_wzs[1]
        pi_zs = 1.0 + (self.pi_max - 1.0) * self.c_pizs[0] * n ** self.c_pizs[1]
        cur = self.c_cur[0] + self.c_cur[1] * n ** self.c_cur[2]
        return w_ch, pi_ch, w_zs, pi_zs, cur

    def admissible(self) -> bool:
        """The kernel's construction check on [0, 1]: W_Ch > W_ZS, Pi_ZS > Pi_Ch, CUR > 1."""
        if (
            min(self.c_wzs) <= 0.0
            or self.c_pizs[1] <= 0.0
            or self.c_pich[2] <= 0.0
            or self.c_cur[2] < 0.0
        ):
            return False
        for k in range(101):
            w_ch, pi_ch, w_zs, pi_zs, cur = self.speed_functions(k / 100.0)
            if not (w_ch > w_zs and pi_zs > pi_ch and cur > 1.0):
                return False
        return True

    def _switch(self, n: float) -> tuple[float, float, float]:
        w_ch, pi_ch, w_zs, pi_zs, cur = self.speed_functions(n)
        x = self.x_sw
        one_minus = 1.0 - x**cur
        w_sw = w_zs + x * (w_ch - w_zs)
        pi_sw = pi_ch + (pi_zs - pi_ch) * one_minus ** (1.0 / cur)
        slope = -(pi_zs - pi_ch) * x ** (cur - 1.0) * one_minus ** (1.0 / cur - 1.0) / (w_ch - w_zs)
        return w_sw, pi_sw, slope

    def pi_hat(self, w: float, n: float) -> float:
        """Pressure ratio at corrected flow `w` (kg/s, non-negative) on speed line `n`."""
        w_ch, pi_ch, w_zs, pi_zs, cur = self.speed_functions(n)
        if w < w_zs:
            # Unstable branch left of the zero-slope point: the kernel's cubic from Pi_c0
            # to Pi_ZS. A stored point there pulls the zero-slope flow down to the chart's
            # surge line.
            pi_c0 = pi_zs - self.gamma_surge * (pi_zs - 1.0)
            x = w / w_zs
            return pi_c0 + (pi_zs - pi_c0) * (3.0 * x * x - 2.0 * x**3)
        w_sw, pi_sw, slope = self._switch(n)
        if w <= w_sw:
            x = (w - w_zs) / (w_ch - w_zs)
            return pi_ch + (pi_zs - pi_ch) * (1.0 - x**cur) ** (1.0 / cur)
        sigma = -slope / pi_sw
        return pi_sw * math.exp(-sigma * (w - w_sw))

    def w_for_pi(self, pi: float, n: float) -> float:
        """Corrected flow at pressure ratio `pi` on speed line `n` (stable side)."""
        w_ch, pi_ch, w_zs, pi_zs, cur = self.speed_functions(n)
        if pi >= pi_zs:
            return w_zs
        w_sw, pi_sw, slope = self._switch(n)
        if pi < pi_sw:
            sigma = -slope / pi_sw
            return w_sw + math.log(pi_sw / pi) / sigma
        y = (pi - pi_ch) / (pi_zs - pi_ch)
        return w_zs + (w_ch - w_zs) * (1.0 - y**cur) ** (1.0 / cur)

    def distance(self, w: float, pi: float, n: float) -> float:
        """First-order orthogonal distance of the point to speed line `n` in the plane
        (W/W_max, (Pi - 1)/(Pi_max - 1)): with the residuals `a` in pressure ratio at the
        point's flow and `b` in flow at the point's pressure ratio, `a b / sqrt(a^2 + b^2)`
        (signed like `a`), the distance to the chord through the two feet."""
        a = (self.pi_hat(w, n) - pi) / (self.pi_max - 1.0)
        b = (self.w_for_pi(pi, n) - w) / self.w_max
        h = math.hypot(a, b)
        return 0.0 if h == 0.0 else math.copysign(abs(a * b) / h, a if a != 0.0 else b)

    def speed_at(self, w: float, pi: float) -> float:
        """Normalized corrected speed whose speed line passes through (w, pi): bisection on
        the pressure ratio at the point's flow, which rises with speed."""
        lo, hi = 0.05, 1.3
        if pi < self.pi_hat(w, lo) or pi > self.pi_hat(w, hi):
            raise ValueError(
                f"point (w={w}, pi={pi}) outside speed bracket [{lo}, {hi}] "
                f"(pi range [{self.pi_hat(w, lo)}, {self.pi_hat(w, hi)}])"
            )
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if self.pi_hat(w, mid) < pi:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)


# LiU Diesel 2's coefficients (a turbocharger with the same 94 mm compressor wheel diameter)
# start the fit; the result does not depend on them beyond the choice of local minimum.
# Exponent of the choke-line pressure ratio: fixed at 1 because the chart's speed lines
# end well above the choke-line pressure ratio and do not determine the exponent independently.
C_PICH_EXPONENT = 1.0
_FLOW_START = (
    0.7936, 0.2173, 4.0626, 2.2382,  # C_Wch
    0.2264, 0.3788,  # square roots of C_PIch1, C_PIch2
    0.55, 2.0,  # C_Wzs
    1.0276, 2.3122,  # C_PIzs
    2.0850, 3.1893, 5.2255,  # C_cur
)  # fmt: skip


def _flow_of(x: Sequence[float], m: MapData, x_sw: float, gamma_surge: float) -> EllipseFlow:
    return EllipseFlow(
        m.w_max,
        m.pi_max,
        m.omega_max,
        (x[0], x[1], x[2], x[3]),
        (x[4] * x[4], x[5] * x[5], C_PICH_EXPONENT),
        (x[6], x[7]),
        (x[8], x[9]),
        (x[10], x[11], x[12]),
        x_sw,
        gamma_surge,
    )


def fit_flow(m: MapData, x_sw: float, gamma_surge: float) -> EllipseFlow:
    def residuals(x: Sequence[float]) -> list[float] | None:
        f = _flow_of(x, m, x_sw, gamma_surge)
        if not f.admissible():
            return None
        try:
            return [
                f.distance(w, pi, omega / m.omega_max)
                for omega, pts in m.speed_lines
                for w, pi in pts
            ]
        except (ValueError, OverflowError, ZeroDivisionError):
            return None

    return _flow_of(levenberg_marquardt(residuals, _FLOW_START), m, x_sw, gamma_surge)


# ---- compressor: work model ----------------------------------------------------------


@dataclass(frozen=True)
class EllipseWork:
    """Work coefficients of the Ellipse model (`EllipseParams` in the kernel)."""

    delta_h_max: float
    c_b: tuple[float, float]
    c_a: tuple[float, float, float]
    c_loss: float
    rho_ref: float
    d2: float

    def delta_h(self, w: float, n: float, flow: EllipseFlow) -> float:
        """Corrected actual work (J/kg at T_ref) at corrected flow `w` and speed `n`."""
        b = self.delta_h_max * (self.c_b[0] * n * n + self.c_b[1] * n**3)
        a = (
            (self.delta_h_max / flow.w_max)
            * self.c_a[0]
            * n
            / (1.0 + self.c_a[1] * n * n) ** self.c_a[2]
        )
        c_l = self.c_loss * self.rho_ref * self.d2**3 / 2.0
        return (b - a * w) * (1.0 + c_l * n * flow.omega_max / w)


# Speed term of the flow coefficient of the work: none (LiU Diesel 2's fit has it at zero
# with exponent 1; the chart's efficiency contours do not determine it either).
C_A2 = 0.0
C_A3 = 1.0


def isentropic_work(pi: float, t_ref: float) -> float:
    return CP_AIR_J_PER_KG_K * t_ref * (pi**K_AIR - 1.0)


def fit_work(m: MapData, flow: EllipseFlow, t_ref: float, rho_ref: float, d2: float) -> EllipseWork:
    pts = [(w, pi, eta, flow.speed_at(w, pi)) for w, pi, eta in m.efficiency]
    dh_max = max(isentropic_work(pi, t_ref) / eta for _, pi, eta, _ in pts)

    def of(x: Sequence[float]) -> EllipseWork:
        return EllipseWork(dh_max, (x[0], x[1]), (x[2], C_A2, C_A3), x[3], rho_ref, d2)

    def residuals(x: Sequence[float]) -> list[float] | None:
        if x[3] < 0.0:
            return None
        wk = of(x)
        out = []
        for w, pi, eta, n in pts:
            dh = wk.delta_h(w, n, flow)
            if dh <= 0.0:
                return None
            out.append(isentropic_work(pi, t_ref) / dh - eta)
        return out

    # Start: LiU's Euler and loss coefficients.
    return of(levenberg_marquardt(residuals, (1.2856, 0.1274, 0.5548, 0.0066)))


# ---- turbine flow --------------------------------------------------------------------


@dataclass(frozen=True)
class NozzleFlow:
    """`Psi = c00 (1 - pi_t^k1)^k2`, reduced flow in kg K^0.5/(s Pa), no speed terms."""

    c00: float
    k1: float
    k2: float

    def psi(self, pi_t: float) -> float:
        if pi_t >= 1.0:
            return 0.0
        if pi_t <= 0.0:
            return self.c00
        return self.c00 * (1.0 - pi_t**self.k1) ** self.k2


def fit_turbine(curve: Sequence[tuple[float, float]], t_ref: float, p_ref: float) -> NozzleFlow:
    """Least squares on the relative flow at every point of one housing's curve; the
    corrected flow becomes the reduced flow `W sqrt(T3)/p3` at the map reference."""
    red = [(pi_t, w * math.sqrt(t_ref) / p_ref) for pi_t, w in curve]

    def residuals(x: Sequence[float]) -> list[float] | None:
        if x[0] <= 0.0 or x[1] <= 0.0 or x[2] <= 0.0:
            return None
        f = NozzleFlow(x[0], x[1], x[2])
        return [f.psi(pi_t) / psi - 1.0 for pi_t, psi in red]

    x = levenberg_marquardt(residuals, (max(p for _, p in red), 3.0, 0.5))
    return NozzleFlow(x[0], x[1], x[2])


# ---- fit and its errors --------------------------------------------------------------


def _rms(v: Sequence[float]) -> float:
    return math.sqrt(sum(x * x for x in v) / len(v))


@dataclass(frozen=True)
class TurboFit:
    flow: EllipseFlow
    work: EllipseWork
    turbine: NozzleFlow
    t_ref_c: float
    p_ref_c: float
    t_ref_t: float
    p_ref_t: float
    # Fit errors: speed lines (distance, flow at the point's pressure ratio relative to
    # W_max, pressure ratio at the point's flow relative to Pi_max - 1), efficiency
    # (absolute), turbine flow (relative); each (rms, largest magnitude).
    err_distance: tuple[float, float]
    err_efficiency: tuple[float, float]
    err_turbine: tuple[float, float]
    n_speed_points: int
    n_efficiency_points: int
    n_turbine_points: int

    def efficiency(self, w: float, pi: float) -> tuple[float, float]:
        """Isentropic efficiency and normalized speed of the fitted model at corrected flow
        `w` (kg/s) and pressure ratio `pi`."""
        n = self.flow.speed_at(w, pi)
        return isentropic_work(pi, self.t_ref_c) / self.work.delta_h(w, n, self.flow), n


def fit(
    m: MapData,
    x_sw: float,
    gamma_surge: float,
    d2: float,
    t_ref_c: float,
    p_ref_c: float,
    t_ref_t: float,
    p_ref_t: float,
) -> TurboFit:
    flow = fit_flow(m, x_sw, gamma_surge)
    rho_ref = p_ref_c / (R_AIR_J_PER_KG_K * t_ref_c)
    work = fit_work(m, flow, t_ref_c, rho_ref, d2)
    curve = m.turbine[TURBINE_A_R]
    turb = fit_turbine(curve, t_ref_t, p_ref_t)
    dist = [flow.distance(w, pi, s / m.omega_max) for s, pts in m.speed_lines for w, pi in pts]
    eff = [
        isentropic_work(pi, t_ref_c) / work.delta_h(w, flow.speed_at(w, pi), flow) - eta
        for w, pi, eta in m.efficiency
    ]
    tur = [turb.psi(pi_t) / (w * math.sqrt(t_ref_t) / p_ref_t) - 1.0 for pi_t, w in curve]
    big = lambda v: max(abs(x) for x in v)  # noqa: E731
    return TurboFit(
        flow,
        work,
        turb,
        t_ref_c,
        p_ref_c,
        t_ref_t,
        p_ref_t,
        (_rms(dist), big(dist)),
        (_rms(eff), big(eff)),
        (_rms(tur), big(tur)),
        len(dist),
        len(eff),
        len(tur),
    )
