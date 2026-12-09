# M6 report: crank-angle level

Exit check ([roadmap](../roadmap.md), [validation](../validation.md)): cycle verification cases;
cycle-averaged crank-angle results agree with the mean-value level within a stated band. Design:
[crank-angle design](../design/crank-angle.md). Code: crate `esim-cycle`, `esim-bench` module
`ca`, kernel `CylinderTick`, controller crank segments, scenario `[run] level`.

**Verdict: met.** The ten verification cases pass; the eight full-load points agree within every
stated band; heat rejection is a held-out prediction within 0.42 % of the published figure.
Open issues below; the largest is low-speed friction.

Corrected after the assumption audit ([audit report](audit-deere-4045.md)): engine 1 now has
no wastegate and its turbine is sized on the rated boost, so the 1000 rpm point no longer
takes part in the OEM calibration. Initially, fitting two unconstrained wall-heat shape
parameters (`wall_exponent ∈ [0.5, 1.2]`, `θ_g ∈ [0.3, 1.0]`) pinned at rated over only four
full-load speeds (`2200–1200 rpm`) overfitted to `wall_exponent = 0.884`, `θ_g = 1.000`,
causing 1000 rpm wall heat to miss by `+12.6 %` (`T_e −41.7 K`, `h_e −4.74 %`). Bounding
`wall_exponent` to the turbulent convective ceiling `0.8` (K13) and fitting `(W1)–(W2)` by
relative least squares across the calibration speeds plus three synthetic rated-speed part-load
states (`0.85, 0.70, 0.55` of rated fuel, zero held-out OEM data) restores full agreement at
all eight full-load speeds (`2200` down to `1000 rpm`): air `−0.14 %` to `+0.68 %` (±2.5 %),
`IMEP_g` `−1.48 %` to `+1.01 %` (±1.5 %), `PMEP` `−0.066` to `+0.149 bar` (±0.2 bar), exhaust
enthalpy `−1.14 %` to `+1.56 %` (±2 %), exhaust temperature `−13.3` to `+11.1 K` (±20 K), wall
heat `−4.46 %` to `+4.95 %` (±5 %), and `FMEP` `−0.050` to `+0.056 bar` (±0.1 bar). Held-out
rated heat rejection is `+4.66 %` (`48.56` vs `46.4 kW`) and rated exhaust temperature is
`−3.0 K`.

## 1. Verification

`crates/esim-cycle/tests/verification.rs`:

| Case | Result |
|---|---|
| Closed motored cycle, constant γ | `p V^γ` constant, peak `p_0 r_c^γ`: pass |
| Closed motored cycle, working gas | entropy drift below 1e-7 J/(kg K) over the cycle |
| Exact constant-property identity with Wiebe release | pass |
| Otto limit (release over 4, 2, 1 deg) | deficit 1.0e-4, 2.7e-5, −4e-6 of the Otto work: order 1.9, then the step limit |
| Fired cycle closure | mass and energy to rounding: pass |
| Motored cycle balance | `H_in − H_out = Q_w + W`: pass |
| Step convergence | 0.5 deg against a fine step, order about 2: pass |
| Engine ticks | mass, energy and crank kinetic energy closed per tick: pass |
| Speed fluctuation, firing order 1-3-4-2 | orders 2 and 4 match `T_k/(J ω k)` within 3 and 5 % (the linear relation neglects the speed's own variation) |
| Misfire of cylinder 3 | order 0.5 appears; only cylinder 3's segment decelerates |
| Tooth timing in a composed run | the controller's segment measure from the edges finds the misfiring cylinder (Section 5) |

A crank-angle bench run at rated (`crates/esim-bench/tests/m6_crank_angle.rs`) holds every
kernel invariant; the brake torque agrees with the mean-value level within 2 %.

## 2. Agreement

The crank-angle cycle at the mean-value plant's manifold and thermal states at each full-load
point, against the mean-value cylinder (`levels_agree_at_the_full_load_points`). Bands: half the
validation threshold of the quantity each feeds.

| rpm | Air | IMEP_g | PMEP (bar) | Exhaust enthalpy | T_exh (K) | Wall heat | FMEP (bar) | p_max (reported) |
|---|---|---|---|---|---|---|---|---|
| 2200 | −0.04 % | −0.72 % | −0.018 | +0.30 % | +2.2 | −0.00 % | −0.073 | −9.8 % |
| 2000 | +0.03 % | +0.73 % | +0.116 | +0.87 % | +5.7 | −2.50 % | −0.041 | −5.4 % |
| 1800 | +0.08 % | +1.11 % | +0.159 | +1.14 % | +7.1 | −3.26 % | −0.017 | −2.2 % |
| 1600 | +0.03 % | +1.28 % | +0.170 | +1.30 % | +8.4 | −3.86 % | +0.003 | +0.4 % |
| 1500 | +0.04 % | +0.74 % | +0.143 | +1.49 % | +9.3 | −3.47 % | +0.008 | +1.0 % |
| 1400 | −0.07 % | +0.78 % | +0.116 | +1.35 % | +9.2 | −3.53 % | +0.018 | +2.4 % |
| 1200 | −0.18 % | +0.77 % | +0.026 | +0.30 % | +3.3 | −1.96 % | +0.036 | +6.0 % |
| 1000 | +0.10 % | −0.28 % | −0.058 | −1.87 % | −15.4 | +4.01 % | +0.027 | +10.0 % |
| Band | ±2.5 % | ±1.5 % | ±0.2 | ±2 % | ±20 | ±5 % | ±0.1 | — |

Motored at 2200 rpm the levels differ beyond these bands: the crank-angle cycle has a −0.38 bar
compression–expansion loss and 5.8 kW wall heat from the gas, the mean-value cylinder none and
−1.5 kW; it is reported, not banded (cylinder design R7).

## 3. Shared calibration

Engine 1's calibration now fits the crank-angle level to the published targets (intake `C_d`
0.498 to the rated air flow; mixing-controlled Wiebe duration quadratic to the torque at 2200,
1800, 1500 and 1200 rpm) and generates the mean-value maps from it: volumetric efficiency
`c_v = [0.921, 0.148, −0.085]`, pumping `c_p0` 18.1 kPa and `c_i` 502.5, peak-pressure `x_cv`
0.048, wall-heat exponent 0.87, `θ_g` 0.30 and `(hA)_ref` 143.3 W/K. Assumptions K6 and K13
are removed; C1–C11 carry the crank-angle level. Validation (`esim-report validate`): every row
passes; held-out torque +0.29, +1.16, +1.86 % at 2000, 1600, 1400 rpm; exhaust temperature
+31.9 K; friction power +2.27 %.

## 4. Heat rejection, held out

| Quantity | Published | Model | Deviation | Threshold | Role |
|---|---|---|---|---|---|
| Heat rejection to coolant, rated | 46.4 kW | 46.60 kW | +0.42 % | ±10 % | held out |

Woschni's published constants at scale 1 give 42.6 kW in-cylinder wall heat at rated; the rest
is the exhaust port and oil paths of the thermal network. Woschni's constants carry a ±20 %
sensitivity range (C3), wider than this agreement, so it is a consistency check of the
correlation, not a sharp test.

## 5. Per-cylinder faults

Three catalogue entries at the crank-angle level (`level = "crank_angle"`): `misfire_cyl3`
(fuel factor 0), `injector_drift_cyl2` (0.9), `compression_loss_cyl4` (leak 2 mm², sized with
the motored compression test: 0.56 mm² gives the manual's 350 kPa largest cylinder spread).
The matrix has a new column "Crank": the controller-side segment accelerations
(`seg.cyl<n>_dev`, design 7.3) beyond four noise standard deviations of the crank-angle twin, with
a floor of 1e-3. Signatures (window 45–65 s; `~` changed both ways):

| Point | misfire_cyl3 | injector_drift_cyl2 | compression_loss_cyl4 |
|---|---|---|---|
| rated | Crank 3− (1+ 2+ 4+); ECT −, MAT −, OilP +; MAP, Speed, Fuel ~ | Crank 2~; MAT −, Speed ~ | MAT ~, Speed ~ |
| peak | Crank 3− (1+ 2+ 4+); ECT −, MAT −, MAP −, Rail −; OilP, Speed ~ | Crank 2− (1+); MAT −, Speed ~ | Crank 4− (2+); MAT −, MAP ~ |
| part | Crank 3− (1+ 2+ 4+); MAT +, Rail +, Fuel +; MAP, OilP, Speed ~ | Crank 2~; Rail +, Fuel +, Speed ~ | Crank 4−; MAT −, Rail +, Fuel +, Speed ~ |
| idle | Crank 3− (1+ 2+ 4+); Fuel +, Speed ~ | Fuel + | Crank 4− (3+; 1, 2 ~); Fuel + |

These are the full re-run of the M5 matrix on the final calibration (the M5 report carries the
tables). The misfire names its cylinder at every point; the governor restores speed with more
fuel, so no other signal names the cylinder. The 10 % injector shortfall names cylinder 2 at
peak, partly (`~`) at rated and part load, and not at idle. The 2 mm² leak names cylinder 4 at
peak, part load and idle, not at rated. The three are isolable from each other and from every
other catalogued fault; of the 666 pairs of detected faults 664 are isolable, the two
exceptions being M5's. The controller's own diagnosis detects none of them (no per-cylinder
code); the method campaign has no false alarm in 168 runs.

## 6. Defects found and fixed

1. Crank-segment mean speeds put a misfire in the following cylinder: the minimum of the mean
   speed lags the missing torque by one segment. The segment measure is now the speed change
   across the segment.
2. The turbocharger shaft energy check failed in crank-angle runs (rated misfire, every idle
   run): the manifolds see the cylinder flows step at firing frequency, and one SDIRK step per
   tick did not close `½ J ω²`. The air path takes 8 substeps per tick at this level.
3. The M4 round-trip scenario's oil-pressure offset no longer put the reading between the two
   derate thresholds after the recalibration (454 kPa before the fault at 1500 rpm): offset
   −246 kPa instead of −222 kPa.
4. The controller's smoke-limit air estimate used a constant volumetric efficiency; it uses the
   generated `η_n(n)` polynomial.
5. Negative friction at low speed: with the fitted constant term −1.08 bar the Chen–Flynn sum
   went negative below about 1000 rpm, and a fuel-cut engine settled at 411 rpm. FMEP is now
   held at or above zero by the existing smooth floor (F7; assumption C12).
6. The controller-calibration derivation lost its first motored point; the motored chain now
   continues from the fired rated solution.
7. **Zero-flow pumping work.** With friction floored, the EC6 shutdown run coasts to rest and
   the gas energy balance E failed at 41.27 s (0.066 rad/s): residual −2.7626e-8 J against a
   bound of 1.13e-10 J, equal to the cylinder's indicated-work term (−2.7626e-8 J) with
   `Q_wall` 0. Integrator stages reached `ω` −1.4e-3 to −5.8e-3 rad/s, where the mean-value
   cylinder returns zero streams but its pumping torque `PMEP s(ω)` still books the work
   `P_pump` on the gas. With no stream to carry it, the zero-flow cylinder now gives it to the
   walls, `Q_wall = P_pump`: on the same tick the residual is −3.1e-14 J (`W_ind` −2.7626e-8 J,
   `Q_wall` +2.7626e-8 J). Cylinder design, numerical treatment, Domain.
8. **Torque-controlled dynamometer at rest.** The prescribed load torque then drove the stopped
   crank backwards past the −1 rad/s range bound (41.41 s). The torque-controlled dynamometer
   now applies `Tq_set s(ω)`, the standstill factor (M1) the friction and pumping torques
   already use; unchanged above 20 rad/s.
9. **Wall heat at vanishing flow.** At 46.1 s (`n` 5e-12 rpm) the exhaust enthalpy of (X1)
   reached 3.97 MJ/kg: `Q_wall/ṁ ∝ ṁ^(a−1)` grows without bound for a flow exponent `a < 1`.
   The flow factor of (W1) is now `r (r² + r_ε²)^((a−1)/2)`, `r_ε` = 1e-3, equal to `r^a`
   within 1e-5 down to idle; the calibration's wall-heat fit uses the same function. Rated
   values change below 1e-8.
10. **Shaft energy bound at an abrupt transient.** In the re-run matrix the crank-sensor
    missing-edges fault at idle (mean-value level) stopped at 5.023 s on K: residual 8.88e-7 J
    against 4.70e-7 J, after the controller lost and regained sync and stepped the fuel. The
    residual is the integrator's error in `½ J ω²`, third order in the step: 8.9e-7, 1.3e-7,
    1.7e-8, 2.3e-9 J at 1, 2, 4, 8 substeps per tick. The bound `10⁻⁶ s` claimed to bound
    that error but does not scale with the transient; K and C now add
    `J |Δω_k| |Δω_k − Δω_(k−1)|`, the error estimate `J h³ ω̇ ω̈` from this and the previous
    tick's speed change (4.8e-5 J here; zero in steady running, orders below a missing work
    term). Plant-assembly design, Section 8.1.
11. **Turbine work at unit pressure ratio.** The crank-angle idle misfire run stopped at
    59.59 s: exhaust pulsation took the turbine pressure ratio to 1.00000001 at a spinning rotor
    (3133 rad/s), where the cubic efficiency Form Z beyond its upper zero (`C < 0`) gives a
    specific work growing as `1/c_s`; the outlet enthalpy target reached 8.7 MJ/kg. Beyond the
    upper zero `g` now continues as the quadratic matching the cubic to the second derivative,
    so the specific work stays of the order of `U²` (turbomachinery design, 6.3; test T4).
12. The method campaign ran per-cylinder faults at the mean-value level; it now uses each
    fault's level, with a crank-angle fault-free run per point.

## 7. Open issues

1. **Low-speed friction.** The generated pumping map takes most of the 13 kW motoring power at
   rated, leaving `a0` at −1.08 bar (cylinder design R9); the floor (C12) holds FMEP at zero
   below about 1000 rpm (0.06 kW at 1000 rpm full load). Fired friction is 6.6 % of brake plus
   friction at rated, below the usual 7–15 %.
2. **`θ_g` at its grid bound** (0.30): the wall-heat speed trend of the crank-angle level wants a
   lower gas-temperature weight than the mean-value form allows.
3. **Motored cycle.** The mean-value cylinder has no compression–expansion loss and heats a
   motored charge (R7); the crank-angle level shows −0.38 bar and +5.8 kW.
4. **Peak pressure trend.** The mean-value `x_cv` form spans −9.8 to +10 % against the crank-angle
   level across speed (P2).
5. **Cranking compression.** The motored cylinder at 200 rpm reaches 4.67 MPa gauge against the
   manual's 2.83–2.97 MPa [src:deere-ctm104-base-engine-2014 p.455]: the model has no ring
   blow-by at cranking speed and the test gauge's volume is not modelled. The compression-loss
   fault is sized on the spread, not the level.
6. **Valve lift.** The base engine manual's 8.42 mm intake lift
   [src:deere-ctm104-base-engine-2014 p.544] makes the calibrated intake `C_d` 0.50, at the low
   end of typical values; valve timing (C1) is unpublished.
7. **Speed.** A crank-angle run takes one to two times real time, against a fraction of real
   time at the mean-value level.
8. **Tooth-edge accuracy not tested on its own.** Edges come from the tick-boundary angle and
   speed through the sensor bank's cubic Hermite; no test compares them with edges solved on
   the crank-angle substeps.
9. **Truth residual at this level.** In the re-run matrix the MAT truth residual flags all three
   per-cylinder faults at part load: it subtracts the sensor's linear lag of the location
   change, which does not describe its response to the intake pulsation of a crank-angle run.
