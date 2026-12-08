# Degradation and maintenance

Design of milestone M8 ([roadmap](../roadmap.md)): degradation states of engine 1, a
duty-cycle abstraction, a multi-rate scheme that couples them to the plant, a fleet Monte
Carlo and a maintenance policy optimiser. Exit check: the multi-rate scheme matches brute
force on short horizons, and the manufacturer's interval is recovered under the
manufacturer's assumptions. Use ([charter](../charter.md)): optimal maintenance windows set
against the documented OEM intervals.

Models and parameters come from the survey in [degradation](../references/degradation.md);
`DG*` and `MC*` are the labelled assumptions of this design, in
`data/engines/deere-4045/model/assumptions.toml` with their ranges. The parameter build
(`uv run esim-params build deere-4045-hf285-t3`) writes them, with the facts they use, into
`deere-4045-hf285-t3.wear.toml`; rate constants that no source gives are written by the wear
calibration (`esim-maint calibrate`) into `deere-4045-hf285-t3.wear-calibration.toml`, each
with the target it meets. Costs are assumptions throughout.

## 1. Decisions

| Item | Decision |
|---|---|
| States | 18 per engine (Section 2), plain numbers on a slow clock in operating time; calendar effects enter through the duty's utilisation. |
| Coupling to the plant | Through the existing hooks only: air cleaner area factor, charge air cooler fouling, compressor and turbine efficiency factors, injector flow and spray factors, blow-by fraction, oil viscosity factor. No plant code changes. |
| Duty cycle | Steady modes with time shares (ISO 8178 C1 and D2 for the field, rated continuous for the manufacturer's case) and an environment (dust, fuel sulfur, cold starts, utilisation). |
| Fast model | Steady solves of the calibrated plant at each mode with the current hooks; a transient cycle on the bench for the check against brute force. |
| Slow clock | Heun's method on mode-averaged rates; 10 h steps in fleet runs (DG47); events at their exact times. |
| Fleet | Linear stress model around the new engine (base and Jacobian from steady solves), lognormal unit-to-unit multipliers, counter-based random numbers keyed by seed and unit. |
| Optimiser | Interval sweeps by fleet Monte Carlo with common random numbers (age-based); condition-based policies on oil analysis, the restriction indicator, coolant tests and blow-by; the age-replacement criterion of Rausand for the OEM rule. |
| Code | `crates/esim-wear` (models, policies, fleet, optimiser; no plant dependency), `crates/esim-maint` (plant coupling, calibration, multi-rate check, `esim-maint` binary). |

## 2. Degradation states of engine 1

Units are SI; `ṁ_f` fuel flow, `ṁ_a` air flow, `φ` equivalence ratio, `p_max` peak cylinder
pressure, `ω` crank speed, `T_o` and `T_c` oil and coolant temperatures, all from the plant at
the mode; subscript `r` is the reference point (rated speed and full-load fuel, new engine,
from the calibration). `u_*` are the unit's multipliers (Section 6).

### Oil

Oil mass `m = V_pan ρ` (DG1, DG2). Consumption is made up with new oil (daily level check
[src:deere-omrg37407-powertech-e-operators-manual-2018 p.91]):

```
q = c_oc ṁ_f B / m                     turnover (1/s), c_oc 0.1 % of fuel (DG3)          (G1)
dw_s/dt = u_oil k_s ṁ_f (φ/φ_r)^n B / m − q w_s          soot, n = 3 (DG5)               (G2)
dw_f/dt = u_oil (k_d ṁ_f + N_cs m_cs) / m − w_f / τ_ev(T_o) − q w_f                     (G3)
          τ_ev = τ_100 exp(−(T_o − 373.15)/T_e)  (DG7, DG8), m_cs per cold start (DG9)
dTBN/dt = −u_oil (k_a + k_S S) ṁ_f B / m + q (TBN_0 − TBN)                             (G4)
ds/dt   = (s_∞ − s)/τ_sh · ω/ω_r              shear of the VI improver (DG10, DG11)    (G5)
```

`B` is the blow-by ratio (G13): soot and acids reach the oil with the blow-by. TBN_0 is
10.5 mg KOH/g for Plus-50 II [src:deere-plus-50-ii-product-specification-sheet p.1]. Soot
accumulates linearly at constant fuel flow [src:agocs-2024-lubricants-soot-oil-condition p.10];
no open soot transfer coefficient exists, so `k_s` puts soot at 1 % after 500 h of rated
duty (DG4, Deere normal band). No open TBN model exists either (reference, Section 1.1):
`k_a` and `k_S` are fitted to the manufacturer's own interval grid (Section 9).

Viscosity at 100 °C by the logarithmic mixing rule
[src:taylor-2021-lubricants-fuel-lubricant-interactions p.4] of the sheared oil and fuel
(DG12), thickened by soot (DG13):

```
ν_100 = exp((1 − w_f) ln(ν_0 (1 − s)) + w_f ln ν_fuel) (1 + c_soot w_s)                (G9)
I = max((TBN_0 − TBN)/(TBN_0 − TBN_lim), w_s/w_s,lim, w_f/w_f,lim, (ν_0 − ν_100)/(ν_0 − ν_lim))   (G10)
```

`I` is the oil condition index: 1 at the first condemning limit. Limits: TBN 3 mg KOH/g
(DG14), soot 3 % (DG15), fuel 2 % (DG16), ν_100 12.5 cSt (DG17); their sources and the other
OEMs' values are in the reference, Section 2.

- Hook: `k_visc = ν_100 / ν_0` (friction and turbocharger bearings).
- Signature: oil analysis (TBN, soot, fuel, viscosity at 100 °C); a rising sump level with
  dilution [src:deere-omrg37407-powertech-e-operators-manual-2018 p.31].

### Air cleaner

Dust captured `m_d`; restriction at the reference flow linear in it
[src:dziubak-2021-separations-two-stage-air-filter p.1]:

```
dm_d/dt = u_dust c_dust (ṁ_a / ρ_amb) η_f                                               (G11)
Δp_ref = Δp_new + (Δp_lim − Δp_new) m_d / m_cap
```

`Δp_new` is the 3 kPa test restriction the plant's sound filter area passes rated flow at
[src:deere-4045hf285-performance-curve-86kw-2006 p.1]; `Δp_lim` the 6.25 kPa dirty-cleaner
limit [src:deere-4045hf285-performance-curve-86kw-2006 p.2], at which Deere's indicator calls
for a new element (625 mm H2O [src:deere-omrg37407-powertech-e-operators-manual-2018 p.91]);
`m_cap` the paper area (DG18) times 0.235 kg/m² of dust holding
[src:dziubak-2021-separations-two-stage-air-filter p.7]; `η_f` 99.9 % (DG19).

- Hook: area factor `1/√(Δp_ref/Δp_new)` (orifice law at fixed flow).
- Signature: restriction indicator; lower boost and air flow at a given fuel, higher
  exhaust temperature.

### Charge air cooler, turbocharger, injectors

Asymptotic fouling, as the data on EGR coolers suggest
[src:lance-2018-ijhmt-egr-cooler-fouling-operating-conditions] and as the turbocharger data
are given (efficiency recovered by cleaning):

```
df_cac/dt  = u_cac (1 − f_cac)/τ_cac · c_dust u_dust / c_ref       (DG20–DG22)           (G6)
df_c/dt    = u_t (1 − f_c)/τ_t · ṁ_a/ṁ_a,r;   df_t/dt = u_t (1 − f_t)/τ_t · ṁ_f/ṁ_f,r   (G7)
df_i/dt    = u_i (1 − f_i)/τ_i · ṁ_f/ṁ_f,r
```

- Charge air cooler: conductance loss `0.3 f_cac` (DG20, the EGR-cooler field loss
  [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.4]); hook: fouling resistance
  `R = L/(1 − L)/UA_ref`, `UA_ref` of the core at design flows. Signature: intake manifold
  temperature after the cooler rises at a given load.
- Turbocharger: efficiency losses 2.7 % (compressor) and 3 % (turbine) when fully fouled
  [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.30]
  [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.29]; time constant 4000 h
  (DG23). Hook: efficiency factors. Signature: lower boost, higher exhaust temperature.
- Injectors: flow loss 5 % [src:mcgilvery-imperial-diesel-injector-nozzle-deposits p.4],
  spray loss 1 % (DG24), time constant 4000 h (DG25). Hooks `k_inj`, `k_eta_inj`. Signature:
  full-load torque loss; the governor's fuel command rises at part load.

### Rings and liners, blow-by

Liner wear at the top-ring reversal, linear after run-in
[src:koszalka-2011-ein-prc-durability-prediction p.3-4]:

```
dw/dt = u_l ẇ_ss · R_ri · L · D · O                                                     (G12)
L = (p_max/p_max,r)(ω/ω_r) / L_ref · c̄_m / c̄_m,K          ring load and sliding speed
D = 1 + (c_dust u_dust (1 − η_f) / c_w)^1.14                abrasive dust
O = (1 + γ I) / (1 + γ/2)                                  oil condition
```

`ẇ_ss` = 1.35 µm per 10,000 km after run-in, `R_ri` = 4.85 during the first 50,000 km
[src:koszalka-2007-kones-cylinder-liner-wear-profile p.3], per hour at the trucks' mean road
speed (DG26) and relative to their mean ring load (DG27); `c̄_m/c̄_m,K` = 0.83, the rated
mean piston speeds of engine 1 and of the 6.8 L engine (120 mm, 2800 rpm
[src:koszalka-2011-ein-prc-durability-prediction p.4]). Dust: life 7000 h at 0.2 mg/m³ and
about 2000 h at three times the dust [src:dziubak-2022-energies-inlet-dust-engine-wear p.20]
give the exponent ln 3.5 / ln 3 = 1.14; `c_w` (DG29) is where abrasive wear equals the
dust-free wear. Oil: γ = 1 (DG30), up to 4.2 by the 420 % wear increase at the end of oil
life [src:agocs-2024-lubricants-soot-oil-condition p.19]; the published rates already
contain oil changed on schedule, hence the normalisation.

Blow-by over that of a run-in engine, linear in the wear beyond run-in (32.75 µm), 2.5 at the
liner wear limit of 0.1 mm (DG28; facts `limit.cylinder_liner.wear.max`, `limit.blowby.max`):

```
B = 1 + 1.5 max(0, w − w_ri) / (w_lim − w_ri)                                          (G13)
```

The slope this gives, 2.2 % of run-in blow-by per µm, is the Koszałka regression of
full-load blow-by on mileage [src:koszalka-2010-kones-combustion-chamber-tightness p.5]
divided by the post-run-in wear rate (Section 10). The 2.5 ratio is where Koszałka's model
puts end of life [src:koszalka-2011-ein-prc-durability-prediction p.4-5].

- Hook: blow-by fraction `(B − 1) x_0`, `x_0` the run-in blow-by (100 L/min / 2.5 at
  crankcase density) over rated air flow.
- Signature: crankcase blow-by flow (Deere maximum 100 L/min), oil consumption, Fe and Cr
  in oil (not modelled, Section 12).

### Bearings

No open bearing wear rate exists (reference, Section 1.3). Clearance growth follows load,
sliding speed, film thickness (viscosity at oil temperature, DG32) and oil condition:

```
dc/dt = u_b k_b (p_max/p_max,r)(ω/ω_r)(ν_r(T_o,r)/ν(T_o))^1 · O                       (G14)
```

`ν(T)` is log-linear between the oil's 40 and 100 °C values (128 and 15.6 cSt
[src:deere-plus-50-ii-product-specification-sheet p.1]) times `k_visc`. `k_b` is calibrated
(C6) so that the rod bearing clearance (new 0.05–0.127 mm, wear limit 0.152 mm, facts) reaches
its limit at 1.2 times the liner life under the OEM duty (DG31). No plant hook: the plant has
no oil pressure model (Section 12). Signature: clearance at teardown; Pb, Sn, Cu in oil.

### Valves

Lewis's recession model [src:lewis-2004-valve-recession-predictive-model p.7-10]: impact wear
`K N e^n` with impact energy growing with the square of speed, sliding wear proportional to
seat load, and wear slowing as the seat widens, `(A_i/A)^j`:

```
dr/dt = u_v k_v [0.7 (ω/ω_r)^(2n+1) + 0.3 (ω/ω_r)(p_max/p_max,r)] (1 + r/r_w)^(−j)    (G15)
dlash/dt = −dr/dt                r_w = seat width · sin θ cos θ
```

Impact share 0.7 [src:lewis-2004-valve-recession-predictive-model p.12]; `n` = 1, `j` = 10
for a cast seat [src:lewis-2004-valve-recession-predictive-model p.13] (DG34); seat width
1.5–2.0 mm (facts), angle 30° (fact since the assumption audit
[src:deere-ctm104-base-engine-2014 p.546]; 45° assumed before, DG33); exhaust 1.5 times intake
(DG35). Lash: intake set 0.36,
checking range from 0.31 mm; exhaust 0.46, from 0.41 mm (facts). `k_v` is calibrated (C4) so
that exhaust lash reaches the bottom of its checking range after the OEM 2000 h check interval
[src:deere-omrg37407-powertech-e-operators-manual-2018 p.91] under the OEM duty: this
mechanism is calibrated to the interval, not validated by it. Lash at zero holds the valve
open: a failure. No plant hook (the mean-value plant has no valve timing). Signature: lash at
adjustment.

### Coolant

First-order inhibitor depletion, part calendar (DG36), part operating with temperature (DG37):

```
dC/dt = −u_c C (k_cal / util + k_op exp((T_c − T_c,r)/T_e))                            (G16)
dD/dt = max(0, (C_lim − C)/C_lim) / τ_cav                                               (G17)
```

`k_cal`, `k_op` put `C` at its limit (DG38) after 6000 h at 1000 h per year, the COOL-GARD II
drain at 6 years or 6000 h [src:deere-omrg37407-powertech-e-operators-manual-2018 p.41] (C3):
calibrated to the interval. Below the limit, cavitation damage of the wet liners accumulates
(DG39); `D = 1` is a perforated liner. Signature: coolant test (inhibitor level).

## 3. Duty-cycle abstraction

A duty is a set of steady modes with time shares and an environment, so that thousands of
hours need a handful of plant solves, not a transient simulation:

| Duty | Modes | Hours per year | Dust (mg/m³) | Cold starts per hour |
|---|---|---|---|---|
| `oem` | rated speed, full load | 1000 (DG42) | 0.5 | 0 |
| `c1` | ISO 8178 C1: 2200 rpm at 100/75/50/10 % torque (0.15/0.15/0.15/0.10), 1500 rpm at 100/75/50 % (0.10 each), low idle (0.15) [src:dieselnet-iso-8178-4-test-cycles p.1] (DG40) | 1500 | 20 | 0.2 |
| `d2` | ISO 8178 D2 at 1800 rpm: 100/75/50/25/10 % torque (0.05/0.25/0.30/0.30/0.10) [src:dieselnet-iso-8178-4-test-cycles p.1] (DG41) | 4000 | 0.5 | 0.01 |

Intermediate speed is the 1500 rpm peak-torque speed (inside 60–75 % of rated); 1800 rpm is
the 60 Hz generator speed [src:deere-4045hf285-genset-spec-sheet-2016 p.1]. Torque fractions
refer to the new engine's maximum at the mode speed, fan on the crank. A full-load mode runs
at the controller's full-load fuel limited by its smoke fuel; a part-load mode at its torque
(secant on fuel). A degraded engine that cannot reach a mode's torque runs at full load and
records the shortfall as lost power. Low idle at zero torque does not converge in the steady
solver (M3 open issue); that mode is solved at the lowest torque that converges, in 10 N m
steps (Section 12). Field fuel sulfur 15 ppm (DG45).

## 4. Coupling and the multi-rate scheme

```mermaid
flowchart LR
  X[states x] -->|hooks h of x| P[plant: steady modes or bench cycle]
  P -->|stress per mode| R[rates f of x and stress]
  R -->|mode average, Heun| X
```

The fast model gives the stress of each mode at the current hooks; the slow clock integrates
the states with the mode-averaged rates over a slow step `Δ` (Heun's method: rates at `x`
and at the Euler predictor, each with its own hooks); then the hooks change for the next
step. The coupling back to engine performance is the hooks: fuel per kWh, boost, smoke
limit, peak pressure and temperatures move with them, and the rates follow.

Three fast models:

1. **Segments**: one run of the representative transient cycle on the bench per Heun stage,
   hooks frozen during the run, rates averaged over its ticks.
2. **Modes, plant re-solved**: the duty's steady modes re-solved at every stage.
3. **Modes, linear**: `s_m(h) = s_m(h_new) + J_m (h − h_new)`, the Jacobian by forward
   differences of the steady solves (steps about a third of each hook's end-of-life change);
   used by the fleet, where every unit takes thousands of slow steps.

**Sub-steps.** The plant is sampled at the two Heun stages only, but the rates of the slow
states depend on the oil states, which relax within a step: the liner and bearing rates
follow the oil condition index and the viscosity (G9, G12, G14), which follow shear, fuel
dilution, soot and TBN (time constants of tens of hours with the audited oil, DG10 to
DG12). Heun's trapezoid samples those rates only at the two ends of the step, so a step
several of their time constants long misses the exponential approach in between. Each step
is therefore split into `n` sub-steps, `n` the smallest integer with
`λ_max Δ / n ≤ 0.5`, `λ_max` the largest decay rate of soot, fuel, TBN and shear at the
first stage. The predictor integrates the sub-steps with the first stage's stress held
(exponential Euler); the corrector integrates them with exponential Heun on the rates
`(1 − θ) r₁(y) + θ r₂(y)` at time fraction `θ` of the step, `r₁` and `r₂` the rates of the
two stages' stress at the sub-step's state `y`. For the segment scheme a stage's rates at
`y` are its segment mean plus the change of the bin-weighted rates under the segment's
bin-mean stresses from the stage's state to `y` (exact at the stage's state), so the bench
still runs once per stage. With `n` = 1 the step is Heun's step as before; the fleet's
10 h step gives `n` = 1 except where the oil is hot enough that fuel evaporates within a
few hours.

### Check against brute force

Brute force: the bench runs the representative cycle (governor at 1800 rpm, torque steps
25/75/50/10 % of 453 N m, 3 s each, torque-controlled dynamometer) continuously; every tick
the states advance with that tick's stress, and the hooks are written before every step.
Rates are multiplied by an acceleration `A`. Two configurations: six 12 s cycles carry
1000 h (`A` = 50,000; each cycle 167 h, a slow step 17 times the fleet's) for the slow
states, and 40 h (`A` = 2000) for fuel dilution and shear, whose time constants of tens of
hours a strongly accelerated cycle would not resolve.

For the mode abstraction of the cycle, each torque level is split into its first second
and the remaining two (8 bins); the bins' transient means are recorded over the same span
of bench time as the run they stand for, so the slow thermal drift of the bench is in them.

Compared: final states after the horizon, for the segment scheme at `k` = 1, 2, 3, 6 cycles
per slow step and for the mode abstraction (plant re-solved) at `k` = 1 and 6; and the mean
fuel flow per torque level over the last cycle. The two Heun stages of a segment step stand
for the same span of operation, so each runs on its own bench and the two benches advance
together, one cycle per step: at one cycle per step a stage sees the bench time, and the
slow thermal drift of the bench, that brute force has over the same span. Tolerance, fixed
before the runs: every state's change within 2 % of brute force for the segment scheme at
one cycle per step and within 5 % for the mode abstraction, whose stress comes from steady
solves. The test (`crates/esim-maint/tests/m8.rs`) runs both configurations with six
cycles, on engine 1 (Deere 4045 HF285) and engine 2 (Series 60 12.7 L); engine 3 (DT 466)
has no cycle bench yet: its bench lacks the full-load parameter group the cycle needs.

Design decision, from the check: on a duty defined by a transient cycle, the mode
abstraction serves every state except soot in oil; soot comes from full-fidelity segments.
Soot input grows with `φ³` (G2), and bin means lose the `φ` peaks after each load step:
on the audited engine 1 the fuel-weighted time mean of `φ³` is 3.9 % above that of the bin
means, and the mode abstraction misses soot by 5.4 % (1000 h) and 6.9 % (40 h), against
1.2 % and 0.0 % for segments. Every other state meets 5 % (worst: inhibitor 0.8 %, bearing
0.7 %). On duties defined by steady modes (ISO 8178 C1, D2, the OEM duty) there are no
transients inside a mode and the question does not arise.

## 5. Maintenance actions

| Action | Effect on the states | Cost (MC*) |
|---|---|---|
| Oil and filter change | soot, fuel, shear 0; TBN new | parts 120, 1 h (MC3) |
| Oil sample | none; reads the index | 30 (MC4) |
| Air cleaner element | dust 0 | parts 80, 0.5 h (MC5) |
| Charge air cooler cleaning | fouling 0 | 1 h (MC6) |
| Coolant drain and refill | inhibitor 1 | parts 150, 2 h (MC7); test 15 (MC8) |
| Valve clearance adjustment | both lashes to their settings; recession stays | 20, 2 h (MC9) |
| Overhaul | everything new but the charge air cooler | 12,000, 40 h downtime (MC10) |
| Forced overhaul (liner or bearing limit in service) | as overhaul | 2 × 12,000, 120 h (MC11) |
| Valve failure (lash at zero) | seat and lash of that valve new | 2500, 16 h (MC12) |
| Cavitation failure (`D = 1`) | coolant new | 4000, 24 h (MC13) |

Labour 100 CU/h (MC1), downtime 50 CU/h (MC2). Running costs: fuel burned beyond the new
engine's on the same duty at 1.2 CU/kg (MC14), output not delivered at full-load modes at
0.1 CU/kWh (MC15).

## 6. Fleet Monte Carlo

Each unit draws nine lognormal multipliers of mean 1 (oil, dust, cooler, turbocharger,
injector, liner, bearing, valve, coolant; coefficients of variation DG46) and a duty by the
fleet's shares, from Philox4x32-10 keyed by the fleet seed, stream `esim-wear/unit` and the
unit index. A unit is the same engine under every policy (common random numbers) and the
result does not depend on the number of threads (units independent, summed in index order).
Each unit runs 30,000 h under the policy; cost per operating hour is the renewal-reward
estimate; the fleet mean carries its standard error.

## 7. Policies

| Item | Fixed (age or block) | Condition-based |
|---|---|---|
| Oil | every `T` h or 12 months [src:deere-omrg37407-powertech-e-operators-manual-2018 p.91] | oil analysis every `Δ` h, change when the index or its linear forecast to the next sample reaches a threshold (trend forecasting [src:raposo-2019-actuators-urban-bus-oil-condition-prediction p.3]) |
| Air cleaner | every `T` h | restriction indicator at `Δp*` (P-F [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.1]) |
| Coolant | every `T` h or 6 years | test every 500 h, change below a threshold |
| Valves | adjust every `T` h | none (lash is only seen when checked) |
| Overhaul | every `T` h | blow-by at a multiple of run-in |
| Charge air cooler | clean every `T` h | none |

Age-based is block-based for the items here: a fixed-interval item is renewed only at its
scheduled time, except overhaul and failures, which restart its clock.

## 8. Optimiser

For each item, with the others at the manufacturer's schedule: a sweep of the interval (or
threshold) by fleet Monte Carlo, same seed for every candidate; the optimum is the lowest
mean cost per hour, reported with the plateau of candidates within one combined standard
error. The age-replacement criterion `C_A(t0) = (c + k F(t0)) / ∫0^t0 (1 − F)` with `F` the
empirical life distribution [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.7]
is implemented for the OEM rule and checked on Weibull lives against Rausand's stationarity
condition [src:rausand-ntnu-ch9-optimization-of-replacement-intervals p.18].

## 9. OEM interval recovery

Deere sets the oil interval of its Tier 3 PowerTech engines by oil pan size per kW and fuel
sulfur, for Plus-50 oils capped at 500 h
[src:deere-omrg37407-powertech-e-operators-manual-2018 p.37]; for engine 1's 86 kW rating every
listed pan gives 500 h below 5000 mg/kg sulfur and 250 h from 5000 to 10,000 mg/kg
[src:deere-omrg37407-powertech-e-operators-manual-2018 p.38].

The manufacturer's assumptions, as this design states them:

1. Duty: continuous operation at the rated point, 86 kW gross at 2200 rpm and full load, at
   the rating's test conditions; the most severe steady duty of the rating.
2. Fuel: sulfur at the upper bound of each band.
3. Oil: Plus-50 II, TBN 10.5 mg KOH/g new, 15.6 cSt at 100 °C.
4. Oil fill: the smallest pan listed for the rating (option 1903, 13.0 L, 0.151 L/kW); for
   the grid, each column's lower bound times 86 kW.
5. Engine: new (run-in blow-by), nominal rates: no unit-to-unit variation; the interval must
   hold for the nominal engine at its worst duty.
6. The oil is condemned at its first used-oil limit (G10), and passing it is not acceptable:
   the cost of a failure is 10⁶ times that of a change.
7. Intervals are chosen among the values the manufacturer prints in its oil tables and capped
   at 500 h, the most it allows for Plus-50.

Under 5 and 6 every engine reaches the limit at the same time `t_L`, `F` is a step at `t_L`,
and the age-replacement optimum is the longest permitted interval below `t_L`. The recovery
is not circular: the acid input `k_a`, `k_S` (C5) is fitted to the seven grid cells below the
cap in the 0.10 and 0.12 L/kW columns; engine 1's pans, at 0.151 L/kW and above, fall in the
0.14 column, whose cells and engine 1's own row are held out.

## 10. Tests

- Mechanisms against published numbers (`crates/esim-wear/tests/mechanisms.rs`): the blow-by
  slope against Koszałka's regression; liner life of the reference truck duty against the
  500,000–800,000 km observed; the dust exponent against Dziubak's 7000 h and 2000 h; soot
  linear in time at constant duty; the 625 mm H2O indicator reached at the dust capacity; the
  age-replacement optimum against Rausand's Weibull condition.
- Determinism: a fleet run is bit-identical across runs and thread counts.
- Plant coupling (`crates/esim-maint/tests/m8.rs`): the multi-rate check of Section 4; the
  OEM recovery of Section 9; the committed wear calibration reproduced; the linear stress
  model against plant re-solves at end-of-life hooks.
- Engines 1, 2 and 3: their regression tests unchanged.

## 11. Commands

```
uv run esim-params build deere-4045-hf285-t3                   wear parameter set
cargo run --release -p esim-maint --bin esim-maint -- calibrate     wear calibration overlay
cargo run --release -p esim-maint --bin esim-maint -- check         multi-rate check
cargo run --release -p esim-maint --bin esim-maint -- oem           OEM recovery
cargo run --release -p esim-maint --bin esim-maint -- coupling      linear model, hook effects
cargo run --release -p esim-maint --bin esim-maint -- optimise      optimisation tables
cargo run --release -p esim-maint --bin esim-maint -- sensitivity   sensitivity table
```

## 12. Limits of this design

- Wear metals in oil (Fe, Cr, Pb, Sn, Cu) are not computed: debris fractions and wear areas
  are not published for engine 1.
- Bearing wear has no plant effect: the plant has no oil pressure model.
- Valve lash has no plant effect until it fails: the mean-value plant has no valve timing.
- Low idle is solved above zero torque where the steady solver fails.
- Oxidation and nitration are not separate states; the acid term carries them.
- DPF soot and ash (Interim Tier 4 variant) are not modelled.
