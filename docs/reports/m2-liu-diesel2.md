# M2: LiU Diesel 2 reproduced with the project's components

LiU Diesel 2 is the open mean-value model of a Scania 13 L diesel
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.1] [src:liu-diesel2-software-2018]. This report
assembles it from the project's components with LiU's parameters, compares it with the
reference port `crates/esim-liu` (verified against the original code to 1e-12) in steady state
and over a step schedule, explains every systematic difference, and states the verdict on the
M2 exit check ([roadmap](../roadmap.md), [validation](../validation.md)).

The regression tests are `crates/esim-engine/tests/m2_liu.rs`; every number below is printed
by them (`cargo test -p esim-engine --test m2_liu -- --nocapture`). The LiU parameter file is
the `esim-liu` test fixture `ice_param.json` (LGPL-3.0-or-later, copyright Ekberg, Leek and
Eriksson; compressor model copyright Llamas); `esim-liu` is a dev-dependency of the engine
tests only, and no LiU code is copied into the project's crates.

## Setup

### Topology

| LiU element | Project component | Notes |
|---|---|---|
| Ambient `p_amb`, `T_amb`; after-treatment `p_ats` | ambient boundary at 100 320 Pa, 298 K | `p_ats = p_amb` in the parameter file |
| Compressor (LiU CPgui Ellipse model) | `Compressor`, Ellipse map, forward causality, LiU parameter mapping | variable properties (project physics) |
| Volume `V_c` at `T_c` | volumes `c` (11 L) and `cac` (1 L) | see the intercooler row |
| Intercooler: throttle evaluated at `T_cac` = 300 K | cooler restriction `c → cac`, ideal (`ε = 1 − 10⁻⁹`), ambient cold side at `T_cac`, 0.05 m² | LiU has no cooler pressure drop; this one drops at most 235 Pa (point C) |
| Throttle, Ohata flow function [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3] | restriction `cac → im`, `C_d A` = LiU's, actuator `thr`, `FlowLaw::Ohata` | actuator time constant 1 ms stands in for LiU's direct input |
| Intake manifold at `T_im` = 304 K | volume `im` (10 L); a second ideal cooler on the throttle with cold side at `T_im` | LiU's throttle (300 K) and manifold (304 K) temperatures differ; the project reproduces both |
| Cylinders: volumetric efficiency, indicated efficiency, pumping, ideal-cycle `T_e` | `CylinderBank` with the cylinder design's LiU mapping | [cylinder design](../design/cylinder-and-crankshaft.md), comparison points |
| Friction polynomial in fuel and speed | `Friction::liu(LiuPolynomial)` | new constructor, see Changes |
| Engine speed imposed | crank `CrankMode::Speed` | |
| Exhaust manifold `V_em`, heat loss `c_em,h` to `T_amb` (Eq. 22) [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4] | walled volume `em` (20 L), wall held at `T_amb`, constant conductance `c_em,h · c_p/c_pe` = 28.8 W/K | conductance keeps LiU's number of transfer units with the project's `c_p` (at 700 K, burned fraction 0.35) |
| Turbine: nozzle flow, quadratic efficiency in blade speed ratio | `Turbine`, `NozzleTurbine`, `TurbineEfficiency::Quadratic`, LiU mapping | variable properties |
| Wastegate, Ohata flow function [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.6] | restriction `em → amb`, `C_d A` = LiU's, actuator `wg`, `FlowLaw::Ohata` | |
| Turbo shaft `J_tc` | `Shaft` with `J_tc`, no bearing friction | LiU's `η_tm` includes the mechanical losses |

The gas is dry air burning C H₁.₉₃₈ (stoichiometric air–fuel ratio 14.7, LiU's `AFs`).

### Method

- **LiU steady state:** `esim_liu::LiuDiesel2` integrated with RK4 at 1 ms (20 s from the
  trajectory fixture's start state for D, A, B, C; 5 s from the row's state on the grid), then
  Newton on `dx = 0` until `|dx_i| ≤ 10⁻⁹ x_i` per second.
- **Project steady state:** `esim_engine::steady_state` from LiU's steady state as the guess,
  converged on both of its criteria (update and physical residual ≤ 10⁻⁹).
- **Points:** the cylinder design's D, A, B, C (800/40, 1200/100, 1500/150, 1800/200 rpm/mg,
  throttle open, wastegate closed), and the inputs of `points.csv` (fuel 20–250 mg, throttle
  0.05–1, wastegate 0–1, 600–2200 rpm) where LiU has a steady state inside its valid region:
  states within the parameter file's bounds and all 13 model constraints met (torque limits,
  turbine efficiency, smoke limit, compressor map margins). Of 1386 rows, 1074 reach a LiU
  steady state and 647 are valid; the regression test uses every second row (330 valid
  points). The project's solver converges at every valid point.
- **Step responses:** the schedule of `trajectory.csv` (fuel 100 → 180 mg at 2 s, wastegate
  0.3 → 0.1 at 5 s, throttle 1 → 0.6 at 7 s, speed 1200 → 1500 rpm at 8 s) from the fixture's
  start state; LiU is the fixture itself (RK4, 1 ms), the project runs its tick loop (SDIRK3,
  1 ms). Both are compared at the fixture's 1001 samples.
- **Quantities:** compressor outlet pressure `p_c`, intake and exhaust manifold pressures
  `p_im`, `p_em`, turbo speed `ω_tc`, compressor (air) mass flow `W_c`, brake torque `M_ice`,
  exhaust manifold temperature `T_em`. Differences are (project − LiU)/LiU.

## Results

### Comparison points D, A, B, C

| Point | `p_c` | `p_im` | `p_em` | `ω_tc` | `W_c` | `M_ice` | `T_em` |
|---|---|---|---|---|---|---|---|
| D | +0.146 % | +0.063 % | +0.069 % | +0.723 % | +0.051 % | −0.001 % | +0.906 % |
| A | −0.053 % | −0.100 % | +0.016 % | −0.062 % | −0.112 % | −0.054 % | +0.419 % |
| B | −0.420 % | −0.483 % | −0.367 % | −0.314 % | −0.495 % | −0.103 % | +0.360 % |
| C | +0.444 % | +0.365 % | +0.412 % | +0.380 % | +0.353 % | +0.003 % | −0.011 % |

LiU's steady states: D 107.5/106.7/109.0 kPa, 2531 rad/s, 0.094 kg/s, 312 N·m, 508 K;
A 168.4/165.8/150.1 kPa, 6346 rad/s, 0.220 kg/s, 917 N·m, 652 K; B 268.6/262.0/255.3 kPa,
9580 rad/s, 0.434 kg/s, 1414 N·m, 668 K; C 297.7/287.3/359.8 kPa, 11 153 rad/s, 0.572 kg/s,
1699 N·m, 802 K.

### Operating range

Absolute relative differences over the 330 grid points of the regression test:

| | `p_c` | `p_im` | `p_em` | `ω_tc` | `W_c` | `M_ice` | `T_em` |
|---|---|---|---|---|---|---|---|
| mean | 0.32 % | 0.31 % | 0.22 % | 0.57 % | 0.30 % | 0.09 % | 0.67 % |
| max | 1.31 % | 1.27 % | 0.89 % | 2.92 % | 1.25 % | 1.27 % | 3.40 % |

On all 647 valid rows the means are 0.31, 0.30, 0.21, 0.56, 0.30, 0.09 and 0.67 % and the
maxima of `ω_tc` and `T_em` 4.79 and 5.35 %, at low exhaust flow (cause 3).

### Step responses

Absolute relative differences over the 1001 samples:

| | `p_c` | `p_im` | `p_em` | `ω_tc` | `W_c` | `M_ice` | `T_em` |
|---|---|---|---|---|---|---|---|
| mean | 0.69 % | 0.67 % | 0.45 % | 0.67 % | 0.47 % | 0.20 % | 0.79 % |
| max | 1.70 % | 1.67 % | 8.17 % | 2.24 % | 2.43 % | 1.28 % | 29.7 % |

The two large maxima are single samples at steps (cause 4). Per step, time to 63 % of the
change to the end of the segment (`t63`), signed peak excursion from the value at the step,
and value at the end of the segment:

| Step | Quantity | `t63` LiU / project | peak LiU / project | end value LiU / project |
|---|---|---|---|---|
| fuel 100 → 180 mg | `p_im` | 1.27 / 1.18 s | +23.9 / +24.8 % | 163.9 / 165.4 kPa |
| | `ω_tc` | 1.13 / 1.05 s | +30.2 / +30.9 % | 6275 / 6334 rad/s |
| | `p_em` | 0.66 / 0.02 s | +15.9 / +16.3 % | 146.7 / 147.5 kPa |
| wastegate 0.3 → 0.1 | `p_im` | 0.95 / 0.93 s | +23.5 / +22.7 % | 202.3 / 202.9 kPa |
| | `ω_tc` | 0.88 / 0.86 s | +20.8 / +20.0 % | 7583 / 7601 rad/s |
| | `p_em` | 0.63 / 0.63 s | +18.7 / +18.3 % | 174.1 / 174.5 kPa |
| throttle 1 → 0.6 | `p_im` | 0.01 / 0.01 s | −1.84 / −1.91 % | 201.5 / 201.9 kPa |
| | `ω_tc` | 0.45 / 0.42 s | +1.39 / +1.37 % | 7691 / 7707 rad/s |
| | `p_em` | 0.96 / 0.92 s | −0.62 / −0.42 % | 174.3 / 174.7 kPa |
| speed 1200 → 1500 rpm | `p_im` | 0.94 / 0.91 s | +22.2 / +21.6 % | 246.2 / 245.6 kPa |
| | `ω_tc` | 0.72 / 0.70 s | +21.7 / +21.2 % | 9360 / 9343 rad/s |
| | `p_em` | 0.50 / 0.49 s | +37.4 / +36.7 % | 239.4 / 238.9 kPa |

Neither model overshoots its end value on the fuel, wastegate and speed steps. The project's
turbo-driven responses are 2–7 % faster. The `p_em` response to the fuel step is a fast jump
followed by the turbo-driven rise, and its 63 % point falls on the knee between them, so its
`t63` is not a useful measure; the peaks and end values agree.

## Causes of the differences

Each cause has a test that isolates it.

1. **Flow function of throttle and wastegate.** LiU uses Ohata's flow function
   [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3, p.6], which is `1/√2` of the isentropic
   function near `Π = 1` and 0.79 of it choked; LiU's discharge coefficients are fitted with it
   and do not carry over to the isentropic law. With the project's default isentropic law and
   LiU's `C_d`, the wastegate passes 27–41 % more flow: at grid points with the wastegate at
   least half open the mean differences are 10.6 % in `ω_tc` and 3.9 % in `p_em`, against
   0.77 % and 0.17 % with the Ohata law (`flow_law_explains_wastegate_differences`). The
   reproduction uses `FlowLaw::Ohata`, added to `esim-flow` for it.
2. **Throttle inlet temperature.** LiU evaluates the throttle at the cooled temperature
   `T_cac` while its compressor volume carries `T_c` (Eq. 9a)
   [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3]. An energy-conserving volume has one
   temperature, so a single volume `c` feeding the throttle passes the throttle gas at `T_c`: with the cooler after the throttle, `p_im` was up to 14 % low at throttled
   points. The reproduction splits LiU's `V_c` into the compressor outlet `c` and the cooler
   outlet `cac` at `T_cac`, which removes this cause; the cooler restriction's pressure drop
   (at most 235 Pa) is the price.
3. **Exhaust manifold heat loss.** LiU's Eq. 22 is plug-flow cooling with a constant `c_pe` of
   1332 J/(kg K), `T_em − T_amb = (T_e − T_amb) exp(−c_em,h/((W_cyl + W_f) c_pe))`
   [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.4]. The project's walled volume is well mixed,
   which gives `1/(1 + NTU)` in place of `exp(−NTU)`, and its gas has `c_p` = 1108 J/(kg K)
   at 700 K.
   Mapping the conductance to keep LiU's `NTU` with the project's `c_p` removes the property
   part; the form remains. It matters at high `NTU`, low exhaust flow: at grid row 35
   (972 rpm, throttle 0.12) `T_em` is 5.3 % and `ω_tc` 4.8 % above LiU's. A per-point
   equivalent conductance (the one that removes LiU's heat at LiU's state with the project's
   enthalpies) brings both below 0.2 %
   (`manifold_heat_loss_form_explains_low_flow_exhaust_temperature`).
4. **Energy-conserving volumes.** LiU's volumes are pressure-only states with algebraic
   temperatures [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3]: its exhaust manifold
   temperature jumps with the fuel step at 2 s from 737 K to 1049 K. The project's exhaust
   manifold stores the gas's internal energy, so `T_em` follows with the volume's residence
   time: 63 % of the rise in 40 ms, about 30 % below LiU at the step sample and within 1.5 %
   0.5 s later. The same lag after the speed step gives the 8.2 % `p_em` maximum in the first
   samples. The volumes' pressure dynamics are faster by about `γ` (adiabatic against LiU's
   `R T/V`), which is invisible at the 10 ms sampling: the turbo shaft sets the response, and
   its time constants agree within 7 %
   (`exhaust_manifold_energy_storage_lags_liu_quasi_static_temperature`,
   `trajectory_step_responses_agree_with_liu`).
5. **Turbomachine properties.** The project evaluates the compressor's and turbine's isentropic
   states with the `esim-thermo` mixtures; LiU uses constant `c_p` and `γ` per machine (air
   1008.8 J/(kg K) and 1.3977, exhaust 1332 J/(kg K) and 1.2734). With causes 1–3 replaced by
   per-point equivalents, the remaining differences at D, A, B, C reach 0.53 % in pressures and
   flows; forcing LiU's constant properties shrinks every quantity below 0.04 %
   (`constant_properties_isolate_turbomachine_property_difference`). The constant-property
   turbine nearly matches the variable-property one to first order, since
   `c_pe (γ_e − 1)/γ_e` = 286 J/(kg K) is the gas constant, so the property effect is second
   order in the pressure ratio.
6. **Gas constants.** LiU uses `R_a` = 287 and `R_e` = 286 J/(kg K); the project's mixtures give
   their own. This is the 0.04 % residual of cause 5 and the −1.2·10⁻⁴ offset in cylinder flow
   documented in the cylinder design.

## Verdict on the M2 exit check

The exit check asks for published steady-state points and step responses within the authors'
reported error: 1.89 % mean relative error in intake manifold pressure and 1.81 % in torque
[src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.7]. LiU publishes its measurements as plots
only, so the published model, run with its published parameters through `esim-liu`, is the
reference.

| | `p_im` mean | `p_im` max | `M_ice` mean | `M_ice` max |
|---|---|---|---|---|
| Authors' error (mean) | 1.89 % | | 1.81 % | |
| D, A, B, C | 0.25 % | 0.48 % | 0.04 % | 0.10 % |
| Operating range, 330 points | 0.31 % | 1.27 % | 0.09 % | 1.27 % |
| Step schedule, 1001 samples | 0.67 % | 1.67 % | 0.20 % | 1.28 % |

**The M2 exit check is met.** The mean differences are a sixth or less of the authors' errors,
and no single steady point or trajectory sample exceeds them. The regression tests hold the
means below the authors' errors and every quantity's mean and maximum near the measured values.

## Changes to components and kernel

- **`esim-flow`: Ohata flow law.** `FlowLaw::{Isentropic, Ohata}`, `ohata_flow_function` and
  its derivative, and `Orifice::with_flow_law`; the regularization near `Π = 1` applies to both
  laws. The engine takes it per restriction with `PlantSpec::restriction_flow_law`. Without it
  LiU's throttle and wastegate coefficients could not be used (cause 1).
- **`esim-plant`: LiU friction in the crank.** `LiuPolynomial` existed but `Friction` held
  only Chen–Flynn, so the crank could not use it. `Friction::liu` adds the form;
  `Friction::fmep_pa` takes the fuel per cylinder and cycle, which the kernel passes from the
  held inputs; `calibrate_a0` returns `FrictionError::NotChenFlynn` for the LiU form.
- **`esim-engine`: walls without the thermal network.** The build rejected a walled volume
  without `[thermal]`, although cylinders already use the held metal temperature without one.
  A wall without the network now uses the held wall temperature, a fixed-temperature sink,
  which is LiU's manifold heat loss to ambient.
- **`esim-engine`: brake torque signal.** `crank.tq_brake_n_m`, indicated minus friction and
  accessory torque, so the brake torque is observable without re-deriving friction.

## Open issues

- **Stiff restrictions in the tick loop (closed in M3).** With a 0.2 m² cooler restriction
  into the 1 L `cac` volume the first tick of the step schedule failed the simplified Newton
  iteration and ended in NaN. Cause: the step starts on the kink of the restriction's upstream
  switch (Δp = 0), so the Jacobian formed there misses the flow's slope by a fixed fraction, and
  halving the step keeps the same starting Jacobian. The SDIRK step now forms the Jacobian once
  more at the first-stage iterate before it fails a step (`StepStats::jacobian_refreshes`,
  test `sdirk_refreshes_a_jacobian_formed_on_a_kink`); the schedule with 0.2 m² now runs and
  matches the 0.05 m² run to 0.044 % mean, 0.073 % maximum in `p_im`
  (`stiff_cooler_restriction_runs_the_step_schedule` in `crates/esim-engine/tests/m2_liu.rs`).
- **Manifold heat-loss form.** A flow-through wall segment on the cylinder exhaust stream
  (`esim_plant::segment_stream`, the exponential form) would reproduce LiU's Eq. 22 exactly;
  the kernel does not yet place segments on cylinder edges.
- **Throttle and manifold temperatures.** LiU's throttle at 300 K and manifold at 304 K are
  reproduced with a heating "cooler" on the throttle; a physical model would get the 4 K from
  manifold wall heat.
- **Steady solver start.** Every project steady state here starts from LiU's state; convergence
  from the cold guess over the LiU range is not tested.
- **Grid coverage.** 427 of the 1074 LiU steady states violate a model constraint and are
  excluded; 312 rows have no LiU steady state within 5 s of integration.
