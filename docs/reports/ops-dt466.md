# Operations report: engine 3, Navistar DT 466 EPA04

Corrected after the audit of the assumptions ([audit report](audit-navistar-dt466.md)):
the numbers of sections 1 and 2 are those of the calibration before the audit, in which
the fuel was solved from the published torque; DTC 365 is now detected by the EGR drive
module and reported to the ECM, as the manual states
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.419], where section 3
below describes a comparison made by the ECM; and the assumptions are N36 to N44, each
with its label and search record.

Scope: the open items of the [M7 report](m7-navistar-dt466.md) (steady-solve robustness,
reversed EGR at 12NPR peak torque, I/O).

## 1. EGR pressure-difference check (reversed EGR at 12NPR peak torque)

Cause: the air-path controller opened the EGR valve to its map position without looking
at the pressure difference across it. At 12NPR peak torque the model's boost exceeds the
back pressure, so the open valve (0.108) flowed EGR backwards (−6.4 %).

Fix: the ECM computes the desired EGR position from EBP and MAP among other inputs
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.418], and EGR flows from the
exhaust manifold into the intake [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.27].
The commanded position is now the map position times `clamp((EBP − MAP) / Δp_b, 0, 1)`
(`esim_ecu::egr_vgt::egr_dp_factor`). The band Δp_b is assumption N35: 2 kPa, range
1–4 kPa. The range stays below the smallest forward difference at a calibration point
(4.5 kPa), so the calibrated points and the EGR fractions of N32 do not change. The steady
solves apply the same check as a fixed point (`dt466::point::solve_with_dp_check`) in
validation, in the calibration's final pass and at the bench's start.

Result: 12NPR peak torque now has the valve closed, EGR 0, boost 115.9 kPa (+2.83 %, was
+4.46 %), EBP 113.9 kPa. Every other point of both variants is unchanged to the printed
digit. The largest held-out deviation for EPA04 falls from 4.5 % to 3.2 %.

## 2. Robustness of the steady solves (sensitivity)

The failures were cold starts. Each variation recalibrated from first estimates, and
those can land on the wrong branch of the fold. Variations now use parameter continuation
from the nominal calibration (`calibrate_from` with `WarmStart`, `validate_from`): steps
of a quarter of the way, halved on failure down to 1/64 of the way. `esim-dt466
sensitivity` runs the variations in parallel; `--only=i,j` selects variations.

- 245 hp: every row that had no result now has one: N32 rated 0.25, N30 0.6, N33 1.1 and
  1.4. Each passes 6/6 held-out points, with the largest held-out deviation at 4.0 %.
- EPA04, diagnosed with the residual history of each failing solve:
  - N32 peak 0 and N30 0.4 stopped in the final pass, at held-out points solved with
    the mapped EGR valve. At 12NPM rated the back pressure has an interior maximum over
    the vane position (about 261 kPa at 0.35 to 0.65), below the target (264 kPa):
    closing the vanes raises the EGR flow more than the turbine pressure. At 12NPR peak
    torque the back pressure has a minimum above its target. Newton wandered around the
    extremum without a root. The VGT loop's integral does not stop there: it moves the
    vanes until the error changes sign or the vanes reach a stop. `solve_vgt_loop`
    (`dt466::point`) now follows that path (torque held, steps of 0.05, Illinois at the
    crossing, saturation at a stop) when Newton fails. Final pass, validation, bench start
    and the EGR check use it. Converged solves take the old path, so the nominal tables are
    unchanged. Results: N32 peak 0: 14.5 %, 3/4 (12NPM rated settles on the stable
    crossing at vane 0.28 with 33 % EGR); N30 0.4: 3.2 %, 4/4.
  - N32 peak 0.1: the continuation now reaches 0.065 and stops in calibration: at the
    peak-torque points the valve sweep gives no forward EGR fraction above that with the
    vanes holding the published EBP. This is the physical fold described in M7.
  - N32 rated 0.25: stops at 0.181. With the vanes holding the EBP, the rated fraction
    against valve position has a fold: the upper branch starts at a fraction of 0.277
    (valve 0.71, sweep in steps of 0.01; below 0.70 no steady state). Past 0.181 the
    lower branch ends. Fractions between them lie only on the unstable middle branch. No
    stable full-load state exists there.
  - N33 1.1: stops at 1.119. During the calibration iteration the peak points reach boost
    above the EBP target with the valve closed, so the 0.03 fraction cannot be reached.
    This is not shown to be physical: an iterate fails, not a converged state. Open.

## 3. I/O (crate `esim-navistar`, `esim-run` module `dt466`)

- **Sensor chains** (11 channels). Thermistor tables and their ECM input circuits are
  fitted to the printed voltages. The pressure lines are least-squares fits through the
  printed points. The pedal comes from the printed idle and full voltages, and the crank
  wheel is the 60-2.
- **Diagnostics in the loop**: 42 codes with the printed thresholds and maturation times,
  EWPS (derate above 107 °C, 321/322, 313/314, 315), and the amber and red lamps.
- **Networks**:
  - J1939 with DM1 and DM2.
  - J1587 on MID 128 with PID 194/195/196, on the J1708 log or a pseudo-terminal.
  - CAN 2: the IDM and the EGR drive module, with DTC 368 and 543 and the modules' safe
    states, captured in `can2.log`.
- **Fault hooks**: actuator (VGT or EGR stuck), ICP (pump wear, IPR stuck), injector coil
  open, CAN 2 silent, plus the shared plant, sensor and J1939 hooks.
- **Assumptions**: N36–N43.
- **Scenario and test**: `data/scenarios/navistar-dt466/ops-faults-and-links.toml`, test
  `crates/esim-run/tests/dt466.rs`. DTC 368 sets at 1.99 s, one second after the module
  falls silent, and DTC 115 at 3.35 s, the printed 0.35 s after the sensor opens. No
  invariant is violated.

## 4. Harness and interface

- Catalogue `navistar-dt466-epa04.faults.toml`: 4 points (rated, peak, part, low idle),
  27 faults, each with its basis (plant, VGT and EGR actuators, ICP pump and IPR, injector
  coil, CAN 2, sensors, a forced code, J1939), and 1 combination. New assumption F8 (faults
  and harness design). The charge air leak edge is in `navistar-dt466-epa04.fault-edges.toml`.
  Matrix profile: 11 analog channels plus VGT command and reported EGR position.
  `esim-harness matrix --variant navistar-dt466-epa04`.
- Matrix (seed 21): 112 runs plus 4 twins in about 2.6 min with 12 parallel runs. No run
  stopped. Every fault is detected; no pair is non-isolable. Earliest detection: air path,
  ICP, CAN 2, injector and sensor faults 0.00 to 0.13 s; thermostat 1.1 to 1.4 s; coolant
  pump 4.2 s; stuck oil-temperature sensor 13.2 s. Codes: 341, 115, 368, 365, 211, 333/334,
  423, 321/322/325.
- Defects fixed: with the pedal released the DT 466 ECM had no idle governor, and the
  engine stalled. The ECM now holds low idle (700 rpm, p.592, p.601) and is unchanged above it.
  Test `released_pedal_holds_low_idle`. The plant hook `injector` `flow_factor` has no effect
  on engine 3: the IDM path sets the delivered fuel. It is left out of the catalogue.
- Interface: engine 3 scenarios and steady points run with their own charts (MAP, EBP,
  temperatures, oil and ICP pressure, VGT, EGR). Its J1587 requests (`j1587_rx`) and CAN 2
  module events (`can2_lost`, `can2_restored`, `can2_safe_state`) are emitted and rendered.
  The run form offers each engine's catalogue.

## Remaining

- N33 = 1.1 (EPA04): not explained.
- The `injector` `flow_factor` plant hook on engine 3.
- A UI test of an engine 3 run.
- Crank-angle level and cold starts for engine 3.
- Flash codes.
- A live second `vcan` for CAN 2.
