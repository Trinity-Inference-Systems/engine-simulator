# Charter

## Purpose

A simulation of three production diesel engines that reproduces what each engine's sensors,
controller and datalink report during normal operation, under wear, with engine faults and
with sensor faults, and that keeps the true physical state behind every reported value.

## Uses

1. **Maintenance intervals.** Simulate wear and fluid ageing under stated duty cycles,
   propagate parameter uncertainty to failure-time distributions, and compare fixed-interval
   and condition-based policies under a user-supplied cost model against the manufacturer's
   schedule.
2. **Fault discrimination.** Produce the multi-signal signature of each engine fault and of
   each sensor fault, including the controller's reaction, so that diagnostic methods can be
   developed and scored on whether they tell the two apart.
3. **Software testing.** Feed client software (decoders, loggers, monitoring and diagnostic
   tools) the datalink traffic a real engine produces, inject faults and protocol edge cases,
   and score the software's output against the true state, so that silent failures become
   measurable discrepancies.

## Scope

- Three diesel engines, chosen in M0 by documentation coverage: John Deere PowerTech E
  4045HF285 (Tier 3), Detroit Diesel Series 60 12.7 L with DDEC IV, and Navistar DT 466 EPA04
  ([ADR 0001](adr/0001-engine-selection.md))
- A mean-value engine model for all operation, and a crank-angle-resolved cylinder model
  where per-cylinder behaviour or crankshaft signals are needed
- Thermal model of coolant, oil and the main metal masses
- Sensors as transfer functions with dynamics, noise, quantization, wiring and failure modes
- Engine controller: input processing, diagnostics and fault code management, documented
  fault reactions, and closed-loop control of speed, fuel, air path and rail pressure
- Datalink output in each engine's protocol, and logs: J1939 on CAN for all three, J1587 on
  J1708 for the Series 60 and the DT 466 ([datalink](references/datalink.md)); OBD-II stays in
  scope although none of the three uses it
- Degradation of wear components, filters, fluids and aftertreatment loading as functions of
  operating stress
- Load models: dynamometer, vehicle, generator set
- Scenario files, fault injection, and a scoring harness
- A user interface, after the simulator is validated

## Non-goals

- Emissions accuracy for certification; NOx and soot outputs are trend-level
- Gas dynamics in pipes (1D wave action) and combustion CFD
- Reproducing a specific controller's proprietary calibration; the controller model follows
  documented behaviour, with undocumented values set by stated methods

## Success criteria

- Each engine reproduces published full-load and part-load data within the thresholds in
  [validation](validation.md), fixed before calibration, for the quantities and operating
  points its sources publish; validation lists them per engine. No part-load data was found
  for any of the three.
- Each injected fault produces its documented symptoms, fault codes and controller reaction.
- Every parameter of a run traces to a fact, a stated derivation from facts, a calibration
  against facts, or a cited assumption.
- A run is reproducible bit for bit from its scenario file and seed.
