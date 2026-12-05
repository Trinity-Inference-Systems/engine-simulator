# Architecture

## Overview

```mermaid
flowchart LR
  SC[Scenario: duty cycle, ambient, faults, seed] --> LD[Load model]
  SC --> FI[Fault injector]
  LD -->|load torque| PL[Plant]
  ECU[Controller model] -->|actuator commands| PL
  PL -->|local physical states| SN[Sensor chain]
  FI --> PL
  FI --> SN
  FI --> DL
  SN -->|ADC counts, tooth edges| ECU
  ECU --> DL[Datalink]
  DL --> SUT[Software under test]
  DG[Degradation states] -->|parameter changes| PL
  PL -->|stress statistics| DG
  PL --> TR[(Truth log)]
  ECU --> ML[(Measured log)]
  DL --> CAP[(Bus capture)]
  TR --> SH[Scoring harness]
  SUT --> SH
  DG --> MO[Maintenance optimizer]
```

The plant holds the true physical state. Sensors see the plant only through the local state
at their mounting location. The controller sees only its own inputs: ADC counts, frequencies
and tooth edges. Software under test sees only the datalink. Every layer can be faulted
independently, and the truth log records what really happened.

## Time scales

| Process | Time scale | Handled by |
|---|---|---|
| Combustion, valve events, crank tooth passing | 0.01–1 ms | Crank-angle cylinder model |
| Manifold filling, turbocharger and crankshaft dynamics | 10 ms – 2 s | Mean-value plant |
| Controller tasks, datalink messages | 10 ms – 1 s | Controller scheduler |
| Coolant, oil and metal temperatures | 10 s – 15 min | Thermal model |
| Wear, fouling, filter loading, fluid ageing | 10 h – 20 000 h | Degradation model |

No single integrator covers seven orders of magnitude. Fast subsystems run at fixed steps
inside the controller's base tick; degradation runs on a separate slow clock and is coupled
through stress statistics (see Degradation).

## Plant, mean-value level

States, each a function of time:

- Mass, burned-gas mass and internal energy in each control volume (compressor outlet, intake
  manifold, exhaust manifold, turbine outlet, aftertreatment volumes); pressure, temperature
  and burned-gas fraction follow from them. Conservative states make mass and energy balances
  hold to rounding error over any integration.
- Turbocharger shaft speed; VGT vane, wastegate and EGR valve positions as first-order
  actuators
- Compressor mass flow, one state per compressor run in backward mode (pressure build-up from
  a duct-momentum state, needed for surge and reverse flow; see
  [turbomachinery](design/turbomachinery.md))
- Crankshaft speed
- Fuel rail pressure, for common-rail engines
- Thermal network nodes: metal, coolant and oil temperatures, thermostat wax temperature,
  exhaust manifold wall temperature, one temperature per aftertreatment substrate; the
  thermostat play state and any fan-clutch state as hybrid states updated after each step
  (see [thermal and friction](design/thermal-and-friction.md))
- Energy ledger: one integrated energy per heat flow crossing from the air path to the thermal
  network (cylinder wall heat, friction work, cooler and wall heat), integrated with the gas
  energies so the transfer is exact to rounding
- Aftertreatment states: catalyst temperatures, DPF soot and ash mass, SCR ammonia storage

Components and the relations they obey:

| Component | Relation |
|---|---|
| Control volume | Mass and energy balance with temperature- and composition-dependent gas properties |
| Restriction (valve, filter, pipe loss) | Compressible orifice flow, regularized near zero pressure difference |
| Compressor, turbine | Maps of corrected flow and efficiency against pressure ratio and corrected speed, with stated extrapolation; parametric by default, table maps as a second implementation ([turbomachinery](design/turbomachinery.md)) |
| Charge air cooler, EGR cooler | Effectiveness against flow, with fouling as a degradation state ([thermal and friction](design/thermal-and-friction.md)) |
| Cylinders | Volumetric efficiency, indicated efficiency and exhaust temperature as functions of speed, fuel and charge state |
| Friction | Mean-effective-pressure model in speed and peak pressure, corrected for oil viscosity ([thermal and friction](design/thermal-and-friction.md)) |
| Crankshaft | Rotational dynamics of indicated, friction, accessory and load torque |
| Thermal | Lumped capacities; heat release to coolant and oil split by calibrated fractions; thermostat and fan control ([thermal and friction](design/thermal-and-friction.md)) |

## Plant, crank-angle level

A single-zone cylinder model resolved in crank angle: compression and expansion, heat release
by Wiebe functions with ignition delay, wall heat transfer by a Woschni-type correlation, and
valve flows from lift profiles and discharge coefficients. It serves three purposes:

- crankshaft speed fluctuation, and from it crank and cam sensor tooth timing
- per-cylinder faults: misfire, injector flow drift, compression loss
- the cylinder maps of the mean-value level, so both levels share one calibration

Agreement between the two levels on cycle-averaged quantities is a verification check.

## Numerics

- **Clock.** One simulation clock. The controller base tick (typically 1 ms or 10 ms) is the
  macro step; plant subsystems integrate between ticks with fixed substeps; controller tasks
  run at their documented rates on the same clock. Wall-clock pacing exists only at the I/O
  boundary, so real-time and as-fast-as-possible runs produce identical results.
- **Integrators.** Explicit Runge–Kutta for non-stiff subsystems; an L-stable implicit method
  where small volumes make the air path stiff. Each choice is backed by a convergence study.
- **Coupling.** Controller outputs reach the plant one tick later, as in a real controller.
  This removes algebraic loops.
- **Determinism.** Random numbers come from a counter-based generator keyed by seed, stream
  and step, so results do not depend on thread count or scheduling. Parallel reductions run in
  fixed order. No fast-math compilation.
- **Invariants.** Mass and energy balances, physical ranges and non-finite values are checked
  during runs; a violation stops the run with the state that caused it.

## Sensor chain

Each sensor is a chain whose every stage can be faulted:

1. **Location.** The plant state at the sensor's mounting point. An intake manifold temperature
   sensor sees air after the charge air cooler, not the manifold's mean.
2. **Element dynamics.** A first-order lag or a documented response.
3. **Transfer function.** Physical value to resistance, voltage, frequency or tooth edges,
   from the documented curve.
4. **Wiring and connector.** Open circuit, short to ground, short to supply, contact
   resistance, intermittent contact.
5. **Controller input circuit.** Pull-up or divider network, supply voltage.
6. **ADC.** Reference, resolution, sampling instant.

Faults at the element stage include bias, gain error, drift, stuck value, slow response,
added noise and intermittent dropout.

## Controller

The model reproduces documented behaviour:

- **Input processing.** Counts to engineering units through the inverse transfer function.
- **Diagnostics.** Range checks with documented thresholds, rationality checks between
  related signals, and enable conditions such as coolant temperature or time since start.
- **Fault management.** Maturation and healing times, fault code states and counts, lamps.
- **Fault reactions.** Default-value substitution, derates, shutdowns.
- **Control.** Speed governor, torque and smoke limits, boost/VGT, EGR and rail pressure
  control.

Calibration values the documents do not give are set by stated methods and recorded as such.

## Datalink

| Protocol | Physical layer in the simulator | Coverage |
|---|---|---|
| SAE J1939 | Linux SocketCAN, virtual or real interface | Broadcast parameter groups at documented rates, parameter scaling, not-available and error encodings, address claim, DM1/DM2 with transport-protocol broadcast |
| SAE J1587 / J1708 | Serial pseudo-terminal | Message framing, parameter identifiers, diagnostic codes |
| OBD-II (ISO 15765-4) | SocketCAN | Request/response services 01, 03, 07, 09 |

## Outputs

| Output | Content |
|---|---|
| Truth log | All plant states in SI units at a fixed rate |
| Measured log | Controller inputs, processed values, control outputs, fault code states |
| Bus capture | Every frame with timestamp, in candump format |
| Event log | Injected faults, fault codes set and cleared, controller mode changes |

Each output carries the scenario hash, the seed, the build identifier and the parameter-set
hash.

## Degradation and maintenance

Degradation states change plant parameters: injector flow and spray quality, turbocharger
efficiency, cooler effectiveness, filter restriction, DPF ash, oil viscosity and base number,
coolant condition, blow-by from ring and liner wear, bearing clearance. Their rates are
functions of operating stress: load, speed, temperatures, soot, fuel quality.

Brute-force co-simulation over thousands of hours is infeasible at millisecond steps. The
plant runs representative duty-cycle segments at full fidelity and records stress
histograms; the degradation states integrate on a slow clock from those statistics; the plant
parameters update between segments. This multi-rate scheme is verified against brute force on
short horizons with accelerated rates.

The optimizer samples uncertain rate parameters, simulates fleets, and evaluates
fixed-interval and condition-based policies under a cost model of parts, labour, downtime and
failure consequences. Results are distributions and sensitivities, never single numbers.

## Parameters and provenance

An engine's parameter set is built from its facts by code that converts source units to SI.
Each parameter carries one provenance class:

| Class | Meaning |
|---|---|
| fact | A verified fact, unit-converted |
| derived | Computed from facts by a stated formula |
| calibrated | Fitted to facts by a recorded procedure, with the data used |
| literature | The value itself is printed in a cited source, for a similar engine, part or fluid, not for this engine |
| estimated | No printed value; a cited or derived range bounds it, and the sensitivity study tests both ends |
| assumed | No source was found; the entry lists where we looked |
| setting | Not a property of the engine or its parts: a numerical setting, a property of the simulated test rig, or a scenario or cost input |

The provenance travels with every run, so any output can be traced to the documents and
assumptions behind it.

## Code

The simulation kernel, ECUs, datalinks, wear models, and batch runners live in Rust under
`crates/`:

- **Plant & numerics:** `esim-thermo`, `esim-flow`, `esim-solve`, `esim-plant` (volumes,
  heat exchangers, turbo, crank/loads, thermal network, and plant-coupled DOC/DPF/SCR
  aftertreatment), `esim-cycle` (crank-angle cylinders), `esim-engine` (air-path graph,
  multi-rate tick loop, invariant monitor), `esim-liu` (reference model), `esim-rng`.
- **Sensors, controllers & datalinks:** `esim-sensor`, `esim-ecu` (Deere Level 16),
  `esim-ddec` (Series 60 DDEC IV), `esim-navistar` (DT 466 ECM + CAN 2), `esim-j1939`,
  `esim-j1587`, `esim-obd2` (ISO-TP + SAE J1979), `esim-bus` (SocketCAN).
- **Runners, degradation & bindings:** `esim-bench` (calibration, validation, test bench),
  `esim-log` (Parquet logs), `esim-run` (composed scenario runner), `esim-wear` and
  `esim-maint` (degradation and fleet maintenance optimisation), and `esim-py` (small PyO3
  extension built with maturin exposing `run_scenario`, `SimSession`, `steady_point`, and
  `validate_variant`).

Parameter builds, source verification, conformance checks, diagnostic fault clients, the
scoring harness, and the browser UI live in Python under `tools/`, driving the Rust layer
through both the standalone CLI binaries and `esim-py`. See
[ADR 0003](adr/0003-language-and-stack.md). Units are SI inside the kernel, with
unit-suffixed identifiers (`p_im_pa`, `t_cool_k`); conversion from source units happens only
in the parameter build.
