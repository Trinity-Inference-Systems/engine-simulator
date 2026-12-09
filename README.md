# Engine simulator

Engine simulator models three production diesel engines and everything they report: sensor
signals, ECU diagnostics and fault codes, and the traffic on the vehicle bus (J1939,
J1587/J1708 and OBD-II). Behind every reported value it keeps the engine's true physical state.
Software under test sees only the bus, and a scoring harness compares what that software
reports with what actually happened. A decoder that mis-scales a value or drops a fault code
shows up as a measured error instead of going unnoticed.

Every engine number comes from a public document (OEM manuals, performance curves, EPA and
CARB certification filings) and is stored with its page and a verbatim quote.

![Engine simulator workbench](docs/assets/ui-overview.png)

## What it is for

- Testing diagnostic and fleet software. Feed a decoder, logger or monitoring tool the bus
  traffic a real engine produces, inject faults and protocol edge cases, and score its output
  against the truth.
- Telling engine faults from sensor faults. Each fault produces its full signature across
  every signal, including how the ECU reacts, so a diagnostic method can be scored on whether
  it tells a failing part from a failing sensor.
- Setting maintenance intervals. Wear and fluid ageing are simulated over thousands of hours
  of a duty cycle, and fixed-interval and condition-based maintenance are compared with the
  manufacturer's schedule under a cost model.

## How it works

```mermaid
flowchart LR
  S[Scenario and seed] --> P[Engine physics: true state]
  P --> SE[Sensors and wiring]
  SE --> E[ECU model]
  E --> B[Bus: J1939, J1587, OBD-II]
  B --> C[Software under test]
  P --> T[(Truth log)]
  T --> H[Scoring harness]
  C --> H
  F[Fault injector] -.-> P & SE & E & B
```

Each layer sees only what its real counterpart would. A sensor reads the physical state at its
mounting point, the ECU reads ADC counts and crank tooth edges, and client software reads only
the bus. Faults can be injected at any layer: a fouled cooler in the physics, a broken wire in
a sensor circuit, a suppressed diagnostic in the ECU, a dropped message on the bus.

Every run writes a truth log of the physical state, a log of what the ECU measured and
decided, a candump-format bus capture, and an event log of injected faults and fault codes.
The same scenario file and seed reproduce a run bit for bit.

The physics runs at two levels. A mean-value model, which averages over each engine cycle,
handles normal operation. A crank-angle model resolves each cylinder's combustion for
per-cylinder faults such as misfire and for the crank and cam sensor signals. Wear runs on a
separate slow clock, driven by stress statistics recorded by the fast model.

## Try it

Run 120 s of the Deere 4045 with the coolant temperature sensor wire broken at `t = 40 s`, then
look at the fault-code frames the ECU broadcasts:

```bash
cargo build --release -p esim-run --bin esim-run
./target/release/esim-run --scenario data/scenarios/deere-4045/m4-roundtrip.toml --out /tmp/esim-demo
grep -m 3 '1CFECA00#' /tmp/esim-demo/bus.log
```

```text
(0000000041.434560) esim0 1CFECA00#C7FF6E000301FFFF
(0000000042.434560) esim0 1CFECA00#C7FF6E000301FFFF
(0000000043.434560) esim0 1CFECA00#C7FF6E000301FFFF
```

Each line is a J1939 DM1 (active fault codes) frame, sent once a second: coolant temperature
(SPN 110) reading out of range high (FMI 3), amber warning lamp on, first occurrence. The frame
layout and timing match a CAN capture from a Deere 5055E tractor, with three documented
differences in OEM-specific bytes.

To put the traffic on a real or virtual CAN interface, add `--iface vcan0` and watch it with
`candump vcan0` ([live bus](docs/live-bus.md)). To open the browser workbench:

```bash
uv sync
uv run esim-ui    # builds the release binaries if needed, serves http://127.0.0.1:8765
```

## Engines

| Engine | Fuel system and air path | Datalinks |
|---|---|---|
| John Deere 4045HF285, 4.5 L, Tier 3, 86 kW | Common rail, fixed turbo, charge air cooler | J1939, OBD-II |
| John Deere 4045HFC92, 4.5 L, Interim Tier 4, 63-102 kW | Common rail, wastegate turbo, EGR, oxidation catalyst and particulate filter | J1939, OBD-II |
| Detroit Diesel Series 60, 12.7 L, DDEC IV | Electronic unit injectors, wastegate turbo, charge air cooler | J1939, J1587, OBD-II |
| Navistar DT 466 EPA04, 7.6 L, 210-300 hp | Hydraulically actuated injectors, variable-geometry turbo, EGR | J1939, J1587, Navistar CAN 2, OBD-II |

They were picked from thirteen candidates for how much of their documentation is public
([selection](docs/engines/selection.md)).

## Results

Each engine is calibrated on some of its published operating points and then compared with
points it never saw. The pass thresholds were set before calibration: torque within ±3 %, fuel
consumption ±4 %, airflow and boost ±5 %, exhaust temperature ±40 K, heat to coolant ±10 %.

| Engine | Compared with published data it was not fitted to |
|---|---|
| Deere 4045 Tier 3 | 6/6 clean held-out checks: torque at four speeds, heat to coolant, exhaust temperature |
| Deere 4045 Interim Tier 4 | 11/11 curves (torque, boost, airflow, exhaust temperature, heat to coolant), 55/55 checks across 10 distinct operating points |
| Detroit Diesel Series 60 | 25/25 held-out standard-power rows, torque between -1.2 % and +1.5 % |
| Navistar DT 466 | 10/10 held-out boost checks; 5/10 held-out torque checks within ±3 % |

Torque at full load is easy to hit with a curve fit through the published table, so every
result is also compared with one. On the Deere Tier 3 a straight line does as well as the
simulator on torque; what the fit cannot give is heat to coolant and exhaust temperature, and
both pass. On the Tier 4 curves the simulator's worst torque error is 2.1 % against 13.3 % for
the fit. On the DT 466 the fit wins: the per-speed linear
baseline passes 9/10 held-out torque checks. The full tables are in
[validation](docs/validation.md).

Fault isolation. The Deere 4045 has a catalogue of 40 faults: 12 in the engine (filter
restriction, cooler fouling, turbo efficiency loss, injector wear, a stuck thermostat and
others), 16 in sensors and wiring, 2 in the ECU's diagnostics, 7 on the bus, and 3
per-cylinder faults (misfire, low injector flow, compression loss). A campaign of 180 runs at
four operating points produces a matrix of which faults can be told apart by which signals.
The sample bus clients ship with deliberately planted bugs; the harness flags every one, and
the bug-free client passes every scenario
([report](docs/reports/m5-faults-and-harness.md)).

Maintenance. Given the manufacturer's assumptions, the wear model reproduces Deere's 500 h
oil-change interval for fuel up to 2000 mg/kg sulfur, from data held out of the fit. The fleet
optimiser samples uncertain wear rates over simulated fleets and reports intervals as
distributions rather than single numbers
([report](docs/reports/m8-degradation-and-maintenance.md)).

Speed, on release builds:

| Workload | Wall time | Target |
|---|---|---|
| Mean-value run, 120 s simulated | 9.0 s (13.3× real time) | 5× real time |
| Crank-angle run, 30 s simulated | 18.4 s (1.63× real time) | 1.25× real time |
| Fault campaign, 180 runs, 16 in parallel | 162.7 s | 180 s |
| Fleet maintenance optimisation | 38.5 s | 60 s |

## Where the numbers come from

The engine data is 2,179 facts quoted from 119 cited manuals, data sheets and filings, out of
504 catalogued source records. Each fact keeps the source's units, its page and a verbatim
quote, and `srcdb` checks the quote against the document. A value the documents do not give
carries a label saying where it came from instead: derived from facts by a formula, calibrated
against facts, taken from published data on a similar engine, estimated within a bounded range,
assumed, or a numerical setting. The label travels with every run, and the workbench traces
any parameter back to the rendered source page. The 2,963 citations in the docs are checked
too.

## Limits

Public documents leave gaps, and these are the ones that show in the results:

- The Deere and Navistar turbocharger maps (Garrett RE528771, BorgWarner S300V) are not
  published, so the simulator scales published maps of similar turbochargers.
- No part-load data is published for the three exact engines. Part load is checked against
  sibling engines instead; the worst miss is 12.9 % on Series 60 fuel consumption at
  1179 rpm and 25 % load.
- There are no transient dyno traces or emissions measurements for these engines. NOx and soot
  outputs show trends only.
- Manufacturers do not publish failure-time data, so wear rates are calibrated to service
  intervals and oil-analysis limits, and maintenance costs are assumptions. On high-sulfur fuel
  the model gives 400 h where Deere prints 500 h, and 300 h where it prints 250 h.
- On the DT 466 the model's efficiency rises too steeply with fuel on the high-torque ratings,
  so it over-predicts their torque by about 4 %. Its boost results rest on two values Navistar
  does not publish: the full-load EGR rate and the exhaust back-pressure, which is fitted across
  the calibration ratings.
- The Series 60 passes on its standard-power ratings, but 11/20 reported non-standard torque
  rows miss ±3 %, the low-power ratings by up to +12.5 %.
- The Deere Tier 4 EGR rate at rated speed is estimated at 20 % (`I6 = 0.20`), and five of its
  eleven curves were used in choosing that value.

Every assumption, what was searched to replace it, and how sensitive the results are to it is
in the [assumption audit](docs/reports/assumption-audit.md).

## How it was built

The project went from an empty repository to this state in four days, using public documents
only: no paywalled manuals, proprietary maps or dyno time. AI coding agents wrote most of the
Rust, Python and UI code. The repository's gates hold all of it to the same bar: no unsafe
Rust, no `.unwrap()` or `panic!` in production code, Clippy with warnings as errors, strict
Python type checking, and the source checks above.

The checks also compare the simulator with outside references:

- Gas properties match Cantera to 1e-12.
- The air path reproduces LiU Diesel 2, a published open model of a Scania 13 L engine, within
  0.31 % on intake pressure and 0.09 % on torque over 330 steady points
  ([report](docs/reports/m2-liu-diesel2.md)).
- The integrators reach their theoretical convergence order, and a mass and energy ledger
  integrated alongside the state catches leaks and drift during every run.
- Every engine variant, at both physics levels, replays to a byte-identical output, and so do
  seeded runs with multiple faults and fuzzed bus traffic.
- Independent decoders round-trip every protocol: J1939 including multi-frame transport and the
  DM1, DM2, DM3 and DM11 fault messages, J1587/J1708, Navistar CAN 2, and OBD-II with 11-bit and
  29-bit identifiers.
- The ECU's fault-code logic is specified in TLA+ and model-checked; the model's state graph is
  then replayed against the compiled Rust ECU (52 of 70 states), and a deliberately broken
  specification must fail. Z3 checks the specification separately.
- Property tests (`proptest`, Hypothesis), `cargo deny` for advisories and licenses, and a test
  that recomputes the validation and source counts in this README from the live code.

## Running checks

Prerequisites: Rust 1.99 or newer (2024 edition, `rustfmt`, `clippy`), `uv` with Python 3.12 or
newer, and a Java runtime for the TLA+ checker (`./scripts/fetch-tlc` downloads
`tla2tools.jar` v1.7.4). Optional: Node.js for the UI script check, Playwright Chromium for the
browser tests, and the Linux `vcan` module for live CAN.

```bash
./scripts/check --quick              # formatting, lints, unit, property, replay and fuzz tests, TLA+/Z3, doc sync
uv run playwright install chromium   # once, for the browser tests
./scripts/check                      # everything, including integration and browser tests
```

Source PDFs are not committed (`sources/blobs/`, `sources/text/` and `sources/scratch/` are
ignored), so quote verification runs only where the documents are present locally. On a fresh
clone `./scripts/check` validates the source records and citations and skips the quote check.

## Layout

| Path | Content |
|---|---|
| `sources/` | Source records ([format](sources/README.md)) |
| `data/engines/` | [Engine registry](data/engines/registry.toml), quoted facts and parameter sets |
| `docs/` | [Architecture](docs/architecture.md), [validation](docs/validation.md), designs, milestone reports and audits |
| `crates/` | Rust: physics, sensors, ECUs, J1939/J1587/OBD-II, wear, scenario runner (`esim-run`) and Python bindings (`esim-py`) |
| `tools/srcdb/` | Source database, quote verifier and citation checker (`uv run srcdb --help`) |
| `tools/params/` | Parameter builder with provenance labels (`uv run esim-params --help`) |
| `tools/reference/` | Reference data generators for Cantera and LiU Diesel 2 (`uv run esim-ref --help`) |
| `tools/conformance/` | Independent J1939 and J1587 decoders |
| `tools/busclient/` | J1939 and J1587 diagnostic test clients |
| `tools/harness/` | Fault campaigns, isolability matrix and client scoring (`uv run esim-harness --help`) |
| `tools/ui/` | Browser workbench (`uv run esim-ui`, [design](docs/design/ui.md)) |
| `verification/` | Architecture rules, property tests, TLA+ and Z3 checks, doc sync, mutation audit |

## License

MIT. See [LICENSE](LICENSE).
