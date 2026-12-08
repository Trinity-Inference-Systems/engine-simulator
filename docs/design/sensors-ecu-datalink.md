# Sensors, controller I/O and datalink

Design of milestone M4 ([roadmap](../roadmap.md)): the sensor chains between the plant and the
controller, the controller's input processing and diagnostics, the J1939 datalink of Engine 1, the
truth, measured, datalink and event logs, and a live bus that real client software connects to.
Exit check: an independent decoder round trip, message timing, and a sample client running
against the live bus. The work serves two uses of the [charter](../charter.md): telling a failing
sensor from a failing engine (the logs of Section 6 are the basis of M5's isolability matrix), and
testing client software, including software that fails silently (Sections 10 and 11).

It builds on the plant assembly ([plant assembly](plant-assembly.md): tick sequence, signals at tick
boundaries, logs, determinism, Python boundary), the architecture's sensor chain, controller and
datalink ([architecture](../architecture.md)), the datalink reference
([datalink](../references/datalink.md)), the Engine 1 document ([deere-4045](../engines/deere-4045.md))
and the M3 report ([M3](../reports/m3-deere-4045hf285.md)). Code follows from this document without
further research.

Notation: `Δt` = 1 ms controller base tick (Deere `[integration] tick_s`), `k` tick index,
`t_k = k Δt`. Bits of a byte are numbered 1 (least significant) to 8, as the J1939 sources print
them. Byte positions in a parameter group start at 1. Hex bytes are written in transmission order.
`Q*` are sensor and controller assumptions, `J*` datalink assumptions (Section 14); every number
the code uses is a fact, a derivation, or one of these.

## 1. Decisions

| Item | Decision |
|---|---|
| Separation | The controller crate never sees plant types. Its only inputs are ADC counts, tooth-edge timestamps and received CAN frames (`EcuInputs`); its only outputs are actuator commands and transmitted frames. The truth log records the plant and every intermediate value of every sensor chain; the measured log records what the controller had. |
| Sensor chain | Six stages per channel, each with fault hooks: location, element dynamics, transfer function, wiring and supply (one linear node per input pin), ADC, controller input processing. Chains run at tick boundaries on `signals(t_k)` and `y_s(t_k)` ([plant assembly](plant-assembly.md), Section 7). |
| Transfer functions | Engine 1 publishes none [src:deere-ctm502-level16-hpcr-2015 p.162]: thermistors use the Interim Tier 4 sibling tables as labelled assumptions (Q1), pressure sensors linear 10–90 % ratiometric (Q5). The controller inverts the same curves, so a curve error moves only voltage-level quantities (Section 4.4). |
| ADC | 12-bit, 5.000 V internal reference, sampled every tick (Q10). |
| Randomness | Philox4x32-10 counter-based generator keyed by `(seed, stream, tick)` [src:salmon-2011-sc11-random123-counter-based-prng p.7] [src:deshaw-random123-software], stream = SHA-256 of the consumer id; checked against the published known-answer vectors. |
| Diagnostics | DTC thresholds, default values, alarm levels, derates and the shutdown sequence from CTM502 facts; voltage limits, debounce and unpublished thresholds as Q assumptions. Fault manager with pending, active and previously active states and occurrence counts. |
| Datalink, Engine 1 | J1939 at 250 kbit/s, source address 0, twelve periodic parameter groups at the periods of a published industrial engine implementation (Scania) cross-checked against DDEC IV, DM1 every second with BAM when longer than 8 bytes, engine hours and DM2/DM3/DM11 on request, address claim with a NAME, RTS/CTS for destination-specific multi-packet answers (J1–J19). |
| Timing | One simulation clock. Messages are released at tick boundaries on a fixed schedule; a bus model with exact bit stuffing at 250 kbit/s gives every frame its start and end time; jitter is off by default and seeded when on (J14). |
| Live bus | Linux SocketCAN, `vcan` for real-time runs [src:kernel-docs-networking-can]; pacing only at the I/O boundary; received frames delivered at tick boundaries and journaled, so a real-time run is reproduced bit for bit by an as-fast-as-possible run with the journal. |
| Captures | candump log format with simulation-clock timestamps, written by the simulator in every mode [src:linux-can-can-utils-software]; identical files from real-time and as-fast-as-possible runs. |
| Independent decoder | pretty_j1939 (Apache-2.0) [src:pretty-j1939-software] over the capture, with a decoder database transcribed separately from the encoder tables; the Linux kernel J1939 stack [src:kernel-docs-networking-j1939] as the independent transport and address-claim implementation on `vcan`. |
| Sample client | Written for the project in Python with the standard library only (raw `AF_CAN` sockets [src:python-docs-socket-module]); seven seeded bugs selectable by flag for M5. |
| Logs | Parquet as in the plant assembly: truth, measured, events, plus a datalink log (one row per parameter group sent, one per parameter); the bus capture in candump format. |
| Code | Rust crates `esim-rng`, `esim-sensor`, `esim-ecu`, `esim-j1939`, `esim-bus`, `esim-log`, `esim-run`; the M3 minimal controller moves from `esim-bench` into `esim-ecu`. Python packages `esim_conformance` (decoder and timing tests) and `esim_busclient` (sample client). |

## 2. What the sources give, and what is assumed

### 2.1 Engine 1 inventory

| Item | Published for the 4045HF285 / Level 16 | Use here |
|---|---|---|
| Monitored inputs | ECU temperature, coolant, fuel and manifold air temperature, barometric pressure, rail pressure, throttle, fuel transfer pump pressure (optional), MAP (optional), oil pressure, crank and pump position, water in fuel, power supplies #1–#3, external derate and shutdown [src:deere-ctm502-level16-hpcr-2015 p.162] | Channel table, Section 4.1; MAP fitted (engine document's assumption), transfer pump pressure not fitted |
| Sensor types | Thermistors (NTC) [src:deere-ctm502-level16-hpcr-2015 p.162]; 3-wire pressure sensors with reference voltage, ground and signal [src:deere-ctm502-level16-hpcr-2015 p.165]; inductive crank (45 teeth, 3-tooth section without notches) and pump position (12 + 1 notches) [src:deere-ctm502-level16-hpcr-2015 p.168]; potentiometer throttle [src:deere-ctm502-level16-hpcr-2015 p.170]; conductivity WIF [src:deere-ctm502-level16-hpcr-2015 p.180]; BAP and ECU temperature inside the ECU [src:deere-ctm502-level16-hpcr-2015 p.163] [src:deere-ctm502-level16-hpcr-2015 p.165] | Stage structure |
| Transfer functions | None (no resistance table, no voltage–pressure curve) [src:deere-ctm502-level16-hpcr-2015 p.162] | Q1, Q5 |
| Sensor supplies | 5 V; supply #1 rail pressure, #2 oil pressure, MAP, fuel pressure, #3 primary analog throttle [src:deere-ctm502-level16-hpcr-2015 p.180]; out of range above 5.26 V and below 4.59 V [src:deere-ctm502-level16-hpcr-2015 p.807] [src:deere-ctm502-level16-hpcr-2015 p.810] | Section 4.5, DTCs 3509–3511 |
| Throttle | Default range 20–80 % of the input range, out of range below 5 % and above 95 % [src:deere-ctm502-level16-hpcr-2015 p.174]; an out-of-range throttle counts as 0 % [src:deere-ctm502-level16-hpcr-2015 p.173] | Q30 |
| DTC list | SPN.FMI per J1939, about 35 pairs for this engine [src:deere-ctm502-level16-hpcr-2015 p.305] | Section 5.3 |
| Thresholds and defaults | Coolant 110/111/113 °C, MAT 88/89.5/91 °C, fuel 95/100 °C, ECU 125/135 °C, oil pressure against speed (two tables), rail mismatch 5 MPa; defaults 90 °C coolant, 60 °C MAT, 40 °C fuel, 101 kPa BAP, 200 MPa rail (facts `ecu.dtc.*`, `ecu.derate.*`) | Section 5.3 |
| Enable conditions | "engine has to be running for 3 minutes" for coolant, MAT and fuel level codes [src:deere-ctm502-level16-hpcr-2015 p.469] [src:deere-ctm502-level16-hpcr-2015 p.455]; oil pressure codes need the engine running [src:deere-ctm502-level16-hpcr-2015 p.417]; 100.31 only with the engine stopped [src:deere-ctm502-level16-hpcr-2015 p.421] | Section 5.2 |
| Alarm levels and lamps | Each procedure prints "Alarm Level: Warning" or "STOP"; the fault lamp lights for Warning, the stop-engine lamp for Shutdown [src:deere-ctm502-level16-hpcr-2015 p.177] | Q22 |
| Reactions | Derate percentages [src:deere-ctm502-level16-hpcr-2015 p.856]; derate limits fuel [src:deere-ctm502-level16-hpcr-2015 p.794]; coolant level derates 50 %/min [src:deere-ctm502-level16-hpcr-2015 p.477]; shutdown immediately or after 30 s [src:deere-ctm502-level16-hpcr-2015 p.177]; 1109.31 30 s before shutdown, 1110.31 at shutdown, 1569.31 while derated [src:deere-ctm502-level16-hpcr-2015 p.408] [src:deere-ctm502-level16-hpcr-2015 p.757] [src:deere-ctm502-level16-hpcr-2015 p.758]; ECU over-temperature limits speed to 1200 rpm [src:deere-ctm502-level16-hpcr-2015 p.759] | Section 5.6 |
| FMI broadcast rule | FMIs 2–6, 8, 11, 12 substitute the error indicator; 0, 1, 10, 15–18 continue the broadcast [src:deere-ctm502-level16-hpcr-2015 p.302] [src:deere-ctm502-level16-hpcr-2015 p.303] | Section 5.8 |
| Debounce, healing, voltage limits of the sensor inputs | Not published ("the sensor's high voltage specification") | Q4, Q6, Q19 |
| J1939 message set, rates, source address, NAME | Not published ([datalink](../references/datalink.md), Section 7); DG14 gauge "Set engine source address" without value [src:deere-omrg37407-powertech-e-operators-manual-2018 p.49] | J1–J19 |
| Response times, noise, ADC | Not published | Q8, Q10, Q12 |

### 2.2 Facts to record before implementation

The values below are cited in this design but not yet in `data/engines/deere-4045/facts/`. The
implementation records them first (`srcdb verify` must pass), so that the parameter build reads them
as facts. Variant `deere-4045-hf285-t3`, source `deere-ctm502-level16-hpcr-2015`, confidence A,
verification `quote`.

| Key | Value | Unit | Page | Quote |
|---|---|---|---|---|
| `ecu.dtc.sensor_supply.high_voltage` | 5.26 | V | 807 | "The ECU detects a supply voltage greater than 5.26 volts on the Sensor Supply #1 circuit." (same value for #2 p.814, #3 p.822, recorded with `condition`) |
| `ecu.dtc.sensor_supply.low_voltage` | 4.59 | V | 810 | "The ECU detects a supply voltage lower than 4.59 volts on the Sensor Supply #1 circuit." (#2 p.818, #3 p.826) |
| `sensor.accelerator_pedal.signal_range.min` | 20 | percent | 174 | "The Self-Calibration feature can adjust the 0% throttle setpoint from 20% to 5% of the Analog Throttle Input Range." |
| `sensor.accelerator_pedal.signal_range.max` | 80 | percent | 174 | "the 100% throttle setpoint can be adjusted between 80% and 95% of the Analog Throttle Input Range." |
| `ecu.dtc.throttle.oor_response` | "essentially setting its input to 0%" | text | 173 | "The ECU will then ignore the input from the OOR throttle until it becomes valid, essentially setting its input to 0%." |
| `ecu.dtc.enable.running_time` | 3 | min | 469 | "The engine has to be running for 3 minutes before the code is set." (`condition` per code: 110.15, 110.16, 110.00, 105.00, 174.00, 174.16) |
| `ecu.dtc.alarm_level` | table code, level | text | 344–826 | one row per code, quote "Alarm Level: Warning" or "Alarm Level: STOP" from the code's procedure page (pages in Section 5.3) |
| `ecu.lamp.function` | "standard fault lamp ... Warning; stop-engine lamp ... Shutdown" | text | 177 | "The standard fault lamp will illuminate when a “Warning” fault is detected by the ECU, and the standard stop-engine lamp will illuminate when a “Shutdown” fault is detected." |
| `ecu.derate.mechanism` | "limiting the maximum amount of fuel" | text | 794 | "derating the engine by limiting the maximum amount of fuel available to the engine." |
| `ecu.run_mode.entry` | "reaches low idle" | text | 177 | "Once the engine switches to “Run” mode (reaches low idle)" |
| `ecu.dtc.injector_supply.low.debounce` | 1 | s | 556 | "less than a programmable value for more than 1 second with engine speed greater than a programmable value." |

Sensor supply assignment conflicts inside CTM502: page 807 lists the MAP sensor on supply #1 while
pages 180, 810 and 814 put the rail pressure sensor on #1 and MAP on #2. The majority reading is used
(Q34), and the conflict goes into the fact notes.

### 2.3 Sibling data

ADR 0001 lets sibling data inform a model only when labelled as such, and the pitfalls guard says a
sibling table used for the Tier 3 engine is an `assumed` parameter with a sensitivity study and never a
validation target ([pitfalls](../pitfalls.md), "Borrowing sibling data"). Here that applies to the
Interim Tier 4 thermistor tables [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1982]
[src:deere-ctm114619-4045-it4-below-130kw-2015 p.1983] (Q1). Generic component datasheets (Bosch
NTC and pressure sensor) are not siblings; they give the class of a parameter (response time, output
span, tolerance) and are cited as the basis of an assumption, never as Engine 1 values. Other
engines' J1939 implementations (DDEC IV, Scania industrial) are not engine siblings either: they show
how the open standard is implemented and give the bases of J4–J6.

### 2.4 Engines 2 and 3

The chain, controller and logs are engine-independent; the Series 60 and DT 466 bring their own channel
tables and diagnostics in M7. Section 8 fixes the J1587/J1708 structure now.

## 3. Architecture of the I/O path

```mermaid
flowchart LR
  PL[Plant: signals, y_s] --> LOC[Location]
  AUX[Auxiliary models: oil and rail pressure] --> LOC
  SC[Scenario: fuel and ECU temperature, battery, throttle lever] --> LOC
  LOC --> EL[Element dynamics]
  EL --> TF[Transfer function]
  TF --> WI[Wiring, connector, supply]
  WI --> ADC[ADC]
  CR[Crank, pump wheels] --> TE[Tooth edges]
  ADC --> IP[Input processing]
  TE --> IP
  IP --> DG[Diagnostics]
  DG --> FM[Fault manager]
  FM --> RX[Reactions]
  IP --> CT[Control]
  RX --> CT
  CT -->|u_k| PL
  FM --> J[J1939 node]
  IP --> J
  J --> BUS[Bus model]
  BUS --> CAP[(bus.log)]
  BUS --> IO[Live I/O: vcan]
  IO -->|requests| J
```

### 3.1 Boundaries

- `esim-sensor` reads plant values by index (resolved at build from names) and writes an `EcuInputs`
  struct: counts per analog channel, edge timestamps per speed channel, and nothing else.
- `esim-ecu` depends on `esim-sensor` only for the `EcuInputs` type. It cannot name a plant state; a
  test checks the crate's dependency list (`cargo metadata`), not source text.
- `esim-j1939` encodes what the ECU publishes (`EcuPublished`: values with status, DTC lists, lamps)
  and decodes received frames into service requests; it knows nothing of sensors.
- Truth lives in `esim-engine` and the sensor crate's chain states; both go to the truth log.

### 3.2 Tick sequence

The plant-assembly tick ([plant assembly](plant-assembly.md), Section 6.1) gains sensor, ECU and bus
steps. At `t_k`:

1. Tick-boundary evaluation of the plant (unchanged): `signals(t_k)`.
2. **Sensors.** Auxiliary models step over `[t_{k−1}, t_k)` with the inputs held at `t_{k−1}`; every
   chain samples its location at `t_k`, advances element dynamics over `Δt`, evaluates transfer,
   wiring and ADC; the tooth-edge generator emits the edges of `[t_{k−1}, t_k)` (Section 4.7).
3. Invariants; truth log row if `k` is a truth sampling tick.
4. **Bus receive.** Frames whose delivery tick is `k` (live: arrived at wall time ≤ start of tick `k`;
   replay or script: journal tick `k`) go to the J1939 node in arrival order.
5. **Controller tasks** due at `k` (Section 3.3): input processing and control produce `u_k`;
   diagnostics, fault manager and reactions every 10th tick.
6. **J1939 node.** Service requests, address-claim events, transport sessions, and periodic releases due
   at `k`; frames go to the bus model's queue with release time `t_k`.
7. **Bus model.** Arbitration and frame times (Section 7.8); finished frames go to `bus.log`, to the
   datalink log and, in real-time mode, to the paced output queue.
8. Measured log row if `k` is a measured sampling tick; event rows as they occur.
9. Plant steps 5–9 of the plant assembly (hold inputs with `u_{k−1}`, air path, thermal, commit).

Nothing in steps 2–8 feeds back into the plant within the tick; `u_k` acts from `t_{k+1}` as before.

### 3.3 Controller tasks (Q18)

| Task | Period | Content |
|---|---|---|
| Fast | 1 tick (1 ms) | Input processing of all channels, engine speed, control (governor, full-load and smoke limits, derate limit), `u_k` |
| Diagnostic | 10 ticks | Range, level and rationality checks; maturation and healing; fault manager; reactions (substitution flags, derate targets, shutdown timers); lamps |
| Slow | 100 ticks | Engine hours and revolutions; ECU temperature checks |
| J1939 | 1 tick | Receive processing, periodic releases, transport sessions, responses |

Control at 1 ms keeps the M3 governor dynamics. Diagnostic results act on control from the next fast
task.

## 4. Sensor chain

### 4.1 Channels of Engine 1

| Channel | Quantity | Location (truth source) | Element | Transfer | Supply / circuit | ECU pin | SPN |
|---|---|---|---|---|---|---|---|
| `ect` | coolant temperature | `thermal.t_coolant_k` (y_s) | thermistor, τ Q8 | IT4 ECT table (Q1) | pull-up 2 kΩ to ADC reference (Q3) | J1-C4 | 110 |
| `fuel_t` | fuel temperature | scenario `fuel_supply_t_k` (Q17) | thermistor on the high-pressure pump | the pump maker's table (Q1) | pull-up 2 kΩ (Q3) | J1-F4 | 174 |
| `mat` | manifold air temperature | location `imt` = `cac.t_out_k` | thermistor | IT4 MAT table | pull-up 2 kΩ | J1-C2 | 105 |
| `map` | manifold absolute pressure | location `map` = `im.p_pa` | piezo-resistive, τ Q8 | 0–400 kPa abs, 10–90 % (Q5) | supply #2, pull-down (Q7) | not printed (optional sensor) | 102 |
| `oil_p` | oil gallery pressure, gauge | `aux.p_oil_pa` − ambient (Q15) | piezo-resistive | 0–1000 kPa gauge | supply #2, pull-down | J1-A3 | 100 |
| `rail_p` | rail pressure, gauge | `aux.p_rail_pa` (Q16) | piezo-resistive | 0–200 MPa gauge, 20 % of supply at zero to 84 % at 200 MPa (Q5) | supply #1, pull-up 150 kΩ to the reference (Q7) | J1-E3 | 157 |
| `bap` | barometric pressure | ambient boundary `amb.p_pa` | internal, τ Q8 | 0–125 kPa abs, 10–90 % of the ADC reference | internal | — | 108 |
| `ecu_t` | ECU temperature | scenario `ecu_t_k` (Q17) | internal thermistor | IT4 ECT table | internal pull-up | — | 1136 |
| `thr` | primary analog throttle | scenario lever position `x ∈ [0, 1]` | potentiometer, no lag | 20 % + 60 %·x of supply (Q30) | supply #3, pull-down | not printed | 91 |
| `wif` | water in fuel | scenario boolean (Q17) | conductivity | 4.0 V dry, 1.0 V wet (Q17) | pull-down | J1-B2 | 97 |
| `vbat` | ECU battery supply | scenario `battery_v` (Q17) | — | divider 1/8 (Q10) | internal | J2-L1 | 168 |
| `sup1`, `sup2`, `sup3` | sensor supply voltages | supply regulator outputs (Section 4.5) | — | divider 1/2 (Q10) | internal | J1-D3, J1-F3, J2 | 3509–3511 |
| `crank` | crank tooth edges | crank phase `θ`, speed `ω_e` | inductive, threshold crossing | 48 positions of 7.5°: 45 teeth and a gap of three positions (Q14) | 2-wire | J1-B4 / J1-D4 | 190 (speed), 637 |
| `pump` | pump position notches | `θ / 2` | inductive | 12 + 1 notches (Q14) | 2-wire | J1-A4 / J1-E4 | 636 |

Pins are facts (`sensor.*.ecu_pin`, `ecu.sensor_supply_pin.*`); the MAP and throttle pins are not
printed for the 4.5 L harness and stay unnamed. The air filter restriction switch, coolant level switch
and external shutdown and derate inputs are trim options [src:deere-ctm502-level16-hpcr-2015 p.448]
[src:deere-ctm502-level16-hpcr-2015 p.477] [src:deere-ctm502-level16-hpcr-2015 p.735]; they exist as
digital channels, disabled by default, so their DTCs never set unless a scenario enables them.

### 4.2 Location and auxiliary models

The location is a value in SI read from the truth: a signal, a `y_s` entry, a boundary or held input,
or an auxiliary model. `[[sensor_location]]` ([plant assembly](plant-assembly.md), Section 2.2) gains
the ability to name any truth-log column (`thermal.t_coolant_k`, `amb.p_pa`); the build resolves it to
a `(block, index)` pair and rejects unknown names.

Two quantities the sensors need have no plant model yet. Their auxiliary models are stand-ins with
labelled assumptions, logged in the truth log under `aux.*`, and replaceable without touching the
chains:

- **Oil gallery pressure (Q15).** A positive-displacement pump feeding laminar bearing leakage gives
  pressure proportional to pump speed and oil viscosity, capped by the regulating valve:
  `p_oil = min(p_cap, K n ν(T_oil))`, with `ν` the plant's Walther viscosity (`esim_plant::liquids::Walther`,
  fitted to 128 and 15.6 cSt at 40 and 100 °C [src:deere-plus-50-ii-product-specification-sheet p.1]),
  `K` fixed by the published 400 kPa at rated speed and full load (fact `lube.oil_pressure`) taken at
  the 105 °C oil temperature of the rated full-load minimum [src:deere-ctm104-base-engine-2014 p.458],
  and `p_cap` = 586 kPa, the highest reading the manual calls normal [src:deere-ctm104-base-engine-2014 p.458].
  Check values: 196 kPa at 800 rpm and 93 °C (published minimum 105 kPa), 400 kPa at 2200 rpm and
  105 °C, capped at 586 kPa below about 90 °C oil at rated speed. Hot idle oil above about 108 °C falls under
  the 134.8 kPa moderately-low threshold at 800 rpm (Section 5.3): a consequence of the physics, stated
  in the sensitivity report.
- **Rail pressure (Q16).** The mean-value plant has no rail (cylinder design K19). The stand-in follows
  the controller's own rail set point with a first-order lag `τ_rail` = 0.1 s: `p_set` = 35 MPa +
  125 MPa · clamp((n − 800)/(2200 − 800), 0, 1) · clamp(q/q_fl, 0, 1), from the engine document's
  assumption "35 MPa at low idle to 160 MPa at rated" and the 35 MPa low-idle minimum (fact
  `fuel.rail_pressure.min`). It drives the rail sensor, DTCs 157.xx and 1347.07, and the 200 MPa default
  command after a rail sensor fault; it has no effect on combustion (K19).

Scenario quantities (Q17): fuel supply temperature (default the 40 °C test fuel temperature of the
performance curve, as in the cylinder design), ECU temperature (default the ambient air temperature),
battery voltage (default 14.0 V on the 12 V system of option code 72ND [src:deere-ctm104-base-engine-2014 p.578]),
water-in-fuel state (default dry), throttle lever position.

### 4.3 Element dynamics and nonlinearity

First-order lag, updated exactly over the tick with the input held:
`y_{k+1} = y_k + (1 − e^{−Δt/τ}) (x_k − y_k)`, the coefficient computed once at build with `libm::exp`.
Element states and the controller's filters start at their first input, so a run that starts from a
steady state starts with settled sensors.
Time constants (Q8):

| Element | τ | Basis | Sensitivity range |
|---|---|---|---|
| Thermistor in liquid (`ect`, `fuel_t`) | 15 s | generic automotive NTC: τ63 below 15 s in still water [src:bosch-motorsport-ntc-m12-datasheet p.1]; flowing coolant is faster | 3–15 s |
| Thermistor in air (`mat`) | 15 s | no source for air; same class bound | 5–30 s |
| ECU internal temperature | 60 s | no source; heavier mounting | 30–300 s |
| Pressure sensors (`map`, `oil_p`, `rail_p`, `bap`) | 0.68 ms | T10/90 = 1.5 ms of a generic 3-wire sensor [src:bosch-motorsport-pss-10-datasheet p.1], `τ = T10/90 / ln 9` | 0.5–10 ms |
| Throttle potentiometer, WIF, supplies | none | resistive or electronic | — |

Nonlinearity is in the transfer stage (thermistor curve); the linear pressure sensors have none unless
a fault adds it (Section 4.9).

### 4.4 Transfer functions

**Thermistors (Q1, Q2).** Resistance from temperature by interpolation of `ln R` linearly in `1/T`
between the table points: coolant and ECU temperature use the IT4 ECT table (0–100 °C, 2795 Ω at
25 °C) [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1982], the MAT channel the IT4 MAT table
(3000 Ω at 25 °C) [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1983], tables of the sibling's
parts; the fuel temperature sensor on the high-pressure pump follows the pump maker's table
(2.45 kΩ at 20 °C) [src:denso-tg00400010e-hp3-l200-triton-service-manual-2005 p.17], with the IT4
fuel table (3.51 kΩ at 20 °C) kept as the alternative. Corrected after the assumption audit: the
fuel channel used the IT4 ECT/fuel table. Outside the table the end segment is extended (a
constant-β extrapolation, 3918 K at the cold
end and 4160 K at the hot end of the ECT table). The relation is exact at every table point and
strictly monotone. The controller inverts the same curve (Section 5.1), so a wrong curve changes the
pin voltage for a given temperature, the temperature at which the voltage limits trip, and the
quantisation step, but not the temperature the controller reports in fault-free operation. The
sensitivity study for Q1 therefore reports, for the swapped (MAT table on the coolant channel) and
±10 % resistance-scaled curves: the out-of-range trip temperatures, the quantisation at 110 °C, and
the coolant temperature reported by an ECU calibrated to the nominal curve.

Divider: `V_pin = V_ref R/(R + R_pu)` with `R_pu` = 2 kΩ on the coolant, MAT, fuel and ECU
temperature inputs, `V_ref` = 5.000 V (Q3). The Level 16 manual prints an input resistance of 1 to
3 kΩ between signal and return on the coolant, MAT and fuel temperature pins
[src:deere-ctm502-level16-hpcr-2015 p.461] [src:deere-ctm502-level16-hpcr-2015 p.432]
[src:deere-ctm502-level16-hpcr-2015 p.515]; 2 kΩ is the centre of that range. (2.49 kΩ, unsourced,
before the assumption audit; the audit first derived 1 kΩ and 750 Ω from the Interim Tier 4
controller's test-box checks [src:deere-ctm114619-4045-it4-below-130kw-2015 p.601]
[src:deere-ctm114619-4045-it4-below-130kw-2015 p.724], values of a sibling controller.) The range
limits 0.10 V and 4.90 V (Q4) correspond to 156.8 °C and −38.4 °C on the ECT table, 164.5 °C and
−38.6 °C on the MAT table and 166.6 °C and −53.4 °C on the fuel table (test SC3). The cold limits lie
below the −37 °C to which a 50 % glycol coolant is protected
[src:deere-omrg37407-powertech-e-operators-manual-2018 p.42], as the Level 16 manual's statement
that the limit "corresponds to a temperature that is lower than what is physically possible"
requires [src:deere-ctm502-level16-hpcr-2015 p.459]; with 1 kΩ the coolant limit was −28.2 °C. The
ECT and MAT tables are still the Interim Tier 4 ones (Q1), extended below 0 °C as above.

**Ratiometric pressure sensors (Q5).** `V_out = V_sup (0.1 + 0.8 (p − p_min)/(p_max − p_min))`, the
10–90 % of supply span of a generic 3-wire sensor [src:bosch-motorsport-pss-10-datasheet p.1]. Ranges:
MAP 0–400 kPa absolute (rated boost 234.8 kPa absolute; the 165 kPa gauge derate threshold of the IT4
sibling [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1985] would read 264 kPa absolute), oil
0–1000 kPa gauge (the J1939 SPN 100 range [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574],
above the 586 kPa maximum reading), BAP 0–125 kPa absolute (the SPN 108 range). The rail pressure
sensor follows the rail maker's line for its sensor family, `V_out = V_sup (0.20 + 0.64 p/200 MPa)`
[src:denso-tg00400010e-hp3-l200-triton-service-manual-2005 p.19], 0–200 MPa gauge (the 220 MPa
limiter [src:deere-ctm502-level16-hpcr-2015 p.238] lies above it). Corrected after the assumption
audit: the rail sensor was the generic 10–90 % line over 0–250 MPa.

**Throttle (Q30).** Potentiometer wiper `V = V_sup3 (0.20 + 0.60 x)` for lever position `x`, so the
lever spans exactly the default analog throttle range [src:deere-ctm502-level16-hpcr-2015 p.174].

**Water in fuel (Q17).** Voltage lower with water [src:deere-ctm502-level16-hpcr-2015 p.180]: 4.0 V dry,
1.0 V wet, detection threshold 2.5 V.

Reference values (12-bit ADC, nominal supply; the full chain of Sections 4.5–5.1 including the
nominal wire and sensor output resistances of Q9, expected values of test SC2; thermistor and rail
rows with the circuits of the assumption audit):

| Channel | Truth | R or V_out | Pin voltage (V) | Counts | Reported |
|---|---|---|---|---|---|
| `ect` | 25.000 °C | 2795.0 Ω | 2.914538 | 2387 | 25.0012 °C |
| `ect` | 90.000 °C | 241.80 Ω | 0.539498 | 441 | 90.0237 °C |
| `ect` | 113.000 °C | 122.30 Ω | 0.288353 | 236 | 112.9244 °C |
| `mat` | 64.300 °C | 640.44 Ω | 1.212896 | 993 | 64.2993 °C |
| `oil_p` | 400.000 kPa | 2.100000 V | 2.099788 | 1720 | 399.9268 kPa |
| `map` | 234.800 kPa | 2.848000 V | 2.847712 | 2332 | 234.6595 kPa |
| `bap` | 99.000 kPa | 3.668000 V | 3.668000 | 3004 | 98.9876 kPa |
| `rail_p` | 160.000 MPa | 3.560000 V | 3.5600 | 2916 | 159.9570 MPa |
| `thr` | x = 0.5 | 2.500000 V | 2.499748 | 2047 | 49.9797 % |

Quantisation of the coolant channel with the 2 kΩ pull-up: 0.02 K at 25 °C, 0.08 K at 90 °C,
0.16 K at 113 °C, 0.27 K at 130 °C, against 1–3 K between successive coolant thresholds (the basis of
the 12-bit choice, Q10).

### 4.5 Wiring, connector and supply

Each analog input pin is one node solved per tick:
`V_pin = (Σ G_i V_i) / (Σ G_i)` over the branches attached to it. Branches and nominal values (Q9):

| Branch | Thermistor input | Ratiometric input | Throttle | Fault parameter |
|---|---|---|---|---|
| ECU pull-up to `V_ref` | 2 kΩ | rail pressure only: 150 kΩ (Q7) | — | — |
| ECU pull-down to ground | — | 150 kΩ (Q7), except rail pressure | 150 kΩ | — |
| Sensor | `R_T` to sensor ground through signal wire | Thevenin `V_out`, 10 Ω output resistance, through signal wire | wiper, 10 Ω | — |
| Signal wire series resistance | 0.1 Ω | 0.1 Ω | 0.1 Ω | `r_series` (drift, contact resistance), `open` (∞) |
| Leak to ground | none | none | none | `r_leak_gnd` (short to ground at 0 Ω) |
| Leak to battery | none | none | none | `r_leak_bat` to `V_bat` (short to battery) |
| Leak to sensor supply | none | none | none | `r_leak_sup` (short to 5 V) |
| Sensor supply and return wires | — | 0.1 Ω each | 0.1 Ω each | `open_supply`, `open_return` |

ECU input protection clamps `V_pin` to [−0.3, `V_ref` + 0.3] V before the ADC (Q9), so a short to
battery reads full scale. The sensor of a ratiometric channel sees the supply voltage at its terminals
(regulator output less the supply-wire drop) and its output referred to its own return; an open supply
or return wire drives the output to ground through the pull-down, an open signal wire leaves only the
pull-down (0 V, FMI 4) on a pressure input, but the pull-up (`V_ref`, FMI 3) on the rail pressure
input, which is pulled to the reference [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1106], and
only the pull-up (`V_ref`, FMI 3) on a thermistor input — the same mapping as the DTC descriptions
(temperature "lower than physically possible" for high voltage
[src:deere-ctm502-level16-hpcr-2015 p.459]; oil pressure only has an out-of-range-low code
[src:deere-ctm502-level16-hpcr-2015 p.305]).

**Supplies (Q35).** Three regulators, Thevenin 5.000 V behind 1 Ω, current-limited at 100 mA (a short
to ground then reads near 0 V); each feeds its channels (Q34) and an internal monitor channel through a
1/2 divider. Supply faults: offset, short to ground, short to battery, open output.

**Intermittent contact.** A two-state Markov chain per faulted wire: connected or open, with mean
dwell times `τ_on`, `τ_off` set by the fault. Each tick, the state switches when
`u < 1 − exp(−Δt/τ)` for `u` from the generator stream `wiring.<channel>.intermittent` (Section 4.8).

### 4.6 ADC (Q10)

12 bits, internal reference `V_ref` = 5.000 V, sampled at `t_k`:
`c = clamp(floor(V_pin / V_ref · 4096), 0, 4095)`. The controller reconstructs at mid-code,
`V = (c + 0.5) V_ref / 4096`. Monitor dividers: supplies 1/2, battery 1/8 (14.0 V reads 13.9990 V).
ADC faults: reference error (gain), offset, a bit stuck at 0 or 1, channel stuck at a count.

### 4.7 Crank and pump position at the mean-value level (Q14)

The crank wheel has 48 positions of 7.5°: 45 teeth and one gap of three positions, the gap ending at
cylinder 1 top dead centre (45 edges per revolution; the tooth count is a fact
[src:deere-ctm502-level16-hpcr-2015 p.168]). Corrected after the assumption audit: this section read
the 45 as positions of 8° with three of them missing (42 edges). The pump wheel turns at half crank
speed with 12 notches at 30° and one extra notch 15° after the cylinder 1 reference notch. Edge
angles are fixed at build. Edges in `[t_{k−1}, t_k)` are
found from the cubic Hermite interpolant of `(θ, ω_e)` between the two tick boundaries (the plant
assembly's rule for intra-tick events), solving `θ(t) = θ_edge` by bisection to 1 ns, and timestamped
by the ECU timer at 1 µs resolution (truncation). M6 replaces the interpolant by the crank-angle model
without changing the interface (`EdgeStream`). Faults: missing edges (open circuit, gap too wide),
extra edges (noise, a Poisson stream at rate λ), timing offset (wheel slip on the hub), sensor swap.

### 4.8 Noise and random draws

Generator: Philox4x32-10 [src:salmon-2011-sc11-random123-counter-based-prng p.7], multipliers
0xD2511F53 and 0xCD9E8D57, key increments 0x9E3779B9 and 0xBB67AE85 as in the reference
implementation [src:deshaw-random123-software]. Key = run seed (64 bits as two words); counter =
`(tick low, tick high, stream low, stream high)`, where the stream is the first 8 bytes (little-endian)
of SHA-256 over the UTF-8 consumer id (`sensor.ect.noise`, `wiring.map.intermittent`,
`j1939.65262.jitter`). One call gives four 32-bit words; a consumer that needs more per tick uses
sub-ids (`sensor.ect.noise#1`). No draw depends on call order or on which other consumers exist
([plant assembly](plant-assembly.md), A14).

Uniform `u ∈ (0, 1]`: `((w0 >> 5) · 2^26 + (w1 >> 6) + 1) · 2^−53`. Normal: Box–Muller,
`z = sqrt(−2 ln u1) cos(2π u2)` with `libm`, second pair from `w2, w3`.

Noise (Q12): electrical noise at the pin, Gaussian, σ = 1 mV (0.8 LSB) on every analog channel,
default on. Unit-to-unit sensor tolerance, default off; when on, one draw per channel at tick 0 of stream
`sensor.<id>.unit`: pressure offset uniform within ±1 % of full scale [src:bosch-motorsport-pss-10-datasheet p.1],
thermistor temperature offset uniform within ±1.4 K at 25 °C and ±3.4 K at 100 °C, linear in between
[src:bosch-motorsport-ntc-m12-datasheet p.1].

Because draws are keyed by stream and tick, a faulted run and a fault-free run with the same seed see
identical noise on every channel the fault does not touch: their difference is the fault alone
(Section 6.5).

### 4.9 Fault hooks per stage

Every hook is a scenario-addressable parameter with an on/off time; M5 builds the injection campaign on
them. M4 implements them and tests the ones in Section 13.

| Stage | Faults |
|---|---|
| Location | wrong location (reads another truth column), stuck location value |
| Element | bias, gain, drift rate, stuck output, slow response (τ × factor), added noise σ, intermittent dropout (Markov, output held), quadratic nonlinearity |
| Transfer | wrong characteristic (another table or range) |
| Wiring | open signal, supply or return; short to ground, to sensor supply, to battery; series resistance drift; leakage; intermittent contact |
| Supply | offset, short to ground, short to battery, open |
| ADC | gain, offset, stuck bit, stuck count |
| Speed sensors | missing edges, extra edges, timing offset, swapped crank and pump inputs |

## 5. Controller input processing and diagnostics

### 5.1 Input processing

Per channel, in the fast task:

1. Counts to volts at mid-code (Section 4.6).
2. Ratiometric channels: `V_corr = V · 5.000 / V_sup,meas`, using the measured supply of their regulator
   (Q11; Deere monitors all three supplies [src:deere-ctm502-level16-hpcr-2015 p.162]).
3. Inverse transfer: thermistor `R = R_pu V/(V_ref − V)` then the table inverse; linear channels
   `p = p_min + (V_corr/5 − 0.1)/0.8 · (p_max − p_min)`; throttle `% = (V_corr/5 − 0.2)/0.6 · 100`
   clamped to [0, 100]. Processed pressures are clamped to the sensor's range ends.
4. Filter (Q13): first-order IIR `y ← y + α (x − y)`, `α = 1 − exp(−Δt/τ_f)`, with `τ_f` = 0.5 s for
   temperatures, 10 ms for pressures, 20 ms for the throttle; none for supplies and battery.
5. Status: `Valid`, `Substituted` (a default is in use), `Error` (a DTC with an error-indicator FMI is
   active on the channel's SPN) — Section 5.8.

**Engine speed.** From the crank edges: `ω_meas = 2π / (t_last − t_first)` over the edges spanning the
last full revolution (42 edges, 45 positions), updated at each new edge, used by the fast task (Q14).
With crank faults (637.08, .10, .02) the pump-wheel speed over the last 360° of crank angle is used
instead [src:deere-ctm502-level16-hpcr-2015 p.603]; with both failed the controller cuts fuel (the
engine cannot run [src:deere-ctm502-level16-hpcr-2015 p.575]).

### 5.2 Engine state

`Stopped` → `Cranking` when speed > 50 rpm (Q20) → `Running` at or above 400 rpm (fact
`ecu.engine_state.running_speed`) [src:deere-ctm502-level16-hpcr-2015 p.194] → `Stopped` when speed
falls below 400 rpm. Corrected after the assumption audit: running began at low idle (800 rpm) and
ended below an assumed 300 rpm. `t_run` counts time in `Running` and resets on `Stopped`; "running 3 minutes" is
`t_run ≥ 180 s`. Runs that start from a steady state (the bench) start in `Running` with `t_run` from
the scenario (default 180 s, so warm-engine scenarios have the level diagnostics enabled).

### 5.3 Diagnostics of Engine 1

One row per DTC the simulator can set in M4. "OOR" means voltage outside the limits of Q4/Q6 at the pin
(after ratiometric correction for ratiometric channels). Enable "run" = `Running`, "run 3 min" =
`t_run ≥ 180 s`, "key" = always while powered. Debounce `t_m` / healing `t_h` from Q19 unless stated.
Alarm level from the code's procedure page. Reaction column uses Section 5.6.

| DTC | Condition | Enable | Alarm (page) | Reaction |
|---|---|---|---|---|
| 110.03 / 110.04 | `ect` pin > 4.90 V / < 0.10 V | key | Warning (459, 464) | coolant 90 °C substituted (fact `ecu.dtc.coolant_temp.default`); error indicator |
| 110.15 | coolant ≥ 110 °C | run 3 min | Warning (469) | none |
| 110.16 | coolant ≥ 111 °C (peak power ≥ 75 %, the 86 kW rating peaks at 89 kW, engine document) | run 3 min | Warning (473) | derate 20 %; 1569.31 |
| 110.00 | coolant ≥ 113 °C | run 3 min | STOP (455) | derate 60 %; shutdown sequence if enabled |
| 105.03 / 105.04 | `mat` pin > 4.90 V / < 0.10 V | key | Warning (430, 435) | MAT 60 °C substituted; error indicator |
| 105.15 | MAT ≥ 88 °C | run | Warning (440) | none |
| 105.16 | MAT ≥ 89.5 °C | run | Warning (444) | derate 20 %; 1569.31 |
| 105.00 | MAT ≥ 91 °C | run 3 min | STOP (426) | derate 60 %; shutdown sequence |
| 174.03 / 174.04 | `fuel_t` pin > 4.90 V / < 0.10 V | key | Warning (513, 518) | fuel temperature 40 °C substituted (Q25 for .03); error indicator |
| 174.16 | fuel ≥ 95 °C | run 3 min | Warning (523) | none |
| 174.00 | fuel ≥ 100 °C | run 3 min | Stop (508) | derate 20 %; shutdown sequence |
| 100.04 | `oil_p` pin < 0.3 V (Q6) | key | Warning (412) | error indicator; no substitution ("ECU's will operate normally") |
| 100.18 | oil pressure below the moderately-low table at the measured speed | run | Warning (417) | derate 20 %; 1569.31 |
| 100.01 | oil pressure below the extremely-low table | run | STOP (408) | derate 60 %; shutdown sequence |
| 100.31 | oil pressure > 50 kPa with engine `Stopped` for 2 s (Q26) | stopped | Warning (421) | none |
| 157.03 / 157.04 | `rail_p` pin > 4.89 V / < 0.9 V (Q6; the rail input's own limits) | key | STOP (480, 487) | derate to 50 %; rail command 200 MPa (fact `ecu.dtc.rail_pressure.default`); error indicator |
| 1347.07 | `|p_rail − p_set|` > 5 MPa (fact `ecu.dtc.rail_pressure.mismatch`) for 1 s | run | Warning (776) | none (pump command already closed-loop) |
| 108.02 | BAP outside 50–115 kPa, or `|BAP − MAP|` > 10 kPa with engine `Stopped` for 2 s (Q26) | key | Warning (453) | MAP used as barometric pressure, else 101 kPa (fact `ecu.dtc.barometric_pressure.default`); error indicator |
| 102.02 | `|MAP − MAP_model|` > 30 kPa for 5 s in steady operation (Q27) | run | not printed; Warning assumed (Q27) | MAP model used by the smoke limit [src:deere-ctm502-level16-hpcr-2015 p.166]; error indicator |
| 91.03 / 91.04 | `thr` pin > 95 % / < 5 % of supply | key | Warning (366, 371) | throttle 0 % (idle) [src:deere-ctm502-level16-hpcr-2015 p.173]; error indicator |
| 97.03 / 97.04 | `wif` pin > 4.75 V / < 0.25 V | key | Warning (394, 399) | error indicator |
| 97.16 | `wif` < 2.5 V for 10 s (Q17) | key | Warning (404) | derate 50 % (fact `ecu.derate.water_in_fuel`) |
| 3509 / 3510 / 3511 .03 / .04 | supply monitor > 5.26 V / < 4.59 V (Section 2.2) | key | Warning (807–826) | none; dependent channel codes follow from the wrong supply |
| 627.18 | battery < 6.0 V for 1 s with engine `Running` (Q29) | run | Warning (556) | none |
| 1136.16 / 1136.00 | ECU temperature ≥ 125 / 135 °C | key | Warning (762) / STOP (759) | .00: speed limit 1200 rpm, 189.00 |
| 190.16 / 190.00 | speed ≥ 2640 / 2760 rpm (Q21) | run | Warning (532, 529) | fuel cut until speed < high idle [src:deere-ctm502-level16-hpcr-2015 p.529] |
| 637.08 | no crank edge for 2 pump notches while pump edges arrive | run | Warning (603) | pump-wheel speed; derate 50 % [src:deere-ctm502-level16-hpcr-2015 p.856] |
| 637.02 | more than 3 extra crank edges per revolution | run | Warning (586) | pump-wheel speed; derate 50 % |
| 637.10 | gap not found where expected for 2 revolutions | run | Warning (608) | pump-wheel speed; derate 50 % |
| 636.08 / 636.02 / 636.10 | same rules on the pump wheel | run | Warning (575, 563, 580) | crank-only position |
| 637.07 | pump reference notch more than 4° crank from expected for 2 revolutions | run | Warning (598) | none |
| 1569.31 | any derate active and engine not shut down | — | Warning (794) | information |
| 189.00 | any speed derate active | — | Warning (528) | information |
| 1109.31 | a STOP code with shutdown enabled | — | WARNING (757) | shutdown after 30 s (fact `ecu.shutdown.warning_lead`) |
| 1110.31 | shutdown executed | — | STOP (758) | fuel cut |

Oil pressure tables (facts `ecu.derate.oil_pressure.trigger_table`): linear interpolation between the
printed points (the source does not state interpolation; Q19), held beyond the last point; below 775 rpm
the printed 1 kPa at 770 rpm. At 800 rpm the moderately-low threshold is 134.8 kPa, the extremely-low
121.0 kPa.

Codes not set in M4 because the cause is not simulated: injector circuits (611, 627.01, 651–654), EEPROM
and boot block (629), cold start aid (676), suction control valve circuit (1347.03/.05), ECU power down
(158.17), transfer pump (1075), CAN timeouts (2023, 2071, 898), 157.10 and 157.17 (no rail dynamics or
cranking). They stay in the DTC table with `simulated = false`, so the datalink can still carry them when
M5 injects them at the controller layer.

### 5.4 Fault manager

Per DTC: state `Inactive`, `Pending` (condition true, maturing), `Active`, `PreviouslyActive`; a
maturation timer and a healing timer in 10 ms steps; occurrence count (OC).

- `Inactive`/`PreviouslyActive` → `Pending` when the condition holds and the enable is true.
- `Pending` → `Active` after `t_m` of continuous condition; OC += 1, saturating at 126 (the J1939 range
  0–126 with 127 not available [src:scania-im-can-interface-issue10 p.82]).
- `Pending` → previous state when the condition drops before `t_m`.
- `Active` → `PreviouslyActive` after `t_h` of continuous absence; hysteresis per Q19.
- Enable false: timers freeze; an active code stays active until the healing rule applies with the
  enable true (a code is not healed by switching the engine off).
- DM3 clears `PreviouslyActive` codes and their counts; DM11 clears `Active` codes, which re-mature
  if the condition persists (Section 7.6).

### 5.5 Lamps (Q22)

Amber warning lamp on while any active code has alarm level Warning; red stop lamp on while any active
code has level STOP [src:deere-ctm502-level16-hpcr-2015 p.177]. No flashing. The malfunction indicator
and protect lamps do not exist on this controller; their DM1 bits are "not available" (11), as Scania's
industrial DM1 marks those bits not used [src:scania-im-can-interface-issue10 p.81].

### 5.6 Reactions

- **Default substitution.** While a code with a substitution is active, the control uses the default
  instead of the processed value; status `Substituted`.
- **Derate (Q23).** Target `d* = max` over active codes of their derate percentage (fact
  `ecu.derate.*`); derate limits fuel [src:deere-ctm502-level16-hpcr-2015 p.794]: the full-load fuel
  becomes `q_fl(ω)(1 − d)`. `d` moves toward `d*` at 50 % of full power per minute in both directions,
  the rate printed for the coolant-level derate [src:deere-ctm502-level16-hpcr-2015 p.477]. 1569.31 is
  active while `d > 0` and the engine is not shut down.
- **Speed limit.** 1136.00 limits the governor set point to 1200 rpm (fact `ecu.dtc.ecu_temp.speed_limit`);
  189.00 active meanwhile.
- **Shutdown (Q24).** Protection option from the scenario: `none`, `derate` (default) or
  `derate_shutdown` [src:deere-ctm502-level16-hpcr-2015 p.177]. With `derate_shutdown`, a STOP-level
  protection code (110.00, 105.00, 100.01, 174.00) sets 1109.31; if the code is still active 30 s later
  the controller cuts fuel, sets 1110.31 and the engine stops; if it heals within the 30 s, 1109.31 heals
  and power recovers at the derate rate.
- **Overspeed.** 190.00 or 190.16 cut fuel (the suction control valve closes
  [src:deere-ctm502-level16-hpcr-2015 p.529]) until the speed is below high idle.
- **Rail.** After 157.03/.04 the rail set point is 200 MPa and power derates to 50 %
  [src:deere-ctm502-level16-hpcr-2015 p.480].

### 5.7 Control

The M3 minimal controller ([M3](../reports/m3-deere-4045hf285.md), "Bench") moves unchanged into
`esim-ecu::control`: isochronous PI governor, full-load fuel from the published curve, smoke limit at
λ 1.3 from the speed-density air estimate, conditional integration. It now reads processed values:
speed from the crank channel, MAP and MAT (or their substitutes) for the smoke limit, the derate factor
on `q_fl`. The governor set point comes from the throttle: `n_set = n_low_idle + (%/100)(n_high_idle −
n_low_idle)` (800 and 2400 rpm, facts), so 0 % is low idle and 100 % fast idle, as for an all-speed
governor driven by an analog throttle [src:deere-ctm502-level16-hpcr-2015 p.179]. The bench converts its
speed schedule into a lever position through the inverse of this map; pedal-mode schedules map to the
lever directly. Fuel per cycle `u_k` is computed every tick.

For calibration and the M3 regression, `TruthInputs` builds `EcuInputs`-equivalent processed values from
the truth without the chain (ideal measurement); M5 uses it as the ideal-sensor reference. The M3 duty
tests keep their assertions; their expected samples change by the measurement lag of the crank and MAP
channels, and the M3 report's duty numbers are recomputed and stated as changed.

### 5.8 What the controller publishes

`EcuPublished`, refreshed by the fast task, holds per published quantity a value in SI and a status;
the J1939 node converts units. Status rules:

- `Error` if any active DTC on the quantity's SPN has FMI 2, 3, 4, 5, 6, 8, 11 or 12: the broadcast is
  the error indicator [src:deere-ctm502-level16-hpcr-2015 p.302] [src:deere-ctm502-level16-hpcr-2015 p.303].
  The default the controller substitutes internally is never broadcast.
- FMIs 0, 1, 15–18 leave the value as measured.
- `NotAvailable` for quantities without a sensor (oil temperature, intercooler temperature, …).

| Published quantity | SPN | Source in the controller |
|---|---|---|
| Engine speed | 190 | crank (or pump) speed |
| Actual engine percent torque | 513 | `T_i,est / T_ref` (Q31) |
| Driver's demand percent torque | 512 | the governor's unlimited demand converted like 513 |
| Accelerator pedal position | 91 | processed throttle % |
| Percent load at current speed | 92 | `q / q_fl(ω)` (Q31) |
| Nominal friction percent torque | 514 | `T_f,est(ω) / T_ref` |
| Engine's desired operating speed | 515 | governor set point |
| Coolant, fuel temperature | 110, 174 | processed |
| Oil pressure | 100 | processed |
| Boost pressure | 102 | MAP − BAP, gauge (J7) |
| Intake manifold temperature | 105 | processed MAT |
| Barometric pressure | 108 | processed BAP |
| Rail pressure | 157 | processed rail pressure |
| Fuel rate | 183 | `q z ω/(4π)` converted with the fuel density (Q32) |
| Battery potential | 168 | processed battery voltage |
| Engine hours, revolutions | 247, 249 | slow-task totals from the scenario's initial values |

## 6. Controller I/O versus plant truth: logs

### 6.1 Truth log additions

Per channel, at the truth rate: `loc.<ch>` (location value, SI), `elem.<ch>` (element output, SI),
`xdcr.<ch>` (transfer output: Ω, V or edge count), `pin.<ch>_v` (pin voltage after wiring and clamp).
Per supply: `sup.<n>_v`. Auxiliary models: `aux.p_oil_pa`, `aux.p_rail_pa`, `aux.p_rail_set_pa`.
Scenario quantities used as locations: `scn.fuel_supply_t_k`, `scn.ecu_t_k`, `scn.battery_v`,
`scn.throttle`, `scn.wif`. Active injected faults as one `u8` flag column per hook in use.

### 6.2 Measured log

One row per measured sampling tick (default every 10 ticks):

| Columns | Type | Content |
|---|---|---|
| `tick`, `t_s` | INT64, DOUBLE | as the truth log |
| `<ch>.counts` | INT32 | ADC counts (analog channels) |
| `<ch>.v` | DOUBLE | reconstructed volts |
| `<ch>.value` | DOUBLE | processed value, SI, before substitution |
| `<ch>.used` | DOUBLE | value the control used (after substitution) |
| `<ch>.status` | INT32 | 0 valid, 1 substituted, 2 error, 3 not available |
| `ecu.speed_rad_per_s`, `ecu.speed_source` | DOUBLE, INT32 | measured speed; 0 crank, 1 pump, 2 none |
| `ecu.state`, `ecu.t_run_s` | INT32, DOUBLE | engine state, run timer |
| `ecu.n_set_rad_per_s`, `ecu.q_cmd_kg`, `ecu.limit` | DOUBLE, DOUBLE, INT32 | governor set point, command `u_k`, limit code |
| `ecu.derate`, `ecu.derate_target`, `ecu.shutdown_timer_s` | DOUBLE | reactions |
| `ecu.lamp_awl`, `ecu.lamp_rsl` | INT32 | J1939 lamp codes |
| `dtc.<spn>_<fmi>.state`, `dtc.<spn>_<fmi>.oc` | INT32 | per DTC of Section 5.3 |

### 6.3 Datalink log

Two Parquet files written as frames finish on the simulated bus:

- `datalink_pg.parquet`, one row per parameter group sent: `seq` (INT64), `tick_release`, `t_release_s`,
  `t_first_end_s`, `t_last_end_s`, `pgn`, `priority`, `sa`, `da`, `transport` (0 single, 1 BAM, 2 RTS/CTS),
  `length`, `payload` (BINARY), `cause` (0 periodic, 1 request, 2 address claim, 3 change of state:
  the all-clear DM1 of the J20 alternative).
- `datalink_spn.parquet`, one row per parameter of each sent group: `seq`, `spn`, `value` (DOUBLE, J1939
  unit, the encoder's input), `unit`, `raw` (INT64), `state` (0 valid, 1 clamped, 2 error, 3 not available).

This is the reference of the decoder round trip; the bus capture holds the bytes.

### 6.4 Event log

Kinds: `fault_on`, `fault_off` (layer, hook, channel, parameters), `dtc_pending`, `dtc_active`,
`dtc_healed`, `dtc_cleared`, `lamp`, `derate`, `shutdown_warning`, `shutdown`, `engine_state`,
`address_claim`, `cannot_claim`, `request_rx`, `nack_tx`, `tp_abort`, `rx_frame_ignored`, `rt_lateness`.
Payload JSON as in the plant assembly.

### 6.5 Sensor fault versus engine fault

What separates them, stated so that M5 can compute the isolability matrix from logs alone:

- **Truth residual per channel.** `r_ch(t) = value_ch(t) − h_ch(loc_ch(t))`, where `h_ch` is the
  fault-free chain (element dynamics, quantisation, noise of the same stream). For a sensor-chain fault
  on channel `ch`, `r_ch` leaves its fault-free bound (quantisation plus noise, known per channel from
  Section 4) and the residuals of all other channels stay inside theirs, apart from channels that share
  the faulted stage (a supply feeds several sensors; the CTM502 troubleshooting sequences list the
  supply code before the dependent sensor code [src:deere-ctm502-level16-hpcr-2015 p.366]). For an
  engine fault every `r_ch` stays in bound while the location values themselves move.
- **Paired runs.** Every fault scenario runs against a fault-free twin with the same seed. With keyed
  draws the twins have identical noise on every untouched stream, so `Δ = faulted − nominal` per column
  is the fault's signature, free of noise; the matrix entry for (fault, signal) is whether `|Δ|`
  exceeds the channel's quantisation-plus-noise bound for a stated duration.
- **What a diagnostic method sees.** M5 scores methods on the measured and datalink logs only. The
  analytical-redundancy relations available on Engine 1's measured signals: MAP against a speed–fuel
  boost model (the controller's own 102.02 check); BAP against MAP with the engine stopped; coolant
  against fuel temperature during warm-up; oil pressure against speed and coolant temperature (oil
  temperature is not measured); crank against pump speed; rail pressure against its set point; supply
  monitors against every ratiometric channel on that supply; fuel rate against speed and boost at the
  smoke limit.
- **Controller in the loop.** Faults on channels the control uses (speed, MAP, MAT, throttle) move other
  signals through the control; the truth residuals still localise them, the measured signals may not
  ([pitfalls](../pitfalls.md), "Fault masking by closed loops").

Expected signatures that M5 must reproduce (qualitative; the M5 matrix quantifies them):

| Fault | Layer | Truth locations | Truth residual | Measured and bus | DTCs |
|---|---|---|---|---|---|
| MAT element bias +15 K | element | unchanged at part load; at the smoke limit fuel drops, so exhaust temperature and torque drop | `r_mat` ≈ +15 K | MAT +15 K, fuel rate and percent torque lower at full load | 105.15/.16 if the reading reaches 88/89.5 °C |
| Charge air cooler effectiveness −30 % | plant | `cac.t_out_k` up, manifold density down | all in bound | MAT up by the true rise, the same smoke-limit fuel reduction | the same codes at the same readings |
| Coolant sensor signal open | wiring | unchanged | `r_ect` large | pin 5.0 V, ET1 byte 1 = FE, control uses 90 °C | 110.03, amber lamp |
| Supply #2 short to ground | supply | unchanged | `r_map`, `r_oil_p` large | supply 2 ≈ 0 V, MAP and oil pressure pins ≈ 0 V; oil pressure broadcast FE (100.04); MAP reads 0 kPa absolute, so boost is clamped to 0 until 102.02 sets, then FE | 3510.04, 100.04, later 102.02 |
| Boost leak after the cooler (M5 plant fault) | plant | `im.p_pa` down | all in bound | MAP down, fuel limited by smoke | 102.02 (the manual's "most probable causes" are boost leaks [src:deere-ctm502-level16-hpcr-2015 p.166]) |
| MAP gain −20 % | element | unchanged | `r_map` | MAP down, smoke limit lowers fuel | 102.02 |

The last two rows show a case the controller cannot isolate: both raise 102.02. Their truth residuals
differ; their measured signatures differ only in signals the controller does not cross-check (fuel rate
against speed at a given throttle under a dynamometer load). That pair is a designed test case for M5.

## 7. J1939 datalink for Engine 1

**Two message sets.** Sections 7.1 to 7.8 and the protocol tests DL1–DL15 (Section 13.3 and the M5
hooks of 7.9) are computed on the design reference set,
`crates/esim-j1939/tests/fixtures/design-reference-set.toml`: the Engine 1 set as this design first
stated it, with input values from the pre-audit sensor chain. The assumption audit changed the
audited Deere set (`deere-4045-hf285-t3.j1939.toml`), which has its own tests
(`crates/esim-j1939/tests/deere_set.rs`):

- NAME with manufacturer code 33, John Deere [src:isobus-net-manufacturer-codes p.1] (J3; 0 in the
  reference set).
- Periodic broadcasts 3 ms after the address claim (J16; 250 ms).
- EEC2 every 20 ms (J4; 50 ms); release offsets after the first EEC1 as measured on a Deere engine
  controller: EEC2 +10 ms, fuel economy +11 ms, EEC3 and engine configuration +52 ms, fluid
  level/pressure +71 ms, inlet/exhaust conditions +151 ms, engine temperature +271 ms, electrical
  power +351 ms, ambient conditions +731 ms, rail pressure +191 ms and DM1 +431 ms (J5).
- Priority 3 for EEC1 and EEC2, 6 for the slower groups, 7 for transport frames and DM1 (J6).
- DM1 every second only while a fault is active, none otherwise; a request for DM1 is always
  answered (J11). When the last active fault heals the engine falls silent and sends no DM1
  (J20, assumed: no capture covers a heal, and the rule is in the paywalled diagnostics
  standard; the harsher of the two behaviours for a client is the nominal). The alternative,
  one DM1 without codes at once on the change to no active fault (logged with cause 3), is the
  scenario option `[j1939] dm1_all_clear = true`, so a client can be tested against both.
  A client must therefore take a fault list not repeated for three DM1 periods as ended.
- Requests answered at the next point of a 50 ms service cycle, 0 to 50 ms after the request
  (J13; in the delivery tick in the reference set); a request for the address claim is answered
  at once.
- The complete engine configuration: low idle, rated speed and three points between, each with
  the full-load torque of the engine's own curve as a percentage of the reference torque, high
  idle and the reference torque (J18; idle, high idle and reference torque only).
- Total fuel used (PGN 65257) on request (J4).

### 7.1 Physical layer, identity, address claim

- 250 kbit/s (J1): DDEC IV, Scania industrial engines and the Kvaser introduction
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.69] [src:scania-im-can-interface-issue10 p.4]
  [src:kvaser-j1939-introduction]; CTM502 names SAE J1939 [src:deere-ctm502-level16-hpcr-2015 p.161].
- Source address 0 (J2): the preferred address of engine #1 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.74];
  a generic genset controller that lists the John Deere JDEC ECU among its supported engines requires the
  engine at address 0 [src:cattron-9m02-9252-dynagen-j1939-reference p.4]
  [src:cattron-9m02-9252-dynagen-j1939-reference p.22]; Scania's industrial engines send from 00
  [src:scania-im-can-interface-issue10 p.66]. Configurable per scenario, because the DG14 gauge can set
  it [src:deere-omrg37407-powertech-e-operators-manual-2018 p.49].
- NAME (J3), 64 bits sent least significant byte first [src:nmfta-2022-heavy-vehicle-networking-j1939 p.76]
  with the field layout of [src:kvaser-j1939-introduction]: identity number 1, manufacturer code 0 in
  the reference set (the audited Deere set uses 33, John Deere, from the published code list
  [src:isobus-net-manufacturer-codes p.1]; corrected after the assumption audit, which found that
  list; this section had said no Deere code is public), ECU instance 0, function instance 0,
  function 0, vehicle system 0, vehicle system instance 0, industry group 0, arbitrary-address-capable 0.
  Function 0 follows the two captured engine NAMEs at SA 0, which both decode to function 0 and
  industry group 0 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.76]. Bytes: `01 00 00 00 00 00 00 00`.
- Address claim (J16): Address Claimed (PGN 60928, priority 6, destination 255) at tick 0, before any
  other frame; periodic broadcasts start 250 ms later, the contest window the kernel stack uses
  [src:kernel-docs-networking-j1939]. On a Request for Address Claimed the engine answers with its claim.
  On a competing claim for its address: if the competitor's NAME is numerically lower it wins; the engine,
  not arbitrary-address capable, sends Cannot Claim (Address Claimed from source 254 with its NAME) and
  stops transmitting except Cannot Claim in answer to a Request for Address Claimed; otherwise the engine
  repeats its claim. Lower-NAME-wins and the Cannot Claim from the null address follow python-can-j1939
  [src:python-can-j1939-software] and the kernel stack; J1939-81 itself is not public.

### 7.2 Message set (J4–J6, J10, J18, J19)

Periods are the published periods of Scania's industrial engine controller (Tmin = Tmax)
[src:scania-im-can-interface-issue10 p.4], which agree with DDEC IV wherever both print one
([datalink](../references/datalink.md), Section 4.1) and with the generic genset controller's table
[src:cattron-9m02-9252-dynagen-j1939-reference p.22] [src:cattron-9m02-9252-dynagen-j1939-reference p.23],
except EEC1 (DDEC IV "engine speed dependent", the genset controller 100 ms; Scania 20 ms is taken).
Phases are relative to 250 ms after the address claim, chosen so that no two periodic groups release in
the same tick. Layout (bytes, resolution, offset) as printed by DDEC IV
([datalink](../references/datalink.md), Section 4.1), Scania for the engine configuration
[src:scania-im-can-interface-issue10 p.71] [src:scania-im-can-interface-issue10 p.72]
[src:scania-im-can-interface-issue10 p.73]. Every byte or bit not listed is 0xFF / all ones (J10),
the rule Scania states for parameters "not used" [src:scania-im-can-interface-issue10 p.8].

| Group | PGN | Pri. | Period | Phase | Len. | Content (byte: SPN, resolution, offset) | Period basis |
|---|---|---|---|---|---|---|---|
| EEC1 | 61444 | 3 | 20 ms | 0 ms | 8 | 1 bits 1–4: torque mode (J9), bits 5–8 = 1111; 2: SPN 512, 1 %, −125 %; 3: SPN 513, 1 %, −125 %; 4–5: SPN 190, 0.125 rpm | Scania p.66 |
| EEC2 | 61443 | 3 | 50 ms | 5 ms | 8 | 2: SPN 91, 0.4 %; 3: SPN 92, 1 % | DDEC IV p.567, Scania p.68 |
| LFE | 65266 | 6 | 100 ms | 7 ms | 8 | 1–2: SPN 183, 0.05 L/h | DDEC IV p.578, Scania p.79 |
| EEC3 | 65247 | 6 | 250 ms | 11 ms | 8 | 1: SPN 514, 1 %, −125 %; 2–3: SPN 515, 0.125 rpm | DDEC IV p.568, Scania p.69 |
| EFL/P1 | 65263 | 6 | 500 ms | 13 ms | 8 | 4: SPN 100, 4 kPa (1: SPN 94 not fitted, FF) | DDEC IV p.574, Scania p.46 |
| IC1 | 65270 | 6 | 500 ms | 17 ms | 8 | 2: SPN 102, 2 kPa (gauge, J7); 3: SPN 105, 1 °C, −40 °C | DDEC IV p.579, Scania p.47 |
| EFL/P2 | 65243 | 6 | 500 ms | 19 ms | 8 | 3–4: SPN 157, 1/256 MPa | DDEC IV p.584 |
| ET1 | 65262 | 6 | 1 s | 23 ms | 8 | 1: SPN 110, 1 °C, −40 °C; 2: SPN 174, 1 °C, −40 °C; 3–4: SPN 175 not available | DDEC IV p.573, Scania p.45 |
| AMB | 65269 | 6 | 1 s | 29 ms | 8 | 1: SPN 108, 0.5 kPa | DDEC IV p.578 |
| VEP1 | 65271 | 6 | 1 s | 31 ms | 8 | 5–6: SPN 168, 0.05 V | DDEC IV p.583, Scania p.88 |
| DM1 | 65226 | 6 | 1 s | 37 ms | 8 or BAM | Section 7.6 | NMFTA p.68, Scania p.81 |
| Engine configuration | 65251 | 6 | 5 s | 41 ms | 28 (BAM) | 1–2: SPN 188 idle speed 0.125 rpm; 16–17: high idle speed 0.125 rpm; 20–21: SPN 544 reference torque 1 N·m | Scania p.71, DDEC IV p.591 (every 5 s) |
| HOURS | 65253 | 6 | on request | — | 8 | 1–4: SPN 247, 0.05 h; 5–8: SPN 249, 1000 rev | DDEC IV p.570, NMFTA p.65 |
| DM2 | 65227 | 6 | on request | — | 8 or TP | as DM1, previously active codes | Section 7.6 |
| Address Claimed | 60928 | 6 | at start, on request | — | 8 | NAME | NMFTA p.74 |

Bus load ≈ 5.3 % (about 53 ms of frame time per second at the durations of Section 7.8).

Values: torque mode (J9) 0000 at low idle with the governor in control, 1001 while the high-idle limiter
cuts fuel, 1000 when the full-load, smoke or derate limit sets the command, 0001 otherwise (operator
throttle), from the mode list Scania prints [src:scania-im-can-interface-issue10 p.66]. Reference torque
480 N·m (fact `rating.peak_torque`). Engine configuration idle 800 rpm and high idle 2400 rpm (facts).

### 7.3 Encoding rules

For a parameter of `n` bytes with resolution `r`, offset `o` and value `x` in the J1939 unit:

1. Not available: all bytes 0xFF.
2. Error: most significant byte 0xFE, remaining bytes 0x00 (one byte `FE`; two bytes sent `00 FE`;
   four bytes sent `00 00 00 FE`), the error and not-available patterns Scania prints for 16-bit
   parameters ("FExx", "FFxx") [src:scania-im-can-interface-issue10 p.70] with the free bytes set to 0 (J17).
3. Valid: `raw = floor((x − o)/r + 0.5)` (round half up on the non-negative raw scale, J17), then clamped
   to `[0, raw_max]` with `raw_max` = 250, 64 255 or 4 211 081 215 for 1, 2 and 4 bytes
   ([datalink](../references/datalink.md), Section 2.3); a clamped value is logged with state 1.
4. Multi-byte values least significant byte first
   [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.565].
5. Two-bit and four-bit fields in the stated bits; unused bits 1.
6. Unit conversion before encoding: rpm = rad/s · 60/(2π); °C = K − 273.15; kPa = Pa/1000; MPa =
   Pa/10⁶; L/h = kg/s · 3600 · 1000/ρ_fuel with ρ_fuel in kg/m³; h = s/3600.

Decoder bound for a valid, unclamped value: `|x_decoded − x| ≤ r/2 · (1 + 10⁻⁹)`.

### 7.4 Worked examples

All IDs 29-bit, priority in bits 27–29, PGN, source 00. Frames as candump prints them (Section 9.3).

| Case | Inputs | Frame |
|---|---|---|
| EEC1 | operator throttle mode; demand 85 %; actual 85 %; 1500 rpm | `0CF00400#F1D2D2E02EFFFFFF` (85 + 125 = 210 = D2; 1500/0.125 = 12000 = 0x2EE0 → `E0 2E`) |
| EEC2 | throttle 49.9797 %; load 75 % | `0CF00300#FF7D4BFFFFFFFFFF` (round(124.95) = 125 = 7D) |
| EEC3 | friction 10 %; desired 2200 rpm | `18FEDF00#87C044FFFFFFFFFF` |
| ET1 | coolant 90.0048 °C; fuel 40.0 °C; oil temperature not available | `18FEEE00#8250FFFFFFFFFFFF` |
| ET1, 110.03 active | coolant error indicator | `18FEEE00#FE50FFFFFFFFFFFF` |
| EFL/P1 | oil 399.9268 kPa → raw round(99.98) = 100 | `18FEEF00#FFFFFF64FFFFFFFF` |
| IC1 | MAP 234.6595 − BAP 98.9876 = 135.672 kPa → raw 68; MAT 64.2776 °C → raw 104 | `18FEF600#FF4468FFFFFFFFFF` |
| AMB | BAP 98.9876 kPa → raw round(197.975) = 198 | `18FEF500#C6FFFFFFFFFFFFFF` |
| EFL/P2 | rail 159.9341 MPa → raw round(40943.1) = 40943 = 0x9FEF | `18FEDB00#FFFFEF9FFFFFFFFF` |
| LFE | 20 kg/h at 853 kg/m³ = 23.4467 L/h → raw 469 = 0x01D5 | `18FEF200#D501FFFFFFFFFFFF` |
| VEP1 | 13.9990 V → raw round(279.98) = 280 = 0x0118 | `18FEF700#FFFFFFFF1801FFFF` |
| HOURS (answer) | 1234.5 h → 24690 = 0x6072; 150 000 krev = 0x0249F0 | `18FEE500#72600000F0490200` |
| Clamp | coolant 215 °C → raw 255 → clamped 250 (210 °C), state 1 | byte 1 `FA` |
| Address Claimed | NAME of 7.1 | `18EEFF00#0100000000000000` |

### 7.5 Requests and acknowledgements (J13)

- Request (PGN 59904, PF 234, three data bytes, the requested PGN least significant byte first)
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596]: processed in the J1939 task of the
  delivery tick; the answer is released in that tick.
- Supported PGNs: every group of Section 7.2, DM2, DM3, DM11, 60928. A PDU2 answer is sent with its own
  identifier (global); a multi-packet answer goes by BAM for a global request and by RTS/CTS to the
  requester for a destination-specific one (Section 7.7).
- Unsupported PGN in a destination-specific request: NACK, PGN 59392, PS = requester, control byte 1,
  byte 2 group function `FF`, bytes 3–5 `FF`, bytes 6–8 the requested PGN
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.595]. Unsupported global request: no
  answer [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596].
- No rate limiting: requests beyond 2–3 per second (the recommended maximum
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596]) are answered and logged.

Examples, tool at source F9:

| Request | Frame in | Answer |
|---|---|---|
| Engine hours, to engine | `18EA00F9#E5FE00` | `18FEE500#…` |
| Engine hours, global | `18EAFFF9#E5FE00` | `18FEE500#…` |
| VIN (65260), to engine | `18EA00F9#ECFE00` | `18E8F900#01FFFFFFFFECFE00` (NACK) |
| VIN, global | `18EAFFF9#ECFE00` | none |
| Address claimed, global | `18EAFFF9#00EE00` | `18EEFF00#0100000000000000` |

### 7.6 Diagnostic messages (J11)

DM1 every second at the phase of 7.2, content taken from the fault manager at release:

- Byte 1 lamps: bits 8–7 MIL `11`, 6–5 red stop lamp, 4–3 amber warning lamp, 2–1 protect `11`;
  byte 2 flash `FF` [src:nmfta-2022-heavy-vehicle-networking-j1939 p.69]. Lamp byte: `C3` none, `C7`
  amber, `D3` red, `D7` both.
- Each DTC four bytes, conversion method 0 (SPN version 4): SPN bits 1–8, bits 9–16, then bits 17–19 in
  bits 8–6 with FMI in bits 5–1, then CM in bit 8 and OC in bits 7–1
  [src:nmfta-2022-heavy-vehicle-networking-j1939 p.71] [src:cattron-9m02-9252-dynagen-j1939-reference p.9].
- No active code: `C3 FF 00 00 00 00 FF FF` (the "no DTC" pattern of
  [src:nmfta-2022-heavy-vehicle-networking-j1939 p.68] with this engine's lamp bits).
- One code: 6 bytes padded with `FF FF` to one frame. Two or more: BAM (Section 7.7).
- Order: active codes by activation time, oldest first; ties by SPN then FMI.
- No transmission on change of state between the 1 s releases (not stated publicly, datalink reference
  Section 7).

DM2 (65227): the same layout over `PreviouslyActive` codes, sent on request; lamps as DM1. DM3 (65228)
on request: clear previously active codes, answer ACK (control byte 0) to a destination-specific request
[src:microcontrol-j1939-stack-diag-api]. DM11 (65235) on request: clear active codes (they re-mature if
the condition persists), ACK. Both are services clients test; the published behaviour differs between
stacks ([datalink](../references/datalink.md), Section 2.7), and the ACK choice is J13.

| DTC | SPN | FMI | OC | Bytes |
|---|---|---|---|---|
| Coolant out of range high | 110 | 3 | 1 | `6E 00 03 01` |
| Oil pressure moderately low | 100 | 18 | 1 | `64 00 12 01` |
| Rail out of range high (NMFTA decoded example) | 157 | 3 | 1 | `9D 00 03 01` |
| Approaching shutdown | 1109 | 31 | 1 | `55 04 1F 01` |
| Supply #1 low, second occurrence | 3509 | 4 | 2 | `B5 0D 04 02` |
| Deere machine function code (M5 injection; SPN 524037 [src:deere-ctm502-level16-hpcr-2015 p.305]) | 524037 | 31 | 1 | `05 FF FF 01` |

DM1 frames: `18FECA00#C3FF00000000FFFF` (none), `18FECA00#C7FF6E000301FFFF` (110.03, amber). The last row
of the table looks like padding in its middle bytes; it is the protocol edge case for client parsers.

### 7.7 Transport protocol (J12)

- **BAM**, for DM1 with two or more codes and the engine configuration: TP.CM `20` with total size (2
  bytes), packet count, `FF`, PGN (3 bytes), to 255; TP.DT with sequence 1…n and 7 data bytes, the last
  padded with `FF` [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597]; priority 7. First TP.DT 50 ms
  after the TP.CM, then 50 ms apart: the lower end of DDEC IV's 50–200 ms
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597] and python-can-j1939's interval
  [src:python-can-j1939-software].
- **One session per source and destination at a time.** TP.DT frames carry only a sequence number, so a
  receiver can associate them only by source and destination; a second BAM waits until the first ends.
  The DM1 BAM releases at its schedule if the bus session is free, otherwise right after the current
  session's last packet.
- **RTS/CTS** for multi-packet answers to destination-specific requests: RTS `10`, size, count, byte 5
  `FF`, PGN; the requester's CTS `11` (packets allowed, next sequence); TP.DT to the requester;
  end-of-message acknowledge `13` from the requester
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.598]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.599]. Timeouts T1 750 ms, T2 1250 ms,
  T3 1250 ms, T4 1050 ms, Tr 200 ms; abort `FF` with reason 3 on timeout
  [src:python-can-j1939-software]. Incoming RTS is ignored, as on DDEC IV
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597] (the engine receives no multi-packet
  data).

DM1 with 110.03 and 100.18 (10 bytes, 2 packets):

```
1CECFF00#200A0002FFCAFE00
1CEBFF00#01C7FF6E00030164
1CEBFF00#02001201FFFFFFFF
```

Engine configuration (28 bytes, 4 packets, no padding):

```
1CECFF00#201C0004FFE3FE00
1CEBFF00#010019FFFFFFFFFF
1CEBFF00#02FFFFFFFFFFFFFF
1CEBFF00#03FF004BFFFFE001
1CEBFF00#04FFFFFFFFFFFFFF
```

DM2 with two codes to a tool at F9 (destination-specific request):

```
18EA00F9#CBFE00            tool: request DM2
1CECF900#100A0002FFCBFE00  engine: RTS
1CEC00F9#110201FFFFCBFE00 tool: CTS, 2 packets from sequence 1
1CEBF900#01…               engine: TP.DT 1, 2
1CEC00F9#130A0002FFCBFE00  tool: end of message acknowledge
```

### 7.8 Timing model (J14, J15)

**Release schedule.** Periodic group `i` with period `P_i` and phase `φ_i` is released at
`t = 0.250 s + φ_i + n P_i` (integer ticks; `n` = 0, 1, …). With jitter enabled, the release of instance
`n` moves later by `δ_n ∈ {0, …, J}` ticks, uniform, drawn from stream `j1939.<pgn>.jitter` with counter
`n` (not the tick): jitter never accumulates into drift and is identical across runs with the same seed.
Default `J` = 0 (no public source gives an engine's jitter); scenarios set it for client tests.

**Bus.** One simulated CAN bus at 250 kbit/s, bit time 4000 ns. Each extended data frame occupies
`64 + 8N + s` bits [src:motorola-bcanpsv2-can-2-0-protocol-standard p.98], where `s` is the number of
stuff bits inserted after five equal bits from start of frame through the CRC sequence
[src:motorola-bcanpsv2-can-2-0-protocol-standard p.99], computed from the actual identifier, data and
CRC-15 (generator 0x4599 [src:motorola-bcanpsv2-can-2-0-protocol-standard p.88]); then 3 bits of
intermission before the next start of frame [src:motorola-bcanpsv2-can-2-0-protocol-standard p.94].
Frames waiting at the same time go in ascending identifier order, the lowest identifier winning
arbitration [src:motorola-bcanpsv2-can-2-0-protocol-standard p.242]. A frame starts at
`max(release, end of previous frame + 3 bits)`; its timestamp is the end of its end-of-frame field. No
errors or retransmissions unless injected (M5). Frame durations of the worked examples:

| Frame | Stuff bits | Bits | Duration (µs) |
|---|---|---|---|
| `0CF00400#F1D2D2E02EFFFFFF` | 9 | 137 | 548 |
| `18FEEE00#8250FFFFFFFFFFFF` | 15 | 143 | 572 |
| `18FECA00#C3FF00000000FFFF` | 14 | 142 | 568 |
| `18EEFF00#0100000000000000` | 17 | 145 | 580 |
| `1CECFF00#200A0002FFCAFE00` | 12 | 140 | 560 |
| `18EA00F9#E5FE00` (3 bytes) | 6 | 94 | 376 |

**Timestamps.** Integer nanoseconds from the integer tick and bit counts; with a 4 µs bit time every
timestamp is a whole number of microseconds, so the six-decimal candump format is exact. The first lines
of every Engine 1 capture:

```
(0000000000.000580) esim0 18EEFF00#0100000000000000
(0000000000.250xxx) esim0 0CF00400#<EEC1 data>
(0000000000.255xxx) esim0 0CF00300#<EEC2 data>
```

The fractional microseconds are the frame durations, which depend on the data through the stuff bits
(548 µs for the EEC1 frame of 7.4, 568 µs for the EEC2 frame). Test DL12 fixes the data by scenario and
checks these lines byte for byte.

### 7.9 Datalink fault hooks (for M5)

Per group: drop instances (probability or window), stop broadcast, freeze payload (repeat last), delay,
corrupt a byte, wrong scaling (encoder uses another resolution), stale timestamp; transport: drop or
reorder TP.DT, wrong size in TP.CM, abort; network: competing address claim with a given NAME, change of
the engine's source address, bus-off of the engine. M4 implements stop, drop and the competing claim,
which the client tests need.

## 8. J1587/J1708 and the other engines (structure)

### 8.1 Series 60 DDEC IV

J1939 groups with printed rates, lengths and priorities, no DM1 on J1939; faults on J1587 PID 194 and
flash codes ([datalink](../references/datalink.md), Sections 1, 4.1–4.3). The DDEC IV node reuses the
J1939 crate with the printed table (no assumptions on rates) and adds a J1587 node: MID 128, the PIDs and
update rates of Section 4.3 of the reference, PID 194 diagnostics, PID 192 sectioning, PID 0 and PID 128
requests [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527]
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.530]
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548]
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549]. Sensor thresholds are the printed
5 % and 95 % limits [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.252].

### 8.2 DT 466 EPA04

CAN 1 public J1939 (no published list), ATA J1708/J1587 for diagnostics, CAN 2 private between ECM, IDM
and EGR drive module [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.65]
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.352]
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.49]. CAN 2 is internal to the controller
model (the IDM and EGR module are part of it); an optional second `vcan` exposes it for M5 fault
injection. Sensor transfer tables are printed [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.401]
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.510], so its chains need no Q1-type
assumption.

### 8.3 J1708 link on a pseudo-terminal

ADR 0003 puts J1708 on a pseudo-terminal. The simulator owns the master side; clients open the slave
as a serial port. Timing on the simulation clock: 9600 bit/s, 10-bit characters (1.0417 ms each), at most
two bit times between characters of a message, idle after 10 bit times, priority delay `2 P` bit times,
21-character messages with the two's-complement checksum ([datalink](../references/datalink.md),
Section 3.1). A pty carries bytes, not timing; the writer paces characters in real-time mode, and the
capture `j1708.log` records each message with the simulation time of its first character, one line per
message as hex bytes (`(t) j1708 80C2036EA301A9`).

### 8.4 J1587 encoding example

PID 194 with coolant out of range high, active, standard code, occurrence count 1, from MID 128:
`a` = 110 (`6E`); `b` = FMI 3 in bits 1–4, bit 5 = 0 (a PID), bit 6 = 1 (standard), bit 7 = 0 (active),
bit 8 = 1 (count follows) = `A3`; `c` = `01`; `n` = 3. Message `80 C2 03 6E A3 01` with checksum
`A9` (0x80 + 0xC2 + 0x03 + 0x6E + 0xA3 + 0x01 = 0x257; 0x257 + 0xA9 = 0x300), the PID 194 layout of
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549].

## 9. Live bus

### 9.1 SocketCAN

`vcan` offers a virtual local CAN interface, created and removed with `ip(8)`:
`ip link add dev vcan0 type vcan`, `ip link set up vcan0` [src:kernel-docs-networking-can]. Creating it
needs network administration rights; the simulator only opens an existing interface. Frames written
by one socket are looped back to the other sockets on the interface by default, and to the writer only
with `CAN_RAW_RECV_OWN_MSGS` [src:kernel-docs-networking-can], which the simulator leaves off, so it never
receives its own frames. `vcan` has no bit timing: frames arrive at the other sockets as soon as they are
written, so the timing a client sees is the pacer's (9.2), and bus occupancy exists only in the
simulated bus model. The simulator uses the `socketcan` crate for raw sockets
[src:socketcan-rs-software]; the workspace keeps `unsafe_code = "forbid"`.

### 9.2 Real-time pacing at the I/O boundary

- Before tick `k` executes, the run loop waits until wall time ≥ `T0 + k Δt` (absolute deadlines from the
  integer tick; no accumulated sleep). The simulation never runs ahead of wall time, so a received frame
  is always delivered at the first tick that starts after its arrival.
- A receive thread reads the socket, stamps each frame with its arrival offset from `T0` (kernel receive
  timestamp), and queues it; step 4 of the tick delivers everything that arrived before the tick began.
- An output thread holds each transmitted frame until wall time ≥ `T0 + t_end` (its simulated end time),
  then writes it. Within a tick, frames keep their simulated spacing.
- Lateness (tick start or frame write after its deadline) is measured; each excursion beyond 1 ms is an
  `rt_lateness` event, and the run summary reports p50, p99 and maximum. The simulation does not skip
  or compress ticks when late; it never changes results, only the wall-clock timing clients observe.
- **Waiting on a general-purpose kernel** (M9). A sleeping thread is woken by the kernel timer and then
  waits for a CPU; under ordinary background load that occasionally takes longer than a tick. Both waits
  (tick start and frame write) therefore sleep until 300 µs before the deadline and spin on the monotonic
  clock for the rest (`esim_bus::wait_until`): a late wake-up inside that margin costs nothing, and the
  thread holds a CPU for at most the margin per deadline, which keeps it a light task on wake-up. The
  simulator does not request real-time scheduling; where the process may use it (a nonzero
  `RLIMIT_RTPRIO` or `CAP_SYS_NICE`) the run can be started under `chrt --fifo`, with no change to the
  waits or the results ([live bus](../live-bus.md)).
- **Receive journal.** Every received frame goes to `rx.log` in candump format with the delivery tick's
  time as timestamp (`(tick·Δt)`). An as-fast-as-possible run given `rx.log` delivers the same frames at
  the same ticks and reproduces `bus.log` byte for byte.

### 9.3 As-fast-as-possible runs and the capture

Without a live interface the loop runs without waiting; inputs come from the scenario's scripted frames
(`[[bus_input]]`) or a journal. Every mode writes `bus.log`: all frames on the simulated bus, the
engine's and the received ones (at their delivery time), in time order, ties by identifier. Line format
of candump's log mode, `(%010llu.%06llu) <interface> <id>#<data>` with the 29-bit identifier as 8
uppercase hex digits and data as uppercase hex pairs without separators
[src:linux-can-can-utils-software]. The interface field is the logical name `esim0` in every mode, so
real-time and as-fast-as-possible captures compare byte for byte; replay onto `vcan0` maps it:
`canplayer -I bus.log vcan0=esim0`. Timestamps are simulation seconds from 0, which canplayer accepts
(it requires 6 or 9 decimal places) [src:linux-can-can-utils-software].

### 9.4 How client tools connect

| Tool | Licence | Use |
|---|---|---|
| can-utils `candump -l vcan0`, `candump -L vcan0` | GPL-2.0-only OR BSD-3-Clause (candump, lib), GPL-2.0-only (J1939 tools) [src:linux-can-can-utils-software] | record the live bus; kernel timestamps for the live timing check |
| `canplayer -I bus.log vcan0=esim0` | same | replay a capture to read-only clients |
| `canbusload vcan0@250000` | same | bus load against Section 7.2 |
| `j1939spy`, `j1939acd`, `j1939cat`, `testj1939` | GPL-2.0-only | kernel J1939 view: reassembled BAM payloads, address claim, requests |
| python-can, `can.Bus(interface='socketcan', channel='vcan0')` | LGPL-3.0 [src:python-can-software] | scripted clients, M5 harness |
| Python standard library `socket.AF_CAN` with `CAN_RAW` or `CAN_J1939` | PSF [src:python-docs-socket-module] | the sample client (raw); kernel transport cross-check (J1939) |
| pretty_j1939 (`pretty_j1939 --candata bus.log`, `pretty_j1939 viewer -i vcan0`) | Apache-2.0 [src:pretty-j1939-software] | independent decoder |
| python-can-j1939 | MIT [src:python-can-j1939-software] | third-party J1939 stack for address-claim and transport interplay |
| Wireshark J1939 dissector | GPL-2.0-or-later [src:wireshark-packet-j1939-dissector] | visual inspection |

External GPL tools run as separate programs against the bus or the capture; no GPL code is linked into
the simulator or the project's Python packages.

## 10. Conformance: decoder round trip, timing, determinism

### 10.1 Decoder and independence

The encoder must be checked by code that shares nothing with it ([pitfalls](../pitfalls.md), "Verifying
the datalink with the encoder's own code").

- **pretty_j1939** (Apache-2.0) decodes candump logs, reassembles BAM and RTS/CTS, decodes DM1/DM2 and
  renders error and not-available values as "Error" and "N/A" when asked to include them
  [src:pretty-j1939-software]. It is used as a library: `get_describer(da_json=…, include_na=True)` on each
  line of `bus.log`.
- **Its database.** The bundled `J1939db.json` carries 11 SPNs, each tagged with origin and licence
  [src:pretty-j1939-software]. The test database `tools/conformance/data/deere-j1939db.json` is written by
  hand in pretty_j1939's JSON format from the cited layout tables (DDEC IV pages, the Cattron table,
  Scania), not generated from the encoder's TOML: the bundled entries are copied unchanged for SPNs 100,
  110, 174, 175, 190, 513, 1214 and 2848; the others are added from the cited pages. The bundled entry
  for SPN 168 places it at start bit 16 (bytes 3–4), against bytes 5–6 in DDEC IV
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.583] and the genset controller's table
  [src:cattron-9m02-9252-dynagen-j1939-reference p.23]; the test database follows the two printed
  layouts, and test RT3 shows that the bundled entry decodes VEP1 wrongly (the kind of shared error the
  independent path exists to catch).
- **Kernel J1939 stack** (in mainline) [src:kernel-docs-networking-j1939]: a second, independent transport
  and address-claim implementation, used live on `vcan`.

### 10.2 Round trip

Run the scenario `m4-roundtrip` (120 s: warm idle, throttle ramps 0→100→0 %, dynamometer load steps,
coolant sensor open circuit from 40 to 60 s, oil pressure below the moderately-low table from 80 to 95 s by
an injected oil-pressure location offset, scripted requests for HOURS, DM2, an unsupported PGN and
address claim). Then, for every row of `datalink_spn.parquet`, find the decoded value of the same group
instance in pretty_j1939's output (matched by order of appearance of PGN and source in `bus.log`) and
require:

- valid and not clamped: `|decoded − value| ≤ r/2 (1 + 10⁻⁹)`;
- clamped: `decoded` equals the range end;
- error: pretty_j1939 reports "Error"; not available: "N/A";
- DM1/DM2: the decoded list of (SPN, FMI, OC) equals the fault manager's list at release, lamps equal;
- reassembled multi-packet payloads equal `payload` byte for byte;
- every frame in `bus.log` decodes without a pretty_j1939 parse error, and every group in
  `datalink_pg.parquet` appears exactly once.

### 10.3 Timing conformance

On the simulation clock (as-fast-as-possible run, jitter off), from `bus.log` and `datalink_pg.parquet`:

- first frame: Address Claimed ending at 580 µs; no other frame before 0.250 s;
- for each periodic group, release times exactly `0.250 + φ + nP` (from `t_release_s`), instance count over
  the run `floor((T − 0.250 − φ)/P) + 1`, and frame end − release ≤ 2 ms (queueing behind at most the
  frames released in the same tick plus one frame in progress);
- intervals between successive end times of a group within `P ± 2 ms`;
- BAM: TP.DT spacing exactly 50 ms between releases, at most one BAM session open at a time;
- answers to requests released in the delivery tick.

Live (real-time run on `vcan0` recorded with `candump -l` in parallel): the frame sequence (identifiers
and data, ignoring timestamps) equals `bus.log` minus the received frames; EEC1 intervals measured with
kernel receive timestamps have `|Δt − 20 ms|` ≤ 2 ms at the 99th percentile and ≤ 10 ms maximum; the run's
lateness p99 ≤ 1 ms. These are the acceptance limits for the live check; a failure reports the lateness
statistics with the run.

### 10.4 Determinism

- Two as-fast-as-possible runs of a 60 s scenario: `bus.log`, all Parquet logs identical (SHA-256).
- Real-time run with no client input versus as-fast-as-possible run: identical `bus.log`.
- Real-time run with a live client sending requests, then an as-fast-as-possible run with its `rx.log`:
  identical `bus.log` and logs.
- Adding an unrelated noisy channel or enabling jitter on one group leaves every other channel's
  measured values and every other group's timing unchanged.

## 11. Sample client and seeded bugs

### 11.1 Design

`tools/busclient`, package `esim_busclient`, command `esim-busclient`, Python standard library only:
`socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)` bound to the interface
[src:python-docs-socket-module], or a candump file with `--file` for deterministic scoring. About 500
lines: frame parsing, J1939 identifier split, a table of the groups of Section 7.2 (its own
transcription, not imported from the conformance database), BAM and RTS/CTS reassembly, DM1/DM2 parsing,
address-claim tracking, requests.

Behaviour of the correct client:

- Claims address F9 (off-board diagnostic tool [src:nmfta-2022-heavy-vehicle-networking-j1939 p.65]) with
  an arbitrary-address-capable NAME, sends a Request for Address Claimed, and tracks which NAME holds each
  address; the engine is the node whose NAME has function 0, wherever it claims.
- Decodes every received group of the engine; a value is `stale` when no instance has arrived for
  3 × its period; error and not-available become `error` and `na`.
- Keeps the active DTC list and lamps from the latest complete DM1 (single frame or BAM); a DM1 with
  only the no-DTC pattern empties the list, and so does the client's own rule: a list not repeated
  for three DM1 periods (three missed one-second periods) has ended. The engine sends no DM1 at the
  heal of its last fault (J20), so a client that waited for an all-clear DM1 would keep a healed
  fault forever.
- BAM: one reassembly per source, keyed by announced PGN and size; sequence numbers checked; T1 750 ms
  timeout; payload truncated to the announced size.
- Requests HOURS every 10 s and DM2 on start, never more than 2 requests per second.
- Output: JSON lines on stdout, one per decoded parameter change and per DTC-list change:
  `{"t": 12.345, "sa": 0, "spn": 110, "value": 90.0, "unit": "degC", "status": "ok"}`,
  `{"t": 41.037, "dm1": [[110, 3, 1]], "lamps": {"awl": 1, "rsl": 0}}`, with `t` the frame timestamp.

### 11.2 Seeded bugs (for M5)

Selected with `--bug <name>`; each is a plausible silent failure, and each has a scenario in which its
output departs from the truth and from the datalink log in a way the M5 scorer must detect.

| Bug | Wrong behaviour | Exposing scenario | Detectable discrepancy |
|---|---|---|---|
| `stale` | never marks values stale | M4 hook "stop broadcast" on ET1 at 30 s | client keeps reporting the last coolant value as `ok` while the truth coolant temperature rises |
| `scaling` | SPN 190 decoded at 0.25 rpm/bit (the J1587 PID 190 resolution [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547]) | any run | engine speed reported at twice the value |
| `offset` | SPN 110 decoded without the −40 °C offset | any run | coolant 40 K high |
| `dm1_clear` | ignores single-frame DM1 without codes and never ends a list that is no longer repeated | coolant open circuit healed at 60 s | 110.03 still reported active after the engine's DM1 is clear or silent |
| `bam_len` | reassembles packet count × 7 bytes instead of the announced size | two active codes (10 bytes) | a phantom code SPN 524287 FMI 31 OC 127 from the `FF` padding |
| `bam_seq` | appends TP.DT in arrival order, ignoring sequence numbers | M5 transport fault: one TP.DT of a DM1 BAM dropped | wrong codes, no error reported |
| `address` | assumes the engine is source 0 and ignores address claims | scenario with the engine at source 1, or a competing claim that makes the engine Cannot-Claim | no data or another node's data reported as the engine's, no error |
| `error_value` | decodes 0xFE as a number | coolant open circuit | coolant 214 °C reported as `ok` |

### 11.3 Scoring hooks

The client's JSON lines, `bus.log`, `datalink_spn.parquet` and the truth log share the simulation time
(`--file` mode) or are aligned through `rx.log` and kernel timestamps (live mode). The M5 scorer compares
each reported value to the datalink value of the instance it came from (decoder correctness) and to the
truth at that time (end-to-end), and each DTC list to the fault manager's. M4 provides the scenarios and the
expected discrepancy per bug (CL tests).

## 12. Rust/Python split and API sketch

### 12.1 Crates and files

| Crate / package | Content | Depends on |
|---|---|---|
| `crates/esim-rng` | Philox4x32-10, stream ids, uniform and normal draws | `sha2` |
| `crates/esim-sensor` | channel table, stages, faults, edge generator, `SensorBank`, `EcuInputs` | `esim-rng`, `esim-plant` (Walther), `libm` |
| `crates/esim-ecu` | input processing, engine state, diagnostics, fault manager, reactions, control (moved from `esim-bench::controller`), `EcuPublished` | `esim-sensor` (types only), `libm` |
| `crates/esim-j1939` | identifiers, SPN codec, layouts, DM1/DM2, TP sender and session rules, address claim, requests, schedule, bus model with bit stuffing, candump formatting | `esim-rng` |
| `crates/esim-bus` | SocketCAN I/O, pacer, receive journal | `socketcan` [src:socketcan-rs-software], `esim-j1939` |
| `crates/esim-log` | Parquet writers (truth, measured, events, datalink) with the plant assembly's settings [src:apache-parquet-file-format] | `parquet` |
| `crates/esim-run` | scenario parsing, the composed tick loop of Section 3.2, binary `esim-run` | all of the above, `esim-engine`, `esim-bench` |
| `crates/esim-bench` | unchanged role (models, points, calibration, dynamometer); `Bench` holds an `esim_ecu::Ecu` | `esim-ecu` |
| `tools/conformance` (`esim_conformance`) | round trip, timing, determinism tests; decoder database | pretty_j1939, pyarrow [src:apache-arrow-pyarrow-parquet-docs] |
| `tools/busclient` (`esim_busclient`) | sample client | standard library |

Data files:

| File | Written by | Content |
|---|---|---|
| `data/engines/deere-4045/model/deere-4045-hf285-t3.io.toml` | hand | channels, locations, transfer, supply and circuit by group name, ADC channel, SPN; digital inputs and trim options |
| `data/engines/deere-4045/model/deere-4045-hf285-t3.j1939.toml` | hand | message set: groups, period, phase, priority, length, parameters (SPN, byte, bits, layout reference), source of each value |
| `data/datalink/j1939-layouts.toml` | hand | protocol layouts per PGN and SPN (bytes, resolution, offset, unit), each with `source` and `page`; shared by all engines; a test checks the entries that DDEC IV facts cover (`datalink.j1939.signals`) against those facts |
| `data/engines/deere-4045/model/assumptions.toml` | hand | Q and J assumptions with value, range and basis |
| `…params.toml` | `esim-params build` | new groups `sensor.*`, `ecu.*`, `j1939.*` built from facts and assumptions, with provenance |
| `data/scenarios/deere-4045/m4-*.toml` | hand | M4 scenarios |

Scenario schema additions (TOML): `[run] seed, duration_s, mode = "afap" | "realtime"`;
`[bus] iface, capture = "bus.log", rx_journal, replay`; `[ecu] protection, source_address, name.*,
t_run_s`; `[aux] fuel_supply_t_k, ecu_t_k, battery_v, wif`; `[schedule]` piecewise-linear throttle lever
and dynamometer set points; `[[bus_input]] t_s, id, data`; `[[fault]] layer, hook, target, t_on_s, t_off_s,
params`; `[j1939] jitter_ticks`.

### 12.2 Rust API sketch

```rust
// esim-rng
pub struct Philox4x32 { key: [u32; 2] }
impl Philox4x32 {
    pub fn new(seed: u64) -> Self;
    /// Ten rounds on counter (tick, stream).
    pub fn block(&self, stream: u64, tick: u64) -> [u32; 4];
}
pub fn stream_id(consumer: &str) -> u64;            // first 8 bytes of SHA-256, little-endian
pub fn uniform(w_hi: u32, w_lo: u32) -> f64;         // (0, 1]
pub fn normal_pair(block: [u32; 4]) -> (f64, f64);   // Box–Muller

// esim-sensor
pub struct ChannelId(pub u16);
pub enum Transfer { Thermistor { table: Vec<(f64, f64)> /* (1/T, ln R) */ },
                    Ratiometric { p_min: f64, p_max: f64 },
                    Potentiometer { lo: f64, span: f64 }, Level { dry_v: f64, wet_v: f64 } }
pub struct Circuit { pub r_pull_up: Option<f64>, pub r_pull_down: Option<f64>,
                     pub r_series: f64, pub r_source: f64, pub supply: Option<u8> }
pub struct Chain { pub loc: LocationRef, pub tau_s: f64, pub transfer: Transfer,
                   pub circuit: Circuit, pub adc: u8, faults: ChainFaults, state: ChainState }
pub struct EcuInputs { pub counts: Vec<u16>, pub edges: [EdgeStream; 2], pub tick: u64 }
pub struct SensorBank { /* chains, supplies, aux models, edge generator, rng */ }
impl SensorBank {
    pub fn build(io: &IoSpec, plant: &Plant, params: &ParameterSet, seed: u64)
        -> Result<Self, SensorError>;
    /// Step 2 of the tick: sample truth at t_k, write inputs; no allocation.
    pub fn sample(&mut self, k: u64, truth: &TruthView<'_>, out: &mut EcuInputs);
    pub fn truth_row(&self, out: &mut Vec<f64>);     // loc, elem, xdcr, pin, sup, aux columns
    pub fn set_fault(&mut self, f: &FaultSpec, on: bool) -> Result<(), SensorError>;
}

// esim-ecu
pub enum Status { Valid, Substituted, Error, NotAvailable }
pub struct Published { pub value: f64, pub status: Status }
pub struct EcuPublished { pub q: Vec<Published>, pub active: Vec<Dtc>, pub previous: Vec<Dtc>,
                          pub lamps: Lamps, pub hours_s: f64, pub revolutions: f64 }
pub struct Dtc { pub spn: u32, pub fmi: u8, pub oc: u8, pub since_tick: u64 }
pub trait ControlUnit {
    /// Fast, diagnostic and slow tasks due at tick k; returns u_k (fuel kg per cylinder and cycle).
    fn tick(&mut self, k: u64, inputs: &EcuInputs, demand: &Demand) -> f64;
    fn published(&self) -> &EcuPublished;
    fn service(&mut self, req: DiagService) -> ServiceResult;   // DM3, DM11
    fn measured_row(&self, out: &mut Vec<f64>);
}
pub struct Ecu { /* channels, filters, speed, state, diagnostics, fault manager, control */ }
impl Ecu { pub fn build(spec: &EcuSpec) -> Result<Self, EcuError>; }
impl ControlUnit for Ecu { /* … */ }

// esim-j1939
pub struct CanFrame { pub id: u32, pub len: u8, pub data: [u8; 8] }
pub struct Layout { pub pgn: u32, pub len: u16, pub params: Vec<ParamLayout> }
pub struct ParamLayout { pub spn: u32, pub start_bit: u16, pub bits: u8,
                         pub resolution: f64, pub offset: f64, pub source: ValueRef }
pub fn encode(layout: &Layout, values: &[(f64, Status)], out: &mut [u8]) -> EncodeReport;
pub fn dtc_bytes(spn: u32, fmi: u8, oc: u8) -> [u8; 4];
pub struct Node { /* schedule, address-claim state, TP sessions, request queue */ }
impl Node {
    pub fn on_rx(&mut self, k: u64, f: &CanFrame, ecu: &mut dyn ControlUnit);
    pub fn on_tick(&mut self, k: u64, ecu: &dyn ControlUnit, q: &mut TxQueue);
}
pub struct BusModel { /* priority queue, t_free_ns */ }
impl BusModel {
    pub fn frame_bits(f: &CanFrame) -> u32;            // 64 + 8N + stuff bits
    pub fn advance(&mut self, until_ns: u64, sink: &mut dyn FnMut(&TimedFrame));
}
pub fn candump_line(t_ns: u64, iface: &str, f: &CanFrame, out: &mut String);

// esim-bus
pub struct LiveBus { /* socket, rx thread, pacer thread, journal */ }
impl LiveBus {
    pub fn open(iface: &str, t0: std::time::Instant, journal: &Path) -> Result<Self, BusError>;
    pub fn wait_tick(&mut self, k: u64, dt_ns: u64);    // absolute deadline
    pub fn drain_rx(&mut self, k: u64, out: &mut Vec<CanFrame>);
    pub fn send(&mut self, f: &TimedFrame);              // paced by the output thread
}
```

No allocation per tick after the first in `SensorBank::sample`, `Ecu::tick`, `Node::on_tick` and
`BusModel::advance` (the plant assembly's A17 extended to these crates); log rows go through
preallocated batches to the writer thread.

### 12.3 Python

Until the PyO3 module exists ([plant assembly](plant-assembly.md), Section 10), Python drives runs through
the binary: `esim-run --scenario <file> --out <dir> [--iface vcan0] [--realtime] [--replay rx.log]`,
which writes `truth.parquet`, `measured.parquet`, `events.parquet`, `datalink_pg.parquet`,
`datalink_spn.parquet`, `bus.log`, `rx.log` and `summary.json` (hashes, lateness statistics). The
conformance tests call it with `subprocess`, read Parquet with pyarrow, and decode with pretty_j1939.
When `esim.Simulation` lands it wraps the same runner; the files stay the interface for the scoring
harness. Live tests carry the pytest marker `vcan` and run only when `ESIM_VCAN` names an existing
interface.

## 13. Test plan

Rust tests in the crates named; Python tests in `tools/conformance/tests` and `tools/busclient/tests`.
Expected values computed from the definitions above.

### 13.1 Generator and sensor chain

| Id | Test | Expected |
|---|---|---|
| RN1 | Philox4x32-10 known answers [src:deshaw-random123-software] | counter 0, key 0 → `6627e8d5 e169c58d bc57ac4c 9b00dbd8`; all ones → `408f276d 41c83b0e a20bc7c6 6d5451fd`; counter `243f6a88 85a308d3 13198a2e 03707344`, key `a4093822 299f31d0` → `d16cfe09 94fdcceb 5001e420 24126ea1` |
| RN2 | Stream independence | draws of `sensor.ect.noise` at ticks 0–10⁴ identical with and without 20 other consumers (A14) |
| RN3 | Normal draws | mean and variance of 10⁶ draws within 4 standard errors of 0 and 1 |
| SC1 | Thermistor table exactness | `R(T)` equals every IT4 table entry to 1e-12 relative; inverse returns the table temperature to 1e-9 K |
| SC2 | Reference values (noise off) | the table of Section 4.4: counts exact; reported values to 1e-4 |
| SC3 | Limits | ECT pin 4.90 V ↔ −41.42 °C, 0.10 V ↔ 147.27 °C; MAT −41.70 °C and 154.45 °C |
| SC4 | Element lag | step 80 → 100 °C on `ect`: after 15 s the element is at 100 − 20 e⁻¹ = 92.642 °C to 1e-9 |
| SC5 | Wiring | open signal: `ect` pin 5.000 V → counts 4095 → 110.03 after 1 s; open `oil_p` signal → 0 V → 100.04; short to battery on `map` → clamp 5.3 V → counts 4095; supply #2 short to ground: `sup2` < 4.59 V → 3510.04, `oil_p` and `map` pins ≈ 0 V |
| SC6 | Intermittent | τ_on = τ_off = 0.1 s over 1000 s: open fraction 0.5 ± 0.02, mean dwell 0.1 ± 0.01 s |
| SC7 | Ratiometric correction | supply #2 at 4.80 V: oil reading at 400 kPa within one count of the 5.00 V reading |
| SC8 | Tooth edges | constant 1500 rpm: 42 edges per 40 ms revolution, measured speed 1500 rpm within 1 µs timer resolution (< 0.003 %); 30 missing-edge revolutions → 637.08 and pump-wheel speed |
| SC9 | Oil pressure model | 196.3 kPa at 800 rpm, 93 °C; 400.0 kPa at 2200 rpm, 105 °C; 586 kPa at 2200 rpm, 80 °C |
| SC10 | No allocation | `SensorBank::sample` over 10⁴ ticks under the counting allocator: 0 |

### 13.2 Controller

| Id | Test | Expected |
|---|---|---|
| EC1 | Maturation | coolant location steady at 113.5 °C from the start (settled chain, Section 4.3) with `t_run` = 200 s: 110.15, .16, .00 active at 1.00 s (100 diagnostic steps); OC 1; amber and red lamps |
| EC2 | Enable | the same with `t_run` = 60 s: nothing active until `t_run` = 180 s, then active 1 s later |
| EC3 | Healing and DM2 | coolant location then steps to 100 °C: each code turns `PreviouslyActive` 1 s after the processed coolant temperature falls below its threshold minus 2 K (the element lag sets when that happens); DM2 lists them with OC 1; a recurrence raises OC to 2 |
| EC4 | Substitution | 110.03 active: control uses 90 °C (`ect.used` = 363.15 K), ET1 byte 1 `FE` |
| EC5 | Derate ramp | 110.16 at full load 1500 rpm: `ecu.derate` reaches 0.20 after 24 s (50 %/min), fuel limit 0.8 `q_fl` |
| EC6 | Shutdown | `derate_shutdown`, 110.00 at t0: 1109.31 active at t0 + 1 s (maturation), fuel cut and 1110.31 at t0 + 31 s, speed below 300 rpm afterwards; with `derate` only, no shutdown |
| EC7 | Oil pressure table | at 1500 rpm the moderately-low threshold is 212 kPa, extremely-low 205 kPa; 210 kPa sets 100.18 only |
| EC8 | Throttle | lever 0 → 800 rpm set point, 1 → 2400 rpm; pin < 0.25 V → 91.04, throttle 0 % |
| EC9 | Overspeed | dynamometer motoring to 2700 rpm: 190.16 at 2640 rpm, fuel cut |
| EC10 | Separation | `cargo metadata`: `esim-ecu` depends on no plant crate |
| EC11 | M3 regression | the M3 duty-cycle assertions pass with the controller reading sensors |

### 13.3 Datalink encoding and protocol

| Id | Test | Expected |
|---|---|---|
| DL1 | Encoding | every row of Section 7.4 byte for byte |
| DL2 | Rounding and clamping | 90.4999 °C → 130; 90.5 °C → 131; −45 °C → 0 (clamped); 215 °C → 250 (clamped) |
| DL3 | Error and not available | 1, 2, 4-byte patterns `FE`, `00 FE`, `00 00 00 FE`; `FF`… |
| DL4 | DTC bytes | the table of Section 7.6 |
| DL5 | DM1 frames | no code, one code, two codes by BAM (Section 7.7 frames) |
| DL6 | Engine configuration BAM | the five frames of Section 7.7 |
| DL7 | NAME | encode 7.1 → `01 00 … 00`; decode the captured NAMEs `D0 6B 01 01 00 00 00 80` → identity 93136, manufacturer 8, function 0, industry group 0, arbitrary-address-capable 1, and `64 00 40 00 00 03 03 10` → identity 100, manufacturer 2, function 3, vehicle system 1, industry group 1 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.76] |
| DL8 | Requests | the frames of Section 7.5 |
| DL9 | Address claim | competing claim `18EEFF00` with NAME 0 (lower): engine sends `18EEFFFE#0100000000000000` and nothing else until a Request for Address Claimed, answered with Cannot Claim; competing NAME `FF…FF`: engine repeats its claim in the delivery tick |
| DL10 | RTS/CTS | the DM2 exchange of Section 7.7; no CTS within T3 → abort `FF` reason 3 |
| DL11 | Frame bits | the duration table of Section 7.8; for 10⁵ random frames `64 + 8N ≤ bits ≤ 64 + 8N + floor((54 + 8N − 1)/4)` |
| DL12 | candump format | first lines of Section 7.8 byte for byte |

### 13.4 Conformance, determinism, live

| Id | Test | Expected |
|---|---|---|
| RT1 | pretty_j1939 round trip (10.2) | zero mismatches over `m4-roundtrip` |
| RT2 | Kernel transport | on `vcan`, a `CAN_J1939` socket in promiscuous mode with broadcast enabled (constants from the kernel's `linux/can/j1939.h`, documented in [src:kernel-docs-networking-j1939]) receives every DM1 and engine-configuration payload equal to `payload`; `j1939spy` shows the engine's address claim |
| RT3 | Bundled database check | decoding VEP1 with the unmodified bundled `J1939db.json` gives a battery value from bytes 3–4 (not available, "N/A"), the test database the 14.00 V of `datalink_spn` |
| TT1 | Schedule (10.3) | all items exact |
| TT2 | Jitter | `jitter_ticks = 3` on ET1: releases at `φ + nP + δ_n`, `δ_n ∈ {0,1,2,3}` ms, no drift over 10⁴ instances, other groups unchanged |
| TT3 | Live timing (10.3) | limits of 10.3 |
| DT1–DT4 | Determinism (10.4) | identical hashes |
| LB1 | Live client | real-time `m4-roundtrip` on `vcan0` with the correct sample client: every reported value within the quantisation bound of the datalink value of its instance; coolant `error` from the first ET1 after 110.03 is active until the first ET1 after it heals; DM1 list changes within 1 s of the fault manager's activation, and empties after the heal by the client's own rule, within 3 s (plus 0.1 s) of the last DM1 before it (the engine sends none at the heal, J20); HOURS answers received; no client exceptions |
| CL1–CL8 | Seeded bugs | each bug of 11.2 in its exposing scenario (file mode) produces the stated discrepancy, and the correct client does not |

## 14. Assumptions

### 14.1 Sensors and controller (Q)

| Id | Assumption | Basis | Check |
|---|---|---|---|
| Q1 | Coolant and ECU temperature thermistors follow the IT4 ECT table, MAT the IT4 MAT table (tables of the sibling's parts); fuel temperature the pump maker's table, the IT4 fuel table as alternative | [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1982] [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1983] [src:denso-tg00400010e-hp3-l200-triton-service-manual-2005 p.17]; Level 16 prints none | sensitivity of trip temperatures and quantisation (4.4) |
| Q2 | `ln R` linear in `1/T` between points, end segments extended | exact at table points, monotone | SC1 |
| Q3 | Pull-up 2 kΩ (coolant, MAT, fuel, ECU) to the 5.000 V ADC reference, range 1–3 kΩ (2.49 kΩ before the assumption audit, then 1 kΩ and 750 Ω derived from the Interim Tier 4 controller) | the input resistance printed for the Level 16 controller's pins [src:deere-ctm502-level16-hpcr-2015 p.461] [src:deere-ctm502-level16-hpcr-2015 p.432] [src:deere-ctm502-level16-hpcr-2015 p.515] | SC2, SC3 |
| Q4 | Thermistor limits 0.10 V / 4.90 V | span of an NTC over −40…130 °C needs about 2400:1 in resistance; 0.25/4.75 V gives 361:1 | SC3 |
| Q5 | Pressure sensors linear 10–90 % of supply; ranges of 4.4; rail sensor 20–84 % of supply over 0–200 MPa | generic 3-wire sensor [src:bosch-motorsport-pss-10-datasheet p.1]; the rail maker's line [src:denso-tg00400010e-hp3-l200-triton-service-manual-2005 p.19] | SC2 |
| Q6 | Pressure and level limits 0.3 V / 4.5 V; rail 0.9 V / 4.89 V; throttle 5 % / 95 % of supply (0.25 V / 4.75 V before the assumption audit) | [src:deere-ctm502-level16-hpcr-2015 p.174] [src:deere-ctm220-level11-hpcr-2015 p.602] | SC5 |
| Q7 | 150 kΩ pull resistance: to ground on throttle, oil, MAP and water-in-fuel inputs, to the reference on rail pressure (100 kΩ pull-down everywhere before the audit) | [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1106] [src:deere-ctm114619-4045-it4-below-130kw-2015 p.724] | SC5 |
| Q8 | Time constants of 4.3 | 4.3 | ranges of 4.3 |
| Q9 | Circuit values of 4.5; input clamp −0.3…5.3 V | negligible against the pull resistors (≤ 0.01 % reading error) | SC5 |
| Q10 | 12-bit ADC, 5.000 V reference, floor quantisation, mid-code reconstruction; monitor dividers 1/2 and 1/8 | 0.2 K steps at the coolant thresholds against 1–3 K between thresholds; 10 bits gives 0.8 K | sensitivity: 10 bits |
| Q11 | Ratiometric correction by the measured supply | supplies are monitored inputs [src:deere-ctm502-level16-hpcr-2015 p.162] | SC7 |
| Q12 | Pin noise σ = 1 mV; unit tolerance off by default, datasheet tolerances when on | datasheet tolerances [src:bosch-motorsport-pss-10-datasheet p.1] [src:bosch-motorsport-ntc-m12-datasheet p.1]; no source for noise | 0–5 mV |
| Q13 | Input filters 0.5 s, 10 ms, 20 ms | short against the element lags; none published | EC1 timing unaffected beyond 0.5 s |
| Q14 | Crank wheel of 48 positions of 7.5°, 45 teeth (fact) and a gap of three, the gap ending at cylinder 1 top dead centre; pump wheel at half speed, 12 + 1; timer 1 µs; speed over one revolution | [src:deere-ctm502-level16-hpcr-2015 p.168] [src:deere-ctm114619-4045-it4-below-130kw-2015 p.526] | SC8 |
| Q15 | Oil pressure `min(586 kPa, K n ν(T))` | 4.2 | sensitivity of 100.18 margins at hot idle |
| Q16 | Rail pressure stand-in, set-point map and 0.1 s lag | engine document's rail assumption; K19 | M6/M7 rail model |
| Q17 | Scenario values for fuel and ECU temperature, battery, WIF levels 4.0/1.0 V, WIF debounce 10 s | 4.2, [src:deere-ctm502-level16-hpcr-2015 p.180] | — |
| Q18 | Task rates of 3.3 | control at the tick keeps M3 dynamics | EC11 |
| Q19 | Maturation 1 s and healing 1 s for all codes; hysteresis 2 K, 10 kPa, 1 % of speed; linear interpolation of the oil pressure tables | engine document's 1 s maturation; nothing printed | ×0.5, ×5 |
| Q20 | Cranking above 50 rpm; running at and stopped below 400 rpm (fact) | [src:deere-ctm502-level16-hpcr-2015 p.194] | — |
| Q21 | Overspeed 190.16 at 110 %, 190.00 at 115 % of fast idle (2640, 2760 rpm) | engine document; thresholds not printed [src:deere-ctm502-level16-hpcr-2015 p.529] | EC9 |
| Q22 | Warning → amber, STOP → red; MIL and protect lamp not available; no flashing | [src:deere-ctm502-level16-hpcr-2015 p.177] [src:scania-im-can-interface-issue10 p.81] | DL5 |
| Q23 | Derate by maximum over codes, 50 %/min both ways, as fuel limit | [src:deere-ctm502-level16-hpcr-2015 p.477] [src:deere-ctm502-level16-hpcr-2015 p.794] | EC5 |
| Q24 | Protection `derate` by default; shutdown sequence of 5.6 | three options [src:deere-ctm502-level16-hpcr-2015 p.177] | EC6 |
| Q25 | 174.03 default 40 °C | printed "xx° C" on p.513, 40 °C for 174.04 [src:deere-ctm502-level16-hpcr-2015 p.518] | — |
| Q26 | 108.02 and 100.31 thresholds (10 kPa, 50–115 kPa, 50 kPa, 2 s) | none printed | M5 |
| Q27 | 102.02: model MAP from the nominal plant's steady boost map over speed and fuel (class derived), 30 kPa for 5 s while speed and fuel change less than 2 %/s; alarm Warning | [src:deere-ctm502-level16-hpcr-2015 p.166]; threshold and alarm not printed | M5 pairs of 6.5 |
| Q28 | 157.10 and 157.17 not simulated | no rail dynamics or cranking | — |
| Q29 | 627.18 at 6.0 V | fact `ecu.cranking_voltage.min` (12 V) | — |
| Q30 | Throttle 20–80 % mapped to 0–100 %, self-calibration off, idle recovery; set point linear between low and fast idle | [src:deere-ctm502-level16-hpcr-2015 p.173] [src:deere-ctm502-level16-hpcr-2015 p.174] [src:deere-ctm502-level16-hpcr-2015 p.179] | EC8 |
| Q31 | Percent torques: `T_i,est = (q/q_fl)(T_fl(ω) + T_f(ω))`, `T_f` the nominal plant's motored friction with accessories at 100 °C oil (derived); SPN 92 = `q/q_fl` | Willans-line part load (engine document); J1939-71 definitions not public | RT1 against these definitions only |
| Q32 | Fuel density corrected with the measured fuel temperature, `ρ = ρ_ref / (1 + β (T_fuel − T_ref))`, `β` of K4 (a constant density before the assumption audit) | [src:deere-ctm502-level16-hpcr-2015 p.163] [src:chevron-diesel-fuels-technical-review-2007 p.40] | ±1 % |
| Q33 | Unpublished calibration tables (MAP model, friction estimate) derived from the nominal plant | a controller is calibrated on a nominal engine | degradation in M8 shows as estimate error |
| Q34 | Supply #1 rail; #2 oil, MAP, transfer pump; #3 throttle | [src:deere-ctm502-level16-hpcr-2015 p.180] [src:deere-ctm502-level16-hpcr-2015 p.814]; conflict p.807 | — |
| Q35 | Supplies 5.000 V behind 1 Ω, 100 mA limit | none printed | SC5 |

### 14.2 Datalink (J)

| Id | Assumption | Basis |
|---|---|---|
| J1 | 250 kbit/s | 7.1 |
| J2 | Source address 0, configurable | 7.1 |
| J3 | NAME fields of 7.1; manufacturer code 0 in the reference set, 33 (John Deere) in the audited Deere set | [src:isobus-net-manufacturer-codes p.1]; captured engine NAMEs |
| J4 | Message set and periods of 7.2; audited Deere set: EEC2 20 ms, total fuel used on request | Scania periods, DDEC IV and genset controller cross-check [src:deere-ag11-de10-engine-application-guidelines-2002 p.12] |
| J5 | Phases of 7.2; audited Deere set: the offsets measured on a Deere controller (Section 7) | no two groups in one tick |
| J6 | Priorities of 7.2; audited Deere set: DM1 and transport frames at 7 | DDEC IV and Scania defaults |
| J7 | SPN 102 as gauge boost MAP − BAP | J1587 PID 102 is "turbo boost pressure (gage)" on DDEC IV [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540]; the J1939 reference is not public ([datalink](../references/datalink.md), Section 7) |
| J8 | Percent torque definitions | Q31 |
| J9 | Torque mode mapping | Scania mode list [src:scania-im-can-interface-issue10 p.66] |
| J10 | Unlisted bytes and bits all ones | [src:scania-im-can-interface-issue10 p.8] |
| J11 | DM1 at 1 s; audited Deere set: only while a fault is active | [src:nmfta-2022-heavy-vehicle-networking-j1939 p.68] [src:deif-agc150-engine-communication p.82] |
| J12 | One TP session per source and destination; BAM spacing 50 ms; python-can-j1939 timeouts | 7.7 |
| J13 | Answer in the delivery tick (audited Deere set: on a 50 ms service cycle); NACK to the requester; ACK for DM3 and DM11; no rate limit | 7.5, 7.6; [src:deif-agc150-engine-communication p.82] |
| J14 | No jitter by default; seeded whole-tick jitter when enabled | none published |
| J15 | Ideal priority-ordered transmit queue, no bus errors | M5 injects errors |
| J16 | Claim at tick 0, broadcasts from 250 ms (audited Deere set: 3 ms), not arbitrary-address capable, lower NAME wins | 7.1 |
| J17 | Round half up on the raw scale; free bytes of the error pattern 0 | the raw scale is non-negative; error pattern defines only the first byte |
| J18 | Engine configuration with idle, high idle and reference torque only; audited Deere set: complete, with five points of the engine's own curve | [src:rohrer-2018-asabe-can-engine-torque-accuracy p.5] |
| J19 | HOURS on request only | DDEC IV [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.570]; Scania broadcasts it every second [src:scania-im-can-interface-issue10 p.80] |
| J20 | No DM1 when the last active fault heals (nominal); alternative: one DM1 without codes at once, scenario option `[j1939] dm1_all_clear` | assumed: no source covers the heal; the harsher alternative for clients is the nominal |

## 15. Open risks

- **Borrowed thermistor curves.** If a Level 16 table appears, Q1 is replaced; tests SC1–SC3 change,
  nothing else (the controller inverts whatever curve the sensor has).
- **Message set.** A Deere Level 16 PGN list would replace J4–J6; the encoder is table-driven, so only
  `j1939.toml` and the expected frames change. Clients tested against the assumed set may meet a
  different set on a real engine; the conformance tests check protocol behaviour, not Deere's choice.
- **Live timing** depends on the scheduler of the operating system running the test; the simulation
  never depends on it, and a failing live check is reported with its lateness statistics.
- **pretty_j1939 versions** may change rendering; the test pins the version and fails loudly on an
  unknown rendering instead of passing.
- **Oil pressure and rail stand-ins** shape when 100.18/100.01 and 1347.07 can occur; M5 scenarios that
  rely on them state the stand-in, and M8's lube model or M6/M7's rail model will move those margins.
- **Measurement lag in the loop.** Reading speed over a full revolution and MAP through a filter changes
  the M3 transients slightly (EC11); if a duty assertion fails, the cause is the lag, and the fix is a
  shorter speed window, not a looser assertion.
