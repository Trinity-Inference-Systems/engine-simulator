# Faults, scenarios and the scoring harness

Design of milestone M5 ([roadmap](../roadmap.md)): fault injection at every layer of Engine 1,
scenario files, and a scoring harness. Exit check: an isolability matrix of faults against
signals, and detection of the seeded bugs of the sample client. It serves two uses of the
[charter](../charter.md): telling a failing sensor from a failing engine, and testing client
software, including software that fails silently. It builds on the fault hooks, logs and seeded
bugs of the [sensors design](sensors-ecu-datalink.md) (Sections 4.9, 6.5, 7.9, 11) and on the
mechanisms of [degradation](../references/degradation.md).

`F*` are the assumptions of this design (Section 9). Every number a fault needs is in the
catalogue file `data/engines/deere-4045/model/deere-4045-hf285-t3.faults.toml` with its basis.

## 1. Decisions

| Item | Decision |
|---|---|
| Layers | Plant, sensor chain (every stage of the sensors design, Section 4.9), controller, datalink. |
| Plant hooks | Written between ticks, never inside one: restriction area factors, a cooler's fouling resistance, compressor and turbine efficiency factors, injector flow factor, coolant pump flow factor, thermostat offset and stuck lift, oil viscosity factor. |
| New plant edge | A normally closed restriction from the intake manifold to ambient (`cac_leak`), appended to every composed run from `<variant>.fault-edges.toml`; closed, it carries no flow, so the sound engine is unchanged. |
| Scenario format | The M4 scenario file; each `[[fault]]` gains an `id`, a `plant` layer, a linear `ramp_s` and the datalink fields `byte`, `mask`, `packet`. |
| Isolability | Paired runs: every fault at every operating point against a fault-free twin with the same seed (sensors design, 6.5). A signal's entry is the sign of the change where it exceeds four noise standard deviations or one quantisation step. |
| Harness | Rust runs the simulation (`esim-run`); Python (`tools/harness`, `esim_harness`) builds scenarios, runs them in parallel, computes the matrix and scores methods and clients. |

## 2. Layers and hooks

```mermaid
flowchart LR
  SCN[Scenario: faults, onset, ramp, cycle, seed] --> RUN[esim-run]
  RUN -->|before each plant step| PL[Plant hooks]
  RUN -->|at each tick boundary| SE[Sensor hooks]
  RUN --> EC[Controller hooks]
  RUN --> DL[Datalink hooks]
  RUN --> LOGS[(truth, measured, events, datalink, bus.log)]
  LOGS --> H[esim_harness: matrix, methods, clients]
```

The bench calls the composed hook before every plant step (`ControlHook::before_step`); plant
faults are written there, so a fault with onset `t_k` acts on the step from `t_k`. Sensor,
controller and datalink faults are applied at the tick boundary `t_k`. Every transition writes
a `fault_on` or `fault_off` event carrying the catalogue id, layer, target, hook and magnitude;
the truth log carries one flag column per fault.

## 3. Fault catalogue of Engine 1

### 3.1 Plant

| Fault | Hook | Range (matrix value) | Basis |
|---|---|---|---|
| Air filter restriction | `air_filter` area factor | 0.5–1 (0.5) | the sound area gives the 3 kPa test restriction [src:deere-4045hf285-performance-curve-86kw-2006 p.1]; 0.69 is the 6.25 kPa dirty-cleaner limit [src:deere-4045hf285-performance-curve-86kw-2006 p.2], 0.5 the 12 kPa top of the measured range [src:dziubak-2022-energies-air-filter-pressure-drop p.8-9] |
| Charge air leak | `cac_leak` area factor of 100 mm² | 0–1 (1) | the controller names boost leaks as the probable cause of 102.02 [src:deere-ctm502-level16-hpcr-2015 p.166]; area F2 |
| Charge air cooler fouling | hot-side fouling resistance (K/W) | 0–2.2e-3 (2.2e-3) | 30 % conductance loss, the EGR-cooler field loss [src:abarham-2011-deer-egr-cooler-thermophoretic-deposition p.4]; no charge-air-cooler data (F4) |
| Exhaust restriction | `exhaust` area factor | 0.5–1 (0.58) | 0.58 triples the 7.5 kPa installation maximum [src:deere-4045hf285-performance-curve-86kw-2006 p.2] (F3) |
| Turbine efficiency loss | turbine efficiency factor | 0.97–1 (0.97) | up to 3 % recovered by cleaning [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.29] |
| Compressor efficiency loss | compressor efficiency factor | 0.973–1 (0.973) | 2.7 % in severe cases [src:karamolegkou-2020-ntua-turbocharger-fouling-marine-diesel p.30] |
| Injector deposits / wear | injector flow factor `k_inj` | 0.90–1 (0.95) / 1–1.05 (1.05) | at least 5 % power lost in the deposit test [src:mcgilvery-imperial-diesel-injector-nozzle-deposits p.4]; wear F5 |
| Thermostat stuck open / closed | stuck lift 1 / 0 | — | the valve's two end states; sound it opens 82–95 °C [src:deere-4045hf285-performance-curve-86kw-2006 p.2] |
| Coolant pump wear | pump flow factor | 0.5–1 (0.5) | F6 |
| Oil viscosity loss | viscosity factor on `ν(T)` | 0.70–1 (0.77) | 15.6 cSt new [src:deere-plus-50-ii-product-specification-sheet p.1] to the 12 and 11 cSt limits [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.2] |

The viscosity factor acts on the friction model's viscosity correction, the turbocharger bearing
friction and the oil pressure stand-in (sensors design, Q15). The injector factor turns the
controller's command into the delivered fuel on the bench (cylinder design: `k_inj q_cmd`).

### 3.2 Sensor chain

One fault per stage at least: location (MAT sensor reading the compressor outlet), element
(MAT bias +15 K, four times the 3.4 K tolerance at 100 °C [src:bosch-motorsport-ntc-m12-datasheet p.1];
MAP gain 0.8; coolant drift 0.1 K/s; coolant stuck), transfer (MAT table on the coolant channel
[src:deere-ctm114619-4045-it4-below-130kw-2015 p.1982] [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1983]),
wiring (coolant open, 110.03 [src:deere-ctm502-level16-hpcr-2015 p.459]; oil pressure short to
ground, 100.04 [src:deere-ctm502-level16-hpcr-2015 p.412]; MAP series resistance 5 kΩ; MAP
intermittent), supply (supply #2 short to ground, 3510.04 [src:deere-ctm502-level16-hpcr-2015 p.818];
supply #1 0.3 V low, inside the 4.59 V limit [src:deere-ctm502-level16-hpcr-2015 p.810]), ADC
(MAP gain 0.98, MAP bit 7 stuck high), speed sensors (crank open, 637.08
[src:deere-ctm502-level16-hpcr-2015 p.603]; crank wheel slipped 10°, 637.07
[src:deere-ctm502-level16-hpcr-2015 p.598]).

### 3.3 Controller

`force` sets a code without a cause (spurious 1347.07); `suppress` keeps a diagnostic from
seeing its condition (102.02 disabled, a missed detection). An unknown code is an error of the
scenario, not a silent no-op.

### 3.4 Datalink

Per periodic group: `stop`, `drop` (probability), `freeze` (repeat the last payload and its SPN
rows), `corrupt` (XOR one byte; the SPN rows keep the encoder's input, the payload column the
bytes sent), `tp_drop` (one TP.DT of every BAM session not sent, logged as `tp_dt_dropped`).
Network: `competing_claim` (a lower NAME takes the engine's address) and `bus_off` (no
transmission or reception; schedules run on, a session in progress is lost; no new claim on
recovery).

## 4. Scenario file

```toml
[[fault]]
id = "charge_air_leak"      # catalogue id, carried into the event log
layer = "plant"             # plant | sensor | ecu | datalink
target = "cac_leak"         # component, channel, supply, wheel, SPN.FMI, PGN or node
hook = "area_factor"
value = 1.0                 # magnitude in the hook's unit
t_on_s = 5.0
t_off_s = 60.0              # optional; the value at onset is restored
ramp_s = 10.0               # optional linear ramp from the sound value
```

The operating cycle is the M4 `[start]` and `[schedule]`; the seed is `[run] seed`. Ramps apply
to plant hooks and to the sensor hooks with a numeric magnitude (offsets, gains, resistances,
supply offset, ADC gain and offset, noise); a ramp on any other hook, an end before the onset or
a negative ramp is rejected when the scenario is read.

## 5. Scoring harness

### 5.1 Diagnostic methods

A method reads the measured and datalink logs and returns decisions in time order: an alarm
flag and the set of catalogue faults it cannot tell apart. From the `fault_on` event the scorer
takes the injected fault and its onset and reports the detection time (first alarm at or after
the onset), false alarms (alarms raised before the onset, every alarm of a fault-free run), and
isolation (the injected fault among the final candidates; unique when alone). The reference
method is the controller's own diagnosis as a client sees it: the last delivered DM1, matched
against a fault dictionary of the codes each fault sets in the matrix runs. It is scored on a
separate campaign: other seed, faults ramped over 10 s where their hook ramps.

### 5.2 Client software

A client turns a capture into the sample client's JSON lines. The scorer compares:

- every logged instance of a parameter the client decodes with the client's latest report at
  that instance's end time: status (`ok`, `error`, `na`) and value (`raw · resolution + offset`
  of the logged raw value);
- silence: a parameter the engine sent but the client never reported;
- staleness: a parameter still `ok` three periods plus 0.1 s after its last instance;
- DTC lists: after every DM1 instance that reached the bus intact, the client's list and lamps
  equal it; every list the client reports equals the last intact instance (a session with a
  dropped TP.DT is not delivered).

Any finding flags the client. The clean client must pass every exposing scenario; each seeded
bug must be flagged in its own (sensors design, 11.2; `m5-bam-seq` adds the dropped TP.DT).

## 6. Isolability matrix

### 6.1 Operating points

Rated (2200 rpm, full load), peak torque region (1400 rpm, full load), part load (1500 rpm,
200 N·m under the governor) and low idle, warm, as in the catalogue file.

### 6.2 Signatures

Each fault is stepped on at 5 s at its matrix magnitude; runs end at 65 s; the signature window
is 45–65 s (40–60 s after onset, so a 15 s thermistor lag has settled to 7 %). For each measured
signal (coolant, fuel and manifold air temperature, MAP, oil and rail pressure, BAP, the three
supply monitors, speed, fuel command, derate) the bound is `max(4σ, floor)`, σ from the twin's
window, the floor one quantisation step. The entry is `+` or `−` when at least 80 % of the
window's samples exceed the bound with that sign, `~` when 20–80 % do. Further columns: the codes
that are active after the onset in one run but not the other; the groups whose frame count on
the bus changed; and the groups whose decoded values disagree with the controller's own values
at release by more than a resolution step plus noise (corruption, a frozen payload while values
move).

### 6.3 Isolability

Two faults are isolable at a point when at least one is detected and their rows differ in at
least one column; a pair is isolable when some point isolates it. Signs, not magnitudes, are
compared: a fault of unknown magnitude scales its signature. The pair the M4 design flags as
indistinguishable by the controller's own check is the charge air leak against MAP gain −20 %:
both set 102.02.

### 6.4 Truth residuals and combinations

For each analog channel the truth residual is the change of the processed value against the
twin minus the change of the true location passed through the sound chain's two lags. It is the
oracle discriminator of sensor versus engine faults (sensors design, 6.5). Faults silent alone at
a steady point (a suppressed diagnostic, a frozen payload, a dropped TP.DT) are paired with the
fault that exposes them.

### 6.5 What the assumption audit changed in the matrices

The assumption audit (the research of every assumed parameter and the recalibration that
followed) changed the matrices of all three engines; the reports give the rows.

- **Deere 4045HF285** ([report](../reports/audit-deere-4045.md), Section 10): 71 of 172 rows
  changed. 41 carry the new DM1 rule (DM1 only while a fault is active), so every fault that sets
  a code now shows DM1 in the bus-rate column. The fixed turbocharger without a wastegate changes
  the air-path faults at full load: at 2200 rpm the air filter restriction lowers the charge air
  temperature, the compressor efficiency fault lowers MAT and MAP, and at 1400 rpm the charge air
  leak no longer sets 102.2 and thinned oil no longer sets 100.18 (warm oil pressure about 11 kPa
  higher). The new input circuits remove the stuck ADC bit's effect on MAP at part load and leave a
  truth residual for the stuck coolant sensor; the measured message offsets make two faults show
  a bus-against-controller difference.
- **Series 60** ([report](../reports/audit-ddc-s60.md), Section 8): every single fault is still
  detected. The two pairs not isolable before (turbine against compressor efficiency; boost-sensor
  gain against its series resistance) are now isolable, because with the maker's turbocharger map
  the boost at low idle sits below the barometer.
- **DT 466** ([report](../reports/audit-navistar-dt466.md), Section 7): every fault detected; one
  pair is no longer isolable, air filter restriction against compressor efficiency. DTC 365 (EGR
  valve) is now set on the EGR drive module's flag.

## 7. Tests

| Test | Where | Expected |
|---|---|---|
| Form Z torque with a scaled efficiency | `esim-plant/tests/turbo.rs` T4 | power scales by `s_η,t`, torque stays `P/ω` |
| Stuck thermostat | `esim-plant/tests/thermal.rs` | stuck open: radiator duty more than doubles cold; stuck closed: less than half hot |
| Oil pressure with thinned oil | `esim-run/tests/chain.rs` SC9 | 300 kPa at the 400 kPa reference point with factor 0.75 |
| Datalink hooks | `esim-j1939/tests/datalink.rs` DL13–DL15 | TP.DT dropped and reported; frozen ET1 bytes and rows; one EEC1 bit flipped; bus-off silence and schedule resumption |
| Catalogue, DM1 decoding, method scorer | `tools/harness/tests` | catalogue consistent; worked DM1 frames; detection, false alarms, isolation |
| Seeded bugs | `tools/harness/tests` | every bug flagged in its exposing scenario; the clean client passes all |

## 8. Commands

`uv run esim-harness matrix --out DIR`, `clients --out DIR`, `methods --out DIR`: each writes
JSON and Markdown next to the runs, reusing runs whose scenario and binary are unchanged.

## 9. Assumptions

| Id | Assumption | Range |
|---|---|---|
| F2 | Charge air leak up to 100 mm² effective area (an 11 mm hole), discharge coefficient in the area | 0–100 mm² |
| F3 | Exhaust restriction up to four times the installation maximum drop | area factor 0.5–1 |
| F4 | Charge air cooler fouling as a hot-side resistance, up to 30 % conductance loss | 0–2.2e-3 K/W |
| F5 | Injector flow 0.90–1.05 of the command | — |
| F6 | Coolant pump flow down to half | 0.5–1 |
| F7 | Sensor-chain magnitudes without a datasheet bound (MAP span 0.8–1.2, drift ±0.1 K/s, 5 kΩ contact resistance, 2 s / 50 ms intermittent dwell, 2 % ADC gain) | as listed |
| F8 | Engine 3 actuator faults without a published magnitude: VGT vanes seized at the open stop (position 1), EGR valve seized half open (0.5), high-pressure oil pump at half its displacement (0.5), injection pressure regulator held at half duty (0.5) | positions and factors 0–1 |
