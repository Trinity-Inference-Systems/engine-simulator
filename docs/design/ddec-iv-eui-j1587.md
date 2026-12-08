# DDEC IV controller, unit injectors and the J1587 link (engine 2)

Engine 2, the Detroit Diesel Series 60 12.7 L DDEC IV (`ddc-s60-12.7-ddec4`), brings three
things engine 1 does not have: electronic unit injectors, a SAE J1708/J1587 datalink beside
J1939, and DDEC IV diagnostics with flash codes and J1587 PID 194 fault reporting instead of
J1939 DM1. This document is the design of those parts. The structure of the J1587 node and
the pseudo-terminal link was set out in the [sensors design](sensors-ecu-datalink.md),
Section 8; the protocol facts are in the [datalink reference](../references/datalink.md),
Sections 1, 3 and 4.1–4.3. The plant of engine 2 is engine 1's topology with six cylinders
(the [M7 report](../reports/m7-ddc-s60.md)).

Code: crate `esim-j1587` (protocol, node, bus timing, pseudo-terminal), crate `esim-ddec`
(controller, injectors, flash codes), and `esim-run`'s module `s60` (composed runs through
`esim-run`, with engine 1's scenario format and logs). Data:
`data/engines/ddc-s60/model/` holds the parameter set (group `ddec`), the code table
`ddc-s60-12.7-ddec4.codes.toml` and the message sets `ddc-s60-12.7-ddec4.j1587.toml` and
`ddc-s60-12.7-ddec4.j1939.toml`. Assumptions DQ1–DQ16 are in the engine's
`assumptions.toml`; Section 9 lists them.

## 1. Decisions

- One controller crate per controller family. DDEC IV shares no input processing, codes or
  reactions with engine 1's Level 16 controller (`esim-ecu`), so `esim-ddec` is its own
  crate; it reuses the sensor bank (`esim-sensor`), the control law
  (`esim_ecu::control::Controller`: full-load limit, smoke limit, governor) and the J1939
  node (`esim-j1939`) with DDEC IV's printed message table.
- The J1587 protocol lives in `esim-j1587`, independent of the controller, so engine 3's ATA
  link reuses it.
- DDEC IV sends no DM1 or DM2 on J1939: its manual lists none among the messages it sends,
  and its only J1939-73 message is Stop Start Broadcast
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.600]. Faults go out on
  PID 194 and the flash codes only.
- Everything the sources leave open is a labelled assumption with a range where it can
  move a result; none is fitted.

## 2. Unit injectors

The Series 60 injects with cam-driven electronic unit injectors whose spill valve the ECM
closes with a solenoid pulse; the fuel system facts say no more (`fuel.system`). The model
(`esim_ddec::eui`, DQ8):

- Delivery while the spill valve is closed, at a rate per crank angle (0.48 g/rad, about
  8.4 mg per degree: the premium 1650 lb-ft fuel of 253 mg takes 30 degrees). A
  cam-driven plunger's displacement rate is proportional to engine speed, so the delivery
  per crank angle does not depend on speed.
- The pulse the ECM commands for `q` at speed `ω` is `t = q / (r ω) + t_r,meas`, the
  measured solenoid response time added. The ECM measures each injector's response time at
  every injection; within the limits (0.5–2.5 ms, nominal 1.4 ms) the compensation is
  exact, beyond them it holds at the limit and the cylinder delivers `r ω (t − t_r)`.
- Response time long sets SID 1–6 FMI 0 (flash 61), short sets FMI 1 (flash 71), enabled
  with the oil at or above 30 °C (`ecu.dtc.61.enable_oil_temp.min`) and the engine running;
  no injection below 120 rpm (`ecu.injector_enable_speed.min`).
- The mean-value plant takes the mean delivered fuel over the six cylinders. A response-time
  fault inside the limits therefore leaves torque unchanged and sets no code; beyond them it
  sets the code and the cylinder loses `r ω (t_r − 2.5 ms)` of fuel.

The code list has no SID 4 FMI 0 (the extracted list skips it); the model implements the
codes the fact lists and no others.

## 3. Sensor chains and input processing

Channels, in ADC order: coolant (CTS), oil (OTS) and fuel (FTS) temperature thermistors, the
air temperature sensor (ATS) at the cooler outlet, turbo boost (TBS), oil pressure (OPS),
throttle position (TPS) and the battery monitor. The chains are `esim-sensor`'s (element lag,
transfer, wiring, supply, ADC), built from the `ddec` group.

- Thermistors (DQ1): DDEC IV prints no curve, only the fault thresholds: above 95 % (4.75 V)
  and below 5 % (0.25 V) of the sensor supply
  [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.252]. The model's NTC
  has a constant Beta and passes through 4.75 V at −40 °C and 0.25 V at 150 °C behind a
  2.49 kΩ pull-up (Beta 3058 K), so the valid range is −40 to 150 °C and an open or shorted
  thermistor lands outside it.
- Pressure sensors (DQ2): linear from 0.5 to 4.5 V; oil over 0–65 psi gauge (the J1587
  sensor range); boost over 0–50 psi gauge, wider than the J1587 PID 102 range because the
  wastegate is set at 31 psi [src:army-tm-9-2320-302-34-m915a3 p.400].
- Throttle: 0.5–4.5 V potentiometer (facts `sensor.accelerator_pedal.signal_range.*`).
- Oil gallery pressure is engine 1's stand-in `min(cap, K n ν(T_oil))` (DQ14) with the
  Series 60's 290 kPa idle minimum and 345 kPa rated pressure.
- Speed: the timing reference sensor gives 36 pulses per crankshaft revolution
  [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.30] (a fact since the
  assumption audit; it was assumption DQ9); the ECM takes speed from the last two
  edges, zero after 0.2 s without one. The synchronous reference pin passes 45 degrees before
  top dead centre of cylinder 1 [src:ddc-6se483-series-60-service-manual-2004 p.1008].

While a sensor is out of range the controller uses a substitute (DQ10): coolant and oil
90 °C, air 50 °C, fuel 40 °C, boost at the barometer, throttle 0.

## 4. Codes, protection and lamps

The code table (`ddc-s60-12.7-ddec4.codes.toml`, 29 codes) carries the J1587 PID or SID, the
FMI, the flash code and the text of the DDEC III/IV code list
[src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.122]
[src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.123]
[src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.124]
[src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.125]; a test checks every row
against the fact. Conditions:

| Condition | Codes | Threshold | Delay |
|---|---|---|---|
| Pin above 95 % / below 5 % | PID 91, 100, 102, 110, 172, 174, 175 FMI 3/4 (flash 14–36) | 4.75 / 0.25 V (facts) | 2 s (DQ3) |
| Coolant temperature high | PID 110 FMI 0 (flash 44) | 99 °C, top-tank maximum (DQ4) | 2 s (DQ4) |
| Oil temperature high | PID 175 FMI 0 (flash 44) | 113 °C, pan maximum (DQ4) | 2 s [src:ddc-6se483-series-60-service-manual-2004 p.997] |
| Oil pressure low | PID 100 FMI 1 (flash 45) | half the published minimum line (DQ4) | 7 s [src:ddc-6se483-series-60-service-manual-2004 p.995] |
| Overspeed | PID 190 FMI 0 (flash 85) | 2310 rpm, the one printed Series 60 setting, of an industrial group [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.688] (DQ16) | none |
| Injector response time long / short | SID 1–6 FMI 0/1 (flash 61/71) | 2.5 / 0.5 ms (DQ8) | 2 s |

The thermistor high-voltage codes are "logged only during warm engine operation"; the model
enables them while the other engine temperature reads above 60 °C (DQ6). A code becomes
active after its delay, counts an occurrence (up to 255), records the engine hours when first
and last active and its seconds active, and becomes inactive after 2 s without its condition
(DQ3); an inactive code stays logged until its count is cleared.

Engine protection monitors coolant temperature, oil temperature and oil pressure; the
options are Warning Only, Rampdown and Shutdown, and the countdown to the protective action
is 30 s from the Stop Engine Light
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.309]
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.310]. The model's default is
Rampdown to 40 % of the full-load fuel (DQ5); Shutdown cuts the fuel after 30 s and flashes
the SEL. The coolant level sensor is not modelled (the plant has no coolant level).

Lamps: both on for five seconds at the start of every ignition cycle; the CEL on while an
electronic fault is active; the SEL on while a potentially engine-damaging fault is active
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.201]
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.204]. Flash codes: with the
Diagnostic Request Switch held and the engine stopped or idling, the SEL flashes the active
codes, most recent first, and the CEL the inactive codes in numerical order; each code is two
digits of flashes, half a second between the digits and three seconds between codes
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.289]. The flash itself is
0.3 s on, 0.3 s off (DQ7).

## 5. J1587 node and J1708 link

`esim-j1587`:

- Framing: MID, parameter blocks, checksum (two's complement of the 8-bit sum), at most 21
  characters; parameter lengths by PID class, PID 254 the rest of the message, PID 255 the
  page-2 prefix ([datalink reference](../references/datalink.md), Sections 3.1, 3.2).
  `split_stream` frames a byte stream without timing (the pseudo-terminal) at the shortest
  prefix that is a well-formed message.
- Node (MID 128): the PIDs of `ddc-s60-12.7-ddec4.j1587.toml` at their printed rates and
  resolutions [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527], packed into
  messages; a PID whose source the controller does not have is not sent (DDEC IV transmits
  data "only if the source has been configured"
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.528]).
- PID 194: sent while codes are active, once a second (DQ11; the period is not printed), with
  counts; a code that becomes inactive is sent once more as inactive; the data request for
  PID 194 answers with every logged code
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549].
- Requests: PID 0 (data request) and PID 128 (component-specific, answered only for MID 128)
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.530]; PID 195 asks for a
  code's ASCII description, clearing of its count, clearing of all counts, or additional
  data, answered by PID 196
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.531]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.550]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.551]. Additional data:
  ATA/VMRS code not configured (FF), engine hours when first and last logged, no clock
  (date and time 0), seconds active, no Stop Engine Override restarts.
- Long parameters go out as PID 192 sections: up to 14 data characters in the first section
  (after the total count), 15 in the others; the section byte carries the current section
  number in the upper and the last section number in the lower nibble
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548]. The printed text
  names the current section number for both nibbles; the model reads the lower nibble as the
  last section number, as the field's description ("the last section number ... and the
  current section number") says. A parameter is sectioned when it does not fit 21
  characters, which for PID 194 with counts is from six codes on.
- Priority 8 for every message (DQ11, "all other messages"
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.528]).

Bus timing (`link::Bus`): 9600 bit/s, 10-bit characters, a message starts after 10 idle bit
times plus the priority delay of `2 P` bit times. `j1708.log` records each message with the
simulation time of its first character, `(t) j1708 <hex>`, including the messages received.
With `--j1708-pty`, `esim-run` opens a pseudo-terminal pair, prints the slave device, paces
the run in real time and writes every message to the master side; client messages read from
it are framed by `split_stream` and delivered at the next tick.

## 5a. Composed runs

Engine 2 runs through `esim-run` with engine 1's scenario format and logs (`truth.parquet`,
`measured.parquet`, `events.parquet`, `datalink_pg.parquet`, `datalink_spn.parquet`,
`bus.log`, `rx.log`, `live.jsonl`, `summary.json`) plus `j1708.log`; `--iface` puts the
J1939 node on a live bus as for engine 1. Per tick: faults due, sensor chains, truth row,
receive (J1939 and J1587), controller step, code, lamp and protection events, J1587 node,
J1939 node and bus model, measured row. Differences from engine 1's format:

- `[schedule] governor = "pedal"` is the limiting-speed governor on the throttle sensor;
  `"all_speed"` is the bench's variable-speed governor with the set point placed between
  low and high idle by the lever. `[schedule] diag_request` holds the Diagnostic Request
  Switch; `[[j1587_input]]` (`t_s`, `hex`) scripts client messages.
- `[ecu] protection` is `warning_only`, `rampdown` or `shutdown`; `t_run_s` and
  `[aux] wif` are rejected (DDEC IV has no such inputs).
- Faults: engine 1's plant (with the same normally closed charge air leak edge,
  `ddc-s60-12.7-ddec4.fault-edges.toml`), sensor (channels `cts`, `ots`, `fts`, `ats`,
  `tbs`, `ops`, `tps`, `bat`, wheel `trs`) and J1939 datalink hooks; layer `injector`
  (target 1–6, hook `response_factor`: the solenoid response time over its nominal, which
  ramps); layer `ecu` with target `p<PID>.<FMI>` or `s<SID>.<FMI>` and hook `force`.
- Measured columns: per channel `counts`, `v`, `value` (SI) and `status` (0 in range, 1
  substituted); `ecu.speed_rad_per_s`, `ecu.q_cmd_kg`, `ecu.q_delivered_kg`, `ecu.limit`,
  `ecu.derate` (1 minus the protection's full-load factor), `ecu.lamp_sel`, `ecu.lamp_cel`,
  `ecu.shutdown`; per code `code.<p110_3>.state` and `.count`.
- Events: `dtc_active` and `dtc_healed` with source `p110.3` or `s3.0` and payload PID or
  SID, FMI, flash code and count; `dtc_cleared` for a PID 195 clear; `lamp` (`sel`, `cel`);
  `derate`, `shutdown`; `fault_on`, `fault_off` and J1939 `request_rx` as engine 1.

## 6. J1939

`esim-j1939`'s node with DDEC IV's printed table: EEC1 (priority 3, every 20 ms: printed as
"engine speed dependent", DQ12), EEC2 50 ms, LFE 100 ms, EEC3 250 ms, EFL/P1 and IC1 0.5 s,
ET1, AMB and VEP1 1 s, HOURS on request (facts `datalink.j1939.pgns`)
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.566]. Source address 0 and
the address claim as engine 1 (J2, J3, J16). No DM1, DM2, DM3 or DM11.

## 7. Control

The DDEC IV on-highway governor is a limiting-speed governor: the throttle sets the percent
load and the governor limits speed with up to 300 rpm droop (`ecu.governor`,
`ecu.governor.droop.max`). The model scales the throttle's fuel demand by
`(ω_hi − ω)/(ω_hi − ω_rated)` above rated speed, with the no-load governed speed `ω_hi` at
2225 rpm (D13: rated speed plus the 125 rpm droop of the typical on-highway setting
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.652]), then applies the full-load curve of the reference rating (times the
protection's factor) and the smoke limit of `esim_ecu::control`. The engine runs "between idle
speed and rated speed" on the LSG and on the idle governor at idle
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.479]
[src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.241]: the model's idle
governor is the all-speed law of `esim_ecu::control` at low idle (600 rpm), and the fuel is
the larger of the throttle's and the idle governor's (added in operations; before it, a
closed throttle without load let the engine stall). The bench's speed demand
(`Demand::Speed`) stays available as a variable-speed governor for tests.

## 8. Tests

- `crates/esim-j1587/tests/j1587.rs`: the design's PID 194 example and a captured truck frame
  decode as printed; values round and clamp; a ten-code table sections and reassembles; a
  byte stream splits at the checksums; bus gaps; the node's rates, the PID 194 rules, the
  requests and the clear service; both directions on a pseudo-terminal.
- `crates/esim-run/tests/s60.rs`: an open coolant sensor and a slow injector set their
  codes after 2 s, reach PID 194 with counts, go inactive once, are cleared by PID 195 and
  answered by PID 196, and flash as code 14 on the SEL while the CEL stays dark; EEC1 every
  20 ms and no DM1; the coolant protection's 30 s rampdown; a forced code and a stopped
  J1939 group; rejected fault targets; byte-identical reruns; the flash pass of the manual's
  figure; a live client on the pseudo-terminal gets PID 247 answered; no allocation in the
  controller step and the J1587 node.
- `tools/busclient/tests/test_j1587.py`: an independent Python decoder reads the same examples
  and a captured `j1708.log` line.
- `tools/params/tests/test_ddc_s60.py`: the code table against the fact.

## 9. Assumptions

| Id | Assumption | Range or alternative |
|---|---|---|
| DQ1 | Constant-Beta NTC through 4.75 V at −40 °C and 0.25 V at 150 °C, 2.49 kΩ pull-up | structural |
| DQ2 | Pressure sensors linear 0.5–4.5 V; oil 0–65 psi, boost 0–50 psi gauge | — |
| DQ3 | Range codes mature in 2 s, heal in 2 s | — |
| DQ4 | Protection at 99 °C coolant, 113 °C oil, half the oil pressure minimum line; coolant delay 2 s | — |
| DQ5 | Rampdown to 40 % of the full-load fuel | Warning Only, Shutdown |
| DQ6 | Thermistor high codes enabled above 60 °C on the other temperature | — |
| DQ7 | Flash 0.3 s on, 0.3 s off | — |
| DQ8 | Unit injector delivery 0.48 g/rad, response 1.4 ms nominal, limits 0.5 and 2.5 ms | — |
| DQ9 | removed by the assumption audit: 36 pulses per revolution is a fact | — |
| DQ10 | Substitutes 90, 50, 40, 90 °C | — |
| DQ11 | PID 194 once a second; priority 8 | — |
| DQ12 | EEC1 every 20 ms; source address 0; no DM1/DM2 | — |
| DQ13 | ADC 12 bits on 5 V, battery divider 1/8, circuit values as engine 1 | — |
| DQ14 | Oil pressure stand-in through 290 kPa at 600 rpm and 100 °C, capped at 345 kPa | — |
| DQ15 | Element lags 15 s (thermistors), 0.68 ms (pressure); 1 mV pin noise | — |
| DQ16 | Overspeed above 2310 rpm (1.0382 times the no-load governed speed), an industrial sibling's setting | up to 2500 rpm |

Corrected after the assumption audit ([report](../reports/audit-ddc-s60.md)): the labels of
these entries (literature, estimated, assumed, setting) and where each was looked for are in
`data/engines/ddc-s60/model/assumptions.toml`; DQ9 became a fact, D13 moved from 2250 to
2225 rpm and DQ16 from 110 % of the no-load speed (2475 rpm) to 2310 rpm.

## 10. Open points

- No coolant level, fuel pressure, barometric or exhaust temperature input: the plant has no
  coolant level, the fuel pressure sensor "is not used in all applications"
  [src:ddc-6se483-series-60-service-manual-2004 p.1016], and the others are optional on
  DDEC IV. Their codes are not in the table.
- The flash length, the PID 194 period and every protection threshold are assumptions; a
  DDEC IV trace or calibration printout would replace them.
- The fault harness's isolability matrix covers engine 2 (`esim-harness matrix --variant
  ddc-s60-12.7-ddec4`, catalogue `ddc-s60-12.7-ddec4.faults.toml`); the client and method
  campaigns score J1939 DM1 and stay engine 1's.
