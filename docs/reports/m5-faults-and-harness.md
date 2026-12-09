# M5: Faults, scenario files and the scoring harness

Milestone M5 of the [roadmap](../roadmap.md) for Engine 1, the Deere 4045HF285: fault injection
at every layer, scenario files and a scoring harness, built to the
[faults and harness design](../design/faults-and-harness.md). Exit check: an isolability matrix
of faults against signals, and detection of the seeded bugs of the sample client. Verdict: the
matrix is computed for 37 catalogued faults and 3 combinations at four operating points; every
seeded client bug is flagged in its exposing scenario and the clean client passes all of them.

**Re-run at M6.** The catalogue gained three per-cylinder faults that run at the crank-angle
level, the matrix a "Crank" column, and every campaign below was re-run on the M6 calibration
(mean-value maps generated from the crank-angle level, [M6 report](m6-crank-angle.md)). The
matrix, method and table numbers below are the re-run's; the client-bug section is unchanged.

Commands: `uv run esim-harness matrix --out DIR`, `clients --out DIR`, `methods --out DIR`.
Tests: `tools/harness/tests` (seeded bugs, catalogue, DM1 decoding, method scorer) and the Rust
tests listed in the design's Section 7.

## Catalogue

`data/engines/deere-4045/model/deere-4045-hf285-t3.faults.toml`, with magnitudes, ranges and
bases in the design's Section 3:

- **Plant (12):** air filter restriction, charge air leak (new normally closed edge `cac_leak`
  in `deere-4045-hf285-t3.fault-edges.toml`), charge air cooler fouling, exhaust restriction,
  turbine and compressor efficiency loss, injector deposits and wear, thermostat stuck open and
  stuck closed, coolant pump wear, oil viscosity loss.
- **Sensor chain (16):** location (MAT sensor upstream of the cooler), element (MAT bias, MAP
  gain, coolant drift, coolant stuck), transfer (wrong thermistor table), wiring (coolant open,
  oil pressure short to ground, MAP contact resistance, MAP intermittent), supply (#2 short to
  ground, #1 offset), ADC (gain, stuck bit), speed sensors (crank open, crank wheel slip).
- **Controller (2):** spurious 1347.07, suppressed 102.02.
- **Datalink (7):** ET1 stop, EEC1 drop, ET1 freeze, EEC1 corrupt byte, DM1 TP.DT drop,
  competing address claim, bus-off.
- **Per cylinder (3, M6, crank-angle level):** misfire of cylinder 3 (fuel factor 0), injector
  flow 10 % low on cylinder 2, compression loss on cylinder 4 (2 mm² leak to the crankcase; 0.56
  mm² gives the manual's largest allowed spread of 350 kPa between cylinders). Their runs and
  fault-free twins run with `[run] level = "crank_angle"`.

New hooks: restriction area factor, cooler fouling and machine efficiency factors on the air
path; normally closed restrictions; thermostat stuck lift; oil viscosity factor in friction,
turbocharger bearings and the oil pressure stand-in; the injector flow factor applied to the
delivered fuel; diagnostic suppression; group freeze, corrupt and TP.DT drop; node bus-off;
linear ramps for plant and numeric sensor hooks.

## Isolability matrix

Each fault is stepped on at 5 s at its matrix magnitude and compared with a fault-free twin with
the same seed over 45–65 s (design, Section 6). Points: rated (2200 rpm, full load), 1400 rpm
full load, part load (1500 rpm, 200 N·m) and low idle.

| Point | Faults detected (of 40) | Not detected |
|---|---|---|
| Rated | 36 | coolant stuck, suppressed 102.02, ET1 freeze, DM1 TP.DT drop |
| 1400 rpm full load | 34 | as rated, thermostat stuck open and MAP stuck bit |
| Part load | 36 | as rated |
| Low idle | 29 | five air-path faults (all but the charge air leak), thermostat stuck closed, oil viscosity loss, MAP stuck bit, suppressed 102.02, ET1 freeze, DM1 TP.DT drop |

Against M5's first run, MAP stuck bit is no longer seen at 1400 rpm, the charge air leak is now
seen at idle and the oil viscosity loss no longer is. Of the 666 pairs of the 37 faults detected
somewhere, 664 are isolable at some point by the diagnosis signals (measured values, crank
segments, codes, bus rate, bus versus controller); the two exceptions are M5's, below.

**Per-cylinder faults.** The "Crank" column lists the cylinders whose segment acceleration
(`seg.cyl<n>_dev`, crank-angle design 7.3) leaves four noise standard deviations of the
crank-angle twin, floor 1e-3, with the sign as for the other signals:

| Point | misfire_cyl3 | injector_drift_cyl2 | compression_loss_cyl4 |
|---|---|---|---|
| Rated | 3− (1+ 2+ 4+) | 2~ | none (MAT ~, Speed ~) |
| 1400 rpm full load | 3− (1+ 2+ 4+) | 2− (1+) | 4− (2+) |
| Part load | 3− (1+ 2+ 4+) | 2~ | 4− |
| Low idle | 3− (1+ 2+ 4+) | none (Fuel +) | 4− (3+; 1, 2 ~) |

The misfire names its cylinder at every point. The 10 % injector shortfall names cylinder 2 at
1400 rpm, and partly (`~`) at rated and part load; at idle only the governor's extra fuel shows
it. The leak names cylinder 4 at 1400 rpm, part load and idle; at rated the faster crank and
the higher cylinder pressure leave its segment within the noise. The three are isolable from
each other and from every other fault.

### Pairs not isolable, and why

- **MAP contact resistance 5 kΩ against MAP ADC gain 0.98.** Both scale the MAP reading down
  by a few per cent on one channel, with no code and no physical consequence: the same sign
  pattern at every point. Only magnitude, which is unknown, would tell them apart.
- **Competing address claim against bus-off.** Both silence every group of the engine. The
  claim's Cannot Claim frame at the onset differs, but the window sees only the silence.
- **Charge air leak against MAP gain −20 %, the pair the M4 design flags.** Both set 102.02,
  the controller's only check of MAP, and the controller's diagnosis cannot separate them (the
  DTC method below returns both candidates). The measured signals do: at rated the leak raises
  MAT and lowers speed and oil pressure; at 1400 rpm MAT and speed; at part load MAT, oil and
  rail pressure and the fuel command; at idle only MAP moves, for the gain fault alone. So the
  pair is isolable from the measured signals, not by the controller's own check.

### Not detected at a steady point

A stuck coolant sensor at steady temperature, a suppressed diagnostic, a frozen ET1 and a
dropped TP.DT change nothing at a steady point without another fault. The combinations show
them: with MAP gain −20 %, the suppressed 102.02 leaves MAP low with no code (masking); with
the thermostat stuck open, the frozen ET1 disagrees with the controller's coolant value at part
load and idle; with two codes active, the dropped TP.DT removes the DM1 from the bus. At idle
the air-path faults are below the noise because boost is near zero.

### Sensor versus engine

The truth residual flags a channel for 10 of the 16 sensor faults (M5: 11) and for none of the
12 mean-value plant faults; at part load it flags MAT for all three per-cylinder faults, a false
flag of the crank-angle level (open issues). It misses five sensor faults by construction: the location fault (the truth location
column follows the misplaced sensor), the supply #1 offset (the ratiometric correction removes
it, so nothing is wrong at the reading), the MAP intermittent (50 ms dropouts below the window
share) and the two crank faults (speed has no analog residual; their codes 637.08 and 637.07
identify them).

### Tables

Entries: `+`/`-` the signal rises or falls beyond its bound in at least 80 % of the window,
`~` between 20 and 80 %, `.` no response; codes are those active after the onset in one run but
not the twin; Bus rate lists groups with more (`+`) or fewer (`-`) frames; Bus vs ECU lists
groups whose bytes disagree with the controller's values.

#### 2200 rpm, full load (pedal 100 %, speed-controlled dynamometer)

| Fault | ECT | FuelT | MAT | MAP | OilP | Rail | BAP | Sup1 | Sup2 | Sup3 | Speed | Fuel | Derate | Crank | DTC | Bus rate | Bus vs ECU | Truth residual |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| air_filter_restriction | . | . | + | - | - | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| charge_air_leak | . | . | - | - | + | . | . | . | . | . | - | . | . | . | 102.2 | . | . | . |
| cac_fouling | . | . | + | + | . | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| exhaust_restriction | . | . | - | - | . | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| turbine_efficiency | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| compressor_efficiency | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| injector_deposits | . | . | - | . | + | . | . | . | . | . | - | . | . | . | . | . | . | . |
| injector_wear | . | . | + | . | - | . | . | . | . | . | + | . | . | . | . | . | . | . |
| thermostat_stuck_open | - | . | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . |
| thermostat_stuck_closed | + | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . |
| coolant_pump_wear | + | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . |
| oil_viscosity_loss | . | . | . | . | - | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| misfire_cyl3 | - | . | - | ~ | + | . | . | . | . | . | ~ | ~ | . | 1+ 2+ 3- 4+ | . | . | . | . |
| injector_drift_cyl2 | . | . | - | . | . | . | . | . | . | . | ~ | . | . | 2~ | . | . | . | . |
| compression_loss_cyl4 | . | . | ~ | . | . | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| mat_location_wrong | ~ | . | + | - | + | - | . | . | . | . | - | - | + | . | 105.0 105.15 105.16 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| mat_bias | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | MAT |
| map_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | 102.2 | . | . | MAP |
| ect_drift | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_stuck | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| ect_wrong_transfer | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_open | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 | . | . | ECT |
| oil_p_short_ground | . | . | . | . | - | . | . | . | . | . | . | . | . | . | 100.4 | . | . | OilP |
| map_series_resistance | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_intermittent | . | . | . | . | . | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| sup2_short_ground | . | . | . | - | + | . | . | . | - | . | . | . | . | . | 3510.4 | . | . | MAP OilP |
| sup1_offset | . | . | . | . | . | . | . | - | . | . | . | . | . | . | . | . | . | . |
| map_adc_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_adc_stuck_bit | . | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| crank_missing_edges | ~ | . | - | - | + | - | . | . | . | . | - | - | + | . | 637.7 637.8 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| crank_timing_offset | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 637.7 | . | . | . |
| spurious_1347_07 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 1347.7 | . | . | . |
| suppressed_102_02 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| et1_stop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ET1- | . | . |
| eec1_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1- | . | . |
| et1_freeze | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| eec1_corrupt | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1 | . |
| dm1_tp_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| competing_claim | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| bus_off | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| map_gain+suppressed_102_02 | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| thermostat_stuck_open+et1_freeze | - | . | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . |
| ect_open+spurious_1347_07+dm1_tp_drop | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 1347.7 | TP.DT+ TP.CM+ DM1- | . | ECT |

#### 1400 rpm, full load (pedal 100 %, speed-controlled dynamometer)

| Fault | ECT | FuelT | MAT | MAP | OilP | Rail | BAP | Sup1 | Sup2 | Sup3 | Speed | Fuel | Derate | Crank | DTC | Bus rate | Bus vs ECU | Truth residual |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| air_filter_restriction | . | . | - | - | . | . | . | . | . | . | - | . | . | . | . | . | . | . |
| charge_air_leak | ~ | . | - | - | + | . | . | . | . | . | - | . | . | . | 102.2 | . | . | . |
| cac_fouling | . | . | + | - | . | . | . | . | . | . | - | . | . | . | . | . | . | . |
| exhaust_restriction | . | . | - | - | + | . | . | . | . | . | - | . | . | . | . | . | . | . |
| turbine_efficiency | . | . | - | - | . | . | . | . | . | . | - | . | . | . | . | . | . | . |
| compressor_efficiency | . | . | - | - | . | . | . | . | . | . | - | . | . | . | . | . | . | . |
| injector_deposits | . | . | - | - | + | . | . | . | . | . | - | . | . | . | . | . | . | . |
| injector_wear | . | . | + | + | - | . | . | . | . | . | + | . | . | . | . | . | . | . |
| thermostat_stuck_open | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| thermostat_stuck_closed | + | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . |
| coolant_pump_wear | + | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . |
| oil_viscosity_loss | ~ | . | - | - | - | - | . | . | . | . | - | - | + | . | 100.18 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| misfire_cyl3 | - | . | - | - | ~ | - | . | . | . | . | ~ | . | . | 1+ 2+ 3- 4+ | . | . | . | . |
| injector_drift_cyl2 | . | . | - | . | . | . | . | . | . | . | ~ | . | . | 1+ 2- | . | . | . | . |
| compression_loss_cyl4 | . | . | - | ~ | . | . | . | . | . | . | . | . | . | 2+ 4- | . | . | . | . |
| mat_location_wrong | ~ | . | + | - | + | - | . | . | . | . | - | - | + | . | 105.0 105.15 105.16 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| mat_bias | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | MAT |
| map_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | 102.2 | . | . | MAP |
| ect_drift | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_stuck | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| ect_wrong_transfer | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_open | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 | . | . | ECT |
| oil_p_short_ground | . | . | . | . | - | . | . | . | . | . | . | . | . | . | 100.4 | . | . | OilP |
| map_series_resistance | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_intermittent | . | . | - | ~ | . | . | . | . | . | . | ~ | . | . | . | . | . | . | . |
| sup2_short_ground | . | . | . | - | + | . | . | . | - | . | . | . | . | . | 3510.4 | . | . | MAP OilP |
| sup1_offset | . | . | . | . | . | . | . | - | . | . | . | . | . | . | . | . | . | . |
| map_adc_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_adc_stuck_bit | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| crank_missing_edges | - | . | - | - | + | - | . | . | . | . | - | - | + | . | 637.7 637.8 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| crank_timing_offset | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 637.7 | . | . | . |
| spurious_1347_07 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 1347.7 | . | . | . |
| suppressed_102_02 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| et1_stop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ET1- | . | . |
| eec1_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1- | . | . |
| et1_freeze | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| eec1_corrupt | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1 | . |
| dm1_tp_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| competing_claim | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| bus_off | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| map_gain+suppressed_102_02 | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| thermostat_stuck_open+et1_freeze | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| ect_open+spurious_1347_07+dm1_tp_drop | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 1347.7 | TP.DT+ TP.CM+ DM1- | . | ECT |

#### 1500 rpm, 200 N m (all-speed governor, torque-controlled dynamometer)

| Fault | ECT | FuelT | MAT | MAP | OilP | Rail | BAP | Sup1 | Sup2 | Sup3 | Speed | Fuel | Derate | Crank | DTC | Bus rate | Bus vs ECU | Truth residual |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| air_filter_restriction | . | . | - | - | . | . | . | . | . | . | . | + | . | . | . | . | . | . |
| charge_air_leak | . | . | - | - | + | + | . | . | . | . | . | + | . | . | . | . | . | . |
| cac_fouling | . | . | + | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| exhaust_restriction | . | . | - | - | . | . | . | . | . | . | . | + | . | . | . | . | . | . |
| turbine_efficiency | . | . | - | - | . | . | . | . | . | . | . | + | . | . | . | . | . | . |
| compressor_efficiency | . | . | - | - | . | . | . | . | . | . | . | + | . | . | . | . | . | . |
| injector_deposits | . | . | . | . | . | + | . | . | . | . | . | + | . | . | . | . | . | . |
| injector_wear | . | . | . | . | . | - | . | . | . | . | . | - | . | . | . | . | . | . |
| thermostat_stuck_open | - | . | . | . | + | . | . | . | . | . | . | ~ | . | . | . | . | . | . |
| thermostat_stuck_closed | + | . | . | . | - | . | . | . | . | . | . | ~ | . | . | . | . | . | . |
| coolant_pump_wear | + | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . |
| oil_viscosity_loss | . | . | + | + | - | . | . | . | . | . | . | - | . | . | . | . | . | . |
| misfire_cyl3 | . | . | + | ~ | ~ | + | . | . | . | . | ~ | + | . | 1+ 2+ 3- 4+ | . | . | . | MAT |
| injector_drift_cyl2 | . | . | . | . | . | + | . | . | . | . | ~ | + | . | 2~ | . | . | . | MAT |
| compression_loss_cyl4 | . | . | - | . | . | + | . | . | . | . | ~ | + | . | 4- | . | . | . | MAT |
| mat_location_wrong | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| mat_bias | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | MAT |
| map_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| ect_drift | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_stuck | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| ect_wrong_transfer | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_open | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 | . | . | ECT |
| oil_p_short_ground | . | . | . | . | - | . | . | . | . | . | . | . | . | . | 100.4 | . | . | OilP |
| map_series_resistance | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_intermittent | . | . | - | ~ | ~ | ~ | . | . | . | . | ~ | ~ | . | . | . | . | . | . |
| sup2_short_ground | . | . | . | + | + | . | . | . | - | . | . | . | . | . | 3510.4 | . | . | MAP OilP |
| sup1_offset | . | . | . | . | . | . | . | - | . | . | . | . | . | . | . | . | . | . |
| map_adc_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_adc_stuck_bit | . | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| crank_missing_edges | . | . | . | . | . | . | . | . | . | . | . | . | + | . | 637.7 637.8 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| crank_timing_offset | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 637.7 | . | . | . |
| spurious_1347_07 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 1347.7 | . | . | . |
| suppressed_102_02 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| et1_stop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ET1- | . | . |
| eec1_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1- | . | . |
| et1_freeze | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| eec1_corrupt | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1 | . |
| dm1_tp_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| competing_claim | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| bus_off | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| map_gain+suppressed_102_02 | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| thermostat_stuck_open+et1_freeze | - | . | . | . | + | . | . | . | . | . | . | ~ | . | . | . | . | ET1 | . |
| ect_open+spurious_1347_07+dm1_tp_drop | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 1347.7 | TP.DT+ TP.CM+ DM1- | . | ECT |

#### 800 rpm low idle, no load

| Fault | ECT | FuelT | MAT | MAP | OilP | Rail | BAP | Sup1 | Sup2 | Sup3 | Speed | Fuel | Derate | Crank | DTC | Bus rate | Bus vs ECU | Truth residual |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| air_filter_restriction | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| charge_air_leak | . | . | . | + | . | . | . | . | . | . | . | - | . | . | . | . | . | . |
| cac_fouling | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| exhaust_restriction | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| turbine_efficiency | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| compressor_efficiency | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| injector_deposits | . | . | . | . | . | . | . | . | . | . | . | + | . | . | . | . | . | . |
| injector_wear | . | . | . | . | . | . | . | . | . | . | . | - | . | . | . | . | . | . |
| thermostat_stuck_open | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| thermostat_stuck_closed | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| coolant_pump_wear | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| oil_viscosity_loss | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| misfire_cyl3 | . | . | . | . | . | . | . | . | . | . | ~ | + | . | 1+ 2+ 3- 4+ | . | . | . | . |
| injector_drift_cyl2 | . | . | . | . | . | . | . | . | . | . | . | + | . | . | . | . | . | . |
| compression_loss_cyl4 | . | . | . | . | . | . | . | . | . | . | . | + | . | 1~ 2~ 3+ 4- | . | . | . | . |
| mat_location_wrong | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| mat_bias | . | . | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | MAT |
| map_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| ect_drift | + | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_stuck | ~ | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| ect_wrong_transfer | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ECT |
| ect_open | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 | . | . | ECT |
| oil_p_short_ground | . | . | . | . | - | . | . | . | . | . | . | . | . | . | 100.4 | . | . | OilP |
| map_series_resistance | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_intermittent | . | . | . | . | . | . | . | . | . | . | ~ | ~ | . | . | . | . | . | . |
| sup2_short_ground | . | . | . | + | - | . | . | . | - | . | . | . | . | . | 3510.4 | . | . | MAP OilP |
| sup1_offset | . | . | . | . | . | . | . | - | . | . | . | . | . | . | . | . | . | . |
| map_adc_gain | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| map_adc_stuck_bit | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| crank_missing_edges | . | . | . | . | . | . | . | . | . | . | . | . | + | . | 637.7 637.8 1569.31 | TP.DT+ TP.CM+ DM1- | . | . |
| crank_timing_offset | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 637.7 | . | . | . |
| spurious_1347_07 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | 1347.7 | . | . | . |
| suppressed_102_02 | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| et1_stop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ET1- | . | . |
| eec1_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1- | . | . |
| et1_freeze | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| eec1_corrupt | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | EEC1 | . |
| dm1_tp_drop | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . |
| competing_claim | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| bus_off | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | TP.DT- TP.CM- EEC2- EEC1- DM1- EFL/P2- EEC3- ET1- EFL/P1- LFE- AMB- IC1- VEP1- | . | . |
| map_gain+suppressed_102_02 | . | . | . | - | . | . | . | . | . | . | . | . | . | . | . | . | . | MAP |
| thermostat_stuck_open+et1_freeze | - | . | . | . | . | . | . | . | . | . | . | . | . | . | . | . | ET1 | . |
| ect_open+spurious_1347_07+dm1_tp_drop | - | . | . | . | . | . | . | . | . | . | . | . | . | . | 110.3 1347.7 | TP.DT+ TP.CM+ DM1- | . | ECT |

## Diagnostic methods: the controller's own diagnosis

The reference method (design, Section 5.1) on a separate campaign (seed 22, ramped onsets):

| Layer | Runs | Detected | Isolated | Uniquely | False alarms |
|---|---|---|---|---|---|
| Plant | 60 | 3 | 3 | 1 | 0 |
| Sensor | 64 | 24 | 24 | 22 | 0 |
| Controller | 8 | 4 | 4 | 4 | 0 |
| Datalink | 28 | 0 | 0 | 0 | 0 |
| Fault-free | 8 | 0 | 0 | 0 | 0 |

The plant rows include the twelve per-cylinder runs and the fault-free rows a crank-angle run per
point. The controller has no per-cylinder diagnosis, so it detects none of the per-cylinder
faults; one sensor run fewer is detected than in M5's first run.

Codes mature 1.29 s after an electrical fault (1 s maturation plus the DM1 period). The
controller detects engine faults only through 102.02 (charge air leak, 10–11 s after the onset
in the re-run, 14–15 s in M5's first run, with the 5 s debounce after the ramp) and the oil pressure table (oil viscosity loss at 1400 rpm); every
other plant fault is invisible to it at these magnitudes, and the leak stays ambiguous with
MAP gain. No false alarms in 168 runs.

## Client-bug detection

Every client variant on every exposing scenario (counts of findings by kind; bold: the bug's
exposing scenario):

| Client | m4-roundtrip | m4-cold-stale | m4-source-address-1 | m5-bam-seq |
|---|---|---|---|---|
| clean | none | none | none | none |
| stale | none | **stale 2** | none | none |
| scaling | **value 5988** | value 2988 | value 988 | value 988 |
| offset | **value 100** | value 30 | value 20 | value 20 |
| dm1_clear | **dtc 70** | dtc 60 | dtc 20 | dtc 3 |
| bam_len | **dtc 16** | none | none | dtc 16 |
| bam_seq | none | none | none | **dtc 1** |
| address | none | none | **dtc 20, silent 22** | none |
| error_value | **status 20** | none | none | none |

First finding per bug: `stale` reports coolant `ok` at 32.37 s with no ET1 since 29.27 s;
`scaling` 2334.5 rpm where the engine sent 1167.25; `offset` 122 °C for 82 °C; `dm1_clear`
never reports the engine's empty DM1; `bam_len` adds SPN 524287 FMI 31 OC 127; `bam_seq`
reports SPN 524033 FMI 31 after the session with the dropped TP.DT; `address` reports nothing
of 988 instances; `error_value` reports coolant `ok` while the engine sends the error
indicator. All eight are detected; the clean client has no finding in any scenario.

## Defects found and fixed

1. **Turbine torque ignored the efficiency scale.** With the Form Z efficiency the turbine's
   torque omitted `s_η,t` while its power included it, so any scaled turbine efficiency broke
   the shaft energy balance (the invariant monitor stopped every turbine-efficiency run at the
   onset). Fixed in `esim-plant` (`turbine.rs`); test T4 extended. Nominal results are
   unchanged (`s_η,t` = 1).
2. **The injector flow hook was dead.** `k_inj` and `Δq_inj` entered only the optional injection
   lag, which the engine does not use, so an injector fault changed nothing. The bench now
   delivers `k_inj q_cmd + Δq_inj`; the plant faults are written before that.
3. **Unknown controller codes were silently ignored.** A forced code missing from the
   controller's table did nothing; it is now an error of the scenario.
4. **The MAT location fault first chosen was not a fault.** Reading the manifold mean temperature
   instead of the cooler outlet is the same value in this model; the catalogue now places the
   sensor upstream of the cooler.

## Open issues

- **Steady points only.** The matrix uses four steady points and a 60 s exposure; stuck and
  frozen faults, the thermostat faults' full thermal signature and transient-only effects need
  excitation or longer runs. Thermostat stuck open is not detected within 60 s at 1400 rpm.
- **Truth residual and location faults.** The residual compares against the location the
  faulted chain reads; a residual against the sound location would flag location faults.
- **Magnitudes without sources.** Charge air leak area, charge air cooler fouling, exhaust
  restriction beyond the installation limit, injector wear, pump wear and several sensor
  magnitudes are labelled assumptions (F2–F7); turbocharger fouling magnitudes are marine.
- **Oil pressure stand-in.** The viscosity fault's oil pressure signature comes from the
  stand-in of the sensors design (Q15); the M8 lubrication model will move it.
- **Bus-off truncation.** A DM1 session cut by bus-off is not marked undelivered for the client
  scorer; no scenario exercises it.
- **Truth residual at the crank-angle level (M6).** At part load the MAT residual flags all
  three per-cylinder faults: the residual subtracts the sensor's linear lag of the location
  change, which does not describe the sensor's response to the intake pulsation of a
  crank-angle run.
