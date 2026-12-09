# Verification and validation

Verification shows that the code solves the model's equations correctly. Validation shows
that the model reproduces the engine to a stated accuracy. Each needs its own evidence, and
neither substitutes for the other.

## Verification

| Level | Evidence | Tests now |
|---|---|---|
| Gas and fuel properties | Agreement with an independent reference library over the operating range of temperature, pressure and composition | `crates/esim-thermo/tests/cantera_reference.rs`: Cantera with the same GRI-Mech data, 1e-12 to 1e-13 relative |
| Components | Analytic solutions and limits: choked and unchoked orifice flow against isentropic relations, adiabatic filling and emptying of a volume, polytropic compression, heat exchangers at known effectiveness | `esim-flow` unit tests (tabulated choked flow function, regularization, Ohata flow function against LiU's form); `crates/esim-plant/tests/volume.rs` (filling, blowdown at constant entropy); `esim-thermo` isentropic compression; `crates/esim-plant/tests/heat_exchanger.rs` (closed-form effectiveness), `turbo.rs` (map exactness and continuity, LiU reference points) |
| Conservation bookkeeping | Mass, energy and species balances closed to solver tolerance by integrating ledger slots alongside the state vector (catches sink/wiring bugs and integrator drift, not bad physical models) | `volume.rs` closed pair (m, m_b, U to 1e-14); `turbo.rs` S4 and S5; `thermal.rs` network energy with the ledger; whole engine: the invariant monitor on every tick of the four Deere duty cycles in `crates/esim-bench/tests/m3_deere.rs` (worst mass, burned-mass and energy residuals 2.5e-3 of their bounds, cumulative energy 2.6e-7) |
| Integrators | Observed convergence order equal to the method's order on smooth problems | `crates/esim-solve/tests/acceptance.rs` (RK4, Dormand-Prince, SDIRK 2 and 3 orders; step halving; Jacobian refresh at the iterate when the step starts on a kink); `thermal.rs` RK4 order on the network |
| Levels | Cycle-averaged crank-angle results agree with the mean-value model within a stated band | Met across all five modelled variants (`crates/esim-bench/tests/m6_crank_angle.rs`; [M6 report](reports/m6-crank-angle.md)): Deere Tier 3 agrees inside every M6 band at all eight full-load speeds from 2200 down to 1000 rpm — note that 4 of those 8 speeds (`2200, 1800, 1500, 1200 rpm`) are calibration speeds where mean-value volumetric efficiency, pumping, and wall-heat correlations were fitted to crank-angle (fit residual), while the other 4 (`2000, 1600, 1400, 1000 rpm`) are non-calibration speeds (overall air `−0.14 %` to `+0.68 %`, `IMEP_g` `−1.48 %` to `+1.01 %`, `PMEP` `−0.066` to `+0.149 bar`, exhaust enthalpy `−1.14 %` to `+1.56 %`, exhaust temperature `−13.3` to `+11.1 K`, wall heat `−4.46 %` to `+4.95 %`, `FMEP` `−0.050` to `+0.056 bar`); Series 60 (codes 1164/1167), both Navistar DT 466 variants (210 hp and 245 hp), and Deere IT4 Curves A/C/L all pass strict M6 bands (`in <= 1 %`, `IMEP_g <= 1.5 %`, `PMEP <= 0.15 bar`, `h_e <= 2 %`, `T_e <= 15 K`, `Q_w <= 5 %`, `FMEP <= 0.1 bar`), with low-power IT4 Curve J (63 kW) inside `IMEP_g -1.78 %`, `h_e +2.87 %`, `T_e +14.8 K` |
| Determinism & fuzzing | Bit-identical outputs for the same scenario and seed across runs, plus seeded multi-fault and bus-fuzzing invariants | `acceptance.rs` bit-identical reruns; `crates/esim-run/tests/determinism.rs` SHA-256 replay across all 5 variants and crank-angle mode; `crates/esim-run/tests/fuzz_replay.rs` seeded multi-fault + CAN/J1587/OBD-II fuzzing with invariant checks and byte-identical replay across all 5 variants and crank-angle mode; `tools/conformance` and `crates/esim-py/tests/test_esim_py.py` |
| State-machine & specification checks | Single-DTC TLC graph replay against compiled Rust `Ecu`, standalone Python Z3 specification checks, and exhaustive Rust unit tests on wire/counter kernels | Real TLC (`tlc2.TLC` v1.7.4 via `scripts/fetch-tlc`) checks `docs/formal/EcuFaultMachine.tla` (single DTC, both J20 modes `SilentAtHeal = TRUE/FALSE`, 52 and 70 distinct states, `TypeInvariant`, `SafetyInvariant`, `OcMonotoneWithoutClear`, with guarded DM3/DM11 and no stuttering `ELSE UNCHANGED` arms) plus negative mutation controls in `verification/test_formal_smt.py`; `crates/esim-run/tests/tla_conformance.rs` invokes TLC (`-dump dot,actionlabels`) directly on `EcuFaultMachine.tla` and checks every reachable ECU-side state and labeled transition against compiled Rust `esim_ecu::Ecu` (client-side timeout variables are checked inside TLC only; a `.tla` mutation control proves spec edits break the Rust test); 9 Z3 tests in `verification/test_formal_smt.py` check standalone Python specification formulas (separate from Rust); exhaustive compiled Rust unit tests verify `next_occurrence_count`, `pid_fixed_len`, `raw_max`, `make_id`, `fallback_p1xxx`, and `fallback_j1587_sid_p1xxx` directly |
| Property & mutation | Randomized domain invariants and semantic mutant kills | 6 Rust `proptest` suites (`esim-ecu`, `esim-flow`, `esim-j1587`, `esim-j1939`, `esim-obd2`, `esim-thermo`); Hypothesis parser fuzzers (`verification/test_properties.py`); 24-mutant audit (`verification/mutation_audit.py`) and targeted `cargo mutants` |
| Model reproduction | A published diesel mean-value model, with its published parameters, reproduces its published results within the error the authors report. The reference is LiU Diesel 2 (Scania 13 L), whose authors report 1.89 % mean relative error in intake manifold pressure and 1.81 % in torque [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.2] [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.5] [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.7]; see [models](references/models.md) | `crates/esim-liu` reproduces the original code to 1.5e-12 (steady points) and 6e-16 (trajectory); `crates/esim-engine/tests/m2_liu.rs` reproduces it with the project's own components: mean relative differences 0.31 % in `p_im` and 0.09 % in torque over 330 steady points of its operating range, 0.67 % and 0.20 % over its step schedule; M2 exit check met ([report](reports/m2-liu-diesel2.md)) |
| Datalink | An independent decoder recovers every broadcast value within quantization; message timing matches the configured rates | J1939 (`crates/esim-j1939/tests/datalink.rs`, `tools/conformance`), J1587/J1708 (`crates/esim-j1587`, `tools/conformance`, `tools/busclient`), and OBD-II ISO-TP/J1979 (`crates/esim-obd2/tests/obd2.rs`, `crates/esim-run/tests/obd2.rs`) all pass roundtrip and timing checks |

## Validation

Each selected variant is compared with published measurements of that variant. The six primary
acceptance thresholds below were fixed before calibration; three non-primary test regression
guards (`m7_dt466.rs` `0.044` torque / `0.042` `12NPR` BSFC caps on already-failing rows,
`it4.rs` `0.16` clean-orifice pressure drop, and `field_wear_validation.rs` switching from
Deere's 2010 table to the 2012 Plus-50 II table) were adjusted post-audit and are documented in
[assumption audit](reports/assumption-audit.md) Section 10:

| Quantity | Threshold |
|---|---|
| Full-load torque | ±3 % |
| Brake specific fuel consumption | ±4 % |
| Intake airflow | ±5 % |
| Boost pressure | ±5 % |
| Exhaust temperature | ±40 K |
| Heat rejection to coolant | ±10 % |

Rules:

- All quantities are compared at the same operating points. Torque alone does not count.
- Calibration and validation data are disjoint. When a source gives one table, alternate
  points are held out.
- Where a source states a production tolerance, the comparison reports it next to the
  threshold.
- Every validation run records the parameter-set hash and the facts it used.

## Validation targets per engine

What each selected variant publishes, from the facts under `data/engines/*/facts/`.
Confidence classes are those of `sources/README.md`: A manufacturer's document for the
variant, B government document or measurement on the variant, C sibling or secondary source.
Sibling data is never an acceptance target; it informs scaling and plausibility only.

### Deere 4045HF285, Tier 3 (`deere-4045-hf285-t3`)

| Target | Operating points | Source | Confidence |
|---|---|---|---|
| Power, torque and BSFC | Full load at 2200, 2000, 1800, 1600, 1500, 1400, 1200 and 1000 rpm; 86 kW and 373 N·m at 2200 rpm, 481 N·m at 1500–1600 rpm, BSFC 219–234 g/kWh | [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | A |
| Energy balance | Rated, 86 kW at 2200 rpm: fuel 20 kg/h, air 8.3 m³/min, air:fuel 28:1, exhaust 20 m³/min at 463 °C, heat to coolant 46.4 kW, charge air cooler heat 14.3 kW, friction power 22 kW | [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | A |
| Air path | Rated: intake manifold pressure 135.8 kPa (gauge inferred), compressor discharge 152.4 °C at 25 °C ambient; boost band 122–150 kPa for the same calibration | [src:deere-4045hf285-performance-curve-86kw-2006 p.2] [src:deere-ctm104-base-engine-2014 p.616] | A |
| Test conditions and tolerance | SAE J1995 / ISO 3046 gross, 25 °C, 99 kPa; gross power ±5 % | [src:deere-4045hf285-performance-curve-86kw-2006 p.1] [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | A |
| Sibling 4045TF285 (no charge air cooler) | Full load 800–2200 rpm and rated energy balance, friction power 13 kW | [src:deere-4045tf285-performance-curve-2016 p.3] | A for the sibling; comparison only |

Checkable: torque and BSFC at eight full-load points; airflow, boost, exhaust temperature and
heat rejection at the rated point only. Not checkable: any part-load quantity, and airflow,
boost, exhaust temperature and heat rejection away from rated. The air flow has no stated
reference condition, which leaves about 3 % uncertainty in the airflow comparison
([thermal and friction design](design/thermal-and-friction.md)). The rated-point quantities
cannot be split into calibration and held-out sets by alternate points. Since M6 (the
crank-angle milestone) the wall-heat level of the mean-value cylinder is generated from the
crank-angle level's Woschni wall heat with published constants
([crank-angle design](design/crank-angle.md), Section 8), so heat rejection is held out.

The turbocharger of this rating has no wastegate: the EPA certification record and the
maker's parts data list a fixed turbocharger (assumption E14, now a fact)
[src:epa-nonroad-ci-certification-archive-1996-2011-deere-4045hf285 p.1]. Corrected after the
assumption audit ([audit report](reports/audit-deere-4045.md), Section 2): until then the
model carried a pneumatic wastegate whose opening pressure was fitted to the rated boost, and
the turbine flow factor was fitted to a smoke constraint at 1000 rpm (assumption E16, an
unsourced hypothesis that the published 1000 rpm fuel is reachable at the controller's smoke
limit), which made 1000 rpm a calibration point. Roles since the audit, fixed before the first
fit:

- Calibration: torque and BSFC at 2200, 1800, 1500 and 1200 rpm; rated air flow (intake
  discharge coefficient); rated boost (turbine flow factor of the free-floating turbine); rated
  compressor outlet temperature (compressor efficiency scale); the 4045HF285's own 13 kW
  friction power at 1800 rpm [src:deere-4045hf285-performance-curve-1800rpm-2007 p.2] (friction
  constant `crank.a0_pa`, with heavy-duty diesel Chen–Flynn slopes A37
  [src:larsen-2015-dtu-machinery-systems-large-ships p.76]).
- Held out (6 clean thresholded checks, plus exhaust volume flow unthresholded): torque at
  2000, 1600, 1400 and 1000 rpm (1000 rpm returned to the held-out set under the
  alternate-point rule; BSFC at prescribed fuel is algebraically `1 / (1 + dev_torque) - 1`
  and is reported alongside torque rather than counted as a second independent check); heat
  rejection to coolant; exhaust temperature; exhaust volume flow (no threshold).
- Reported separately (`Role::Reported`, not counted as blind holdouts): BSFC at the 8
  full-load speeds (algebraic inverse of torque at prescribed fuel), friction power at 2200 rpm
  (22 kW; used in model selection `f2989ca` after an earlier −35 to −45 % miss), energy
  residual (its ±12 kW tolerance equals ~100 % of the residual itself), thermostat-regulated
  coolant temperature (enforced by the thermostat opening band), and the smoke constraint E16.

The friction power is the published 22 kW line at 2200 rpm compared with the plant's motored
power without the fan: the maker defines the line as measured "without anything connected to the
engine including fan" [src:deere-engine-performance-curves-intro-2015 p.24] (assumption A40,
now a fact). Calibrating `crank.a0_pa` on the 4045HF285's own 1800 rpm sheet (13 kW
[src:deere-4045hf285-performance-curve-1800rpm-2007 p.2]) with the Chen–Flynn heavy-duty diesel
slopes (A37) replaced both the old unsourced 9.5 kW fan and the conflicting 4045TF285 sheet
(13 kW at 2200 rpm). Because the 2200 rpm sheet guided that slope selection (`f2989ca`), it is
reported as a post-hoc check rather than counted as a blind held-out target. Block surface
convection uses fan-blast turbulent flat-plate convection driven by the paired RE532346 suction
fan airflow (180 m³/min [src:deere-acc04-engine-fan-performance-2017 p.4], A45).

Result ([audit report](reports/audit-deere-4045.md), Section 15; test
`crates/esim-bench/tests/m3_deere.rs`). **All 6/6 clean held-out checks pass**: torque
+0.81, +2.04, +1.35 and −1.29 % at 2000, 1600, 1400 and 1000 rpm (with reported prescribed-fuel
BSFC −0.80, −2.00, −1.34 and +1.31 %); heat rejection +4.38 %; exhaust temperature −2.2 K;
exhaust volume flow −1.89 % (unthresholded). Reported post-hoc and sanity rows: friction power
−5.76 % at A41 against ±10 % (+1.72 % at the plant's motored oil temperature), energy residual
−1.36 kW (±12 kW band), and coolant temperature +3.8 K (thermostat band). Smoke check: the
controller's smoke-limited fuel at 1000 rpm is 1.83 % below the published fuel (with compressor
efficiency scale `comp.s_eta = 1.031`). Calibration:
torque and BSFC within 0.17 %; rated air flow (+0.03 %), boost (+0.00 %) and compressor outlet
temperature (+0.0 K) reproduce. The wastegated configuration is kept as the named alternative
E17 in the sensitivity study. On the Interim Tier 4 variant `deere-4045-it4-below-130kw`,
regulating the dyno test-cell charge air cooler outlet to Curve C's published 56 °C condition
[src:deere-4045hfc92-performance-curve-c-2016 p.3] [src:deere-engine-performance-curves-intro-2015 p.10]
brings **all 11/11 cross-curve ratings (55/55 checks across 10 distinct operating points)**
within every threshold: boost max 2.7 % (±5 %), air flow max 3.3 % (±5 %), torque max 2.6 %
(±3 %), exhaust temperature max 34 K (Curve J −34 K, Curve K −20 K, Curve L +13 K vs ±40 K),
and coolant heat rejection max 9 % (±10 %; report, Section 15). Note on model selection:
assumption `I6` (full-load EGR fraction) moved `0.15 -> 0.22 -> 0.20` and was clamped at
2200 rpm while checking the five 2400 rpm curves (Curves A, B, F, G, H), so those 2400 rpm
rows were used in selecting `I6` rather than being blind holdouts; the **6 non-2400 rpm curves
(D, E, I, J, K, L — 5 distinct operating points across 1800–2200 rpm and 63–102 kW; 30/30
checks)** were not used to choose the 2200 rpm clamp. `deere-4045-it4-below-130kw` also runs as
a full-stack closed-loop scenario in `esim-run`, `esim-py`, `esim-harness`, and the browser
workbench (`crates/esim-run/src/it4.rs`, `crates/esim-run/tests/it4.rs`): live cooled-EGR
schedule with active-regen inhibit, exhaust throttle, plant-coupled DOC/DPF with active thermal
regeneration and backpressure feedback, 9 CTM114619 supervisory DTCs on J1939 DM1/DM2 and
OBD-II, and crank-angle mode. Under the 8 in filter substrate drawing, worst-case fleet DPF ash
life reaches its cleaning threshold around ~2700 h vs the manufacturer's 3000 h minimum service
interval (`crates/esim-maint/tests/dpf.rs`).

### Detroit Diesel Series 60 12.7 L DDEC IV (`ddc-s60-12.7-ddec4`)

| Target | Operating points | Source | Confidence |
|---|---|---|---|
| Power, torque and fuel rate | Per 2000 MY rating code (330–500 hp): rated power at 1800 or 2100 rpm and peak torque at 1200 rpm, with fuel in mm³/stroke and lb/h at both points; SAE gross; torque unit not printed, lb-ft assumed | [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3] [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.4] | B |
| Reference rating | 430 hp at 2100 rpm, 1,450 lb-ft at 1200 rpm (M915A3) | [src:army-tm-9-2320-302-34-m915a3 p.40] [src:army-tm-9-2320-302-34-m915a3 p.41] | B |
| Sibling 14.0 L generator set 6063HV35 | 1800 r/min: BSFC from 10 to 100 % load; at 490 bhp heat to coolant 7950 Btu/min, to charge air 5150 Btu/min, radiated 3950 Btu/min, air flow 1105 cfm, exhaust 2903 cfm at 944 °F, intake manifold pressure 62 in. Hg (gauge inferred); friction power left blank | [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.1] [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.2] [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.3] | C; scaling only |

Checkable: torque and BSFC (from fuel rate and power) at two points per rating. Not
checkable on the 12.7 L: airflow, boost, exhaust temperature and heat rejection; no truck
rating publishes them. With two points per rating, the hold-out rule applies across the rating
codes of the family.

Roles (M7, the milestone that added engines 2 and 3): calibration on the reference rating's two
points (code 1167) and code 1164 at 1800 rpm, which fit the efficiency factor `η_cal` (a
quadratic in speed), the burn duration and, on the design air flow, the intake discharge
coefficient; every other standard-power point held out; the low-power codes 1132–1136
reported (at equal speed and fuel they publish 7–11 % less power), and the premium codes
1152–1161 reported as the sibling `ddc-s60-12.7-ddec4-premium`. The basis of the premium split
is that the 2000 EPA certification lists injector 5236952 and six turbocharger part numbers for
the premium codes, none of which is in the standard-power group's list
[src:epa-hd-highway-certification-archive-ddc-series-60-12-7l-1998-2003 p.1]. Corrected after
the assumption audit ([audit report](reports/audit-ddc-s60.md), Section 7): this document gave
forged-steel pistons and closed-end rods as the basis; the standard-power M915A3 engine has the
closed-end rod build as well [src:army-tm-9-2320-302-34-m915a3 p.376], so pistons and rods do not
separate the two groups.

The turbocharger is the maker's catalogue map of the Garrett GT4294 731376-1
[src:garrett-gt4294-731376-1-catalog-sheet-2005 p.1], with ranged transfer factors to the fitted
unit ([turbomachinery design](design/turbomachinery.md)). Boost and compressor outlet
temperature are therefore predictions of the map, not calibration targets; nothing is published
for them on a 12.7 L rating. Corrected after the assumption audit: before it a compressor
efficiency scale and a turbine flow scale on a scaled reference map were fitted to a design boost
and compressor outlet temperature taken from the 14 L sibling, which was fitting the model to its
own design assumptions.

Result ([audit report](reports/audit-ddc-s60.md), Section 11; test
`crates/esim-bench/tests/m7_ddc_s60.rs`): **all 25/25 held-out standard-power rows pass**
(**10 distinct `(rpm, torque, bsfc)` operating points**; torque −1.21 to +1.53 %, with
algebraically inverted BSFC −1.51 to +1.22 %). All 25 rows run at the 3 calibration speeds
(1200, 1800, 2100 rpm), so they test fuel-level scaling across 330–470 hp ratings rather than
speed extrapolation (see the baseline comparison below). With the radial-turbine efficiency
parabola (`E9`: `BSR_opt = 0.707`, `r0 = 2.0`), the M915A3 cylinder kit's `16.5:1` compression
ratio (`D3`), the unified heavy-duty Chen–Flynn slopes (`A37`, `D6 = −130 kPa`), and the
bounded wall-heat fit, **`η_cal` sits strictly inside its physical bound `(0, 1]`** at every
calibration speed (`0.983` at 2100, `0.990` at 1800, `0.948` at 1200 rpm; friction share
`7.8 %` at rated; 1200 rpm smoke margin `1.282`). Separately, on the 20 thresholded
`Role::Reported` non-standard torque rows evaluated by `validate_variant`, **11/20 fail ±3 %
torque**: all **8/8 low-power rows** (`1132–1136`, which declare 7–11 % less power at equal
fuel) miss at `+4.10` to `+12.51 %`, and **3/12 premium-hardware rows** (`1152/1157/1161`
rated, distinct injector `5236952` and turbos) exceed ±3 % at `+3.28 %`.

### Navistar DT 466 EPA04 (`navistar-dt466-epa04`, `navistar-dt466-epa04-245hp`)

| Target | Operating points | Source | Confidence |
|---|---|---|---|
| Rating | Ten ratings 210–300 hp, all at 2300 rpm; peak torque and its speed; high and low idle; base 12NPL 210 bhp at 2300 rpm, 520 lbf·ft at 1400 rpm | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601] to [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.620] | A |
| Full-load pressures | Per rating at rated speed and at peak torque: intake manifold boost with tolerance (12NPL 152 ± 14 and 90 ± 14 kPa), exhaust back pressure (170 and 95 kPa), ICP (23 ± 1 and 17 ± 1 MPa), minimum fuel and oil pressure, sensor voltages; all gauge | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602] to [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.620] | A |
| Cooling | Radiator water temperature differential 3–7 °C at full load | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602] | A |
| Certification | FTP NMHC+NOx, PM and CO per family | [src:carb-eo-a-004-0290-navistar-dt466-2004 p.1] [src:carb-eo-a-004-0297-navistar-dt466-2005 p.1] | B; trend-level |
| Fuel rates | Per rating at rated power and at peak torque, in mm³ per stroke and lb/h; the two columns agree at a fuel density of 844 kg/m³ | [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] | B |

Checkable: torque, BSFC and boost at rated speed and at peak torque, per rating. The printed
±14 kPa boost tolerance is wider than the ±5 % threshold and is reported next to it. Exhaust
back pressure and ICP have no threshold in the table above; they are compared and reported.
Not checkable: airflow, exhaust temperature and heat rejection; no EPA04 source gives them. The
rated speed is 2300 rpm (Appendix A, canonical), not the 2600 rpm of the engine description
tables ([pitfalls](pitfalls.md)). Corrected after the assumption audit: this document said that
no fuel rate is published and BSFC is not checkable; the EPA certification archive prints the
fuel rate of every rating at both points.

Roles (M7, revised by the audit, [audit report](reports/audit-navistar-dt466.md), Section 2):
calibration ratings 12NPL, 12NPN, 12NPP, 12NPT and 12NPV; held out 12NPM, 12NPR, 12NPS, 12NPU
and 12NPX. The published fuel rate is the controller's full-load fuel at every rating, so torque
is a model output. One burn-duration scale per variant (assumption N25) is fitted so that the
mean torque error over the calibration ratings is zero; the compressor efficiency scale and
the turbine's efficiency loss are fitted to the mean published boost of the calibration ratings.
Two held-out checks are new: torque at the published fuel (±3 %) and BSFC (±4 %) at the ten
held-out points; at one point they are one comparison seen twice. The full-load EGR fraction is
an uncited assumption (N32; 0.15 at rated, 0.03 at peak torque).

Result ([audit report](reports/audit-navistar-dt466.md), Section 11; test
`crates/esim-bench/tests/m7_dt466.rs`): with the two-speed linear burn-duration law (`N25`),
radial-turbine parabola (`N27`), unified Chen–Flynn slopes (`A37`), and inline-6 rubbing
friction constant fitted to measured Scania 12.7 L DC13 inline-6 data (`A44 = −57 kPa`,
eliminating negative idle friction and restoring 1400 rpm FMEP from 0.08 to 0.83 bar),
**all 10/10 held-out boost checks pass** (20/20 overall, largest −3.75 %; note that each solve
forces exhaust back-pressure `p_em` to the EBP line fitted across the calibration ratings and
assumes full-load EGR `N32`). Torque and BSFC at published fuel are one comparison per point (10
independent held-out points across both variants, not 20): **5 of 10 pass ±3 % torque**
(9 of 10 sit inside ±4 % BSFC; only `12NPR` rated sits outside ±4 % at −4.16 %), and
`12NPU` peak torque passes at −2.63 %. **Torque at published fuel (±3 %)** misses at 5 of 10
held-out points (`12NPM` rated −3.42 %, `12NPR` rated +4.34 %, `12NPR` peak +3.01 % with BSFC
−2.92 % and boost +0.57 %, `12NPS` rated +3.85 %, `12NPX` rated +4.01 %); all five reflect
documented primary-source EPA filing structure (`12NPL`/`12NPM` declare identical 90.94 mg/stroke
rated fuel for 210 vs 220 hp, a 4.76 % spread; `12NPS`/`12NPT` declare identical 108.47 mg/stroke
rated fuel for 245 vs 255 hp, a 4.08 % spread
[src:epa-hd-highway-engine-certification-archive-1996-2011 p.1]; `12NPR` and `12NPX` are
High-Torque ratings carrying +4–5 % peak-power fuel above 2300 rpm rated power
[src:international-cge-533-2-dt466-dt530-brochure-2002 p.3]). The boost verdict depends on
N32 (sensitivity in the report). At stabilised no-load low idle (700 rpm) and high idle (full
pedal), closed-loop HEUI ICP and engine oil pressure satisfy EGES-270-1 Appendix A
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602] (`4.5 ± 0.5 MPa` ICP and
`>= 205 kPa` EOP at low idle; `15 ± 2 MPa` ICP and `>= 480 kPa` EOP at high idle, tested in
`crates/esim-run/tests/dt466.rs::low_and_high_idle_meet_eges_270_1_appendix_a`).

### Summary

| Quantity | Deere 4045HF285 | Series 60 12.7 L | DT 466 EPA04 |
|---|---|---|---|
| Full-load torque | 8 points | 2 per rating | 2 per rating |
| BSFC | 8 points | 2 per rating | 2 per rating |
| Intake airflow | rated | — | — |
| Boost pressure | rated | — | 2 per rating |
| Exhaust temperature | rated | — | — |
| Heat rejection to coolant | rated | — | — |
| Friction power | rated | — | — |

Post-audit physics resolutions (counting clean held-out checks only; post-hoc model-selected
rows, broad sanity checks, and prescribed-fuel BSFC are reported separately): Deere 4045HF285
(**6/6** clean held-out checks, plus 8/8 crank-angle M6 speeds from 2200 down to 1000 rpm),
Deere Interim Tier 4 (**11/11** cross-curve ratings / **55/55** checks across 10 distinct
operating points at the published 56 °C dyno test-cell CAC outlet, of which the 6 non-2400 rpm
curves / 5 distinct points / 30 checks were not used in selecting `I6`), and Series 60 12.7 L
(**25/25** held-out standard-power rating rows covering 10 distinct `(rpm, torque, bsfc)`
points at the 3 calibration speeds, `η_cal ∈ [0.948, 0.990]`) pass every checked row. DT 466
EPA04 passes **10/10** held-out boost checks (20/20 overall, conditioned on `N32`) and **5/10**
held-out torque checks (`12NPU` peak passes at −2.63 %; 9/10 held-out rows sit inside ±4 %
BSFC, with `12NPR` rated at −4.16 %).

### Baseline comparison (trivial fuel-efficiency fits vs. 0D physics)

When fuel per cycle is prescribed from a published rating table, full-load torque on smooth
interior or calibration-speed points is an easy target for a trivial curve fit. Comparing the
0D simulator against simple linear baselines separates interpolation from real physics
predictions:

| Engine | Clean held-out checks | Torque: 0D simulator vs. trivial baseline | Independent outputs the baseline cannot predict |
|---|---|---|---|
| Deere 4045HF285 T3 | 6/6 (4 torque speeds + coolant heat + exhaust temp; friction, energy residual, and coolant temp reported separately) | 0D sim max `2.04 %` (RMS `1.44 %`) vs 2-param `T/q = a + b·rpm` max `1.50 %` (RMS `0.98 %`) on 2000/1600/1400/1000 rpm. On smooth interior full-load torque alone, a straight line matches the simulator. | Coolant heat rejection `+4.38 %` (crank-angle Woschni), exhaust temp `−2.2 K`, exhaust volume flow `−1.89 %`. (Post-hoc reported: 2200 rpm motored friction `−5.76 %` used in model selection `f2989ca`, energy residual `−1.36 kW`, thermostat coolant temp `+3.8 K`.) |
| Deere 4045HFC92 IT4 | 55/55 rows across 11 curves (10 distinct points; 6 non-2400 rpm curves / 30 checks uninspected during `I6` selection) | 0D sim max `2.07 %` (RMS `1.39 %`) vs constant `T/q` from Curve C max `+13.33 %` (RMS `7.70 %`) across 63–102 kW / 1800–2400 rpm. | Boost max `2.7 %` (±5 %), intake air flow max `3.3 %` (±5 %; five 2400 rpm curves inspected when clamping `I6 = 0.20`), exhaust temp max `34 K` (±40 K), coolant heat max `9 %` (±10 %). |
| Detroit Diesel Series 60 12.7 L | 10 distinct standard-power points (25/25 rows, all at 1200/1800/2100 rpm); 11/20 reported non-standard torque rows fail | 0D sim `−1.21 %` to `+1.53 %` (RMS `0.69 %`) vs 3-speed `T = k(rpm)·q` `−0.68 %` to `+2.21 %` (RMS `0.74 %`) on standard-power codes. Separately, 8/8 reported low-power rows fail (`+4.10` to `+12.51 %`) and 3/12 premium-hardware rows fail (`+3.28 %`). | Sibling part-load sweeps (DDC 6063HV35 within `−3.5 %`; SwRI within `−8.3 %` at 1407–1867 rpm, documented `−12.9 %` miss at 1179 rpm / 25 % load from `D6 = −130 kPa`); boost and compressor outlet predictions from the Garrett GT4294 map. |
| Navistar DT 466 EPA04 | 20 (10 boost + 10 torque across 210 hp & 245 hp) | **Per-speed baseline beats the 0D simulator on torque:** 0D sim passes **5/10** inside ±3 % (max `4.34 %` on 210 hp / `4.01 %` on 245 hp) vs per-speed `T = k(rpm)·q` passing **9/10** (max `2.69 %` on 210 hp / `4.09 %` on 245 hp). The EPA filing's `4.08–4.76 %` same-fuel spread explains `12NPS` rated (`+4.09 %` linear vs `+3.85 %` 0D), whereas on High-Torque ratings (`12NPR` `+4.34 %` vs `+2.48 %` linear, `12NPX` `+4.01 %` vs `+1.84 %` linear) and `12NPM` (`−3.42 %` vs `−2.69 %` linear) the 0D model's efficiency rises too steeply with fuel load relative to Navistar's High-Torque timing/EGR calibration. | **10/10 held-out boost checks** (20/20 overall, max `−3.75 %`, with exhaust back-pressure forced to the calibration-fitted EBP line and assumed EGR `N32`), plus closed-loop low/high idle HEUI ICP and oil pressure (`EGES-270-1` Appendix A). |

Part-load data exists for none of the three exact ratings, so the part-load success criterion
of the [charter](charter.md) is cross-checked against published sibling datasets and reported
separately from the primary full-load acceptance targets (`crates/esim-bench/tests/part_load_bench.rs`):

- **Series 60 12.7 L vs DDC 6063HV35 14 L genset (1800 rpm, 25 to 100 % load)**
  [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.1]: normalized BSFC ratios
  track the published standby/prime midpoints within −3.5 % (75 % load), −2.4 % (50 % load),
  and −2.5 % (25 % load).
- **Series 60 12.7 L vs SwRI / EPA 40-point part-load map (14 L sibling, 1179 to 1867 rpm)**
  [src:epa-420-r-08-005-pems-measurement-allowance-2008 p.470]: normalized BSFC ratios track
  within −1.8 to −6.3 % at 1867 rpm and −0.8 to −8.3 % at 1407 rpm. At 1179 rpm and 25 % load
  the model under-predicts the light-load BSFC rise by −12.9 % (ratio 0.972 vs published 1.117)
  because the assumed negative Chen-Flynn intercept `D6 = −130 kPa` pushes FMEP near the `0 Pa`
  floor at low piston speed (`6.29 m/s`); with `D6 = −130 kPa`, `η_cal` already peaks at
  `0.9903` at 1833 rpm, so raising `D6` pushes `η_cal` past `1.0` unless accompanied by a
  measured 12.7 L boost/friction curve or J1939 friction-torque broadcast.
- **Deere 4045HF285 vs Nebraska/OECD Test 2417 (Deere 6330 4045 tractor, 23 to 100 % PTO load)**
  [src:nttl-s629-john-deere-6330-2007 p.2]: flywheel BSFC rises monotonically as load drops
  (238.8 to 366.1 g/kWh across 87 to 23 % load), tracking below PTO BSFC as expected because
  the tractor PTO carries fixed driveline parasitic loss that inflates low-load PTO BSFC.

## Sensors, controller and faults

- Sensor transfer functions reproduce the documented tables exactly at the tabulated points.
- Each diagnostic sets its fault code under the documented condition and does not set it
  outside the enable conditions.
- Each documented fault reaction (substitution, derate, shutdown) occurs, with its documented
  timing.
- Each injected engine fault produces the symptoms the troubleshooting documentation lists.
- **Deere 5055E CAN capture cross-check (`crates/esim-run/tests/hardware_can_capture.rs`):**
  parses the committed capture tables `engine-dm1.toml`
  ([src:tractorhacking-can-data-5055e-checkengine-1of3]) and `engine-controller-messages.toml`
  ([src:tractorhacking-can-data-5055e-idle10sec]) directly. The 5055E is a later-generation Deere
  tractor ECU (not a 4045HF285 Level 16 ECU) whose capture also informed the Deere message-set
  config (J11/J12). Unplugging the oil-pressure sensor (`oil_p`, `open_signal`) on Deere Tier 3
  matches the parsed capture on arbitration ID (`1CFECA00`), 1.0 s period, amber/red lamp bits
  (`AWL = 01`, `RSL = 00`), flash byte (`0xFF`), SPN 100, and FMI 4 while staying silent on DM1
  while healthy, alongside three documented SAE J1939-73 vs 5055E differences in our 8-byte
  `C7FF64000401FFFF` frame (unused MIL/Protect `0xC3` vs `0x00`, OC `1` vs `0`, 8-byte `0xFF`
  padding vs 6-byte DLC).

Documented tables per engine: the DT 466 prints voltage or resistance tables for its
thermistors and pressure sensors [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.401]
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.510]. The Series 60 prints only
the 5 % and 95 % fault thresholds of its sensors
[src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.252]. The Deere Level 16
prints no sensor transfer function; the Interim Tier 4 tables are sibling data and are not
targets for the Tier 3 engine. Fault reactions are documented in the Deere derate table
[src:deere-ctm502-level16-hpcr-2015 p.856], the Series 60 protection delays
[src:ddc-6se483-series-60-service-manual-2004 p.995] and the DT 466 sensor default values
[src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.401].

## Degradation

Wear and fluid-ageing states are calibrated to manufacturer service intervals under stated duty
and cross-checked against published oil-analysis and fleet oil-consumption datasets where those
exist (`crates/esim-maint/tests/field_wear_validation.rs`):

- **Deere 15W-40 used-oil viscosity**
  [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012 p.1]
  [src:deere-cf-wear-metals-contaminants-reference-guidelines-2010 p.1]: simulated viscosity at
  100 °C reproduces the fresh oil band (`15.60 cSt` vs `15.1–16.0 cSt` in Deere's 2012 Plus-50 II
  table and `15.1–15.7 cSt` in the 2010 table), sits inside the 2012 Plus-50 II 125 h band at
  `13.51 cSt` (`12.5–13.7 cSt`, matching the Plus-50 II fresh oil spec sheet modelled in
  `wear.toml`), while missing the older 2010 generic 15W-40 125 h row (`12.5–13.5 cSt`) by
  `+0.01 cSt` (test threshold history documented in [assumption audit](reports/assumption-audit.md)
  Section 10). It also reproduces thinning under 3 % fuel dilution (`12.75 cSt`) and brackets
  Deere's `16.1–17.5 cSt` high-soot band at 3 % soot across the `DG13` range `[2, 13]`
  (`15.06–18.21 cSt`).
- **Series 60 make-up oil consumption**
  [src:nrel-br-540-31363-ralphs-ec-diesel-truck-fleet-2003 p.19]: simulated highway make-up oil
  consumption (`0.000281 qt/mi` at 60 mph) sits inside the `0.0002–0.0003 qt/mi` range measured
  across NREL's 20-truck Ralphs Series 60 430 hp fleet study.
- **Navistar DT 466 550 h used-oil analysis and fuel cap**
  [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.3]
  [src:international-cge-533-2-dt466-dt530-brochure-2002 p.2]: across both 210 hp and 245 hp
  variants over the 550 h OEM interval under OEM and C1 vocational duties, simulated 15W-40 oil
  stays inside Navistar IK1200776 abnormal limits (`13.39–13.92 cSt` vs `12.0–16.5 cSt`,
  `0.68–1.31 %` soot vs `<= 4.0 %`, `3.50–6.39 mg KOH/g` TBN vs `>= 3.5`), while 550 h fuel
  burn (`12,945–14,896 L` on C1 and `24,361–28,205 L` at continuous rated load) illustrates why
  high-load fleets hit the brochure's `2,100 US gal` (`7,949 L`) fuel-based oil change cap
  before 550 h.
- **Deere Interim Tier 4 DPF ash life** (`crates/esim-maint/tests/dpf.rs`): on the 8 in
  substrate drawing, worst-case fleet ash accumulation reaches the cleaning threshold around
  `~2700 h` against the maker's `3000 h` minimum ash service interval.

None of the three manufacturers publishes overhaul life or B10/B50 survival curves, and none of
the 18 wear states has been validated against field teardown datasets for these exact engines.
The reference points are the OEM service intervals
[src:deere-omrg37407-powertech-e-operators-manual-2018 p.91]
[src:ddc-6se483-series-60-service-manual-2004 p.1737]
[src:navistar-1171809r5-dt466-dt570-ht570-operation-maintenance-manual-2005] and the used-oil
limits in [degradation](references/degradation.md). Maintenance optimisation outputs should
therefore be read as calibrated policy and sensitivity comparisons under assumed cost ratios,
not as empirically validated B10/B50 engine overhaul-hour predictors.

## Performance

Speed targets follow from the uses in the [charter](charter.md); they were set before the M9
optimisations and are measured on release builds, one run at a time on an otherwise idle
machine, with the machine left unnamed. "Real-time factor" is simulated time over wall time of
an as-fast-as-possible run; a tick is 1 ms. The [M9 report](reports/m9-performance.md) has the
baseline, the measurements and the profiles.

| Use | Workload | Target | Rationale |
|---|---|---|---|
| Software testing, live bus, mean-value level | `m4-roundtrip` (120 s, sensors, controller, J1939), as fast as possible | real-time factor ≥ 5 | TT3 allows 1 ms tick-start lateness at the 99th percentile; a tick that computes in at most a fifth of its period leaves 0.8 ms for scheduling delays |
| Software testing, live bus, crank-angle level | the same scenario at `level = "crank_angle"` (30 s) | real-time factor ≥ 1.25 | a crank-angle live run must keep up with wall time; 20 % headroom absorbs the cycle-to-cycle variation of the tick cost |
| Software testing, live timing | TT3 on `vcan0` with ordinary background load (half of the hardware threads busy) | TT3's limits (sensors design 10.3) in five consecutive runs | the pacer must hold its limits on a general-purpose kernel, not only on an idle machine |
| Fault discrimination | the isolability matrix (`esim-harness matrix`: 180 runs of 65 s, 164 mean-value and 16 crank-angle) with 16 parallel runs | ≤ 3 min wall time | a full campaign is re-run after every model change; minutes keep that in the edit loop |
| Maintenance intervals | fleet optimisation (`esim-maint optimise`: 200 units per policy and duty) with every hardware thread | ≤ 60 s wall time | each policy comparison and each sensitivity row repeats it |
| Maintenance intervals | multi-rate check against brute force (`esim-maint check`) | ≤ 120 s wall time | it is re-run with every change to the wear coupling |

Results must not move outside their stated tolerances: a change that alters rounding is
justified in the design document, every report number stays within its tolerance and every
regression and golden test stays green.
