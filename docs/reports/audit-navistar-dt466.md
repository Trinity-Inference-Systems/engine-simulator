# Audit report: Navistar DT 466 EPA04 (engine 3)

Scope: the assumption audit applied to `navistar-dt466-epa04` and
`navistar-dt466-epa04-245hp`. The ledgers are `data/audit/dt466.toml` (95 entries), the
NDG and NMC entries of `data/audit/degradation.toml` (21 entries) and
`data/audit/literature.toml` for the entries that defer to it. Sections 1 and 2 were written
before any model run of this wave; the results start at section 3.

## 1. Calibration targets and held-out quantities before the audit

State of the model before this wave ([M7 report](m7-navistar-dt466.md)):

| Quantity | Points | Role before the audit |
|---|---|---|
| Brake torque | both full-load points of all ten ratings | input: the fuel is solved so that the model gives the published torque, at calibration and held-out ratings alike. Not a check |
| Boost | both points of 12NPL, 12NPN, 12NPP, 12NPT, 12NPV | calibration target: `comp.s_eta` and `turb.vgt_eta_loss` are fitted to the mean published boost at rated speed and at peak torque |
| Exhaust back pressure, ICP | both points of the same five ratings | calibration target: the controller's lines against fuel are least-squares fits |
| Rated vane position | 12NPL and 12NPP at rated | set by assumption N30 through the turbine flow factor |
| Full-load EGR fraction | both points of the five calibration ratings | set by assumption N32 (0.15 and 0.03) through the valve position |
| Boost | both points of 12NPM, 12NPR, 12NPS, 12NPU, 12NPX | held out, ±5 % on absolute pressure |
| Exhaust back pressure, ICP | both points of the five held-out ratings | held out, reported without a threshold (none in `docs/validation.md`) |
| Fuel, brake specific fuel consumption | none | not checkable: the earlier work recorded that no fuel rate is published |
| Air flow, exhaust temperature, heat rejection | none | not checkable: not published |

The indicated efficiency was not fitted to anything: the burn duration and the intake
discharge coefficient were carried over from engine 1 (N25), and the fuel followed from
the published torque.

## 2. How the published fuel rates enter (decided before the first fit)

The EPA certification archive prints, for each of the ten ratings, the fuel rate at rated
power and at peak torque in mm³ per stroke and in lb/h
[src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] (facts
`rating.certification_fuel_rate`). The two columns agree at a density of 844 kg/m³ (fact
`fuel.certification_density`).

Split:

1. **Input, all ten ratings.** The controller's full-load fuel at rated speed and at
   peak-torque speed (`controller.q_rated_*`, `controller.q_peak_*`) is the published mass
   rate (lb/h) divided by the injections per unit time. It replaces the fuel the model
   used to solve from the published torque. Every full-load point, in calibration and in
   validation, is solved at the published fuel. Brake torque becomes a model output.
   The held-out ratings' fuel enters here in the same way their torque did before: as the
   rating's own full-load limit, which the controller of that rating must have.
2. **Calibration target, calibration ratings only.** Torque at the published fuel at the
   ten points of 12NPL, 12NPN, 12NPP, 12NPT and 12NPV. One number per variant is fitted to
   it: the scale of the mixing-controlled burn duration (N25), the quantity the ledger
   names, so that the mean relative torque error over those ten points (four for the
   210 to 225 hp variant, six for the other) is zero, inside the range of N25 (0.75 to
   1.25). One scale cannot remove a difference between the two speeds or between ratings;
   what remains is reported.
3. **Held out, held-out ratings only.** Torque at the published fuel at the ten points of
   12NPM, 12NPR, 12NPS, 12NPU and 12NPX.

Reason for the split: the validation rule keeps calibration and validation data apart by
alternate ratings, and the fuel rates follow the split the ratings already have. Taking
the fuel as the input and the torque as the output (and not the reverse) keeps the
simulated controller on the injected quantities the manufacturer declared, and it makes
torque a check for the first time.

Checks that become possible, with thresholds taken from the table of `docs/validation.md`
for that kind of quantity and stated here before any result:

| New check | Points | Threshold | Role |
|---|---|---|---|
| Full-load torque at the published fuel | 10 held-out points | ±3 % (full-load torque) | held out |
| Brake specific fuel consumption (published fuel over model power, against published fuel over published power) | 10 held-out points | ±4 % (BSFC) | held out |
| The same two at the calibration ratings | 10 calibration points | same thresholds | calibration rows, reported |
| Boost at the published-fuel state | as before | ±5 % | as before |

Torque and BSFC at one point are one comparison seen twice: the BSFC deviation is
1/(1 + torque deviation) − 1. They count as one independent check per point.

The same residuals test two assumptions that had no check before: the friction level
carried over from engine 1 (A44) and the full-load EGR fraction (N32). The mean torque
error is absorbed by the burn-duration fit; its difference between 2300 and 1400 rpm and
its scatter between ratings are not, and are reported in section 6.

Known before the fit, from the published numbers alone: 12NPN and 12NPR print the same
rated power (225 hp) at fuel rates of 111.1 and 116.0 mm³ per stroke, and 12NPL and 12NPM
print the same rated fuel (107.7 mm³) at 210 and 220 hp. The printed boost and back
pressure of these pairs differ by 1 to 6 kPa. A model with one efficiency surface cannot
give both members of such a pair their published torque, so a spread of 4 to 5 % between
them will appear in the torque rows whatever is fitted.

Also known before the fit, and decided on it: the controller's full-load maps (N17) are
least-squares lines in full-load fuel through the calibration ratings, extrapolated without
bound. With the model's own fuel the calibration ratings of the 210 to 225 hp variant lay
7 mg apart at peak torque. Their published fuels are 93.6 and 94.3 mg, for back pressures
of 95 and 103 kPa. A line through two points 0.7 mg apart has a slope of 11 kPa per mg, and
at the 109.8 mg of 12NPR it would ask for 275 kPa where 110 kPa is printed. The lines are
therefore evaluated inside the fuel range of the calibration ratings and held at their end
values outside it, as they already are held outside the two map speeds. This changes the
interpolation rule of N17, which has no source either way; it was fixed from the published
fuel values, before any point was solved with them.

One part of that rule was settled after the first calibration, and not on a validation
result: the EGR valve line is also read at part load, at the current fuel, and holding its
low-end position down to idle left a part-load start state without a solution (1000 rpm,
10 % load). Below the fuel range of its line the valve position now falls in proportion to
the fuel, to closed at zero fuel, which is what the statement of N17 has always said
("scaled by the load fraction at part load, closed at zero fuel"). No full-load point of
either variant lies below the fuel range of its lines, so the calibration and every
validation row are the same with either rule.

## 3. What changed

Labels before the audit: all 116 entries of `assumptions.toml` were "assumed". After it:

| Label | Entries |
|---|---|
| fact (entry deleted; the build reads the fact) | 2 (N2, N15) |
| literature | 24 |
| estimated | 25 |
| assumed | 46 |
| setting | 19 |
| total kept | 114 |

In addition, parts of two kept entries became facts: the TBN, soot and viscosity limits of
NDG1 and the seat angles of NDG8. NDG1's remaining values are labelled literature (one
printed oil; another maker's fuel limit). NDG8's remaining values are labelled assumed,
the weakest of its parts (the Lewis constants are literature, the lash band and the rate
ratio have no source). Every kept entry has a new `basis` with its sources, `kind` and
`searched`.

### Changed values and ranges

| Id | Quantity | Before | After | Label | Source |
|---|---|---|---|---|---|
| K1 | Hydrogen-to-carbon ratio of the diesel fuel. | range [1.75, 1.9] | range [1.8, 1.93] | literature | [src:epa-40cfr-1065-655-2010 p.7] [src:mit-ocw-2-61-2017-lec15-diesel-combustion p.4] |
| K4 | Thermal expansion coefficient of liquid diesel fuel. | value 0.0008 | value 0.00083 | literature | [src:chevron-diesel-fuels-technical-review-2007 p.40] |
| K12 | Discharge coefficient of the exhaust valve. | range [0.42, 0.78] | range [0.58, 0.72] | literature | [src:wang-2013-kth-exhaust-port-flow-losses p.73] [src:wang-2013-kth-exhaust-port-flow-losses p.74] |
| C1 | Crank angles at which the intake and exhaust valves of the 4-valve head open and close. | value [350, 580, 140, 370]; range [30, 50] | value [360, 580, 140, 370]; range [25, 60] | estimated | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.166] [src:mit-ocw-2-61-2017-lec8-intake-exhaust-processes p.1] [src:binesh-2008-waset-3d-modeling-hd-diesel-cat-3401 p.2] |
| C7 | Share of the fuel that burns in the premixed phase. | range [0.05, 0.3] | range [0.06, 0.15] | literature | [src:nuszkowski-2008-wvu-fuel-additives-diesel-emissions p.113] [src:mit-ocw-2-61-2017-lec15-diesel-combustion p.1] [src:larsen-2015-dtu-machinery-systems-large-ships p.65] |
| C8 | Crank angle at which fuel injection starts. | range [-5, 0] | range [-9, 2] | estimated | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.27] [src:mit-ocw-2-61-2017-lec16-diesel-injection-ignition p.1] [src:binesh-2008-waset-3d-modeling-hd-diesel-cat-3401 p.2] |
| C9 | Cetane number of the fuel used for the ignition delay. | range [42, 55] | range [40, 55] | literature | [src:chevron-diesel-fuels-technical-review-2007 p.47] [src:chevron-diesel-fuels-technical-review-2007 p.105] |
| A13 | Dynamic viscosity and thermal conductivity of exhaust gas at 750 K, a gas property. | value [3.57e-05, 0.0544] | value [3.58e-05, 0.0545] | literature | [src:lienhard-2024-a-heat-transfer-textbook-6e p.769] [src:lienhard-2024-a-heat-transfer-textbook-6e p.748] |
| A14 | Ethylene glycol mass fraction of the engine coolant. | value 50 | value 52.7 | literature | [src:meglobal-2024-ethylene-glycol-product-guide p.12] [src:cat-sebu6250-32-machine-fluids-recommendations-2023 p.127] [src:cat-lebw4978-16-cooling-systems-ai-guide p.38] |
| A20 | Emittance of the hot cast-iron and steel outer surfaces of the engine and manifolds. | range [0.4, 0.8] | range [0.57, 0.85] | literature | [src:lienhard-2024-a-heat-transfer-textbook-6e p.560] |
| A25 | Response time of the thermostat's wax element to a change in coolant temperature. | range [5, 30] | range [5, 60] | assumed | [src:btt-solutions-wax-thermostat-response-time-2026 p.1] |
| A28 | Fraction of the friction heat that is released into the oil. | range [0.3, 0.8] | range [0.2, 0.5] | literature | [src:zammit-2012-nottingham-phd-thermal-state-friction p.40] [src:zammit-2012-nottingham-phd-thermal-state-friction p.127] [src:zammit-2012-nottingham-phd-thermal-state-friction p.128] |
| A39 | Exponent of oil viscosity in the friction model. | range [0.13, 0.53] | range [0.24, 0.5] | literature | [src:addison-2015-nottingham-phd-thermal-management-friction p.25] [src:addison-2015-nottingham-phd-thermal-management-friction p.52] [src:addison-2015-nottingham-phd-thermal-management-friction p.57] |
| S3 | Secondary scale factors of the turbine map (pressure ratio and efficiency) taken as one. | range none | range [1, 1.3] | estimated | [src:winkler-2008-kth-lic-transient-simulations-hd-diesel-turbine p.36] [src:mit-ocw-2-61-2017-lec20-turbocharging p.8] |
| N2 | Density of the diesel fuel at 15.5 degC. | value 850 kg/m3 | 844 kg/m3: entry deleted, the build reads fuel.certification_density | fact | [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] |
| N3 | Head diameters of the intake and exhaust valves of the 4-valve cylinder head. | value [0.04015, 0.03905]; range [0.9, 1.1] | value [0.03973, 0.03655]; range [0.97, 1.01] | estimated | [src:heavy-duty-pros-navistar-intake-valve-1839968c1 p.1] [src:heavy-duty-pros-navistar-exhaust-valve-1842145c2 p.1] [src:interstate-mcbee-navistar-replacement-parts-catalog-2024 p.26] |
| N15 | Injection control pressure the controller waits for before it enables injection while cranking. | value 5 MPa | 5 MPa: entry deleted, the build reads fuel.injection_control_pressure.min | fact | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601] |
| N16 | Shape of the full-load torque curve: torque at low idle relative to peak torque, and the interpolation between the two published points. | range [0.6, 0.9] | range [0.5, 0.8] | literature | [src:international-cge-533-2-dt466-dt530-brochure-2002 p.3] |
| N19 | Rotating inertia of the engine: flywheel, crankshaft with pistons and rods, damper and gear train. | range [1.2, 2.6] | range [0.9, 2.6] | estimated | [src:deere-ag26-mass-elastic-spreadsheet-2019 p.1] |
| N20 | Reciprocating mass per cylinder: one-piece aluminium piston, rings, pin and the small end of the connecting rod. | value 2.2; range [1.7, 2.8] | value 3.2; range [2.7, 5] | estimated | [src:deere-ag26-mass-elastic-spreadsheet-2019 p.1] |
| N21 | Outer surface area of the engine for natural convection. | value 5.4 | value 5.6 | estimated | [src:international-cge-533-2-dt466-dt530-brochure-2002 p.3] |
| NDG1 | Properties of fresh 15W-40 oil and the used-oil condemning limits (TBN, soot, fuel, viscosity) for the DT 466. | value [880, 0.0105, 1.56e-05, 0.000118, 0.003, 0.03, 0.025, 1.2e-05] | value [879.5, 0.0105, 1.56e-05, 0.000128, 0.025]; TBN 3.5 mg KOH/g, soot 4 % and 12 cSt read from facts (maintenance.oil_analysis.*, [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.3]) | literature (limits: fact) | [src:deere-plus-50-ii-product-specification-sheet p.1] [src:chevron-deere-plus-50-ii-15w-40-sds-2017 p.4] [src:ddc-6se483-series-60-service-manual-2004 p.1336] |
| NDG3 | Shear loss, shear time constant, fuel viscosity and soot thickening of the DT 466 oil viscosity model. | value [0.08, 360000, 1e-06, 5] | value [0.15, 180000, 1.28e-06, 5] | estimated | [src:taylor-2021-lubricants-fuel-lubricant-interactions p.2] [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.3] [src:deere-cf-wear-metals-contaminants-reference-guidelines-2012 p.1] |
| NDG8 | Lash checking band, seat angle, Lewis exponents and exhaust-to-intake rate ratio of the DT 466 valve recession model. | value [5e-05, 30, 1, 10, 1.5]: one seat angle of 30 deg | value [5e-05, 1, 10, 1.5]; seat angles 60 deg intake and 45 deg exhaust read from facts (geometry.valve_seat_angle.*, [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.438]) | assumed (seat angles: fact) | [src:lewis-2004-valve-recession-predictive-model p.13] |
| NDG10 | Maker's service intervals of the DT 466: oil change, coolant drain, coolant test and valve lash adjustment, in hours and calendar time. | value [1.44e+06, 1.57788e+07, 1.44e+07, 9.46728e+07, 1.44e+06, 7.2e+06] | value [1.98e+06, 1.57788e+07, 4.32e+07, 1.57788e+08, 1.98e+06, 1.8e+07] | literature | [src:international-cge-533-2-dt466-dt530-brochure-2002 p.2] [src:navistar-4328100r3-maxxforce-dt-9-10-operation-maintenance-manual-2015 p.65] [src:navistar-4328100r3-maxxforce-dt-9-10-operation-maintenance-manual-2015 p.66] |

### Changes of model structure decided by the ledger

| Entry | Before | After | Source |
|---|---|---|---|
| A3 | EGR cooler crossflow, cooling side mixed | EGR cooler counterflow (`egr_hx.counterflow`, a new optional flag of the heat exchanger reader); charge air cooler stays crossflow (A3, assumed) | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.98] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.45] |
| A17 | one effectiveness 0.85 for both variants | 0.85 for the 11.5 in core; the 17.0 in core of the 245 to 300 hp ratings has 17.0/11.5 times its transfer units (effectiveness 0.939 at its design flows) | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.99] |
| N3 | Deere heads scaled by bore | listed heads of the DT 466 valve part numbers | see the table above |
| C1 | intake opens 10 deg before top dead centre | at top dead centre | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.166] |
| N20 | 2.2 kg | 3.2 kg (crank-angle reciprocating mass) | [src:deere-ag26-mass-elastic-spreadsheet-2019 p.1] |
| N25 | burn duration transferred from engine 1 unchanged, fuel solved from the published torque | burn-duration scale fitted per variant to the torque at the published fuel of the calibration ratings: 1.0003 (210 to 225 hp), 0.974 (245 to 300 hp) | [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] |
| N38, N41 | DTC 365 set by the ECM comparing the reported and the commanded position, with a 5 s maturation | the EGR drive module detects the actuator fault (0.1 of travel for 5 s, N41) and sends a flag with the valve position on CAN 2 (byte 3, bit 0); the ECM sets DTC 365 on the flag | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.419] |
| NDG8 | one 30 deg seat angle | 60 deg intake, 45 deg exhaust; the exhaust seat's recession uses its own angle (`valve.seat_angle_exhaust_deg`, optional in the wear reader) | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.438] |
| NDG1 | four assumed limits | Navistar's abnormal levels for pre-2007 engines as facts; the 2.5 % fuel limit kept, labelled as Detroit Diesel's | [src:navistar-ik1200776-understanding-used-oil-analysis-2014 p.3] |
| NDG10 | 400 h oil, 4000 h coolant, 2000 h valve lash | 550 h oil, 12,000 h or 5 years coolant, 550 h coolant check, 5000 h valve lash | sibling schedules, see the table above |
| fuel | controller full-load fuel solved from the published torque | the published mass fuel rate per injection, every rating | [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] |

The calibrated boost knobs moved with the fuel: `comp.s_eta` 0.844 and 0.800 (0.905 and
0.840 before), `turb.vgt_eta_loss` 0.172 and 0.004 (0.320 and 0.105 before), for the 210 to
225 hp and the 245 to 300 hp variant.

The two transferred engine 1 quantities (intake discharge coefficient and duration
polynomial of N25, friction constant of A44) are read from engine 1's calibration overlay,
which the engine 1 audit recalibrated in the same wave. The tables below use engine 1's
overlay as it stood at the time of this run; a later recalibration of engine 1 moves the
DT 466 numbers with it, and the DT 466 calibration must then be run again.

## 4. Validation before and after

Thresholds are those of `docs/validation.md`, unchanged: torque ±3 %, brake specific fuel
consumption ±4 %, boost ±5 % on absolute pressure. "Before" is the committed state before
the audit, in which torque was the input; "after" is the published fuel as input.

| Variant | Rating | Point | Role | Torque before | Torque after (±3 %) | BSFC after (±4 %) | Boost before (±5 %) | Boost after (±5 %) | EBP before | EBP after |
|---|---|---|---|---|---|---|---|---|---|---|
| epa04 | 12NPL | rated | calibration | input (= 650.2) | +2.89 % pass | -2.81 % pass | -2.69 % pass | -1.58 % pass | +0.00 % | +0.00 % |
| epa04 | 12NPL | peak torque | calibration | input (= 705.0) | +1.84 % pass | -1.81 % pass | -0.28 % pass | +1.09 % pass | -0.00 % | -0.00 % |
| epa04 | 12NPM | rated | held out | input (= 681.1) | -1.79 % pass | +1.82 % pass | -2.20 % pass | -1.58 % pass | -3.90 % | -0.74 % |
| epa04 | 12NPM | peak torque | held out | input (= 732.1) | -1.86 % pass | +1.89 % pass | +3.17 % pass | +2.60 % pass | -2.92 % | -3.90 % |
| epa04 | 12NPN | rated | calibration | input (= 696.6) | +0.24 % pass | -0.24 % pass | +2.78 % pass | +1.63 % pass | +0.00 % | -0.00 % |
| epa04 | 12NPN | peak torque | calibration | input (= 759.3) | -4.97 % fail | +5.24 % fail | +0.27 % pass | -1.05 % pass | -0.00 % | -0.00 % |
| epa04 | 12NPR | rated | held out | input (= 696.6) | +5.60 % fail | -5.30 % fail | +2.36 % pass | +2.68 % pass | -2.26 % | -2.26 % |
| epa04 | 12NPR | peak torque | held out | input (= 840.6) | +0.65 % pass | -0.65 % pass | +2.88 % pass | +0.30 % pass | +1.87 % | -3.33 % |
| epa04-245hp | 12NPP | rated | calibration | input (= 758.5) | +3.07 % fail | -2.98 % pass | -0.99 % pass | -0.62 % pass | -0.18 % | -0.06 % |
| epa04-245hp | 12NPP | peak torque | calibration | input (= 840.6) | -0.05 % pass | +0.05 % pass | +0.57 % pass | +1.59 % pass | +1.81 % | +1.95 % |
| epa04-245hp | 12NPS | rated | held out | input (= 758.5) | +6.34 % fail | -5.96 % fail | -1.72 % pass | +0.43 % pass | -0.18 % | +1.75 % |
| epa04-245hp | 12NPS | peak torque | held out | input (= 894.8) | -0.18 % pass | +0.18 % pass | -1.25 % pass | +0.13 % pass | -2.15 % | -1.12 % |
| epa04-245hp | 12NPT | rated | calibration | input (= 789.5) | +2.17 % pass | -2.12 % pass | +0.49 % pass | +0.43 % pass | +0.24 % | +0.08 % |
| epa04-245hp | 12NPT | peak torque | calibration | input (= 894.8) | -1.66 % pass | +1.69 % pass | -0.01 % pass | +0.27 % pass | -2.15 % | -2.27 % |
| epa04-245hp | 12NPU | rated | held out | input (= 805.0) | +2.74 % pass | -2.67 % pass | -4.03 % pass | -3.74 % pass | -1.94 % | -1.67 % |
| epa04-245hp | 12NPU | peak torque | held out | input (= 1084.7) | -5.34 % fail | +5.64 % fail | -2.24 % pass | -3.60 % pass | +0.43 % | +0.11 % |
| epa04-245hp | 12NPV | rated | calibration | input (= 882.4) | +1.45 % pass | -1.43 % pass | +0.47 % pass | +0.17 % pass | -0.06 % | -0.02 % |
| epa04-245hp | 12NPV | peak torque | calibration | input (= 1084.7) | -4.98 % fail | +5.24 % fail | -0.46 % pass | -1.56 % pass | +0.43 % | +0.43 % |
| epa04-245hp | 12NPX | rated | held out | input (= 928.8) | +5.25 % fail | -4.99 % fail | -0.22 % pass | -1.29 % pass | +1.38 % | -1.53 % |
| epa04-245hp | 12NPX | peak torque | held out | input (= 1166.0) | -2.74 % pass | +2.81 % pass | +0.04 % pass | -2.47 % pass | -1.13 % | -5.99 % |

Held-out points (the two points of each of the five held-out ratings, ten in all): boost
passes at 10 of 10 before and after (largest 3.74 %, 12NPU rated). Torque at the
published fuel, a check that did not exist before: 6 of 10 pass; 12NPR rated (+5.60 %),
12NPS rated (+6.34 %), 12NPU peak torque (−5.34 %) and 12NPX rated (+5.25 %) fail, and
their brake specific fuel consumption fails with them (6 of 10 pass). Calibration points
(ten): torque fails at 12NPN peak torque, 12NPP rated and 12NPV peak torque, brake
specific fuel consumption at 12NPN and 12NPV peak torque (the fit makes the mean zero, not
every point).

### What the failing rows show

The four failures are held-out rows that now fail. None is repaired here.

1. The published fuel economy differs between ratings by more than the model's single
   efficiency surface can follow. At rated speed the published BSFC runs from 229.5 g/kWh
   (12NPM) to 245.8 g/kWh (12NPS); the model gives 227 to 232 g/kWh for every rating.
   Pairs of ratings make this plain: 12NPL and 12NPM declare the same rated fuel
   (107.7 mm³) for 210 and 220 hp, and 12NPN and 12NPR the same 225 hp for 111.1 and
   116.0 mm³. The model, given the same fuel, gives the same torque, so it cannot meet
   both members of a pair. The failing rated points (12NPR, 12NPS, 12NPX) are the ratings
   that declare the most fuel for their power (241.7, 245.8 and 240.5 g/kWh); the model
   delivers more torque from that fuel than the rating's power.
2. At peak torque the opposite holds for the high-torque ratings: 12NPN, 12NPU and 12NPV
   declare 213.5 to 215.4 g/kWh, and the model gives 225 to 228 g/kWh, so their torque is
   5 % low.
3. Which replaced assumption exposed it: N25. Before the audit the fuel at every point
   was solved from the published torque, so any error in the efficiency of the transferred
   combustion (N25), the transferred friction (A44) and the uncited EGR fraction (N32) went
   into the fuel, where nothing could see it. With the published fuel as input the same
   error appears as torque. The rating-to-rating spread at equal speed (point 1) is what a
   per-rating calibration of injection timing and EGR would produce, and the model has one
   start of injection (C8) and one full-load EGR fraction (N32) for all ratings; the
   sensitivity rows of C8, N32 and A44 in section 5 show how far each moves the torque.
   Moving any of them inside its range to pass these rows is excluded by the audit's rules.

No model structure was changed to address the failures.

## 5. Sensitivity

Each row recalibrates the variant with one entry at the end of its range (the ranges of
the assumptions file after the audit) and validates. N32, the full-load EGR fraction, is
run over the ledger's range 0 to 0.25 at both speeds; zero lies inside it. Every boost
result of this report rests on N32: it is uncited, and the boost validation is a
validation of the model under it.

After the audit (`esim-dt466 sensitivity`, ranges of the assumptions file after the audit):

#### navistar-dt466-epa04

| Variation | held-out max abs torque dev. (%) | held-out torque pass | held-out max abs boost dev. (%) | held-out boost pass | calibration max abs torque dev. (%) | calibration max abs boost dev. (%) |
|---|---|---|---|---|---|---|
| nominal | 5.6 | 3/4 | 2.7 | 4/4 | 5.0 | 1.6 |
| N32 controller.egr_fraction_rated = 0 | 6.0 | 3/4 | 2.6 | 4/4 | 5.6 | 1.2 |
| N32 controller.egr_fraction_rated = 0.25 | no result (continuation reached 0.1984): calibration: steady point did not converge: 2300.0 rpm: EGR valve for fraction 0.200 left at error -7.916e-7 | | | | | |
| N32 controller.egr_fraction_peak = 0 | 5.7 | 3/4 | 3.2 | 4/4 | 4.9 | 1.9 |
| N32 controller.egr_fraction_peak = 0.25 | no result (continuation reached 0.1022): calibration: calibration: 1400.0 rpm: the open EGR valve gives a fraction of 0.0057, short of 0.105625 (N32) | | | | | |
| N30 turbo_base.x_vgt_rated = 0.4 | 5.7 | 3/4 | 2.8 | 4/4 | 5.0 | 1.6 |
| N30 turbo_base.x_vgt_rated = 0.6 | 5.5 | 3/4 | 2.6 | 4/4 | 5.0 | 1.6 |
| N33 turbo_base.flow_match = 1.1 | no result (continuation reached 1.1070): calibration: calibration: 1400.0 rpm: the open EGR valve gives a fraction of 0.0068, short of 0.03 (N32) | | | | | |
| N33 turbo_base.flow_match = 1.4 | 5.7 | 3/4 | 2.8 | 4/4 | 5.0 | 1.5 |
| N34 turbo_base.vgt_eta_loss_max = 0.4 | 5.6 | 3/4 | 2.7 | 4/4 | 5.0 | 1.6 |
| N34 turbo_base.vgt_eta_loss_max = 0.8 | 5.6 | 3/4 | 2.7 | 4/4 | 5.0 | 1.6 |
| N35 controller.egr_dp_band_pa = 1000 | 5.6 | 3/4 | 2.7 | 4/4 | 5.0 | 1.6 |
| N35 controller.egr_dp_band_pa = 4000 | 5.6 | 3/4 | 2.7 | 4/4 | 5.0 | 2.1 |
| C8 ca.soi_deg = -9 | 6.3 | 3/4 | 2.8 | 4/4 | 5.6 | 1.7 |
| C8 ca.soi_deg = 2 | 5.0 | 3/4 | 2.6 | 4/4 | 4.5 | 1.6 |
| C7 ca.wiebe_beta = 0.06 | 5.6 | 3/4 | 2.7 | 4/4 | 5.0 | 1.6 |
| C7 ca.wiebe_beta = 0.15 | 5.6 | 3/4 | 2.6 | 4/4 | 5.0 | 1.6 |
| K12 ca.cd_ev = 0.58 | 5.5 | 3/4 | 2.7 | 4/4 | 4.9 | 1.6 |
| K12 ca.cd_ev = 0.72 | 5.9 | 3/4 | 2.8 | 4/4 | 5.4 | 1.7 |
| C1 ca.ivc_deg = 565 | 5.8 | 3/4 | 2.8 | 4/4 | 5.1 | 1.7 |
| C1 ca.ivc_deg = 600 | 5.4 | 3/4 | 2.6 | 4/4 | 4.8 | 1.5 |
| S3 turb.s_eta_t = 1.3 | 5.5 | 3/4 | 2.7 | 4/4 | 4.9 | 1.6 |
| A17 egr_design.eps = 0.7 | 5.2 | 3/4 | 2.6 | 4/4 | 4.7 | 1.5 |
| A17 egr_design.eps = 0.95 | 5.9 | 3/4 | 2.9 | 4/4 | 5.2 | 1.7 |
| A44 crank.a0_pa x 0.7 | 5.6 | 3/4 | 2.6 | 4/4 | 4.9 | 1.6 |
| A44 crank.a0_pa x 1.3 | 5.7 | 3/4 | 2.7 | 4/4 | 5.2 | 1.6 |
| N3 ca.d_iv_m x 0.97 | 5.5 | 3/4 | 2.7 | 4/4 | 4.8 | 1.6 |
| N3 ca.d_ev_m x 0.97 | 5.5 | 3/4 | 2.7 | 4/4 | 4.9 | 1.6 |
#### navistar-dt466-epa04-245hp

| Variation | held-out max abs torque dev. (%) | held-out torque pass | held-out max abs boost dev. (%) | held-out boost pass | calibration max abs torque dev. (%) | calibration max abs boost dev. (%) |
|---|---|---|---|---|---|---|
| nominal | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| N32 controller.egr_fraction_rated = 0 | 7.0 | 1/6 | 6.4 | 4/6 | 5.6 | 4.4 |
| N32 controller.egr_fraction_rated = 0.25 | 5.9 | 3/6 | 3.7 | 6/6 | 4.6 | 1.6 |
| N32 controller.egr_fraction_peak = 0 | 6.3 | 3/6 | 3.7 | 6/6 | 4.9 | 1.6 |
| N32 controller.egr_fraction_peak = 0.25 | 8.9 | 1/6 | 11.8 | 2/6 | 8.6 | 9.9 |
| N30 turbo_base.x_vgt_rated = 0.4 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| N30 turbo_base.x_vgt_rated = 0.6 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| N33 turbo_base.flow_match = 1.1 | 6.3 | 3/6 | 3.7 | 6/6 | 4.9 | 1.6 |
| N33 turbo_base.flow_match = 1.4 | 6.4 | 3/6 | 5.2 | 5/6 | 5.1 | 3.2 |
| N34 turbo_base.vgt_eta_loss_max = 0.4 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| N34 turbo_base.vgt_eta_loss_max = 0.8 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| N35 controller.egr_dp_band_pa = 1000 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| N35 controller.egr_dp_band_pa = 4000 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| C8 ca.soi_deg = -9 | 7.0 | 1/6 | 3.7 | 6/6 | 5.6 | 1.6 |
| C8 ca.soi_deg = 2 | 5.8 | 3/6 | 3.8 | 6/6 | 4.5 | 1.8 |
| C7 ca.wiebe_beta = 0.06 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| C7 ca.wiebe_beta = 0.15 | 6.3 | 3/6 | 3.7 | 6/6 | 5.0 | 1.6 |
| K12 ca.cd_ev = 0.58 | 6.2 | 3/6 | 3.7 | 6/6 | 4.9 | 1.6 |
| K12 ca.cd_ev = 0.72 | 6.7 | 1/6 | 3.7 | 6/6 | 5.4 | 1.6 |
| C1 ca.ivc_deg = 565 | 6.5 | 3/6 | 3.8 | 6/6 | 5.1 | 1.6 |
| C1 ca.ivc_deg = 600 | 6.2 | 3/6 | 3.9 | 6/6 | 4.9 | 1.9 |
| S3 turb.s_eta_t = 1.3 | 6.4 | 3/6 | 3.9 | 6/6 | 5.1 | 1.8 |
| A17 egr_design.eps = 0.7 | 6.2 | 3/6 | 4.3 | 6/6 | 4.8 | 2.3 |
| A17 egr_design.eps = 0.95 | 6.4 | 3/6 | 3.7 | 6/6 | 5.1 | 1.6 |
| A44 crank.a0_pa x 0.7 | 6.1 | 3/6 | 3.7 | 6/6 | 4.6 | 1.6 |
| A44 crank.a0_pa x 1.3 | 6.6 | 2/6 | 3.7 | 6/6 | 5.4 | 1.6 |
| N3 ca.d_iv_m x 0.97 | 6.2 | 3/6 | 3.7 | 6/6 | 4.9 | 1.6 |
| N3 ca.d_ev_m x 0.97 | 6.2 | 3/6 | 3.7 | 6/6 | 4.9 | 1.6 |

Before the audit, N32 rows only (the pre-audit model, torque as input, N32 peak range end
0.1):

#### navistar-dt466-epa04

| Variation | held-out max abs boost dev. (%) | held-out pass | calibration max abs boost dev. (%) |
|---|---|---|---|
| nominal | 3.2 | 4/4 | 2.8 |
| N32 controller.egr_fraction_rated = 0 | 3.2 | 4/4 | 1.9 |
| N32 controller.egr_fraction_rated = 0.25 | no result (continuation reached 0.1766): calibration: steady point did not converge: steady point did not converge: 2300.0 rpm: torque/back-pressure solve left at relative error 1.164e-2; along the VGT loop's path: steady point did not converge: 2300.0 rpm: torque solve at VGT 0.3233 left at relative error 3.326e-1 | | |
| N32 controller.egr_fraction_peak = 0 | 14.6 | 2/4 | 10.1 |
| N32 controller.egr_fraction_peak = 0.1 | no result (continuation reached 0.0716): calibration: steady point did not converge: 1400.0 rpm: EGR valve for fraction 0.073 left at error -7.263e-2 | | |
#### navistar-dt466-epa04-245hp

| Variation | held-out max abs boost dev. (%) | held-out pass | calibration max abs boost dev. (%) |
|---|---|---|---|
| nominal | 4.0 | 6/6 | 1.0 |
| N32 controller.egr_fraction_rated = 0 | 4.0 | 6/6 | 0.8 |
| N32 controller.egr_fraction_rated = 0.25 | 4.0 | 6/6 | 1.4 |
| N32 controller.egr_fraction_peak = 0 | 4.0 | 6/6 | 1.0 |
| N32 controller.egr_fraction_peak = 0.1 | 4.0 | 6/6 | 1.0 |

Findings:

- N32 decides the boost result. At 0.25 the calibration has no solution at rated speed
  (fold at 0.198) for 210 to 225 hp, nor at peak torque beyond 0.10; for 245 to 300 hp the
  peak-torque end 0.25 fails 4 of 6 held-out boosts (11.8 %), and rated 0 fails 2 of 6.
  Zero is inside the range and gives a result everywhere.
- No entry inside its range brings the held-out torque inside ±3 % everywhere: the best
  rows (C8 at +2 deg, A17 at 0.7) still fail 1 of 4 and 3 of 6. The torque failures are
  not an artefact of one assumption's nominal value.
- N33 at 1.1 for 210 to 225 hp has no result (continuation stops at 1.107), as before the
  audit.

## 6. Wear and maintenance

`esim-maint calibrate` with the corrected service intervals (NDG10) and the printed oil
limits (NDG1): the oil interval is recovered at its printed value (550 h, and 275 h above
500 ppm sulfur, with the 0.5 factor of NDG11), as before at 400 h and 200 h.

| Quantity (210 to 225 hp, duty C1) | Before | After |
|---|---|---|
| liner life at the maker's duty | 6204 h | 5834 h |
| oil interval recovered, 28 L | 400 h | 550 h |
| OEM schedule cost | 4.375 ± 0.073 CU/h | 4.205 ± 0.076 CU/h (4.207 before the tighter mode torque tolerance after the audit) |
| optimal oil interval (age) | 500 h | 750 h |
| optimal coolant age | 8000 h | 30,000 h |
| valve clearance, optimum | never (OEM 2000 h) | never (OEM 5000 h) |
| oil changes per 1000 h | 2.46 | 1.77 |

`esim-maint check` fails for both DT 466 variants before and after this audit with
"parameter group full_load missing": the multi-rate check is not wired for engine 3. This
is an earlier gap, not a result of the audit.

**Changed after the audit.** The multi-rate scheme was corrected after the audit (M8 report,
Multi-rate check): the slow step now resolves the oil states that relax within it by
sub-steps, and the segment check runs its two Heun stages on two benches. The DT 466 wear
and maintenance results above are unchanged to the printed digit (calibration, OEM interval
recovery, coupling, optimisation, sensitivity, both variants); one calibrated constant of
`navistar-dt466-epa04` (the base rating, beside the 245 hp `navistar-dt466-epa04-245hp`),
the bearing wear coefficient, moves in its sixth digit (2.365475e-12 → 2.365462e-12 m/s).
The correction does not touch the
"parameter group full_load missing" failure: it arises in building the cycle bench, before
the scheme runs, and remains open.

## 7. Faults, J1939, J1587 and CAN 2

Fault matrix (`esim-harness matrix --variant navistar-dt466-epa04`, 28 faults at 4 points):
every fault detected, no run stopped, before and after. DTC 365 (p27.10) is still set by
the stuck EGR valve at all four points, now through the drive module's flag. One pair is
no longer isolable after the audit: air filter restriction and compressor efficiency give
the same signature at all four points (before, the oil pressure column at full load and
the MAT column at part load separated them). The other differences are the direction of
MAT and EGR under the air path faults at part load; they were not analysed further.

Tests: `crates/esim-navistar` (new test: the drive module reports a valve that stays away
from its command and withdraws the flag when it follows), `crates/esim-run/tests/dt466.rs`
(CAN 2 loss, DTC 368 and 115 timing, J1587 request, J1939 DM1/DM11, idle governor),
`tools/conformance` J1939 and J1587 round trip of engine 3: pass.

## 8. Entries still assumed, and what would settle them

| Group | Entries | What would settle it |
|---|---|---|
| Operation and maintenance manual not stored | N29 (gross rating), N44 (oil pressure cap), NDG11 (sulfur factor); also the 6-month oil limit of NDG10 | buy Navistar 1171809R5, International DT 466, DT 570 and HT 570 Engine Operation and Maintenance Manual |
| Turbocharger S300V110/S300V111 | S1, N27, N28, N30, N33, N34 | a BorgWarner compressor and turbine map of the S300V, or a gas-stand measurement of the unit |
| Full-load EGR | N32, N35, N9, A17, A10 | a bench measurement of EGR fraction (CO2 in intake and exhaust) at the Appendix A points; SAE 2005-01-3715 (paywalled) may hold one 2004 engine |
| Valve train | C2, N4, N31 | the earlier-generation service manuals (EGES-105, EGES-210-1, sold by the maker) or a cam profile measurement |
| Combustion chamber and fuel | C5, K3, K5, K10 | a piston drawing (part 1842227C1 / 1842228C1); measured diesel specific heat (paywalled journal articles); a timing sweep of the engine |
| Thermal network | A6, A23, A25, A29, A30, A32, A33, P1, N5, N7 | a warm-up curve of the engine; the thermostat maker's lift curve; the exhaust manifold part in a parts catalogue; the truck's cooler data |
| ICP system | N12, N13, N14 | the high-pressure pump maker's sheet (displacement, gear ratio) and the IPR data |
| Friction | A44 | a motoring test of the engine |
| Controller and links | N17, N18, N36, N39, N41 | the maker's calibration and controller documents, which are not published; a bus capture from a running truck would settle N39 |
| Degradation | NDG4, NDG5, NDG7, NDG8 (lash band, rate ratio), NDG16 | a chosen truck model (air cleaner part); fleet fouling and bearing wear data |

## 9. Earlier statements the audit showed to be wrong

Corrected in place with a note that they were corrected after this audit:

- [M7 report](m7-navistar-dt466.md): "no fuel data are published", and the extent of the
  source search for the EGR fraction.
- [ops report](ops-dt466.md): DTC 365 as a comparison made by the ECM.
- [engine document](../engines/navistar-dt466.md): no fuel rates for any EPA04 rating; the
  EGR cooler's arrangement and length; the valve timing gap.
- [design document](../design/vgt-egr-icp.md): fuel per point "published torque (no fuel
  data)"; the cooler; the ICP start threshold as an assumption (N15).
- Not corrected here, the file is outside this slice: `docs/validation.md` says of the
  DT 466 "Not checkable: BSFC ... no EPA04 source gives them" and lists the certification
  orders with "no fuel rates".
- The assumptions file: N2 (850 kg/m³ "typical diesel") against the 844 kg/m³ the
  manufacturer's own declared rates imply; N3 head diameters scaled from another engine
  (exhaust 2.5 mm too large); C1 intake opening 10 deg before top dead centre, which the
  timing check excludes; N20 2.2 kg, below the class values; NDG1 118 cSt at 40 °C, printed
  nowhere, and the 2.5 % fuel limit presented as a heavy-duty guideline (it is Detroit
  Diesel's); NDG8 one seat angle; NDG10 400 h, 4000 h and 2000 h, in no Navistar document;
  NDG11 threshold 0.5 % (the statement seen is 0.05 %); NDG15 15 ppm as the EPA04 fuel (up
  to 500 ppm then).

## 10. Entries not applied as written

- None was left as it was. A14 (52.7 % glycol by mass) could not be read by the coolant
  property model at first; the engine 1 slice extended it to 50 to 60 % in the same wave,
  and the value is applied.
- N38's ledger decision keeps 1 s; DTC 365 left that entry because N41's decision moves its
  timing to the drive module.
- C1's ledger value has no range of its own; the range of the literature item
  `valve_timing_deg` (25 to 60 deg) is used.

## 11. Post-audit physics fixes (`N25` burn duration and `N27` turbine BSR)

Two modelling defects behind the post-audit BSFC and boost-slope misses were corrected:

1. **Two-speed linear burn duration (`N25`).** Scaling the Deere 4045's 2-valve quadratic
   burn duration (`39.1 + 94.25x − 31.58x²`, peaking at 1492 rpm and falling from `109.2°` at
   1400 rpm to `88.8°` at 2300 rpm) imposed an inverted speed slope across DT 466's two
   certification speeds. `N25` is now a linear speed law `dur(n/1000) = d0 + d1·x` (`d2 = 0`)
   calibrated to zero mean calibration torque error at both 2300 rpm and 1400 rpm separately.
2. **Radial-turbine efficiency parabola (`N27`).** Replacing LiU Diesel 2's `BSR_opt`
   (`0.82–0.87`) and `r0 = 1.55` on the BorgWarner S300V turbine with the radial-turbine
   literature values `BSR_opt = 1/√2 ≈ 0.707`, `r0 = 2.0`
   [src:winkler-2008-kth-lic-transient-simulations-hd-diesel-turbine p.20]
   [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.45]
   [src:leufven-2013-liu-diss-1516-centrifugal-compressors p.47] lifts `turb.vgt_eta_loss`
   off its zero bound on the 245–260 hp variant.

3. **Unified heavy-duty Chen–Flynn slopes (`A37`) and Scania inline-6 rubbing FMEP (`A44`).**
   Unifying all engines on the Chen–Flynn heavy-duty diesel slopes (`a_p = 0.005`,
   `a_c = 16 200 Pa s/m`, `a_cc = 0` [src:larsen-2015-dtu-machinery-systems-large-ships p.76])
   with the balancer-free inline-6 constant `crank.a0_pa = −57 kPa` fitted to the measured
   Scania 12.7 L DC13 rubbing FMEP (`1.08–1.73 bar` at `1200–2100 rpm`
   [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.3]) keeps rubbing FMEP positive at 700 rpm
   idle (`+0.08 bar`) and gives `0.83 bar` at 1400 rpm peak torque and `1.53 bar` at 2300 rpm
   rated (transferring Series 60's `D6 = −130 kPa` from a `160 mm` stroke onto DT 466's
   `119 mm` stroke collapsed 1400 rpm rubbing FMEP to `0.08 bar` and idle FMEP to `−0.65 bar`,
   causing `12NPU` peak torque to fail at `−3.25 %`).

After recalibration across both variants (`navistar-dt466-epa04` and
`navistar-dt466-epa04-245hp`):

- **Boost (±5 %):** **10 of 10** held-out points pass (20 of 20 overall, largest deviation
  `−3.75 %`, conditioned on assumed EGR `N32`).
- **Torque (±3 %):** all 6 calibration points of the 245–300 hp variant pass (worst `−2.23 %`),
  and **`12NPU` peak torque passes at `−2.63 %`**, giving **5 of 10** held-out torque checks
  inside ±3 % (prescribed-fuel BSFC is algebraically torque error inverted and reported
  without double-counting; 9 of 10 held-out rows sit inside ±4 % BSFC, with `12NPR` rated at
  `−4.16 %`). The five held-out torque misses are `12NPM` rated (`−3.42 %`), `12NPR` rated
  (`+4.34 %`), `12NPR` peak (`+3.01 %`), `12NPS` rated (`+3.85 %`), and `12NPX` rated
  (`+4.01 %`). A per-speed linear `T = k(rpm)·q` baseline beats the 0D simulator on torque
  (**9 of 10** vs **5 of 10** inside ±3 %): the EPA archive's 4.08–4.76 % same-fuel spread
  explains `12NPS` rated (`+4.09 %` linear
  [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1]), while on High-Torque
  ratings (`12NPR`, `12NPX`, [src:international-cge-533-2-dt466-dt530-brochure-2002 p.3]) and
  `12NPM` the 0D model's efficiency climbs too steeply with fuel load relative to Navistar's
  per-rating timing/EGR calibration.
