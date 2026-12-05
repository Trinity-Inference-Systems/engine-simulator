# Navistar DT 466 EPA04 (navistar-dt466-epa04)

Facts are in `data/engines/navistar-dt466/facts/`. Page numbers in citations are file page indices (the `page` of the facts); printed folios of EGES-265-2 and EGES-270-1 are four lower.

Confidence used below: A is the engine manufacturer's document for this variant, B the CARB certification orders, C the turbocharger maker's catalogue and the unverified operation and maintenance manual text. Every statement marked **Assumption** is not from a source and must enter the model as an assumed parameter.

## Variant definition

| Item | Value | Source |
|---|---|---|
| Engine | International DT 466, 7.6 L inline six, 4 valves per cylinder, wet sleeves, one-piece aluminium pistons, fractured-cap rods, 7 main bearings | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.13] [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.14] |
| Model years | 2004 model year and above, S/N 2000001 and above | [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.1] |
| Certification | engine families 4NVXH0466AEA (2004) and 5NVXH0466AEA (2005), DDI, TC, CAC, ECM, EGR, OC | [src:carb-eo-a-004-0290-navistar-dt466-2004 p.1] [src:carb-eo-a-004-0297-navistar-dt466-2005 p.1] |
| Fuel system | International electro-hydraulic generation 2 injection, oil-actuated intensifier injectors, IDM driver | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.13] |
| Air path | BorgWarner S300V variable geometry turbocharger (EVRT), chassis air-to-air charge air cooler, high-pressure cooled EGR mixed after the CAC | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.24] [src:borgwarner-s300v-bv63-navistar-dt-epa04-epa07-cross-reference-2017 p.2] |
| Controls | ECM (Diamond Logic engine controller), Injector Drive Module, EGR drive module; CAN 2 private link between them | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.15] |

Two registry variants share all hardware except the rating-specific parts:

- `navistar-dt466-epa04`: ratings 210, 220, 225 (standard torque) and 225 hp (high torque), unit codes 12NPL, 12NPM, 12NPN, 12NPR; injector 1842576C91; turbocharger 1842216C92, 1842218C92, 1842219C92 (BorgWarner S300V111).
- `navistar-dt466-epa04-245hp`: ratings 245 to 300 hp, unit codes 12NPP, 12NPS, 12NPT, 12NPU, 12NPV, 12NPX; injector 1842577C91; turbocharger 1842337C92, 1842338C92, 1842339C92 (S300V110); keystone intermediate piston ring ("230 bhp and above") [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.441].

Geometry, wear limits, sensors and controller facts are recorded once, under `navistar-dt466-epa04`; the manuals print them for all DT 466 ratings.

Variant boundaries found in the sources:

- The rating appendix is titled "2004 Model Year". The 2005 order lists the same ten models with a CFF suffix [src:carb-eo-a-004-0297-navistar-dt466-2005 p.1]; no 2005 or 2006 rating specifications were found.
- Late in model year 2006 the DT 466 210-245 hp received a 10-lobe gerotor oil pump instead of the 8-lobe pump [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.163].
- Separate catalysed-trap (CTOX) families exist (4NVXH0466AGA, 5NVXH0466AGA); they are not covered by the facts.
- The certified family lists an oxidation catalyst (OC); the service manual describes the catalytic converter or CDPF as "dependent on application" [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.24]. **Assumption:** the baseline simulation has no aftertreatment beyond an optional passive oxidation catalyst with negligible back pressure.

DT 570 and HT 570 (9.3 L) values printed in the same manuals were not recorded.

## Geometry

Known (A): bore 116.6 mm, stroke 119 mm, displacement 7.6 L, compression ratio 16.5:1, firing order 1-5-3-6-2-4, counterclockwise rotation facing the flywheel, dry weight 671 kg [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.13] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.13]. Connecting rod centre distance 219.4-219.5 mm [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.440], cam lobe lift intake 6.68 mm and exhaust 6.91 mm, valve lash 0.48 mm cold [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.437], sleeve protrusion 0.05-0.13 mm, valve spring free length and two test loads, main and rod journal diameters, deck height 368.3 mm [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.438] [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.442] [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.443].

Gaps and assumptions:

- Valve timing (open and close angles), valve lift curves and rocker ratio are not published; the gear-train timing check shows that the intake valve is still seated at gas-exchange top dead centre at the cold lash [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.166]. **Assumption:** valve events of a contemporary 4-valve pushrod truck diesel scaled to the published cam lobe lifts, with sensitivity runs.
- Piston bowl geometry, clearance volume split and piston protrusion are not printed; only the compression ratio. **Assumption:** clearance volume from the compression ratio, no bowl detail.
- Intake and exhaust manifold volumes and flywheel inertia are not published. **Assumption:** volumes estimated from typical inline-six manifolds of this size; flywheel inertia from a typical SAE 1 flywheel.

## Ratings and performance targets

Appendix A of EGES-270-1 gives, per rating, the rated power and speed, peak torque and speed, high and low idle, and a full-load table (fact `rating.performance_spec`, one per rating page) with intake manifold boost, exhaust back pressure, ICP, minimum fuel and oil pressure and sensor voltages at rated speed and at peak torque [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602]. For the base 210 hp rating (12NPL): 210 bhp at 2300 rpm, 520 lbf·ft at 1400 rpm, high idle 2770 rpm, low idle 700 rpm; at full load boost 152 ± 14 kPa (rated) and 90 ± 14 kPa (peak torque), exhaust back pressure 170 and 95 kPa, ICP 23 ± 1 and 17 ± 1 MPa. Ten ratings from 210 to 300 hp are recorded (A).

All Appendix A pressures are gauge: the MAP voltage table reads 0 kPa at key-on engine-off [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.510], and the EBP table likewise [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.369].

Conflict: the engine description tables print the base rating as 210 bhp at 2600 rpm [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.13] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.13]; Appendix A prints 2300 rpm for every rating and checks full load at 2300 rpm. Appendix A is marked canonical. The CARB orders list rated power only, so they do not settle it.

Misprints kept as printed and noted in the facts: 12NPR peak-torque ICP "1466 psi" and oil gallery "1187 °C"; 12NPT peak-torque ICP "@ 2300 rpm"; 12NPN MAP voltage 3.7 V at 144 kPa.

Gaps and assumptions:

- Fuel rates at rated power and at peak torque are published for all ten ratings in the EPA certification archive, in mm³ per stroke and lb/h [src:epa-hd-highway-engine-certification-archive-1996-2011 p.1] (B; facts `rating.certification_fuel_rate`); the two columns agree at 844 kg/m³. (Corrected after the audit of the assumptions: this document said that no fuel rate existed.) No full-load torque curve, fuel map, air flow, exhaust flow or exhaust temperature for any EPA04 rating. The CARB orders for 2004 and 2005 carry no fuel rates (the older format of A-4-226 did); no 2006 order was found by number. Brochure performance curves for EPA04 ratings were not found. **Assumption:** full-load fuel interpolated through the published fuel at the rated and peak-torque points with the published high-idle governor (N16); the torque at that fuel is a model result and is compared with the published torque.
- Power standard: the O&M manual states SAE J1995 horsepower with no derate up to 3,048 m (C, unverified).

## Air path (turbocharger, VGT, EGR, CAC)

Known:

- Turbocharger: BorgWarner S300V111 for the 210-225 hp part numbers and S300V110 for the 245-300 hp part numbers (C) [src:borgwarner-s300v-bv63-navistar-dt-epa04-epa07-cross-reference-2017 p.2]. Service limits: shaft axial end play 0.05-0.13 mm, radial movement 0.52-0.74 mm (A) [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.437].
- VGT control: ECM pulse-width signal on X1-18 to an actuator module (microchip and DC motor, crank lever, unison ring); closed loop on exhaust back pressure; KOEO duty cycle 65 % (A) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.26] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.530] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601]. The VGT also serves the exhaust brake and the engine brake.
- EGR: exhaust manifold → EGR cooler (three cooler versions) → crossover → DC-motor poppet valve with two heads → mixer duct after the CAC; EGR drive module closes the loop on three Hall position signals and takes the target over CAN 2; the ECM computes the target from BAP, EBP, MAT, MAP, APS, EOT, ECT and VGT control (A) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.27] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.418]. On an EBP fault the EGR valve closes [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.364].
- Restrictions: air cleaner 3.1 kPa (high idle) and 6.2 kPa (full load) maximum, exhaust after turbocharger 16.1 kPa maximum (A) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602].

Gaps and assumptions:

- No compressor or turbine map for the S300V110/S300V111. The only published S300-frame document found is the AirWerks S300SX-E sheet (fixed geometry, wheel diameters and housing A/R, no maps) [src:borgwarner-airwerks-s300sx-e-super-core-sheet p.1]. **Assumption:** generic VGT compressor and turbine maps scaled to the published boost and back-pressure points, with vane position mapped linearly from duty cycle; flagged as calibrated.
- EGR rate, EGR cooler effectiveness, valve flow area and CAC effectiveness are not published. The EGR cooler is a counterflow core [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.98], 11.5 in long up to 225 bhp and 17.0 in from 245 bhp [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.99]. **Assumption:** full-load EGR fraction 0.15 at rated speed and 0.03 at peak torque (N32, no source; every boost result rests on it); effectiveness 0.85 for the 11.5 in core (A17); CAC effectiveness 0.8 with a 10 kPa pressure drop (N7).
- Turbocharger speed limit: DTC 355 "Variable Geometry Turbo overspeed" exists but no threshold is printed.

## Fuel system (G2 injection, ICP)

Known (A): lube oil is the hydraulic medium; a gear-driven high-pressure pump with IPR valve controls ICP from 5 to 28 MPa, relief at about 32 MPa [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.31]; intensifier area ratio 7.1, nozzle valve opening pressure about 28 MPa, OPEN and CLOSE coils of 48 V and 20 A energised for about 800 µs [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.34] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.35]; IDM 48 V supply, current regulated around 20 A (off at 24 A, on at 16 A) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.50] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.493]. ICP targets: cranking minimum 5 MPa, low idle 4.5 ± 0.5 MPa, high idle 15 ± 2 MPa, full load per rating (Appendix A). Fuel supply: 150 µm strainer, minimum 345 kPa at idle and full load; regulator opening pressure in conflict, 448-517 kPa [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.445] (canonical) against about 414-482 kPa [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.40]. ICP fault logic: DTC 331 above 30 MPa for 1.5 s, DTC 333 ± 3 MPa from desired for 7 s, DTC 334 9.5 MPa difference for 3 s [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.478] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.479] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.480].

Gaps and assumptions: injection timing is "nonadjustable" and not published; no injection-rate shape, nozzle hole count or size, ICP-to-delivery map or pilot-injection strategy. **Assumption:** injection pressure equal to 7.1 × ICP, nozzle flow calibrated to deliver the rated fuel at rated ICP; start of injection mapped against speed and load, tuned to the boost and ICP targets.

## Combustion

Only "direct injection turbocharged" and the compression ratio are published [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.13]. Emission certification levels (FTP, g/bhp-hr): NMHC+NOx 2.4, PM 0.10 (2004) and 0.09 (2005), CO 0.9 (B) [src:carb-eo-a-004-0290-navistar-dt466-2004 p.1] [src:carb-eo-a-004-0297-navistar-dt466-2005 p.1]. **Assumption:** Wiebe heat release with ignition delay from a published correlation, calibrated to the full-load targets; emissions trend-level only.

## Thermal (cooling, oil)

Known (A): thermostat balanced-pressure wax pellet, nominal opening 86-88 °C at 0.38 mm, full open 96 °C at 8 mm [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.599]; coolant 12.8 L engine only; radiator water temperature differential 3-7 °C at full load on a chassis dynamometer above 26.7 °C ambient; minimum coolant operating temperature 60 °C; maximum oil gallery temperature 118 °C [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602]; oil cooler 23 plates and oil thermal valve opening at 111 °C [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.445]; coolant path through crankcase, oil module, EGR cooler and head [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.45].

Gaps and assumptions: no heat rejection, coolant flow, water pump curve, radiator or CAC size. **Assumption:** heat rejection to coolant of about 30 % of fuel energy at rated power, water pump flow proportional to speed, scaled so that the published 3-7 °C radiator differential holds at full load.

## Friction and lubrication

Known (A): oil capacity 28 L with filter (34 L dry), gerotor pump (8-lobe, 10-lobe from late MY 2006), regulator opening 380 kPa at 38 °C (canonical; 379 kPa in EGES-270-1), filter bypass 345 kPa, minimum oil pressure 138 kPa cranking, 205 kPa low idle, 480 kPa high idle, 420 kPa full load (Appendix A). Bearing and piston clearances are in the wear-limit facts. Oil CI-4/CI-4 PLUS, 15W-40 preferred above -6 °C [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.599].

Gaps and assumptions: no friction mean effective pressure data or motoring test. **Assumption:** Chen-Flynn friction correlation with viscosity correction, calibrated so that the oil pressure and fuel at high idle are consistent.

## Sensors

Recorded per sensor (A, EGES-270-1 section 7): type, location, ECM pins, 5 V supply, voltage tables and DTC thresholds with times.

| Sensor | Type | Transfer data | Pages |
|---|---|---|---|
| ECT | thermistor | 108 °C 1.605 kΩ 0.37 V to -17.8 °C 208 kΩ 4.25 V | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.401] |
| EOT | thermistor | 0, 20, 100 °C | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.443] |
| IAT | thermistor | 0, 20, 100 °C | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.460] |
| MAT | thermistor | 0, 15, 40, 100 °C | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.517] |
| MAP | variable capacitance | 0.92 V at 0 kPa gauge to 3.71 V at 193 kPa | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.510] |
| EBP | variable capacitance | 0.63 V at 0 kPa to 1.92 V at 124 kPa gauge | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.369] |
| BAP | variable capacitance, in cab | 2.60 V at 60 kPa to 4.89 V at 105 kPa absolute | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.321] |
| EOP | variable capacitance | 34 to 414 kPa | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.436] |
| EFP (optional) | variable capacitance | 5 to 483 kPa | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.415] |
| ICP | micro strain gauge | 0.15-0.3 V at 0 kPa; specification pairs 4.5 MPa 0.925 V to 23 MPa 3.7 V | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.471] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602] |
| CKP | magnetic, 60-2 teeth | 650-700 Hz at 700 rpm | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.355] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.358] |
| CMP | magnetic, camshaft peg | | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.360] |
| APS/IVS | potentiometer and switch | 0.64-0.66 V idle, 3.84-3.86 V full | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.312] |
| ECL, WIF | switches | DTC windows | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.375] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.557] |
| EGR position | three Hall sensors in the valve, 9 V from the EGR drive module | | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.418] |

Default values on failure are recorded for ECT (-20 °C start, 82 °C run), EOT (-20 °C, 100 °C), IAT (25 °C) and BAP (MAP at low idle, then 101 kPa).

Source inconsistencies noted in the facts: the EFP signal pin is X2-16 in the circuit description and X2-3 in the voltage table; the BCP signal pin is X2-11 in the circuit description and X1-20 in the harness table.

Gaps and assumptions: only 3-4 points per thermistor table and no MAP or EBP points above 193 and 124 kPa. **Assumption:** thermistors follow a Steinhart-Hart fit through the printed points; pressure sensors are linear through the printed points. The Appendix A pressure/voltage pairs are not used as calibration: the EBP pairs lie on the EBP line, but some MAP pairs do not (12NPN prints 3.7 V at 144 kPa, where the MAP table line gives about 3.0 V). Sensor time constants are not published. **Assumption:** 1 s for thermistors, 10 ms for pressure sensors.

## ECU

Known (A): ECM, IDM and EGR drive module; VREF A X1-14 (engine) and VREF B X4-4 (chassis) at 5 V ± 0.5 V [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.545] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.546]; ECM power pins and B+ DTC limits 7 V and 23 V [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.386]; IDM power pins and 7-16 V window [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.484]; chassis connectors X3 and X4 pin identification (A) [src:navistar-s08315-electrical-circuit-diagrams-2005-2007 p.22]; DTC index with J1587 PID/SID/FMI and lamp markers, five table facts [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647]. Protection: coolant derate above 107 °C at 6 % fuel per °C (DTC 325), warning 110 °C (canonical; 109 °C on p. 123), critical 112 °C, oil pressure warning and critical levels at 700, 1400 and 2000 rpm, overspeed warning 3400 rpm, restart for 30 s after a protection shutdown [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.446] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.447]. Idle shutdown timer 2-120 min [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.501]; fast idle advance to 750 rpm below -10 °C oil [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.438]; engine brake enable above 1200 rpm, APS below 5 %, EOT above 60 °C [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.339].

Gaps and assumptions: engine-side ECM connectors X1 and X2 are only known through the pins named in the circuit descriptions (no complete pinout); governor type, fuel limiting (boost, smoke) and VGT/EGR setpoint maps are not published. **Assumption:** all-speed governor with droop matching the published high idle; smoke limiter as a fuel-air ratio limit on MAP; VGT and EGR setpoints calibrated.

## Datalink

Known (A): CAN 1 is the public J1939 drivetrain link (ECM, ESC, instrument cluster), two 120 Ω terminators measuring 60 Ω, on ECM chassis pins X3-12/X3-13 with shield X3-15; no engine DTCs for CAN 1 [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.354] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.353] [src:navistar-s08315-electrical-circuit-diagrams-2005-2007 p.22]. CAN 2 is a J1939 high-speed private link between ECM, IDM and EGR drive module (ECM X2-6/X2-13, IDM X3-30/X3-31 with 120 Ω), carrying fuel volume, EOT and ICP to the IDM, injector status and DTCs back, and the EGR position command; DTC 543 for loss of the IDM and DTC 368 after more than 1 s without the EGR drive module [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.378] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.429]. CKPO and CMPO are 0-12 V position outputs from ECM to IDM. J1708/J1587 (ATA) on ECM X4-20/X4-21 is the service-tool link; the IDM uses it only for programming [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.314] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.317]. Fault codes map to J1587 PID/SID/FMI through the DTC index.

Gaps and assumptions: no J1939 source address, PGN/SPN list, broadcast rates or bit rate, no J1587 MID or broadcast PID list, no CAN 2 message format. **Assumption:** J1939 at 250 kbit/s with source address 0 and standard engine PGNs (EEC1, ET1, EFL/P1, IC1, LFE, DM1) for the items the instrument cluster is documented to display [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.352]; J1587 MID 128 with the PIDs that appear in the DTC index. CAN 2 is modelled as an internal message exchange, not as a bus.

## Maintenance and fluids

From the operation and maintenance manual 1171809R5 (C, unverified: text read from the mirror page, no stored file) [src:navistar-1171809r5-dt466-dt570-ht570-operation-maintenance-manual-2005]: oil and filter 15,000 mi, 6 months or 550 h (12,000 mi, 6 months or 450 h with drive/steering axle); fuel filter and strainer 30,000 mi, 12 months or 1,100 h; valve lash and damper 120,000 mi or 5,000 h; turbocharger inspection and crankcase pressure 180,000-200,000 mi or 6,700-7,500 h; extended life coolant 300,000 mi, 5 years or 12,000 h with extender at half; oil API CI-4 PLUS; fuel ASTM D975 1-D/2-D, 500 ppm sulfur, minimum cetane 42, up to B5. The same manual gives 0.483 mm valve lash (EGES-265-2 0.48 mm is canonical) and 28.4 L oil with standard filter (28 L in EGES manuals). Appendix A of EGES-270-1 confirms oil quality, viscosity, fuel grade, 0.05 % sulfur and cetane 42 (A) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.599].

Gap: the schedule table text is interleaved by column in the mirror; pairings were read by line order and not checked against a page image. A stored copy of 1171809R5 would allow verification.

## Wear limits

From Appendix A of EGES-265-2 (A), DT 466 entries only: valve guide clearance, valve recession (intake 1.02 mm, exhaust 1.40 mm), seat width and runout, head thickness and flatness, rod and main bearing running clearances (0.030-0.107 and 0.046-0.127 mm), crankshaft end play 0.15-0.31 mm with wear limit 0.51 mm, journal out-of-round and taper, piston skirt clearance 0.076-0.128 mm, ring end gaps, pin clearance, sleeve taper and protrusion, camshaft clearances and maximum lobe wear 0.25 mm, gear backlash, oil pump clearances, flywheel minimum thickness [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.437] to [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.445].

Printed inconsistencies kept as printed with notes: sleeve inside diameter 114.50-116.60 mm against 4.590-4.591 in; camshaft journal 57.95-58.98 mm against 2.282-2.283 in; high-pressure pump end play 0.48 in for 1.22 mm; exhaust guide clearance 0.11 mm against 0.005 in.

Gaps: no wear rates, B-life or overhaul life in Navistar documents. **Assumption:** wear rates as distributions from the degradation literature, with these limits as end-of-life thresholds.
