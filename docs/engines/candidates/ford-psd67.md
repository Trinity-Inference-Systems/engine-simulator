# Ford 6.7 L Power Stroke

## Variants

| Variant | Model years | Displacement | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications |
|---|---|---|---|---|---|---|---|---|---|
| Pickup, chassis-certified, launch calibration | 2011 | 6.7 L (409 in³), 99 × 108 mm, CR 16.1:1 [src:ford-67l-psd-2011-technician-overview p.8] | 390 bhp @ 2800 rpm / 735 lb-ft @ 1600 rpm [src:ford-67l-psd-2011-technician-overview p.8] | PCM (generation name not found) [src:ford-67l-psd-2011-technician-overview p.65] | high-pressure common rail, piezo injectors, pump with PCV and fuel metering unit [src:ford-dobdsm1101-obd-summary-67l-2011 §General Description] | "DualBoost" VGT (twin compressor) with wastegate; cooled EGR with cooler bypass and EGR throttle [src:ford-dobdsm1101-obd-summary-67l-2011 §General Description, §System Schematic] [src:ford-67l-psd-2011-technician-overview p.5] | DOC + SCR (DEF) + DPF [src:ford-dobdsm1101-obd-summary-67l-2011 §General Description] | CAN, J1962 connector, OBD-II [src:ford-dobdsm1101-obd-summary-67l-2011 §Introduction] | F-250/F-350/F-450 pickup |
| Chassis cab, chassis-certified | 2011 | same | 300 bhp @ 2800 rpm / 660 lb-ft @ 1600 rpm [src:ford-67l-psd-2011-technician-overview p.8] | PCM | same | same as pickup | DOC + SCR + DPF | CAN, OBD-II | F-350 to F-550 chassis cab |
| Pickup after 2011 recalibration | 2011–2014 | same | 400 hp @ 2800 rpm / 800 lb-ft @ 1600 rpm [src:dieselarmy-ford-500000th-67l-2013] | PCM | same | same (twin compressor per 2011–2013 OBD summaries) [src:ford-dobdsm1301-obd-summary-67l-2013] | DOC + SCR + DPF | CAN, OBD-II | F-250 to F-450 pickup |
| Dynamometer-certified (>14,000 lb GVWR) | 2011 onward | same | 330 hp (2019 family KFMXH06.7P4A) [src:carb-eo-a-010-2137-ford-67l-2019] | PCM, HD-OBD | same | single compressor stage, no wastegate (2011) [src:ford-dobdsm1101-obd-summary-67l-2011 §System Schematic Dynamometer Certified] | DPF, oxidation catalyst, SCR, NOx sensor; different order from chassis-cert [src:carb-eo-a-010-2137-ford-67l-2019] [src:ford-dobdsm1900-obd-summary-diesel-2019 §General Description] | CAN, HD-OBD | F-650/F-750 and heavy chassis cab |
| 2015–2022 pickup and chassis cab | 2015–2022 | same | not found in opened documents | PCM | common rail | VGT; by 2019 the summary no longer lists a compressor-stage difference between chassis- and dyno-cert [src:ford-dobdsm1900-obd-summary-diesel-2019 §General Description] | DOC + SCR + DPF | CAN, OBD-II/HD-OBD | Super Duty, F-650/F-750 |
| 2023 standard and High Output | 2023 onward | 6.7 L, 99 × 108 mm, CR 15.2:1 [src:ford-67l-psd-2023-technician-guide p.7] | 475 hp @ 2600 rpm / 1,050 lb-ft @ 1600 rpm; H.O. 500 hp / 1,200 lb-ft [src:ford-67l-psd-2023-technician-guide p.7] | PCM; SENT-protocol EGT, EOP/EOT and DPF pressure sensors [src:ford-67l-psd-2023-technician-guide §Electrical] | 2500 bar common rail, up to 8 injections per stroke [src:ford-67l-psd-2023-technician-guide p.6] | electronically controlled VGT, water-jacketed compressor on H.O. [src:ford-67l-psd-2023-technician-guide p.6] | "Gen 4" SCR with Diesel Exotherm Catalyst and DPF [src:ford-67l-psd-2023-technician-guide p.6] | CAN | Super Duty F-250 to F-550, F-650/F-750 [src:ford-obd-summary-diesel-2023] |

Recommended simulation baseline: **2011 chassis-certified pickup (twin-compressor VGT with wastegate, cooled EGR with bypass, piezo common rail, DOC + SCR + DPF), 390 bhp / 735 lb-ft launch calibration.** This is the only configuration for which Ford's own documents give, together, full-load torque and power curves [src:ford-67l-psd-2011-technician-overview p.8], voltage plots for every engine sensor [src:ford-67l-psd-2011-technician-overview p.65–73], and two OBD summaries with numeric monitor thresholds and enable conditions [src:ford-dobdsm1101-obd-summary-67l-2011] [src:ford-dobdsm1301-obd-summary-67l-2013]. No curve was found for the later 400 hp / 800 lb-ft recalibration. The 2023 engine is well documented for sensors and diagnostics [src:ford-67l-psd-2023-technician-guide] [src:ford-obd-summary-diesel-2023], but no torque curve was found for it.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 3/5
- 2011 Ford technician overview (94 pages): specifications, component locations, cooling, lube, air, fuel, electrical and exhaust systems, special tools [src:ford-67l-psd-2011-technician-overview p.5]. It is a system-description manual and states that it supplements the service information. It has no clearances, wear limits or torque procedures. Access: unofficial mirror; Ford's copy is sold through a reseller sample [src:ford-67l-psd-2011-technician-overview].
- 2023 equivalent, open on Ford's service-content host: specification table, capacities, oil requirements, VGT and fuel-system operation, sensors, derate levels [src:ford-67l-psd-2023-technician-guide p.5–8, p.120].
- Owner diesel supplement with maintenance and fluids [src:ford-2011-diesel-supplement].
- Third-party training book (scan-tool tests, TSB summaries) [src:avt-lbt287-67l-power-stroke-training].
- Missing: the Workshop Manual (section 303-01 engine, clearances, torques, overhaul) and PC/ED pinpoint tests. Both are on Ford's paid service-information site; no free copy found (see "Searched without result").

### 2. Sensors, wiring, ECU I/O (20): suggested 3/5 (borderline 4)
- Complete sensor and actuator list with acronyms for chassis-cert and dyno-cert layouts [src:ford-dobdsm1101-obd-summary-67l-2011 §System Schematic].
- Numeric transfer data: EGT RTD table (volts vs ohms, 0.73 V/171 Ω to 2.17 V/768 Ω) with divider equation and 15 s time constant; DEF pressure transfer function (psi = 29·V − 14.5); DPF delta-pressure function (V = 0.082·kPa + 0.45); circuit range limits with the corresponding temperatures (e.g. < 0.10 V = 137 °C, > 4.91 V = −25 °C) [src:ford-dobdsm1101-obd-summary-67l-2011 §Comprehensive Component Monitor].
- Voltage-vs-quantity plots for BARO, MAP, EP, FRP, DPF pressure, MAF (Hz vs kg/h), EOT, ECT, ECT2, AAT, IAT, CAC, FRT, EGR cooler outlet (two-step pull-up), EGT, EGR valve position, APP; CKP 60-2 / CMP timing diagram (2011) [src:ford-67l-psd-2011-technician-overview p.65–73]. The 2023 guide has the same set for the current engine, with SENT sensors [src:ford-67l-psd-2023-technician-guide §Electrical].
- Actuators: FPCV and FVCV PWM description, piezo injector drive, EGR and throttle DC motors, glow plug module voltage limits [src:ford-67l-psd-2023-technician-guide §Fuel System] [src:ford-dobdsm1101-obd-summary-67l-2011 §Glow Plug].
- Missing: PCM connector pinouts and full engine wiring diagrams (only the PCM power feed is drawn [src:ford-67l-psd-2011-technician-overview p.65]). Most transfer curves are plots and must be digitised.

### 3. Performance and energy balance (15): suggested 2/5
- Full-load torque and power curves from 600 to 3,600 rpm for 2011 pickup (390 bhp/735 lb-ft) and chassis cab (300 bhp/660 lb-ft) [src:ford-67l-psd-2011-technician-overview p.8].
- Rated values for 2023 standard and H.O. [src:ford-67l-psd-2023-technician-guide p.7]; dyno-cert rated power and certification emissions/CO2 FCL [src:carb-eo-a-010-2137-ford-67l-2019].
- Missing: BSFC, heat rejection, air and exhaust flow, exhaust temperature and boost against speed. Not found.

### 4. Academic models and open validation data (15): suggested 2/5
- Ford's combustion-system development paper for the 2011 engine (paywalled, not opened) [src:sae-2011-01-0415-ford-67l-combustion-system].
- Accelerated aging of 2011 F-250 6.7L production aftertreatment (paywalled, not opened) [src:sae-2013-01-0513-fuel-metal-impurities-aftertreatment].
- Sandia/Ford/GM study of a stepped-lip bowl adapted from the 6.7L piston, with open cylinder-pressure, injection-rate and optical data; the engine is a small-bore single-cylinder optical engine, not the 6.7L [src:busch-2018-sae-2018-01-0228-bowl-geometry] [src:sandia-ecn-piston-bowl-geometry-study].
- A single-cylinder research engine based on the 6.7L is used in ethanol MCCI work (ScienceDirect S0306261924018282; listing seen, not opened, no record).
- Missing: any whole-engine model or open engine-level test data.

### 5. Datalink (10): suggested 4/5
- Model-year OBD system operation summaries open from Ford: 2011, 2013, 2019, 2023. Each monitor lists DTCs, malfunction criteria, thresholds, enable conditions, monitoring time and MIL logic [src:ford-dobdsm1101-obd-summary-67l-2011] [src:ford-dobdsm1301-obd-summary-67l-2013] [src:ford-dobdsm1900-obd-summary-diesel-2019] [src:ford-obd-summary-diesel-2023].
- Protocol: CAN with J1962 connector and generic J1979 modes; dyno-cert engines run the same PCM with a reduced EMD/HD-OBD calibration [src:ford-dobdsm1101-obd-summary-67l-2011 §Introduction]. NOx sensor and glow plug modules talk to the PCM over a private CAN [src:ford-dobdsm1101-obd-summary-67l-2011 §NOx Sensor, §Glow Plug].
- Missing: Ford enhanced PID list and any J1939 broadcast list for F-650/F-750.

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 3/5
- Scheduled maintenance to 150,000 mi with special operating conditions (extended idle, PTO/stationary, dust, towing), coolant change and test intervals [src:ford-2011-diesel-supplement p.78, p.82].
- Oil: WSS-M2C171-F1 / API CK-4, viscosity by temperature, intelligent oil-life monitor, severe-duty list and 2,500–5,000 mi severe interval (2023) [src:ford-67l-psd-2023-technician-guide p.8].
- Missing: wear limits and B10/B50 life. Not found.

### 7. Installed base (5): suggested 4/5
- 500,000th 6.7L installed in October 2013 [src:dieselarmy-ford-500000th-67l-2013]. A total above 1,000,000 is plausible after more than a decade of further production [INFERENCE], but no published figure was found.

### 8. Access friction (5): suggested 4/5
- OBD summaries, the 2023 technician guide and owner supplements are open on Ford's own service-content host. The 2011 technician guide is on a third-party host. The workshop manual and wiring diagrams are paid only.

## Gaps and risks
- No free workshop manual: clearances, wear limits and torques (for degradation modelling) would have to come from the paid Ford service site.
- No PCM pinout or engine harness diagram; ECU I/O must be reconstructed from sensor lists and DTC tables.
- Performance data stop at full-load torque and power plots; no fuel map, heat rejection or air/exhaust flow. A plant model would need parameters from analogous engines or own testing.
- Ratings and hardware changed with the 2011 recalibration [src:dieselarmy-ford-500000th-67l-2013], by 2019 the dyno-cert compressor difference disappears [src:ford-dobdsm1900-obd-summary-diesel-2019 §General Description], and 2023 brought 2500 bar injection and the H.O. rating [src:ford-67l-psd-2023-technician-guide p.6]; documents for one year must not be applied to another. 2015–2022 hardware is poorly covered in the opened documents.
- Several key items are plots, not tables, so values need visual extraction (confidence C at best for digitised curves).

## Searched without result
- Free Ford 6.7L Workshop Manual / PC/ED: only a 7-page third-party Scribd excerpt (2011 F-250 engine controls, which is the 6.2L gas) and a reseller sample of the technician overview.
- PCM pinout: forum and Facebook threads only.
- SAE 2011-01-0415 and 2013-01-0513: SAE pages did not render; no open author copies found on OSTI or NREL.
- Torque/BSFC curves in F-650/F-750 spec sheets and body builder books: rated values only in search listings.
- Official cumulative production figure after 2013: none found.
- A 2015 MY OBD summary exists as a forum attachment (powerstroke.org); not opened.
