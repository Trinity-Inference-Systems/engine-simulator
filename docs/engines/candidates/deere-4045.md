# John Deere PowerTech 4.5 L (4045)

## Variants

| Variant | Model years | Displacement | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications |
|---|---|---|---|---|---|---|---|---|---|
| 4045D/T/H mechanical | 2001 Tier 1 4045T tested in a paper; full year range not found | 4.5 L, 106 × 127 mm [src:deere-4045hf285-genset-spec-sheet-2016] | not found | none (mechanical governor) | Stanadyne DB2/DB4, Delphi/Lucas, Motorpal, Bosch rotary or in-line pumps [src:deere-ctm207-mechanical-fuel-2004 p.3]; 2001 Tier 1 4045T had a Stanadyne pump [src:tat-2011-cetane-exergy-deere-4045t] | D = naturally aspirated, T = turbocharged without aftercooling, H = air-to-air aftercooled, A = air-to-coolant aftercooled [src:deere-ctm502-level16-hpcr-2015 p.01-001-1]; no EGR | none | none | OEM, Deere machines [src:deere-ctm104-base-engine-2006 Sec. 01 Gp 001] |
| Level 1 / Level 4 / Level 12 electronic rotary pump | not found | 4.5 L | not found | Level 1, Level 4, Level 12 ECUs | Delphi/Lucas DP201, Bosch VP44, Stanadyne DE10 [src:deere-ctm104-base-engine-2006 p.2] | not verified | not verified | not verified | manuals CTM284, CTM170, CTM331 listed [src:deere-oem-engine-service-dvd-ctm-index] but not opened |
| Level 11 HPCR (e.g. 4045HF275/TF275) | not found | 4.5 L | not found | Level 11 ECU; CAN H at terminal L1, CAN L at L2 [src:deere-ctm220-level11-hpcr-2015 p.06-210-16] | Denso high-pressure common rail [src:deere-ctm220-level11-hpcr-2015 p.2] | turbocharged; MAT sensor; no EGR terminals in the OEM pin table [src:deere-ctm220-level11-hpcr-2015 p.06-210-16] | none | J1939 SPN.FMI DTCs [src:deere-ctm220-level11-hpcr-2015 p.06-210-14] | OEM engines, combines, loaders, motor graders, 6020 and 7020 tractors [src:deere-ctm220-level11-hpcr-2015 Sec. 06 Gp 210] |
| PowerTech Plus Level 14 (e.g. 4045HF485) | Tier 3 (application code "85" = Tier 3 [src:deere-ctm502-level16-hpcr-2015 p.01-001-1]) | 4.5 L | not found | Level 14 ECU | Denso HPCR [src:deere-ctm320-level14-hpcr-2015 p.1] | VGT plus cooled EGR [src:deere-ctm320-level14-hpcr-2015 Sec. 03 Gp 140] | none found | J1939 CAN | OEM; tractor 6330 (4-cyl, 4525 mL, CR 16.7, turbo-intercooled, 2300 rpm) [src:nttl-s629-john-deere-6330-2007 p.2] |
| PowerTech E 4045HF285 / TF285 (2-valve) | Tier 3/Stage IIIA [src:deere-ctm502-level16-hpcr-2015 p.01-001-1] | 4.5 L, CR 19.0:1 [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | 74 kW at 2200 rpm (TF285) [src:deere-4045tf285-performance-curve-2016 p.3] to 86 kW at 2200 rpm (HF285 industrial) [src:deere-4045hf285-performance-curve-86kw-2006 p.1]; genset prime 86–134 kW at 1800 rpm [src:deere-4045hf285-genset-spec-sheet-2016] | L16 controller [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | Denso HP3 HPCR, up to 1600 bar [src:deere-4045hf285-genset-spec-sheet-2016 p.2] | fixed-geometry turbo; HF = air-to-air aftercooled, TF = no aftercooling [src:deere-4045tf285-performance-curve-2016 p.2]; no EGR | none | J1939 CAN, 9-pin Deutsch diagnostic connector [src:deere-ctm502-level16-hpcr-2015 Sec. 03 Gp 140] | OEM industrial, generator drive, marine-labelled auxiliary [src:deere-4045tf285-performance-curve-2016 p.1] |
| Interim Tier 4 / Stage IIIB below 130 kW | not found | 4.5 L | below 130 kW (174 hp) [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1] | ECU, part numbers in manual | HPCR with suction control valve [src:deere-ctm114619-4045-it4-below-130kw-2015 p.06-210-30] | wastegate turbo, EGR valve, exhaust throttle; VGT actuator connector also listed [src:deere-ctm114619-4045-it4-below-130kw-2015 Sec. 03 Gp 140, p.06-210-30] | DOC + DPF [src:deere-ctm114619-4045-it4-below-130kw-2015 Sec. 03 Gp 140] | J1939, JDLink connector [src:deere-ctm114619-4045-it4-below-130kw-2015 p.06-210-30] | OEM |
| Final Tier 4 / Stage IV | not found | 4.5 L | not found | not verified | not verified | not verified | not verified | not verified | OEM [src:deere-ctm120119-4045-ft4-2015 p.2] |

Recommended simulation baseline: **4045HF285 PowerTech E, Tier 3/Stage IIIA, 86 kW at 2200 rpm, L16 controller, Denso HP3 common rail, fixed-geometry turbo, air-to-air aftercooled, no EGR, no aftertreatment.** It is the only variant for which one Deere performance curve gives a full-load torque/power/BSFC table together with heat rejection, charge-air-cooler heat rejection, air flow, exhaust flow and temperature, intake manifold pressure and friction power [src:deere-4045hf285-performance-curve-86kw-2006 p.2], and its electronics manual (CTM502) plus the base-engine manual (CTM104) are both complete. Leaving out EGR and aftertreatment keeps the first plant model small. If the parent wants EGR/VGT and DPF behaviour, the Interim Tier 4 platform has the richest single manual (CTM114619) but no matching performance curve was found.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 5/5
- Base engine CTM104 (27JAN06): complete overhaul manual for all 4045 base engines with specifications, wear tolerances and torques consolidated in Section 06 [src:deere-ctm104-base-engine-2006 p.2]. Includes rocker arm bore wear limits, valve lift wear limits, push-rod bore and valve guide specifications [src:deere-ctm104-base-engine-2006 Sec. 02 Gp 020]. Covers PowerTech, Plus, E and M base engines [src:deere-ctm104-preview-2024 p.2].
- Fuel-system manuals for every generation: CTM207 mechanical [src:deere-ctm207-mechanical-fuel-2004], CTM220 Level 11 [src:deere-ctm220-level11-hpcr-2015], CTM320 Level 14 [src:deere-ctm320-level14-hpcr-2015], CTM502 Level 16 for the baseline [src:deere-ctm502-level16-hpcr-2015]. Interim and Final Tier 4 have single combined manuals [src:deere-ctm114619-4045-it4-below-130kw-2015] [src:deere-ctm120119-4045-ft4-2015].
- Access: the full set is on a distributor's online copy of the OEM engine service DVD [src:deere-oem-engine-service-dvd-ctm-index]; Deere's own store only gives a preview [src:deere-ctm104-preview-2024].
- Missing: CTM170, CTM284, CTM331 and CTM132219 are listed but were not opened.

### 2. Sensors, wiring, ECU I/O (20): suggested 4/5
- Baseline (Level 16): 4.5 L 12 V and 24 V ECU wiring diagrams 1–7 with ECU pin and wire numbers, derate specifications [src:deere-ctm502-level16-hpcr-2015 Sec. 06 Gp 210]; sensor locations (coolant temperature, oil pressure, fuel temperature on pump, pump position, suction control valve) [src:deere-ctm502-level16-hpcr-2015 Sec. 03 Gp 140]; ECT and MAT sensor torques [src:deere-ctm502-level16-hpcr-2015 Sec. 02 Gp 110].
- Level 11: per-application ECU terminal tables and DTC thresholds, e.g. ECT 000110.00 above 118 °C, 000110.03 above 4.9 V, fuel rail pressure 000094.03 above 4.89 V [src:deere-ctm220-level11-hpcr-2015 p.06-210-14 to 06-210-16].
- Level 14: VGT actuator, EGR valve (H-bridge, position sensor), turbo speed sensor resistance 600–1300 Ω [src:deere-ctm320-level14-hpcr-2015 Sec. 03 Gp 140, Sec. 04 Gp 160].
- Sensor transfer functions: resistance–temperature tables for EGR temperature, coolant/fuel temperature and MAT/CAC outlet temperature sensors exist only in the Interim Tier 4 manual [src:deere-ctm114619-4045-it4-below-130kw-2015 p.06-210-31 to 06-210-33]; the same sensor part may apply to Tier 3 but that is not documented. Not found in CTM220, CTM320 or CTM502 (searched for "OHMS", "Characteristics", "resistance" with temperature).
- Missing: pressure-sensor voltage-to-pressure curves for the baseline; actuator (suction control valve) current specification not checked.

### 3. Performance and energy balance (15): suggested 4/5
- 4045HF285 86 kW at 2200 rpm: full-load table 1000–2200 rpm (power, torque, BSFC 219–234 g/kWh), heat rejection 46.4 kW, CAC heat rejection 14.3 kW, compressor discharge 152.4 °C, intake manifold pressure 135.8 kPa, air flow 8.3 m³/min, exhaust flow 20 m³/min at 463 °C, fuel flow, friction power 22 kW, air:fuel 28:1 [src:deere-4045hf285-performance-curve-86kw-2006 p.2].
- 4045TF285 74 kW at 2200 rpm: full-load table 800–2200 rpm with BSFC, heat rejection 54 kW, exhaust flow 19 m³/min at 538 °C, air flow 7.3 m³/min [src:deere-4045tf285-performance-curve-2016 p.2–3].
- Generator rating ranges [src:deere-4045hf285-genset-spec-sheet-2016].
- Tractor PTO data for a 4.5 L Tier 3 Plus engine (6330): power, fuel use at rated, max power and part loads [src:nttl-s629-john-deere-6330-2007 p.2].
- Missing: airflow, exhaust flow and boost against speed (rated point only); part-load maps.

### 4. Academic models and open validation data (15): suggested 2/5
- Energy, exergy and heat-release analysis of a 2001 Tier 1 4045T at 1400 rpm and 352 Nm with biodiesel fuels [src:tat-2011-cetane-exergy-deere-4045t]; paywalled.
- Nebraska/OECD tractor test summary (PTO and drawbar data) [src:nttl-s629-john-deere-6330-2007].
- Missing: no published model with parameters, no open dataset found (see searches below).

### 5. Datalink (10): suggested 4/5
- J1939 CAN with 9-pin Deutsch diagnostic connector; SPN/FMI definitions and full DTC list with procedures, "DTC will set if" conditions and ECU responses [src:deere-ctm502-level16-hpcr-2015 Sec. 04 Gp 160]. Level 11 OEM sensor DTC thresholds and derates [src:deere-ctm220-level11-hpcr-2015 p.06-210-14]. Interim Tier 4 derate table with SPN.FMI trigger values [src:deere-ctm114619-4045-it4-below-130kw-2015 p.06-210-34].
- Missing: list of broadcast PGNs/SPNs and update rates.

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 4/5
- Schedule, oil and filter intervals by oil pan option, power rating and fuel sulfur, 50 % reduction above 1675 m, API CK-4/CJ-4 and Plus-50 II oils, COOL-GARD II coolant with 6 years/6000 h drain interval [src:deere-omrg37407-powertech-e-operators-manual-2018 Sec. 10].
- Wear limits in CTM104 Section 06 [src:deere-ctm104-base-engine-2006 p.2].
- Service part guide for 4045HF285 [src:deere-4045hf285-replacement-part-guide-2023].
- Missing: no published B10/B50 or overhaul life from Deere (searched).

### 7. Installed base (5): suggested 0/5 (unknown)
- Only plant-level figure: the Saran plant has built 3 million engines of all models since 1965 [src:ici-saran-3-millionth-engine-2024]. No 4045-specific production figure found.

### 8. Access friction (5): suggested 3/5
- Spec sheets and a parts guide are open on deere.com [src:deere-4045hf285-genset-spec-sheet-2016] [src:deere-4045hf285-replacement-part-guide-2023]; Nebraska data open [src:nttl-s629-john-deere-6330-2007].
- All service manuals, performance curves and the operator's manual come from dealer, distributor or OEM-customer hosts [src:deere-oem-engine-service-dvd-ctm-index]; Deere's own store is paywalled beyond a preview [src:deere-ctm104-preview-2024].

## Gaps and risks
- Resistance–temperature tables exist only for the Interim Tier 4 platform; applying them to the Tier 3 baseline would be a sibling borrowing.
- Rated-point-only air, exhaust and boost data; no part-load maps.
- Distributor DVD host could disappear; record hashes once `srcdb add` exists.
- No 4045-specific installed-base figure and no open measured dataset.
- CTM120119 (Final Tier 4) was not read past the foreword.

## Searched without result
- "John Deere 4045" with GT-Power, mean value, heat release, test bench: search engines returned unrelated results; the only engine-specific paper found was Tat 2011.
- B10/B50/hours-to-overhaul for 4045: only forum anecdotes, no Deere statement.
- Production figures for 4045: only plant and company totals.
- Distributor performance-curve folder (deereeascd …/PCurvesInd/): HTTP 403.
- ResearchGate and ScienceDirect pages for Tat 2011: blocked; abstract read on the publisher page.
- DLG OECD report for the 6330: PDF opened but no extractable text.
- CARB biodiesel engine durability presentation (Deere Tier III engine): PDF had no extractable text.
