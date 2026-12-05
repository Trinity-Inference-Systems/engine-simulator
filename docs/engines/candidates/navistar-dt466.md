# Navistar DT466 family (DT466, DT466E, MaxxForce DT)

## Variants

| Variant | Model years | Displacement | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications |
|---|---|---|---|---|---|---|---|---|---|
| DT 466 mechanical | 1971-1993 (rare to 1997) [src:motortrend-building-legendary-navistar-dt466-2011] [src:wikipedia-navistar-dt-engine] | 7.6 L | not found | none (mechanical) | Bosch pump-line-nozzle (MW to 1992, P pump 1993-1995) [src:wikipedia-navistar-dt-engine] | turbo | none | none | agricultural, construction, trucks, buses |
| DT 466E (HEUI) | 1994-2003 [src:motortrend-building-legendary-navistar-dt466-2011] | 7.6 L, 116.5 x 118.9 mm, CR 16.4:1 [src:international-cge-533-2-dt466-dt530-brochure-2002 p.3] | 175-250 hp at 2300 rpm (2000 MY family YNVXH0466ANA) [src:carb-eo-a-4-226-navistar-dt466e-2000 p.3]; 195-250 hp, 520-800 lb-ft (2002) [src:international-cge-533-2-dt466-dt530-brochure-2002 p.2-3] | International Diamond Logic electronic control system [src:international-cge-533-2-dt466-dt530-brochure-2002 p.2] | HEUI [src:wikipedia-navistar-dt-engine]; electro-hydraulic with Split-Shot injection [src:international-cge-533-2-dt466-dt530-brochure-2002 p.2] | turbo with wastegate, air-to-air intercooled, no EGR [src:international-cge-533-2-dt466-dt530-brochure-2002 p.3] | none | J1708/J1587 (Series 40 twin) [src:ddc-7sa803-series-40-electronic-controls-application-installation-2000 sec. 1.6]; chassis J1708 and J1939 circuits [src:navistar-s08315-electrical-circuit-diagrams-2005-2007] | medium-duty trucks, school buses |
| Detroit Diesel Series 40 (7.6 L) | 1997-2004 [src:wikipedia-navistar-dt-engine] | 7.6 L (and 8.7 L) | 7.6LTA 175-230 hp at 2300 rpm [src:ddc-7sa803-series-40-electronic-controls-application-installation-2000] | DDC Series 40 ECM | HEUI | turbo, CAC | none | J1708/J1587 | DDC-marketed DT 466E twin |
| DT 466 (EPA04, G2) | 2004-2006 (to 2007) | 7.6 L, 116.6 x 119 mm, CR 16.5:1 [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual Engine Systems, Engine Description] | base 210 bhp at 2600 rpm, 520 lbf-ft at 1400 rpm; other ratings in Appendix A [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual] | ECM + IDM (injector drive module), linked by CAN 2 | International electro-hydraulic generation 2 injection | VGT + charge air cooled, cooled EGR [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual] | none | CAN 1 public J1939 drivetrain link, CAN 2 private ECM-IDM link [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual] | trucks, buses |
| MaxxForce DT (EPA07) | 2007-2009 | 7.6 L, 119 mm stroke [src:navistar-tmt-120703-2007-maxxforce-dt-9-10-engine-overview] | not found | ECM | G2 electro-hydraulic | VGT, CAC, cooled EGR, intake throttle | DOC + DPF [src:navistar-tmt-120703-2007-maxxforce-dt-9-10-engine-overview] | J1939 | trucks, buses |
| MaxxForce DT (EPA10, 2013 HD-OBD) | 2010-2015/16 [src:wikipedia-navistar-dt-engine] | 7.6 L, CR 16.9:1 [src:navistar-4328100r3-maxxforce-dt-9-10-operation-maintenance-manual-2015] | per emission label | ECM | electro-hydraulic | dual turbocharged, CAC, EGR | DOC + DPF; the manual mentions no SCR [src:navistar-4328100r3-maxxforce-dt-9-10-operation-maintenance-manual-2015] | J1939 | trucks, buses |

Siblings that must not be mixed in: DT 530 / DT 530E 8.7 L [src:international-cge-533-2-dt466-dt530-brochure-2002]; DT 570, HT 570, MaxxForce 9/10 at 9.3 L [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual]; MaxxForce D9.3I6 defense engine and DTM-466 methanol engine [src:wikipedia-navistar-dt-engine] [src:fev-dt466-methanol-egr-final-report-1992].

Recommended simulation baseline: **DT 466 (EPA04), 2004-2006, 7.6 L with G2 injection, VGT and cooled EGR, base rating 210 bhp at 2600 rpm.** The free documents for this variant form a set: the overhaul manual EGES-265-2 [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual], the diagnostic manual EGES-270-1 with sensor transfer points, ECM pins, a DTC index with J1587 codes and per-rating boost and back-pressure targets [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual], and Navistar's own chassis circuit diagrams for I6 EGR engines [src:navistar-s08315-electrical-circuit-diagrams-2005-2007]. A second candidate is the DT 466E HEUI (1994-2003), which has more units in service, a simpler air path and complete sensor tables through its Series 40 twin [src:ddc-7sa803-series-40-electronic-controls-application-installation-2000]. Its International overhaul manual (EGES-210-1) was not obtainable in full.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 5/5

- EGES-265-2 covers DT 466, DT 570 and HT 570 from S/N 2000001, 2004 model year and later [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.i]. It contains features and specifications, VGT and exhaust manifold specifications, valve, valve spring and cylinder head specification tables (Tables 13-15), sleeve protrusion procedure, Appendix A Specifications (p.431) and Appendix B Torques (p.443). Access: unofficial mirror (ramclaughlin.com). A 2009 printing is on generator-info.com and an 80-page excerpt on skoolie.net.
- HEUI DT 466E: according to a forum index, EGES-210-1 (2000-2003 service) exists, but the linked file holds 68 of 350+ pages [src:skoolie-international-engine-manuals-thread-2022]. A full copy is only on Scribd (not opened).
- MaxxForce DT (2007+): only the study guide and the operation and maintenance manual were obtained; no overhaul manual [src:navistar-tmt-120703-2007-maxxforce-dt-9-10-engine-overview] [src:navistar-4328100r3-maxxforce-dt-9-10-operation-maintenance-manual-2015].

### 2. Sensors, wiring, ECU I/O (20): suggested 5/5

- EPA04 DT 466: thermistor, micro-strain-gauge and potentiometer sensor principles, and operational voltage tables per sensor. Example ECT: 1.605 kΩ / 0.37 V at 108 °C, 3 kΩ / 0.65 V at 87.7 °C, 91.1 kΩ / 3.86 V at 0 °C, 208 kΩ / 4.25 V at -17.8 °C. Circuit checks list ECM pins (ECT signal X1-8, return X1-6), and the manual also covers ICP, MAP, EBP, BAP, BCP, APS/IVS and EGR valve position [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual sec. 7].
- Chassis-side ECM connector pin identification and engine-control circuits for I6 EGR and I6 HEUI engines, from Navistar's own site [src:navistar-s08315-electrical-circuit-diagrams-2005-2007 ch. 1, 6].
- HEUI DT 466E (Series 40 twin): CTS voltage and resistance against temperature (Table 3-48: 0.356 V / 1.19 kΩ at 110 °C to 4.33 V / 131 kΩ at -20 °C), injection pressure sensor voltage against pressure (Table 3-50), OTS and ATS tables, fault set thresholds and default values, 60-pin VIH pin assignments [src:ddc-7sa803-series-40-electronic-controls-application-installation-2000 sec. 3.10]. ECM power checks for the International-branded HEUI ECM [src:navistar-eges-215-ecm-power-supply-section].
- 2007 MaxxForce DT sensor locations [src:navistar-tmt-120703-2007-maxxforce-dt-9-10-engine-overview].
- Caveat: Series 40 tables come from a DDC document for the DDC-calibrated twin. The sensors carry Navistar part numbers, but each value should be pinned to the Series 40 variant.

### 3. Performance and energy balance (15): suggested 2/5

- Full-load torque and power curves for each 2002 DT 466E rating (graphics), and a table of rated hp, governed speed, peak torque and clutch engagement torque [src:international-cge-533-2-dt466-dt530-brochure-2002 p.3]. No fuel consumption.
- 2000 MY DT 466E: fuel rate in mm3/stroke and lb/h at peak power and peak torque for each engine code, which gives two BSFC points per rating [src:carb-eo-a-4-226-navistar-dt466e-2000 p.3].
- EPA04 DT 466 Appendix A per rating, e.g. intake manifold pressure 152 ± 14 kPa at 2300 rpm full load, 88 ± 14 kPa at 1400 rpm; exhaust back pressure 172 kPa / 105 kPa; ICP 23 / 17 MPa; maximum oil gallery temperature 118 °C [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual app. A].
- Missing: BSFC map, heat rejection, air and exhaust flow, exhaust temperature. Searched brochures and CARB orders; none found.

### 4. Academic models and open validation data (15): suggested 2/5

- Chassis-dynamometer emissions of six 2001 International 4300 trucks with 195 hp DT466 engines on CARB diesel and GTL fuel, with and without catalysed DPF [src:nrel-cp-540-36363-gtl-cdpf-class-6-trucks-2004].
- An NREL review cites a B20 test on a 4 g/bhp-h NOx International DT466 [src:nrel-mp-540-40554-biodiesel-blends-vehicle-emissions-2006].
- FEV/CARB EGR study on the DTM-466 methanol engine (1992), NTIS only, methanol sibling [src:fev-dt466-methanol-egr-final-report-1992].
- Missing: no engine model with parameters and no engine-dynamometer map found.

### 5. Datalink (10): suggested 4/5

- DTC index for EPA04 DT 466: each DTC with J1587 PID, SID and FMI, circuit and condition (e.g. DTC 114 = PID 110 FMI 4, ECT out of range low) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual app. C]. CAN 1 J1939 drivetrain link and CAN 2 private ECM-IDM link, with DTC 543 conditions [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual sec. 7].
- Series 40 / DT 466E HEUI: flash codes with set conditions, e.g. ECT warn 228 °F (109 °C), critical 234 °F, ICP above 3675 psi [src:ddc-series-40-troubleshooting-guide]; J1708/J1587 data link chapter [src:ddc-7sa803-series-40-electronic-controls-application-installation-2000].
- Missing: an explicit broadcast parameter list with rates and scaling for International-calibrated engines.

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 4/5

- Schedules: 2002 DT 466E oil and filter up to 15,000 mi / 550 h depending on duty cycle (fuel-economy thresholds), fuel filter 30,000 mi, extended-life coolant 300,000 mi [src:international-cge-533-2-dt466-dt530-brochure-2002 p.2]. MaxxForce DT EPA10: oil interval set from fuel consumption and application, 15,000 mi / 6 months / 550 h / 2,100 gal block, CJ-4 recommended [src:navistar-4328100r3-maxxforce-dt-9-10-operation-maintenance-manual-2015 p.57].
- Wear limits and specifications: EGES-265-2 specification tables and Appendix A [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual].
- B-life: "B50 Life: 550,000 miles" in a press facts box, not an OEM document [src:motortrend-building-legendary-navistar-dt466-2011].

### 7. Installed base (5): suggested 5/5

- "Engines Built: 2 million" (all DT466 generations, 2011) [src:motortrend-building-legendary-navistar-dt466-2011]. Not found in a Navistar document; no split by variant.

### 8. Access friction (5): suggested 3/5

- Open from Navistar/International: chassis circuit diagrams [src:navistar-s08315-electrical-circuit-diagrams-2005-2007] and the 2007 study guide [src:navistar-tmt-120703-2007-maxxforce-dt-9-10-engine-overview]; CARB orders are open.
- Engine service and diagnostic manuals only from unofficial mirrors (ramclaughlin.com, generator-info.com, skoolie.net); MaxxForce-era diagnostic manuals only on Scribd and sales sites.

## Gaps and risks

- No fuel map or energy balance for any variant; the performance criterion relies on brochure curves and two-point fuel rates.
- The DT 466E HEUI service manual (EGES-210-1) and the MaxxForce DT service and diagnostic manuals were not obtained in full.
- Several fuel-system and air-path generations share the name. Data from the Series 40 twin, DT 530/570 and MaxxForce 9/10 must not be attributed to the 7.6 L variant in use.
- Installed base and B50 come from one press article.
- Coverage of EGES-270-1 is ambiguous: a forum index lists it as 2008+, while the document carries 2004 model-year appendices [src:skoolie-international-engine-manuals-thread-2022].

## Searched without result

- MaxxForce DT diagnostic manual (EGES-455 and others): Scribd and paid bundles only.
- MaxxPro MRAP technical manuals: the Florida DMS page needs a script-driven browser and returned no links. The MaxxPro engine was not verified; it is probably the 9.3 L MaxxForce D9.3I6 sibling, not the 7.6 L [INFERENCE].
- No military TM found for the MaxxForce D7.6I6.
- Nebraska tractor tests: IH tractor reports exist on UNL Digital Commons; the one opened (Test 1247, IH 1086, landing page only) was not confirmed to use a DT 466. Not pursued, since any such engine is a mechanical-injection sibling.
- "DT466 million engines" in Navistar press releases: no OEM figure found.
- DT466 engine model, thesis or GT-Power: no results.
- EPA certificate of conformity PDFs: only the EPA landing pages; CARB executive orders used instead.
