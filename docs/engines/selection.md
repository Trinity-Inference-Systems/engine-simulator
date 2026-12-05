# Engine selection

The simulator models three engines, each pinned to one baseline variant. [ADR 0001](../adr/0001-engine-selection.md) records the decision; this page holds the scores and the reasoning. Every score rests on the evidence in the engine's candidate doc under [candidates/](candidates/).

## Method

Thirteen engine families were scanned against eight criteria. Each criterion is scored 0–5 from the evidence found, and the weighted total is the sum of `score / 5 × weight`, out of 100.

| # | Criterion | Weight | What earns a high score |
|---|---|---|---|
| 1 | Service and repair documentation | 20 | Open overhaul manual with specifications, clearances, wear limits and torques for the variant |
| 2 | Sensors, wiring, ECU I/O | 20 | Sensor transfer functions, ECU pinout, wiring diagrams, fault-code trigger conditions |
| 3 | Performance and energy balance | 15 | Full-load curves, BSFC, airflow, boost, exhaust temperature, heat rejection |
| 4 | Academic models and open validation data | 15 | Published models with parameters; measured data for the engine |
| 5 | Datalink | 10 | Documented J1939/J1587/OBD parameter and fault lists |
| 6 | Maintenance, fluids, wear, B-life | 10 | OEM intervals by duty cycle, fluid specifications, wear limits, life statements |
| 7 | Installed base | 5 | A cited production figure; 0 when none was found |
| 8 | Access friction | 5 | Documents free and stable to fetch |

Audit: 17 source records sampled across all seven scans were checked against the stored documents with `srcdb verify`. One record quoted a cover title stitched from two places on the page; it was corrected. No record cited a document or passage that does not exist.

## Scores

| Engine | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | Total |
|---|---|---|---|---|---|---|---|---|---|
| [Detroit Diesel Series 60](candidates/ddc-s60.md) | 5 | 4 | 3 | 3 | 5 | 4 | 5 | 3 | 80 |
| [Navistar DT466](candidates/navistar-dt466.md) | 5 | 5 | 2 | 2 | 4 | 4 | 5 | 3 | 76 |
| [John Deere PowerTech 4.5 L](candidates/deere-4045.md) | 5 | 4 | 4 | 2 | 4 | 4 | 0 | 3 | 73 |
| [Volkswagen 1.9 TDI](candidates/vw-tdi19.md) | 5 | 4 | 2 | 3 | 4 | 4 | 0 | 3 | 70 |
| [Kubota V-series](candidates/kubota-v-series.md) | 5 | 4 | 3 | 1 | 4 | 4 | 0 | 3 | 67 |
| [Caterpillar C15](candidates/cat-c15.md) | 3 | 4 | 3 | 2 | 5 | 3 | 4 | 3 | 66 |
| [Cummins B6.7](candidates/cummins-b67.md) | 3 | 3 | 3 | 3 | 4 | 3 | 5 | 3 | 64 |
| [MAN B&W two-stroke](candidates/manbw-2stroke.md) | 3 | 3 | 4 | 4 | 1 | 4 | 1 | 4 | 63 |
| [Caterpillar C7](candidates/cat-c7.md) | 3 | 3 | 4 | 2 | 4 | 3 | 3 | 3 | 62 |
| [Scania DC12/DC13](candidates/scania-dc13.md) | 3 | 2 | 4 | 4 | 4 | 3 | 0 | 4 | 62 |
| [Ford 6.7 L Power Stroke](candidates/ford-psd67.md) | 3 | 3 | 2 | 2 | 4 | 3 | 4 | 4 | 58 |
| [Cummins X15](candidates/cummins-x15.md) | 2 | 3 | 2 | 2 | 3 | 3 | 4 | 3 | 51 |
| [GM Duramax 6.6 L](candidates/gm-duramax66.md) | 2 | 3 | 1 | 1 | 4 | 3 | 5 | 3 | 48 |

## Portfolio requirements

The three engines together must provide:

1. A simple air path (no EGR, no variable turbine) with a closed energy balance at a published operating point, so the plant physics can be validated before control complexity enters.
2. A variable-geometry turbine with cooled EGR, the air path whose faults dominate diesel diagnostics.
3. At least two datalinks and two applications, so client software meets different message sets and duty cycles.
4. Aftertreatment on at least one variant, for DPF loading and regeneration in maintenance studies.

The three highest totals meet requirements 1–3. Requirement 4 is met by a second registry variant of the Deere engine.

| | Deere 4045HF285 | Series 60 12.7 L | DT 466 EPA04 |
|---|---|---|---|
| Role | Engine 1: physics validation (M3) | Engine 2: heavy truck, two datalinks (M7) | Engine 3: VGT and EGR air path (M7) |
| Rating | 86 kW at 2200 rpm [src:deere-4045hf285-performance-curve-86kw-2006 p.1] | 430 hp at 2100 rpm (M915A3) [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001] | 210 hp at 2300 rpm, rating 12NPL [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual app. A]; the manuals' engine description tables print 210 bhp at 2600 rpm, and Appendix A is taken as canonical |
| Fuel system | Denso HP3 common rail, up to 1600 bar [src:deere-4045hf285-genset-spec-sheet-2016 p.2] | Electronic unit injectors [src:ddc-7sa742-ddec-iv-application-installation-manual-2002] | Electro-hydraulic generation 2 injection [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual] |
| Air path | Fixed-geometry turbocharger, no EGR [src:deere-ctm502-level16-hpcr-2015 p.136]; air-to-air charge air cooling [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | Turbocharger and charge air cooler, no EGR [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.1] | VGT, charge air cooler, cooled EGR [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual]; oxidation catalyst on the certified 2004 and 2005 engine families [src:carb-eo-a-004-0290-navistar-dt466-2004] |
| Datalink | J1939 [src:deere-ctm502-level16-hpcr-2015 Sec. 03 Gp 140] | J1587 and J1939 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 sec. 6] | J1939 on CAN 1, J1587 on the ATA link to the service tool, and a private CAN 2 to the injector drive and EGR drive modules [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual]; see [the datalink reference](../references/datalink.md) |
| Application | Industrial and agricultural | Heavy truck, coach, military | Medium truck, bus |
| Key validation data | Full-load torque and BSFC from 1000 to 2200 rpm; at rated: heat rejection, charge-air-cooler heat rejection, compressor discharge temperature, intake manifold pressure, air and exhaust flow, exhaust temperature, friction power [src:deere-4045hf285-performance-curve-86kw-2006 p.2] | Fuel rates at peak power and peak torque per 2000 MY rating [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3-4] | Intake manifold pressure, exhaust back pressure and injection control pressure at full load per rating [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual app. A] |

Each engine pairs a full overhaul manual with an electronics manual: Deere CTM104 [src:deere-ctm104-base-engine-2006] and CTM502 [src:deere-ctm502-level16-hpcr-2015]; Series 60 6SE483 [src:ddc-6se483-series-60-service-manual-2004] and the DDEC III/IV troubleshooting guide [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000]; DT 466 EGES-265-2 [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual] and EGES-270-1 [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual].

## Decision

- **Engine 1, `deere-4045`, variant `deere-4045-hf285-t3`.** It is built first because it is the only candidate with an energy balance closed at one published point: fuel, air, exhaust, coolant and charge-air heat, and friction power together. A plant error cannot hide behind a compensating error when all of these must agree.
- **Engine 2, `ddc-s60`, variant `ddc-s60-12.7-ddec4`.** The highest total; two datalinks on one controller, and a public military maintenance manual for the exact rating.
- **Engine 3, `navistar-dt466`, variant `navistar-dt466-epa04`.** VGT with cooled EGR and the most complete sensor documentation of all candidates: sensor transfer points, ECM pins and a fault-code index.
- **Aftertreatment variant `deere-4045-it4-below-130kw`.** Interim Tier 4 adds cooled EGR, an exhaust throttle, DOC and DPF, and its manual has resistance–temperature tables for the temperature sensors [src:deere-ctm114619-4045-it4-below-130kw-2015 p.06-210-31].
- **Reference, `scania-dc13`.** The LiU Diesel 2 model of a Scania 13 L engine [src:liu-ekberg-2018-sne-open-mvem-hd-diesel] [src:liu-diesel2-software-2018] is the published model reproduced in M2. It is not one of the three engines.

## Gaps for the deep dives

| Engine | Gap | Where to look |
|---|---|---|
| Deere 4045HF285 | Sensor transfer functions: the tables exist only for the Interim Tier 4 platform, and using them for Tier 3 is a sibling borrowing | CTM502 figures; part numbers shared between CTM502 and CTM114619 |
| Deere 4045HF285 | Air, exhaust and boost data at rated speed only; no part-load data | Nebraska tests of 4.5 L tractors as plausibility bounds; other 4045 performance curves |
| Series 60 12.7 L | Sensor transfer tables not found in text | DDEC IV manual figures, read as visual facts |
| Series 60 12.7 L | No truck-rating BSFC map or energy balance against speed | DDC sales literature; the 14 L generator-set sheet as a sibling |
| DT 466 EPA04 | No fuel map or energy balance; brochure curves and two-point fuel rates only | EGES-270-1 Appendix A; Navistar performance curves |
| All | No OEM B10/B50 life statement | Operator manuals, overhaul interval tables |

## Not selected

- **Volkswagen 1.9 TDI (70):** would add OBD-II and a passenger-car duty cycle, but no performance data exists for the ALH variant and no production figure was found. It is the replacement if an OBD-II target becomes a requirement.
- **Kubota V-series (67):** performance data only as images, no heat rejection, airflow or boost data, and no academic data; as a small off-highway engine it overlaps the Deere.
- **Caterpillar C15 (66) and C7 (62):** no open specifications or service manual for any variant.
- **Cummins B6.7 (64) and X15 (51):** no open overhaul manual; sensor data sit in FIS files not yet opened.
- **MAN B&W two-stroke (63):** no road datalink, and two-stroke scavenging is physics the other engines do not share.
- **Scania DC12/DC13 (62):** kept as the M2 reference only; workshop data are not openly reachable.
- **Ford 6.7 L (58) and GM Duramax 6.6 L (48):** no free workshop manual and almost no performance data.
