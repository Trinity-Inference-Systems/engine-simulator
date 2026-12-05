# Scania 12-13 L inline six (DC12, DC13)

## Variants

| Variant | Model years | Displacement | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications | Sources |
|---|---|---|---|---|---|---|---|---|---|---|
| DC12 (EMS S6/PDE) | not found | not found | not found | EMS S6 | PDE unit injectors | not found | not found | not found | industrial (DC12), marine (DI12) | [src:scania-opm-dc12-ems-s6-pde-industrial] (not text-extracted) |
| DC13 PDE, e.g. DC13 074A | EU Stage II era | 12.7 L, 130 x 160 mm, CR 17.3:1 | 331 kW (ICFN) | EMS (S6 per interface manuals) | PDE unit injectors | turbocharger; no EGR listed | none | J1939 CAN, flash codes | industrial | [src:scania-dc13-074a-331kw-spec-sheet], [src:scania-opm-2975753-dc13-pde-industrial], [src:scania-im-can-interface-issue10] |
| DC13 XPI with EGR + SCR, e.g. DC13 085A | EU Stage IV / US Tier 4f | 12.7 L, CR 17.5:1 | 405 kW at 1800 rpm (IFN) | EMS (S8 for XPI per interface manuals) | XPI common rail | VGT + EGR | SCR, no DOC on 085A | J1939 CAN (DM1 EMS, DM1 EEC3 for SCR) | industrial | [src:scania-dc13-085a-405kw-spec-sheet], [src:scania-im-can-interface-issue10] |
| DC13 XPI Stage V, e.g. DC13 312A | EU Stage V, Korean Tier 5 | 12.7 L | 294 kW at 2100 rpm (ICFN) | EMS | XPI common rail | VGT; EGR not listed | DPF with integrated DOC + SCR | J1939 CAN | industrial | [src:scania-dc13-312a-294kw-spec-sheet], [src:scania-opm-2998163-dc13-xpi-industrial] |
| Scania 12.7 L research engine (LiU Diesel 2) | not stated | 12.7 L | 2450 Nm / 450 bhp in code header (per record) | not stated | not stated | wastegate turbo + throttle; EGR not modelled | not stated | n/a | truck engine in a dynamometer cell | [src:ekberg-2018-sims-open-mvem-validation], [src:liu-diesel2-software-2018] |

The interface manuals cover DC09/DC13/DC16 industrial and DI09/DI13/DI16 marine engines. They mark CAN messages per controller generation (EMS S6, EMS S8, OCE1) [src:scania-im-can-interface-issue10]. Which DC13 ratings use S6 and which use S8 was not confirmed per rating in an opened source. The S6-for-PDE, S8-for-XPI pairing in the table is inferred and needs that confirmation.

**Recommended simulation baseline: DC13 XPI with VGT, EGR and SCR (Stage IV / Tier 4f, DC13 085A family).** It has the richest open set: a spec sheet with power, torque, BSFC at three loads and reductant consumption [src:scania-dc13-085a-405kw-spec-sheet]; the XPI operator's manual with maintenance and fluid rules [src:scania-opm-2998163-dc13-xpi-industrial]; the J1939 CAN interface and DM1 SPN list [src:scania-im-can-interface-issue10], [src:scania-im-fault-codes-dm1-issue6]; and an air path (VGT + EGR) that matches LiU's open EGR/VGT model structure [src:liu-tcdi-egr-vgt-software-2011]. That model does not name the engine it was fitted to. If a validated open parameter set for a named Scania engine matters more, the LiU Diesel 2 wastegate engine is the alternative [src:liu-ekberg-2018-sne-open-mvem-hd-diesel].

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 3/5
- Operator's manuals, open on a Scania server: DC13 XPI Issue 16.0 [src:scania-opm-2998163-dc13-xpi-industrial] and DC13 PDE Issue 9.0 [src:scania-opm-2975753-dc13-pde-industrial]. They cover maintenance schedules, oil, fuel and coolant specifications, power classes, and inducement and torque-reduction logic.
- Installation manuals: engine mounting, PTO and general tightening torques [src:scania-im-engine-installation-issue9]; electrical systems [src:scania-im-electrical-systems-issue10].
- Spec sheets per rating [src:scania-dc13-074a-331kw-spec-sheet], [src:scania-dc13-085a-405kw-spec-sheet], [src:scania-dc13-312a-294kw-spec-sheet].
- Missing: workshop manuals (clearances, overhaul procedures, wear limits). They sit in Scania's Technical Information Library behind a Scania-account sign-in [src:scania-til-technical-information-library]. A DC12 operator's manual is served without login but was not text-extracted [src:scania-opm-dc12-ems-s6-pde-industrial].

### 2. Sensors, wiring, ECU I/O (20): suggested 2/5
- Customer-side harness connectors C4001, C4002, C4071, C4089 with per-pin functions (power, CAN high/low, inputs) and the oil level sensor connection [src:scania-im-electrical-systems-issue10].
- Aftertreatment sensor set and locations: upstream and downstream NOx sensors with control units, SCR exhaust temperature sensors, DPF differential pressure sensor, reductant doser [src:scania-dc13-312a-294kw-spec-sheet p.4], [src:scania-dc13-085a-405kw-spec-sheet p.3].
- The EMS sensor set can be inferred from the SPNs it reports: oil pressure, intake manifold pressure and temperature, turbo speed, coolant temperature and level, air mass flow, fuel delivery pressure, etc. [src:scania-im-fault-codes-dm1-issue6 p.4-].
- Missing: sensor transfer functions, the EMS-to-sensor pinout, actuator specifications. These are in workshop information that was not reached. Search results point to "EMS S8 control unit" documents on Scribd, which were not opened.

### 3. Performance and energy balance (15): suggested 4/5
- Gross power, torque and BSFC at full, 3/4 and 1/2 load at 1200/1500/1800/2100 rpm, plus full-load curves: DC13 074A, with heat rejection to coolant [src:scania-dc13-074a-331kw-spec-sheet p.1-2]; DC13 085A, with reductant consumption [src:scania-dc13-085a-405kw-spec-sheet p.1-2]; DC13 312A, with full-load BSFC, reductant and heat rejection to coolant [src:scania-dc13-312a-294kw-spec-sheet p.2]. ISO 3046 test conditions and fuel properties are stated on each sheet.
- Measured stationary and dynamic data behind LiU Diesel 2 are described (235 stationary samples, 69,598 dynamic samples) but not released [src:ekberg-2018-sims-open-mvem-validation sec. 2].
- Missing: intake airflow, exhaust flow and temperature, and boost against speed on any spec sheet.

### 4. Academic models and open validation data (15): suggested 4/5
- LiU Diesel 2: an open-source, validated mean-value model of a Scania 12.7 L inline six (wastegate + throttle) with a complete parameter file [src:ekberg-2018-sims-open-mvem-validation], [src:liu-ekberg-2018-sne-open-mvem-hd-diesel], [src:liu-diesel2-software-2018], [src:liu-diesel2-poster-2018].
- LiU Diesel (EGR + VGT): open Simulink model with full parameters [src:liu-tcdi-egr-vgt-software-2011]. The engine maker is not named in the package. The companion control paper has a Scania co-author [src:wahlstrom-2005-ifac-pid-egr-vgt]. The 2011 journal paper could not be opened [src:wahlstrom-eriksson-2011-vgt-egr-mvem].
- Fleet datasets exist (Scania Component X, APS failure), but they are anonymised and do not describe an engine system [src:scania-component-x-dataset-2024], [src:uci-aps-failure-scania-2016].
- Missing: released measurement data for a named DC13 variant.

### 5. Datalink (10): suggested 4/5
- J1939 message set with identifiers and bit-level content, e.g. EEC1 0CF00400, DM1 EMS 18FECA00, DM1 EEC3 18FECA3D for SCR. Also covers the flash-code request switch and fault-code erase procedure [src:scania-im-can-interface-issue10].
- DM1 FMI table 0-21 and the SPN list with names and descriptions [src:scania-im-fault-codes-dm1-issue6].
- Warning-lamp states and torque-reduction timings for low reductant level and SCR/aftertreatment faults [src:scania-opm-2998163-dc13-xpi-industrial, Emission control; Reaction to fault in the SCR system].
- Missing: trigger thresholds and SPN/FMI combinations per fault, and the Scania-proprietary flash-code list. The proprietary list was not found on a Scania host; mirrors exist on scania-club.com and boat-manuals.com, not opened.

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 3/5
- Maintenance schedule. The Stage V oil-change interval depends on average fuel consumption and oil grade (LDF-4: 750 h below 32 l/h, 500 h above; other oils 500/400 h). Power classes ICFN/IFN/PRP/COP define duty cycles [src:scania-opm-2998163-dc13-xpi-industrial, Maintenance interval; Power classes].
- Oil grades (Scania LDF-4, E7, ACEA E6/E9, API CK-4 for DPF engines); coolant with 35-55 % antifreeze by volume [src:scania-opm-2998163-dc13-xpi-industrial]. PDE engines: 500 h, or 750 h with an 80 l sump; ACEA E5/E7, low-ash oils not recommended [src:scania-opm-2975753-dc13-pde-industrial].
- Missing: wear limits (workshop manual) and any B10/B50 statement.

### 7. Installed base (5): suggested 0/5 (unknown)
- Not found. Searched Scania press pages and the web for 13-litre production totals and milestones. Only vehicle milestones were found, for example the 1,000,000th vehicle from Zwolle (not opened).

### 8. Access friction (5): suggested 4/5
- Spec sheets, installation manuals, CAN and DM1 documents are open on scania.com. Operator's manuals are open by direct link on Scania's TIL servers. Workshop information needs a Scania account [src:scania-til-technical-information-library]. The LiU models are open.

## Gaps and risks
- Workshop-level data are not openly reachable: clearances, wear limits, sensor curves, EMS pinout. The ratings would rely on unofficial mirrors (Scribd, scania-club) not yet opened.
- The open models do not cleanly match a production variant. LiU Diesel 2 is a wastegate/throttle engine without EGR. The EGR/VGT model is unnamed.
- DC12 is barely documented in the opened sources.
- Production figure missing.

## Searched without result
- Wahlström & Eriksson 2011 (DiVA post-print and the 2009 PhD thesis on DiVA): fetches timed out or returned no content.
- Linköping FDI papers on Scania engines (Svärd et al., Kiffer thesis): DiVA timed out.
- Scania workshop manual DC13: no open copy found.
- Scania DC12 operator's manual: PDF served but text extraction failed.
- Scania 13-litre production totals: none found.
