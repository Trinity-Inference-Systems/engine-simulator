# Kubota V-series industrial (V2403, V3307, V3800)

## Variants

| Variant | Model years | Displacement | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications |
|---|---|---|---|---|---|---|---|---|---|
| V2403-M-E3B / -M-T-E3B (IDI) | manual issued 2009, revised 2014 [src:kubota-wsm-03-m-e3b-2014 p.2]; V2403-M-E3B sold as EPA Interim Tier 4 / Stage IIIA [src:kubota-v2403-m-e3b-spec-sheet-2007 p.1] | 2434 cm³, 87.0 × 102.4 mm, CR 23.2 (NA) / 23.0 (T) [src:kubota-wsm-03-m-e3b-2014 p.I-6] | 36.5 kW (NA) / 44.0 kW (T) SAE gross intermittent at 2700 rpm [src:kubota-wsm-03-m-e3b-2014 p.I-6] | mechanical all-speed governor; electronic governor option [src:kubota-wsm-03-m-e3b-2014 p.2] | Denso PFR 4M mini pump, OPD mini nozzle, E-TVCS swirl chamber [src:kubota-wsm-03-m-e3b-2014 p.I-6] | NA or turbo; no EGR [src:kubota-wsm-03-m-e3b-2014 p.I-6] | none | none | industrial OEM |
| V2403-M-DI-E3B / -M-DI-T-E3B | as above [src:kubota-wsm-03-m-e3b-2014 p.2] | 2434 cm³ | not read | mechanical | direct injection [src:kubota-wsm-03-m-e3b-2014 Sec. I-2 Specification] | NA or turbo | none | none | industrial OEM |
| V2403-CR-TIE4 and V2403 generator Tier 4 Final | Tier 4 Final [src:kubota-om-cr-tie4-1j778-89157]; MY2023 certificate [src:multiquip-dca40ssku4f2-emission-data-2023 p.2] | 2.4 L, CR 16.0:1 (genset) [src:multiquip-dca40ssku4f2-emission-data-2023 p.1] | 48.3 hp at 1800 rpm (genset) [src:multiquip-dca40ssku4f2-emission-data-2023 p.1] | ECM [src:multiquip-dca40ssku4f2-emission-data-2023 p.1] | electronic direct injection [src:multiquip-dca40ssku4f2-emission-data-2023 p.1] | turbo, EGR, charge air cooler [src:multiquip-dca40ssku4f2-emission-data-2023 p.1] | DOC [src:multiquip-dca40ssku4f2-emission-data-2023 p.2] | not verified | generator sets, welders [src:multiquip-dca40ssku4f2-emission-data-2023 p.3] |
| V3307-DI-T-E3B | manual 2007, revised 2013 [src:kubota-wsm-07-e3b-2014 p.2–3] | 3331 cm³, 94.0 × 120 mm, CR 20.0 [src:kubota-wsm-07-e3b-2014 p.9] | 55.4 kW SAE gross intermittent at 2600 rpm [src:kubota-wsm-07-e3b-2014 p.9] | mechanical all-speed governor [src:kubota-wsm-07-e3b-2014 p.9] | Bosch PFR4KZ mini pump, Bosch P nozzle [src:kubota-wsm-07-e3b-2014 p.9] | turbo, external EGR (cooler + mechanical water-cooled valve + reed valve) [src:kubota-wsm-07-e3b-2014 p.9] | none | none | compressors, saws, pumps, chippers, pavers, compactors (07 series) [src:kubota-kea-07-series-news-2021] |
| V3307-CR-TE4B / -TIE4B (DOC only) | manual 2015 [src:kubota-wsm-07-cr-e4b-2015 p.1] | 3331 cm³, CR 17.5 [src:kubota-wsm-07-cr-e4b-2015 Sec. I-2 Specifications] | 55.4 kW SAE gross intermittent at 2600 rpm [src:kubota-wsm-07-cr-e4b-2015 Sec. I-2 Specifications] | ECU with engine-side (E) and machine-side (V) connectors [src:kubota-dm-07-cr-e4b-2015 p.1-M21] | Denso common rail [src:kubota-wsm-07-cr-e4b-2015 Sec. I-2 Specifications] | turbo, external EGR (cooler + electric valve + reed valve) [src:kubota-wsm-07-cr-e4b-2015 Sec. I-2 Specifications]; intake throttle and MAF sensor [src:kubota-dm-07-cr-e4b-2015 p.1-M14 to 1-M16] | TE4B: DOC + DPF; TIE4B: DOC only [src:kubota-wsm-07-cr-e4b-2015 p.1] | CAN1; DTC as P-code and J1939 SPN-FMI [src:kubota-dm-07-cr-e4b-2015 p.1-M21, Sec. 1-S] | industrial OEM |
| V3800DI-T-E3B / -E3CB / -E3BG | manual 2007/2010 [src:kubota-wsm-v3-e3b-2010 p.2] | 100 × 120 mm [src:kubota-wsm-v3-e3b-2010 Specifications] | not read | mechanical (not verified) | mechanical injection (not verified) | turbo (model code T) | none | none | industrial OEM; BG = generator version [src:kubota-wsm-v3-e3b-2010 p.2] |
| V3800-CR-TE4/TIE4(C), V3800-TIE4 | Tier 4; manual revisions 2015–2017 [src:kubota-dm-v3800-cr-tie4-2017 p.2] | 3769 mL, 100.0 × 120.0 mm in the M5-111 tractor [src:nttl-test-2152-kubota-m5-111-2016 p.2] | not read | ECU | common rail [src:kubota-dm-v3800-cr-tie4-2017 p.1] | turbo + air-to-air intercooler (tractor) [src:nttl-test-2152-kubota-m5-111-2016 p.2] | TIE4 / TIE4C DOC only [src:kubota-dm-v3800-cr-tie4-2017 p.1]; DEF system on the M5-111 [src:nttl-test-2152-kubota-m5-111-2016 p.2] | DTC list shared with V3307/V2607 CR-T-E4 [src:kubota-dtc-list-cr-t-e4-12v p.1] | industrial OEM; M5-111 tractor, rated 2600 rpm, CR 17.0 [src:nttl-test-2152-kubota-m5-111-2016 p.2] |
| V3800-CR-TI-E4B | Interim Tier 4 / Stage IIIB [src:kubota-v3800-cr-ti-e4b-spec-sheet p.1] | 3.769 L, 100.0 × 120.0 mm [src:kubota-v3800-cr-ti-e4b-spec-sheet p.2] | 84.8 kW at 2600 rpm, 375.1 Nm at 1500 rpm [src:kubota-v3800-cr-ti-e4b-spec-sheet p.2] | ECU | common rail [src:kubota-v3800-cr-ti-e4b-spec-sheet p.2] | turbo + aftercooler [src:kubota-v3800-cr-ti-e4b-spec-sheet p.2] | DOC + DPF [src:kubota-v3800-cr-ti-e4b-spec-sheet p.2] | not verified | industrial OEM |
| V3800-TIE5HB-KEA-1 | Tier 4 / Stage V [src:kubota-v3800-tie5hb-kea-brochure p.3] | 3.769 L [src:kubota-v3800-tie5hb-kea-brochure p.3] | 96.4 kW at 2400 rpm, 446.6 Nm at 1800 rpm [src:kubota-v3800-tie5hb-kea-brochure p.3] | ECU | common rail [src:kubota-v3800-tie5hb-kea-brochure p.3] | turbo + aftercooler, external cooled EGR [src:kubota-v3800-tie5hb-kea-brochure p.3] | DOC + DPF + SCR [src:kubota-v3800-tie5hb-kea-brochure p.3] | not verified | power units, drills, compressors, excavators [src:kubota-v3800-tie5hb-kea-brochure p.2] |

Recommended simulation baseline: **V3307-CR-TE4B (E4B emission level; tier label not stated in the opened manuals; 55.4 kW at 2600 rpm, Denso common rail, turbo, external cooled EGR with electric valve, intake throttle, DOC + DPF).** It is the one variant with a complete workshop manual including allowable limits [src:kubota-wsm-07-cr-e4b-2015], a common-rail diagnosis manual with sensor resistance–temperature tables, ECU pin tables and a service-tool data list [src:kubota-dm-07-cr-e4b-2015], and a DTC list with set conditions that names the V3307 CR family [src:kubota-dtc-list-cr-t-e4-12v]. If the parent wants the simplest plant, V2403-M-E3B (mechanical IDI, no EGR) has a full workshop manual but no electronics to test diagnostics against.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 5/5
- V3307-CR-TE4B/TIE4B workshop manual: specifications, performance curves, wiring diagram, maintenance check list, DPF handling, servicing specifications with factory specification and allowable limit (valve guide clearance, tappet clearance, compression pressure, etc.) [src:kubota-wsm-07-cr-e4b-2015 Sec. 1-S].
- V3307-DI-T-E3B workshop manual with allowable limits [src:kubota-wsm-07-e3b-2014].
- V2403-M family workshop manual [src:kubota-wsm-03-m-e3b-2014]; V3800DI-T-E3B workshop manual [src:kubota-wsm-v3-e3b-2010].
- Missing: V3800-CR Tier 4 workshop manual not opened (copies exist on reseller sites); the Kubota "Diesel Engine Mechanism" companion manual (9Y021-01870/01876/01877) referenced by every WSM was not found.

### 2. Sensors, wiring, ECU I/O (20): suggested 4/5
- Resistance–temperature tables: coolant temperature sensor 20–100 °C (≈2.5 kΩ to 0.18 kΩ) measured across ECU terminals E66–E76 [src:kubota-dm-07-cr-e4b-2015 p.1-S156]; intake air temperature (MAF built-in) 20–80 °C [src:kubota-dm-07-cr-e4b-2015 p.1-S125]; exhaust gas temperature sensors 100–250 °C; sensor voltage-versus-temperature tables [src:kubota-dm-07-cr-e4b-2015 p.1-S155].
- ECU connector pin tables (E-connector engine side, V-connector machine side), e.g. E66 THW coolant temperature, E67 PIM boost pressure, E68 rail pressure, E69 MAF [src:kubota-dm-07-cr-e4b-2015 p.1-M21].
- Data monitor list with units and terminals: engine speed, boost, rail pressure target/actual, SCV current target/actual, injection quantity, EGR target/actual position, DPF differential pressure, exhaust temperatures [src:kubota-dm-07-cr-e4b-2015 p.1-M14 to 1-M16].
- Missing: pressure-sensor transfer curves and actuator coil specifications were not checked; equivalent V3800 data not verified.

### 3. Performance and energy balance (15): suggested 3/5
- Torque, BSFC and power curves for V3307-CR-TE4B and siblings, as images only [src:kubota-wsm-07-cr-e4b-2015 p.I-9]; same for V3307-DI-T-E3B [src:kubota-wsm-07-e3b-2014 p.10–11]; V2403-M-E3B curve sheet with BSFC axis [src:kubota-v2403-m-e3b-spec-sheet-2007 p.1].
- Rated-load fuel consumption, exhaust gas flow 155 cfm and exhaust temperature 918 °F for a V2403 Tier 4 Final generator engine at 1800 rpm [src:multiquip-dca40ssku4f2-emission-data-2023 p.1].
- PTO power and fuel use for a V3800-family tractor [src:nttl-test-2152-kubota-m5-111-2016].
- Missing: heat rejection, intake airflow and boost for any V-series model; curves must be digitised from images.

### 4. Academic models and open validation data (15): suggested 1/5
- Only the Nebraska tractor test [src:nttl-test-2152-kubota-m5-111-2016]. No paper on V2403, V3307 or V3800 found. A 1997 SAE paper on Kubota's 3.3 L engine series (978495) concerns the older V3300, a sibling outside scope, and was seen only as a catalogue entry.

### 5. Datalink (10): suggested 4/5
- DTC list for V3800/V3307/V2607-CR-T-E4 with P-code, J1939 SPN/FMI, set preconditions, thresholds (e.g. P0217 110-0 coolant ≥120 °C for 5 s; P0088 157-0 rail ≥197 MPa), limp-home action and recovery [src:kubota-dtc-list-cr-t-e4-12v p.1–2].
- Per-DTC procedures and CAN1 bus-off code [src:kubota-dm-07-cr-e4b-2015 Sec. 1-S]; service data monitor list [src:kubota-dm-07-cr-e4b-2015 p.1-M14].
- Missing: broadcast PGN list and rates.

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 4/5
- Schedule by service hours (50 to 3000 h, every 2 years), oil change 500 h for V3307-CR-TIE4/V3800-TIE4 and 400 h for V2403-CR-TIE4, API CJ-4 oil, 50/50 ethylene glycol coolant [src:kubota-om-cr-tie4-1j778-89157 Sec. Regular checks and maintenance work; Engine oil; Coolant].
- Allowable limits in the workshop manuals [src:kubota-wsm-07-cr-e4b-2015]; DPF ash cleaning at 6000 h on the Stage V V3800 [src:kubota-v3800-tie5hb-kea-brochure p.4].
- Emission useful life 5000 h for a V2403 Tier 4 Final family (regulatory durability period, not a B-life) [src:multiquip-dca40ssku4f2-emission-data-2023 p.3].
- Missing: published B10/B50; the operator's manual covers TIE4, not TE4B.

### 7. Installed base (5): suggested 0/5 (unknown)
- Only a company-wide total of more than 30 million Kubota engines [src:kubota-engine-discovery-about]; 07 series launched 2005 [src:kubota-kea-07-series-news-2021]. No V2403/V3307/V3800 figure found.

### 8. Access friction (5): suggested 3/5
- Spec sheets open on Kubota sites [src:kubota-v3800-cr-ti-e4b-spec-sheet] [src:kubota-v3800-tie5hb-kea-brochure]; Nebraska report open [src:nttl-test-2152-kubota-m5-111-2016]; DTC list on an equipment maker's site [src:kubota-dtc-list-cr-t-e4-12v].
- Workshop, diagnosis and operator's manuals only from dealer, equipment-maker and parts-reseller hosts [src:kubota-wsm-07-cr-e4b-2015] [src:kubota-dm-07-cr-e4b-2015]; Kubota sells them through dealers.

## Gaps and risks
- Performance data are images; values must be digitised and will carry reading error.
- No heat rejection, airflow or boost data, so the energy balance must be built from geometry and generic assumptions.
- No academic or open measured data on these models.
- The diagnosis manual host is a reseller file server with unstable paths.
- The DTC list's issuing organisation is not printed; it is attributed to Kubota from its content.
- The operator's manual covers the Tier 4 Final TIE4 variants, a sibling of the TE4B baseline.

## Searched without result
- "Kubota V2403", "Kubota V3307", "Kubota V3800" with paper, thesis, dynamometer, model: no engine-specific academic work found.
- B10/B50 life for V3307/V3800: only reseller blogs and forums.
- Production figures per model: only company totals.
- ManualsLib V3800-CR-TE4 diagnosis manual: page text not extractable beyond navigation.
- Parts-reseller directory listing for Kubota manuals: HTTP 404.
- Kubotabooks mirror V3800DI-T-E3B file: a parts list, not a workshop manual.
