# Detroit Diesel Series 60, 12.7 L DDEC IV (non-EGR)

Facts live in `data/engines/ddc-s60/facts/`; this page says what they cover, where they come from, how far they can be trusted, and what is still missing. Page numbers in citations are 1-based file pages, the same numbers the facts use. Confidence classes follow `sources/README.md`: A is a DDC document that covers this variant, B is a government document on this exact variant (CARB certification, Army TMs), C is a sibling-variant DDC document.

## Variant definition

`ddc-s60-12.7-ddec4`: Series 60, 12.7 L (130 x 160 mm, 775 in³) inline six, four-stroke, single overhead camshaft, four valves per cylinder, cam-driven electronic unit injectors (EUI), one turbocharger with wastegate, air-to-air charge air cooler, no EGR, no aftertreatment, DDEC IV controller with SAE J1587/J1708, J1922 and J1939 data links. It covers the standard-power rating group of the certification data (2000 model year engine codes 1164-1195, model codes TK and MK); the premium group (codes 1152-1163, PK and BK) is the sibling `ddc-s60-12.7-ddec4-premium`, certified with another injector and other turbochargers [src:epa-hd-highway-certification-archive-ddc-series-60-12-7l-1998-2003 p.1] built in model years 1999-2002 [src:ddc-6se483-series-60-service-manual-2004 p.29] [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.2]. Model letter M or G means 12.7 L standard, B or P means 12.7 L premium, and K means DDEC III or IV [src:ddc-series-60-model-description-chart p.1].

Hardware differs inside the variant:

- Pistons: the service manual gives premium engines (PK, BK) built from 16 March 1998 forged-steel domes, aluminium skirts and closed-end connecting rods, and non-premium engines cast-iron domes and skirts with open-end rods [src:ddc-6se483-series-60-service-manual-2004 p.380]. The M915A3 engine, a standard-power rating, does not follow that rule: its piston pin floats in skirt, dome and rod eye and is held by two retaining rings, the closed-end rod build [src:army-tm-9-2320-302-34-m915a3 p.376], with cylinder kit 23524596 [src:army-tm-9-2320-302-24p-m915a3-repair-parts p.41]. Corrected after the assumption audit: this page said the M915A3 engine has the cast-iron cross-head piston, on the strength of a pin wear limit alone. Pistons and rods therefore do not separate the standard-power variant from the premium sibling; the certified injector and turbocharger numbers do ([audit report](../reports/audit-ddc-s60.md), Section 7).
- Camshaft and injector height change with model year: 81.0 mm injector height on 1999 and early-2000 camshafts, 82.1 mm on the 2000-2002 camshafts 23528308/309 and 23528605/606 [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.2].
- Compression ratio is printed as "15.0:1 or 16.5:1" for the 12.7 L family, without saying which ratings or years use which [src:ddc-6se483-series-60-service-manual-2004 p.29]. The evidence found points to 16.5 for the M915A3 build: its cylinder kit is replaced by R23532554 on the manufacturer's parts site [src:dtna-excelerator-dde-23524596 p.1], and aftermarket catalogues print 16.5:1 for that kit [src:dsg-series-60-parts-catalog-2025 p.8]; that the original kit had the ratio of its replacement is an inference.

Reference rating: the M915A3 truck tractor rating of 430 hp at 2100 rpm (governed speed 2100 rpm), with peak torque 1,450 lb-ft at 1200 rpm [src:army-tm-9-2320-302-34-m915a3 p.40] [src:army-tm-9-2320-302-34-m915a3 p.41]. The 2001 unit-maintenance TM prints 1400 lb-ft [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.32]. The 1,450 lb-ft value is canonical because it agrees with the 2000 MY CARB engine codes rated 430 hp at 2100 rpm [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3]. Both TMs print the displacement as "755 CID", a misprint of 775; no fact records it.

One sibling variant, `ddc-s60-14.0-genset-6063hv35`, holds a 2007 energy balance for a 14.0 L DDEC V genset engine. Its values must not be used for the 12.7 L truck engine except as scaling guidance.

## Geometry

Known, confidence A: bore, stroke, displacement, seven main bearings, firing order 1-5-3-6-2-4 (visual, Figure 7) [src:ddc-6se483-series-60-service-manual-2004 p.29]; valve arrangement and single overhead camshaft [src:ddc-6se483-series-60-service-manual-2004 p.24]; valve lash (intake 0.203 mm; exhaust 0.660 mm, or 0.508 mm for the 2002 BK with the 797A brake), injector height, Jake Brake lash and cam-timing range per model code and year, in table `geometry.valve_train_settings` [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.2]. Crankshaft mass, confidence B: 408 lb [src:army-tm-9-2320-302-34-m915a3 p.296].

Gaps and assumptions:

- Connecting-rod length is a fact since the assumption audit: 269.25-269.35 mm between the bore centres [src:ddc-6se483-series-60-service-manual-2004 p.460]; the model had assumed 258 mm. Valve timing angles, valve lift, clearance volume and manifold volumes were not found; valve head diameters come from replacement-valve dimensions (intake 44.0 mm, exhaust 39.5 mm) [src:usseal-v01567-series-60-intake-valve p.1] [src:usseal-v01566-series-60-exhaust-valve p.1]. The valve events are a class fallback with a range, not calibration parameters.
- Compression ratio per rating is not printed. The model keeps 15.0:1 with the range 15.0-16.5 and the sensitivity study runs both ends (assumption D3, estimated).
- Flywheel inertia is unknown. Assumption: an SAE 1 flywheel value from a comparable 12-13 L engine, labelled assumed.

## Rating and performance

Known, confidence B: the CARB Large Engine Model Summary for engine family YDDXH12.7EGL (2000 MY) gives each rating's power at rated speed, peak torque at 1200 rpm, and fuel delivery in mm³/stroke and lb/h at both points. It covers 22 low/standard-power codes and 6 premium codes from 330 to 500 hp [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3] [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.4]. These are SAE gross values and give two BSFC points per rating. M915A3 rating, idle 600 rpm and a "high idle" of 1600 rpm stated in a noise warning [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.10]. The DDEC IV governor is a limiting-speed governor with up to 300 rpm droop [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.479].

Sibling, confidence C (visual): the 14.0 L genset BSFC at 10-100 % load at 1800 r/min (0.362 lb/bhp-h at 490 bhp), BMEP 252 psi [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.1] [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.3].

Gaps and assumptions:

- No full-load torque or power curve against speed was found for any 12.7 L DDEC IV rating. Searched: DDC spec sheets on generator-info.com (only 2005-2007 EGR sheets and an EGR-era brochure), web searches for 1999-2002 Series 60 spec sheets, and both M915A3 TMs. Assumption: build the full-load curve as a straight torque line from 1200 rpm peak to rated power at 2100 rpm, shaped like the 2005 DDC curve [src:ddc-3sa353-series-60-truck-spec-sheet-2005 p.2]. Label it assumed and validate only at the two CARB points.
- No part-load BSFC map for the truck rating. Assumption: scale the genset part-load curve shape to the CARB full-load BSFC points.
- Governor high-idle (no-load) speed is not published for the M915A3. The manufacturer's typical on-highway setting for the standard-power base group is a droop of 125 rpm [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.652], which gives 2225 rpm (assumption D13, literature; range 2100-2250 rpm).

## Air path

Known: 1990 and later 12.7 L engines use the Garrett TMF turbocharger [src:ddc-6se483-series-60-service-manual-2004 p.1385]; for the M915A3 the unit is part 23522188, a Garrett GT4294JNS or GTA4294 or a BorgWarner K31 (see the turbocharger map item below and the [assumption audit report](../reports/audit-ddc-s60.md), Section 4). Wastegate actuator calibration is 210.29-217.19 kPa for 1.016 mm rod travel on the Garrett 12.7 L 330-500 hp unit, and 234.22-234.63 kPa for 1.45-2.26 mm on the BorgWarner 12.7 L 330-430 hp unit (visual check of Table 6-1) [src:ddc-6se483-series-60-service-manual-2004 p.1400]. For the M915A3, DDC part number 23522188 is supplied as either a Garrett or a Warner turbocharger. The Garrett version uses the wastegated turbine housing 451911-27, the compressor cover 447844-17 and housing 451638-7 [src:army-tm-9-2320-302-24p-m915a3-repair-parts p.91] [src:army-tm-9-2320-302-24p-m915a3-repair-parts p.92] (corrected after the assumption audit: this page called 451911-27 a compressor housing). Its wastegate calibrations are 31 psi (Garrett) and 34 psi (3K) [src:army-tm-9-2320-302-34-m915a3 p.400] [src:army-tm-9-2320-302-34-m915a3 p.394]. Operating limits, confidence A: maximum inlet restriction 3.0 kPa with a clean filter and 5.0 kPa with a dirty one, exhaust back pressure 10.1 kPa, CAC pressure drop 10.1 kPa, and 16.7 °C ambient-to-inlet temperature rise [src:ddc-6se483-series-60-service-manual-2004 p.1681]. Turbocharger shaft thrust float and radial play limits come from both 6SE483 and the TM. The two disagree on axial clearance: 0.10-0.23 mm for TMF against 0.051-0.081 mm in the TM. Both are recorded.

Sibling, confidence C: 14 L genset air flow 1105 cfm, exhaust flow 2903 cfm at 944 °F, intake manifold pressure 62 in. Hg (gauge assumed), compressor outlet temperature 358 °F, GT47 wastegated turbocharger [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.2].

Gaps and assumptions:

- Compressor and turbine maps: the maker's catalogue sheet of the Garrett GT4294 731376-1 carries a compressor map and turbine flow curves [src:garrett-gt4294-731376-1-catalog-sheet-2005 p.1], stored as points in `data/reference/garrett-gt4294-731376-1-catalog-sheet-2005/maps.toml` and read at the map's own reference conditions, 545 °R and 13.95 psi [src:garrett-performance-products-catalog-2002 p.42]. It is a part-level map. Established: Detroit Diesel 23522188 is filled by Garrett and by BorgWarner; the Garrett unit was the GT4294JNS 702015 until April 2000 and the GTA4294 714788 after [src:ddc-6se483-series-60-service-manual-2004 p.1453]; 714788 has the same rotating assembly as the catalogue unit (CHRA 712402, both wheel part numbers) [src:turbomaster-garrett-714788-5001s p.1] [src:turbomaster-garrett-731376-5001s p.1]. Different: the fitted compressor cover and the wastegated turbine housing 451911-27. Two other units are possible on an engine of this rating (GT4294JNS 702015, BorgWarner K31); for the K31 no map was found. The transfer and its ranges are in `transfer.toml` next to the map. Corrected after the assumption audit: this page said no map is published and proposed a scaled map.
- Boost and air flow at rated power are not published for any 12.7 L rating (the dealer network holds them). The wastegate actuator setting is a fact (210.29-217.19 kPa for 1.016 mm travel); that the valve starts to open there is an inference (assumption D8, estimated).
- Intake and exhaust manifold volumes and the CAC effectiveness are unknown. Assumption: CAC outlet 16.7 °C above ambient at full load, which is the DDC installation limit.

## Fuel system

Known, confidence A: cam-driven EUI with ECM solenoid control [src:ddc-6se483-series-60-service-manual-2004 p.27]. Gear supply pump, relief valve at 448-517 kPa [src:ddc-6se483-series-60-service-manual-2004 p.846]. A 2.0 mm return orifice [src:ddc-6se483-series-60-service-manual-2004 p.782]. Supply pressure at the secondary filter: normal 517 kPa (75 psi), minimum 345 kPa. Table 11-2 prints "577 (75)"; 577 is marked non-canonical against Table 2-2's 517 [src:ddc-6se483-series-60-service-manual-2004 p.870] [src:ddc-6se483-series-60-service-manual-2004 p.1681]. No-load spill 4.9 L/min at 2100 r/min, suction limits 20 and 41 kPa. No. 2-D fuel specification (cetane ≥ 45, 1.9-4.1 cSt, ≤ 0.05 % S) [src:ddc-6se483-series-60-service-manual-2004 p.1322]. Fuel delivery per stroke at peak power and peak torque, confidence B [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3].

Gaps and assumptions:

- Peak injection pressure, nozzle hole count and size, and injection rate shape: not published. Assumption: EUI-typical peak pressure of about 200 MPa and a triangular rate shape, as calibration parameters.
- Injection timing maps: not published. Assumption: start of injection set by calibration to match the CARB fuel rates and the 2000 MY NOx certification value of 3.9 g/bhp-h FTP [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.2].
- Fuel lower heating value: the service manual's table of typical fuels gives CONUS DF-2 as 131,207 Btu/gal at 34.2 API, which is 42.87 MJ/kg [src:ddc-6se483-series-60-service-manual-2004 p.1324]; BTU/gal is not a project unit, so the figure sits in the note of `fuel.cetane_number.typical` and in assumption K2 (literature). The certification test fuel is not documented.

## Combustion

Nothing engine-specific was found: no cylinder pressure, heat release or ignition delay data. 6SE483 states roughly 3445-4134 kPa compression pressure and 538 °C end-of-compression temperature, but at a 15:1 ratio in a generic four-stroke description [src:ddc-6se483-series-60-service-manual-2004 p.21]. Not recorded. Assumption: a Wiebe heat release calibrated against the CARB BSFC points and the sibling's exhaust temperature trend.

## Thermal (cooling and lubrication)

Known, confidence A: thermostats 88 °C start and 96 °C fully open in Table 11-2, against 86-89 °C start and 97 °C fully open in the section 4.5 text. Both are recorded with their conditions [src:ddc-6se483-series-60-service-manual-2004 p.1681] [src:ddc-6se483-series-60-service-manual-2004 p.1256]. Two thermostats. Coolant flow 341 L/min at 2100 r/min and 276 L/min at 1800 r/min. Engine coolant capacity 23 L. Maximum top tank 99 °C. Pressure cap 69 kPa minimum in Table 11-2, 62 kPa recommended in section 4.6. Lubrication: 345 kPa at rated speed, 290 kPa at idle (2100 r/min rating), gallery oil maximum 110 °C, pan maximum 113 °C, oil flow 136 L/min, capacities 36 L with two filters [src:ddc-6se483-series-60-service-manual-2004 p.1680]. Regulator valve 310 kPa, relief valve 724 kPa, filter bypass 124-145 kPa differential. M915A3 installation, confidence B: cooling system 65 qt, oil refill 41 qt, radiator working pressure 10 psi [src:army-tm-9-2320-302-34-m915a3 p.40].

Sibling, confidence C: heat rejection to coolant 7950 Btu/min, to charge air 5150 Btu/min, radiated 3950 Btu/min, to fuel 150 Btu/min, coolant flow 96 gal/min, oil consumption 0.18 lb/h, all at 490 bhp and 1800 r/min [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.2] [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.3].

Gaps and assumptions:

- No heat rejection data for any 12.7 L truck rating. Assumption: scale the genset fractions (coolant about 0.27 of fuel energy at full load) to the 12.7 L fuel rate, then calibrate wall heat transfer to them.
- Water pump and oil pump curves are not published. Assumption: flow proportional to speed through the two Table 11-2 points.

## Friction

Not published (the genset sheet leaves "Friction Horsepower" blank [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.3]). Assumption: a Chen-Flynn friction correlation tuned so that brake power at the CARB points matches the indicated power implied by the fuel rate. The ECM broadcasts a "Nominal Friction - Percent Torque" in J1939 EEC3 (1 %/bit, -125 % offset), an ECM-calculated value that could serve as a cross-check if logged from a real engine [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.568].

## Sensors

Known, confidence A:

- Types: thermistors for CTS, OTS, FTS and ATS. Variable capacitance for oil and boost pressure. Variable reluctance for the TRS. Throttle potentiometer output 0.5-4.5 V [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.147] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.155].
- Locations: CTS at the right rear of the head, OTS and OPS in the main gallery, ATS under the intake manifold, TBS on the intake manifold, FTS and FPS in the secondary filter. The SRS pin passes about 45° before TDC of cylinder 1 [src:ddc-6se483-series-60-service-manual-2004 p.1005] [src:ddc-6se483-series-60-service-manual-2004 p.1008].
- Supply and pinout: 5 V sensor supply on cavity W-1 and the full 30-pin ESH-to-ECM pinout [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.107].
- Fault thresholds: above 95 % (normally 4.75 V) or below 5 % (0.25 V) of supply, per flash code, for CTS, OTS, FTS, ATS, TBS, OPS, FPS, CLS and TPS [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.295] [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.252].
- Protection delays: low oil pressure 7 s, high oil temperature 2 s [src:ddc-6se483-series-60-service-manual-2004 p.995] [src:ddc-6se483-series-60-service-manual-2004 p.997].
- Sensor ranges from the J1587 definitions: OPS 0-65 psi, CTS 0-300 °F.

Gaps and assumptions:

- Transfer functions (thermistor resistance against temperature, pressure-sensor voltage against pressure) are not printed in any stored document. The DDEC IV manual figures for the Series 60 sensors are product drawings, not curves (checked on the rendered pages), and the 6SE497 editions give only the 5 %/95 % thresholds. Assumption: a generic NTC Beta model through the 5 %/95 % points, and linear pressure sensors from 0.5 V to 4.5 V over the J1587 sensor range. Both labelled assumed. DDEC III and IV sensors differ, so DDEC III tables must not be borrowed.
- The timing reference sensor gives 36 pulses per crankshaft revolution [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 p.30]; a fact since the assumption audit (it was assumed).

## ECU

Known, confidence A: DDEC IV standard on-highway ECM 23519307, 11-14 V normal operating voltage. Degraded operation is given as 8-11 V in 7SA742 (2002) and 6-11 V in the 1997/2000 troubleshooting guides; both are recorded [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.85]. Injectors are not fired below 120 rpm. ECM ambient range -40 to 105 °C. Engine protection monitors coolant level, coolant temperature, oil pressure and oil temperature, with Warning, 30 s Rampdown or Shutdown [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.309]. Overtemperature protection on 1999 MY and later engines (release 26.0+) reduces torque before warning the driver [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.314]. Idle shutdown timer 1-100 min, enabled above 40 °C. The complete flash code to J1587 PID/SID/FMI table is in 7 table facts [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.122]. Trigger details: flash code 45 compares oil pressure against a speed-dependent minimum, flash code 61 needs oil above 30 °C, flash code 37 needs more than 60 psi, flash code 54 uses vehicle speed under 3 mph.

Gaps and assumptions:

- Protection thresholds (coolant and oil temperature limits, the oil-pressure-against-speed curve, the rampdown target percentage) are calibration values and not published. Assumption: coolant warning at the 99 °C top-tank limit and oil at the 113 °C pan limit from Table 11-1/11-2. Oil pressure minimum follows the idle and rated values (255-290 kPa idle, 345 kPa rated) scaled down by a margin, all labelled assumed.
- Fault maturation times are given only for oil pressure (7 s) and oil temperature (2 s). Assumption: 2 s for the other sensor range faults.

## Datalink

Known, confidence A: J1587 MID 128, the PID list with update rates and resolutions in 25 table facts, and a 40 m maximum J1708 bus length [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539]. J1939 runs at 250 kbit/s, least significant byte first, on circuits 925/926/927. The J1939 PGNs carry transmission rate and priority, for example EEC1 engine-speed-dependent, EEC2 50 ms, engine temperature 1 s, fluid level/pressure 0.5 s, inlet/exhaust conditions 0.5 s with boost at 2 kPa/bit [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.566] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.579]. Byte positions and scaling are recorded as `datalink.j1939.signals`. Diagnostic connector: 9-pin Deutsch for J1939/J1708, or 6-pin for J1708 only.

Gaps and assumptions: the J1939 source address and the DM1/DM2 support of DDEC IV were not found in the stored text. Assumption: source address 0 (engine #1) and J1587 PID 194 as the diagnostic channel.

## Maintenance and fluids

Known, confidence A:

- Vehicle intervals from 6SE483 section 13.5: oil, oil filter, fuel filter and coolant filter every 15,000 mi or 6 months; drive belts and air compressor every 7,500 mi; tune-up every 60,000 mi or 24 months; closed breather every 200,000 mi [src:ddc-6se483-series-60-service-manual-2004 p.1737] [src:ddc-6se483-series-60-service-manual-2004 p.1741]. 6SE483 notes that its drain table applies to pre-1998 engines and defers to 7SE270 for later ones.
- 7SE270 (2007) for pre-2007 Series 60: 15,000 mi highway, 6,000 mi transit, 6,000 mi, 300 h or 1 year for fire and rescue [src:ddc-7se270-lubricating-oil-fuel-filters-2007 p.21].
- Initial valve lash and injector height check at 60,000 mi or 24 months [src:ddc-6se483-series-60-service-manual-2004 p.1701].
- Oil: API CH-4 or CI-4 for non-EGR engines, 15W-40, HT/HS ≥ 3.7 cP, used-oil condemning limits (soot 1.5 %, fuel 2.5 %, Fe 150 ppm, Cu 30 ppm) [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006 p.86] [src:ddc-6se483-series-60-service-manual-2004 p.1336].
- Coolant: 50/50 glycol, freeze and boil table, nitrite 900-3200 ppm, test every 20,000 mi, drain at 300,000 mi (SCA) or 600,000 mi (OAT) [src:ddc-7se298-coolant-requirements-2007 p.13] [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006 p.110].

The 2006 operator's guide covers pre-EPA07 Series 60 engines, both non-EGR and October 2002+ EGR, with DDEC IV and DDEC V. Its maintenance and coolant tables are not split by model year; only the oil category is split by EGR. Its values may postdate 1999-2002 practice.

Gaps: no DDC B10/B50 or overhaul life. Assumption: overhaul interval as a distribution with no fixed source value, flagged for the degradation work.

## Wear and service limits

Known, confidence A, from the 6SE483 specifications tables:

- block bore and deck flatness [src:ddc-6se483-series-60-service-manual-2004 p.764]
- liner bore (new 130.00-130.05 mm, used limit 130.100 mm) and protrusion [src:ddc-6se483-series-60-service-manual-2004 p.765] [src:ddc-6se483-series-60-service-manual-2004 p.475]
- cross-head ring gaps and skirt clearance [src:ddc-6se483-series-60-service-manual-2004 p.766]
- crankshaft journals and end play [src:ddc-6se483-series-60-service-manual-2004 p.768]
- rod and main bearing clearance (new 0.040-0.127 mm, limits 0.152 and 0.151 mm) and shell thickness [src:ddc-6se483-series-60-service-manual-2004 p.769]
- camshaft and bearing clearances, gear backlash (limit 0.305 mm) [src:ddc-6se483-series-60-service-manual-2004 p.770]
- head flatness, valve recess, valve guides, rocker shaft and cam follower [src:ddc-6se483-series-60-service-manual-2004 p.771] [src:ddc-6se483-series-60-service-manual-2004 p.774]

Confidence B, M915A3 engine: liner, ring gaps, piston pin, rod bore, bearing shell, head resurfacing 0.762 mm, block resurfacing 0.25 mm and main bore [src:army-tm-9-2320-302-34-m915a3 p.371] [src:army-tm-9-2320-302-34-m915a3 p.374]. The TM values match 6SE483 except where noted in each fact: valve recess 1.4-1.6 mm against 1.4-1.8 mm, main bore 133.025 mm against 133.020 mm, second ring gap minimum 0.81 mm against 0.79 mm.

Gaps: wear rates themselves (mm per hour or per mile) are not in any OEM document. Assumption: rates from the degradation literature, scaled so that the limits above are reached near the assumed overhaul life.
