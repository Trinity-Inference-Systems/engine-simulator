# Detroit Diesel Series 60

## Variants

Model codes, years and DDEC generation come from DDC bulletin 04 TS-43Rev4 [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.2]. Bore, stroke and compression ratio per displacement come from 6SE483 Table 1 [src:ddc-6se483-series-60-service-manual-2004 p.13]. The model letter K stands for DDEC III or IV and U for DDEC II [src:ddc-series-60-model-description-chart].

| Variant (model code) | Model years | Displacement | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications |
|---|---|---|---|---|---|---|---|---|---|
| 11.1 L WU | 1988-1993 | 11.1 L, 130 x 139 mm, CR 16.0:1 | not found | DDEC II | EUI | Turbo (TV51 through 1989, TV45 from 1991 on 11.1 L) [src:ddc-6se483-series-60-service-manual-2004 sec. 6] , no EGR | none | not verified for DDEC II | truck, coach |
| 11.1 L SK, WK / EK, LK | 1994-1997 / 1998-1999 | 11.1 L | not found | DDEC III / DDEC IV | EUI | Turbo, no EGR | none | J1587/J1708 and J1939 for DDEC IV [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 sec. 6] | truck, coach |
| 12.7 L GU | 1988-1993 | 12.7 L, 130 x 160 mm, CR 15.0 or 16.5:1 | not found | DDEC II | EUI | TMF turbo from 1990 [src:ddc-6se483-series-60-service-manual-2004 sec. 6], no EGR | none | not verified | truck, coach |
| 12.7 L GK | 1994-1998 | 12.7 L | not found | DDEC III | EUI | Turbo, no EGR | none | J1587 (flash codes map to J1587 PID/SID/FMI) [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 sec. 14.2] | truck, coach |
| 12.7 L PK, TK, MK, BK | 1998-2002 | 12.7 L | 330-500 hp (2000 MY family YDDXH12.7EGL) [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3-4]; 430 hp at 2100 rpm in M915A3 [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001] | DDEC IV | EUI | Turbo + charge air cooler, no EGR [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.1] | none | J1587 and J1939 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 sec. 6] | truck, coach, military (M915A3) |
| 12.7 L MK_E (EGR) | 2002-2003 | 12.7 L | not found | DDEC IV | EUI | VNT turbo + cooled EGR [src:ddc-6se497-section-4-basic-knowledge-2003 sec. 4.9] | none | J1587/J1939 | truck |
| 12.7 L MV_E (EGR) | 2004-2006 | 12.7 L, CR 17.25:1 | 380-445 hp at 1800 rpm [src:ddc-3sa353-series-60-truck-spec-sheet-2005 p.1] | DDEC V | EUI | VNT + cooled EGR [src:ddc-7se60-series-60-egr-technicians-guide-2004] | none | J1587/J1939, CAN2 private link on engine harness [src:ddc-series-60-ddec-v-egr-engine-harness-2005] | truck, coach |
| 14.0 L HK, HK62 | 1999-2006 | 14.0 L, 133 x 168 mm, CR 15.0 or 16.5:1 | not found | DDEC IV | EUI | Turbo, no EGR | none | J1587/J1939 | truck |
| 14.0 L HK_E / HV_E (EGR) | 2002-2003 / 2004-2006 | 14.0 L; CR 16.75:1 on the 2004-2006 DDEC V engines | 445-515 hp at 1800 rpm (DDEC V) [src:ddc-3sa353-series-60-truck-spec-sheet-2005 p.1] | DDEC IV / DDEC V | EUI; N3 injector setting procedure [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.4] | VNT + cooled EGR | none | J1587/J1939 | truck |
| 14.0 L HG_E (EPA07) | 2007-2010 | 14.0 L | not found | DDEC VI (MCM + CPC) [src:ddc-6se567-epa07-series-60-ddec-vi-troubleshooting-guide-2007] | E3 EUI [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.5] | VGT + cooled EGR | DOC + DPF [src:ddc-svc-man-0006-epa07-series-60-operators-manual-2009] | J1939 | truck |
| 14.0 L genset 6063HV35 | 2007 sheet | 14.0 L | 490 bhp standby, 424 bhp prime at 1800 r/min | DDEC V | N3 EUI | turbo, charge air cooled | none | not stated | generator set [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007] |

Rating ranges marked "not found" were searched for by model code; other CARB executive orders for those model years exist in the same CARB archive but were not opened.

Recommended simulation baseline: **12.7 L DDEC IV, non-EGR (model MK/BK, 1999-2002), for example the 430 hp at 2100 rpm rating used in the M915A3.** Every document type exists for it: the complete overhaul manual with wear limits [src:ddc-6se483-series-60-service-manual-2004], the DDEC III/IV troubleshooting guide with fault trigger conditions [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000], the DDEC IV installation manual with J1587 PID and J1939 PGN lists [src:ddc-7sa742-ddec-iv-application-installation-manual-2002], a public military TM for that exact rating [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001], and certification fuel rates at peak power and peak torque for each 2000 MY rating [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000]. The air path is a plain turbocharger with charge air cooling, with no EGR or VNT to model. The best performance and energy-balance sheet belongs to a different variant (14.0 L DDEC V genset), so it can only be used as a sibling reference.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 5/5

- What exists: the Series 60 Service Manual 6SE483, 2004 revision, covers 11.1, 12.7 and 14.0 L diesel, Series 60G and marine engines through DDEC V [src:ddc-6se483-series-60-service-manual-2004 p.i]. It includes general specifications (Table 1, p.13), a full "Table of Specifications, New Clearances, and Wear Limits" (section 1.A, p.1-696) and removal, inspection and installation procedures for block, liners, head, valve train, crankshaft, bearings, pistons, gear train, EUI/N3 injectors, fuel pump, turbochargers and Jake Brake. A July 2005 revision is on the same host.
- Camshaft timing, injector height and valve lash per model code and year, 1988-2007, are in a DDC bulletin filed with NHTSA [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.2].
- Access: unofficial mirror (generator-info.com); free.
- Missing: the EPA07 Series 60 service manual (6SE2007, cited in [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021 p.5]) was not found. The M915A3 direct/general support TM could not be opened [src:army-tm-9-2320-302-34-m915a3].

### 2. Sensors, wiring, ECU I/O (20): suggested 4/5

- Sensor list, function and Series 60 sensor locations for DDEC IV (Table 3-45, Fig. 3-66), ECM and vehicle-interface connector cavities and power requirements [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 sec. 3.14].
- Engine harness pinout for Series 60 DDEC V EGR: pins E-1 to E-68 with wire colour and function (coolant, oil, fuel, air temperature, EGR temperature, oil pressure, intake manifold, baro, EGR delta-P, TRS/SRS, turbo speed, VPOD, EGR valve, injectors) [src:ddc-series-60-ddec-v-egr-engine-harness-2005]. The same folder holds DDEC II, III/IV and IV (2003) engine and OEM harness diagrams.
- DDEC VI: Series 60 MCM 120-pin connector pinout (Tables 17-1 to 17-4) and CPC connector pins used in every SPN/FMI procedure [src:ddc-6se567-epa07-series-60-ddec-vi-troubleshooting-guide-2007 sec. 17].
- Actuator data: VPOD supply 703-1296 kPa and output checks, EGR valve actuator coil resistance against temperature (Table 9-2) [src:ddc-7se60-series-60-egr-technicians-guide-2004 sec. 5, 9].
- DDEC III/IV wiring diagram FO-1, Series 60 ECM and sensor locations and connector part numbers for the M915A3 [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001].
- Fault thresholds stand in for parts of the transfer functions: flash code 14 sets above 95 percent (normally above 4.75 V) of the 5 V supply [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000 sec. 14.1]. DDEC VI: SPN 110 FMI 3 sets when the coolant sensor voltage exceeds 2.9 V for 2 s, and SPN 108 FMI 3 when the baro sensor exceeds 4.5 V [src:ddc-6se567-epa07-series-60-ddec-vi-troubleshooting-guide-2007 sec. 18.2].
- Missing: resistance-against-temperature and voltage-against-pressure tables for the Series 60 thermistors and pressure sensors were not found in extracted text in 6SE489, 6SE497, 7SA742 or 6SE567. The DDEC IV manual shows sensor characteristics only as figures. A repair-shop article reports that DDEC III and DDEC IV use different temperature sensor calibrations, which shows the tables differ by sensor generation [src:movinout-ddec-iii-iv-temperature-sensor-mismatch-2018].

### 3. Performance and energy balance (15): suggested 3/5

- 14.0 L genset 6063HV35 (DDEC V, 1800 r/min): specific fuel consumption at 10-100 percent load (standby) and 25-110 percent (prime), heat rejection to coolant (7950 Btu/min standby), to charge air and radiated, exhaust flow and temperature, engine air flow, intake manifold pressure, compressor outlet temperature, coolant flow and oil consumption [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007]. Constant speed only; scanned sheet read via OCR.
- Truck ratings 380-515 hp (12.7 and 14.0 L, DDEC V EGR): rating list, compression ratios, dry weight and one full-load power and torque curve (graphic, 515 hp) [src:ddc-3sa353-series-60-truck-spec-sheet-2005 p.1-2]. No fuel consumption.
- 2000 MY 12.7 L: for each of about 30 ratings, fuel rate in mm3/stroke and lb/h at peak power and at peak torque. That gives two BSFC points per rating [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3-5].
- Missing: full-load BSFC, heat rejection, air flow and exhaust data against speed for truck ratings. The C&I/marine installation manual says these data are only in DDC's dealer-only PEN system [src:ddc-7sa747-series-60-50-ci-marine-application-installation-2004 p.i].

### 4. Academic models and open validation data (15): suggested 3/5

- NREL/Colorado School of Mines: heavy-duty FTP transient emissions on a 1991 Series 60 for 28 biodiesels and B20 blends, tabulated [src:nrel-sr-510-31461-biodiesel-ddc-series-60-2003 p.iv].
- NREL review: in EPA's biodiesel emissions database, 44 percent of observations are DDC engines from model years 1991-1997, mostly Series 60. It cites SwRI (1994) and SAE 961166 Series 60 transient tests [src:nrel-mp-540-40554-biodiesel-blends-vehicle-emissions-2006].
- OSTI also lists DDC/ORNL reports on a prototype common-rail Series 60 and on ceramic cam-roller followers (titles seen in the OSTI API listing only; not recorded).
- Missing: no peer-reviewed model of the Series 60 with published parameters was found. All data found are emissions measurements, not performance maps.

### 5. Datalink (10): suggested 5/5

- DDEC IV: SAE J1587 PIDs supported (Tables 6-3, 6-4) with update rates and resolutions, e.g. PID 153 crankcase pressure at 1/s and 0.0078125 kPa/bit. Also J1939 PGNs with transmission rate and scaling, e.g. PGN 65,270 boost at 2 kPa/bit every 0.5 s [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 sec. 6].
- Fault codes: flash code to J1587 PID/SID/FMI mapping and circuit checks [src:ddc-6se497-ddec-iii-iv-single-ecm-troubleshooting-guide-2000]. EGR-era failure modes and system responses (PID 102/103/106/108/110/171/351/354/404/411/412; SID 146/147 FMIs with set conditions) [src:ddc-6se497-section-4-basic-knowledge-2003 sec. 4.9]. Flash code table for DDEC IV/V owners [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006].
- DDEC VI: SPN/FMI procedures plus Engine Manufacturer Diagnostics descriptions with threshold, enabling condition, monitor frequency and duration [src:ddc-6se567-epa07-series-60-ddec-vi-troubleshooting-guide-2007 sec. 18].
- DDEC II: diagnostic code charts [src:ddc-6se489-ddec-ii-troubleshooting-guide-1988].

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 4/5

- Schedules with duty-cycle variants: EPA07 oil and filter change at 30,000 mi long haul, 20,000 mi short haul, 15,000 mi severe, and 6,000 mi or 300 h for fire and emergency vehicles. Separate crane tables and coolant intervals [src:ddc-svc-man-0006-epa07-series-60-operators-manual-2009]. Pre-2007 truck, coach and transit tables; CI-4 oil required for October 2002+ EGR engines and CH-4 or CI-4 for non-EGR [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006].
- Fluid specifications: oil category, viscosity, HT/HS, ash and TBN, drain intervals [src:ddc-7se270-lubricating-oil-fuel-filters-2007]; coolant types and SCA dosing [src:ddc-7se298-coolant-requirements-2007].
- Wear limits: full table in section 1.A. In the text, for example: discard main bearing shells above 0.1524 mm clearance (new 0.040-0.127 mm); maximum used liner ID 130.100 mm (11.1/12.7 L) and 133.100 mm (14 L); replace a valve guide above 0.152 mm stem clearance [src:ddc-6se483-series-60-service-manual-2004 sec. 1].
- B-life: not found from DDC. A secondary source says DDC set overhaul intervals of 500,000 miles, later raised to 750,000 miles [src:wikipedia-detroit-diesel-series-60].

### 7. Installed base (5): suggested 5/5

- "More than 1.2 million units sold since 1987" [src:ddc-series-60-legacy-engine-page]. Over 729,000 by about 2001 [src:ddc-7se60-series-60-egr-technicians-guide-2004 p.i]; one million by 2008 [src:wikipedia-detroit-diesel-series-60]. No split by variant was found.

### 8. Access friction (5): suggested 3/5

- Open from legitimate hosts: operator manuals on the Daimler Truck North America literature server [src:ddc-svc-man-0006-epa07-series-60-operators-manual-2009] [src:ddc-svc-man-0039-series-60-on-highway-operators-guide-2006], CARB executive orders [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000], the bulletin filed with NHTSA [src:ddc-04ts43rev4-series-60-50-camshaft-timing-specs-2021] and NREL reports.
- Service manual, troubleshooting guides, installation manuals, wiring diagrams and the genset data sheet come only from unofficial mirrors (generator-info.com, wanderlodgegurus.com, archive.org, granddiesel.ru), the military TM from a hobbyist mirror. All free; none needed registration.

## Gaps and risks

- No Series 60 sensor transfer tables (thermistor resistance against temperature, pressure sensor voltage against pressure) were found in text. They may be in the DDEC IV manual's figures; the page images need checking. Calibration also differs between DDEC III and DDEC IV sensor generations [src:movinout-ddec-iii-iv-temperature-sensor-mismatch-2018].
- No truck-rating BSFC map or energy balance against speed. DDC keeps these in PEN [src:ddc-7sa747-series-60-50-ci-marine-application-installation-2004]. The genset sheet is a constant-speed sibling.
- No OEM B10/B50 statement.
- No published engine model; validation data are emissions-only.
- Several key files are on one private mirror (generator-info.com); availability risk.
- Variant attribution: the 2004 6SE483 covers multiple generations in one book. Values must be pinned to the displacement and model year each table states.

## Searched without result

- Series 60 coolant temperature sensor resistance chart (several phrasings): no table found; general web search returned off-topic results.
- wanderlodgeownersgroup.com copy of Series 60 2007 A&I 7SA717: HTTP 403 (bot protection).
- TM 9-2320-302-34 (M915A3 DS/GS) at liberatedmanuals.com: request timed out, no text.
- "Series 60" B50/B10 life from DDC: only forum and secondary answers.
- Series 60 engine model / GT-Power / thesis: search engines returned nothing relevant; OSTI API returned emissions and DDC program reports only.
- Scribd and ManualsLib copies of 6SE483, 6SE497 and DDEC VI guides: listing pages only (login or viewer); not used.
