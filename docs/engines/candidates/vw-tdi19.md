# Volkswagen 1.9 TDI (1Z, AHU, ALH, AJM, ATD, BEW, BKC, BRM)

## Variants

| Variant | Model years / market | Displacement | Rating | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications | Sources |
|---|---|---|---|---|---|---|---|---|---|---|
| 1Z | 1990s (Audi/VW) | 1.9 L | 66 kW at 4000 rpm | not found | distributor pump (not stated in opened source) | turbo; EGR disabled in the cited tests | not found | not found | Audi/VW cars | [src:lebedevas-2023-wiebe-identification-1z-tdi] |
| AHU | 1997 US Golf, Jetta, Passat | 1.9 L | not found in opened pages | not found | not found | turbo | not found | OBD DTC section listed | Golf, Jetta, Passat (US) | [src:charm-vw-1997-jetta-ahu-repair-diagnosis] (table of contents only) |
| ALH | US 1999-2003 A4 platform | 1.9 L | 66 kW (90 hp) | J248, 121-pin (80-pin on earlier modules) | distributor pump with electronic start-of-injection control (N108) | turbo with boost control; EGR with vacuum solenoid N18 | oxidation catalyst not confirmed in opened pages | VAG measuring blocks, OBD-II, VAG 5-digit codes | Golf, Jetta, New Beetle | [src:rosstech-tdi-vcds-info-2013], [src:charm-vw-2002-jetta-alh-repair-diagnosis], [src:vw-alh-bew-gst-egr-solenoid-check], [src:rosstech-wiki-17656-p1248], [src:vwoa-tt-28-01-09-alh-glow-plug] |
| AJM | late 1990s, Europe | 1.9 L, bore x stroke 79.5 x 95.5 mm, CR 18:1 | 85 kW at 4000 rpm, 285 Nm at 1900 rpm | Bosch EDC 15 P | pump injectors, up to 2050 bar | turbo, EGR | oxidation catalyst, emission level D3 | self-diagnosis | European cars | [src:vw-ssp209-19tdi-pump-injection p.4-5], [src:cisek-2013-kones-vw19tdi-ajm-rme] |
| ATD | 2000s, Europe | 1896 ml, CR 19:1 | 74 kW at 4000 rpm, 240 Nm at 1900 rpm | Bosch EDC 15 P | pump injectors | turbo, EGR | two-way catalyst, EU3 | not found | European cars | [src:kotze-2010-stellenbosch-biodiesel-19tdi-bkc sec. 2.1.1] |
| BEW | US 2004-2006 | 1.9 L (1,896 cm3), bore 79.5 mm | 74 kW (100 bhp) | Bosch EDC 16 | pump injectors, main injection 1,870-1,920 bar | turbo, water-cooled EGR with position sensor G212 | oxidation catalyst, OBD II, Bin 10 | CAN drivetrain bus, 16-pin diagnostic connector, OBD PIDs | Golf, Jetta, New Beetle (US) | [src:vwoa-ssp841303-19tdi-pumpe-duse], [src:charm-vw-2004-jetta-bew-repair-diagnosis], [src:vw-alh-bew-gst-egr-solenoid-check] |
| BKC | 2004 onward, Europe | 1.9 L | not stated in opened pages | not stated | pump injectors | turbo | not stated | not stated | Golf V (Europe) | [src:kotze-2010-stellenbosch-biodiesel-19tdi-bkc] |
| BRM | US 2005-2006 | 1.9 L | not stated in opened page | J248 with T60 connector | pump injectors | not stated | not stated | OBD, Generic Scan Tool | Jetta A5 (US) | [src:lemon-vw-2006-jetta-tdi-brm-obd] |

The AJM row comes from the SSP 209 specification table [src:vw-ssp209-19tdi-pump-injection p.4]. The BEW row comes from SSP 841303 "Technical Data" and the pump-injector section [src:vwoa-ssp841303-19tdi-pumpe-duse]. VNT or wastegate hardware is not confirmed for any variant in the opened pages.

**Recommended simulation baseline: ALH (US 1999-2003).** It is the only variant with a complete factory repair-and-diagnosis manual in the opened sources: engine mechanical specifications with limits, sensor test procedures with transfer data, ECM socket numbers, wiring diagrams, DTC descriptions and maintenance intervals [src:charm-vw-2002-jetta-alh-repair-diagnosis]. Its measuring-block data are documented by the diagnostic-tool vendor [src:rosstech-tdi-vcds-info-2013]. The ECU set is small (no CAN dependency is claimed, but that claim was not confirmed in an OEM source). The cost of choosing ALH: performance curves and academic test data exist mainly for PD siblings (AJM, BKC) and for 1Z, not ALH.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 5/5
- ALH: the complete VW of America repair and diagnosis manual for the 2002 Jetta ALH is browsable without login on a third-party mirror of a commercial dealer database. Its tree lists crankshaft and connecting-rod specifications, main bearing clearance standard and limit, piston and ring clearances, cylinder bore diameter, head bolt torque and sequence, and oil pump specifications [src:charm-vw-2002-jetta-alh-repair-diagnosis]. The specification pages were listed, not opened. Copies of single factory pages (ebahn printouts) are on TDIClub, for example cylinder head torques and a 0.1 mm head distortion limit [src:vw-alh-repair-manual-cylinder-head-extract p.2-5].
- Siblings: the same mirror has trees for BEW 2004 [src:charm-vw-2004-jetta-bew-repair-diagnosis], BRM 2006 [src:lemon-vw-2006-jetta-tdi-brm-obd] and AHU/1Z 1997 [src:charm-vw-1997-jetta-ahu-repair-diagnosis] (table of contents only).
- Missing: an official free host. The ALH manual is on an unofficial mirror. Score 5 assumes the parent accepts mirrors under criterion 1 and access friction is scored under criterion 8. If not, score 4.

### 2. Sensors, wiring, ECU I/O (20): suggested 4/5
- ALH coolant temperature sensor G62: resistance chart 0-100 degC with check points (30 degC 1500-2000 ohm, 80 degC 275-375 ohm), measured-value block 7, J248 test-box sockets 104 and 112 [src:charm-vw-2002-jetta-alh-repair-diagnosis, Coolant Temperature Sensor > Testing and Inspection]. The same tree lists tests for the air flow meter, manifold pressure, fuel temperature, engine speed and throttle/accelerator position sensors, plus wiring diagrams and connector views (listed, not opened).
- Actuator data for ALH and BEW: N18 EGR solenoid 14-20 ohm, J248 socket numbers for 80-pin and 121-pin modules, wire-resistance limits [src:vw-alh-bew-gst-egr-solenoid-check p.3-4].
- BEW: the same G62 chart plus socket numbers for 80-, 121- and 154-pin J248 [src:charm-vw-2004-jetta-bew-repair-diagnosis]. BRM: G62 pin 1 to T60/52 and pin 2 to T60/53 [src:lemon-vw-2006-jetta-tdi-brm-obd].
- PD sensor set and signal patterns: G28 is inductive on a 60-2-2 wheel, G40 is a Hall sender, G81 is an NTC, failure substitutes, EDC 16 functional diagram [src:vwoa-ssp841303-19tdi-pumpe-duse, Engine Management]; EDC 15 P equivalent for AJM [src:vw-ssp209-19tdi-pump-injection, Engine management].
- Missing: MAF and MAP transfer curves were not opened. No complete J248 pin list was opened.

### 3. Performance and energy balance (15): suggested 2/5
- AJM full-load power and torque curve, 85 kW at 4000 rpm, 285 Nm at 1900 rpm [src:vw-ssp209-19tdi-pump-injection p.5]. BEW torque and output curve [src:vwoa-ssp841303-19tdi-pumpe-duse, Technical Data].
- BKC measured full-load power and torque on ULSD and biodiesel (max 78.75 kW at 3250 rpm, 253.8 Nm at 2000 rpm) with fuel consumption [src:kotze-2010-stellenbosch-biodiesel-19tdi-bkc].
- AJM fuel consumption and overall efficiency against load at 2000 rpm [src:cisek-2013-kones-vw19tdi-ajm-rme Fig. 2-3].
- ALH: expected MAF (at least 850-900 at 3000 rpm in measuring block 003) and boost behaviour, from the tool vendor [src:rosstech-tdi-vcds-info-2013]. The page prints the MAF unit as "mg/h"; the unit is unverified.
- Missing: BSFC map, heat rejection, exhaust flow and temperature for any variant. The VW industrial-engine brochure, which may have them, is a scan without a text layer [src:vw-19tdi-industrial-engine-brochure-1999].

### 4. Academic models and open validation data (15): suggested 3/5
- 1Z: single-zone model with Wiebe parameters identified from exhaust temperature and validated against indicator diagrams [src:lebedevas-2023-wiebe-identification-1z-tdi].
- AJM: cylinder pressure, heat release and combustion temperature at 2000 rpm, diesel and RME [src:cisek-2013-kones-vw19tdi-ajm-rme].
- BKC: test-cell thesis with heat-release analysis [src:kotze-2010-stellenbosch-biodiesel-19tdi-bkc].
- VW's own 1997 SAE paper on the US TDI was found only as a scan [src:vw-sae972686-future-trends-diesel].
- Missing: no open measured dataset, and no published air-path (EGR/VGT) model for ALH.

### 5. Datalink (10): suggested 4/5
- ALH DTC descriptions P0010-P1866 with VAG 5-digit equivalents, plus per-code P-code charts [src:charm-vw-2002-jetta-alh-repair-diagnosis, A L L Diagnostic Trouble Codes].
- Per-code causes and fixes, for example 17656/P1248 start-of-injection control deviation on ALH [src:rosstech-wiki-17656-p1248]. P0380 from mixed glow-plug suppliers [src:vwoa-tt-28-01-09-alh-glow-plug].
- Measuring-block groups (000 timing, 003 MAF, 007 temperatures, 011 boost) [src:rosstech-tdi-vcds-info-2013], [src:charm-vw-2002-jetta-alh-repair-diagnosis]. BEW OBD PID 05 test [src:charm-vw-2004-jetta-bew-repair-diagnosis]. PD engines use a CAN drivetrain bus [src:vwoa-ssp841303-19tdi-pumpe-duse, EDC 16 System Overview].
- Missing: setting thresholds and debounce for each DTC were not opened. The KW1281/KWP2000 protocol was not documented in an opened source.

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 4/5
- Maintenance interval tables (5,000 to 150,000 mi for AHU) and fluids sections [src:charm-vw-1997-jetta-ahu-repair-diagnosis] (table of contents only); ALH maintenance, timing belt, fuel filter and valve clearance sections, plus engine mechanical limits [src:charm-vw-2002-jetta-alh-repair-diagnosis].
- Head distortion limit 0.1 mm [src:vw-alh-repair-manual-cylinder-head-extract p.5].
- Missing: no B10/B50 life statement. The oil specification (VW 505.00 family) was not opened in an OEM source.

### 7. Installed base (5): suggested 0/5 (unknown)
- Not found. Searched for VW production totals for the 1.9 TDI, EA180/EA188 engine families and Salzgitter plant milestones. The Salzgitter fact sheet did not render. Fleet size is clearly large, but no production figure was found to cite.

### 8. Access friction (5): suggested 3/5
- SSPs, repair manuals and wiring data are only on unofficial mirrors: vag-technique.fr, TDIClub and lemon-manuals.la. NHTSA tech tips, Ross-Tech pages and the papers are open. Official VW erWin access is a paid subscription (not opened).

## Gaps and risks
- Exact-variant performance data are missing for ALH. The curves are for AJM, BEW and BKC, so ALH curves would have to be measured or taken from a sibling and labelled confidence C.
- The manual mirror is third-party, and its continued availability is a risk. Fact quotes need the pages stored locally.
- No open measurement dataset. Engine model validation would depend on plots in papers.
- The ALH turbocharger type (VNT vs wastegate) and catalyst fitment are not confirmed in the opened OEM pages.

## Searched without result
- VW erWin / Bentley ALH manual: paywalled, not opened.
- Industrial 1.9 TDI brochure and SAE 972686: scans without text layers.
- Golf 5 service-manual archive on archive.org: the engine manuals are for petrol engines, with no BKC/BXE content found.
- VW 1.9 TDI production totals: no source found.
- rwcmotorsport.com ALH spec pages were opened but not used: they state the ALH has indirect (swirl-chamber) injection, which contradicts the TDI design.
