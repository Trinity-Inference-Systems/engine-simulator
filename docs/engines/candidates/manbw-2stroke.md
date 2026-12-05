# MAN B&W (Everllence B&W) low-speed two-stroke, MC/MC-C and ME/ME-C

## Variants

| Variant | Years | Bore / cylinders | Rating range | Controller | Fuel system | Air path | Aftertreatment | Datalink | Applications | Sources |
|---|---|---|---|---|---|---|---|---|---|---|
| MC/MC-C (camshaft) | in service per the 2007 report; K98MC, K90MC, S90MC-C types named | not tabulated in opened sources | not tabulated in opened sources | none (mechanical camshaft, governor) | cam-driven fuel pumps | constant-pressure turbocharging, auxiliary blowers | none standard | none (alarm/safety systems hard-wired) | ship propulsion | [src:man-service-experience-2007-me-mc], [src:theotokatos-2017-energy-extended-mvem-7k98mc] |
| MC-S (stationary) | 2010 service letter | K98, K90, K80, K60, K50, L35 MC-S | not stated | none | cam-driven fuel pumps | turbocharged | not stated | n/a | power plants | [src:man-sl10-533-guiding-overhaul-mc-s] |
| 7K98MC (model reference) | shop trials | 98 cm, 7 cyl | see paper Table 2 | n/a | cam-driven | 3 turbochargers, 3 electric blowers | none | n/a | ship propulsion | [src:theotokatos-2017-energy-extended-mvem-7k98mc], [src:guan-theotokatos-2015-two-stroke-0d-tc-cutout] |
| ME/ME-C (electronic, first generation) | >300 on order or delivered at the 2007 report | L42ME up to K98ME/ME-C | not tabulated | Engine Control System (multiple control units, redundant) | hydraulic fuel booster with ELFI/FIVA valve | hydraulic exhaust valve (ELVA/FIVA), turbocharged | none standard | ECS internal network; alarm/safety interface by signals | ship propulsion | [src:man-me-engines-new-generation], [src:man-service-experience-2007-me-mc] |
| S65ME-C8-TII | 2010 project guide | 65 cm, 5-8 cyl | see guide ch. 1-2 | ECS | electronic fuel injection | high-efficiency or conventional TC; optional variable nozzle TC | Tier II; SCR as option | ECS / alarm system interface | ship propulsion | [src:man-s65mec8-tii-project-guide-2010] |
| 5S60ME-C8.5-TII | current project guide chapter | 60 cm, 5 cyl | NMCR per chapter | ECS | electronic | TCA66, A270-L, MET60-MA, A175-L37 options | Tier II | as above | ship propulsion | [src:man-s60mec85-list-of-capacities] |
| ME-C current (diesel, GI, LGIM, LGIP, EGR/SCR) | 2020s | 35-95 cm | 4,350-82,440 kW at L1, 56-167 rpm | ECS | electronic; dual-fuel gas/methanol/LPG versions | EGR, HPSCR/LPSCR options | per option | ECS | ship propulsion | [src:everllence-two-stroke-engines-portfolio-page], [src:everllence-sl2026-782-guiding-overhaul-intervals] |
| 4T50ME-X (research engine) | test engine | 50 cm, 4 cyl | 7080 kW at 123 rpm | ECS with variable valve timing | electronic | EGR blowers, cylinder bypass valve, auxiliary blower | EGR | n/a | MAN test bed | [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem] |

**Recommended simulation baseline: an ME-C Tier II engine with a complete project guide, e.g. S65ME-C8-TII** [src:man-s65mec8-tii-project-guide-2010], with S60ME-C8.5 capacities as a cross-check [src:man-s60mec85-list-of-capacities]. The project guide gives the SFOC curve, list of capacities, exhaust gas amount and temperature method, cooler heat dissipations, system diagrams and the full alarm/slow-down/shut-down sensor list with codes. The current service letter gives component overhaul intervals and expected service life for ME/ME-C [src:everllence-sl2026-782-guiding-overhaul-intervals]. If a peer-reviewed, shop-trial-validated thermodynamic model matters more than electronic controls, 7K98MC is the alternative [src:theotokatos-2017-energy-extended-mvem-7k98mc]. Note that each bore and mark (C8, C8.5, C9.5, C10.5) is a separate design; data must be pinned to one.

## Evidence by criterion

### 1. Service and repair documentation (20): suggested 3/5
- Complete project guide for S65ME-C8-TII, 1st edition April 2010 (mirror) [src:man-s65mec8-tii-project-guide-2010]. Current project-guide chapters are open per engine on man-es.com, e.g. [src:man-s60mec85-list-of-capacities], [src:man-pg-16-01-ecs-interface], [src:everllence-list-of-capacities-ceas].
- Service letters on overhaul intervals and expected component service life: ME/ME-C families [src:everllence-sl2026-782-guiding-overhaul-intervals]; MC-S stationary engines [src:man-sl10-533-guiding-overhaul-mc-s].
- Service-experience papers with failure modes [src:man-service-experience-2007-me-mc], [src:man-es-service-experience-dual-fuel].
- Missing: the engine instruction books (operation volume, maintenance procedures volume with clearances and wear limits) were found only as listings on Scribd, academia.edu and seatracker.org, not opened.

### 2. Sensors, wiring, ECU I/O (20): suggested 3/5
- Project guide chapter 18: CoCoS-EDS online-diagnosis sensor list (Table 18.03.01), alarm functions for UMS (Tables 18.04.02a-c), slow-down and shut-down functions (18.04.03-04), and sensor identification codes (Table 18.07.01), e.g. PT 8401 jacket cooling water inlet, TE 8106 thrust bearing segment [src:man-s65mec8-tii-project-guide-2010, ch. 18].
- ECS architecture and the split between ECS, alarm, slow-down and safety systems [src:man-pg-16-01-ecs-interface], [src:man-me-engines-new-generation].
- Field failures of ECS sensors and valves (exhaust valve and booster feedback sensors, ELFI/ELVA connectors) [src:man-service-experience-2007-me-mc].
- Missing: sensor transfer functions, ECS controller pinouts and wiring diagrams. These are yard/maker documents, not found.

### 3. Performance and energy balance (15): suggested 4/5
- SFOC curves for high-efficiency and conventional turbochargers, SFOC reference conditions and guarantee, layout and load diagrams, exhaust gas amount and temperature calculation, and cooler heat dissipations [src:man-s65mec8-tii-project-guide-2010, ch. 2 and 6].
- List of capacities at NMCR: pump capacities, heat dissipation in the scavenge air, lube oil and jacket water coolers, and scavenge air and exhaust gas amounts and temperatures, per turbocharger make [src:man-s60mec85-list-of-capacities]. Derated values come from the online CEAS tool [src:everllence-list-of-capacities-ceas].
- Shop-trial performance of 7K98MC as used for model validation [src:theotokatos-2017-energy-extended-mvem-7k98mc sec. 3].
- Missing: output from a CEAS run for the chosen variant (interactive tool, not run in this pass).

### 4. Academic models and open validation data (15): suggested 4/5
- 7K98MC zero-dimensional and mean-value models in MATLAB/Simulink, validated against shop trials, with parameter tables [src:theotokatos-2017-energy-extended-mvem-7k98mc], [src:guan-theotokatos-2015-two-stroke-0d-tc-cutout].
- 4T50ME-X EGR mean-value model with 13 states, parameterised on 30 stationary points [src:llamas-eriksson-2016-marine-two-stroke-egr-mvem].
- Missing: released measurement data. Shop-trial data appear only as tables and plots.

### 5. Datalink (10): suggested 1/5
- The ECS has its own internal network; the alarm, slow-down and safety systems interface through signals [src:man-pg-16-01-ecs-interface], [src:man-service-experience-2007-me-mc]. No standard fault-code protocol comparable to J1939 was found. The MOP alarm descriptions exist only as a Scribd listing (not opened).
- A diagnostics simulation would have to define alarm channels from the chapter-18 sensor list [src:man-s65mec8-tii-project-guide-2010, ch. 18].

### 6. Maintenance, fluids, wear limits, B-life (10): suggested 4/5
- Overhaul interval and expected service life per component and bore, by fuel sulphur class (HSFO, VLSFO, ULSFO), for ME/ME-C and dual-fuel engines [src:everllence-sl2026-782-guiding-overhaul-intervals]. For MC-S: liner service life 50,000-70,000 h and a maximum liner wear of 0.4-0.8 % of nominal diameter [src:man-sl10-533-guiding-overhaul-mc-s p.2].
- Fluids: cylinder oil BN 70 by default, BN 40-50 for long operation below 1.5 % sulphur; system oil; fuel standards [src:man-s65mec8-tii-project-guide-2010, ch. 7-9].
- Missing: a statistical B10/B50 life. The "expected service life" values are guiding figures, not distribution percentiles.

### 7. Installed base (5): suggested 1/5 (lower bound only)
- More than 300 ME engines were on order or delivered at the time of the 2007 report [src:man-service-experience-2007-me-mc]. More than 1,800 dual-fuel engines are on order or in service today [src:everllence-two-stroke-engines-portfolio-page]. No total MC + ME population was found, so the score rests only on these cited lower bounds.

### 8. Access friction (5): suggested 4/5
- Project-guide chapters, service letters and service-experience papers are open on man-es.com and everllence.com. Instruction books are only on mirrors and document-sharing sites. The full printed S65ME-C8 guide used here is a mirror copy.

## Gaps and risks
- One design per bore and mark: data must not be mixed across S65ME-C8, S60ME-C8.5, K98MC, etc.
- No standard datalink: diagnostic-software testing for this engine would need a synthetic alarm and ECS interface.
- Instruction-book maintenance data (clearances, wear limits beyond the liner) were not reached.
- Validation data are confined to shop-trial tables in papers and project-guide curves.

## Searched without result
- Full printed current project guides (e.g. S50ME-C10.7-GI, K80MC-C6 mirror): downloads failed or returned no content.
- MAN B&W instruction books for MC/ME (operation, maintenance): Scribd, academia.edu (login) and seatracker listings only.
- Theotokatos 2010 cycle mean-value paper: ResearchGate copy returned no content.
- Total MC/ME production figures: not found.
