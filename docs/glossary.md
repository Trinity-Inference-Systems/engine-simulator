# Glossary

| Term | Meaning |
|---|---|
| ADC | Analog-to-digital converter in the controller's input circuit |
| AFR, λ | Air-fuel ratio; λ is the ratio to stoichiometric |
| ATDC, BTDC | After, before top dead centre, in crank-angle degrees |
| B10, B50 | Operating life by which 10 %, 50 % of a population has failed or needs overhaul |
| BAM | Broadcast announce message: the J1939 transport protocol for multi-frame broadcasts |
| BMEP, FMEP, IMEP, PMEP | Brake, friction, indicated and pumping mean effective pressure: work per cycle divided by displacement |
| BSFC | Brake specific fuel consumption, fuel mass per unit of brake work |
| CAC | Charge air cooler (aftercooler, intercooler) between compressor and intake manifold |
| CAN | Controller area network, the physical bus under J1939 and OBD-II on ISO 15765 |
| CARB executive order | California Air Resources Board certification of an engine family; older orders list fuel rates per rating |
| Canonical fact | The one fact marked `canonical` among facts that share engine, variant, key and condition but differ in value |
| DDEC | Detroit Diesel Electronic Control, the Series 60 controller generations (DDEC IV on the selected variant [src:ddc-6se483-series-60-service-manual-2004 p.29]) |
| DM1, DM2 | J1939 diagnostic messages listing active and previously active faults |
| DOC, DPF, SCR | Diesel oxidation catalyst, diesel particulate filter, selective catalytic reduction |
| DTC | Diagnostic trouble code |
| EBP, MAP, MAT | Exhaust back pressure, intake manifold absolute (in Navistar use: boost) pressure, manifold air temperature |
| ECM, ECU | Engine control module, engine control unit |
| EGR | Exhaust gas recirculation |
| Energy ledger | Integrated heat flows crossing from the air path to the thermal network, so that the transfer conserves energy to rounding |
| EUI, HEUI | Electronic unit injector; hydraulically actuated electronic unit injector |
| FMI | J1939 failure mode identifier, paired with an SPN in a fault code |
| G2 | Navistar generation 2 electro-hydraulic injection: oil-actuated intensifier injectors driven by an injector drive module [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.13] |
| Gauge, absolute pressure | Pressure relative to ambient, or to vacuum; every pressure fact records which in `pressure_ref` |
| HPCR | High-pressure common rail |
| ICP, IPR | Injection control pressure (oil pressure actuating G2 injectors); the regulator valve that sets it [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.31] |
| IDM | Injector drive module of the DT 466, a separate controller on a private CAN link [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.15] |
| J1587, J1708 | SAE application protocol and serial physical layer used before and alongside J1939 |
| J1939 | SAE protocol family for heavy-duty vehicle networks on CAN |
| MID, PID, SID | J1587 message, parameter and subsystem identifiers |
| MVEM | Mean-value engine model: cycle-averaged dynamics without crank-angle resolution |
| OBD-II | On-board diagnostics standard for light-duty vehicles |
| PGN | J1939 parameter group number, identifying a message |
| Sibling variant | A configuration sharing a model name with a selected variant but differing in rating, year, controller or air path; its facts are recorded under its own id |
| SPN | J1939 suspect parameter number, identifying a signal |
| Truth log | The simulator's record of the actual physical state, as opposed to what sensors report |
| VE | Volumetric efficiency |
| VGT | Variable geometry turbocharger |
| Wiebe function | Empirical S-curve for the cumulative fraction of fuel burned against crank angle |
