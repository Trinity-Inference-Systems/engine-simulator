# Open datasets for validating the diesel engine simulator

One entry per dataset: content, signals, size, engine, licence, access, how it validates the simulator, and citations. "Registry" names the registry engine id where one applies. A dataset described as "not downloaded" was catalogued from its landing page or descriptor only.

## A. Prognostics, maintenance and fault data

### A1. SCANIA Component X (2024, v3 2025)

- **Content:** real fleet data for one anonymised engine component across Scania trucks: operational readouts (6 histograms with 10-36 bins, 8 cumulative counters), repair time-to-event labels, and 8 categorical truck specifications [src:kharazian-2025-scania-component-x-paper §3].
- **Size:** training set of 1,122,452 readouts from 23,550 vehicles (107 columns), with 2,272 repairs [src:kharazian-2025-scania-component-x-paper §3.1]. Validation set 5,046 vehicles, test set 5,045, each labelled with five time-to-failure windows. 11 files, 1.54 GiB [src:scania-component-x-dataset-2024].
- **Engine:** Scania trucks; the engine type is anonymised. Registry: none can be assigned.
- **Licence / access:** CC BY 4.0, open download from the Swedish National Data Service [src:scania-component-x-dataset-2024]. Not downloaded in this pass.
- **Validation use:** gives realistic hazard and censoring structure for maintenance-window studies, and the format real OEMs log (histograms and counters rather than time series). The simulator's degradation module can generate the same histogram and counter features and be scored with the published cost matrix (unnecessary check 7-10, missed failure 200-500) [src:kharazian-2025-scania-component-x-paper §4]. Values are scaled and perturbed [src:kharazian-2025-scania-component-x-paper §2.2], so physical magnitudes cannot be compared.

### A2. APS Failure at Scania Trucks (2016)

- **Content:** truck air pressure system failures against other failures; 171 anonymised attributes including 7 histograms [src:uci-aps-failure-scania-2016].
- **Size:** 60,000 training rows (1,000 positive) and 16,000 test rows [src:uci-aps-failure-scania-2016].
- **Engine:** not engine-specific. **Licence:** GPL v3 or later. **Access:** open (UCI).
- **Validation use:** limited. It is snapshot data with no time axis and covers a non-engine system. Useful only as a cost-sensitive classification benchmark (cost 10 per false alarm, 500 per miss) for diagnostic software tested on simulator output.

### A3. LiU-ICE industrial fault diagnosis benchmark

- **Content:** test-bench data with injected faults: multiplicative sensor faults y = (1+f)x on air mass flow, intercooler pressure and intake manifold pressure, and an intake manifold leak through an orifice [src:liu-ice-diagnostic-competition-2027]. Ships with a model structure (94 equations, 14 differential constraints) whose parameters are withheld [src:jung-2024-liu-ice-benchmark §3].
- **Signals:** 8 sensors (p_ic, T_ic, p_im, W_af, throttle position, engine speed, p_amb, T_amb) and 2 actuators (requested fuel mass, wastegate), CSV at 20 Hz on WLTP and other cycles [src:liu-ice-diagnostic-competition-2027].
- **Size:** 25 datasets (2 fault-free, 23 faulty) in the 2024 release [src:jung-2024-liu-ice-benchmark §4]. The 2027 page mentions 3 nominal and 38 faulty datasets [src:liu-ice-diagnostic-competition-2027].
- **Engine:** four-cylinder turbocharged engine with throttle and stoichiometric control, i.e. spark-ignited, not diesel [src:jung-2024-liu-ice-benchmark §2]. Registry: none.
- **Licence / access:** open download; licence not stated on the pages read.
- **Validation use:** the best open measured benchmark for the sensor-fault-versus-plant-fault question. It is not a diesel, but the fault classes (gain faults on MAF and boost sensors, induction leak) and the scoring (false alarm rate, true detection rate, fault isolation accuracy) carry over directly. The simulator can inject identical faults into the diesel air path and the diagnostic software can be scored with the same metrics.

### A4. Diesel Engine Faults Features Dataset (3500-DEFault)

- **Content:** simulated features for normal operation, intake pressure reduction, per-cylinder compression ratio loss and per-cylinder fuel reduction, at severities of 1-50 % [src:pestana-2020-3500-default-dataset].
- **Signals:** maximum and mean cylinder pressure for 6 cylinders, plus 24 half-order torsional vibration harmonics (84 features) and 13 severity labels.
- **Size:** 3,500 scenarios, all at 2,500 rpm.
- **Engine:** six-cylinder diesel, model not named. Registry: none.
- **Licence / access:** open on Mendeley Data; the licence was not shown on the page read.
- **Validation use:** a cross-check of the simulator's per-cylinder fault signatures (cylinder pressure peaks, flywheel torsional orders) against an independent 0D model. It is not measured truth.

## B. Performance maps and steady-state test data

### B1. Nebraska / OECD tractor test summaries (Nebraska Tractor Test Laboratory)

- **Content:** PTO power, crankshaft speed, fuel consumption (gal/h, lb/hp·h, kg/kW·h) at rated speed, standard PTO speed, maximum power and part loads; torque rise; drawbar runs with coolant and air temperatures and barometric pressure; engine specifications (bore, stroke, displacement, compression ratio, aspiration) [src:nttl-s630-john-deere-6430-2007].
- **Example (registry `deere-4045`):** John Deere 6430, OECD test 2418 (2007). Four cylinders, 106.5 × 127.0 mm, 4,525 mL, CR 16.7, turbocharged and intercooled, rated 2,300 rpm. Maximum torque 444 Nm at 1,499 rpm in standard mode, plus a separate boosted-power PTO run [src:nttl-s630-john-deere-6430-2007]. Sibling summary for the 6330: [src:nttl-s629-john-deere-6330-2007].
- **Licence / access:** open, from the University of Nebraska-Lincoln Digital Commons.
- **Validation use:** independent, government-lab measurements on production engines. They check the simulator's full-load torque curve and part-load BSFC at PTO, after accounting for transmission losses. Limits: PTO power is not flywheel power, and the summaries do not print the engine model code (4045 is inferred from bore and stroke).

### B2. VECTO generic engine fuel maps (European Commission)

- **Content:** steady-state fuel maps (speed, torque, fuel g/h), full-load curves, and engine files for generic heavy-duty vehicles [src:vecto-source-github-mirror].
- **Example:** generic 325 kW, 12,740 cm³ engine: map points 500-1,957 rpm up to about 2,350 Nm, idle 600 rpm, inertia 5.1498 kg·m² [src:vecto-generic-325kw-12l7-engine-map].
- **Engine:** generic. No OEM engine; not tied to `scania-dc13` despite similar displacement.
- **Licence / access:** EUPL 1.2. The official repository is code.europa.eu; the copy read was a GitHub mirror.
- **Validation use:** a plausibility envelope for a 13 L class BSFC map and the motoring torque line, plus standard EU mission profiles for duty-cycle generation. Not truth for any registry engine.

### B3. EPA certification data (highway HD, nonroad CI, marine CI)

- **Content:** quarterly certification spreadsheets: heavy-duty highway gasoline and diesel engines (MY2015 to present, plus a 1982-2016 archive), HD vehicle GHG, nonroad CI (MY2011 to present, plus a 1996-2011 archive), marine CI and locomotive [src:epa-annual-certification-data].
- **Licence / access:** US government, open. Not downloaded in this pass.
- **Validation use:** certified emission test results and engine family identifiers by model year, for checking that simulated cycle-average emissions per variant fall inside certified levels. The family IDs also tie registry variants to model years. Column contents were not verified.

### B4. EPA GEM

- A free HD vehicle compliance simulator [src:epa-gem-hd-vehicle-model-page]. Whether it ships default engine fuel maps could not be verified because the user guides were unreachable.

### B5. MAN B&W CEAS engine calculations (`manbw-2stroke`)

- An online tool that computes derated capacities, available heat, and exhaust gas amounts and temperatures for any specified MCR [src:everllence-list-of-capacities-ceas].
- **Access:** free web application from the manufacturer; no output was generated in this pass.
- **Validation use:** manufacturer energy balance (cooler heat loads, exhaust flow and temperature) at any load for any two-stroke rating. This is the best open heat-balance source for the marine candidate.

### B6. Argonne Downloadable Dynamometer Database (D3)

- Chassis-dynamometer test data on production vehicles. The diesel entry opened is a 2010 VW Golf TDI BlueMotion with a 2.0 L TDI [src:anl-d3-2010-vw-golf-tdi-bluemotion], a sibling of the 1.9 TDI, not the same engine. Data files and licence were not visible on the rendered page.
- **Validation use:** vehicle-level fuel and start-stop behaviour only.

## C. Field and in-use data

### C1. EPA Manufacturer-Run In-Use Testing (HD diesel)

- PEMS in-use emission test data submitted by manufacturers under 40 CFR 86 Subpart T, redacted for CBI, published per test-order year [src:epa-mriut-hd-diesel-2013].
- **Access:** open. File list and engine families were not visible on the page read.
- **Validation use:** real-world NOx, CO2 and operating-point distributions by engine family. This is a target for the simulator's emissions trend under real duty cycles, if the files cover a registry engine (to be checked).

### C2. Colorado State University heavy-vehicle CAN data

- Raw J1939 frame logs (candump format) from trucks [src:csu-heavy-vehicle-can-data]:
  - 2014 Kenworth T270 with PACCAR PX-7 and a Cummins CM2350 ECU, 37.7 M messages over a cross-country trip.
  - 2015 Kenworth T660 with PACCAR MX-13.
  - 2011 Freightliner Cascadia with DD15, a crash test that also includes J1708 traffic.
- **Licence:** not stated. **Access:** open.
- **Validation use:** the realistic J1939 broadcast set, rates and timing for the simulator's datalink output, and real duty cycles (speed, torque, fuel rate, coolant temperature, decoded with a J1939 DBC). [INFERENCE] The PX-7 is a Cummins B6.7 derivative, so the T270 log may serve `cummins-b67` datalink validation; this is not stated in the source.

## D. Model-bundled data

- **LiU Diesel 2:** the paper reports six datasets, including 235 stationary points and 69,598 dynamic samples on the Scania 13 L, but only the parameter file is released, not the measurements [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.2] [src:liu-diesel2-software-2018]. A model output therefore stands in for the data, with the paper's error tables as acceptance bounds.

## Five most useful datasets

1. **LiU-ICE benchmark:** measured, labelled sensor and leak faults with a scoring protocol. The fault scenarios and metrics map directly onto the diesel air path [src:liu-ice-diagnostic-competition-2027].
2. **SCANIA Component X:** the only large open fleet repair dataset with time-to-event labels, CC BY 4.0. Benchmark for maintenance-window logic and for the shape of simulated usage histograms [src:scania-component-x-dataset-2024].
3. **Nebraska / OECD tractor tests:** independent measurements of torque and fuel on production engines, including `deere-4045` [src:nttl-s630-john-deere-6430-2007].
4. **CSU heavy-vehicle J1939 logs:** real broadcast traffic and duty cycles, including a Cummins-ECU medium-duty truck [src:csu-heavy-vehicle-can-data].
5. **EPA certification and in-use testing data:** certified levels per engine family and real-world PEMS data for emission-trend validation [src:epa-annual-certification-data] [src:epa-mriut-hd-diesel-2013].

## Searched without result

- NHTSA/SwRI Phase 2 engine-map spreadsheets (search listings mention Cummins 6.7 L and DD15 maps): the docket memo returned HTTP 403 and timed out. Not recorded.
- EPA GEM user guides on nepis.epa.gov: connection refused.
- NREL Fleet DNA: host did not resolve.
- Measured, openly released dynamometer data for any registry engine (Scania DC13, Cummins X15, B6.7, VW 1.9 TDI, Kubota V-series): none found. Published models give plots only.
- Kubota V2403 heat-release or test-bench datasets: none found (searched for heat release and open combustion data).
