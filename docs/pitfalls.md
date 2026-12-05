# Pitfalls

Each entry: what goes wrong, what it costs, and the guard.

## Data and provenance

| Pitfall | Consequence | Guard |
|---|---|---|
| Mixing variants: one model name spans displacements, model years, ratings, controller generations and air-path layouts | An engine that never existed; validation against data from another configuration | Every fact pinned to one registry variant; sibling data recorded under the sibling |
| Gauge against absolute pressure; °F against °C; temperature against temperature difference; lb against lbf; hp against PS against kW; US against imperial gallons | Errors of 1 bar, of tens of kelvin, of 1.4 % in power | Source units kept in facts, `pressure_ref` mandatory, conversion only in tested code |
| OCR digit errors in scanned manuals (8/3, 1/7, 0/6, lost decimal points) | Wrong dimensions or limits that look plausible | Scanned pages verified against the rendered image; canonical geometry from two independent sources |
| Gross against net power, and differing test standards and ambient corrections | Few-percent torque and fuel-consumption offsets | Test standard and conditions recorded in `condition` |
| Advertised curves carry production tolerance | Over-tight calibration to a nominal curve | Tolerance recorded where published; validation thresholds account for it |
| Invented citations or values from research tooling | Fabricated parameters with real-looking provenance | Records need evidence from the opened document; facts need a quote verified on the page |

Examples found while extracting the engine facts:

| Pitfall | Example | Guard applied |
|---|---|---|
| Variant conflict inside one manufacturer's manuals | DT 466 base rating 210 bhp at 2600 rpm in the engine description tables [src:navistar-eges-265-2-dt466-dt570-ht570-service-manual p.13] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.13], at 2300 rpm for every rating in Appendix A, which also checks full load at 2300 rpm [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.601]; the CARB orders list power only | Both recorded; Appendix A canonical; the registry description names both speeds |
| Manufacturer misprints | DT 466 12NPR prints 1466 psi beside 17 MPa where other ratings print 2466 psi [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.610]; Deere rod bearing limit 0.152 mm printed "(0.0600 in.)" [src:deere-ctm104-base-engine-2014 p.551]; Series 60 fuel pressure "577 (75)" in Table 11-2 against 517 kPa in Table 2-2 [src:ddc-6se483-series-60-service-manual-2004 p.1681] [src:ddc-6se483-series-60-service-manual-2004 p.870]; M915A3 manuals print 1400 and 1,450 lb-ft for the same rating [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.32] [src:army-tm-9-2320-302-34-m915a3 p.40] | Value kept as printed with a note; the consistent value canonical, chosen by an independent source such as the CARB summary [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3] |
| Pressure reference not printed | Deere intake manifold pressure 135.8 kPa [src:deere-4045hf285-performance-curve-86kw-2006 p.2]; Series 60 genset 62 in. Hg [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.2]; DT 466 Appendix A boost and back pressure [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.602] | Gauge inferred from independent evidence and stated in the note: a gauge-measured boost band [src:deere-ctm104-base-engine-2014 p.616], plausibility of boost for the power, sensor tables reading 0 kPa at key-on engine-off [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.510] |
| Units printed in forms the unit check does not recognise | "kPa (in. Hg)" [src:ddc-6se483-series-60-service-manual-2004 p.1681], "Btu/min" and "r/min" [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.2], "250K baud" [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.69]; CARB summary torque with no unit printed [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3]. `srcdb verify` warns on correct facts, and a real unit slip hides among the warnings | Every unit warning reviewed against the page; an unprinted unit stated as assumed in the note |
| Unusable text layers | Series 60 genset sheet in a scanned font, quotes transcribed from the page image [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.1]; CARB fuel rate "259,1" in the text layer, 259.1 on the page [src:carb-eo-a-290-82-ddc-series-60-12-7l-2000 p.3]; a freezing point that lost its minus sign [src:ddc-7se298-coolant-requirements-2007 p.13]; a degree sign extracted as a control character [src:army-tm-9-2320-302-20-m915a3-unit-maintenance-2001 p.649] | `verification = "visual"` and review of the rendered page; rows that cannot be read safely are omitted |
| Manufacturer datalink tables that contradict themselves | DDEC IV prints PGN "57,008" beside 0x00DF00 (57088) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.600], swaps decimal and hex PGNs of two exhaust port temperatures [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.580] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.582], and gives PID 110 a 0–300 °F range that a 1-byte, 1 °F/bit PID cannot carry [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.541] | Facts keep both printed forms; numbers recomputed from the PDU fields and the byte layout; errors listed in [datalink](references/datalink.md) |
| Same quantity name, different definition | "Friction power" at 2200 rpm is 22 kW on the 4045HF285 sheet [src:deere-4045hf285-performance-curve-86kw-2006 p.2] and 13 kW on the 4045TF285 sheet for the same base engine [src:deere-4045tf285-performance-curve-2016 p.3]; neither defines it, and the difference matches a fan. The Series 60 genset sheet leaves it blank [src:ddc-6063hv35-series-60-14l-genset-performance-data-2007 p.3] | Definition stated as an assumption, the other value held out ([thermal and friction design](design/thermal-and-friction.md)) |
| Borrowing sibling data | The Interim Tier 4 4045 manual prints thermistor tables [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1981] [src:deere-ctm114619-4045-it4-below-130kw-2015 p.1982]; the Tier 3 Level 16 manual prints none [src:deere-ctm502-level16-hpcr-2015 p.162]. The 14.0 L DDEC V genset energy balance sits next to the 12.7 L DDEC IV truck engine | IT4 tables recorded under the IT4 variant only; any use for the Tier 3 engine is an `assumed` parameter with a sensitivity study; sibling values never validation targets |

## Physics

| Pitfall | Consequence | Guard |
|---|---|---|
| Unpublished parameters: compressor and turbine maps, valve lift, port flow, injection rate shape, controller calibration | Arbitrary choices hidden inside a "validated" model | Provenance class `assumed` or `calibrated`, never presented as measured; sensitivity study for each |
| Compensating errors: volumetric efficiency too high and indicated efficiency too low still match torque | Correct torque with wrong airflow, boost and exhaust temperature, so fault signatures are wrong | Validation on torque, fuel consumption, airflow, boost, exhaust temperature and heat rejection at the same points |
| Turbocharger maps extrapolated below the lowest measured speed line, at idle and light load | Unphysical efficiency and flow where engines spend much of their time | Physically based extrapolation; extrapolation flagged in the truth log |
| Wall heat-transfer correlations need engine-specific constants | Exhaust temperature and heat rejection off by tens of percent | Constants calibrated against heat rejection and exhaust temperature data |
| Constant gas properties | Temperature errors that grow with load and EGR rate | Temperature- and composition-dependent properties, verified against a reference library |
| Friction and oil viscosity tied to temperature | Warm-up and cold-start behaviour wrong | Viscosity-corrected friction driven by the thermal model |
| Zero-dimensional emission models | Absolute NOx and soot unreliable | Emissions outputs labelled trend-level and not used for acceptance |

## Numerics

| Pitfall | Consequence | Guard |
|---|---|---|
| Orifice flow has an infinite derivative at zero pressure difference | Chattering, tiny steps, solver failure near equilibrium | Laminar regularization below a threshold, tested for continuity of flow and derivative |
| Small volumes make the air path stiff | Explicit integrators need impractical steps or go unstable | Implicit integration or quasi-steady treatment, chosen by convergence study |
| Flow reversal (EGR backflow, compressor surge) | Wrong upstream properties, energy imbalance | Upstream state switches with flow direction; reversal tests |
| Discontinuities: actuator saturation, fuel cut, valve events | Integrator error spikes | Macro steps aligned with controller ticks; discontinuities at step boundaries |
| Algebraic loops between controller and plant | Iteration or ordering-dependent results | One-tick controller delay, as in real controllers |
| Nondeterministic floating point: parallel reduction order, fused multiply-add, fast-math | Runs that differ between machines and thread counts | Fixed-order reductions, no fast-math, build identifier recorded with each run |

## Sensors and controller

| Pitfall | Consequence | Guard |
|---|---|---|
| Default-value substitution: a failed sensor's value is replaced by a constant, which may be broadcast | The failure is invisible on the bus except through fault codes | Modelled from documentation; harness scenarios test that clients notice |
| Fault masking by closed loops: a biased airflow sensor moves the EGR valve until the measured value matches the target | The fault shows up in other signals, not the faulty one | Controller in the loop for every fault scenario |
| Fault code maturation, healing and enable conditions | Codes set instantly or under conditions where a real controller stays silent | Documented thresholds, times and enable conditions |
| Sensor location | A sensor compared with the wrong plant state | Mounting location recorded; the plant exposes local states |
| Sensor response times | Transient signatures too sharp | Documented or cited time constants |
| J1939 encodings: not-available and error values, scaling and offset, signedness, byte order, transport protocol for multi-frame messages, stopped messages | Client software reports wrong or stale values without error | Datalink conformance tests and protocol-level fault injection |

## Degradation and maintenance

| Pitfall | Consequence | Guard |
|---|---|---|
| Wear rates are semi-empirical, uncertain and duty-dependent | False precision in predicted intervals | Rate parameters as distributions; results as distributions and sensitivities |
| Averaging stress over duty cycles misses nonlinear interactions such as soot loading against regeneration events | Biased degradation | Multi-rate scheme verified against brute force on short accelerated horizons |
| "Optimal" depends on downtime, labour, parts and failure consequences | An answer to a question nobody asked | Explicit cost model as input; policy sensitivity reported |
| Manufacturer intervals include margins for fleet variability | Simulated optimum read as universally valid | Assumptions and duty cycle stated with every result |

## Simulator software

| Pitfall | Consequence | Guard |
|---|---|---|
| Verifying the datalink with the encoder's own code | Shared bugs pass every test | Independent decoder for verification |
| Silent failures inside the simulator: non-finite values, clamps that hide errors | Plausible output from a broken run | Invariant monitors stop the run and report the state |
| Separate clocks for plant, controller and bus | Timestamp drift between logs | One simulation clock; pacing only at I/O |
| Timing-dependent client bugs appear only in real time | Bugs missed in fast runs | Real-time mode with results identical to fast mode |
