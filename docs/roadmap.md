# Roadmap

Each milestone ends when its exit check passes. Every milestone after M0 also runs what it
built in realistic use, monitors it, and fixes what breaks before the next one starts.

| Milestone | Build | Exit check |
|---|---|---|
| M0 Foundation | Source database tool; engine selection; documentation research; charter, architecture, pitfalls, validation plan | Every fact verified against its source; every citation resolves |
| M1 Physics library | Gas properties, restrictions, control volumes, turbomachinery maps, heat transfer, friction, integrators | Verification table rows for properties, components, conservation and integrators |
| M2 Model reproduction | A published open diesel mean-value model: LiU Diesel 2, Scania 13 L [src:liu-ekberg-2018-sne-open-mvem-hd-diesel p.1] [src:liu-diesel2-software-2018] | Published steady-state points and step responses within the authors' reported error |
| M3 Engine 1 | Deere 4045HF285: plant, thermal model, friction, minimal controller, dynamometer load | Validation thresholds met; duty-cycle runs free of invariant violations |
| M4 Sensors, controller I/O, datalink | Sensor chains, controller input processing and diagnostics, datalink output, logs | Independent decoder round trip; message timing; a sample client runs against the live bus |
| M5 Faults and harness | Fault injection at every layer, scenario files, scoring harness | Isolability matrix of faults against signals; seeded bugs in sample clients are detected |
| M6 Crank-angle level | Cylinder model, crank and cam signals, per-cylinder faults | Cycle verification cases; agreement with the mean-value level |
| M7 Engines 2 and 3 | Series 60 12.7 L (wastegate turbocharger, no EGR) [src:ddc-6se483-series-60-service-manual-2004 p.1400] and DT 466 EPA04 (VGT and cooled EGR) [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.24]; aftertreatment where the engines have it | Validation thresholds met for both, on the quantities each publishes ([validation](validation.md)) |
| M8 Degradation and maintenance | Degradation states, duty-cycle abstraction, fleet Monte Carlo, policy optimizer | Multi-rate scheme matches brute force on short horizons; manufacturer interval recovered under manufacturer assumptions |
| M9 Performance | Kernel optimization | Speed targets met with every verification and validation result unchanged |
| M10 Interface | User interface for scenarios, runs, results and fault campaigns | End-to-end browser tests |

Ongoing from M3: the regression suite runs on every change; long runs are monitored for
invariant violations and drift; defects found while driving real client tools are logged and
fixed.
