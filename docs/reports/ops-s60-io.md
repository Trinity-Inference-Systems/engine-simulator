# Operations: engine 2 I/O through `esim-run`, its faults in the harness and the UI

Engine 2, the Series 60 12.7 L DDEC IV (`ddc-s60-12.7-ddec4`), had its controller, J1587
node and composed runs in a separate runner (`esim-ddec-run`) with its own scenario format
and text logs, outside the fault harness and the interface ([M7 report](m7-ddc-s60.md), open
issue "fault scenarios not in the isolability matrix"). This report moves those runs into
`esim-run`, adds engine 2's fault catalogue and isolability matrix, and runs it from the UI.
The design is in [DDEC IV design](../design/ddec-iv-eui-j1587.md), Sections 5a and 7.

## What changed

- `esim-run` runs engine 2 (module `s60`, chosen by the variant): engine 1's scenario format
  and logs (`truth`, `measured`, `events`, `datalink_pg`, `datalink_spn` Parquet, `bus.log`,
  `rx.log`, `live.jsonl`, `summary.json`) plus `j1708.log`; `--iface` puts its J1939 node on a
  live bus, `--j1708-pty` its J1708 link on a pseudo-terminal. New scenario fields:
  `[schedule] diag_request`, `[[j1587_input]]`. New fault hooks: layer `injector`
  (`response_factor`, ramps), layer `ecu` targets `p<PID>.<FMI>` / `s<SID>.<FMI>` (`force`).
  Engine 1's plant, sensor and J1939 hooks apply unchanged; the charge air leak edge is added
  as for engine 1 (`ddc-s60-12.7-ddec4.fault-edges.toml`, a closed edge: the sound engine is
  unchanged).
- The composed loop's fault, bus-capture and log code is shared by both engines
  (`run::PlantHooks`, `apply_plant_faults`, `J1939Capture`, `Outputs` writers); engine 1's
  path is refactored onto it with the same outputs (its tests and the conformance suite
  pass). `esim-ddec-run` and `esim_ddec::run` are removed; their tests moved to
  `crates/esim-run/tests/s60.rs`. The three `data/scenarios/ddc-s60/` files are converted.
- Harness: catalogues per engine (`catalogue.CATALOGUES`; `esim-harness matrix --variant
  ddc-s60-12.7-ddec4`), a matrix profile per engine (measured signals, residual channels,
  published SPNs), engine 2's catalogue `ddc-s60-12.7-ddec4.faults.toml` (4 points, 24
  faults over plant, unit injector, sensor, controller and J1939 layers, 1 combination; each
  with its basis). The run cache key covers every engine's data.
- UI: every engine's scenario files are listed; a run's charts follow its engine (engine 2:
  speed, torque, boost, air, coolant and oil temperature, oil pressure, fuel, derate); DDEC IV
  code and lamp events are rendered.

## Numbers

Isolability matrix of engine 2 (seed 21, onset 5 s, window 45–65 s): 104 runs of 65 s, about
2 min wall time with 16 parallel runs. Every single fault is detected at some point; no run
stopped. Not isolable at any point: turbine against compressor efficiency (both lower boost
and air temperature only), and boost-sensor gain against boost-sensor series resistance (both
read low). Corrected after the assumption audit ([report](audit-ddc-s60.md), Section 8): with
the maker's turbocharger map every pair is isolable; at 1200 rpm full load the turbine fault
also moves the intake temperature, and at low idle, where the boost now sits below the
barometer, the boost-sensor gain fault sets PID 102 FMI 4. The detection times below are those
of the first version. Earliest detection after onset: sensor, injector and code faults 0.00–0.06 s, air
path 0.00–0.10 s, oil viscosity 1.9 s, stuck thermostat 5.6–5.8 s, coolant pump 11.8 s,
stuck oil-temperature sensor 38.7 s. Thermistor high codes stay silent at idle, as DQ6
enables them only with the other temperature above 60 °C.

## Defects fixed

- The limiting-speed governor had no idle governor: with the pedal released and no load the
  engine stalled (600 to 0 rpm in about 20 s), and two idle matrix runs ended in a
  non-finite compressor state. DDEC IV runs "between idle speed and rated speed" on the LSG
  and on the idle governor at idle
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.479]
  [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.241]; the fuel is now the
  larger of the throttle's and an all-speed governor's at low idle. Loaded and rated
  operation is unchanged (the idle governor's fuel is zero there); the M7 ratings do not use
  this controller.
- Per-tick allocation in engine 2's loop (code-table copies, received-message removal, a
  string per J1708 line) is gone; a test counts none over 10^4 ticks.
- A protection shutdown kept the last governor limit; it now reports `Zero`.
- Harness: truth residuals assumed equal truth and measured rates; codes other than `SPN.FMI`
  broke the sort; a negative boost reading was compared with the bus's clamped zero.

## What remains

- No J1587 fault hooks (only J1939's); the client and method campaigns score J1939 DM1 and
  stay engine 1's.
- The UI shows J1939 traffic only; `j1708.log` is in the run directory.
- The 24 faults' S60-specific magnitudes rest on engine 1's assumptions F2, F5–F7 where no
  Series 60 figure exists.
