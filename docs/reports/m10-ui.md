# M10: User interface

Milestone M10 of the [roadmap](../roadmap.md): a user interface for scenarios, runs, results and
fault campaigns. Exit check: end-to-end browser tests. Design brief: [user interface](../design/ui.md).
Verdict: every screen's main task is covered by a headless browser test that checks what the
screen shows against the binaries, the harness or the data files; all pass.

Start it with `uv run esim-ui` (builds the release binaries, then serves on
`http://127.0.0.1:8765`); `--store DIR` moves the runs and cached results out of
`target/esim-ui/`.

## Screens

| Screen | What it shows | Source of every number |
|---|---|---|
| Engines | the 13 engines of the registry; for the four variants with a parameter set the count per provenance class, for the five with a validation report the verdict; siblings marked as documented only | registry, parameter sets, report binaries |
| Variant | the validation rows as printed, with the documents of the published values; 341 (Deere), 301 (Series 60), 309 and 313 (DT 466) parameters, filterable by class and name | `esim-report validate`, `esim-report ratings`, `esim-dt466 validate`; `<variant>.params.toml` with the calibration overlay |
| Provenance panel | value, class, derivation or calibration text; each fact with its value in the source's unit, locator, confidence, verification and quote; each assumption with statement, value, sensitivity range and basis; citations as links | fact files, `assumptions.toml`, source records |
| Source page | record, facts quoted from the page with their quotes, the page rendered from the PDF, the extracted text with the quotes marked | `srcdb` corpus, text cache and page render |
| New run | scenario files of engine 1 or a steady point of the matrix; mean-value or crank-angle, length, seed, start, lever and dynamometer schedules, catalogued faults with magnitude, onset and end, pace (as fast as possible or real time on the live interface) | scenario files, fault catalogue |
| Run | nine channels of truth (plant at the sensor's location) against measured (controller's processed value), the per-cylinder crank segment deviations at the crank-angle level, fault bands, the event log, J1939 frames per group and the newest frames decoded; at the end the run identity | `live.jsonl` and `bus.log` while running; the Parquet logs, `bus.log` and `summary.json` after |
| Faults and campaign | the 40-fault catalogue with bases; campaigns over chosen points and faults with progress; the isolability matrix per point; any two rows compared | `esim_harness` jobs, signatures, `Matrix.isolable` and `separating` |
| Maintenance | the OEM oil interval recovered per sulfur band and fill (fit and held-out rows, deviation from printed); the fleet optimisation per duty, item and policy as an interval plot (manufacturer, optimum, plateau) and table | `esim-maint oem`, `esim-maint optimise` |

## Kernel change: the live stream

The Parquet logs can be read only when a run has ended, so live charts needed a stream:
`esim-run --live` writes `live.jsonl` while the run computes (design brief, Section 3). The logs
are byte-identical with and without it, and every streamed row equals the logged row at the same
tick (`tools/ui/tests/test_backend.py`). With the stream, `m4-roundtrip` took the same time within 1 %.

## Tests

`tools/ui/tests`, part of `uv run pytest -q` (the browser is installed once with
`uv run playwright install chromium`). Each test starts the backend on a free port with an empty
store.

| Test | Checks |
|---|---|
| `test_engines_show_the_binaries_verdicts` | the Deere verdict equals the count of held-out rows that pass in `esim-report validate`; held-out rows without a threshold are reported apart; unmodelled siblings say so |
| `test_validation_rows_are_the_binary_rows` | every DT 466 comparison row and result as `esim-dt466 validate` prints it |
| `test_parameter_traces_to_fact_quote_and_page` | search, open `conditions.p_amb_pa`, the fact `rating.test_barometer` and its quote from the fact file, follow to the source page: the fact listed, the quote marked, the page image shown |
| `test_assumed_parameter_shows_its_assumption` | an assumed parameter shows its assumption's statement from `assumptions.toml` |
| `test_run_streams_and_ends_with_the_logs` | `m4-roundtrip` from the form: running then finished; events (fault on, 110.3 and 1569.31 active); the EEC1 frame count equals the capture's; the final readouts equal the last logged values; the parameter-set hash of the logs shown |
| `test_sensor_fault_departs_from_truth` | the MAP gain fault added from the catalogue at a steady point: measured over truth equals the catalogue's gain |
| `test_crank_angle_run` | a crank-angle run shows the per-cylinder segment chart |
| `test_failed_run_names_the_problem` | a scenario the simulator rejects shows its message; an unknown run says not found |
| `test_campaign_tells_sensor_from_engine_fault` | a campaign of MAP gain and charge air leak at part load from the form: every matrix cell equals the signature the harness computes from the campaign's runs; the pair verdict and its separating signals |
| `test_maintenance_against_oem_intervals` | the OEM table equals `esim-maint oem`; the fleet optimisation runs from the button and shows both duties |
| `test_real_time_run_on_the_live_interface` (`vcan`) | a real-time run on the live interface ends with its lateness reported |
| `test_backend.py` (3) | the live stream equals the logs and changes no output; every scenario file survives the form's round trip; a running run can be followed to its end |

The suite takes about 90 s, most of it the fleet optimisation. Screenshots of every screen were
taken at 1440 px width (`ESIM_UI_SHOTS`) and reviewed; the defects they showed are below.

## Defects found and fixed

| Defect | Found by | Fix |
|---|---|---|
| The Deere verdict read "11/11 held-out pass" while `esim-report` prints 12 held-out rows: the exhaust volume flow is held out without a threshold | the verdict test | held-out rows without a threshold are counted apart ("+1 held out without threshold"), never as passes |
| No run output could be read before the run ended (Parquet) | building the run screen | `esim-run --live` |
| Frames per group counted frames while running and parameter-group records after the end (a BAM is 1 record, 3 frames) | review of a finished run | both count frames of the capture |
| The crank segment chart appeared for mean-value runs, where the segment deviations are noise | screenshot review | shown at the crank-angle level only |
| Empty values printed as the text "null" and nested lists as "[object …]" in the validation and provenance views | screenshot review | one null-safe way of adding children everywhere |
| Under the MAP gain fault the event log carried 206 `dtc_pending` events of 102.2 in 10 s and filled the event list | sensor-fault run | consecutive repeats are folded into one line with count and span (the cause is an open issue below) |
| Interval plot labels scaled with the page width | screenshot review | plot width capped; "never" optima labelled outside the axis |

## Open issues

- **Pending codes leave the event log without an event.** The fault manager emits `dtc_pending`
  when a code's condition starts and returns silently to its previous state when the condition
  drops before maturing (`crates/esim-ecu/src/diag.rs`, `step`), so a condition dithering at its
  threshold produces a stream of `dtc_pending` events with nothing between them. A reader of
  the event log cannot tell when a code stopped being pending. The interface folds the repeats;
  the event kinds are part of the [sensors design](../design/sensors-ecu-datalink.md) (Section 6.4)
  and were left unchanged here.
- **Runs exist for engine 1 only.** `esim-run` composes the Deere sensor, controller and J1939
  chain; the Series 60 (`esim-ddec-run`, J1587) and the DT 466 have no composed run yet, so the
  run and campaign screens offer engine 1 only. Their validation and parameters are shown.
- **Concurrent campaigns share the run cache.** Two campaigns started at once that need the same
  run may write it together; start overlapping campaigns one after the other.
- **A run outlives a stopped server as "failed".** The run's process belongs to the server that
  started it; after a restart an unfinished run is shown as failed.
- **Document pages need the stored file.** On a fresh clone without `sources/blobs/`, source
  pages show the record and the facts only.
