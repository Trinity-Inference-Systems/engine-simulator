# User interface

Design brief of the browser interface of milestone M10 ([roadmap](../roadmap.md)): scenarios,
runs, results and fault campaigns. Exit check: end-to-end browser tests. Report:
[M10](../reports/m10-ui.md).

## 1. Users and their tasks

Two audiences use the same screens.

- **An engineer evaluating the simulator.** Wants to judge, in minutes, whether the numbers can
  be trusted: what is modelled, what was validated against what, and where any number comes
  from. Success: from any screen, two clicks reach the page of the document behind a value.
- **Users of the three uses of the [charter](../charter.md).**
  1. *Maintenance intervals:* compare the simulated intervals with the manufacturer's, per item
     and policy, with the assumptions the cost model rests on.
  2. *Fault discrimination:* inject engine and sensor faults, see each one's signature against a
     fault-free twin, and ask whether two faults can be told apart, at which operating point and
     by which signals.
  3. *Software testing:* run a scenario, watch the truth, the controller's measured values and
     the J1939 traffic while it computes, and put the traffic on a live interface for client
     software.

The use scene is a desk under office light, often for long sessions next to a document viewer.
The interface is a light, dense working tool, not a dashboard.

## 2. Screens

| Screen | Route | Main task |
|---|---|---|
| Engines | `#/` | Every engine and variant of the registry with its parameter set (count per provenance class) and validation verdict |
| Variant | `#/variant/<id>` | The validation rows as the report binary prints them, with the documents the published values come from; the parameter browser, filtered by class and name |
| Provenance | `#/variant/<id>/param/<group>/<name>` | One parameter: value, class, derivation or calibration, each cited fact with its quote, locator and verification, each labelled assumption with its statement, range and basis |
| Source page | `#/source/<record>/<page>` | The record, the facts quoted from that page, the page as printed (PDF render) and its extracted text with the quoted passages marked |
| New run | `#/run` | A scenario file or a steady operating point of the matrix as the start; level (mean-value or crank-angle), length, seed, start state, schedule, faults from the catalogue, pace (as fast as possible, or real time on the live interface) |
| Run | `#/runs/<id>` | Live charts of truth against measured per channel with fault intervals, the event log (faults, codes, lamps, derates, requests), J1939 frames per group and the newest frames decoded; once finished, the run identity (scenario hash, parameter-set hash, build, ticks) |
| Runs | `#/runs` | Runs started from the interface |
| Faults | `#/faults` | The fault catalogue with the basis of each fault; a campaign over chosen points and faults |
| Campaign | `#/campaign/<id>` | Progress, then the isolability matrix per point; pick two rows to see whether and where they are isolable and by which signals |
| Maintenance | `#/maintenance` | The manufacturer's oil interval recovered under its assumptions; the fleet optimisation per duty, item and policy against the manufacturer's schedule |

Information architecture: a left rail with the five sections (Engines, New run, Runs, Faults,
Maintenance); the provenance panel opens beside the variant page without leaving it, and every
source citation anywhere (fault bases, assumptions, derivations, validation sources) is a link to
the source page.

## 3. How the interface talks to the kernel

A local Python backend, `tools/ui` (`uv run esim-ui`), serves the static front end and a JSON API
under `/api/`. It calls the existing release binaries and libraries and reads their outputs; it
adds no model code.

| Need | Backend source |
|---|---|
| Engines, variants | `data/engines/registry.toml` |
| Parameters and provenance | `<variant>.params.toml` with the `<variant>.calibration.toml` overlay; facts, records and page text through `srcdb` (`corpus.load`, `extract.load_pages`, `render_page`); `model/assumptions.toml` |
| Validation | `esim-report validate`, `esim-report ratings ddc-s60-12.7-ddec4`, `esim-dt466 validate`: their Markdown tables, parsed, cached until the binary or the engine data changes |
| Runs | `esim-run --scenario … --out … --live` in the background (`--iface … --realtime` for the live bus); `live.jsonl` and `bus.log` tailed while it runs; the Parquet logs read when it ends |
| Campaigns | `esim_harness`: `matrix.jobs` over a subset of the catalogue, `runs.run_one` per job (outputs reused when scenario, binary and data are unchanged), `matrix.compute`, `Matrix.isolable` and `separating` |
| Maintenance | `esim-maint oem`; `esim-maint optimise` in the background, cached under a key of the binary and the wear data |

Why a backend calling the binaries rather than bindings or a server inside the kernel: the
binaries and the harness are the project's verified interfaces, and their printed tables are the
numbers the reports quote, so the interface shows exactly those numbers; a run started from the
interface is the same command a user types, reproducible from its scenario file. Nothing in the
kernel depends on the interface.

One kernel change was needed: a run's logs are written as Parquet, readable only once the file
is closed. `esim-run --live` also writes `live.jsonl` while the run computes: a header with the
truth and measured column names and units, one truth and one measured row every 100 ms of
simulated time, and every event, flushed at each sampled tick (with the bus capture). It is a
decimated copy of the logs; the logs and their hashes are identical with and without it (test
`tools/ui/tests/test_backend.py`).

The front end is plain HTML, CSS and JavaScript modules served as files, without a build step or
Node packages; charts are drawn on canvas. The store of runs, campaigns and cached results is
`target/esim-ui/` (ignored), or `--store DIR`.

## 4. Rules: what the interface never does

- **No number without provenance or status.** Every model number carries its class mark: fact
  (filled square), derived (triangle), calibrated (diamond), literature (half-filled square),
  estimated (outlined square), assumed (ring), setting (hexagon); every simulated
  number carries the simulated mark and the variant's validation verdict or its run identity.
  Published numbers in validation tables name their documents.
- **No verdict of its own.** Pass, fail and "no threshold" are the binary's; held-out rows
  without a threshold are counted apart from the checks, never as passes. A variant without a
  parameter set says so instead of borrowing another's verdict.
- **No hidden unit conversion.** Parameters are shown in SI as the kernel loads them, facts in
  the source's units as the fact file records them; chart channels name their display unit.
- **No invented data.** Empty states say what is missing and how to get it (no runs yet, no
  stored document, no current optimisation result); a failed run shows the simulator's message.
- **No claim beyond the evidence.** Costs are labelled as assumptions; documents that are not
  stored locally show their record only.
- **No access beyond the machine.** The backend listens on `127.0.0.1` by default and opens only
  an existing CAN interface; it never creates one.

## 5. Visual language

A light vellum ground, a navy rail, and one signature: the provenance mark on every model
number, which opens the trail to the source page. Truth is drawn as a dark solid line, measured
values as an orange stepped line, injected faults as a pale red band. Headings use a narrow
grotesque in the manner of engine data sheets; tables use tabular figures; monospace only for
frames, hashes and quotes. Colour carries meaning only: provenance classes, verdicts (green
pass, red fail, amber reported or running), series.

## 6. Tests

`tools/ui/tests` (pytest, Playwright, headless Chromium; `uv run playwright install chromium`
once): each screen's main task, checked against what the binaries, the harness and the data files
say independently of the interface. `ESIM_UI_SHOTS=<dir>` keeps a full-page screenshot of every
screen for visual review.
