# Engine simulator

A deterministic 0D diesel engine, sensor, ECU, and vehicle-bus simulator (`J1939`, `J1587/J1708`,
`OBD-II`) written in Rust (`unsafe_code = "forbid"`) with Python tooling and a local web
workbench. It is built for testing diagnostic software and fault-isolation code against real
protocol framing using public OEM manuals, performance curves, and EPA/CARB filings only.

![Engine simulator workbench](docs/assets/ui-overview.png)

## 3-command demo

Build the runner, execute a 120 s Deere 4045 scenario with an open coolant-temperature sensor fault
at `t = 40 s`, and inspect the emitted J1939 DM1 fault frames:

```bash
cargo build --release -p esim-run --bin esim-run
./target/release/esim-run --scenario data/scenarios/deere-4045/m4-roundtrip.toml --out /tmp/esim-demo
grep -m 3 '1CFECA00#' /tmp/esim-demo/bus.log
```

Expected output (SPN 110 ECT open circuit, FMI 3, amber warning lamp on, occurrence count 1):

```text
(0000000041.434560) esim0 1CFECA00#C7FF6E000301FFFF
(0000000042.434560) esim0 1CFECA00#C7FF6E000301FFFF
(0000000043.434560) esim0 1CFECA00#C7FF6E000301FFFF
```

To broadcast live onto Linux SocketCAN (`vcan0`), pass `--iface vcan0` and watch with
`candump vcan0` (see [docs/live-bus.md](docs/live-bus.md)). To launch the browser workbench:

```bash
uv sync
uv run esim-ui    # builds release binaries if needed and opens http://127.0.0.1:8765
```

## Prerequisites

- **Rust `>= 1.99`** (Rust 2024 edition, `rustfmt`, `clippy`)
- **`uv` and Python `>= 3.12`**
- **Java JRE (`java`)** for TLC (`./scripts/fetch-tlc` downloads pinned `tla2tools.jar` v1.7.4)
- **Optional:** Node.js (`node --check` on UI JS), Playwright Chromium
  (`uv run playwright install chromium` for browser UI tests), Linux `vcan` module (live SocketCAN)

## Known limits

Because every input comes from public documents, several real-world inputs are unavailable and
explicitly bounded or out of scope:

- **No proprietary turbocharger maps** (Garrett RE528771, BorgWarner S300V): the simulator scales
  published LiU / catalogue maps with documented transfer factors.
- **No field-teardown overhaul datasets:** manufacturers do not publish B10/B50 survival curves for
  these engines. Wear states are calibrated to OEM service intervals and oil-analysis bounds, so
  maintenance schedules are policy comparisons under assumed cost ratios.
- **No exact-variant transient dyno traces or tailpipe emissions (NOx/PM).**
- **DT 466 torque misses and EBP boundary condition:** on Navistar DT 466 at prescribed fuel, a
  trivial per-speed linear `T = k(rpm) * q` baseline passes 9/10 held-out torque checks inside ±3 %
  while the 0D model passes 5/10 (over-predicting High-Torque `12NPR`/`12NPX` by +4.0 to +4.3 %).
  DT 466 held-out boost checks force exhaust back-pressure to the EBP line fitted across the
  calibration ratings and assume full-load EGR `N32`.
- **Series 60 reported low-power and premium misses:** the 10 distinct standard-power points
  (25/25 rows) sit at the 3 calibration speeds; separately, 11/20 reported torque rows on non-target
  codes fail ±3 % (8/8 low-power codes `1132-1136` off by +4.10 to +12.51 %; 3/12 premium-hardware
  codes at +3.28 %).
- **Local-only PDF quote verification:** source PDFs are gitignored, so `srcdb verify` checks
  verbatim quotes locally where files exist and skips absent blobs in CI (CI enforces
  `srcdb validate --strict` and `srcdb cite-check`).

## Modelled engines

Full tables, trivial linear baseline comparisons, model-selection disclosures, post-audit
regression-guard history, and sibling part-load checks are in
[docs/validation.md](docs/validation.md) and
[docs/reports/assumption-audit.md](docs/reports/assumption-audit.md). Selection across thirteen
candidate families is in [docs/engines/selection.md](docs/engines/selection.md).

| Engine | Variant ID(s) | Air / fuel | Datalinks | Distinct points & held-out summary ([validation.md](docs/validation.md)) |
|---|---|---|---|---|
| John Deere 4045HF285 (4.5 L Tier 3, 86 kW) | `deere-4045-hf285-t3` | CR, fixed turbo, CAC | J1939, OBD-II (11-bit) | 6/6 clean held-out checks + 4/4 non-calibration crank-angle speeds (4 of 8 M6 speeds are calibration speeds; post-hoc friction, energy residual, and coolant temp reported separately) |
| John Deere 4045HFC92 (4.5 L IT4, 63-102 kW) | `deere-4045-it4-below-130kw` | CR, WG turbo, EGR, DOC/DPF | J1939, OBD-II (11-bit) | 10 distinct points across 11/11 curves (55/55 checks at 56 °C dyno CAC); 5 distinct points across 6 non-2400 rpm curves (30 checks) uninspected during `I6 = 0.20` selection |
| Detroit Diesel Series 60 (12.7 L DDEC IV) | `ddc-s60-12.7-ddec4` | EUI, WG turbo, CAC | J1939, J1587, OBD-II | 10 distinct standard-power points (25/25 rows), all at the 3 calibration speeds (torque -1.21 to +1.53 %); 11/20 reported non-standard torque rows fail (8/8 low-power up to +12.51 %, 3/12 premium at +3.28 %) |
| Navistar DT 466 EPA04 (7.6 L, 210-300 hp) | `navistar-dt466-epa04`, `navistar-dt466-epa04-245hp` | HEUI, VGT, EGR, CAN 2 | J1939, J1587, CAN 2, OBD-II (29-bit) | 10/10 boost (EBP forced to calibration line; assumed EGR `N32`), 5/10 torque (±3 %; linear baseline 9/10), EGES-270-1 idle ICP/EOP |

## Architecture and checks

See [docs/architecture.md](docs/architecture.md) for the full system diagram, time-scale separation
(0.01 ms crank-angle combustion to 20,000 h wear), and state equations.

What the test and CI suite ([`.gitlab-ci.yml`](.gitlab-ci.yml), [`scripts/check`](scripts/check))
actually checks:

- **Source provenance (`tools/srcdb`, `tools/params`):** 2,179 quoted facts across 119 cited OEM
  manuals and filings (504 source records catalogued). Unpublished values are explicitly tagged
  (`derived`, `calibrated`, `literature`, `estimated`, `assumed`, `setting`). CI runs
  `srcdb validate --strict` and `srcdb cite-check` (2,963 citations); `srcdb verify` checks
  verbatim quotes against local gitignored PDF/text blobs and skips absent blobs in CI.
- **Physics parity:** NASA-7 gas properties match Cantera to 1e-12 to 1e-13; the mean-value air
  path reproduces LiU Diesel 2 within 0.31 % intake pressure and 0.09 % torque over 330 steady
  points ([M2 report](docs/reports/m2-liu-diesel2.md)); SDIRK/RK4 integrators pass measured
  convergence-order tests.
- **Runtime bookkeeping and determinism:** The mass/burned-mass/energy ledger (`esim-engine/src/ledger.rs`)
  is integrated alongside the state vector to catch sink/wiring errors and integrator drift
  (accounting check, not a test of physical fidelity). Counter-based Philox RNG and `libm` enforce
  byte-identical SHA-256 replay across all 5 variants and crank-angle mode (`determinism.rs`),
  paired with seeded multi-fault and bus-fuzz replay (`fuzz_replay.rs`).
- **Protocol conformance and Deere 5055E capture cross-check:** Roundtrip encoders/decoders cover
  J1939 (BAM, RTS/CTS, DM1/DM2/DM3/DM11), J1587/J1708, Navistar CAN 2, and 11-bit/29-bit OBD-II.
  `crates/esim-run/tests/hardware_can_capture.rs` parses the committed capture tables
  (`engine-dm1.toml` and `engine-controller-messages.toml`) from a later-generation Deere 5055E
  tractor (whose capture also informed the Deere J1939 message set) and cross-checks arbitration
  ID (`1CFECA00`), 1.0 s period, AWL/RSL bits, flash byte, SPN 100, and FMI 4 against our
  8-byte SAE J1939-73 DM1 frame alongside three documented OEM byte differences.
- **State-machine conformance, property tests, and doc sync:** 6 Rust `proptest` suites, exhaustive
  compiled-Rust unit tests on wire/counter primitives, single-DTC TLC graph replay against compiled
  Rust `esim_ecu::Ecu` (`tla_conformance.rs`, 52/70 states, with a `.tla` mutation negative
  control; client-side timeout vars checked inside TLC only), standalone Python Z3 specification
  checks (separate from Rust), `cargo deny` (advisories, licenses, bans, sources), and
  `verification/test_doc_sync.py` comparing docs against live `esim_py` output with no hard-coded
  expected counts.

## How this was built

This started as a 4-day sprint from an empty repository, with an MVP target of one engine and a max
target of three, using only public documents (no paywalled manuals, proprietary maps, or dyno
access). AI coding agents wrote the bulk of the Rust, Python, and UI implementation under strict
repo gates (`unsafe_code = "forbid"`, zero production `.unwrap()`/`panic!`, `clippy -D warnings`,
`basedpyright`, and `srcdb`).

Parts directly audited and cross-checked against external evidence:

- Source provenance rules, verbatim quote checking (`srcdb`), and assumption tagging.
- J1939 DM1 bytes and timing against the parsed Deere 5055E capture tables, plus J1939/J1587/OBD-II
  wire layouts against the SAE specs.
- LiU Diesel 2 Octave reproduction and Cantera gas-property agreement.
- Validation baselines in [docs/validation.md](docs/validation.md), separating trivial linear
  interpolation from physics predictions and reporting non-standard misses openly.
- Live TLC state-graph replay against compiled Rust `Ecu` with `.tla` mutation negative controls.

## Running checks

```bash
./scripts/check --quick              # fmt, clippy, deny, machete, unit/proptest/replay/fuzz, TLC/Z3, doc-sync, backend tests
uv run playwright install chromium   # once, for browser UI tests
./scripts/check                      # full gate across all Rust crates, Python tools, and browser UI tests
```

Source PDFs (`sources/blobs/`, `sources/text/`, `sources/scratch/`) are gitignored. On a fresh
clone without local PDFs, `./scripts/check` automatically runs
`uv run srcdb validate --strict --allow-missing-blobs` and skips quote verification for absent
local files.

## Layout

| Path | Content |
|---|---|
| `sources/` | Source record metadata ([format](sources/README.md)) |
| `data/engines/` | [Engine registry](data/engines/registry.toml), quoted facts, and parameter sets |
| `docs/` | [Architecture](docs/architecture.md), [validation](docs/validation.md), design notes, and assumption audits |
| `crates/` | Rust 2024 (`unsafe_code = "forbid"`) physics kernel, ECUs, J1939/J1587/OBD-II datalinks, wear, runner (`esim-run`), and Python bridge (`esim-py`) |
| `tools/srcdb/` | Source database validator, quote verifier, and citation checker (`uv run srcdb --help`) |
| `tools/params/` | Provenance-tracked SI parameter builder and checker (`uv run esim-params --help`) |
| `tools/reference/` | Reference fixture generators for Cantera and LiU Diesel 2 (`uv run esim-ref --help`) |
| `tools/conformance/` | Independent J1939 and J1587 roundtrip decoders |
| `tools/busclient/` | J1939 and J1587 diagnostic test clients |
| `tools/harness/` | Fault-isolation matrix and client scoring (`uv run esim-harness --help`) |
| `tools/ui/` | Local browser workbench (`uv run esim-ui`, [design](docs/design/ui.md)) |
| `verification/` | Architecture rules, Hypothesis tests, single-DTC TLC + Python Z3 checks, doc-sync checks, mutation audit |

## License

MIT License. See [LICENSE](LICENSE).
