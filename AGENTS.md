# Project instructions

## Ground rules

- Every engine number the simulator uses comes from a fact in
  `data/engines/<engine>/facts/` that cites a source record. Never a number from memory.
  `sources/README.md` is the contract.
- Facts keep the source's units and precision. Conversion happens in code, with tests.
- Project files never mention machines, hosts, clusters, or how or where work was run.
- Document files are never committed: `sources/blobs/`, `sources/text/` and
  `sources/scratch/` are ignored.

## Source workflow

1. Write `sources/records/<id>.toml`, then `uv run srcdb validate`.
2. Put the downloaded file in `sources/scratch/`, run `uv run srcdb add <file>`, and copy the
   printed `blob`, `blob_ext` and `pages` lines into the record.
3. Locate a value with `uv run srcdb find <id> <text>`. For a scanned page, run
   `uv run srcdb render <id> <page>`, read the PNG, and record the fact with
   `verification = "visual"`.
4. Write the fact with its page and verbatim quote. `uv run srcdb validate` and
   `uv run srcdb verify` must both pass.
5. Cite in Markdown as `[src:<id> p.N]`; `uv run srcdb cite-check docs` must pass.

## Checks

Run `./scripts/check --quick` for the fast verification loop and `./scripts/check` before
finishing. The gate enforces formatting, Clippy (`-D warnings`), `cargo deny`, `cargo machete`,
Rust unit, integration, property (`proptest`), deterministic-replay (`determinism.rs`),
seeded multi-fault fuzz/replay (`fuzz_replay.rs`), and live TLC-to-Rust conformance
(`tla_conformance.rs`) suites, `cargo doc`, `ruff`, `basedpyright`, `srcdb`
(`validate --strict`, `verify`, `cite-check`), `esim-params check`, architecture &
dead-code checks (`verification/test_architecture.py`), Hypothesis property tests
(`verification/test_properties.py`), TLA+ TLC + standalone Python Z3 SMT checks
(`verification/test_formal_smt.py`), and `esim-py` + UI tests. For mutation-testing audits run
`uv run python verification/mutation_audit.py` or `cargo mutants`.

## Conventions

- Python 3.12+, managed with uv; Rust 2024 with `unsafe_code = "forbid"`.
- Make illegal states unrepresentable at type boundaries instead of relying on runtime `.expect()`.
- Tests target behaviour a user would notice going wrong, never wiring or incidental defaults.
- Commit subjects are imperative and name the area, for example `srcdb: reject HTML saved as PDF`.
