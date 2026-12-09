# M9: Performance

Milestone M9 of the [roadmap](../roadmap.md): kernel optimisation, with every verification and
validation result unchanged. Targets and their rationale are in [validation](../validation.md),
section Performance. All times are wall times of release builds, one run at a time, on one
unnamed machine; the baseline is the code before M9 on the same machine.

## Baseline profile

Sampled profiles of the composed loop (sensors, controller, J1939) of `m4-roundtrip`
(inclusive shares):

| Function | Mean-value | Crank-angle |
|---|---:|---:|
| Air-path `Sdirk::step` | 96 % | 90 % |
| of which forward-difference Jacobian | 71 % | 42 % |
| `AirPath::rhs` (all calls) | 87 % | 72 % |
| edge models (restrictions, compressor, turbine, cylinders) | 62 % | 53 % |
| volume points (`temperature_from_u`) | 22 % | 13 % |
| `libm::pow` (flow functions, compressor map, friction) | 31 % | 33 % |
| LU solves | 6 % | 11 % |
| crank-angle cycle (`CaEngine::step`) | — | 9 % |
| thermal step, sensors, controller, J1939 | < 2 % | < 2 % |

The kernel is the air-path integrator; the Jacobian dominates, and at the crank-angle level
(eight air-path substeps per tick) the Newton iterations do as well.

## Optimisations

| # | Change | Effect on results | Gain |
|---|---|---|---|
| 1 | `OdeSystem::passive_tail`; the air path declares its 19 ledger states; `Sdirk` forms only the active Jacobian columns | bit-identical (all eight output files of a mean-value and a crank-angle run compared byte for byte) | MV 32.7 → 22.1 s for 120 s |
| 2 | Volume points and edge outputs keyed by the bits of their inputs and reused in Jacobian columns that do not perturb them (design, plant assembly 6.2) | bit-identical (same comparison) | MV 30 s: 8.41 → 3.71 s; CA 30 s: 63.3 → 30.8 s |
| 3 | Temperature inversions take the bracket-end values from per-gas constants; mixture enthalpy uses pre-divided coefficients; wear rates evaluate the oil viscosity once | bit-identical (component golden tests; `esim-maint optimise` output identical) | CA 30.8 → 30.0 s; fleet 62.0 → 57.4 s |
| 4 | Block lower-triangular Newton solve: only the active block is factored, ledger rows by substitution | rounding only (pivot choice); balances still close to rounding | CA 30.0 → 26.1 s |
| 5 | Jacobian reuse across steps (`newton_reuse = 0.01`) with stage increments started from the previous step; a failed attempt on a kept Jacobian is repeated on a fresh one; violation reports carry the kept state so `replay_tick` stays bit-identical | within the Newton tolerance; justified in the design, plant assembly 6.2 | MV 30 s: 3.1 → 2.4 s; CA 30 s: 26.1 → 20.7 s |
| 6 | Fault campaigns start the longest runs first (crank-angle runs, then by duration; `esim_harness.runs.expected_cost`) | none: matrix output identical | matrix 197 → 180–182 s |
| 7 | Pacer: sleep until 300 µs before each deadline, then spin (`esim_bus::wait_until`) for tick starts and frame writes | none (timing only) | TT3 under load, below |

Not changed: `libm::pow` and the other transcendental calls (replacing them would move the
component golden bit patterns), the crank-angle substep count, and the campaign and fleet
drivers, which were already parallel and deterministic.

## Results against the targets

| Target | Baseline | After | Target | Met |
|---|---:|---:|---:|---|
| Mean-value `m4-roundtrip`, 120 s | 32.7 s (3.7× real time) | 9.1 s (13.2×) | ≥ 5× | yes |
| Crank-angle, 30 s | 63.3 s (0.47×) | 20.9 s (1.43×) | ≥ 1.25× | yes |
| TT3 under load, five runs | intermittent failures | 5 of 5 pass | 5 of 5 | yes |
| Isolability matrix, 180 runs, 16 parallel | not measured (estimated from the per-run speed-ups: about 6 min) | 180.4 s and 181.7 s (two runs) | ≤ 180 s | no, by about 1 % |
| `esim-maint optimise` | 62.5 s | 57.4 s | ≤ 60 s | yes |
| `esim-maint check` | 254.6 s | 69.2 s | ≤ 120 s | yes |

Other report generators: `esim-report duty` 150.2 → 23.3 s; `esim-dt466 duty` 24.2 → 5.6 s.

After the assumption audit the fleet optimisation and the isolability matrix miss their
targets; the measurements are in section 9 of the
[assumption audit summary](assumption-audit.md).

## Regression evidence

- `cargo test --workspace --release`: all pass, golden tests included.
- Report outputs, baseline against M9: `esim-report validate`, `esim-report ratings`,
  `esim-dt466 validate`, `esim-maint oem`, `coupling` and `optimise` are byte-identical.
  `esim-report duty` and `esim-dt466 duty` differ only in the invariant margins (fractions of
  their bounds, for example cumulative energy 1.9e-7 → 1.7e-7, ColdStart 1.3e-7 → 3.7e-7, all far
  below 1); every end state is identical. `esim-maint check` differs in the brute-force hooks
  at the twelfth digit.
- Mean-value runs move by at most 2.3e-9 relative in any truth column, and `bus.log` is
  byte-identical. Crank-angle runs move by up to 1e-3 relative in power and torque columns:
  rounding differences grow through the crank-angle closed loop; changes 4 and 5 each give the
  same order on their own, and the M6 and M7 tests stay within their bands.

## TT3

`ESIM_VCAN=vcan0 uv run pytest tools/conformance/tests/test_live.py -k tt3`, five consecutive
runs with eight busy processes (half of the hardware threads) in the background: all pass.
Tick-start lateness p99 0.25–0.44 ms (limit 1 ms), maximum 3.9–12.7 ms; frame-write p99
≤ 0.74 ms. TT3's limits are unchanged. Real-time scheduling is not requested; where permitted
a run may be started under `chrt --fifo` ([live bus](../live-bus.md)).

## Live suite

`ESIM_VCAN=vcan0 uv run pytest -q` on a quiet machine after the pacer change: 137 passed
(RT2, TT3, LB1, DT2 and DT3 included).

## Open issues

- The isolability matrix misses its 3-minute target by 0.4–1.7 s even with longest-first
  scheduling: the 180 runs now fill the 16 workers evenly, so the remaining lever is per-run
  cost (fewer crank-angle substeps where the M6 bands allow, or a cheaper `pow`).
- `libm::pow` is now about a third of the air-path cost; cheaper exponentials would change the
  component golden patterns and need their own justification.
- The matrix baseline wall time was not measured, only estimated.
