# ADR 0003: Language and stack

Status: accepted, 2026-12-05

## Context

Correctness comes first and speed second. Fleet Monte Carlo for maintenance studies needs
many fast runs. Runs must be bit-reproducible. Calibration, validation and analysis are
easiest with Python's scientific libraries, and the scoring harness must drive client software
written in any language. The datalink must look like a real bus to that software.

## Decision

- **Kernel in Rust**, stable toolchain: plant, cylinder model, sensors, controller,
  scheduler, datalink encoding. Memory safety without a garbage collector, predictable
  performance, and deterministic floating point when fast-math is off.
- **Python 3.12+ with uv** for parameter builds, calibration, validation, analysis, the
  scoring harness and source tooling. The kernel is exposed through PyO3 bindings built with
  maturin.
- **Units:** SI `f64` inside the kernel, with unit-suffixed identifiers (`p_im_pa`,
  `t_cool_k`, `n_eng_rad_per_s`). Conversion from source units happens only in the parameter
  build, in tested code. A compile-time units library was considered and rejected: solver
  state vectors are untyped arrays anyway, unit errors concentrate at the source boundary,
  and the generic types slow compilation and make the code harder to review. Dimensional
  slips inside equations are caught by the verification suite rather than by the compiler.
- **Data formats:** TOML for engine definitions and scenarios; Apache Parquet for logs;
  candump text for bus captures.
- **Datalink:** Linux SocketCAN (virtual or physical interfaces) for J1939 and OBD-II; a
  pseudo-terminal for J1708.

## Consequences

- Two languages and a small binding surface to maintain: heavy batch workloads (calibration,
  validation, fleet Monte Carlo, and composed runs) ship as standalone Rust CLIs (`esim-run`,
  `esim-bench`, `esim-s60`, `esim-dt466`, `esim-maint`), while `crates/esim-py` exposes a
  focused PyO3/maturin extension (`run_scenario`, in-memory `SimSession`, `steady_point`,
  `validate_variant`) for interactive Python, RL, and notebook workflows.
- Client software connects to a standard CAN interface or J1708 pseudo-terminal, with nothing
  simulator-specific on its side.
- The verification suite carries the burden of dimensional correctness inside the kernel.
