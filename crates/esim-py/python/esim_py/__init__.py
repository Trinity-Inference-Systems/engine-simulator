"""Small PyO3 bridge to the Rust engine simulator.

Exports:
- `run_scenario(toml_text, out_dir, live=False)`: runs a full TOML scenario in-process.
- `SimSession(variant, speed_rpm, fuel_fraction, cold=False, duration_s=10.0)`: in-memory
  interactive simulation session with `.step(...)` and `.signals()`.
- `steady_point(variant, speed_rpm, fuel_mg)`: solves one mean-value steady operating point.
- `validate_variant(variant)`: runs the in-process validation table for any engine variant.
"""

from ._esim_py import SimSession, run_scenario, steady_point, validate_variant

__all__ = ["SimSession", "run_scenario", "steady_point", "validate_variant"]
