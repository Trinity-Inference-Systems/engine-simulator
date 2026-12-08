"""Type stubs for the `esim_py` PyO3 extension module."""

from typing import Any

def run_scenario(toml_text: str, out_dir: str, live: bool = False) -> dict[str, Any]:
    """Runs a full scenario TOML in-process, writing logs to `out_dir`."""
    ...

def steady_point(variant: str, speed_rpm: float, fuel_mg: float) -> dict[str, float]:
    """Solves one mean-value steady operating point for `variant`."""
    ...

def validate_variant(variant: str) -> dict[str, Any]:
    """Runs the in-process validation table for `variant`."""
    ...

class SimSession:
    """In-memory engine test-bench session for zero-I/O interactive or RL stepping."""

    def __init__(
        self,
        variant: str,
        speed_rpm: float,
        fuel_fraction: float,
        cold: bool = False,
        duration_s: float = 10.0,
    ) -> None: ...
    def step(
        self,
        dyno_mode: str,
        setpoint: float,
        demand_mode: str,
        demand_value: float,
        steps: int = 1,
    ) -> dict[str, Any]:
        """Advances the bench by `steps` ticks (1 ms each) and returns the latest sample."""
        ...

    def set_it4_overrides(
        self,
        egr_stuck: float | None = None,
        exh_thr_stuck: float | None = None,
        doc_dosing_off: bool = False,
        k_pump: float = 1.0,
        dpf_area_base: float = 1.0,
    ) -> None:
        """Sets IT4 actuator, dosing, pump-wear, and base DPF overrides on an IT4 session."""
        ...

    def signals(self) -> dict[str, float]:
        """Returns the current tick-boundary plant signals keyed by signal name."""
        ...
