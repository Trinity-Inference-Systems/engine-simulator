"""Unit conversion: the plant assembly design's table (section 10.1) with values from the
fact files, and the pressure-reference rules."""

from __future__ import annotations

import math

import pytest

from esim_params.units import UnitError, to_si


@pytest.mark.parametrize(
    ("value", "unit", "ref", "expected", "si_unit"),
    [
        (106.0, "mm", None, 0.106, "m"),
        (4.5, "L", None, 4.5e-3, "m3"),
        (1.0, "kg_m2", None, 1.0, "kg m2"),
        (2200.0, "rpm", None, 230.383461, "rad/s"),
        (8.3, "m3_per_min", None, 8.3 / 60.0, "m3/s"),
        (463.0, "degC", None, 736.15, "K"),
        (46.4, "kW", None, 46400.0, "W"),
        (20.0, "kg_per_h", None, 20.0 / 3600.0, "kg/s"),
        (207.0, "L_per_min", None, 3.45e-3, "m3/s"),
        (234.0, "g_per_kWh", None, 6.5e-8, "kg/J"),
        (15.6, "cSt", None, 15.6e-6, "m2/s"),
        (3.0, "kPa", "differential", 3000.0, "Pa"),
        (99.0, "kPa", "absolute", 99000.0, "Pa"),
        (408.0, "lb", None, 185.0657, "kg"),
        (146.2, "lb_per_h", None, 0.01842089, "kg/s"),
        (430.0, "hp", None, 320650.9, "W"),
        (1450.0, "lbf_ft", None, 1965.936, "N m"),
        (944.0, "degF", None, 779.8167, "K"),
        (7950.0, "BTU_per_min", None, 139794.9, "W"),
        (1105.0, "cfm", None, 0.5215019, "m3/s"),
        (65.0, "qt_us", None, 0.06151294, "m3"),
        (31.0, "psi", "differential", 213737.5, "Pa"),
        (62.0, "inHg", "differential", 209956.1, "Pa"),
        (500.0, "h", None, 1.8e6, "s"),
        (12.0, "month", None, 31557600.0, "s"),
        (6.0, "year", None, 189345600.0, "s"),
        (1000.0, "ppm", None, 1.0e-3, "1"),
        (10.5, "mg_KOH_per_g", None, 0.0105, "1"),
        (1.0, "percent_mass", None, 0.01, "1"),
    ],
)
def test_fact_values_convert_to_si(
    value: float, unit: str, ref: str | None, expected: float, si_unit: str
) -> None:
    """A fact in its source unit becomes the SI value the kernel reads; a wrong factor or
    offset would put every derived parameter off by that factor."""
    si, u = to_si(value, unit, ref)
    assert u == si_unit
    assert math.isclose(si, expected, rel_tol=1e-6)


def test_gauge_pressure_needs_and_uses_its_barometer() -> None:
    """135.8 kPa gauge at the 99 kPa test barometer is 234.8 kPa absolute; without a
    barometer a gauge value is refused instead of being read as absolute."""
    si, unit = to_si(135.8, "kPa", "gauge", barometer_pa=99000.0)
    assert unit == "Pa"
    assert math.isclose(si, 234800.0, rel_tol=1e-12)
    with pytest.raises(UnitError):
        to_si(135.8, "kPa", "gauge")


def test_pressure_without_reference_and_unknown_units_are_refused() -> None:
    """A pressure without pressure_ref and a unit outside the table are errors, so a value
    can never pass through unconverted."""
    with pytest.raises(UnitError):
        to_si(13.0, "kPa")
    with pytest.raises(UnitError):
        to_si(1.0, "furlong")
    with pytest.raises(UnitError):
        to_si(1.0, "mm", "gauge")
