"""Source units to SI: one table of factor and offset, and explicit pressure references.

Facts keep their source units (`sources/README.md`); this module is the only place where
they become SI. A value converts as `si = factor * value + offset`. Pressures need their
`pressure_ref`: absolute and differential values convert without offset, gauge values need
the barometric pressure they are referred to, given explicitly, and a pressure without a
reference is an error (plant assembly design, section 10.1).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from srcdb.schema import PRESSURE_UNITS


class UnitError(ValueError):
    """A unit the table does not know, or a pressure without a usable reference."""


@dataclass(frozen=True)
class Conversion:
    """`si = factor * value + offset`, in the SI unit `si_unit`."""

    factor: float
    offset: float
    si_unit: str


# Source unit -> SI. Units follow the fact catalog (sources/README.md); SI unit strings are
# the ones the kernel checks against identifier suffixes.
CONVERSIONS: dict[str, Conversion] = {
    "1": Conversion(1.0, 0.0, "1"),
    "ratio": Conversion(1.0, 0.0, "1"),
    "count": Conversion(1.0, 0.0, "1"),
    "percent": Conversion(0.01, 0.0, "1"),
    "mm": Conversion(1.0e-3, 0.0, "m"),
    "m": Conversion(1.0, 0.0, "m"),
    "L": Conversion(1.0e-3, 0.0, "m3"),
    "kg": Conversion(1.0, 0.0, "kg"),
    "kg_m2": Conversion(1.0, 0.0, "kg m2"),
    "rpm": Conversion(math.pi / 30.0, 0.0, "rad/s"),
    "m3_per_min": Conversion(1.0 / 60.0, 0.0, "m3/s"),
    "L_per_min": Conversion(1.0e-3 / 60.0, 0.0, "m3/s"),
    "kg_per_h": Conversion(1.0 / 3600.0, 0.0, "kg/s"),
    "degC": Conversion(1.0, 273.15, "K"),
    "delta_degC": Conversion(1.0, 0.0, "K"),
    "K": Conversion(1.0, 0.0, "K"),
    "W": Conversion(1.0, 0.0, "W"),
    "kW": Conversion(1.0e3, 0.0, "W"),
    "N_m": Conversion(1.0, 0.0, "N m"),
    "Pa": Conversion(1.0, 0.0, "Pa"),
    "kPa": Conversion(1.0e3, 0.0, "Pa"),
    "MPa": Conversion(1.0e6, 0.0, "Pa"),
    "bar": Conversion(1.0e5, 0.0, "Pa"),
    "mbar": Conversion(1.0e2, 0.0, "Pa"),
    "mmHg": Conversion(133.322387415, 0.0, "Pa"),
    "g_per_cm3": Conversion(1.0e3, 0.0, "kg/m3"),
    "kg_per_m3": Conversion(1.0, 0.0, "kg/m3"),
    "g_per_kWh": Conversion(1.0e-3 / 3.6e6, 0.0, "kg/J"),
    "cSt": Conversion(1.0e-6, 0.0, "m2/s"),
    "MJ_per_kg": Conversion(1.0e6, 0.0, "J/kg"),
    "V": Conversion(1.0, 0.0, "V"),
    "ohm": Conversion(1.0, 0.0, "ohm"),
    "kohm": Conversion(1.0e3, 0.0, "ohm"),
    "s": Conversion(1.0, 0.0, "s"),
    "min": Conversion(60.0, 0.0, "s"),
    "deg": Conversion(math.pi / 180.0, 0.0, "rad"),
    # Service intervals and oil analysis (M8): a month is a twelfth of the Julian year.
    "h": Conversion(3600.0, 0.0, "s"),
    "month": Conversion(365.25 * 86400.0 / 12.0, 0.0, "s"),
    "year": Conversion(365.25 * 86400.0, 0.0, "s"),
    "ppm": Conversion(1.0e-6, 0.0, "1"),
    "percent_mass": Conversion(0.01, 0.0, "1"),
    "percent_vol": Conversion(0.01, 0.0, "1"),
    "mg_KOH_per_g": Conversion(1.0e-3, 0.0, "1"),
    "mi": Conversion(1609.344, 0.0, "m"),
    # US customary units of the Series 60 facts (exact definitions: pound 0.45359237 kg,
    # foot 0.3048 m, US gallon 231 in^3, standard gravity 9.80665 m/s^2, IT Btu
    # 1055.05585262 J, inch of mercury at 0 degC 3386.389 Pa, mechanical horsepower
    # 550 ft lbf/s).
    "lb": Conversion(0.45359237, 0.0, "kg"),
    "lb_per_h": Conversion(0.45359237 / 3600.0, 0.0, "kg/s"),
    "hp": Conversion(0.3048 * 0.45359237 * 9.80665 * 550.0, 0.0, "W"),
    "lbf_ft": Conversion(0.3048 * 0.45359237 * 9.80665, 0.0, "N m"),
    "psi": Conversion(0.45359237 * 9.80665 / 0.0254**2, 0.0, "Pa"),
    "inHg": Conversion(3386.389, 0.0, "Pa"),
    "degF": Conversion(5.0 / 9.0, 273.15 - 32.0 * 5.0 / 9.0, "K"),
    "BTU_per_min": Conversion(1055.05585262 / 60.0, 0.0, "W"),
    "cfm": Conversion(0.3048**3 / 60.0, 0.0, "m3/s"),
    "qt_us": Conversion(231.0 * 0.0254**3 / 4.0, 0.0, "m3"),
    "gal_us_per_min": Conversion(231.0 * 0.0254**3 / 60.0, 0.0, "m3/s"),
    "inH2O": Conversion(249.08891, 0.0, "Pa"),
}


def to_si(
    value: float,
    unit: str,
    pressure_ref: str | None = None,
    barometer_pa: float | None = None,
) -> tuple[float, str]:
    """Converts `value` in source unit `unit` to SI; returns the value and its SI unit.

    Pressures need `pressure_ref` (`absolute`, `gauge` or `differential`); a gauge value
    needs the absolute barometric pressure `barometer_pa` (Pa) it is referred to and
    returns the absolute pressure.
    """
    conv = CONVERSIONS.get(unit)
    if conv is None:
        raise UnitError(f"no SI conversion for unit {unit!r}")
    si = conv.factor * value + conv.offset
    if unit not in PRESSURE_UNITS:
        if pressure_ref is not None:
            raise UnitError(f"pressure_ref {pressure_ref!r} on non-pressure unit {unit!r}")
        return si, conv.si_unit
    match pressure_ref:
        case "absolute" | "differential":
            return si, conv.si_unit
        case "gauge":
            if barometer_pa is None:
                raise UnitError("a gauge pressure needs the barometric pressure it refers to")
            return si + barometer_pa, conv.si_unit
        case None:
            raise UnitError(f"pressure in {unit!r} without pressure_ref")
        case other:
            raise UnitError(f"unknown pressure_ref {other!r}")
