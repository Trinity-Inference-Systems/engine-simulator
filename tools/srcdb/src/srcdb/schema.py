"""Vocabularies and identifier formats of the source database (sources/README.md)."""

from __future__ import annotations

import re

KINDS = frozenset(
    {
        "service-manual", "troubleshooting-manual", "operators-manual", "parts-catalog",
        "application-guide", "spec-sheet", "performance-data", "wiring-diagram",
        "service-bulletin", "obd-summary", "training-material", "military-tm", "datasheet",
        "standard", "regulatory-filing", "patent", "textbook", "paper", "thesis", "report",
        "dataset", "software", "web-page", "forum-post",
    }
)  # fmt: skip
TOPICS = frozenset(
    {
        "geometry", "performance", "energy-balance", "air-system", "turbocharger",
        "fuel-system", "combustion", "emissions", "aftertreatment", "lube", "cooling",
        "sensors", "wiring", "ecu", "datalink", "dtc", "diagnostics", "maintenance", "fluids",
        "wear-limits", "reliability", "degradation", "duty-cycle", "modeling",
        "validation-data", "numerics", "population",
    }
)  # fmt: skip
ACCESS = frozenset({"open", "free-registration", "paywalled", "unofficial-mirror", "offline"})
# How a record's evidence is checked: `quote` against the stored file's text layer; `visual`
# when that text layer is unusable (garbled fonts, scans) and a reviewer reads the page image.
EVIDENCE_MODES = frozenset({"quote", "visual"})
BLOB_EXTS = frozenset({"pdf", "html", "md", "txt", "csv", "json", "yaml", "zip", "mat", "xlsx"})
TEXT_EXTS = frozenset({"pdf", "html", "md", "txt", "csv", "json", "yaml"})
STATUSES = frozenset({"candidate", "selected", "reference", "rejected"})
KEY_ROOTS = frozenset(
    {
        "general", "geometry", "rating", "air", "fuel", "combustion", "lube", "cooling",
        "aftertreatment", "sensor", "ecu", "datalink", "maintenance", "limit", "reliability",
    }
)  # fmt: skip
CONFIDENCE = frozenset({"A", "B", "C", "D"})
VERIFICATION = frozenset({"quote", "visual", "none"})
PRESSURE_REFS = frozenset({"absolute", "gauge", "differential"})
PRESSURE_UNITS = frozenset({"Pa", "kPa", "MPa", "bar", "mbar", "psi", "inHg", "inH2O", "mmHg"})
NON_NUMERIC_UNITS = frozenset({"text", "bool"})
UNITS = frozenset(
    {
        "1", "ratio", "percent", "ppm", "count", "text", "bool",
        "um", "mm", "cm", "m", "km", "in", "ft", "mi", "mm2", "cm2", "m2", "in2",
        "mL", "cm3", "L", "m3", "in3", "qt_us", "gal_us",
        "mg", "g", "kg", "oz", "lb",
        "ms", "s", "min", "h", "day", "month", "year",
        "deg", "deg_crank", "rad",
        "rpm", "rad_per_s", "m_per_s", "ft_per_min", "km_per_h", "mph",
        "N", "kN", "lbf", "N_m", "lbf_ft", "lbf_in",
        "kg_m2",
        "W", "kW", "hp", "PS", "BTU_per_min", "BTU_per_h",
        "J", "kJ", "MJ", "kWh", "BTU", "kJ_per_kg", "MJ_per_kg", "BTU_per_lb",
        *PRESSURE_UNITS,
        "degC", "degF", "K", "delta_degC", "delta_degF", "delta_K",
        "g_per_s", "kg_per_s", "kg_per_min", "kg_per_h", "lb_per_min", "lb_per_h",
        "mg_per_stroke",
        "mm3_per_stroke", "L_per_min", "L_per_h", "gal_us_per_min", "gal_us_per_h",
        "m3_per_s", "m3_per_min", "m3_per_h", "cfm",
        "g_per_kWh", "g_per_hp_h", "lb_per_hp_h",
        "mpg_us", "L_per_100km",
        "kg_per_m3", "g_per_cm3", "cSt", "cP", "mg_KOH_per_g", "percent_mass", "percent_vol",
        "mV", "V", "mA", "A", "ohm", "kohm", "Mohm", "nF", "uF", "Hz", "kHz",
        "bit", "byte", "bit_per_s", "kbit_per_s",
    }
)  # fmt: skip

_DEG_C = ("°c", "degc", "deg.c", "degreesc", "celsius")
_DEG_F = ("°f", "degf", "deg.f", "degreesf", "fahrenheit")
# How each unit is commonly printed, in the comparison form of text.canonical (case-folded,
# spaces removed). Units printed too many ways to recognise reliably are absent and never warn.
UNIT_ALIASES: dict[str, tuple[str, ...]] = {
    "mm": ("mm",),
    "cm": ("cm",),
    "um": ("μm", "um", "micron"),
    "ft": ("ft", "feet", "foot"),
    "mm2": ("mm2",),
    "in2": ("in2", "sq.in", "sqin"),
    "mL": ("ml",),
    "cm3": ("cm3", "cc"),
    "in3": ("in3", "cu.in", "cuin", "cubicinch"),
    "qt_us": ("qt", "quart"),
    "gal_us": ("gal",),
    "kg": ("kg",),
    "lb": ("lb", "pound"),
    "oz": ("oz", "ounce"),
    "rpm": ("rpm", "r/min", "rev/min", "min-1", "1/min"),
    "N_m": ("nm", "n·m", "n-m", "n.m", "n•m", "newton"),
    "lbf_ft": (
        "lb-ft",
        "lbft",
        "lb.ft",
        "lb·ft",
        "lbf",
        "ft-lb",
        "ftlb",
        "ft.lb",
        "ft·lb",
        "pound-f",
        "foot-pound",
    ),
    "lbf_in": (
        "lb-in",
        "lbin",
        "lb.in",
        "lb·in",
        "lbf",
        "in-lb",
        "inlb",
        "in.lb",
        "in·lb",
        "pound-inch",
        "inch-pound",
    ),
    "kW": ("kw",),
    "hp": ("hp", "horsepower"),
    "PS": ("ps",),
    "BTU_per_min": ("btu/min",),
    "BTU_per_h": ("btu/h",),
    "kPa": ("kpa",),
    "MPa": ("mpa",),
    "Pa": ("pa",),
    "bar": ("bar",),
    "mbar": ("mbar",),
    "psi": ("psi",),
    "inHg": ("inhg", "in.hg", "in-hg", '"hg', "inchesofmercury", "inchhg"),
    "inH2O": ("inh2o", "in.h2o", "in-h2o", '"h2o', "inchesofwater", "inwc", "in.w.c", '"wc'),
    "mmHg": ("mmhg",),
    "degC": _DEG_C,
    "degF": _DEG_F,
    "delta_degC": _DEG_C,
    "delta_degF": _DEG_F,
    "g_per_kWh": ("g/kwh", "g/kw-h", "g/kw·h", "g/kw.h"),
    "g_per_hp_h": (
        "g/hp-h",
        "g/hph",
        "g/bhp-h",
        "g/bhph",
        "g/hp·h",
        "g/bhp·h",
        "g/hp.h",
        "g/bhp.h",
    ),
    "lb_per_hp_h": (
        "lb/hp-h",
        "lb/hph",
        "lb/bhp-h",
        "lb/bhph",
        "lb/hp·h",
        "lb/bhp·h",
        "lb/hp.h",
        "lb/bhp.h",
    ),
    "g_per_s": ("g/s",),
    "kg_per_s": ("kg/s",),
    "kg_per_min": ("kg/min",),
    "kg_per_h": ("kg/h",),
    "lb_per_min": ("lb/min", "lbs/min", "lbm/min"),
    "lb_per_h": ("lb/h", "lbs/h", "lbm/h", "pph"),
    "mg_per_stroke": ("mg/stroke", "mg/str", "mg/cyc", "mg/hub", "mg/inj"),
    "mm3_per_stroke": ("mm3/stroke", "mm3/str", "mm3/cyc", "mm3/hub", "mm3/inj"),
    "L_per_min": ("l/min", "lpm"),
    "L_per_h": ("l/h",),
    "gal_us_per_min": ("gpm", "gal/min"),
    "gal_us_per_h": ("gph", "gal/h"),
    "m3_per_s": ("m3/s",),
    "m3_per_min": ("m3/min",),
    "m3_per_h": ("m3/h",),
    "cfm": ("cfm", "ft3/min", "cuft/min", "cu.ft/min"),
    "kJ_per_kg": ("kj/kg",),
    "MJ_per_kg": ("mj/kg",),
    "BTU_per_lb": ("btu/lb",),
    "mpg_us": ("mpg",),
    "L_per_100km": ("l/100km",),
    "kg_per_m3": ("kg/m3",),
    "g_per_cm3": ("g/cm3", "g/cc", "g/ml"),
    "cSt": ("cst", "mm2/s"),
    "mg_KOH_per_g": ("mgkoh",),
    "mV": ("mv",),
    "ohm": ("ohm", "ω"),
    "kohm": ("kohm", "kω", "kilohm", "kiloohm"),
    "Mohm": ("mohm", "mω", "megohm"),
    "Hz": ("hz",),
    "kHz": ("khz",),
    "bit_per_s": ("bit/s", "bps", "baud"),
    "kbit_per_s": ("kbit/s", "kbps", "kb/s", "kbaud", "kbit"),
}
# Words in a quote that name a pressure reference, in the comparison form of text.canonical.
PRESSURE_REF_HINTS: dict[str, tuple[str, ...]] = {
    "absolute": ("psia", "absolute", "(abs"),
    "gauge": ("psig", "gauge", "gage"),
    "differential": ("psid", "differential", "δp"),
}

RECORD_ID = re.compile(r"[a-z0-9]+(?:-[a-z0-9]+)*")
ENGINE_ID = RECORD_ID
VARIANT_ID = re.compile(r"[a-z0-9]+(?:[.-][a-z0-9]+)*")
FACT_KEY = re.compile(r"[a-z][a-z0-9_]*(?:\.[a-z0-9_]+)+")
BLOB_REF = re.compile(r"sha256:([0-9a-f]{64})")
PUBLISHED = re.compile(r"\d{4}(?:-(?:0[1-9]|1[0-2])(?:-(?:0[1-9]|[12]\d|3[01]))?)?")
HTTP_URL = re.compile(r"https?://\S+")
