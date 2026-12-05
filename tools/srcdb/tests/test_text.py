"""Quote normalization and number recognition."""

from __future__ import annotations

import pytest

from srcdb.text import canonical, has_number, numbers_in
from srcdb.verify import PageIndex


@pytest.mark.parametrize(
    ("page", "quote", "found"),
    [
        ("Coolant tempera-\nture sensor", "coolant temperature sensor", True),
        ("Coolant tempera-\nture sensor", "Coolant tempera- ture sensor", True),
        ("Charge air-to-\nair cooler", "charge air-to-air cooler", True),
        ("Fuel \ufb01lter head", "fuel filter head", True),
        ("Bore\u00a0107\u00a0mm", "Bore 107 mm", True),
        ("Bore 107mm", "bore 107 mm", True),
        ("Range \u221240 to 125 \u00baC", "Range -40 to 125 \u00b0C", True),
        ("Diameter 4.21\u2033", 'Diameter 4.21"', True),
        ("Rated speed 1 200 rpm", "Rated speed 1200 rpm", False),
        ("Bore 107 mm", "Bore 108 mm", False),
    ],
)
def test_quote_matching(page: str, quote: str, found: bool) -> None:
    assert PageIndex({"flow": [page]}).contains(1, canonical(quote)) is found


@pytest.mark.parametrize(
    ("text", "value", "found"),
    [
        ("1,200 rpm", 1200, True),
        ("0,5 bar", 0.5, True),
        ("1,234.5 kg", 1234.5, True),
        ("1.234,5 kg", 1234.5, True),
        ("1 200 rpm", 1200, True),
        ("-40 \u00b0C", -40, True),
        ("\u221240 \u00b0C", -40, True),
        ("-40 \u00b0C", 40, False),
        ("(-40)", -40, True),
        ("10-20 psi", 20, True),
        ("10-20 psi", -20, False),
        ("4-1/2 in", 4.5, True),
        ("3/8 in", 0.375, True),
        ("1.2e-3 m", 0.0012, True),
        ("see Fig.5", 5, True),
        ("4.500 in", 4.5, True),
        ("4.500 in", 4500, False),
        ("17.3:1", 17.3, True),
        ("-40\u2013-10 \u00b0C", -40, True),
        ("-40\u2013-10 \u00b0C", -10, True),
        ("+/-5 mm", 5, True),
        ("+/-5 mm", -5, True),
        ("\u00b15 mm", 5, True),
        ("\u00b15 mm", -5, True),
        ("6068E-400", 0.0, False),
        ("A1e2B", 100.0, False),
        ("0.0e-5", 0.0, True),
    ],
)
def test_number_recognition(text: str, value: float, found: bool) -> None:
    assert has_number(numbers_in(text), value) is found
