"""Normalization for quote matching, and recognition of printed numbers."""

from __future__ import annotations

import math
import re
import unicodedata
from collections.abc import Iterable

# NFKC turns U+00BA into "o" and splits U+2033 into two primes, so these map before it.
_BEFORE_NFKC = str.maketrans(
    {
        "\u00ba": "\u00b0",
        "\u02da": "\u00b0",
        "\u2218": "\u00b0",
        "\u2032": "'",
        "\u2033": '"',
    }
)
_AFTER_NFKC = str.maketrans(
    {
        **dict.fromkeys("\u2010\u2011\u2012\u2013\u2014\u2015\u2212\ufe58\ufe63\uff0d", "-"),
        **dict.fromkeys("\u2018\u2019\u201a\u201b", "'"),
        **dict.fromkeys("\u201c\u201d\u201e\u201f", '"'),
        **dict.fromkeys("\u2219\u22c5", "\u00b7"),
        "\u00d7": "x",
        **dict.fromkeys("\u00ad\u200b\u200c\u200d\u2060\ufeff", None),
    }
)
_WS = re.compile(r"\s+")
_SPACE_OUTSIDE_NUMBERS = re.compile(r"(?<!\d) | (?!\d)")
_LINE_END_HYPHEN = re.compile(r"(?<=[^\W\d_])-[ \t]*\r?\n[ \t]*(?=[^\W\d_])")

_NUMBER = re.compile(r"\d+(?:[.,]\d+)*|[.,]\d+")
_SCIENTIFIC = re.compile(r"(?<![A-Za-z0-9.])\d+(?:\.\d+)?[eE][-+]?\d+(?![A-Za-z0-9])")
_SPACED_THOUSANDS = re.compile(r"(?<![\d.,])\d{1,3}(?: \d{3})+(?!\d)")
_MIXED_FRACTION = re.compile(r"(?<![\d.,/])(\d+)[ -](\d+)/(\d+)(?![\d/])")
_FRACTION = re.compile(r"(?<![\d.,/])(\d+)/(\d+)(?![\d/])")
_SIGN_CONTEXT = frozenset(" \t\r\n([{=:;/,<>~'\"-")
_PLUS_MINUS = ("+/-", "+-", "-/+", "\u00b1")


def prep(s: str) -> str:
    """Unicode-normalized text with typographic variants folded; spacing is kept."""
    return unicodedata.normalize("NFKC", s.translate(_BEFORE_NFKC)).translate(_AFTER_NFKC)


def _squeeze(prepped: str) -> str:
    return _SPACE_OUTSIDE_NUMBERS.sub("", _WS.sub(" ", prepped.casefold()))


def canonical(s: str) -> str:
    """Comparison form: case-folded, whitespace removed except one space between two digits."""
    return _squeeze(prep(s))


def page_forms(page: str) -> tuple[str, ...]:
    """Comparison forms of a page: as extracted, and with words hyphenated at line ends joined."""
    prepped = prep(page)
    kept = _squeeze(prepped)
    joined = _squeeze(_LINE_END_HYPHEN.sub("", prepped))
    return (kept,) if joined == kept else (kept, joined)


def _signs(text: str, start: int) -> tuple[int, ...]:
    """Sign multipliers for a number at `start`: both +1 and -1 after +/- or ±."""
    prefix = text[:start].rstrip(" \t")
    if prefix.endswith(_PLUS_MINUS):
        return (1, -1)
    if start and text[start - 1] == "-" and (start == 1 or text[start - 2] in _SIGN_CONTEXT):
        return (-1,)
    return (1,)


def _token_values(token: str) -> set[float]:
    if token[0] in ".,":
        return {float("0." + token[1:]), float(token[1:])}
    groups = re.split(r"[.,]", token)
    seps = [c for c in token if c in ".,"]
    if not seps:
        return {float(token)}
    if len(seps) == 1:
        whole, frac = groups
        values = {float(f"{whole}.{frac}")}
        if seps[0] == ",":
            if len(frac) == 3 and len(whole) <= 3:
                values.add(float(whole + frac))  # thousands separator
            else:
                values.update((float(whole), float(frac)))  # list separator
        return values
    *head, last = seps
    grouped = len(groups[0]) <= 3 and all(len(g) == 3 for g in groups[1:-1])
    if grouped and len(set(head)) == 1 and head[0] != last:
        return {float("".join(groups[:-1]) + "." + groups[-1])}  # 1,234.5 or 1.234,5
    if grouped and len(groups[-1]) == 3 and set(seps) == {","}:
        return {float("".join(groups))}  # 1,234,567
    return {float(g) for g in groups}  # part numbers, versions, lists


def numbers_in(s: str) -> set[float]:
    """Every value a reader could take a number printed in `s` to mean."""
    text = prep(s)
    found: set[float] = set()
    for m in _NUMBER.finditer(text):
        vals = _token_values(m.group())
        for sign in _signs(text, m.start()):
            found.update(sign * v for v in vals)
    for m in _SCIENTIFIC.finditer(text):
        raw = m.group()
        mantissa = float(raw.split("e", 1)[0].split("E", 1)[0])
        val = float(raw)
        if not math.isfinite(val) or (val == 0.0 and mantissa != 0.0):
            continue
        for sign in _signs(text, m.start()):
            found.add(sign * val)
    for m in _SPACED_THOUSANDS.finditer(text):
        val = float(m.group().replace(" ", ""))
        for sign in _signs(text, m.start()):
            found.add(sign * val)
    for m in _MIXED_FRACTION.finditer(text):
        whole, num, den = (int(g) for g in m.groups())
        if den:
            val = whole + num / den
            for sign in _signs(text, m.start()):
                found.add(sign * val)
    for m in _FRACTION.finditer(text):
        num, den = int(m.group(1)), int(m.group(2))
        if den:
            val = num / den
            for sign in _signs(text, m.start()):
                found.add(sign * val)
    return found


def has_number(candidates: Iterable[float], value: float) -> bool:
    return any(math.isclose(c, value, rel_tol=1e-9, abs_tol=1e-12) for c in candidates)
