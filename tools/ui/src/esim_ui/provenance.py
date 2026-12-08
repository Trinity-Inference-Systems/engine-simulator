"""Parameters of each variant and the trail behind every one: the parameter set (with the
calibration overlay), the facts it cites with their quotes, the labelled assumptions, and the
source records and pages (`sources/README.md`, architecture: Parameters and provenance)."""

from __future__ import annotations

import re
import tomllib
from collections import Counter
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path
from typing import Any

from esim_conformance.runner import ROOT
from srcdb import corpus as srcdb_corpus
from srcdb.extract import load_pages, render_page
from srcdb.repo import Repo, SrcdbError

ENGINES_DIR = ROOT / "data" / "engines"
REGISTRY = ENGINES_DIR / "registry.toml"
# `key [record p.N]`, or `key [record]` for a fact with no page (`verification = "none"`),
# as the parameter build writes a fact reference.
FACT_REF = re.compile(r"^(?P<key>\S+) \[(?P<source>[a-z0-9.\-]+)(?: p\.(?P<page>\d+))?\]$")
# `[src:record p.N]` or `[src:record p.N-M]` or `[src:record]` as Markdown and assumption
# bases cite.
CITE = re.compile(r"\[src:(?P<source>[a-z0-9.\-]+)(?: p\.(?P<page>\d+)(?:-(?P<to>\d+))?)?\]")
CLASSES = ("fact", "derived", "calibrated", "literature", "estimated", "assumed", "setting")

CLASS_META: dict[str, dict[str, str]] = {
    "fact": {
        "label": "Fact",
        "summary": (
            "Quoted in source units under data/engines/<engine>/facts/, converted to SI in "
            "tools/params/, and checked against stored pages by srcdb verify."
        ),
    },
    "derived": {
        "label": "Derived",
        "summary": (
            "Computed algebraically in tools/params/ from cited facts, with the formula "
            "recorded on each parameter."
        ),
    },
    "calibrated": {
        "label": "Calibrated",
        "summary": (
            "Fitted on designated calibration points in <variant>.calibration.toml; "
            "held-out validation points are excluded from the fit."
        ),
    },
    "literature": {
        "label": "From literature",
        "summary": (
            "Published textbook, SAE paper, or standard correlation tracked in "
            "assumptions.toml with a citation and sensitivity range."
        ),
    },
    "estimated": {
        "label": "Estimated",
        "summary": (
            "Scaled from adjacent hardware or physical bounds where OEM data is unpublished, "
            "tracked in assumptions.toml with sensitivity bounds and searched sources."
        ),
    },
    "assumed": {
        "label": "Assumed",
        "summary": (
            "Unverified modelling assumption tracked in assumptions.toml (A/E/I/N series) "
            "with a sensitivity range and document search log."
        ),
    },
    "setting": {
        "label": "Setting",
        "summary": (
            "Test-cell, ECU, or datalink configuration value (ambient conditions, sample "
            "rates, nominal bus addresses) defined in tools/params/."
        ),
    },
}


class NotFound(LookupError):
    """A variant, parameter, fact, record or page that does not exist."""


@dataclass(frozen=True)
class FactRef:
    """A fact a parameter cites: key, record and page (None for a fact with no page)."""

    key: str
    source: str
    page: int | None


@dataclass
class Param:
    """One parameter leaf of a variant's parameter set, in SI."""

    group: str
    name: str
    value: Any
    unit: str
    cls: str
    facts: list[FactRef] = field(default_factory=list)
    assumptions: list[str] = field(default_factory=list)
    derivation: str = ""
    calibration: str = ""
    note: str = ""

    def summary(self) -> dict[str, Any]:
        """The parameter as plain data for a listing."""
        return {
            "group": self.group,
            "name": self.name,
            "value": self.value,
            "unit": self.unit,
            "class": self.cls,
            "facts": len(self.facts),
            "assumptions": self.assumptions,
        }


def _repo() -> Repo:
    return Repo(ROOT)


@cache
def registry() -> dict[str, Any]:
    """`data/engines/registry.toml`."""
    return tomllib.loads(REGISTRY.read_text(encoding="utf-8"))


def engine_of(variant: str) -> str:
    """The engine id that lists `variant`."""
    for eid, e in registry()["engines"].items():
        if any(v["id"] == variant for v in e.get("variants", [])):
            return eid
    raise NotFound(f"variant {variant}")


def model_file(variant: str, suffix: str) -> Path:
    """`data/engines/<engine>/model/<variant>.<suffix>`."""
    return ENGINES_DIR / engine_of(variant) / "model" / f"{variant}.{suffix}"


def has_model(variant: str) -> bool:
    """Whether the variant has a parameter set."""
    try:
        return model_file(variant, "params.toml").is_file()
    except NotFound:
        return False


def _leaves(doc: dict[str, Any]) -> dict[tuple[str, str], dict[str, Any]]:
    out: dict[tuple[str, str], dict[str, Any]] = {}
    for gname, group in doc.get("groups", {}).items():
        for lname, leaf in group.items():
            if isinstance(leaf, dict) and "class" in leaf:
                out[(gname, lname)] = leaf
    return out


def _param(group: str, name: str, leaf: dict[str, Any]) -> Param:
    refs: list[FactRef] = []
    for r in leaf.get("facts", []):
        m = FACT_REF.match(r)
        if m is None:
            raise ValueError(f"{group}.{name}: fact reference {r!r}")
        refs.append(FactRef(m["key"], m["source"], int(m["page"]) if m["page"] else None))
    return Param(
        group=group,
        name=name,
        value=leaf["value"],
        unit=leaf.get("unit", ""),
        cls=leaf["class"],
        facts=refs,
        assumptions=list(leaf.get("assumptions", [])),
        derivation=leaf.get("derivation", ""),
        calibration=leaf.get("calibration", ""),
        note=leaf.get("note", ""),
    )


@cache
def _params_cached(variant: str, mtimes: tuple[float, ...]) -> tuple[Param, ...]:
    del mtimes  # part of the cache key only
    base = tomllib.loads(model_file(variant, "params.toml").read_text(encoding="utf-8"))
    leaves = _leaves(base)
    cal_path = model_file(variant, "calibration.toml")
    if cal_path.is_file():
        leaves.update(_leaves(tomllib.loads(cal_path.read_text(encoding="utf-8"))))
    return tuple(_param(g, n, leaf) for (g, n), leaf in sorted(leaves.items()))


def _mtimes(variant: str) -> tuple[float, ...]:
    return tuple(
        p.stat().st_mtime if p.is_file() else 0.0
        for p in (model_file(variant, "params.toml"), model_file(variant, "calibration.toml"))
    )


def parameters(variant: str) -> tuple[Param, ...]:
    """The variant's parameter set: `<variant>.params.toml` with the calibration overlay
    `<variant>.calibration.toml` replacing the leaves it holds, as the kernel loads it."""
    if not has_model(variant):
        raise NotFound(f"parameter set of {variant}")
    return _params_cached(variant, _mtimes(variant))


def class_counts(variant: str) -> dict[str, int]:
    """Parameters per provenance class."""
    c = Counter(p.cls for p in parameters(variant))
    return {k: c.get(k, 0) for k in CLASSES}


def parameter(variant: str, group: str, name: str) -> Param:
    """One parameter."""
    for p in parameters(variant):
        if p.group == group and p.name == name:
            return p
    raise NotFound(f"parameter {group}.{name} of {variant}")


@cache
def _corpus_cached(stamp: float) -> srcdb_corpus.Corpus:
    del stamp
    corpus, _ = srcdb_corpus.load(_repo())
    return corpus


def corpus() -> srcdb_corpus.Corpus:
    """The source database: registry, records and facts, reloaded when a fact or record
    file changes."""
    stamp = max(
        p.stat().st_mtime
        for p in [*ENGINES_DIR.glob("*/facts/*.toml"), *(ROOT / "sources/records").glob("*.toml")]
    )
    return _corpus_cached(stamp)


def _find_reference_fact(ref: FactRef, variant: str) -> dict[str, Any] | None:
    """Resolves a reference-table fact pointer of the form `data/reference/...:<dotted.key>`."""
    if not ref.key.startswith("data/reference/") or ":" not in ref.key:
        return None
    rel_file, dotted = ref.key.split(":", 1)
    path = (ROOT / rel_file).resolve()
    ref_root = (ROOT / "data" / "reference").resolve()
    if not path.is_file() or not path.is_relative_to(ref_root):
        return None
    val: Any = tomllib.loads(path.read_text(encoding="utf-8"))
    for part in dotted.split("."):
        if not isinstance(val, dict) or part not in val:
            return None
        val = val[part]
    return {
        "key": ref.key,
        "variant": variant,
        "value": val,
        "unit": "",
        "locator": f"{rel_file} ({dotted})",
        "confidence": "B",
        "verification": "reference table",
        "source": ref.source,
        "page": ref.page,
        "file": rel_file,
    }


def find_fact(ref: FactRef, variant: str) -> dict[str, Any] | None:
    """The fact a reference names: same key, record and page, preferring the variant's own
    fact over a sibling's; falls back to a `data/reference/...:<key>` table pointer."""
    hits = [
        f
        for f in corpus().facts
        if f.data.get("key") == ref.key
        and f.data.get("source") == ref.source
        and f.data.get("page") == ref.page
    ]
    hits.sort(key=lambda f: f.data.get("variant") != variant)
    if not hits:
        return _find_reference_fact(ref, variant)
    f = hits[0]
    return {**f.data, "file": f.file, "index": f.index}


def record_summary(source: str) -> dict[str, Any]:
    """Title, publisher, date, kind, link and whether the document is stored locally."""
    rec = corpus().records.get(source)
    if rec is None:
        raise NotFound(f"source record {source}")
    d = rec.data
    stored = rec.stored
    local = stored is not None and _repo().blob_path(*stored).is_file()
    return {
        "id": source,
        "title": d.get("title", ""),
        "publisher": d.get("publisher", ""),
        "published": str(d.get("published", "")),
        "kind": d.get("kind", ""),
        "url": d.get("url", ""),
        "access": d.get("access", ""),
        "pages": d.get("pages"),
        "notes": d.get("notes", ""),
        "file": rec.file,
        "stored": local,
        "ext": stored[1] if stored else None,
    }


def cites(text: str) -> list[dict[str, Any]]:
    """The `[src:…]` citations of a text, with their page (the first of a range)."""
    return [
        {"source": m["source"], "page": int(m["page"]) if m["page"] else None}
        for m in CITE.finditer(text)
    ]


@cache
def _assumptions_cached(path: Path, mtime: float) -> dict[str, dict[str, Any]]:
    del mtime
    doc = tomllib.loads(path.read_text(encoding="utf-8"))
    return {a["id"]: a for a in doc.get("assumption", [])}


@cache
def _assumption_files_cached(path: Path, mtime: float) -> tuple[Path, ...]:
    del mtime
    doc = tomllib.loads(path.read_text(encoding="utf-8"))
    entry = doc.get("meta", {}).get("assumptions", "")
    return tuple(ROOT / p for p in entry.split(", ") if p)


def _assumption_files(variant: str) -> tuple[Path, ...]:
    """The assumptions files the parameter set's `[meta]` `assumptions` entry names:
    repo-root relative, separated by a comma and a space, as the build writes them."""
    path = model_file(variant, "params.toml")
    return _assumption_files_cached(path, path.stat().st_mtime)


def assumptions(variant: str) -> dict[str, dict[str, Any]]:
    """The engine's labelled assumptions by id: every file the parameter set's meta
    names, merged."""
    out: dict[str, dict[str, Any]] = {}
    for path in _assumption_files(variant):
        for aid, a in _assumptions_cached(path, path.stat().st_mtime).items():
            if aid in out:
                raise ValueError(f"duplicate assumption id {aid!r} in {path}")
            out[aid] = a
    return out


def _fact_index() -> dict[tuple[str, str, int | None], list[dict[str, Any]]]:
    """O(1) lookup index of corpus facts by `(key, source, page)`."""
    idx: dict[tuple[str, str, int | None], list[dict[str, Any]]] = {}
    for f in corpus().facts:
        k = (str(f.data.get("key", "")), str(f.data.get("source", "")), f.data.get("page"))
        idx.setdefault(k, []).append({**f.data, "file": f.file, "index": f.index})
    return idx


def _lookup_fact(
    ref: FactRef,
    variant: str,
    idx: dict[tuple[str, str, int | None], list[dict[str, Any]]],
) -> dict[str, Any] | None:
    hits = idx.get((ref.key, ref.source, ref.page))
    if not hits:
        return _find_reference_fact(ref, variant)
    for h in hits:
        if h.get("variant") == variant:
            return h
    return hits[0]


def _param_basis(
    p: Param,
    variant: str,
    amap: dict[str, dict[str, Any]],
    fidx: dict[tuple[str, str, int | None], list[dict[str, Any]]],
) -> dict[str, Any]:
    """Builds concise `how` and `why` observability metadata for one parameter."""
    how = ""
    why = ""
    rng: Any = None
    searched_count = 0
    verification = ""
    sources: list[dict[str, Any]] = []

    for ref in p.facts:
        sources.append({"key": ref.key, "source": ref.source, "page": ref.page})
        if not verification:
            f = _lookup_fact(ref, variant, fidx)
            if f:
                verification = str(f.get("verification", ""))

    a_objs = [amap[aid] for aid in p.assumptions if aid in amap]
    for a in a_objs:
        if rng is None and a.get("range") is not None:
            rng = a["range"]
        searched_count += len(a.get("searched", []) or [])

    if p.cls == "fact":
        if p.facts:
            f0 = _lookup_fact(p.facts[0], variant, fidx)
            if f0:
                val = f0.get("value")
                unit = f0.get("unit", "")
                how = f"{p.facts[0].key} = {val} {unit}".strip()
                why = str(f0.get("quote") or f0.get("locator") or p.note).strip()
            else:
                how = p.facts[0].key
                why = p.note
        else:
            how = p.derivation or p.note
    elif p.cls == "derived":
        how = p.derivation or (
            f"Derived from {', '.join(r.key for r in p.facts)}" if p.facts else ""
        )
        why = p.note or (
            f"Uses {len(p.facts)} verified fact{'s' if len(p.facts) != 1 else ''}"
            if p.facts
            else ""
        )
    elif p.cls == "calibrated":
        how = p.calibration or p.derivation or "Fitted on calibration points"
        why = p.note or (a_objs[0].get("statement", "") if a_objs else "")
    elif p.cls in ("assumed", "estimated", "literature"):
        if a_objs:
            a0 = a_objs[0]
            how = f"{a0['id']} ({a0.get('name', '')}): {a0.get('statement', '')}".strip()
            why = str(a0.get("basis") or p.note or p.derivation).strip()
        else:
            how = p.derivation or p.note
            why = ", ".join(p.assumptions)
    else:  # setting
        how = p.note or p.derivation or "Simulator / ECU configuration setting"
        why = a_objs[0].get("statement", "") if a_objs else ""

    return {
        "how": how,
        "why": why,
        "range": rng,
        "searched_count": searched_count,
        "verification": verification,
        "sources": sources,
    }


def variant_summaries(variant: str) -> list[dict[str, Any]]:
    """Parameter summaries of `variant`, enriched with concise `how`/`why` basis strings."""
    params = parameters(variant)
    amap = assumptions(variant)
    fidx = _fact_index()
    out: list[dict[str, Any]] = []
    for p in params:
        b = _param_basis(p, variant, amap, fidx)
        out.append(
            {
                **p.summary(),
                "how": b["how"],
                "why": b["why"],
                "range": b["range"],
                "searched_count": b["searched_count"],
                "verification": b["verification"],
                "sources": b["sources"][:2],
            }
        )
    return out


def modelled_variants() -> list[tuple[str, str, str]]:
    """All `(variant_id, engine_id, engine_name)` triples that have a parameter set."""
    out: list[tuple[str, str, str]] = []
    for eid, e in registry()["engines"].items():
        for v in e.get("variants", []):
            vid = str(v["id"])
            if has_model(vid):
                out.append((vid, eid, str(e["name"])))
    return out


def by_class(cls: str, variant: str | None = None) -> dict[str, Any]:
    """Cross-engine provenance observability for every parameter of class `cls`."""
    if cls not in CLASSES:
        raise NotFound(f"provenance class {cls}")
    fidx = _fact_index()
    mvs = modelled_variants()
    if variant is not None and not any(v == variant for v, _, _ in mvs):
        raise NotFound(f"modelled variant {variant}")

    all_counts: Counter[str] = Counter()
    variant_counts: Counter[str] = Counter()
    by_variant: list[dict[str, Any]] = []
    group_counts: Counter[str] = Counter()
    items: list[dict[str, Any]] = []
    assumption_usage: dict[tuple[str, str], dict[str, Any]] = {}

    for vid, eid, ename in mvs:
        params = parameters(vid)
        amap = assumptions(vid)
        v_cls_count = 0
        for p in params:
            all_counts[p.cls] += 1
            if variant is None or vid == variant:
                variant_counts[p.cls] += 1
            if p.cls != cls:
                continue
            v_cls_count += 1
            if variant is not None and vid != variant:
                continue
            group_counts[p.group] += 1
            b = _param_basis(p, vid, amap, fidx)
            items.append(
                {
                    "variant": vid,
                    "engine": eid,
                    "engine_name": ename,
                    "group": p.group,
                    "name": p.name,
                    "value": p.value,
                    "unit": p.unit,
                    "class": p.cls,
                    "assumptions": p.assumptions,
                    "facts": len(p.facts),
                    "how": b["how"],
                    "why": b["why"],
                    "range": b["range"],
                    "searched_count": b["searched_count"],
                    "verification": b["verification"],
                    "sources": b["sources"],
                }
            )
            for aid in p.assumptions:
                a = amap.get(aid)
                key = (vid, aid)
                if key not in assumption_usage:
                    assumption_usage[key] = {
                        "id": aid,
                        "variant": vid,
                        "engine_name": ename,
                        "name": a.get("name", "") if a else "",
                        "statement": a.get("statement", "") if a else "",
                        "value": a.get("value") if a else None,
                        "unit": a.get("unit", "") if a else "",
                        "range": a.get("range") if a else None,
                        "basis": str(a.get("basis", "")) if a else "",
                        "searched": list(a.get("searched", []) or []) if a else [],
                        "param_count": 0,
                        "params": [],
                    }
                assumption_usage[key]["param_count"] += 1
                assumption_usage[key]["params"].append(f"{p.group}.{p.name}")
        by_variant.append(
            {
                "variant": vid,
                "engine": eid,
                "engine_name": ename,
                "count": v_cls_count,
                "total_params": len(params),
            }
        )

    top_assumptions = sorted(
        assumption_usage.values(),
        key=lambda x: (-x["param_count"], x["variant"], x["id"]),
    )
    by_group = [{"group": g, "count": n} for g, n in group_counts.most_common()]

    return {
        "class": cls,
        "meta": CLASS_META[cls],
        "variant": variant,
        "total": len(items),
        "all_counts": {k: all_counts.get(k, 0) for k in CLASSES},
        "variant_counts": {k: variant_counts.get(k, 0) for k in CLASSES},
        "by_variant": by_variant,
        "by_group": by_group,
        "assumptions": top_assumptions,
        "items": items,
    }


def trace(variant: str, group: str, name: str) -> dict[str, Any]:
    """Everything behind one parameter: its class and basis, each cited fact with its quote
    and the record it quotes, and each labelled assumption with the sources its basis
    cites."""
    p = parameter(variant, group, name)
    facts = []
    for ref in p.facts:
        fact = find_fact(ref, variant)
        facts.append(
            {
                "key": ref.key,
                "source": ref.source,
                "page": ref.page,
                "fact": fact,
                "record": record_summary(ref.source),
            }
        )
    table = assumptions(variant)
    assumed = []
    for aid in p.assumptions:
        a = table.get(aid)
        assumed.append(
            {
                "id": aid,
                "assumption": a,
                "cites": cites(str(a.get("basis", "")) + " " + str(a.get("statement", "")))
                if a
                else [],
            }
        )
    return {
        "variant": variant,
        "engine": engine_of(variant),
        "group": p.group,
        "name": p.name,
        "value": p.value,
        "unit": p.unit,
        "class": p.cls,
        "derivation": p.derivation,
        "calibration": p.calibration,
        "note": p.note,
        "facts": facts,
        "assumptions": assumed,
        "cites": cites(" ".join((p.derivation, p.calibration, p.note))),
    }


def _check_page_bounds(source: str, number: int, total_pages: Any) -> None:
    if number < 1:
        raise NotFound(f"page {number} of {source}")
    if isinstance(total_pages, int) and total_pages > 0 and number > total_pages:
        raise NotFound(f"page {number} of {source}")


def page(source: str, number: int) -> dict[str, Any]:
    """The text of page `number` of a stored document, in physical layout when the file is
    a PDF, with the facts quoted from that page."""
    rec = record_summary(source)
    _check_page_bounds(source, number, rec.get("pages"))
    stored = corpus().records[source].stored
    facts = [
        {**f.data, "file": f.file, "index": f.index}
        for f in corpus().facts
        if f.data.get("source") == source and f.data.get("page") == number
    ]
    text = None
    if rec["stored"] and stored is not None:
        try:
            modes = load_pages(_repo(), *stored)
        except SrcdbError:
            modes = None
        if modes is not None:
            pages = modes.get("layout") or modes.get("flow") or []
            if not 1 <= number <= len(pages):
                raise NotFound(f"page {number} of {source}")
            text = pages[number - 1]
    return {"record": rec, "page": number, "text": text, "facts": facts}


def page_image(source: str, number: int) -> Path:
    """A PNG of one page of a stored PDF (rendered into `sources/scratch/` once)."""
    rec = corpus().records.get(source)
    stored = rec.stored if rec else None
    if rec is None or stored is None or stored[1] != "pdf":
        raise NotFound(f"PDF of {source}")
    _check_page_bounds(source, number, rec.data.get("pages"))
    out = _repo().scratch_dir / f"{source}-p{number}.png"
    if out.is_file():
        return out
    try:
        return render_page(_repo(), source, stored[0], number, 110)
    except SrcdbError as e:
        raise NotFound(str(e)) from e
