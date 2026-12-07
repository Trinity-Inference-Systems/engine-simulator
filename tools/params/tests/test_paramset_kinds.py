"""The four assumption labels: kind parsing, the weakest-kind rule and unchanged builds."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import pytest

from esim_params import cli
from esim_params.paramset import Leaf, ParamError, ParamSet, load_assumptions, relabel


def _entry(aid: str, kind: str | None = None, searched: list[str] | None = None) -> str:
    lines = [
        "[[assumption]]",
        f'id = "{aid}"',
        'name = "n"',
        "value = 1.0",
        'unit = "1"',
        'statement = "s"',
    ]
    if kind is not None:
        lines.append(f'kind = "{kind}"')
    if searched is not None:
        lines.append("searched = [" + ", ".join(f'"{s}"' for s in searched) + "]")
    return "\n".join(lines) + "\n"


def _file(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "assumptions.toml"
    path.write_text(text)
    return path


def _ps() -> ParamSet:
    ps = ParamSet(meta={})
    g = ps.group("g", "type")
    g.leaves["one"] = Leaf(1.0, "1", "assumed", assumptions=("A1",))
    g.leaves["two"] = Leaf(2.0, "1", "assumed", assumptions=("A1", "A2"))
    g.leaves["three"] = Leaf(3.0, "1", "assumed", assumptions=("A3",))
    g.leaves["plain"] = Leaf(4.0, "1", "assumed", assumptions=("A4",))
    g.leaves["fact"] = Leaf(5.0, "1", "fact", facts=("k [s p.1]",))
    g.leaves["derived"] = Leaf(6.0, "1", "derived", derivation="d")
    g.leaves["calibrated"] = Leaf(7.0, "1", "calibrated")
    return ps


def test_load_reads_kind_and_searched(tmp_path: Path) -> None:
    path = _file(
        tmp_path, _entry("A1", kind="estimated", searched=["the manuals", "the web"]) + _entry("A2")
    )
    a = load_assumptions(path)
    assert a["A1"].kind == "estimated"
    assert a["A1"].searched == ("the manuals", "the web")
    assert a["A2"].kind == "assumed"
    assert a["A2"].searched == ()


def test_unknown_kind_raises(tmp_path: Path) -> None:
    with pytest.raises(ParamError, match="kind"):
        load_assumptions(_file(tmp_path, _entry("A1", kind="fact")))


def test_searched_must_be_a_list_of_strings(tmp_path: Path) -> None:
    raw = (
        '[[assumption]]\nid = "A1"\nname = "n"\nvalue = 1.0\nunit = "1"\n'
        'statement = "s"\nsearched = "nowhere"\n'
    )
    with pytest.raises(ParamError, match="searched"):
        load_assumptions(_file(tmp_path, raw))
    raw = raw.replace('searched = "nowhere"', "searched = [1]")
    with pytest.raises(ParamError, match="searched"):
        load_assumptions(_file(tmp_path, raw))


def test_kind_classes_need_assumption_ids() -> None:
    for cls in ("literature", "estimated", "setting"):
        with pytest.raises(ParamError, match="assumption ids"):
            Leaf(1.0, "1", cls)


def test_relabel_takes_the_weakest_kind() -> None:
    ps = _ps()
    relabel(ps, {"A1": "estimated", "A2": "literature", "A3": "setting", "A4": "assumed"})
    g = ps.groups["g"].leaves
    assert g["one"].cls == "estimated"
    assert g["two"].cls == "estimated"  # estimated is weaker than literature
    assert g["three"].cls == "setting"
    assert g["plain"].cls == "assumed"
    assert 'class = "estimated"' in ps.to_toml()
    assert 'class = "setting"' in ps.to_toml()


def test_relabel_leaves_other_classes_alone() -> None:
    ps = _ps()
    relabel(ps, {"A1": "setting", "A2": "setting", "A3": "setting", "A4": "setting"})
    g = ps.groups["g"].leaves
    assert g["fact"].cls == "fact"
    assert g["derived"].cls == "derived"
    assert g["calibrated"].cls == "calibrated"


def test_relabel_missing_id_raises() -> None:
    ps = _ps()
    with pytest.raises(ParamError, match="A1"):
        relabel(ps, {"A2": "estimated", "A3": "setting", "A4": "assumed"})


def test_identical_toml_when_all_assumed() -> None:
    ps = _ps()
    before = ps.to_toml()
    relabel(ps, {"A1": "assumed", "A2": "assumed", "A3": "assumed", "A4": "assumed"})
    assert ps.to_toml() == before


def _two_file_ps() -> ParamSet:
    ps = ParamSet(meta={"assumptions": "a.toml, b.toml"})
    g = ps.group("g", "type")
    g.leaves["one"] = Leaf(1.0, "1", "assumed", assumptions=("A1",))
    g.leaves["two"] = Leaf(2.0, "1", "assumed", assumptions=("A1", "B1"))
    g.leaves["three"] = Leaf(3.0, "1", "assumed", assumptions=("B1",))
    return ps


def _one_leaf_ps() -> ParamSet:
    ps = ParamSet(meta={"assumptions": "a.toml"})
    g = ps.group("g", "type")
    g.leaves["one"] = Leaf(1.0, "1", "assumed", assumptions=("A1",))
    return ps


def test_relabel_from_meta_splits_and_merges(tmp_path: Path) -> None:
    (tmp_path / "a.toml").write_text(_entry("A1", kind="estimated"))
    (tmp_path / "b.toml").write_text(_entry("B1", kind="setting"))
    ps = _two_file_ps()
    cli._relabel_from_meta(tmp_path, ps)
    g = ps.groups["g"].leaves
    assert g["one"].cls == "estimated"
    assert g["two"].cls == "estimated"  # estimated is weaker than setting
    assert g["three"].cls == "setting"


def test_relabel_from_meta_without_entry_does_nothing(tmp_path: Path) -> None:
    ps = ParamSet(meta={})
    g = ps.group("g", "type")
    g.leaves["one"] = Leaf(1.0, "1", "assumed", assumptions=("A1",))
    cli._relabel_from_meta(tmp_path, ps)
    assert g.leaves["one"].cls == "assumed"


def test_relabel_from_meta_duplicate_id_raises(tmp_path: Path) -> None:
    (tmp_path / "a.toml").write_text(_entry("A1", kind="estimated"))
    (tmp_path / "b.toml").write_text(_entry("A1", kind="setting"))
    ps = ParamSet(meta={"assumptions": "a.toml, b.toml"})
    g = ps.group("g", "type")
    g.leaves["one"] = Leaf(1.0, "1", "assumed", assumptions=("A1",))
    with pytest.raises(ParamError, match="declared twice"):
        cli._relabel_from_meta(tmp_path, ps)


def test_build_writes_relabelled_leaves(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    (tmp_path / "a.toml").write_text(_entry("A1", kind="estimated"))
    monkeypatch.setattr(cli, "find_repo", lambda cwd: SimpleNamespace(root=tmp_path))
    monkeypatch.setitem(cli.BUILDS, "v", lambda root: {"out.toml": _one_leaf_ps()})
    assert cli.main(["build", "v"]) == 0
    assert 'class = "estimated"' in (tmp_path / "out.toml").read_text()


def test_check_compares_relabelled_leaves(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    (tmp_path / "a.toml").write_text(_entry("A1", kind="estimated"))
    monkeypatch.setattr(cli, "find_repo", lambda cwd: SimpleNamespace(root=tmp_path))
    monkeypatch.setitem(cli.BUILDS, "v", lambda root: {"out.toml": _one_leaf_ps()})
    # A file written before the relabel differs from the fresh build.
    ps = _one_leaf_ps()
    (tmp_path / "out.toml").write_text(ps.to_toml())
    assert cli.main(["check", "v"]) == 1
    # The relabelled text is what the check compares against.
    cli._relabel_from_meta(tmp_path, ps)
    (tmp_path / "out.toml").write_text(ps.to_toml())
    assert cli.main(["check", "v"]) == 0
