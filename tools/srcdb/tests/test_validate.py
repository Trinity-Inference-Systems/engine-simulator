"""Schema validation of the registry, records and facts."""

from __future__ import annotations

from pathlib import Path

from helpers import fact, record, unverified_fact, write_facts, write_record
from srcdb.blobs import store
from srcdb.cli import main
from srcdb.corpus import validate
from srcdb.repo import Repo


def errors(repo: Repo) -> str:
    return "\n".join(validate(repo).errors)


def test_clean_repository_validates(repo: Repo) -> None:
    write_record(repo, record())
    write_facts(repo, [unverified_fact()])
    assert validate(repo).errors == []


def test_record_schema_violations(repo: Repo) -> None:
    write_record(repo, record(kind="brochure", color="red", topics=[]), name="other-name")
    found = errors(repo)
    assert "differs from the file name" in found
    assert "kind 'brochure'" in found
    assert "unknown key 'color'" in found
    assert "topics is empty" in found


def test_fetched_record_needs_evidence(repo: Repo) -> None:
    write_record(repo, record(evidence=""))
    assert "needs evidence" in errors(repo)


def test_visual_evidence_needs_a_stored_file(repo: Repo) -> None:
    write_record(repo, record(evidence_verification="visual"))
    assert "needs a stored file" in errors(repo)
    write_record(repo, record(evidence_verification="ocr"))
    assert "evidence_verification 'ocr'" in errors(repo)


def test_stored_file_must_match_hash(repo: Repo, tmp_path: Path) -> None:
    src = tmp_path / "doc.txt"
    src.write_text("Bore 107 mm", encoding="utf-8")
    sha, ext = store(repo, src)
    write_record(repo, record(blob=f"sha256:{sha}", blob_ext=ext))
    assert validate(repo).errors == []
    repo.blob_path(sha, ext).write_text("Bore 108 mm", encoding="utf-8")
    assert "does not match its hash" in errors(repo)


def test_missing_local_file_fails_only_when_strict(repo: Repo) -> None:
    write_record(repo, record(blob="sha256:" + "0" * 64, blob_ext="pdf"))
    root = ["--root", str(repo.root)]
    assert main([*root, "validate"]) == 0
    assert main([*root, "validate", "--strict"]) == 1
    assert main([*root, "validate", "--strict", "--allow-missing-blobs"]) == 0


def test_allow_missing_blobs_still_fails_strict_on_other_warnings(repo: Repo) -> None:
    write_record(repo, record(blob="sha256:" + "0" * 64, blob_ext="pdf"))
    # A selected engine without variants emits a non-blob warning that must still fail --strict.
    (repo.engines_dir / "registry.toml").write_text(
        '[engines.acme]\nname = "Acme"\nstatus = "selected"\n',
        encoding="utf-8",
    )
    root = ["--root", str(repo.root)]
    assert main([*root, "validate", "--strict", "--allow-missing-blobs"]) == 1


def test_fact_references_must_resolve(repo: Repo) -> None:
    write_record(repo, record())
    write_facts(repo, [unverified_fact(source="ghost-doc", variant="acme-100-1999")])
    found = errors(repo)
    assert "unknown source 'ghost-doc'" in found
    assert "unknown variant 'acme-100-1999'" in found


def test_pressure_needs_reference(repo: Repo) -> None:
    write_record(repo, record())
    write_facts(repo, [unverified_fact(key="air.boost_pressure", value=30, unit="psi")])
    assert "needs pressure_ref" in errors(repo)


def test_quote_verification_needs_stored_file(repo: Repo) -> None:
    write_record(repo, record())
    write_facts(repo, [fact()])
    assert "needs the source file stored" in errors(repo)


def test_unverified_fact_confidence_is_capped(repo: Repo) -> None:
    write_record(repo, record())
    write_facts(repo, [unverified_fact(confidence="A")])
    assert "confidence C or D only" in errors(repo)


def test_conflicting_values_need_one_canonical(repo: Repo) -> None:
    write_record(repo, record())
    write_facts(repo, [unverified_fact(), unverified_fact(value=108)])
    assert "mark exactly one canonical" in errors(repo)
    write_facts(repo, [unverified_fact(canonical=True), unverified_fact(value=108)])
    assert validate(repo).errors == []


def test_table_shape(repo: Repo) -> None:
    write_record(repo, record())
    table = {
        "key": "sensor.coolant_temp.resistance_table",
        "unit": None,
        "columns": ["temperature", "resistance"],
    }
    write_facts(
        repo,
        [
            unverified_fact(**table, value=[[0, 5000], [25]]),
            unverified_fact(**table, value=[[0, 5000]], condition="no units"),
        ],
    )
    found = errors(repo)
    assert "value must be" in found
    assert "a table needs units" in found


def test_table_column_types_must_match_units(repo: Repo) -> None:
    write_record(repo, record())
    base = {
        "key": "ecu.dtc_list",
        "unit": None,
        "columns": ["code", "value"],
    }
    write_facts(
        repo,
        [
            unverified_fact(
                **base, units=["bool", "kPa"], pressure_ref="gauge", value=[["x", 1]], condition="a"
            ),
            unverified_fact(**base, units=["text", "1"], value=[[123, 1]], condition="b"),
            unverified_fact(**base, units=["text", "1"], value=[["P1", "-"]], condition="c"),
        ],
    )
    found = errors(repo)
    assert "cannot use unit 'bool'" in found
    assert "has unit 'text' but contains non-string cells" in found
    assert "has numeric unit '1' but contains non-numeric cells" in found


def test_conflicts_check_pressure_ref_columns_and_duplicate_canonical(repo: Repo) -> None:
    write_record(repo, record())
    # Same value and unit, different pressure_ref => conflict!
    write_facts(
        repo,
        [
            unverified_fact(key="air.boost_pressure", value=200, unit="kPa", pressure_ref="gauge"),
            unverified_fact(
                key="air.boost_pressure", value=200, unit="kPa", pressure_ref="absolute"
            ),
        ],
    )
    assert "give different values" in errors(repo)

    # Same table values and units, different columns => conflict!
    tbl = {
        "key": "sensor.coolant_temp.resistance_table",
        "unit": None,
        "units": ["degC", "ohm"],
        "value": [[25, 2000]],
    }
    write_facts(
        repo,
        [
            unverified_fact(**tbl, columns=["temp", "res"]),
            unverified_fact(**tbl, columns=["temperature", "resistance"]),
        ],
    )
    assert "give different values" in errors(repo)

    # Two agreeing facts both marked canonical => error!
    write_facts(repo, [unverified_fact(canonical=True), unverified_fact(canonical=True)])
    assert "mark more than one canonical" in errors(repo)


def test_missing_engines_table_in_registry_is_an_error(repo: Repo) -> None:
    repo.registry_path.write_text("", encoding="utf-8")
    assert "missing 'engines' table" in errors(repo)
