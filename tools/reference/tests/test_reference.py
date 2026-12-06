"""Unit tests for esim-reference blob verification, archive safety, thermo, and LiU helpers."""

from __future__ import annotations

import hashlib
import math
import shutil
import stat
import subprocess
import types
import zipfile
from pathlib import Path
from typing import Any

import cantera as ct
import numpy as np
import pytest
import scipy.io

from esim_reference import cli, liu, tcdi, thermo
from esim_reference.blobs import octave_str, safe_extract_zip, stored_blob
from srcdb.repo import Repo, SrcdbError


def _make_repo(root: Path) -> Repo:
    (root / "data" / "engines").mkdir(parents=True)
    (root / "data" / "engines" / "registry.toml").write_text(
        '[engines.acme]\nname = "Acme"\nstatus = "selected"\n',
        encoding="utf-8",
    )
    (root / "sources" / "records").mkdir(parents=True)
    (root / "sources" / "blobs").mkdir(parents=True)
    return Repo(root)


def _write_record(repo: Repo, record_id: str, sha: str, ext: str) -> None:
    (repo.records_dir / f"{record_id}.toml").write_text(
        f'id = "{record_id}"\n'
        f'title = "Test"\n'
        f'publisher = "Test"\n'
        f'kind = "software"\n'
        f'engines = ["acme"]\n'
        f'topics = ["modeling"]\n'
        f'url = "https://example.com/{record_id}.{ext}"\n'
        f"retrieved = 2026-12-01\n"
        f'access = "open"\n'
        f"fetched = true\n"
        f'evidence = "Test"\n'
        f'blob = "sha256:{sha}"\n'
        f'blob_ext = "{ext}"\n',
        encoding="utf-8",
    )


def test_stored_blob_verifies_sha256_and_toml_errors(tmp_path: Path) -> None:
    repo = _make_repo(tmp_path)
    payload = b"PK\x03\x04dummy"
    sha = hashlib.sha256(payload).hexdigest()
    blob = repo.blob_path(sha, "zip")
    blob.write_bytes(payload)
    _write_record(repo, "sample-zip", sha, "zip")

    path, got_sha = stored_blob(repo, "sample-zip", expected_ext="zip")
    assert path == blob
    assert got_sha == sha

    # Tampering with the blob on disk must fail hash verification.
    blob.write_bytes(payload + b"corrupt")
    with pytest.raises(SrcdbError, match="does not match its sha256"):
        stored_blob(repo, "sample-zip", expected_ext="zip")

    # Restore valid blob, then break a TOML record file.
    blob.write_bytes(payload)
    (repo.records_dir / "broken.toml").write_text("id = [unclosed\n", encoding="utf-8")
    with pytest.raises(SrcdbError, match="cannot load source records"):
        stored_blob(repo, "sample-zip", expected_ext="zip")


def test_safe_extract_zip_rejects_traversal_absolute_and_symlinks(tmp_path: Path) -> None:
    dest = tmp_path / "out"
    dest.mkdir()

    # Path traversal ("Zip Slip")
    evil_rel = tmp_path / "evil_rel.zip"
    with zipfile.ZipFile(evil_rel, "w") as zf:
        zf.writestr("../escape.txt", "owned")
    with pytest.raises(SrcdbError, match="escapes target directory"):
        safe_extract_zip(evil_rel, dest)
    assert not (tmp_path / "escape.txt").exists()

    # Absolute path inside zip
    evil_abs = tmp_path / "evil_abs.zip"
    with zipfile.ZipFile(evil_abs, "w") as zf:
        zf.writestr("/tmp/escape.txt", "owned")
    with pytest.raises(SrcdbError, match="absolute path"):
        safe_extract_zip(evil_abs, dest)

    # Symlink entry inside zip
    evil_sym = tmp_path / "evil_sym.zip"
    with zipfile.ZipFile(evil_sym, "w") as zf:
        info = zipfile.ZipInfo("link")
        info.external_attr = (stat.S_IFLNK | 0o777) << 16
        zf.writestr(info, "/etc/passwd")
    with pytest.raises(SrcdbError, match="symlink"):
        safe_extract_zip(evil_sym, dest)

    # Normal archive extracts cleanly
    good = tmp_path / "good.zip"
    with zipfile.ZipFile(good, "w") as zf:
        zf.writestr("sub/file.txt", "ok")
    safe_extract_zip(good, dest)
    assert (dest / "sub" / "file.txt").read_text(encoding="utf-8") == "ok"


def test_octave_str_escapes_single_quotes_and_rejects_newlines() -> None:
    assert octave_str(Path("/tmp/o'reilly/model")) == "/tmp/o''reilly/model"
    with pytest.raises(SrcdbError, match="control characters"):
        octave_str(Path("/tmp/bad\npath"))


def test_thermo_float_and_stoichiometry() -> None:
    assert thermo._float(3) == "3.0"
    assert thermo._float(1.5) == "1.5"
    assert thermo._float(1e-5) == "1e-05"
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(SrcdbError, match="non-finite"):
            thermo._float(bad)

    gas = ct.Solution("gri30.yaml")
    dry = thermo._air_mole_fractions(gas, 0.0)
    assert math.isclose(sum(dry.values()), 1.0, rel_tol=1e-12)
    assert dry["H2O"] == 0.0
    humid = thermo._air_mole_fractions(gas, 0.01)
    assert math.isclose(sum(humid.values()), 1.0, rel_tol=1e-12)
    assert humid["H2O"] > 0.0

    afr, products = thermo._stoichiometric_products(gas, dry, 1.8)
    assert 14.0 < afr < 15.0
    assert products["O2"] == 0.0
    assert products["CO2"] > 1.0
    assert products["H2O"] == pytest.approx(0.9)


def test_liu_halton_plain_and_missing_member_errors(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert liu._halton(1, 2) == 0.5
    assert liu._halton(2, 2) == 0.25
    assert liu._halton(3, 2) == 0.75

    obj = types.SimpleNamespace(_fieldnames=["a", "b"], a=np.float64(2.5), b=np.array([1, 2]))
    assert liu.plain(obj) == {"a": 2.5, "b": [1, 2]}

    repo = _make_repo(tmp_path)
    zpath = tmp_path / "empty.zip"
    with zipfile.ZipFile(zpath, "w") as zf:
        zf.writestr("readme.txt", "no model here")
    raw = zpath.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    repo.blob_path(sha, "zip").write_bytes(raw)
    _write_record(repo, liu.RECORD_ID, sha, "zip")
    _write_record(repo, tcdi.RECORD_ID, sha, "zip")

    monkeypatch.setattr(shutil, "which", lambda _name: "/usr/bin/octave")
    with pytest.raises(SrcdbError, match=r"liuDiesel2\.m"):
        liu.generate(repo)
    with pytest.raises(SrcdbError, match=r"parameterData\.mat"):
        tcdi.generate(repo)


def test_tcdi_generate_writes_parameter_json(tmp_path: Path) -> None:
    repo = _make_repo(tmp_path)
    mat_file = tmp_path / "parameterData.mat"
    scipy.io.savemat(mat_file, {"model": {"k": np.float64(42.0)}})
    zpath = tmp_path / "tcdi.zip"
    with zipfile.ZipFile(zpath, "w") as zf:
        zf.write(mat_file, arcname="pkg/parameterData.mat")
    raw = zpath.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    repo.blob_path(sha, "zip").write_bytes(raw)
    _write_record(repo, tcdi.RECORD_ID, sha, "zip")

    [out] = tcdi.generate(repo)
    assert out.is_file()
    assert '"k": 42.0' in out.read_text(encoding="utf-8")


def test_thermo_generate_reports_missing_rustfmt_as_srcdb_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    repo = _make_repo(tmp_path)
    (repo.root / "crates" / "esim-thermo" / "src").mkdir(parents=True)
    # Use Cantera's bundled gri30.yaml so _species and ct.Solution both succeed.
    gri_path = next(p for d in ct.get_data_directories() if (p := Path(d) / "gri30.yaml").is_file())
    raw = gri_path.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    repo.blob_path(sha, "yaml").write_bytes(raw)
    _write_record(repo, thermo.RECORD_ID, sha, "yaml")

    def fail_rustfmt(*_args: Any, **_kwargs: Any) -> Any:
        raise FileNotFoundError("rustfmt")

    monkeypatch.setattr(subprocess, "run", fail_rustfmt)
    with pytest.raises(SrcdbError, match="rustfmt"):
        thermo.generate(repo)


def test_cli_returns_2_on_srcdb_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)
    assert cli.main(["thermo"]) == 2
    assert "esim-ref:" in capsys.readouterr().err
