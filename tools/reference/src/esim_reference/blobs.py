"""Verified blob lookup, safe archive extraction, and Octave path escaping."""

from __future__ import annotations

import stat
import zipfile
from pathlib import Path

from srcdb.blobs import sha256_file
from srcdb.corpus import load
from srcdb.repo import Repo, SrcdbError


def stored_blob(repo: Repo, record_id: str, *, expected_ext: str | None = None) -> tuple[Path, str]:
    """Returns `(path, sha256)` for `record_id` after verifying TOML load and SHA-256."""
    corpus, load_report = load(repo)
    if load_report.errors:
        raise SrcdbError("cannot load source records:\n" + "\n".join(load_report.errors))
    record = corpus.records.get(record_id)
    if record is None or record.stored is None:
        raise SrcdbError(f"record {record_id} with a stored file is required")
    sha, ext = record.stored
    if expected_ext is not None and ext != expected_ext:
        raise SrcdbError(f"record {record_id} must store a {expected_ext} file, got {ext!r}")
    path = repo.blob_path(sha, ext)
    if not path.is_file():
        raise SrcdbError(f"the file of {record_id} is not stored locally")
    actual = sha256_file(path)
    if actual != sha:
        raise SrcdbError(
            f"{record_id}: stored file {path.name} does not match its sha256 "
            f"(expected {sha}, got {actual})"
        )
    return path, sha


def safe_extract_zip(zip_path: Path, dest: Path) -> None:
    """Extracts `zip_path` into `dest`, rejecting path traversal and symlinks."""
    dest_root = dest.resolve()
    try:
        with zipfile.ZipFile(zip_path) as archive:
            members = archive.infolist()
            for member in members:
                mode = member.external_attr >> 16
                if stat.S_ISLNK(mode):
                    raise SrcdbError(f"zip archive contains a symlink: {member.filename!r}")
                raw_name = member.filename
                if raw_name.startswith(("/", "\\")) or Path(raw_name).is_absolute():
                    raise SrcdbError(f"zip member uses an absolute path: {raw_name!r}")
                target = (dest_root / raw_name).resolve()
                if not target.is_relative_to(dest_root):
                    raise SrcdbError(f"zip member escapes target directory: {raw_name!r}")
            archive.extractall(dest_root)
    except zipfile.BadZipFile as e:
        raise SrcdbError(f"{zip_path.name} is not a valid zip archive: {e}") from e


def octave_str(path: Path) -> str:
    """Formats `path` for interpolation inside a single-quoted Octave string literal."""
    text = path.as_posix()
    if "\n" in text or "\r" in text or "\0" in text:
        raise SrcdbError(f"path contains control characters unsupported in Octave: {text!r}")
    return text.replace("'", "''")
