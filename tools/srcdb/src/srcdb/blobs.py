"""Content-addressed storage of document files."""

from __future__ import annotations

import hashlib
import shutil
import tempfile
from pathlib import Path

from .repo import Repo, SrcdbError
from .schema import BLOB_EXTS, TEXT_EXTS

_EXT_ALIASES = {"htm": "html", "markdown": "md", "text": "txt", "yml": "yaml"}
_TEXT_LIKE = TEXT_EXTS - {"pdf"}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


def ext_of(path: Path) -> str:
    ext = path.suffix.lower().lstrip(".")
    ext = _EXT_ALIASES.get(ext, ext)
    if ext not in BLOB_EXTS:
        allowed = ", ".join(sorted(BLOB_EXTS))
        raise SrcdbError(f"{path.name}: extension {path.suffix!r} is not one of {allowed}")
    return ext


def check_content(path: Path, ext: str) -> None:
    """Rejects bytes that contradict the extension, typically an error page saved as a PDF."""
    with path.open("rb") as f:
        head = f.read(1024)
    if ext == "pdf" and b"%PDF-" not in head:
        is_html = head.lstrip().lower().startswith((b"<!doctype html", b"<html"))
        kind = "an HTML page" if is_html else "not a PDF"
        raise SrcdbError(f"{path.name} is {kind}; the download probably failed")
    if ext in ("zip", "xlsx") and not head.startswith(b"PK"):
        raise SrcdbError(f"{path.name} is not a {ext} archive")
    if ext in _TEXT_LIKE and head.startswith((b"%PDF-", b"PK\x03\x04")):
        raise SrcdbError(f"{path.name} is binary, not {ext}")


def store(repo: Repo, src: Path) -> tuple[str, str]:
    """Copies `src` into the blob store and returns its sha256 hex digest and extension."""
    if not src.is_file():
        raise SrcdbError(f"{src}: no such file")
    ext = ext_of(src)
    check_content(src, ext)
    sha = sha256_file(src)
    dest = repo.blob_path(sha, ext)
    if not dest.is_file():
        repo.blobs_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            dir=repo.blobs_dir, prefix=f".{dest.name}.", suffix=".tmp", delete=False
        ) as f:
            tmp = Path(f.name)
        try:
            shutil.copyfile(src, tmp)
            tmp.replace(dest)
        except BaseException:
            tmp.unlink(missing_ok=True)
            raise
    return sha, ext
