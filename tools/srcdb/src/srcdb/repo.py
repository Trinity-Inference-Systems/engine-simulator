"""Repository layout."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


class SrcdbError(Exception):
    """A failure the CLI reports as a message and exit status 2."""


@dataclass(frozen=True)
class Repo:
    root: Path

    @property
    def records_dir(self) -> Path:
        return self.root / "sources" / "records"

    @property
    def blobs_dir(self) -> Path:
        return self.root / "sources" / "blobs"

    @property
    def text_dir(self) -> Path:
        return self.root / "sources" / "text"

    @property
    def scratch_dir(self) -> Path:
        return self.root / "sources" / "scratch"

    @property
    def catalog_path(self) -> Path:
        return self.root / "sources" / "catalog.sqlite"

    @property
    def engines_dir(self) -> Path:
        return self.root / "data" / "engines"

    @property
    def registry_path(self) -> Path:
        return self.engines_dir / "registry.toml"

    def blob_path(self, sha: str, ext: str) -> Path:
        return self.blobs_dir / f"{sha}.{ext}"

    def rel(self, path: Path) -> str:
        try:
            return path.resolve().relative_to(self.root.resolve()).as_posix()
        except ValueError:
            return str(path)


def find_repo(start: Path) -> Repo:
    start = start.resolve()
    for directory in (start, *start.parents):
        if (directory / "data" / "engines" / "registry.toml").is_file():
            return Repo(directory)
    raise SrcdbError("no data/engines/registry.toml in this directory or any parent")
