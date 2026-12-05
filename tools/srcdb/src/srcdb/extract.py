"""Text extraction from stored files, cached per extraction mode, and page rendering."""

from __future__ import annotations

import subprocess
import tempfile
from html.parser import HTMLParser
from pathlib import Path

from .repo import Repo, SrcdbError
from .schema import TEXT_EXTS


def modes_for(ext: str) -> tuple[str, ...]:
    """Extraction modes: PDF text in reading order (flow) and in physical layout (layout)."""
    if ext == "pdf":
        return ("flow", "layout")
    return ("flow",) if ext in TEXT_EXTS else ()


def load_pages(repo: Repo, sha: str, ext: str) -> dict[str, list[str]]:
    """Pages of a stored file for each extraction mode, extracted on a cache miss."""
    pages_by_mode: dict[str, list[str]] = {}
    for mode in modes_for(ext):
        cache = repo.text_dir / f"{sha}.{ext}.{mode}.txt"
        if cache.is_file():
            pages_by_mode[mode] = cache.read_text(encoding="utf-8").split("\f")
            continue
        pages = _extract(repo.blob_path(sha, ext), ext, mode)
        repo.text_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=repo.text_dir,
            prefix=f".{cache.name}.",
            suffix=".tmp",
            delete=False,
        ) as f:
            tmp = Path(f.name)
            try:
                f.write("\f".join(pages))
            except BaseException:
                tmp.unlink(missing_ok=True)
                raise
        try:
            tmp.replace(cache)
        except BaseException:
            tmp.unlink(missing_ok=True)
            raise
        pages_by_mode[mode] = pages
    return pages_by_mode


def _extract(path: Path, ext: str, mode: str) -> list[str]:
    if not path.is_file():
        raise SrcdbError(f"{path.name} is not stored locally")
    if ext == "pdf":
        return _pdf_pages(path, layout=mode == "layout")
    raw = path.read_bytes().decode("utf-8", errors="replace")
    text = _html_text(raw) if ext == "html" else raw
    return [text.replace("\f", "\n")]


def _run(cmd: list[str]) -> subprocess.CompletedProcess[bytes]:
    try:
        return subprocess.run(cmd, capture_output=True, check=False)
    except FileNotFoundError as e:
        raise SrcdbError(f"{cmd[0]} (poppler-utils) is not installed") from e


def _pdf_pages(path: Path, *, layout: bool) -> list[str]:
    proc = _run(["pdftotext", "-enc", "UTF-8", *(["-layout"] if layout else []), str(path), "-"])
    if proc.returncode != 0:
        detail = proc.stderr.decode("utf-8", errors="replace").strip()
        raise SrcdbError(f"pdftotext failed on {path.name}: {detail}")
    pages = proc.stdout.decode("utf-8", errors="replace").split("\f")
    if len(pages) > 1 and pages[-1] == "":
        pages.pop()  # pdftotext ends every page, the last one included, with a form feed
    return pages


class _HtmlText(HTMLParser):
    _SKIP = frozenset({"script", "style", "noscript", "template", "head", "svg"})
    _BREAK = frozenset(
        {
            "address", "article", "aside", "blockquote", "br", "dd", "div", "dl", "dt",
            "figcaption", "figure", "footer", "h1", "h2", "h3", "h4", "h5", "h6", "header",
            "hr", "li", "main", "nav", "ol", "p", "pre", "section", "table", "tbody", "td",
            "tfoot", "th", "thead", "tr", "ul",
        }
    )  # fmt: skip

    def __init__(self) -> None:
        super().__init__(convert_charrefs=True)
        self.parts: list[str] = []
        self._skip_stack: list[str] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        # HTML5 permits omitting </head> before <body>; close an open <head> when <body> begins.
        if tag == "body" and "head" in self._skip_stack and "template" not in self._skip_stack:
            del self._skip_stack[self._skip_stack.index("head") :]
        if tag in self._SKIP:
            self._skip_stack.append(tag)
        elif not self._skip_stack and tag in self._BREAK:
            self.parts.append("\n")

    def handle_endtag(self, tag: str) -> None:
        if tag in self._SKIP:
            for idx in range(len(self._skip_stack) - 1, -1, -1):
                if self._skip_stack[idx] == tag:
                    del self._skip_stack[idx:]
                    break
        elif not self._skip_stack and tag in self._BREAK:
            self.parts.append("\n")

    def handle_data(self, data: str) -> None:
        if not self._skip_stack:
            self.parts.append(data)


def _html_text(raw: str) -> str:
    parser = _HtmlText()
    parser.feed(raw)
    parser.close()
    return "".join(parser.parts)


def render_page(repo: Repo, name: str, sha: str, page: int, dpi: int) -> Path:
    """Writes one PDF page as `sources/scratch/<name>-p<page>.png`."""
    if page < 1:
        raise SrcdbError(f"page must be at least 1, got {page}")
    if dpi <= 0:
        raise SrcdbError(f"dpi must be positive, got {dpi}")
    src = repo.blob_path(sha, "pdf")
    if not src.is_file():
        raise SrcdbError(f"the file of {name} is not stored locally")
    repo.scratch_dir.mkdir(parents=True, exist_ok=True)
    out = repo.scratch_dir / f"{name}-p{page}.png"
    proc = _run(
        ["pdftoppm", "-f", str(page), "-l", str(page), "-r", str(dpi), "-png", "-singlefile",
         str(src), str(out.with_suffix(""))]
    )  # fmt: skip
    if proc.returncode != 0 or not out.is_file():
        detail = proc.stderr.decode("utf-8", errors="replace").strip()
        raise SrcdbError(f"pdftoppm failed on page {page} of {name}: {detail}")
    return out
