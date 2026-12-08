"""The interface served on a free local port from a temporary store, the release binaries
built once, and a headless browser page per test."""

from __future__ import annotations

import socket
import threading
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest
import uvicorn
from playwright.sync_api import Browser, Page, sync_playwright

from esim_ui import validation
from esim_ui.server import create_app


@pytest.fixture(scope="session")
def built() -> None:
    validation.build()


@pytest.fixture(scope="session")
def store(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return tmp_path_factory.mktemp("esim-ui-store")


@pytest.fixture(scope="session")
def ui_app(store: Path) -> Any:
    return create_app(store)


@pytest.fixture(scope="session")
def base_url(built: None, ui_app: Any) -> Iterator[str]:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    server = uvicorn.Server(uvicorn.Config(ui_app, host="127.0.0.1", port=port, log_level="error"))
    t = threading.Thread(target=server.run, daemon=True)
    t.start()
    deadline = time.monotonic() + 30
    while not server.started:
        if time.monotonic() > deadline:
            raise RuntimeError("the interface did not start")
        time.sleep(0.05)
    yield f"http://127.0.0.1:{port}"
    server.should_exit = True
    t.join(10)


@pytest.fixture(scope="session")
def browser() -> Iterator[Browser]:
    with sync_playwright() as p:
        try:
            b = p.chromium.launch()
        except Exception as e:  # the browser is a one-time download
            raise RuntimeError(
                f"{e}\nInstall the browser once with `uv run playwright install chromium`."
            ) from e
        yield b
        b.close()


@pytest.fixture
def page(browser: Browser, base_url: str, ui_app: Any) -> Iterator[Page]:
    ctx = browser.new_context(viewport={"width": 1440, "height": 900}, base_url=base_url)
    pg = ctx.new_page()
    errors: list[str] = []
    pg.on("pageerror", lambda e: errors.append(str(e)))
    # A failed request is shown on the page; anything else logged as an error is a defect.
    pg.on(
        "console",
        lambda m: (
            errors.append(m.text)
            if m.type == "error" and not m.text.startswith("Failed to load resource")
            else None
        ),
    )
    yield pg
    ui_app.state.verification.stop_all()
    ctx.close()
    assert not errors, f"browser errors: {errors}"
