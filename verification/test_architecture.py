"""Layer 1 & Layer 2 static architecture, import-boundary, panic-freedom, JS syntax, and
dead-code enforcement.

Checks run automatically in pytest and `./scripts/check` so no agent or refactor can
silently violate crate layer boundaries, Python package import rules, unsafe-code bans,
production panic/unwrap bans, JS syntax validity, or reintroduce dead code.
"""

from __future__ import annotations

import ast
import json
import re
import shutil
import subprocess
import tomllib
from pathlib import Path

from vulture import Vulture

ROOT = Path(__file__).resolve().parent.parent

# Explicit architectural layer per Rust workspace crate: a crate at layer L may only take
# normal dependencies on workspace crates at strictly lower layers (or explicitly allowed
# same-layer peers).
RUST_LAYERS: dict[str, int] = {
    # Layer 0: pure mathematical / utility foundations (zero internal dependencies).
    "esim-flow": 0,
    "esim-log": 0,
    "esim-rng": 0,
    "esim-solve": 0,
    "esim-thermo": 0,
    # Layer 1: domain primitives, reference maps, wire protocols, sensors, base ECU.
    "esim-bus": 1,
    "esim-ecu": 1,
    "esim-j1587": 1,
    "esim-j1939": 1,
    "esim-liu": 1,
    "esim-obd2": 1,
    "esim-plant": 1,
    "esim-sensor": 1,
    # Layer 2: assembled multi-component plant and crank-angle cycle.
    "esim-cycle": 2,
    "esim-engine": 2,
    # Layer 3: engine benches, calibration, degradation, manufacturer ECUs, maintenance.
    "esim-bench": 3,
    "esim-ddec": 3,
    "esim-maint": 3,
    "esim-navistar": 3,
    "esim-wear": 3,
    # Layer 4: scenario runner binary/library.
    "esim-run": 4,
}

# Permitted same-layer normal dependencies (directed acyclic edges within one layer).
RUST_SAME_LAYER_ALLOWED: dict[str, set[str]] = {
    "esim-bus": {"esim-j1939"},
    "esim-ecu": {"esim-sensor"},
    "esim-obd2": {"esim-j1939"},
    "esim-sensor": {"esim-plant"},
    "esim-ddec": {"esim-bench"},
    "esim-maint": {"esim-bench", "esim-wear"},
    "esim-navistar": {"esim-bench"},
}

# Explicit allowed first-party Python imports for each workspace package under `tools/`.
PYTHON_ALLOWED_IMPORTS: dict[str, set[str]] = {
    "srcdb": set(),
    "esim_busclient": set(),
    "esim_reference": {"srcdb"},
    "esim_params": {"srcdb"},
    "esim_conformance": {"esim_busclient"},
    "esim_harness": {"esim_busclient", "esim_conformance"},
    "esim_ui": {"esim_busclient", "esim_conformance", "esim_harness", "srcdb"},
}

# Framework callbacks and third-party attribute hooks that static AST analysis cannot see
# called directly from user code.
VULTURE_FRAMEWORK_ALLOWLIST: set[tuple[str, str]] = {
    ("tools/conformance/tests/test_live.py", "pytestmark"),
    ("tools/params/src/esim_params/paramset.py", "statement"),
    ("tools/reference/src/esim_reference/thermo.py", "TPX"),
    ("tools/reference/src/esim_reference/thermo.py", "TPY"),
    ("tools/srcdb/src/srcdb/extract.py", "handle_starttag"),
    ("tools/srcdb/src/srcdb/extract.py", "attrs"),
    ("tools/srcdb/src/srcdb/extract.py", "handle_endtag"),
    ("tools/srcdb/src/srcdb/extract.py", "handle_data"),
    ("tools/ui/tests/conftest.py", "should_exit"),
    ("tools/ui/tests/test_ui.py", "pytestmark"),
}

_FORBIDDEN_PROD_RUST_RE = re.compile(
    r"\.\s*(?:unwrap|expect)\s*\(|\b(?:panic|todo|unimplemented|unreachable)\s*!\s*[\(\[\{]"
)


def _strip_rust_comments_strings_and_cfg_tests(src: str) -> list[tuple[int, str]]:
    """Returns `(line_no, code)` for production Rust code outside comments, string
    literals, and `#[cfg(test)]` items."""
    out_chars: list[str] = []
    i = 0
    n = len(src)
    # 1. Strip line comments, nested block comments, and string/raw-string literals while
    # preserving newlines so line numbers stay exact.
    while i < n:
        ch = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        if ch == "/" and nxt == "/":
            i += 2
            while i < n and src[i] != "\n":
                i += 1
        elif ch == "/" and nxt == "*":
            depth = 1
            i += 2
            while i < n and depth > 0:
                if i + 1 < n and src[i] == "/" and src[i + 1] == "*":
                    depth += 1
                    i += 2
                elif i + 1 < n and src[i] == "*" and src[i + 1] == "/":
                    depth -= 1
                    i += 2
                else:
                    if src[i] == "\n":
                        out_chars.append("\n")
                    i += 1
        elif ch == "r" and (nxt == '"' or nxt == "#"):
            hashes = 0
            j = i + 1
            while j < n and src[j] == "#":
                hashes += 1
                j += 1
            if j < n and src[j] == '"':
                i = j + 1
                closing = '"' + ("#" * hashes)
                end = src.find(closing, i)
                if end == -1:
                    break
                out_chars.extend("\n" for c in src[i:end] if c == "\n")
                i = end + len(closing)
                out_chars.append('""')
            else:
                out_chars.append(ch)
                i += 1
        elif ch == '"':
            i += 1
            while i < n:
                if src[i] == "\\" and i + 1 < n:
                    if src[i + 1] == "\n":
                        out_chars.append("\n")
                    i += 2
                elif src[i] == '"':
                    i += 1
                    break
                else:
                    if src[i] == "\n":
                        out_chars.append("\n")
                    i += 1
            out_chars.append('""')
        elif ch == "'":
            # Distinguish char literal `'x'` / `'\n'` from lifetime `'a`.
            if i + 2 < n and src[i + 1] == "\\":
                end_q = src.find("'", i + 2)
                if end_q != -1 and end_q - i <= 10:
                    i = end_q + 1
                    out_chars.append("''")
                    continue
            elif i + 2 < n and src[i + 2] == "'" and src[i + 1] != "\n":
                i += 3
                out_chars.append("''")
                continue
            out_chars.append(ch)
            i += 1
        else:
            out_chars.append(ch)
            i += 1

    cleaned = "".join(out_chars)

    # 2. Remove every `#[cfg(test)]` annotated item (typically `mod tests { ... }` or test fns).
    result_lines: list[tuple[int, str]] = []
    lines = cleaned.splitlines()
    idx = 0
    while idx < len(lines):
        line = lines[idx]
        if re.search(r"#\s*\[\s*cfg\s*\(\s*test\s*\)\s*\]", line):
            # Advance past any sibling attributes, then skip the balanced `{ ... }` or `;` item.
            idx += 1
            brace_depth = 0
            seen_brace = False
            while idx < len(lines):
                cur = lines[idx]
                if not seen_brace:
                    if "{" in cur:
                        seen_brace = True
                        brace_depth += cur.count("{") - cur.count("}")
                        if brace_depth <= 0:
                            idx += 1
                            break
                    elif ";" in cur and not cur.lstrip().startswith("#["):
                        idx += 1
                        break
                else:
                    brace_depth += cur.count("{") - cur.count("}")
                    if brace_depth <= 0:
                        idx += 1
                        break
                idx += 1
            continue
        result_lines.append((idx + 1, line))
        idx += 1
    return result_lines


def _cargo_metadata() -> dict[str, object]:
    out = subprocess.check_output(
        ["cargo", "metadata", "--format-version=1", "--no-deps"],
        cwd=ROOT,
        text=True,
    )
    return json.loads(out)


def test_rust_workspace_forbids_unsafe_code() -> None:
    """Every Rust crate (including standalone `esim-py`) enforces `unsafe_code = "forbid"`."""
    cargo_toml = tomllib.loads((ROOT / "Cargo.toml").read_text())
    assert cargo_toml["workspace"]["lints"]["rust"]["unsafe_code"] == "forbid"
    for manifest in sorted((ROOT / "crates").glob("*/Cargo.toml")):
        doc = tomllib.loads(manifest.read_text())
        if manifest.parent.name == "esim-py":
            lints = doc.get("lints", {})
            assert lints.get("rust", {}).get("unsafe_code") == "forbid", (
                "crates/esim-py/Cargo.toml must set [lints.rust] unsafe_code = 'forbid'"
            )
            lib_rs = (manifest.parent / "src/lib.rs").read_text()
            assert "#![forbid(unsafe_code)]" in lib_rs, (
                "crates/esim-py/src/lib.rs must declare #![forbid(unsafe_code)]"
            )
            continue
        assert doc.get("lints", {}).get("workspace") is True, (
            f"{manifest.relative_to(ROOT)} must inherit workspace lints"
        )


def test_rust_production_code_has_no_unwrap_expect_or_panic() -> None:
    """Production Rust `src/` code across all crates (outside `#[cfg(test)]`) contains zero
    `.unwrap()`, `.expect()`, `panic!()`, `todo!()`, `unimplemented!()`, or `unreachable!()`."""
    violations: list[str] = []
    for rs_file in sorted((ROOT / "crates").glob("*/src/**/*.rs")):
        if rs_file.name.endswith("_tests.rs"):
            # Dedicated `#[cfg(test)]` submodule file (e.g., `ledger_tests.rs`).
            continue
        rel = rs_file.relative_to(ROOT).as_posix()
        for line_no, code in _strip_rust_comments_strings_and_cfg_tests(rs_file.read_text()):
            m = _FORBIDDEN_PROD_RUST_RE.search(code)
            if m:
                violations.append(
                    f"{rel}:{line_no}: forbidden {m.group(0).strip()!r}: {code.strip()}"
                )
    assert not violations, "Forbidden panic/unwrap calls in production Rust src/:\n" + "\n".join(
        violations
    )


def test_rust_crate_dependency_layers_and_no_duplicate_deps() -> None:
    """Workspace crates obey strict layer ordering and never duplicate normal+dev deps."""
    meta = _cargo_metadata()
    packages = meta["packages"]
    assert isinstance(packages, list)
    seen: set[str] = set()
    violations: list[str] = []

    for pkg in packages:
        assert isinstance(pkg, dict)
        name = str(pkg["name"])
        seen.add(name)
        if name not in RUST_LAYERS:
            violations.append(f"unclassified crate {name!r}: add it to RUST_LAYERS")
            continue
        layer = RUST_LAYERS[name]
        normal_deps: set[str] = set()
        dev_deps: set[str] = set()
        for dep in pkg["dependencies"]:
            dname = str(dep["name"])
            kind = dep.get("kind")
            if kind is None:
                normal_deps.add(dname)
            elif kind == "dev":
                dev_deps.add(dname)

        dups = sorted(normal_deps & dev_deps)
        if dups:
            violations.append(
                f"{name}: duplicated in [dependencies] and [dev-dependencies]: {dups}"
            )

        for dname in sorted(normal_deps):
            if not dname.startswith("esim-"):
                continue
            dlayer = RUST_LAYERS.get(dname)
            if dlayer is None:
                violations.append(f"{name} -> unknown internal dep {dname}")
                continue
            if dlayer > layer:
                violations.append(f"layer inversion: {name} (L{layer}) -> {dname} (L{dlayer})")
            elif dlayer == layer and dname not in RUST_SAME_LAYER_ALLOWED.get(name, set()):
                violations.append(f"unapproved same-layer edge: {name} -> {dname} (L{layer})")

    # Also verify standalone `esim-py` has no duplicate deps and only depends on known crates.
    esim_py_doc = tomllib.loads((ROOT / "crates/esim-py/Cargo.toml").read_text())
    py_deps = set(esim_py_doc.get("dependencies", {}))
    py_dev = set(esim_py_doc.get("dev-dependencies", {}))
    if py_deps & py_dev:
        violations.append(f"esim-py: duplicated deps {sorted(py_deps & py_dev)}")
    for dname in sorted(py_deps):
        if dname.startswith("esim-") and dname not in RUST_LAYERS:
            violations.append(f"esim-py -> unknown internal dep {dname}")

    assert seen == set(RUST_LAYERS), f"RUST_LAYERS out of sync: {seen ^ set(RUST_LAYERS)}"
    assert not violations, "\n".join(violations)


def test_python_package_import_boundaries() -> None:
    """Python workspace packages respect explicit acyclic import boundaries."""
    all_pkgs = set(PYTHON_ALLOWED_IMPORTS) | {"esim_py"}
    violations: list[str] = []
    found_pkgs: set[str] = set()

    for pkg_dir in sorted((ROOT / "tools").glob("*/src/*")):
        if not pkg_dir.is_dir() or pkg_dir.name == "__pycache__":
            continue
        pkg = pkg_dir.name
        found_pkgs.add(pkg)
        allowed = PYTHON_ALLOWED_IMPORTS.get(pkg)
        if allowed is None:
            violations.append(f"unclassified Python package {pkg!r}")
            continue
        for py_file in sorted(pkg_dir.rglob("*.py")):
            tree = ast.parse(py_file.read_text(), filename=str(py_file))
            for node in ast.walk(tree):
                imported: list[str] = []
                if isinstance(node, ast.Import):
                    imported = [alias.name.split(".")[0] for alias in node.names]
                elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
                    imported = [node.module.split(".")[0]]
                for top in imported:
                    if top in all_pkgs and top != pkg and top not in allowed:
                        rel = py_file.relative_to(ROOT)
                        violations.append(f"{rel}: forbidden import {pkg} -> {top}")

    assert found_pkgs == set(PYTHON_ALLOWED_IMPORTS)
    assert not violations, "\n".join(violations)


def test_python_has_no_dead_code() -> None:
    """Vulture reports zero unexpected unused symbols across tools/, verification/, and esim-py."""
    v = Vulture()
    v.scavenge(
        [
            str(ROOT / "tools"),
            str(ROOT / "crates/esim-py/tests"),
            str(ROOT / "verification"),
        ]
    )
    unexpected: list[str] = []
    for item in v.get_unused_code(min_confidence=60):
        rel = Path(item.filename).resolve().relative_to(ROOT).as_posix()
        if (rel, item.name) in VULTURE_FRAMEWORK_ALLOWLIST:
            continue
        unexpected.append(
            f"{rel}:{item.first_lineno}: unused {item.typ} {item.name!r} ({item.confidence}%)"
        )
    assert not unexpected, "Dead Python code found:\n" + "\n".join(unexpected)


def test_ui_javascript_syntax_is_valid() -> None:
    """Every browser JS asset under `tools/ui/src/esim_ui/static/` passes `node --check`."""
    node = shutil.which("node")
    if node is None:
        return
    js_files = sorted((ROOT / "tools/ui/src/esim_ui/static").glob("*.js"))
    assert js_files, "expected UI static JS assets"
    for js_file in js_files:
        proc = subprocess.run(
            [node, "--check", str(js_file)],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, f"{js_file.relative_to(ROOT)} syntax error:\n{proc.stderr}"
