#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One-command zero-friction guest contributor verifier for TX-101.

Pure Python stdlib (zero third-party runtime deps). Gives visiting contributors
and CI a single fast command auditing:
  1. Offline HTML tools: zero external HTTP(S) / CDN URLs.
  2. Relative Markdown links: 100% resolve inside docs/, tools/, software/, cad/.
  3. Permissive license hygiene (G0-IP): SPDX-License-Identifier: Apache-2.0 on all
     Python sources under software/ and cad/.
  4. Zero binary CAD blobs committed under cad/, software/, docs/, tools/.
  5. Public-hygiene scan: zero prohibited trademark token or local user-home paths.
  6. Commissioning self-test: 10/10 safety/hardware-contract checks in-process.
  7. Optional `--with-pytest`: runs `pytest -q software/`.

Usage:
    python software/verify_tx101_branch.py
    python software/verify_tx101_branch.py --with-pytest --json
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from tx101_commissioning_selftest import run_commissioning_selftest  # noqa: E402

BINARY_CAD_SUFFIXES: frozenset[str] = frozenset(
    {".step", ".stp", ".stl", ".3mf", ".dxf", ".blend", ".fbx", ".usd", ".usdz", ".pdf"}
)
SCANNED_DIRS: tuple[str, ...] = ("cad", "software", "docs", "tools")
SPDX_TOKEN = "SPDX-License-Identifier: Apache-2.0"

# Assemble hygiene regex dynamically so this file stays self-scan clean.
_BANNED_TM = r"\b" + "F" + "S" + "D" + r"\b"
_HOME_POSIX = "/" + "home" + "/"
_HOME_MAC = "/" + "Users" + "/"
_HOME_WIN = "C:\\" + "Users" + "\\"
HYGIENE_RE = re.compile(
    f"{_BANNED_TM}|{re.escape(_HOME_POSIX)}|{re.escape(_HOME_MAC)}|{re.escape(_HOME_WIN)}"
)
EXT_URL_RE = re.compile(r"https?://|//cdn\.", flags=re.IGNORECASE)
MD_LINK_RE = re.compile(r"\[[^\]]+\]\(([^)#]+)(?:#[^)]*)?\)")


@dataclass(frozen=True)
class CheckResult:
    name: str
    passed: bool
    summary: str
    details: list[str]


def check_offline_tools(repo_root: Path) -> CheckResult:
    tools = sorted((repo_root / "tools").glob("*/index.html"))
    if not tools:
        return CheckResult("offline_tools_zero_cdn", False, "No tools/*/index.html found", [])
    bad: list[str] = []
    for tool in tools:
        txt = tool.read_text(encoding="utf-8")
        hits = EXT_URL_RE.findall(txt)
        if hits:
            bad.append(f"{tool.relative_to(repo_root)}: {hits[:3]}")
    return CheckResult(
        "offline_tools_zero_cdn",
        len(bad) == 0,
        f"{len(tools) - len(bad)}/{len(tools)} offline HTML tools zero-CDN",
        bad,
    )


def check_markdown_links(repo_root: Path) -> CheckResult:
    md_files: list[Path] = []
    docs_dir = repo_root / "docs"
    if docs_dir.is_dir():
        md_files.extend(sorted(docs_dir.glob("*.md")))
    for rel in ("tools/README.md", "software/README.md", "cad/README.md"):
        p = repo_root / rel
        if p.is_file():
            md_files.append(p)
    checked = 0
    broken: list[str] = []
    for f in md_files:
        txt = f.read_text(encoding="utf-8")
        for m in MD_LINK_RE.finditer(txt):
            link = m.group(1).strip()
            if not link or link.startswith(("http://", "https://", "mailto:", "#")):
                continue
            target = (f.parent / link).resolve()
            checked += 1
            if not target.exists():
                broken.append(f"{f.relative_to(repo_root)} -> {link}")
    return CheckResult(
        "markdown_relative_links",
        len(broken) == 0,
        f"{checked - len(broken)}/{checked} relative links across {len(md_files)} files",
        broken,
    )


def check_spdx_headers(repo_root: Path) -> CheckResult:
    py_files: list[Path] = []
    for sub in ("cad", "software"):
        d = repo_root / sub
        if d.is_dir():
            py_files.extend(sorted(d.glob("*.py")))
    missing: list[str] = []
    for p in py_files:
        head = "\n".join(p.read_text(encoding="utf-8").splitlines()[:5])
        if SPDX_TOKEN not in head:
            missing.append(str(p.relative_to(repo_root)))
    return CheckResult(
        "spdx_apache2_headers",
        len(missing) == 0,
        f"{len(py_files) - len(missing)}/{len(py_files)} Python files carry Apache-2.0 SPDX",
        missing,
    )


def check_binary_bloat(repo_root: Path) -> CheckResult:
    found: list[str] = []
    for sub in SCANNED_DIRS:
        d = repo_root / sub
        if not d.is_dir():
            continue
        for p in sorted(d.rglob("*")):
            if p.is_file() and p.suffix.lower() in BINARY_CAD_SUFFIXES:
                found.append(str(p.relative_to(repo_root)))
    return CheckResult(
        "zero_binary_cad_blobs",
        len(found) == 0,
        f"{len(found)} binary CAD/PDF blobs found",
        found,
    )


def check_public_hygiene(repo_root: Path) -> CheckResult:
    hits: list[str] = []
    text_suffixes = {".py", ".md", ".html", ".json", ".txt"}
    for sub in SCANNED_DIRS:
        d = repo_root / sub
        if not d.is_dir():
            continue
        for p in sorted(d.rglob("*")):
            if not p.is_file() or p.suffix.lower() not in text_suffixes:
                continue
            if "__pycache__" in p.parts or ".pytest_cache" in p.parts:
                continue
            for lineno, line in enumerate(p.read_text(encoding="utf-8", errors="ignore").splitlines(), 1):
                if HYGIENE_RE.search(line):
                    hits.append(f"{p.relative_to(repo_root)}:{lineno}")
    return CheckResult(
        "public_hygiene_scan",
        len(hits) == 0,
        f"{len(hits)} prohibited trademark/path hits",
        hits[:20],
    )


def check_commissioning_selftest() -> CheckResult:
    rep = run_commissioning_selftest()
    ok = bool(rep.get("all_passed"))
    n_tot = int(rep.get("total_checks", 0))
    n_pass = int(rep.get("passed_checks", 0))
    failed = [c["name"] for c in rep.get("checks", []) if not c.get("passed")]
    return CheckResult(
        "commissioning_selftest",
        ok,
        f"{n_pass}/{n_tot} commissioning checks in {rep.get('elapsed_ms', 0.0)} ms",
        failed,
    )


def check_pytest(repo_root: Path) -> CheckResult:
    proc = subprocess.run(
        [sys.executable, "-m", "pytest", "-q", "software/"],
        cwd=str(repo_root),
        capture_output=True,
        text=True,
        check=False,
    )
    tail = (proc.stdout.strip().splitlines() or proc.stderr.strip().splitlines() or [""])[-1]
    return CheckResult(
        "pytest_software",
        proc.returncode == 0,
        tail or f"exit {proc.returncode}",
        [] if proc.returncode == 0 else [proc.stdout[-400:], proc.stderr[-400:]],
    )


def run_all_checks(repo_root: Path, *, with_pytest: bool = False) -> dict:
    t0 = time.perf_counter()
    results = [
        check_offline_tools(repo_root),
        check_markdown_links(repo_root),
        check_spdx_headers(repo_root),
        check_binary_bloat(repo_root),
        check_public_hygiene(repo_root),
        check_commissioning_selftest(),
    ]
    if with_pytest:
        results.append(check_pytest(repo_root))
    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 1)
    n_pass = sum(1 for r in results if r.passed)
    return {
        "status": "SIM_SCREENING_ONLY",
        "all_passed": n_pass == len(results),
        "passed_checks": n_pass,
        "total_checks": len(results),
        "elapsed_ms": elapsed_ms,
        "checks": [asdict(r) for r in results],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="One-command TX-101 guest verification CLI.")
    parser.add_argument("--root", type=Path, default=_THIS_DIR.parent, help="Repository root path")
    parser.add_argument("--with-pytest", action="store_true", help="Also run `pytest -q software/`")
    parser.add_argument("--json", action="store_true", help="Emit JSON report")
    args = parser.parse_args(argv)

    rep = run_all_checks(args.root.resolve(), with_pytest=args.with_pytest)
    if args.json:
        print(json.dumps(rep, indent=2))
    else:
        print(f"TX-101 Guest Verifier — {rep['passed_checks']}/{rep['total_checks']} PASS ({rep['elapsed_ms']} ms)")
        for c in rep["checks"]:
            tag = "PASS" if c["passed"] else "FAIL"
            print(f"  [{tag}] {c['name']}: {c['summary']}")
            for d in c["details"]:
                print(f"         - {d}")
    return 0 if rep["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
