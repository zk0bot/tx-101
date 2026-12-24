# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the one-command TX-101 guest verifier."""
from __future__ import annotations

from pathlib import Path

from verify_tx101_branch import (
    check_binary_bloat,
    check_markdown_links,
    check_offline_tools,
    check_public_hygiene,
    check_spdx_headers,
    run_all_checks,
)

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_repo_passes_all_fast_guest_checks():
    rep = run_all_checks(REPO_ROOT, with_pytest=False)
    assert rep["all_passed"] is True, rep
    assert rep["passed_checks"] == rep["total_checks"] == 6


def test_verifier_catches_cdn_url_broken_link_missing_spdx_and_blob(tmp_path: Path):
    (tmp_path / "tools" / "bad").mkdir(parents=True)
    (tmp_path / "tools" / "bad" / "index.html").write_text(
        "<script src='https" + "://cdn.example.invalid/x.js'></script>",
        encoding="utf-8",
    )
    (tmp_path / "docs").mkdir()
    (tmp_path / "docs" / "guide.md").write_text("[oops](missing.md)\n", encoding="utf-8")
    (tmp_path / "software").mkdir()
    (tmp_path / "software" / "mod.py").write_text("x = 1\n", encoding="utf-8")
    (tmp_path / "cad").mkdir()
    (tmp_path / "cad" / "leak.step").write_text("ISO-10303-21;\n", encoding="utf-8")
    (tmp_path / "docs" / "bad_path.txt").write_text("/" + "home" + "/alice/secret\n", encoding="utf-8")

    assert check_offline_tools(tmp_path).passed is False
    assert check_markdown_links(tmp_path).passed is False
    assert check_spdx_headers(tmp_path).passed is False
    assert check_binary_bloat(tmp_path).passed is False
    assert check_public_hygiene(tmp_path).passed is False
