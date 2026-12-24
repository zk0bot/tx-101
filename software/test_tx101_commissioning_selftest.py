# SPDX-License-Identifier: Apache-2.0
"""Unit test for TX-101 first-power-on commissioning self-test CLI."""
from __future__ import annotations

from tx101_commissioning_selftest import main, run_commissioning_selftest


def test_commissioning_selftest_all_10_checks_pass():
    rep = run_commissioning_selftest()
    assert rep["all_passed"] is True
    assert rep["total_checks"] == 10
    assert rep["passed_checks"] == 10
    assert rep["elapsed_ms"] >= 0.0
    assert main() == 0
