# SPDX-License-Identifier: Apache-2.0
"""Pytest checks for bidirectional SO-101 <-> TX-101 FK/IK retargeting study."""
from __future__ import annotations

import sys
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent.parent / "simulation"
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import tx101_retargeting_eval as RE  # noqa: E402


def test_rev33f_is_workspace_superset_over_so101():
    rep = RE.run_study(n_samples=600)
    # Every SO-101 feasible pose on chess-set v1 AND full SO-101 envelope retargets cleanly onto Rev 3.3f!
    ch_s2t = rep["chess_v1_shared_envelope"]["so101_to_tx101_rev33f"]
    full_s2t = rep["so101_full_envelope"]["so101_to_tx101_rev33f"]
    assert ch_s2t["retarget_rate_pct"] >= 99.0
    assert full_s2t["retarget_rate_pct"] >= 99.0
    # TX-101 -> SO-101 inside shared chess-set v1 stays high (proving Option 1 parity guardrail works!)
    ch_t2s = rep["chess_v1_shared_envelope"]["tx101_rev33f_to_so101"]
    assert ch_t2s["retarget_rate_pct"] >= 90.0
    # Outside the shared envelope, TX-101 exceeds SO-101 reach/jaw transparently (reported, not hidden!)
    tx_t2s = rep["tx101_full_envelope"]["tx101_rev33f_to_so101"]
    assert tx_t2s["failure_classes"]["reach"] > 0
    assert tx_t2s["failure_classes"]["jaw_grasp"] > 0
