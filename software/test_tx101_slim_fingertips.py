# SPDX-License-Identifier: Apache-2.0
"""Tests for optional bolt-on 12 mm slim chess fingertip adapter."""
from __future__ import annotations

import sys
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent.parent / "cad"
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

from tx101_slim_chess_fingertips import SLIM_TIP_PARAMS, compute_chess_clearance  # noqa: E402


def test_slim_tip_hole_spacing_matches_g11_fto():
    assert SLIM_TIP_PARAMS["distal_hole_xs_mm"] == (88.0, 108.0)
    assert SLIM_TIP_PARAMS["hole_spacing_mm"] == 20.0
    assert SLIM_TIP_PARAMS["tip_w_mm"] == 12.0


def test_chess_7p5in_positive_clearance_both_modes():
    c = compute_chess_clearance(square_mm=23.8, collar_mm=16.0)
    assert c["ortho_margin_mm"] >= 2.0
    assert c["diag45_margin_mm"] >= 11.0
