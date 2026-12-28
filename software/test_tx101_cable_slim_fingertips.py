#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for TX-101 optional 1.2 x 6.4 mm 304 SS cable-clip slim fingertips."""
from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
CAD_FILE = REPO_ROOT / "cad" / "tx101_cable_slim_fingertips.py"
CHESS_FILE = REPO_ROOT / "cad" / "tx101_slim_chess_fingertips.py"

HAS_B123D = importlib.util.find_spec("build123d") is not None


def _load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.skipif(not HAS_B123D, reason="build123d not installed")
def test_mount_parity_with_slim_chess_fingertips():
    cable = _load_module(CAD_FILE, "tx101_cable_slim_fingertips")
    chess = _load_module(CHESS_FILE, "tx101_slim_chess_fingertips")
    assert cable.CABLE_SLIM_PARAMS["distal_hole_xs_mm"] == chess.SLIM_TIP_PARAMS["distal_hole_xs_mm"] == (88.0, 108.0)
    assert cable.CABLE_SLIM_PARAMS["hole_spacing_mm"] == chess.SLIM_TIP_PARAMS["hole_spacing_mm"] == 20.0
    assert cable.CABLE_SLIM_PARAMS["m3_clearance_r_mm"] == chess.SLIM_TIP_PARAMS["m3_clearance_r_mm"] == 1.65


@pytest.mark.skipif(not HAS_B123D, reason="build123d not installed")
def test_clip_slot_clearances_and_304ss_deflection():
    cable = _load_module(CAD_FILE, "tx101_cable_slim_fingertips")
    c = cable.compute_cable_clip_clearance(pinch_load_n=5.0)
    # Closed press width (0.6 + 2*1.2 = 3.0 mm) clears 8.0 mm slot by +5.0 mm
    assert c["closed_press_width_mm"] == pytest.approx(3.0)
    assert c["closed_press_margin_mm"] == pytest.approx(5.0)
    # Side-pinch stack (5.0 + 2*1.2 = 7.4 mm) clears 8.0 mm slot by +0.6 mm
    assert c["side_pinch_stack_mm"] == pytest.approx(7.4)
    assert c["side_pinch_margin_mm"] == pytest.approx(0.6)
    # Conservative constant-width 6.4 x 0.9 mm 304 SS cantilever @ 5 N: check deflection & stress
    assert 0.0 < c["tip_deflection_30mm_const_w_mm"] < 1.0
    assert c["root_stress_30mm_const_w_mpa"] < c["yield_304ss_mpa"]
    assert c["stress_fos_conservative"] > 1.0


@pytest.mark.skipif(not HAS_B123D, reason="build123d not installed")
def test_step_export_valid_watertight_solid(tmp_path: Path):
    from build123d import export_step

    cable = _load_module(CAD_FILE, "tx101_cable_slim_fingertips")
    part = cable.build_cable_slim_fingertip()
    assert part.is_valid
    assert len(part.solids()) == 1
    assert part.volume > 500.0  # ~800+ mm^3 flat 0.9 mm 304 SS blade
    out = tmp_path / "tx101_cable_slim_fingertip.step"
    export_step(part, str(out))
    assert out.exists() and out.stat().st_size > 1000
