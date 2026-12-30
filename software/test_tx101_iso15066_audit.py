# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G9 ISO/TS 15066 operational-space effective mass audit."""
from __future__ import annotations

import pytest

from tx101_iso15066_audit import (
    COLLAB_OMEGA_RAD_S,
    FAST_OMEGA_RAD_S,
    run_full_g9_audit,
)


def test_g9_collab_passes_chest_and_hand_with_epdm_aeff():
    pytest.importorskip("mujoco")
    rep = run_full_g9_audit()
    assert rep["fto_collab_all_pass"] is True
    assert rep["fto_collab_worst_chest_n"] < 100.0
    assert rep["fto_collab_worst_hand_n"] < 150.0


def test_g9_fto_increases_m_eff_and_fast_mode_approaches_ceiling():
    pytest.importorskip("mujoco")
    rep = run_full_g9_audit()
    base_ext = next(r for r in rep["baseline"] if r["pose"] == "full_extend" and r["omega_rad_s"] == COLLAB_OMEGA_RAD_S)
    fto_ext = next(r for r in rep["g11_fto_full_dress"] if r["pose"] == "full_extend" and r["omega_rad_s"] == COLLAB_OMEGA_RAD_S)
    fto_fast_ext = next(r for r in rep["g11_fto_full_dress"] if r["pose"] == "full_extend" and r["omega_rad_s"] == FAST_OMEGA_RAD_S)

    assert fto_ext["m_eff_tangent_kg"] > base_ext["m_eff_tangent_kg"]
    assert fto_fast_ext["chest_force_n"] > 3.0 * fto_ext["chest_force_n"]
    # High-speed unpadded hand impact exceeds 280 N -> justifies locking SUPERVISED_FAST behind G9 bench gate
    assert rep["fto_fast_worst_hand_n"] > 280.0
