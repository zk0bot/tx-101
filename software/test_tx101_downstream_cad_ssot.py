# SPDX-License-Identifier: Apache-2.0
"""Regression guards preventing silent SSOT drift in downstream G6 CAD scripts.

Pure-Python static/JSON checks (zero OpenCASCADE build time during pytest).
"""
from __future__ import annotations

import json
import re
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
CAD_DIR = REPO_ROOT / "cad"


def _read(name: str) -> str:
    return (CAD_DIR / name).read_text(encoding="utf-8")


def test_epdm_bumpers_use_ssot_bore_z_and_l1_and_symmetric_cheek() -> None:
    src = _read("tx101_epdm_bumpers.py")
    assert not re.search(r"\b75\.8\b|\b78\.6\b", src), "Stale hardcoded Z literals found in tx101_epdm_bumpers.py"
    assert not re.search(r"\b150\.0\b|\b249\.0\b", src), "Stale legacy L1=116 forearm guard X literals found"
    assert 'Pos(0.0, y_side + t_pl, 59.0 + t_pl)' in src
    assert 'y_side + t_pl / 2.0, tur_top_z' in src
    assert '14.0 + G6_PARAMS["L1_upper_mm"] + 20.0' in src
    assert 'bore_z = 59.0 + t_pl + 30.0' in src


def test_base_deflector_skirt_uses_ssot_bore_z_and_symmetric_cheek() -> None:
    src = _read("tx101_base_deflector_skirt.py")
    assert not re.search(r"\b75\.8\b|\b78\.6\b", src), "Stale hardcoded Z literals found in tx101_base_deflector_skirt.py"
    assert 'bore_z = 59.0 + G6_PARAMS["t_6061_plate_mm"] + 30.0' in src
    assert 'Pos(0.0, y_side + t_pl, 59.0 + t_pl)' in src


def test_pivot_dust_boots_gap_and_symmetric_cheek_and_q3_zero_pose() -> None:
    src = _read("tx101_pivot_dust_boots.py")
    assert 'J2_GAP_MM = G6_PARAMS["turret_side_y_mm"] - G6_PARAMS["upper_web_mm"] / 2.0' in src
    assert 'Pos(0.0, cheek_y + t_base, t_base + 59.0)' in src
    assert 'Rot(0.0, -30.0, 0.0)' not in src
    assert 'Pos(j3_x, 0.0, j2_z - fore_bore_z)' in src

    g6_src = _read("tx101_rc2_g6_proto.py")
    m_y = re.search(r'"turret_side_y_mm"\s*:\s*([0-9.]+)', g6_src)
    m_w = re.search(r'"upper_web_mm"\s*:\s*([0-9.]+)', g6_src)
    assert m_y and m_w
    assert float(m_y.group(1)) - float(m_w.group(1)) / 2.0 == 10.0


def test_cnc_bearing_hubs_places_cheek_and_j2_hub_on_symmetric_outer_face() -> None:
    src = _read("tx101_cnc_bearing_hubs.py")
    assert 'cheek_y = G6_PARAMS["turret_side_y_mm"] + t_base' in src
    assert 'Pos(0.0, cheek_y, t_base + cheek_h / 2.0)' in src
    assert 'Pos(14.0, cheek_y, t_base + cheek_h / 2.0 + 30.0)' in src


def test_g6_outer_flanges_provide_positive_telescoping_z_clearance() -> None:
    g6_src = _read("tx101_rc2_g6_proto.py")
    ssot = json.loads((CAD_DIR / "tx101_rev33f_ssot.json").read_text(encoding="utf-8"))
    t_sh = float(re.search(r'"t_5052_sheet_mm"\s*:\s*([0-9.]+)', g6_src).group(1))
    u_fl = float(re.search(r'"upper_flange_mm"\s*:\s*([0-9.]+)', g6_src).group(1))
    f_fl = float(re.search(r'"fore_flange_mm"\s*:\s*([0-9.]+)', g6_src).group(1))
    c_fl = float(re.search(r'"j4_clevis_flange_mm"\s*:\s*([0-9.]+)', g6_src).group(1))

    # Inner floor of outer U-channel relative to bore must sit strictly below forearm outer bottom
    assert (u_fl * 0.56 - t_sh) - (f_fl * 0.56) > 0.5
    assert (c_fl * 0.56 - t_sh) - (f_fl * 0.56) > 0.5
    assert float(ssot["kinematics_mm"]["L1_upper_arm"]) == 140.0
    assert float(ssot["kinematics_mm"]["L2_forearm"]) == 155.0
