# SPDX-License-Identifier: Apache-2.0
"""Single-Source-of-Truth (SSOT) parity test for TX-101 Rev 3.3f.

Closes Rev 3 audit follow-up #1 by verifying that cad/tx101_rev33f_ssot.json,
simulation/tx101_rev33_dropin.xml, software/tx101_so101_dropin.py,
software/tx101_kinematics.py, and docs stay strictly synchronized (< 0.5 mm).

Zero dependencies on private/local paths or external datasets.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

try:
    import mujoco
except ImportError:  # pragma: no cover
    mujoco = None

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "software"))

import tx101_kinematics as K  # noqa: E402
import tx101_so101_dropin as D  # noqa: E402

SSOT_PATH = REPO / "cad" / "tx101_rev33f_ssot.json"
REV33_XML = REPO / "simulation" / "tx101_rev33_dropin.xml"


def _load_ssot() -> dict:
    return json.loads(SSOT_PATH.read_text(encoding="utf-8"))


def test_ssot_internal_consistency_and_honesty_labels():
    s = _load_ssot()
    assert s["spdx_license_identifier"] == "Apache-2.0"
    assert s["status"] == "SIM_SCREENING_ONLY"
    assert s["open_physical_gates"] == "G2-G15"

    km = s["kinematics_mm"]
    expected_reach = km["L1_upper_arm"] + km["L2_forearm"] + km["L_wrist"] + abs(km["Z_pad"])
    assert km["max_reach_mm"] == pytest.approx(expected_reach, abs=0.1)
    assert km["wrist_asym_mm"] == 0.0

    belt = s["upper_belt"]
    loop_mm = 2.0 * km["L1_upper_arm"] + belt["pulley_teeth"] * 3.0
    assert belt["theoretical_loop_mm"] == pytest.approx(loop_mm, abs=0.1)
    assert belt["pitch_mm"] == pytest.approx(belt["teeth"] * 3.0, abs=0.01)
    assert (belt["pitch_mm"] - belt["theoretical_loop_mm"]) / 2.0 == pytest.approx(
        belt["idler_takeup_per_span_mm"], abs=0.1
    )

    tp = s["htd3m_tooth_pitch_deg"]
    assert tp["J1_60T"] == pytest.approx(360.0 / 60.0, abs=1e-6)
    assert tp["J2_72T"] == pytest.approx(360.0 / 72.0, abs=1e-6)
    assert tp["J3_coax_48T"] == pytest.approx(360.0 / 48.0, abs=1e-6)
    assert tp["J3_elbow_24T"] == pytest.approx(360.0 / 24.0, abs=1e-6)
    assert tp["J3_legacy_rc2_36T"] == pytest.approx(360.0 / 36.0, abs=1e-6)
    assert all(v > tp["slip_trip_deg"] for k, v in tp.items() if k.startswith("J"))

    gr = s["gripper_j6_ls"]
    assert gr["pinch_force_total_n"] == pytest.approx(
        gr["pinch_torque_limit_nm"] / gr["j6_slide_m_per_rad"], abs=0.05
    )
    assert gr["pinch_force_per_jaw_n"] == pytest.approx(gr["pinch_force_total_n"] / 2.0, abs=0.05)


def test_ssot_matches_python_sdk_and_kinematics():
    s = _load_ssot()
    gr = s["gripper_j6_ls"]
    assert D.J6_SLIDE_M_PER_RAD == pytest.approx(gr["j6_slide_m_per_rad"], abs=1e-9)
    assert D.JAW_BASE_GAP_MM == pytest.approx(gr["jaw_base_gap_mm"], abs=1e-6)
    assert D.JAW_MAX_SLIDE_M == pytest.approx(gr["jaw_max_slide_m"], abs=1e-9)
    assert D.gripper_rad_to_aperture_mm(0.0) == pytest.approx(gr["aperture_range_mm"][0], abs=1e-6)
    assert D.gripper_rad_to_aperture_mm(1.50) == pytest.approx(gr["aperture_range_mm"][1], abs=1e-6)

    for jn in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"):
        assert D.TX101_TORQUE_LIMITS_NM[jn] == pytest.approx(s["torque_limits_nm"][jn], abs=1e-6)
    assert D.TX101_TORQUE_LIMITS_NM["gripper"] == pytest.approx(
        s["torque_limits_nm"]["gripper_legacy_rev21"], abs=1e-6
    )

    # Kinematics module exact 2/3 coaxial ratio & 72T HTD-3M pitch radius
    assert K.COUPLE_C == pytest.approx(48.0 / 72.0, abs=1e-9)
    r_72t_m = (72.0 * 0.003) / (2.0 * math.pi)
    assert K.R_J2_PULLEY_M == pytest.approx(r_72t_m, abs=5e-5)


@pytest.mark.skipif(mujoco is None, reason="mujoco not installed")
def test_ssot_matches_rev33_mjcf_within_half_mm():
    s = _load_ssot()
    km = s["kinematics_mm"]
    gr = s["gripper_j6_ls"]
    tol_m = km["tolerance_mm"] * 1e-3

    model = mujoco.MjModel.from_xml_path(str(REV33_XML))
    la_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "lower_arm")
    wr_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "wrist")
    gr_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper")
    gf_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "gripperframe")

    assert float(np.linalg.norm(model.body_pos[la_id])) == pytest.approx(km["L1_upper_arm"] * 1e-3, abs=tol_m)
    assert float(np.linalg.norm(model.body_pos[wr_id])) == pytest.approx(km["L2_forearm"] * 1e-3, abs=tol_m)
    assert float(np.linalg.norm(model.body_pos[gr_id])) == pytest.approx(km["L_wrist"] * 1e-3, abs=tol_m)
    assert float(model.site_pos[gf_id, 2]) == pytest.approx(km["gripperframe_z"] * 1e-3, abs=tol_m)

    # Check both pads' Z_pad, friction, and condim
    for pad_name in ("finger_pad_fixed", "finger_pad_moving"):
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, pad_name)
        body_z = float(model.body_pos[model.geom_bodyid[gid], 2])
        pad_z_mm = (body_z + float(model.geom_pos[gid, 2])) * 1000.0
        assert pad_z_mm == pytest.approx(km["Z_pad"], abs=km["tolerance_mm"])
        assert float(model.geom_friction[gid, 0]) == pytest.approx(gr["pad_mu"], abs=1e-6)
        assert int(model.geom_condim[gid]) == int(gr["pad_condim"])

    # Check parallel-jaw equality polycoef linear coupling
    for eq_i in range(model.neq):
        assert float(model.eq_data[eq_i, 1]) == pytest.approx(gr["j6_slide_m_per_rad"], abs=1e-6)

    # Check all 6 actuator torque ceilings
    for jn in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"):
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jn)
        assert float(model.actuator_forcerange[aid, 1]) == pytest.approx(s["torque_limits_nm"][jn], abs=1e-3)
    aid_g = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "gripper")
    assert float(model.actuator_forcerange[aid_g, 1]) == pytest.approx(
        s["torque_limits_nm"]["gripper_rev33f"], abs=1e-3
    )


def test_ssot_key_values_reflected_in_docs():
    s = _load_ssot()
    audit_md = (REPO / "docs" / "rev3_simplification_and_audit.md").read_text(encoding="utf-8")
    dropin_md = (REPO / "docs" / "so101_dropin_sim_report.md").read_text(encoding="utf-8")
    belt_code = s["upper_belt"]["designation"]
    assert belt_code in audit_md and belt_code in dropin_md
    assert "tx101_rev33f_ssot.json" in audit_md
    assert "26 / 35" in dropin_md and "22 / 35" in dropin_md
    assert "10.7 N/jaw" in dropin_md


def test_rc2_models_match_rev33f_ssot():
    """Assert all 12 promoted RC2 XML models match Rev 3.3f SSOT link lengths."""
    import xml.etree.ElementTree as ET

    s = _load_ssot()
    km = s["kinematics_mm"]
    l1_exp = km["L1_upper_arm"] * 1e-3
    l2_exp = km["L2_forearm"] * 1e-3
    lw_exp = km["L_wrist"] * 1e-3
    xmls = sorted((REPO / "simulation").glob("model_*.xml"))
    assert len(xmls) == 12
    for fp in xmls:
        root = ET.parse(fp).getroot()
        pos_map = {
            b.get("name"): [float(v) for v in b.get("pos", "0 0 0").split()]
            for b in root.iter("body")
        }
        assert pos_map["forearm"][0] == pytest.approx(l1_exp, abs=1e-4), fp.name
        assert pos_map["wrist"][0] == pytest.approx(l2_exp, abs=1e-4), fp.name
        assert pos_map["gripper"][0] == pytest.approx(lw_exp, abs=1e-4), fp.name
