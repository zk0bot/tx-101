# SPDX-License-Identifier: Apache-2.0
"""Tests for G13/G12 total arm mass & static horizontal-torque rollup."""
from __future__ import annotations

import math
from pathlib import Path

import pytest

from tx101_mass_rollup import (
    PAYLOAD_NOMINAL_KG,
    build_mass_rollup_report,
    link_mass_rollup,
    static_horizontal_torques_nm,
)
from tx101_wrist_screening import (
    FINGER_G11_FTO_MASS_KG,
    WRIST_CAM_CRADLE_MASS_KG,
    WristConfig,
    j4_gravity_torque_nm,
)


def test_mujoco_qfrc_bias_exact_parity_at_horizontal_zero() -> None:
    mujoco = pytest.importorskip("mujoco")
    xml_path = Path(__file__).resolve().parents[1] / "simulation" / "model_A_mu1p2_tilt12.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    data.qpos[:] = 0.0
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)

    calc = static_horizontal_torques_nm(full_dress=False, payload_kg=0.0)
    for jname, expected in (("j2", calc.tau_j2_nm), ("j3", calc.tau_j3_nm), ("j4", calc.tau_j4_nm)):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        dof = model.jnt_dofadr[jid]
        actual = abs(float(data.qfrc_bias[dof]))
        assert math.isclose(expected, actual, abs_tol=1e-5), f"{jname}: {expected} vs {actual}"


def test_link_deltas_and_structural_headroom() -> None:
    r = link_mass_rollup()
    by_link = {x["link"]: x for x in r["links"]}
    assert math.isclose(by_link["upper_arm"]["additive_upgrade_mass_g"], 73.36, abs_tol=0.01)
    assert math.isclose(by_link["forearm"]["additive_upgrade_mass_g"], 26.63, abs_tol=0.01)
    assert math.isclose(by_link["wrist"]["additive_upgrade_mass_g"], 6.70, abs_tol=0.01)
    assert math.isclose(by_link["gripper"]["additive_upgrade_mass_g"], 27.46, abs_tol=0.01)
    assert math.isclose(r["moving_j2_to_j6_delta_g"], 134.15, abs_tol=0.02)
    assert math.isclose(r["stationary_accessories_g"], 336.8, abs_tol=0.1)
    assert math.isclose(r["commissioning_tool_removed_before_run_g"], 35.93, abs_tol=0.01)

    for link in r["links"]:
        assert link["actuator_and_misc_headroom_g"] > 0.0, f"{link['link']} exceeded baseline XML mass!"


def test_full_dress_static_torques_and_wrist_screening_parity() -> None:
    base_500 = static_horizontal_torques_nm(full_dress=False, payload_kg=PAYLOAD_NOMINAL_KG)
    full_500 = static_horizontal_torques_nm(full_dress=True, payload_kg=PAYLOAD_NOMINAL_KG)

    assert full_500.tau_j2_nm > base_500.tau_j2_nm
    assert full_500.tau_j3_nm > base_500.tau_j3_nm
    assert full_500.tau_j4_nm > base_500.tau_j4_nm
    assert full_500.within_branch_a_cont is True
    assert full_500.within_branch_a_clamp is True
    assert full_500.within_j4_cap is True

    # Cross-check against tx101_wrist_screening.py (diff = 6.70 g wrist EPDM guards -> ~0.00266 N·m)
    cfg = WristConfig(
        name="g11_fto_with_cradle",
        finger_mass_each_kg=FINGER_G11_FTO_MASS_KG,
        wrist_cam_cradle_mass_kg=WRIST_CAM_CRADLE_MASS_KG,
    )
    ws_full_500 = j4_gravity_torque_nm(cfg, payload_kg=PAYLOAD_NOMINAL_KG)
    assert 0.0 < (full_500.tau_j4_nm - ws_full_500) < 0.005


def test_report_schema() -> None:
    rep = build_mass_rollup_report()
    assert rep["status"] == "SIM_SCREENING_ONLY"
    assert len(rep["static_horizontal_torques"]) == 4
