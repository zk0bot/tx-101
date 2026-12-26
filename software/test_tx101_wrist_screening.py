# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G13 wrist/gripper (J4-J6) screening & MuJoCo 4.2.0 parity."""
from __future__ import annotations

import math
from pathlib import Path

import pytest

from tx101_wrist_screening import (
    BOM_J4_FULL_DRESS_ANCHOR_NM,
    CONFIG_G11_FTO_FULL_DRESS,
    CONFIG_XML_BASELINE,
    XML_J4_TORQUE_CAP_NM,
    evaluate_j6_force_band,
    j4_gravity_torque_nm,
    j5_roll_gravity_torque_nm,
    run_wrist_screening,
    sweep_j4_driver_thermal,
)


def test_analytic_j4_j5_match_mujoco_420_exact():
    mujoco = pytest.importorskip("mujoco")
    xml_path = Path(__file__).resolve().parent.parent / "simulation" / "model_A_mu1p2_tilt12.xml"
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    for name in ("j1", "j2", "j3", "j4", "j5", "j6a", "j6b"):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[jid]] = 0.0
    mujoco.mj_forward(model, data)

    j4_v = int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j4")])
    j5_v = int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j5")])
    j5_q = int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j5")])

    tau_j4_mj = abs(float(data.qfrc_bias[j4_v]))
    tau_j4_py = j4_gravity_torque_nm(CONFIG_XML_BASELINE, payload_kg=0.0, world_pitch_rad=0.0)
    assert math.isclose(tau_j4_py, tau_j4_mj, rel_tol=1e-6, abs_tol=1e-6)

    data.qpos[j5_q] = math.pi / 2.0
    mujoco.mj_forward(model, data)
    tau_j5_mj = abs(float(data.qfrc_bias[j5_v]))
    tau_j5_py = j5_roll_gravity_torque_nm(CONFIG_XML_BASELINE, roll_rad=math.pi / 2.0)
    assert math.isclose(tau_j5_py, tau_j5_mj, rel_tol=1e-6, abs_tol=1e-6)


def test_g11_fto_mass_delta_exceeds_bom_anchor_but_clears_xml_cap():
    rep = run_wrist_screening()
    j4 = rep["j4_nm"]
    assert j4["g11_fto_mass_penalty_nm"] > 0.035
    assert j4["g11_fto_0p5kg_static"] > BOM_J4_FULL_DRESS_ANCHOR_NM
    assert j4["g11_fto_0p5kg_0p5g_lift"] < XML_J4_TORQUE_CAP_NM
    assert 0.60 < j4["fto_lift_margin_nm"] < 0.66
    # Horizontal pitch (0 deg) is strictly the worst case across -95..+120 deg
    sweep = j4["world_pitch_static_sweep_nm"]
    assert sweep["+0deg"] == max(sweep.values())


def test_j6_dual_force_band_and_dynamic_range():
    band = evaluate_j6_force_band()
    assert math.isclose(band.clean_pad_force_n, 4.5984, abs_tol=0.002)
    assert math.isclose(band.dusty_pad_force_n, 11.0363, abs_tol=0.005)
    assert band.dynamic_range_ratio > 5.0
    assert band.within_xml_cap is True


def test_j4_drv8873_thermal_headroom_passes_all_nominal_points():
    pts_1a = sweep_j4_driver_thermal(i_hold_peak_a=1.0)
    assert len(pts_1a) == 16
    assert all(p.passes_125c for p in pts_1a)
    # 2.5 A continuous hold at 55 C / 35 C/W still stays below 125 C (~104.2 C)
    pts_2p5a = sweep_j4_driver_thermal(i_hold_peak_a=2.5, ambients_c=(55.0,), r_theta_values_c_w=(35.0,), duties=(1.0,))
    assert len(pts_2p5a) == 1
    assert pts_2p5a[0].drv8873_tj_c < 125.0
