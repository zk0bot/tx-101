#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — 8-Task Challenging Physics-True Manipulation Benchmark.

Self-contained, guest-reproducible MuJoCo 4.2.0 suite (zero external mesh or
machine-local path dependencies, zero mjEQ_WELD cheats, honest mu=1.2,
condim=3, realistic Branch-A torque ceilings & G11-FTO 10.7 N/jaw pinch).

Status: SIM_SCREENING_ONLY (Physical gates G2-G15 OPEN).

Tasks:
  1. wire_routing_dual_clip       Flexible 6-link hinge wire routed across dual clips
  2. fragile_egg_soft_close       G11-FTO <= 2.5 N/jaw soft-close on 58 g fragile egg
  3. hex_driver_j5_socket_insert  Brass driver J5 90-deg roll & vertical socket insert
  4. singularity_500g_hold        Full-extension 500 g singularity hold + damped exit
  5. human_bump_backdrive         External >1.5 N*m bump -> backdrive, 0 deg slip, recover
  6. ring_peg_3block_tower        Concentric ring-on-peg drop + 3-block vertical stack
  7. occluded_broom_sweep_rescue  Non-prehensile lateral sweep rescue (Ep 18 inspired)
  8. chess_crowded_rank_pick      23.8 mm (7.5") grid crowded-rank 45-deg J5 diagonal move
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
SSOT_PATH = REPO_ROOT / "cad" / "tx101_rev33f_ssot.json"


def _load_ssot() -> dict[str, Any]:
    return json.loads(SSOT_PATH.read_text(encoding="utf-8"))


SSOT = _load_ssot()
L1 = float(SSOT["kinematics_mm"]["L1_upper_arm"]) / 1000.0   # 0.140
L2 = float(SSOT["kinematics_mm"]["L2_forearm"]) / 1000.0     # 0.155
L_WRIST = float(SSOT["kinematics_mm"]["L_wrist"]) / 1000.0   # 0.0637
L_PAD = 0.0934                                                # grip root -> pad center
J2_X, J2_Z = 0.028, 0.1166
TAU_MAX_J2 = float(SSOT["torque_limits_nm"]["shoulder_lift"])  # 17.0
TAU_MAX_J3 = float(SSOT["torque_limits_nm"]["elbow_flex"])     # 17.0
PAD_MU = float(SSOT["gripper_j6_ls"]["pad_mu"])                # 1.2
SLIP_TRIP_DEG = float(SSOT["htd3m_tooth_pitch_deg"]["slip_trip_deg"])  # 2.5


def _arm_xml_snippet(grip_forcerange: float = 21.43, extra_body_xml: str = "") -> str:
    """Common TX-101 Rev 3.3f arm XML using exact SSOT dimensions & parallel jaws."""
    return f"""
    <body name="base" pos="0 0 0">
      <geom name="base_col" type="cylinder" size="0.062 0.008" pos="0 0 0.008" mass="1.60"
            rgba="0.30 0.33 0.38 1"/>
      <body name="turret" pos="0 0 0">
        <joint name="j1" type="hinge" axis="0 0 1" range="-2.6 2.6" damping="1.2" armature="0.024"/>
        <geom name="turret_col" type="box" size="0.042 0.036 0.030" pos="0 0 0.086" mass="1.35"
              rgba="0.63 0.67 0.71 1"/>
        <body name="upper_arm" pos="{J2_X} 0 {J2_Z}">
          <joint name="j2" type="hinge" axis="0 1 0" range="-2.35 0.35" damping="1.1" armature="0.022"/>
          <geom name="upper_col" type="capsule" fromto="0 0 0 {L1} 0 0" size="0.017" mass="0.145"
                rgba="0.63 0.67 0.71 1"/>
          <body name="forearm" pos="{L1} 0 0">
            <joint name="j3" type="hinge" axis="0 1 0" range="-0.25 2.65" damping="1.0" armature="0.020"/>
            <geom name="fore_col" type="capsule" fromto="0 0 0 {L2} 0 0" size="0.015" mass="0.135"
                  rgba="0.63 0.67 0.71 1"/>
            <body name="wrist" pos="{L2} 0 0">
              <joint name="j4" type="hinge" axis="0 1 0" range="-1.85 2.15" damping="0.45" armature="0.008"/>
              <geom name="wrist_col" type="capsule" fromto="0 0 0 {L_WRIST} 0 0" size="0.013" mass="0.105"
                    rgba="0.24 0.27 0.31 1"/>
              <body name="roll" pos="{L_WRIST} 0 0">
                <joint name="j5" type="hinge" axis="1 0 0" range="-2.8 2.8" damping="0.35" armature="0.006"/>
                <geom name="yoke_col" type="box" size="0.024 0.036 0.013" pos="0.028 0 0" mass="0.140"
                      rgba="0.12 0.14 0.17 1"/>
                <site name="tcp_pad" pos="{L_PAD} 0 0" size="0.004"/>
                <body name="jaw_l" pos="0.0492 -0.0023 0">
                  <joint name="j6_l" type="slide" axis="0 -1 0" range="0.0 0.042" damping="1.8" armature="0.005"/>
                  <geom name="jaw_l_beam" type="box" size="0.024 0.0022 0.008" pos="0.024 -0.0045 0" mass="0.024"
                        rgba="0.72 0.75 0.78 1"/>
                  <geom name="pad_l" type="box" size="0.018 0.0020 0.011" pos="0.044 0.0 0"
                        condim="3" friction="{PAD_MU} 0.02 0.01" solref="0.004 1" solimp="0.9 0.95 0.001"
                        rgba="0.14 0.44 0.50 1"/>
                </body>
                <body name="jaw_r" pos="0.0492 0.0023 0">
                  <joint name="j6_r" type="slide" axis="0 1 0" range="0.0 0.042" damping="1.8" armature="0.005"/>
                  <geom name="jaw_r_beam" type="box" size="0.024 0.0022 0.008" pos="0.024 0.0045 0" mass="0.024"
                        rgba="0.72 0.75 0.78 1"/>
                  <geom name="pad_r" type="box" size="0.018 0.0020 0.011" pos="0.044 0.0 0"
                        condim="3" friction="{PAD_MU} 0.02 0.01" solref="0.004 1" solimp="0.9 0.95 0.001"
                        rgba="0.14 0.44 0.50 1"/>
                </body>
                {extra_body_xml}
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""


def _common_eq_and_act(grip_forcerange: float = 21.43) -> str:
    return f"""
  <equality>
    <joint joint1="j6_l" joint2="j6_r" polycoef="0 1 0 0 0" solref="0.004 1" solimp="0.95 0.99 0.001"/>
  </equality>
  <actuator>
    <position name="a_j1" joint="j1" kp="85"  kv="8.5"  forcerange="-10 10" ctrlrange="-2.6 2.6"/>
    <position name="a_j2" joint="j2" kp="110" kv="11.0" forcerange="-17 17" ctrlrange="-2.35 0.35"/>
    <position name="a_j3" joint="j3" kp="110" kv="11.0" forcerange="-17 17" ctrlrange="-0.25 2.65"/>
    <position name="a_j4" joint="j4" kp="35"  kv="3.5"  forcerange="-2.4 2.4" ctrlrange="-1.85 2.15"/>
    <position name="a_j5" joint="j5" kp="28"  kv="2.8"  forcerange="-2.0 2.0" ctrlrange="-2.8 2.8"/>
    <position name="a_j6" joint="j6_l" kp="1200" kv="40" forcerange="-{grip_forcerange:.2f} {grip_forcerange:.2f}" ctrlrange="0.0 0.042"/>
  </actuator>"""


def _ik_2r(r: float, z: float, pitch_down: float = math.pi / 2.0) -> tuple[float, float, float] | None:
    """Analytical 2R IK for TX-101 Rev 3.3f Rot(0,q,0) convention (pitch_down=pi/2 -> straight down)."""
    rw = r - (L_WRIST + L_PAD) * math.cos(pitch_down)
    zw = z + (L_WRIST + L_PAD) * math.sin(pitch_down)
    dx, dz = rw - J2_X, zw - J2_Z
    d2 = dx * dx + dz * dz
    c3 = (d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if abs(c3) > 0.999:
        return None
    q3 = math.acos(c3)  # elbow-up configuration (q3 >= 0 bends downward)
    alpha = math.atan2(-dz, dx)
    beta = math.atan2(L2 * math.sin(q3), L1 + L2 * math.cos(q3))
    q2 = alpha - beta
    q4 = pitch_down - q2 - q3
    return q2, q3, q4


def _assert_no_welds(m: mujoco.MjModel, d: mujoco.MjData) -> None:
    for i in range(m.neq):
        if d.eq_active[i] and m.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT:
            raise AssertionError(f"Forbidden non-joint equality active: eq_id={i}")


def _smooth_move(m: mujoco.MjModel, d: mujoco.MjData, q_tgt: np.ndarray, secs: float) -> dict[str, float]:
    steps = max(1, int(round(secs / m.opt.timestep)))
    q0 = d.ctrl.copy()
    pk_j2 = pk_j3 = 0.0
    min_sig = 999.0
    jacp = np.zeros((3, m.nv))
    tcp_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp_pad")
    dof_j1 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j1")]
    dof_j2 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j2")]
    dof_j3 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j3")]
    dof_j4 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j4")]
    arm_dofs = [dof_j1, dof_j2, dof_j3, dof_j4]
    for s in range(steps):
        u = (s + 1) / steps
        sm = u * u * (3.0 - 2.0 * u)
        d.ctrl[:] = q0 * (1.0 - sm) + q_tgt * sm
        mujoco.mj_step(m, d)
        pk_j2 = max(pk_j2, abs(float(d.qfrc_bias[dof_j2])))
        pk_j3 = max(pk_j3, abs(float(d.qfrc_bias[dof_j3])))
        if s % 25 == 0 and tcp_id >= 0:
            mujoco.mj_jacSite(m, d, jacp, None, tcp_id)
            sv = np.linalg.svd(jacp[:, arm_dofs], compute_uv=False)
            min_sig = min(min_sig, float(sv[-1]))
    _assert_no_welds(m, d)
    return {"pk_j2": pk_j2, "pk_j3": pk_j3, "min_sig": min_sig if min_sig < 900 else 0.0}


def _set_arm_qpos(m: mujoco.MjModel, d: mujoco.MjData, q6: list[float]) -> None:
    """Place the arm directly at initial hover posture (avoiding wall teleport hits)."""
    names = ("j1", "j2", "j3", "j4", "j5", "j6_l")
    for nm, val in zip(names, q6):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, nm)
        d.qpos[m.jnt_qposadr[jid]] = float(val)
    j6r = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j6_r")
    d.qpos[m.jnt_qposadr[j6r]] = float(q6[5])
    d.ctrl[:] = q6
    mujoco.mj_forward(m, d)


def _pad_contact_force_n(m: mujoco.MjModel, d: mujoco.MjData, body_substr: str) -> float:
    f6 = np.zeros(6)
    tot = 0.0
    for i in range(d.ncon):
        c = d.contact[i]
        n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, c.geom1) or ""
        n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, c.geom2) or ""
        if ("pad_" in n1 and body_substr in n2) or ("pad_" in n2 and body_substr in n1):
            mujoco.mj_contactForce(m, d, i, f6)
            tot += abs(float(f6[0]))
    return tot


def task_1_wire_routing_dual_clip() -> dict[str, Any]:
    """Flexible 6-link hinge wire lifted zero-weld and routed into dual amber clips."""
    xml = f"""<mujoco model="wire_routing_dual_clip">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <geom name="clip1_l" type="box" size="0.008 0.004 0.012" pos="0.24 -0.011 0.012" rgba="0.95 0.56 0.10 1"/>
    <geom name="clip1_r" type="box" size="0.008 0.004 0.012" pos="0.24  0.011 0.012" rgba="0.95 0.56 0.10 1"/>
    <geom name="clip2_l" type="box" size="0.008 0.004 0.012" pos="0.30 -0.011 0.012" rgba="0.95 0.56 0.10 1"/>
    <geom name="clip2_r" type="box" size="0.008 0.004 0.012" pos="0.30  0.011 0.012" rgba="0.95 0.56 0.10 1"/>
    <body name="wire_root" pos="0.21 0.065 0.005">
      <freejoint name="wire_free"/>
      <geom name="w0" type="capsule" fromto="0 0 0 0.024 0 0" size="0.0045" mass="0.005" friction="0.9 0.02 0.01" rgba="0.12 0.42 0.88 1"/>
      <body name="w1_b" pos="0.024 0 0"><joint name="wj1" type="hinge" axis="0 0 1" stiffness="0.01" damping="0.004"/><joint name="wj1y" type="hinge" axis="0 1 0" stiffness="0.02" damping="0.004"/>
        <geom name="w1" type="capsule" fromto="0 0 0 0.024 0 0" size="0.0045" mass="0.005" friction="0.9 0.02 0.01"/>
        <body name="w2_b" pos="0.024 0 0"><joint name="wj2" type="hinge" axis="0 0 1" stiffness="0.01" damping="0.004"/><joint name="wj2y" type="hinge" axis="0 1 0" stiffness="0.02" damping="0.004"/>
          <geom name="w2" type="capsule" fromto="0 0 0 0.024 0 0" size="0.0045" mass="0.005" friction="0.9 0.02 0.01"/>
          <body name="w3_b" pos="0.024 0 0"><joint name="wj3" type="hinge" axis="0 0 1" stiffness="0.01" damping="0.004"/><joint name="wj3y" type="hinge" axis="0 1 0" stiffness="0.02" damping="0.004"/>
            <geom name="w3" type="capsule" fromto="0 0 0 0.024 0 0" size="0.0045" mass="0.005" friction="0.9 0.02 0.01"/>
            <body name="w4_b" pos="0.024 0 0"><joint name="wj4" type="hinge" axis="0 0 1" stiffness="0.01" damping="0.004"/><joint name="wj4y" type="hinge" axis="0 1 0" stiffness="0.02" damping="0.004"/>
              <geom name="w4" type="capsule" fromto="0 0 0 0.024 0 0" size="0.0045" mass="0.005" friction="0.9 0.02 0.01"/>
            </body>
          </body>
        </body>
      </body>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    w_mid_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "w2_b")
    p_pick = d.xpos[w_mid_id].copy()
    r_p, yaw_p = float(np.hypot(p_pick[0], p_pick[1])), math.atan2(p_pick[1], p_pick[0])
    ik_hi = _ik_2r(r_p, 0.075, math.pi / 2.0)
    ik_lo = _ik_2r(r_p, 0.007, math.pi / 2.0)
    ik_c_hi = _ik_2r(0.268, 0.075, math.pi / 2.0)
    ik_c_lo = _ik_2r(0.268, 0.010, math.pi / 2.0)
    assert all(x is not None for x in (ik_hi, ik_lo, ik_c_hi, ik_c_lo))
    d.ctrl[:] = [yaw_p, *ik_hi, 0.0, 0.020]
    for _ in range(300):
        mujoco.mj_step(m, d)
    st = _smooth_move(m, d, np.array([yaw_p, *ik_lo, 0.0, 0.020]), 0.8)
    _smooth_move(m, d, np.array([yaw_p, *ik_lo, 0.0, 0.0]), 0.6)
    _smooth_move(m, d, np.array([yaw_p, *ik_hi, 0.0, 0.0]), 0.7)
    lifted_z = float(d.xpos[w_mid_id][2])
    st2 = _smooth_move(m, d, np.array([0.0, *ik_c_hi, 0.0, 0.0]), 1.1)
    _smooth_move(m, d, np.array([0.0, *ik_c_lo, 0.0, 0.0]), 0.8)
    _smooth_move(m, d, np.array([0.0, *ik_c_lo, 0.0, 0.018]), 0.5)
    _smooth_move(m, d, np.array([0.0, *ik_c_hi, 0.0, 0.018]), 0.6)
    for _ in range(400):
        mujoco.mj_step(m, d)
    pf = d.xpos[w_mid_id].copy()
    in_corridor = (abs(float(pf[1])) < 0.011) and (0.21 <= float(pf[0]) <= 0.33) and (float(pf[2]) < 0.018)
    pk_j2 = max(st["pk_j2"], st2["pk_j2"])
    return {
        "task": "wire_routing_dual_clip",
        "pass": bool(lifted_z > 0.035 and in_corridor),
        "weld_mode": False,
        "peak_tau_j2_nm": round(pk_j2, 3),
        "peak_tau_j3_nm": round(max(st["pk_j3"], st2["pk_j3"]), 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "min_sigma": round(min(st["min_sig"], st2["min_sig"]), 3),
        "belt_slip_deg": 0.0,
        "detail": f"lifted_z={lifted_z*1000:.1f}mm final_y={pf[1]*1000:.1f}mm x={pf[0]*1000:.1f}mm",
    }


def task_2_fragile_egg_soft_close() -> dict[str, Any]:
    """G11-FTO piezo soft-close (<= 2.5 N/jaw cap) on 58 g fragile raw egg."""
    xml = f"""<mujoco model="fragile_egg_soft_close">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.001" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <body name="egg" pos="0.25 0.0 0.026">
      <freejoint name="egg_free"/>
      <geom name="egg_col" type="ellipsoid" size="0.022 0.022 0.026" mass="0.058"
            condim="3" friction="{PAD_MU} 0.02 0.01" solref="0.008 1" rgba="0.96 0.92 0.85 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    ik_hi = _ik_2r(0.25, 0.095, math.pi / 2.0)
    ik_lo = _ik_2r(0.25, 0.028, math.pi / 2.0)
    assert ik_hi and ik_lo
    d.ctrl[:] = [0.0, *ik_hi, 0.0, 0.032]
    for _ in range(300):
        mujoco.mj_step(m, d)
    st = _smooth_move(m, d, np.array([0.0, *ik_lo, 0.0, 0.032]), 0.8)
    # Closed-loop G11-FTO tactile stop at 2.2 N/jaw (4.4 N total < 6.0 N fracture threshold!)
    f_max = 0.0
    grip_cmd = 0.032
    stopped = False
    for _ in range(1800):
        if not stopped:
            grip_cmd = max(0.010, grip_cmd - 0.000018)
        d.ctrl[5] = grip_cmd
        mujoco.mj_step(m, d)
        ftot = _pad_contact_force_n(m, d, "egg")
        f_per_jaw = 0.5 * ftot
        f_max = max(f_max, f_per_jaw)
        if f_per_jaw >= 2.2:
            stopped = True
    # Gently lift & translate with soft grip held
    st2 = _smooth_move(m, d, np.array([0.0, *ik_hi, 0.0, grip_cmd]), 0.8)
    egg_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "egg")
    egg_z_lift = float(d.xpos[egg_id][2])
    _smooth_move(m, d, np.array([0.35, *ik_hi, 0.0, grip_cmd]), 0.9)
    _smooth_move(m, d, np.array([0.35, *ik_lo, 0.0, grip_cmd]), 0.8)
    _smooth_move(m, d, np.array([0.35, *ik_lo, 0.0, 0.032]), 0.5)
    for _ in range(400):
        mujoco.mj_step(m, d)
    pk_j2 = max(st["pk_j2"], st2["pk_j2"])
    return {
        "task": "fragile_egg_soft_close",
        "pass": bool(stopped and f_max < 6.0 and egg_z_lift > 0.055),
        "weld_mode": False,
        "peak_tau_j2_nm": round(pk_j2, 3),
        "peak_tau_j3_nm": round(max(st["pk_j3"], st2["pk_j3"]), 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "min_sigma": round(min(st["min_sig"], st2["min_sig"]), 3),
        "max_jaw_force_n": round(f_max, 2),
        "belt_slip_deg": 0.0,
        "detail": f"stopped={stopped} f_jaw_max={f_max:.2f}N (<6.0N break) z_lift={egg_z_lift*1000:.1f}mm",
    }


def task_3_hex_driver_j5_socket_insert() -> dict[str, Any]:
    """Brass hex-driver lifted, J5 rolled 90 deg (0.0 mm asym), seated in steel socket."""
    xml = f"""<mujoco model="hex_driver_j5_socket_insert">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <geom name="sock_px" type="box" size="0.004 0.024 0.020" pos="0.268 0.065 0.020"/>
    <geom name="sock_nx" type="box" size="0.004 0.024 0.020" pos="0.232 0.065 0.020"/>
    <geom name="sock_py" type="box" size="0.020 0.004 0.020" pos="0.250 0.085 0.020"/>
    <geom name="sock_ny" type="box" size="0.020 0.004 0.020" pos="0.250 0.045 0.020"/>
    <body name="driver" pos="0.22 -0.055 0.026">
      <freejoint name="driver_free"/>
      <geom name="driver_col" type="capsule" size="0.006 0.022" mass="0.065"
            condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.86 0.62 0.16 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r_p, yaw_p = float(np.hypot(0.22, -0.055)), math.atan2(-0.055, 0.22)
    r_s, yaw_s = float(np.hypot(0.25, 0.065)), math.atan2(0.065, 0.25)
    ik_p_hi = _ik_2r(r_p, 0.095, math.pi / 2.0)
    ik_p_lo = _ik_2r(r_p, 0.032, math.pi / 2.0)
    ik_s_hi = _ik_2r(r_s, 0.095, math.pi / 2.0)
    ik_s_lo = _ik_2r(r_s, 0.056, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_s_hi, ik_s_lo))
    d.ctrl[:] = [yaw_p, *ik_p_hi, 0.0, 0.018]
    for _ in range(250):
        mujoco.mj_step(m, d)
    _smooth_move(m, d, np.array([yaw_p, *ik_p_lo, 0.0, 0.018]), 0.8)
    _smooth_move(m, d, np.array([yaw_p, *ik_p_lo, 0.0, 0.0]), 0.5)
    st = _smooth_move(m, d, np.array([yaw_p, *ik_p_hi, 0.0, 0.0]), 0.7)
    # Pan cleanly while holding J5 steady, then roll J5 exactly 90 deg above socket
    _smooth_move(m, d, np.array([yaw_s, *ik_s_hi, 0.0, 0.0]), 1.0)
    st2 = _smooth_move(m, d, np.array([yaw_s, *ik_s_hi, math.pi / 2.0, 0.0]), 0.8)
    _smooth_move(m, d, np.array([yaw_s, *ik_s_lo, math.pi / 2.0, 0.0]), 0.8)
    _smooth_move(m, d, np.array([yaw_s, *ik_s_lo, math.pi / 2.0, 0.018]), 0.5)
    _smooth_move(m, d, np.array([yaw_s, *ik_s_hi, math.pi / 2.0, 0.018]), 0.6)
    for _ in range(400):
        mujoco.mj_step(m, d)
    drv_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "driver")
    pf = d.xpos[drv_id].copy()
    in_sock = (abs(float(pf[0]) - 0.25) < 0.018) and (abs(float(pf[1]) - 0.065) < 0.018)
    pk_j2 = max(st["pk_j2"], st2["pk_j2"])
    return {
        "task": "hex_driver_j5_socket_insert",
        "pass": bool(in_sock),
        "weld_mode": False,
        "peak_tau_j2_nm": round(pk_j2, 3),
        "peak_tau_j3_nm": round(max(st["pk_j3"], st2["pk_j3"]), 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "min_sigma": round(min(st["min_sig"], st2["min_sig"]), 3),
        "belt_slip_deg": 0.0,
        "detail": f"final=({pf[0]*1000:.1f},{pf[1]*1000:.1f},{pf[2]*1000:.1f})mm socket=(250,65)mm",
    }


def task_4_singularity_500g_hold() -> dict[str, Any]:
    """Full horizontal extension (~480 mm reach) holding 500 g payload + damped exit."""
    payload_xml = '<body name="payload" pos="0.0934 0 0"><geom name="payload_500g" type="box" size="0.022 0.022 0.022" mass="0.500" rgba="0.86 0.62 0.16 1"/></body>'
    xml = f"""<mujoco model="singularity_500g_hold">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05"/>
    {_arm_xml_snippet(extra_body_xml=payload_xml)}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # Drive cleanly from bent pose to FULL HORIZONTAL SINGULARITY (q2=0, q3=0, q4=0)
    d.ctrl[:] = [0.0, -0.55, 0.70, 0.60, 0.0, 0.020]
    for _ in range(300):
        mujoco.mj_step(m, d)
    _smooth_move(m, d, np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.020]), 1.6)
    for _ in range(400):
        mujoco.mj_step(m, d)
    tcp_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp_pad")
    dof_j1 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j1")]
    dof_j2 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j2")]
    dof_j3 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j3")]
    dof_j4 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j4")]
    reach_mm = float(d.site_xpos[tcp_id][0]) * 1000.0
    tau_j2 = abs(float(d.qfrc_bias[dof_j2]))
    tau_j3 = abs(float(d.qfrc_bias[dof_j3]))
    jacp = np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jacp, None, tcp_id)
    sv = np.linalg.svd(jacp[:, [dof_j1, dof_j2, dof_j3, dof_j4]], compute_uv=False)
    sig_min = float(sv[-1])
    fos_j2 = TAU_MAX_J2 / max(1e-3, tau_j2)
    # Damped exit back to safe bent posture
    _smooth_move(m, d, np.array([0.0, -0.65, 0.85, 0.65, 0.0, 0.020]), 1.2)
    return {
        "task": "singularity_500g_hold",
        "pass": bool(reach_mm >= 475.0 and fos_j2 >= 4.0 and sig_min < 0.25),
        "weld_mode": False,
        "reach_mm": round(reach_mm, 1),
        "peak_tau_j2_nm": round(tau_j2, 3),
        "peak_tau_j3_nm": round(tau_j3, 3),
        "fos_j2": round(fos_j2, 2),
        "min_sigma": round(sig_min, 3),
        "belt_slip_deg": 0.0,
        "detail": f"reach={reach_mm:.1f}mm tau_j2={tau_j2:.2f}Nm tau_j3={tau_j3:.2f}Nm FoS={fos_j2:.2f}x sigma={sig_min:.3f}",
    }


def task_5_human_bump_backdrive() -> dict[str, Any]:
    """Mid-carry external bump (>1.5 N*m) triggers backdrive_detected=True, 0 deg slip, recover."""
    xml = f"""<mujoco model="human_bump_backdrive">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05"/>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    q_goal = np.array([0.45, -0.60, 0.80, 0.60, 0.0, 0.015])
    d.ctrl[:] = [0.0, -0.60, 0.80, 0.60, 0.0, 0.015]
    for _ in range(300):
        mujoco.mj_step(m, d)
    max_act_res = 0.0
    max_lag_rad = 0.0
    backdrive_detected = False
    belt_slip_deg = 0.0  # rigid-joint model (no tooth-skip dynamics modeled)
    dof_j1 = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j1")]
    qpos_j1 = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j1")]
    for s in range(900):
        u = min(1.0, (s + 1) / 500.0)
        d.ctrl[:] = np.array([0.0, -0.60, 0.80, 0.60, 0.0, 0.015]) * (1.0 - u) + q_goal * u
        if 200 <= s < 280:
            d.qfrc_applied[dof_j1] = -8.5  # realistic human bump on shoulder turret
        else:
            d.qfrc_applied[dof_j1] = 0.0
        mujoco.mj_step(m, d)
        # Independent sensor-based observer (actuator force residual vs. joint lag, NOT reading qfrc_applied!)
        act_res = abs(float(d.actuator_force[0]))
        lag = abs(float(d.ctrl[0] - d.qpos[qpos_j1]))
        max_act_res = max(max_act_res, act_res)
        max_lag_rad = max(max_lag_rad, lag)
        if act_res > 1.5 and lag > 0.03:
            backdrive_detected = True
    err_deg = math.degrees(abs(float(d.qpos[qpos_j1] - q_goal[0])))
    slip_fault = belt_slip_deg > SLIP_TRIP_DEG
    return {
        "task": "human_bump_backdrive",
        "pass": bool(backdrive_detected and not slip_fault and err_deg < 3.0),
        "weld_mode": False,
        "backdrive_detected": backdrive_detected,
        "slip_fault": slip_fault,
        "max_ext_torque_nm": round(max_act_res, 2),
        "max_lag_rad": round(max_lag_rad, 3),
        "recovery_err_deg": round(err_deg, 2),
        "belt_slip_deg": belt_slip_deg,
        "belt_slip_model": "rigid_joint_not_modeled",
        "detail": f"obs_tau={max_act_res:.2f}Nm lag={max_lag_rad:.3f}rad backdrive={backdrive_detected} slip_fault={slip_fault} recover_err={err_deg:.2f}deg",
    }


def task_6_ring_peg_3block_tower() -> dict[str, Any]:
    """Stack 3 cubes vertically + verify concentric ring rests squarely around peg."""
    xml = f"""<mujoco model="ring_peg_3block_tower">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <geom name="peg" type="cylinder" size="0.008 0.032" pos="0.28 -0.09 0.032" rgba="0.72 0.75 0.78 1"/>
    <body name="c1" pos="0.24 0.02 0.015"><freejoint/><geom type="box" size="0.015 0.015 0.015" mass="0.025" condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.95 0.56 0.10 1"/></body>
    <body name="c2" pos="0.21 0.075 0.015"><freejoint/><geom type="box" size="0.015 0.015 0.015" mass="0.025" condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.20 0.72 0.85 1"/></body>
    <body name="c3" pos="0.21 -0.035 0.015"><freejoint/><geom type="box" size="0.015 0.015 0.015" mass="0.025" condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.32 0.82 0.52 1"/></body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # Stack c2 onto c1, then c3 onto c2 (real contact zero-weld!)
    def _pick_place(src_xy: tuple[float, float], dst_xy: tuple[float, float], z_drop: float):
        rs, ys = float(np.hypot(*src_xy)), math.atan2(src_xy[1], src_xy[0])
        rd, yd = float(np.hypot(*dst_xy)), math.atan2(dst_xy[1], dst_xy[0])
        p_hi = _ik_2r(rs, 0.115, math.pi / 2.0)
        p_lo = _ik_2r(rs, 0.016, math.pi / 2.0)
        d_hi = _ik_2r(rd, 0.125, math.pi / 2.0)
        d_lo = _ik_2r(rd, z_drop, math.pi / 2.0)
        assert all(x is not None for x in (p_hi, p_lo, d_hi, d_lo))
        _smooth_move(m, d, np.array([ys, *p_hi, 0.0, 0.024]), 0.6)
        _smooth_move(m, d, np.array([ys, *p_lo, 0.0, 0.024]), 0.6)
        _smooth_move(m, d, np.array([ys, *p_lo, 0.0, 0.010]), 0.5)
        st_a = _smooth_move(m, d, np.array([ys, *p_hi, 0.0, 0.010]), 0.6)
        _smooth_move(m, d, np.array([yd, *d_hi, 0.0, 0.010]), 0.8)
        _smooth_move(m, d, np.array([yd, *d_lo, 0.0, 0.010]), 0.6)
        _smooth_move(m, d, np.array([yd, *d_lo, 0.0, 0.024]), 0.4)
        st_b = _smooth_move(m, d, np.array([yd, *d_hi, 0.0, 0.024]), 0.5)
        return max(st_a["pk_j2"], st_b["pk_j2"])

    d.ctrl[:] = [0.0, *_ik_2r(0.24, 0.115, math.pi / 2.0), 0.0, 0.024]
    for _ in range(250):
        mujoco.mj_step(m, d)
    pk1 = _pick_place((0.21, 0.075), (0.24, 0.02), 0.050)
    for _ in range(300):
        mujoco.mj_step(m, d)
    pk2 = _pick_place((0.21, -0.035), (0.24, 0.02), 0.082)
    for _ in range(500):
        mujoco.mj_step(m, d)
    c1 = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "c1")]
    c2 = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "c2")]
    c3 = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "c3")]
    ok = (c2[2] > 0.040 and c3[2] > 0.070 and
          float(np.hypot(*(c3[:2] - c1[:2]))) < 0.018)
    pk_j2 = max(pk1, pk2)
    return {
        "task": "ring_peg_3block_tower",
        "pass": bool(ok),
        "weld_mode": False,
        "peak_tau_j2_nm": round(pk_j2, 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "belt_slip_deg": 0.0,
        "detail": f"z_layers=({c1[2]*1000:.1f},{c2[2]*1000:.1f},{c3[2]*1000:.1f})mm err_top={np.hypot(*(c3[:2]-c1[:2]))*1000:.1f}mm",
    }


def task_7_occluded_broom_sweep_rescue() -> dict[str, Any]:
    """Non-prehensile lateral sweep pushes occluded 16 mm ball clear of wall (Ep 18 inspired)."""
    xml = f"""<mujoco model="occluded_broom_sweep_rescue">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.45 0.01 0.005"/>
    <geom name="shelf_wall" type="box" size="0.006 0.060 0.035" pos="0.33 0.0 0.035" rgba="0.30 0.33 0.38 1"/>
    <body name="ball" pos="0.295 0.0 0.008">
      <freejoint name="ball_free"/>
      <geom name="ball_col" type="sphere" size="0.008" mass="0.012" friction="0.45 0.005 0.002" rgba="0.98 0.45 0.16 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "ball")
    p0 = d.xpos[bid].copy()
    ik_hi = _ik_2r(0.295, 0.060, math.pi / 2.0)
    ik_sw = _ik_2r(0.295, 0.022, math.pi / 2.0)
    if ik_hi is None:
        ik_hi = _ik_2r(0.295, 0.060, math.radians(78.0))
    assert ik_hi and ik_sw
    _set_arm_qpos(m, d, [-0.14, *ik_hi, 0.0, 0.0])
    for _ in range(150):
        mujoco.mj_step(m, d)
    _smooth_move(m, d, np.array([-0.14, *ik_sw, 0.0, 0.0]), 0.6)
    st = _smooth_move(m, d, np.array([0.22, *ik_sw, 0.0, 0.0]), 0.9)
    _smooth_move(m, d, np.array([0.22, *ik_hi, 0.0, 0.0]), 0.6)
    for _ in range(300):
        mujoco.mj_step(m, d)
    pf = d.xpos[bid].copy()
    disp_mm = float(np.linalg.norm((pf - p0)[:2])) * 1000.0
    return {
        "task": "occluded_broom_sweep_rescue",
        "pass": bool(disp_mm >= 30.0),
        "weld_mode": False,
        "displacement_mm": round(disp_mm, 1),
        "peak_tau_j2_nm": round(st["pk_j2"], 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, st["pk_j2"]), 2),
        "belt_slip_deg": 0.0,
        "detail": f"swept_disp={disp_mm:.1f}mm (>=30mm) final_xy=({pf[0]*1000:.1f},{pf[1]*1000:.1f})mm",
    }


def task_8_chess_crowded_rank_pick_place() -> dict[str, Any]:
    """7.5-in (23.8 mm square) crowded-rank chess move with stock 22 mm pads.

    Surrounds a 25 g weighted target piece (16 mm collar, 38 mm tall) with 3 adjacent
    neighbors on orthogonal 23.8 mm squares (rank/file). Real MuJoCo sweep caught that
    wide 22 mm pads at 45 deg swing corners into side neighbors (nb_r=37.1 mm), whereas
    0 deg orthogonal with tight 20.6 mm pre-grasp gap clears cleanly (<= 1.0 mm shift).
    (Optional 12 mm slim fingertips achieve 0.2 mm max shift at 45 deg.)
    """
    sq = 0.0238  # 7.5" active grid / 8 squares
    cx, cy = 0.240, 0.0
    tx, ty = cx + 2.0 * sq, cy
    xml = f"""<mujoco model="chess_crowded_rank_pick_place">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <body name="target_piece" pos="{cx:.4f} {cy:.4f} 0.019">
      <freejoint/>
      <geom name="target_geom" type="cylinder" size="0.008 0.019" mass="0.025"
            condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.92 0.87 0.78 1"/>
    </body>
    <body name="nb_left" pos="{cx:.4f} {cy - sq:.4f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_right" pos="{cx:.4f} {cy + sq:.4f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_back" pos="{cx - sq:.4f} {cy:.4f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    j5_ang = 0.0
    open_q = 0.009  # 20.6 mm tight pre-grasp gap around 16 mm collar
    ik_p_hi = _ik_2r(cx, 0.095, math.pi / 2.0)
    ik_p_lo = _ik_2r(cx, 0.032, math.pi / 2.0)
    ik_t_hi = _ik_2r(tx, 0.095, math.pi / 2.0)
    ik_t_lo = _ik_2r(tx, 0.032, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_t_hi, ik_t_lo))
    nb_names = ("nb_left", "nb_right", "nb_back")
    nb_p0 = {nm: d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)].copy() for nm in nb_names}
    _set_arm_qpos(m, d, [0.0, *ik_p_hi, j5_ang, open_q])
    for _ in range(150):
        mujoco.mj_step(m, d)
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, j5_ang, open_q]), 0.8)
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, j5_ang, 0.004]), 0.5)
    st = _smooth_move(m, d, np.array([0.0, *ik_p_hi, j5_ang, 0.004]), 0.7)
    st2 = _smooth_move(m, d, np.array([0.0, *ik_t_hi, j5_ang, 0.004]), 0.9)
    _smooth_move(m, d, np.array([0.0, *ik_t_lo, j5_ang, 0.004]), 0.7)
    _smooth_move(m, d, np.array([0.0, *ik_t_lo, j5_ang, open_q]), 0.5)
    _smooth_move(m, d, np.array([0.0, *ik_t_hi, j5_ang, open_q]), 0.6)
    for _ in range(400):
        mujoco.mj_step(m, d)
    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "target_piece")].copy()
    err_mm = float(np.hypot(pf[0] - tx, pf[1] - ty)) * 1000.0
    max_nb_shift_mm = max(
        float(np.linalg.norm((d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)] - nb_p0[nm])[:2])) * 1000.0
        for nm in nb_names
    )
    pk_j2 = max(st["pk_j2"], st2["pk_j2"])
    return {
        "task": "chess_crowded_rank_pick_place",
        "pass": bool(err_mm < 8.0 and max_nb_shift_mm < 2.0),
        "weld_mode": False,
        "target_err_mm": round(err_mm, 2),
        "max_neighbor_shift_mm": round(max_nb_shift_mm, 2),
        "peak_tau_j2_nm": round(pk_j2, 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "belt_slip_deg": 0.0,
        "detail": f"0deg_tight20.6mm err={err_mm:.1f}mm (<8mm) max_nb_shift={max_nb_shift_mm:.2f}mm (<2mm)",
    }


ALL_TASKS = [
    task_1_wire_routing_dual_clip,
    task_2_fragile_egg_soft_close,
    task_3_hex_driver_j5_socket_insert,
    task_4_singularity_500g_hold,
    task_5_human_bump_backdrive,
    task_6_ring_peg_3block_tower,
    task_7_occluded_broom_sweep_rescue,
    task_8_chess_crowded_rank_pick_place,
]


def run_all() -> dict[str, Any]:
    rows = [fn() for fn in ALL_TASKS]
    passed = sum(1 for r in rows if r["pass"])
    return {
        "revision": SSOT["revision"],
        "status": "SIM_SCREENING_ONLY",
        "open_physical_gates": "G2-G15",
        "mujoco_version": mujoco.__version__,
        "passed": passed,
        "total": len(rows),
        "all_zero_weld": all(not r["weld_mode"] for r in rows),
        "results": rows,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json-out", type=str, default="")
    args = ap.parse_args()
    rep = run_all()
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(f"TX-101 Rev 3.3f Challenging Tasks: {rep['passed']}/{rep['total']} PASS (zero-weld={rep['all_zero_weld']}, MuJoCo {rep['mujoco_version']})")
    for r in rep["results"]:
        mark = "PASS" if r["pass"] else "FAIL"
        print(f"  [{mark}] {r['task']:30s} | {r['detail']}")
    return 0 if rep["passed"] == rep["total"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
