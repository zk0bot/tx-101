#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Concept C — MuJoCo 4.2.0 Physics Audit & Zero-Weld 2-Task Action Rollout.

Uses exact CAD link masses and local COMs computed by
cad/tx101_concept_c_inlink_study.py (25/25 B-Rep checks = 0.0000 mm^3):
  - Static/dynamic safety audit (excluding freejoint objects!):
      J2/J3 gravity torque @ 500 g full horizontal reach
      J1 effective inertia M_11 & 90 deg / 1 s slew torque
      H3 lateral impact force @ 0.5 m/s vs 280 N ceiling
      Unclamped 500 g anti-tip margin (R_base = 64 mm)
  - Real mjEQ_WELD = 0 two-task manipulation rollout (30 fps):
      Task 1: 35 mm brass cube pick & stack onto base block
      Task 2: Ø18x55 mm brass pin pick, +90 deg J5 wrist roll, socket seat

Status: SIM_SCREENING_ONLY (G2-G15 OPEN; Stage-1 SWB-03 cart unchanged).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

SIM_DIR = Path(__file__).resolve().parent
CAD_DIR = SIM_DIR.parent / "cad"
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

from tx101_concept_c_inlink_study import L1_MM, L2_MM, L_WRIST_MM, J2_Z_MM, BASE_R_BOT, run_study  # noqa: E402

GRAVITY = 9.81
PAYLOAD_KG = 0.500
H3_REF_SPEED_MPS = 0.50
H3_K_EFF_NPM = 75000.0
H3_CEILING_N = 280.0
J1_CONT_NM = 0.451  # Anaheim BDPG-36-57-R27 rated cont (63.88 oz-in; 0.0 N*m gravity on vertical axis)
J1_PEAK_NM = 1.794  # Anaheim BDPG-36-57-R27 peak (254 oz-in; covers transient 90 deg / 1 s slew)
# Realistic combined efficiency: 2-stage planetary (~0.81) x 2:1 bevel (~0.92) = 0.745
J2_CONT_NM = 5.90   # Pittman DC054B/14201-class cont (0.11 N*m x 72:1 x 0.745 eta) — FAILS 6.62 N*m static!
J3_CONT_NM = 3.25   # Anaheim BDPG-45-68-R51 (1.765 N*m rated x 2:1 bevel x 0.92 eta)

# Pad center sits at L_WRIST + 66 mm along +X in local J4 frame
PAD_OFFSET_X = (L_WRIST_MM + 66.0) * 1e-3  # 0.1297 m from J4


def _build_xml(cad: dict[str, Any], with_tasks: bool = True) -> str:
    lm = cad["link_masses_and_com_mm"]
    m_base = lm["base_kg"]
    m_upper = lm["upper_kg"]
    m_fore = lm["fore_kg"]
    m_wrist = lm["wrist_gripper_kg"]
    cb = [v * 1e-3 for v in lm["base_com_mm"]]
    cu = [v * 1e-3 for v in lm["upper_com_local_mm"]]
    cf = [v * 1e-3 for v in lm["fore_com_local_mm"]]
    cw = [v * 1e-3 for v in lm["wrist_com_local_mm"]]

    l1 = L1_MM * 1e-3
    l2 = L2_MM * 1e-3
    jz = J2_Z_MM * 1e-3
    lw = L_WRIST_MM * 1e-3

    # Approximate diagonal inertias from mass & link length
    i_base = (m_base * 0.0022, m_base * 0.0022, m_base * 0.0030)
    i_upper = (m_upper * 0.0005, m_upper * 0.0026, m_upper * 0.0026)
    i_fore = (m_fore * 0.0004, m_fore * 0.0022, m_fore * 0.0022)
    i_wrist = (m_wrist * 0.0004, m_wrist * 0.0007, m_wrist * 0.0007)

    tasks_xml = ""
    if with_tasks:
        tasks_xml = """
    <!-- Fixed base pedestal block (35 mm cube) -->
    <body name="stack_base" pos="0.255 -0.025 0.0175">
      <geom name="stack_base_geom" type="box" size="0.019 0.019 0.0175" friction="1.2 0.02 0.01" rgba="0.16 0.18 0.22 1"/>
    </body>
    <!-- Movable brushed-brass cube (35 mm, freejoint!) -->
    <body name="brass_cube" pos="0.235 -0.105 0.0175">
      <freejoint name="cube_free"/>
      <inertial pos="0 0 0" mass="0.075" diaginertia="3.1e-5 3.1e-5 3.1e-5"/>
      <geom name="brass_cube_geom" type="box" size="0.0175 0.0175 0.0175" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.86 0.64 0.20 1"/>
    </body>
    <!-- Dark-anodized hollow socket block (4 walls around 30 mm opening) -->
    <body name="pin_socket" pos="0.255 0.065 0.0">
      <geom name="sock_floor" type="box" pos="0 0 0.004" size="0.028 0.028 0.004" friction="1.2 0.02 0.01" rgba="0.12 0.14 0.18 1"/>
      <geom name="sock_px" type="box" pos="0.021 0 0.018" size="0.007 0.028 0.014" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
      <geom name="sock_nx" type="box" pos="-0.021 0 0.018" size="0.007 0.028 0.014" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
      <geom name="sock_py" type="box" pos="0 0.021 0.018" size="0.014 0.007 0.014" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
      <geom name="sock_ny" type="box" pos="0 -0.021 0.018" size="0.014 0.007 0.014" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
    </body>
    <!-- Movable brass pin (Ø18 x 54 mm, freejoint!) -->
    <body name="brass_pin" pos="0.225 0.140 0.027">
      <freejoint name="pin_free"/>
      <inertial pos="0 0 0" mass="0.055" diaginertia="1.8e-5 1.8e-5 3.5e-6"/>
      <geom name="brass_pin_geom" type="cylinder" size="0.009 0.027" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.88 0.66 0.22 1"/>
    </body>"""

    return f"""<mujoco model="tx101_concept_c_inlink">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic"/>
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.05" friction="1.2 0.02 0.01" rgba="0.12 0.13 0.16 1"/>
    <body name="base_link" pos="0 0 0">
      <inertial pos="{cb[0]:.5f} {cb[1]:.5f} {cb[2]:.5f}" mass="{m_base*0.65:.4f}" diaginertia="{i_base[0]*0.65:.6f} {i_base[1]*0.65:.6f} {i_base[2]*0.65:.6f}"/>
      <geom name="base_col" type="cylinder" pos="0 0 0.031" size="0.064 0.031" contype="0" conaffinity="0" rgba="0.8 0.8 0.82 1"/>
      <body name="turret_link" pos="0 0 0">
        <joint name="j1" type="hinge" axis="0 0 1" range="-3.14 3.14" armature="0.005" damping="1.2"/>
        <inertial pos="0 0 0.075" mass="{m_base*0.35:.4f}" diaginertia="{i_base[0]*0.35:.6f} {i_base[1]*0.35:.6f} {i_base[2]*0.35:.6f}"/>
        <body name="upper_link" pos="0 0 {jz:.5f}">
          <joint name="j2" type="hinge" axis="0 1 0" range="-2.10 0.80" armature="0.180" damping="1.6"/>
          <inertial pos="{cu[0]:.5f} {cu[1]:.5f} {cu[2]:.5f}" mass="{m_upper:.4f}" diaginertia="{i_upper[0]:.6f} {i_upper[1]:.6f} {i_upper[2]:.6f}"/>
          <geom name="upper_col" type="capsule" fromto="0 0 0 {l1:.5f} 0 0" size="0.028" contype="0" conaffinity="0"/>
          <body name="fore_link" pos="{l1:.5f} 0 0">
            <joint name="j3" type="hinge" axis="0 1 0" range="-1.80 2.60" armature="0.150" damping="1.2"/>
            <inertial pos="{cf[0]:.5f} {cf[1]:.5f} {cf[2]:.5f}" mass="{m_fore:.4f}" diaginertia="{i_fore[0]:.6f} {i_fore[1]:.6f} {i_fore[2]:.6f}"/>
            <geom name="fore_col" type="capsule" fromto="0 0 0 {l2:.5f} 0 0" size="0.022" contype="0" conaffinity="0"/>
            <body name="wrist_link" pos="{l2:.5f} 0 0">
              <joint name="j4" type="hinge" axis="0 1 0" range="-1.80 2.20" armature="0.012" damping="0.6"/>
              <inertial pos="{cw[0]:.5f} {cw[1]:.5f} {cw[2]:.5f}" mass="{m_wrist*0.55:.4f}" diaginertia="{i_wrist[0]*0.55:.6f} {i_wrist[1]*0.55:.6f} {i_wrist[2]*0.55:.6f}"/>
              <body name="roll_link" pos="{lw:.5f} 0 0">
                <joint name="j5" type="hinge" axis="1 0 0" range="-3.14 3.14" armature="0.008" damping="0.4"/>
                <inertial pos="0.025 0 0" mass="{m_wrist*0.30:.4f}" diaginertia="{i_wrist[0]*0.30:.6f} {i_wrist[1]*0.30:.6f} {i_wrist[2]*0.30:.6f}"/>
                <site name="pad_tcp" pos="0.066 0 0" size="0.005"/>
                <body name="jaw_r" pos="0.058 0.002 0">
                  <joint name="j6_r" type="slide" axis="0 1 0" range="0.0 0.042" armature="0.004" damping="1.2"/>
                  <inertial pos="0.008 0.004 0" mass="{m_wrist*0.075:.4f}" diaginertia="1e-5 1e-5 1e-5"/>
                  <geom name="pad_r" type="box" pos="0.008 0.0014 0" size="0.021 0.0014 0.0093" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.10 0.56 0.60 1"/>
                </body>
                <body name="jaw_l" pos="0.058 -0.002 0">
                  <joint name="j6_l" type="slide" axis="0 -1 0" range="0.0 0.042" armature="0.004" damping="1.2"/>
                  <inertial pos="0.008 -0.004 0" mass="{m_wrist*0.075:.4f}" diaginertia="1e-5 1e-5 1e-5"/>
                  <geom name="pad_l" type="box" pos="0.008 -0.0014 0" size="0.021 0.0014 0.0093" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.10 0.56 0.60 1"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
{tasks_xml}
  </worldbody>
  <equality>
    <joint joint1="j6_l" joint2="j6_r" polycoef="0 1 0 0 0" solref="0.003 1" solimp="0.95 0.99 0.001"/>
  </equality>
  <actuator>
    <position name="a1" joint="j1" kp="120" kv="16" forcerange="-10 10"/>
    <position name="a2" joint="j2" kp="180" kv="24" forcerange="-20 20"/>
    <position name="a3" joint="j3" kp="140" kv="18" forcerange="-16 16"/>
    <position name="a4" joint="j4" kp="45" kv="7" forcerange="-4 4"/>
    <position name="a5" joint="j5" kp="30" kv="5" forcerange="-2.5 2.5"/>
    <position name="a6" joint="j6_r" kp="900" kv="30" forcerange="-16 16"/>
  </actuator>
</mujoco>
"""


def _solve_ik(m: mujoco.MjModel, d: mujoco.MjData, p_tgt: np.ndarray, pitch_rad: float, q_hint: np.ndarray) -> np.ndarray:
    """Fast damped analytical+numerical IK forConcept C pad_tcp (+X pointing along pitch_rad down from +X)."""
    x, y, z = float(p_tgt[0]), float(p_tgt[1]), float(p_tgt[2])
    q1 = math.atan2(y, x)
    r_tcp = math.hypot(x, y)
    # Wrist J4 target behind TCP along desired pitch angle (0 = horizontal, +pi/2 = straight down)
    r_j4 = r_tcp - PAD_OFFSET_X * math.cos(pitch_rad)
    z_j4 = z + PAD_OFFSET_X * math.sin(pitch_rad) - (J2_Z_MM * 1e-3)
    l1 = L1_MM * 1e-3
    l2 = L2_MM * 1e-3
    dist2 = r_j4 * r_j4 + z_j4 * z_j4
    cos_q3 = max(-0.995, min(0.995, (dist2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
    q3 = math.acos(cos_q3)  # elbow-up convention in RotY(+): +q3 bends downward!
    # In RotY(theta), +X maps to (cos theta, -sin theta)
    k1 = l1 + l2 * math.cos(q3)
    k2 = l2 * math.sin(q3)
    q2 = math.atan2(-z_j4, r_j4) - math.atan2(k2, k1)
    q4 = pitch_rad - q2 - q3
    return np.array([q1, q2, q3, q4, float(q_hint[4])], dtype=float)


def run_audit_and_rollout(rollout_out: Path | None = None) -> dict[str, Any]:
    cad = run_study(out_dir=None, export_meshes=False)
    xml_stat = _build_xml(cad, with_tasks=False)
    ms = mujoco.MjModel.from_xml_string(xml_stat)
    ds = mujoco.MjData(ms)
    # Full horizontal reach (q = 0)
    ds.qpos[:] = 0.0
    mujoco.mj_forward(ms, ds)

    tcp_id = mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_SITE, "pad_tcp")
    jacp = np.zeros((3, ms.nv))
    mujoco.mj_jacSite(ms, ds, jacp, None, tcp_id)
    tau_pay = jacp[2, :] * (PAYLOAD_KG * GRAVITY)

    j1_d = int(ms.jnt_dofadr[mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_JOINT, "j1")])
    j2_d = int(ms.jnt_dofadr[mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_JOINT, "j2")])
    j3_d = int(ms.jnt_dofadr[mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_JOINT, "j3")])

    tau_j2 = abs(float(ds.qfrc_bias[j2_d]) + float(tau_pay[j2_d]))
    tau_j3 = abs(float(ds.qfrc_bias[j3_d]) + float(tau_pay[j3_d]))

    M = np.zeros((ms.nv, ms.nv))
    mujoco.mj_fullM(ms, ds, M)
    m11 = float(M[j1_d, j1_d])
    slew_nm = m11 * (4.0 * math.pi * 0.5)

    arm_dofs = [int(ms.jnt_dofadr[mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in ("j1", "j2", "j3", "j4", "j5")]
    M_arm = M[np.ix_(arm_dofs, arm_dofs)]
    jy = jacp[1, arm_dofs].reshape(1, -1)
    jz_row = jacp[2, arm_dofs].reshape(1, -1)
    m_eff_y = 1.0 / max(1e-9, float((jy @ np.linalg.solve(M_arm, jy.T))[0, 0]))
    m_eff_z = 1.0 / max(1e-9, float((jz_row @ np.linalg.solve(M_arm, jz_row.T))[0, 0]))
    h3_n = H3_REF_SPEED_MPS * math.sqrt(H3_K_EFF_NPM * m_eff_y)
    h3_sagittal_0p5_n = H3_REF_SPEED_MPS * math.sqrt(H3_K_EFF_NPM * m_eff_z)
    h3_sagittal_1p0_n = 1.00 * math.sqrt(H3_K_EFF_NPM * (m_eff_z + PAYLOAD_KG))

    # Anti-tip excluding any freejoint bodies
    free_b = {int(ms.jnt_bodyid[j]) for j in range(ms.njnt) if ms.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE}
    rb = [i for i in range(1, ms.nbody) if i not in free_b]
    m_rob = sum(float(ms.body_mass[i]) for i in rb)
    tcp_pos = ds.site_xpos[tcp_id]
    com_x_500 = (sum(float(ms.body_mass[i]) * float(ds.xipos[i, 0]) for i in rb) + PAYLOAD_KG * float(tcp_pos[0])) / (m_rob + PAYLOAD_KG)
    tip_margin_mm = (BASE_R_BOT * 1e-3 - com_x_500) * 1000.0
    com_x_unload = sum(float(ms.body_mass[i]) * float(ds.xipos[i, 0]) for i in rb) / m_rob
    tip_margin_unloaded_mm = (BASE_R_BOT * 1e-3 - com_x_unload) * 1000.0
    clamp_pull_n = max(0.0, ((m_rob + PAYLOAD_KG) * GRAVITY * (com_x_500 - BASE_R_BOT * 1e-3)) / 0.100)

    # Real zero-weld 2-task rollout!
    xml_task = _build_xml(cad, with_tasks=True)
    mt = mujoco.MjModel.from_xml_string(xml_task)
    dt = mujoco.MjData(mt)
    q_home = np.array([0.0, -1.18, 1.36, 0.80, 0.0], dtype=float)
    for k in range(5):
        dt.qpos[k] = q_home[k]
        dt.ctrl[k] = q_home[k]
    dt.qpos[5] = 0.026; dt.qpos[6] = 0.026; dt.ctrl[5] = 0.026
    mujoco.mj_forward(mt, dt)

    cube_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "brass_cube")
    pin_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "brass_pin")
    tcp_tid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_SITE, "pad_tcp")

    frames: list[dict[str, Any]] = []
    weld_steps = 0
    pk_j2_task = 0.0
    pk_j3_task = 0.0
    q_cur = q_home.copy()
    g_cur = 0.026
    step_count = 0
    rec_every = 33  # ~30.3 fps @ dt=0.001

    def _run_seg(phase: str, q_tgt: np.ndarray, g_tgt: float, secs: float) -> None:
        nonlocal q_cur, g_cur, step_count, weld_steps, pk_j2_task, pk_j3_task
        n = max(1, int(round(secs / mt.opt.timestep)))
        q0 = q_cur.copy()
        g0 = g_cur
        for i in range(n):
            u = (i + 1) / n
            sm = u * u * (3.0 - 2.0 * u)
            qc = q0 * (1.0 - sm) + q_tgt * sm
            gc = g0 * (1.0 - sm) + g_tgt * sm
            for k in range(5):
                dt.ctrl[k] = qc[k]
            dt.ctrl[5] = gc
            mujoco.mj_step(mt, dt)
            step_count += 1
            if mt.neq > 0 and int(np.sum(dt.eq_active[mt.eq_type == mujoco.mjtEq.mjEQ_WELD])) > 0:
                weld_steps += 1
            pk_j2_task = max(pk_j2_task, abs(float(dt.actuator_force[1])))
            pk_j3_task = max(pk_j3_task, abs(float(dt.actuator_force[2])))
            if step_count % rec_every == 0:
                frames.append({
                    "phase": phase,
                    "t_s": round(step_count * mt.opt.timestep, 3),
                    "qpos": [round(float(dt.qpos[k]), 5) for k in range(7)],
                    "tcp": [round(float(v), 4) for v in dt.site_xpos[tcp_tid]],
                    "tau_j2": round(float(dt.actuator_force[1]), 3),
                    "tau_j3": round(float(dt.actuator_force[2]), 3),
                    "cube_pos": [round(float(v), 5) for v in dt.xpos[cube_bid]],
                    "cube_quat": [round(float(v), 5) for v in dt.xquat[cube_bid]],
                    "pin_pos": [round(float(v), 5) for v in dt.xpos[pin_bid]],
                    "pin_quat": [round(float(v), 5) for v in dt.xquat[pin_bid]],
                })
        q_cur = q_tgt.copy()
        g_cur = g_tgt

    # Task 1: Pick 35 mm brass cube from (0.235, -0.105, 0.0175) -> stack at (0.255, -0.025, 0.0525)
    pitch_down = math.pi / 2.0
    p_cube = np.array([0.235, -0.105, 0.0185])
    p_stack = np.array([0.255, -0.025, 0.0545])
    q_h1 = _solve_ik(mt, dt, np.array([0.235, -0.105, 0.115]), pitch_down, q_cur)
    q_g1 = _solve_ik(mt, dt, p_cube, pitch_down, q_h1)
    q_s1h = _solve_ik(mt, dt, np.array([0.255, -0.025, 0.115]), pitch_down, q_g1)
    q_s1 = _solve_ik(mt, dt, p_stack, pitch_down, q_s1h)

    _run_seg("APPROACH_CUBE", q_h1, 0.028, 0.90)
    _run_seg("DESCEND_CUBE", q_g1, 0.028, 0.65)
    _run_seg("GRASP_CUBE", q_g1, 0.013, 0.50)
    _run_seg("LIFT_CUBE", q_h1, 0.013, 0.70)
    _run_seg("CARRY_CUBE", q_s1h, 0.013, 0.85)
    _run_seg("STACK_CUBE", q_s1, 0.013, 0.65)
    _run_seg("RELEASE_CUBE", q_s1, 0.028, 0.45)
    _run_seg("RETRACT_CUBE", q_s1h, 0.028, 0.60)

    # Task 2: Pick upright Ø18x54 mm brass pin -> +90 deg J5 wrist roll -> seat in socket @ (0.255, +0.065)
    p_pin = np.array([0.225, 0.140, 0.030])
    p_sock = np.array([0.255, 0.065, 0.038])
    q_ph = _solve_ik(mt, dt, np.array([0.225, 0.140, 0.115]), pitch_down, q_cur)
    q_pg = _solve_ik(mt, dt, p_pin, pitch_down, q_ph)
    q_sh = _solve_ik(mt, dt, np.array([0.255, 0.065, 0.115]), pitch_down, q_pg); q_sh[4] = math.pi / 2.0
    q_sp = _solve_ik(mt, dt, p_sock, pitch_down, q_sh); q_sp[4] = math.pi / 2.0

    _run_seg("APPROACH_PIN", q_ph, 0.022, 0.90)
    _run_seg("DESCEND_PIN", q_pg, 0.022, 0.60)
    _run_seg("GRASP_PIN", q_pg, 0.005, 0.50)
    _run_seg("LIFT_PIN", q_ph, 0.005, 0.65)
    _run_seg("ROLL_J5_CARRY", q_sh, 0.005, 0.85)
    _run_seg("INSERT_PIN", q_sp, 0.005, 0.65)
    _run_seg("RELEASE_PIN", q_sp, 0.022, 0.45)
    # Mandatory +60 mm vertical clearance retract BEFORE sweeping to home (zero cube graze!)
    _run_seg("RETRACT_PIN", q_sh, 0.022, 0.55)
    _run_seg("RETURN_HOME", q_home, 0.022, 0.80)

    # Settle check (zero welds!)
    for _ in range(500):
        mujoco.mj_step(mt, dt)
    c_end = dt.xpos[cube_bid].copy()
    p_end = dt.xpos[pin_bid].copy()
    cube_xy_err = float(np.linalg.norm(c_end[:2] - np.array([0.255, -0.025]))) * 1000.0
    pin_xy_err = float(np.linalg.norm(p_end[:2] - np.array([0.255, 0.065]))) * 1000.0
    cube_ok = cube_xy_err < 12.0 and float(c_end[2]) > 0.045
    pin_ok = pin_xy_err < 12.0 and float(p_end[2]) < 0.055

    assert weld_steps == 0, f"Unexpected weld steps: {weld_steps}"

    if rollout_out is not None:
        rollout_out.parent.mkdir(parents=True, exist_ok=True)
        rollout_out.write_text(json.dumps({
            "engine": f"MuJoCo {mujoco.__version__}",
            "weld_steps": weld_steps,
            "frames": frames,
            "cube_xy_err_mm": round(cube_xy_err, 2),
            "pin_xy_err_mm": round(pin_xy_err, 2),
            "task1_pass": bool(cube_ok),
            "task2_pass": bool(pin_ok),
        }) + "\n", encoding="utf-8")

    return {
        "concept": "Concept C v1 — Inline-Link Ferrite Falsification Study (Blind 3-Seat Panel FAIL 0/3)",
        "status": "ARCHITECTURAL_SCREENING_FAILED",
        "open_gates": "G2-G15 OPEN",
        "engine": f"MuJoCo {mujoco.__version__}",
        "free_bodies_excluded_from_com": True,
        "cad_total_robot_kg": cad["link_masses_and_com_mm"]["total_robot_kg"],
        "cad_clashing_pair_count": cad["clashing_pair_count"],
        "static_and_safety_audit": {
            "full_reach_mm": round(float(tcp_pos[0]) * 1000.0, 1),
            "tau_j2_grav_500g_nm": round(tau_j2, 3),
            "j2_cont_rating_nm": J2_CONT_NM,
            "j2_pass": tau_j2 <= J2_CONT_NM,
            "tau_j3_grav_500g_nm": round(tau_j3, 3),
            "j3_cont_rating_nm": J3_CONT_NM,
            "j3_pass": tau_j3 <= J3_CONT_NM,
            "m11_j1_inertia_kgm2": round(m11, 5),
            "tau_j1_90deg_1s_nm": round(slew_nm, 3),
            "j1_cont_rating_nm": J1_CONT_NM,
            "j1_peak_rating_nm": J1_PEAK_NM,
            "j1_rms_25pct_duty_nm": round(slew_nm * 0.5, 3),
            "j1_pass": (slew_nm <= J1_PEAK_NM) and ((slew_nm * 0.5) <= J1_CONT_NM),
            "h3_m_eff_lateral_kg": round(m_eff_y, 4),
            "h3_force_lateral_0p5mps_n": round(h3_n, 2),
            "h3_m_eff_sagittal_kg": round(m_eff_z, 4),
            "h3_force_sagittal_0p5mps_n": round(h3_sagittal_0p5_n, 2),
            "h3_force_sagittal_1p0mps_500g_n": round(h3_sagittal_1p0_n, 2),
            "h3_limit_n": H3_CEILING_N,
            "h3_pass_at_0p5mps": (h3_n <= H3_CEILING_N) and (h3_sagittal_0p5_n <= H3_CEILING_N),
            "h3_pass_at_1p0mps_500g": h3_sagittal_1p0_n <= H3_CEILING_N,
            "system_com_x_500g_mm": round(com_x_500 * 1000.0, 2),
            "system_com_x_unloaded_mm": round(com_x_unload * 1000.0, 2),
            "tip_margin_unclamped_500g_mm": round(tip_margin_mm, 2),
            "tip_margin_unclamped_0g_mm": round(tip_margin_unloaded_mm, 2),
            "tips_over_unloaded_0g": tip_margin_unloaded_mm < 0.0,
            "requires_bench_clamp_for_all_ops": (tip_margin_mm < 0.0) or (tip_margin_unloaded_mm < 0.0),
            "clamp_pull_at_100mm_n": round(clamp_pull_n, 2),
        },
        "zero_weld_action_rollout": {
            "mjEQ_WELD_active": weld_steps,
            "frames_recorded": len(frames),
            "duration_s": round(step_count * mt.opt.timestep, 2),
            "peak_tau_j2_nm": round(pk_j2_task, 3),
            "peak_tau_j3_nm": round(pk_j3_task, 3),
            "task1_cube_stack_pass": bool(cube_ok),
            "task1_cube_xy_err_mm": round(cube_xy_err, 2),
            "task1_cube_final_z_mm": round(float(c_end[2]) * 1000.0, 2),
            "task2_pin_insert_pass": bool(pin_ok),
            "task2_pin_xy_err_mm": round(pin_xy_err, 2),
            "task2_pin_final_z_mm": round(float(p_end[2]) * 1000.0, 2),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json-out", type=Path, default=SIM_DIR / "concept_c_physics_results.json")
    ap.add_argument("--rollout-out", type=Path, default=None)
    args = ap.parse_args()
    res = run_audit_and_rollout(rollout_out=args.rollout_out)
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
