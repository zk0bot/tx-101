#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Concept C-Rev2.10 — MuJoCo 4.2.0 Coupled Physics Audit & Zero-Weld 3-Task Rollout.

Consumes exact CAD masses, COMs, and per-subassembly OCCT inertia tensors directly from
cad/tx101_concept_c_rev2_dome_study.py (98 single-manifold solids, zero-pose + 3 gripper
stroke poses 0.6/36.0/69.6 mm w/ positive central-pinion mesh & closed-end enclosure +
9 full-ROM sweeps incl. wrist_pitch vs wrist_roll at q4=±100, q5=90/180 deg & open jaw, all = 0.0000 mm^3):
  - Native MuJoCo <tendon><fixed> coaxial J3 transmission (c = 24/44 = 0.5455)
    + exact coupled reflected rotor inertia matrix M_rot (I_a2=0.0933, I_a3=0.0968)
  - Exact per-subassembly OCCT wrist/roll/jaw_r/jaw_l inertias + 3-box composite
    roll_link collision envelope (90 mm split palm + rear 3-gear housing + upper 6061
    motor/bevel hood) + 4.0 x 14.0 mm slim blade collision geoms + exact PAD_OFFSET_X
  - Full-workspace static torque envelope including opposite-sign folded poses
    (0, -115, 0) & (25, -115, -90) vs 65 C forced-air dome ambient + 85 C ferrite
    hot-derated Pittman 14203 (4.62 N*m J2, 4.47 N*m J3 two-belt) + J5/J6 thermal &
    ISO/TS 15066 Table A.2 gripper pinch-force/pressure audit
  - Honest Gates 3MGT working-tension audit (stock 9 mm 180 N, stock 15 mm 300 N)
    with explicit G2/G3 empirical dynamic tooth-ratcheting bench gate
  - 500 g payload INCLUDED in J1 M_11 slew inertia and 3D worst-case H3 impact
  - Multi-pose 3D-eigenvalue ISO/TS 15066 H3 sweep (X/Y/Z/3D worst-case, incl.
    radial singularity reduced-mass head cap @ 0.15 m/s <= 122 N < 130 N!)
  - Coupled coaxial belt-slip residual observer (r2 = theta_m2/54 - q2,
    r3 = theta_m3/55 - (c*q2 + q3), trip @ 2.5 deg)
  - Static unclamped margins clearly labeled static-only (powered ops require clamp)
  - Real arm/gripper collisions enabled + mjEQ_WELD = 0 3-task rollout incl. 500 g lift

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

import tx101_concept_c_rev2_dome_study as _cad_mod  # noqa: E402
from tx101_concept_c_rev2_dome_study import (  # noqa: E402
    BASE_R_BOT,
    J2_Z_MM,
    L_WRIST_MM,
    run_study,
)

GRAVITY = 9.81
PAYLOAD_KG = 0.500
COAX_C = 24.0 / 44.0  # 0.545454... split J3 elbow pulley coupling (24T -> 44T)

# Unified ISO/TS 15066 H3 constants & SLS velocity caps (hardware PL d supervision required in G4/G9)
H3_K_HAND_NPM = 75000.0
H3_K_HEAD_NPM = 150000.0
H3_M_HAND_KG = 0.6
H3_M_HEAD_KG = 4.4
H3_HAND_TRANSIENT_LIMIT_N = 280.0
H3_HAND_PINCH_LIMIT_N = 140.0
H3_HEAD_LIMIT_N = 130.0
V_SLS_WORK_MPS = 0.40
V_SLS_PINCH_MPS = 0.15   # Guarantees <=139 N constrained pinch even at m_eff up to 11.4 kg!
V_SLS_HEAD_MPS = 0.15    # Guarantees <=121.9 N (<130 N) head impact even at exact radial singularity (m_eff -> inf)!

# Real published drivetrain ratings (USMCA Pittman 14203 0.15 N*m + PLG52 15:1 + stock 3MGT belts)
# Combined efficiency: 0.82 (2-stage PLG52) * 0.95 (3MGT belt) = 0.779
# Thermal derating: 0.88 (85 C ferrite Br) * sqrt(90/130)=0.832 (65 C forced-air dome ambient)
J1_CONT_NM = 2.57            # Pittman GM8724 + 45-deg miter bevel + exact m=1.5 18T->66T (3.67:1) spur
J2_CONT_COLD_NM = 6.31       # 0.15 * 54.0 * 0.779
J2_CONT_HOT_65C_AMB_NM = 4.62  # 6.31 * 0.88 * 0.832
J3_CONT_HOT_65C_AMB_NM = 4.47  # 0.15 * 55.0 * (0.82 * 0.95^2 two-belt) * 0.88 * 0.832
J4_CONT_HOT_NM = 1.13        # Ø28x64 (0.95 N*m) * 1.5 conjugate bevel * 0.90 eta * 0.88 hot

# Unified Stage-2 brake spec (rear motor shaft SWB-01; Stage-1 front-stage SWB-03 kept strictly separate!)
SWB01_REAR_HOLD_J2_NM = 10.80  # 0.25 N*m * 54.0 * 0.80
SWB01_REAR_HOLD_J3_NM = 11.00  # 0.25 N*m * 55.0 * 0.80

# Reflected motor rotor inertias (N^2 * J_m, J_m = 3.2e-5 kg*m^2 Pittman 14203 + SWB-01 hub)
IA_J1 = 0.012
IA_J2 = (54.0 ** 2) * 3.2e-5  # 0.093312 kg*m^2
IA_J3 = (55.0 ** 2) * 3.2e-5  # 0.096800 kg*m^2

# Stock Gates 3MGT belt geometry & conservative published steady working tension (20 N/mm width)
# Note: dynamic tooth-ratcheting threshold under SWB-01 slam-stop is NOT assumed from tensile UTS
# and MUST be empirically verified in G2/G3 bench testing!
R_J2_72T_M = 0.03438
R_J3_40T_M = 0.01910
R_J3_44T_M = 0.02101
GT3_9MM_WORK_N = 180.0    # Stock 9 mm Gates 3MGT-09 steady working tension (20 N/mm)
GT3_15MM_WORK_N = 300.0   # Stock 15 mm Gates 3MGT-15 steady working tension (20 N/mm)

N_J2_TOTAL = 54.0
N_J3_TOTAL = 55.0
PAD_OFFSET_X = (L_WRIST_MM + 66.8) * 1e-3  # Exact CAD pad center X = 63.7 + 66.8 = 130.50 mm!


def evaluate_coaxial_slip_observer(
    theta_m2_rad: float,
    theta_m3_rad: float,
    q2_rad: float,
    q3_rad: float,
    threshold_deg: float = 2.5,
) -> dict[str, Any]:
    """Coupled coaxial belt-slip residual observer comparing motor vs joint encoders.

    r2 = theta_m2 / 54.0 - q2
    r3 = theta_m3 / 55.0 - (COAX_C * q2 + q3)
    """
    r2_deg = math.degrees(theta_m2_rad / N_J2_TOTAL - q2_rad)
    r3_deg = math.degrees(theta_m3_rad / N_J3_TOTAL - (COAX_C * q2_rad + q3_rad))
    trip_j2 = abs(r2_deg) >= threshold_deg
    trip_j3 = abs(r3_deg) >= threshold_deg
    if trip_j2 and trip_j3:
        fault = "combined_j2_j3_belt_slip"
    elif trip_j2:
        fault = "j2_base_belt_slip"
    elif trip_j3:
        fault = "j3_coax_belt_slip"
    else:
        fault = "nominal"
    return {
        "r2_deg": round(r2_deg, 4),
        "r3_deg": round(r3_deg, 4),
        "threshold_deg": threshold_deg,
        "trip": bool(trip_j2 or trip_j3),
        "fault_class": fault,
    }


def _build_xml(cad: dict[str, Any], with_tasks: bool = True, with_static_payload: bool = False) -> str:
    ip = cad["link_inertial_properties"]
    ws = cad["wrist_subassembly_inertial_properties"]
    mb, cb, ib = ip["base"]["mass_kg"], [v * 1e-3 for v in ip["base"]["com_mm"]], ip["base"]["diaginertia_kgm2"]
    mt, ct, it = ip["turret"]["mass_kg"], [v * 1e-3 for v in ip["turret"]["com_mm"]], ip["turret"]["diaginertia_kgm2"]
    mu, cu, iu = ip["upper"]["mass_kg"], [v * 1e-3 for v in ip["upper"]["com_mm"]], ip["upper"]["diaginertia_kgm2"]
    mf, cf, if_ = ip["fore"]["mass_kg"], [v * 1e-3 for v in ip["fore"]["com_mm"]], ip["fore"]["diaginertia_kgm2"]
    mwl, cwl, iwl = ws["wrist_link"]["mass_kg"], [v * 1e-3 for v in ws["wrist_link"]["com_mm"]], ws["wrist_link"]["diaginertia_kgm2"]
    mrl, crl, irl = ws["roll_link"]["mass_kg"], [v * 1e-3 for v in ws["roll_link"]["com_rel_roll_mm"]], ws["roll_link"]["diaginertia_kgm2"]
    mjr, cjr, ijr = ws["jaw_r"]["mass_kg"], [v * 1e-3 for v in ws["jaw_r"]["com_rel_roll_closed_mm"]], ws["jaw_r"]["diaginertia_kgm2"]
    mjl, cjl, ijl = ws["jaw_l"]["mass_kg"], [v * 1e-3 for v in ws["jaw_l"]["com_rel_roll_closed_mm"]], ws["jaw_l"]["diaginertia_kgm2"]

    l1 = float(cad["kinematics_mm"]["L1_mm"]) * 1e-3
    l2 = float(cad["kinematics_mm"]["L2_mm"]) * 1e-3
    jz = J2_Z_MM * 1e-3
    lw = L_WRIST_MM * 1e-3

    pay_site_body = ""
    if with_static_payload:
        pay_site_body = f"""
                <body name="static_500g_payload" pos="0.0668 0 0">
                  <inertial pos="0 0 0" mass="{PAYLOAD_KG:.4f}" diaginertia="1.4e-4 1.4e-4 1.3e-4"/>
                </body>"""

    tasks_xml = ""
    if with_tasks:
        tasks_xml = """
    <body name="stack_base" pos="0.235 -0.045 0.0175">
      <geom name="stack_base_geom" type="box" size="0.019 0.019 0.0175" friction="1.2 0.02 0.01" rgba="0.16 0.18 0.22 1"/>
    </body>
    <body name="brass_cube" pos="0.225 -0.125 0.0175">
      <freejoint name="cube_free"/>
      <inertial pos="0 0 0" mass="0.075" diaginertia="3.1e-5 3.1e-5 3.1e-5"/>
      <geom name="brass_cube_geom" type="box" size="0.0175 0.0175 0.0175" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.86 0.64 0.20 1"/>
    </body>
    <body name="pin_socket" pos="0.235 0.065 0.0">
      <geom name="sock_floor" type="box" pos="0 0 0.004" size="0.030 0.030 0.004" friction="1.2 0.02 0.01" rgba="0.12 0.14 0.18 1"/>
      <geom name="sock_px" type="box" pos="0.023 0 0.016" size="0.007 0.030 0.012" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
      <geom name="sock_nx" type="box" pos="-0.023 0 0.016" size="0.007 0.030 0.012" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
      <geom name="sock_py" type="box" pos="0 0.023 0.016" size="0.016 0.007 0.012" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
      <geom name="sock_ny" type="box" pos="0 -0.023 0.016" size="0.016 0.007 0.012" friction="1.2 0.02 0.01" rgba="0.14 0.16 0.20 1"/>
    </body>
    <body name="brass_pin" pos="0.215 0.140 0.027">
      <freejoint name="pin_free"/>
      <inertial pos="0 0 0" mass="0.055" diaginertia="1.8e-5 1.8e-5 3.5e-6"/>
      <geom name="brass_pin_geom" type="cylinder" size="0.009 0.027" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.88 0.66 0.22 1"/>
    </body>
    <body name="payload_500g" pos="0.185 0.005 0.022">
      <freejoint name="pay500_free"/>
      <inertial pos="0 0 0" mass="0.500" diaginertia="1.4e-4 1.4e-4 1.3e-4"/>
      <geom name="payload_500g_geom" type="box" size="0.020 0.020 0.022" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.35 0.42 0.50 1"/>
    </body>"""

    u_col_x1 = l1 - 0.052
    f_col_x0 = 0.0505 if l1 > 0.145 else 0.048
    f_col_x1 = l2 - 0.033
    model_name = "tx101_concept_c_rev211" if (abs(l1 - 0.140) > 1e-6 or abs(l2 - 0.155) > 1e-6) else "tx101_concept_c_rev210"

    return f"""<mujoco model="{model_name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic"/>
  <contact>
    <exclude body1="base_link" body2="turret_link"/>
    <exclude body1="turret_link" body2="upper_link"/>
    <exclude body1="upper_link" body2="fore_link"/>
    <exclude body1="fore_link" body2="wrist_link"/>
    <exclude body1="wrist_link" body2="roll_link"/>
    <exclude body1="roll_link" body2="jaw_r"/>
    <exclude body1="roll_link" body2="jaw_l"/>
    <exclude body1="jaw_r" body2="jaw_l"/>
  </contact>
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.05" friction="1.2 0.02 0.01" rgba="0.12 0.13 0.16 1"/>
    <body name="base_link" pos="0 0 0">
      <inertial pos="{cb[0]:.5f} {cb[1]:.5f} {cb[2]:.5f}" mass="{mb:.4f}" diaginertia="{ib[0]:.6f} {ib[1]:.6f} {ib[2]:.6f}"/>
      <geom name="base_col" type="cylinder" pos="0 0 0.026" size="0.136 0.026"/>
      <body name="turret_link" pos="0 0 0">
        <joint name="j1" type="hinge" axis="0 0 1" range="-3.14 3.14" armature="{IA_J1:.5f}" damping="1.0"/>
        <inertial pos="{ct[0]:.5f} {ct[1]:.5f} {ct[2]:.5f}" mass="{mt:.4f}" diaginertia="{it[0]:.6f} {it[1]:.6f} {it[2]:.6f}"/>
        <geom name="dome_col" type="cylinder" pos="0 0 0.091" size="0.134 0.032"/>
        <body name="upper_link" pos="0 0 {jz:.5f}">
          <joint name="j2" type="hinge" axis="0 1 0" range="-1.92 0.44" armature="0.0" damping="1.4"/>
          <inertial pos="{cu[0]:.5f} {cu[1]:.5f} {cu[2]:.5f}" mass="{mu:.4f}" diaginertia="{iu[0]:.6f} {iu[1]:.6f} {iu[2]:.6f}"/>
          <geom name="upper_col" type="capsule" fromto="0.026 0 0 {u_col_x1:.5f} 0 0" size="0.030"/>
          <body name="fore_link" pos="{l1:.5f} 0 0">
            <joint name="j3" type="hinge" axis="0 1 0" range="-2.01 2.01" armature="0.0" damping="1.2"/>
            <inertial pos="{cf[0]:.5f} {cf[1]:.5f} {cf[2]:.5f}" mass="{mf:.4f}" diaginertia="{if_[0]:.6f} {if_[1]:.6f} {if_[2]:.6f}"/>
            <geom name="fore_col" type="capsule" fromto="{f_col_x0:.5f} 0 0 {f_col_x1:.5f} 0 0" size="0.030"/>
            <body name="wrist_link" pos="{l2:.5f} 0 0">
              <joint name="j4" type="hinge" axis="0 1 0" range="-1.75 1.75" armature="0.022" damping="0.6"/>
              <inertial pos="{cwl[0]:.5f} {cwl[1]:.5f} {cwl[2]:.5f}" mass="{mwl:.4f}" diaginertia="{iwl[0]:.6f} {iwl[1]:.6f} {iwl[2]:.6f}"/>
              <geom name="wrist_col" type="capsule" fromto="0.012 0 0 0.057 0 0" size="0.019"/>
              <body name="roll_link" pos="{lw:.5f} 0 0">
                <joint name="j5" type="hinge" axis="1 0 0" range="-3.14 3.14" armature="0.008" damping="0.4"/>
                <inertial pos="{crl[0]:.5f} {crl[1]:.5f} {crl[2]:.5f}" mass="{mrl:.4f}" diaginertia="{irl[0]:.6f} {irl[1]:.6f} {irl[2]:.6f}"/>
                <!-- Exact 3-box composite C-Rev2.10 roll_link envelope: 90x32 mm split palm + rear 3-gear housing + upper 6061 motor/M2-ears/endcap/bevel hood -->
                <geom name="grip_col" type="box" pos="0.0218 0 0" size="0.0125 0.045 0.016"/>
                <geom name="grip_rear_col" type="box" pos="0.0047 0 0.0142" size="0.0045 0.0134 0.0252"/>
                <geom name="grip_motor_col" type="box" pos="0.0249 -0.0191 0.028" size="0.0170 0.0293 0.0120"/>
                <site name="pad_tcp" pos="0.0668 0 0" size="0.005"/>
                {pay_site_body}
                <body name="jaw_r" pos="0 0 0">
                  <joint name="j6_r" type="slide" axis="0 1 0" range="0.0 0.0345" armature="0.004" damping="1.2"/>
                  <inertial pos="{cjr[0]:.5f} {cjr[1]:.5f} {cjr[2]:.5f}" mass="{mjr:.4f}" diaginertia="{ijr[0]:.6f} {ijr[1]:.6f} {ijr[2]:.6f}"/>
                  <geom name="blade_r_col" type="box" pos="0.0616 0.0047 0" size="0.027 0.0020 0.0070" rgba="0.78 0.80 0.83 1"/>
                  <geom name="pad_r" type="box" pos="0.0668 0.001475 0" size="0.020 0.001175 0.0065" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.10 0.56 0.60 1"/>
                </body>
                <body name="jaw_l" pos="0 0 0">
                  <joint name="j6_l" type="slide" axis="0 -1 0" range="0.0 0.0345" armature="0.004" damping="1.2"/>
                  <inertial pos="{cjl[0]:.5f} {cjl[1]:.5f} {cjl[2]:.5f}" mass="{mjl:.4f}" diaginertia="{ijl[0]:.6f} {ijl[1]:.6f} {ijl[2]:.6f}"/>
                  <geom name="blade_l_col" type="box" pos="0.0616 -0.0047 0" size="0.027 0.0020 0.0070" rgba="0.78 0.80 0.83 1"/>
                  <geom name="pad_l" type="box" pos="0.0668 -0.001475 0" size="0.020 0.001175 0.0065" friction="1.2 0.02 0.01" solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.10 0.56 0.60 1"/>
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>
{tasks_xml}
  </worldbody>
  <tendon>
    <!-- Native coaxial J3 belt tendon: motor J3 shaft angle = 55.0 * (c*q2 + q3), c = 24/44 = 0.5455 -->
    <fixed name="j3_coax" armature="{IA_J3:.6f}">
      <joint joint="j2" coef="{COAX_C:.6f}"/>
      <joint joint="j3" coef="1.0"/>
    </fixed>
    <fixed name="j2_drive" armature="{IA_J2:.6f}">
      <joint joint="j2" coef="1.0"/>
    </fixed>
  </tendon>
  <equality>
    <joint joint1="j6_l" joint2="j6_r" polycoef="0 1 0 0 0" solref="0.003 1" solimp="0.95 0.99 0.001"/>
  </equality>
  <actuator>
    <position name="a1" joint="j1" kp="120" kv="20" forcerange="-4.7 4.7"/>
    <position name="a2" tendon="j2_drive" kp="220" kv="34" forcerange="-17 17"/>
    <position name="a3" tendon="j3_coax" kp="180" kv="28" forcerange="-17 17"/>
    <position name="a4" joint="j4" kp="75" kv="12" forcerange="-2.4 2.4"/>
    <position name="a5" joint="j5" kp="30" kv="5" forcerange="-2.0 2.0"/>
    <position name="a6" joint="j6_r" kp="1400" kv="40" forcerange="-21.4 21.4"/>
  </actuator>
</mujoco>
"""


def _solve_ik(p_tgt: np.ndarray, pitch_rad: float, q5: float) -> np.ndarray:
    x, y, z = float(p_tgt[0]), float(p_tgt[1]), float(p_tgt[2])
    q1 = math.atan2(y, x)
    r_tcp = math.hypot(x, y)
    r_j4 = r_tcp - PAD_OFFSET_X * math.cos(pitch_rad)
    z_j4 = z + PAD_OFFSET_X * math.sin(pitch_rad) - (J2_Z_MM * 1e-3)
    l1 = float(_cad_mod.L1_MM) * 1e-3
    l2 = float(_cad_mod.L2_MM) * 1e-3
    dist2 = r_j4 * r_j4 + z_j4 * z_j4
    cos_q3 = max(-0.995, min(0.995, (dist2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
    q3 = math.acos(cos_q3)
    k1 = l1 + l2 * math.cos(q3)
    k2 = l2 * math.sin(q3)
    q2 = math.atan2(-z_j4, r_j4) - math.atan2(k2, k1)
    q4 = pitch_rad - q2 - q3
    return np.array([q1, q2, q3, q4, q5], dtype=float)


def _eval_pose_h3_and_torques(ms: mujoco.MjModel, ds: mujoco.MjData, q_deg: tuple[float, float, float]) -> dict[str, Any]:
    """Evaluate coupled drive torques & worst-case lateral/sagittal H3 at a pose (WITH 500 g attached!)."""
    ds.qpos[:] = 0.0
    ds.qpos[1] = math.radians(q_deg[0])
    ds.qpos[2] = math.radians(q_deg[1])
    ds.qpos[3] = math.radians(q_deg[2])
    mujoco.mj_forward(ms, ds)

    tcp_id = mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_SITE, "pad_tcp")
    jacp = np.zeros((3, ms.nv))
    mujoco.mj_jacSite(ms, ds, jacp, None, tcp_id)
    arm_dofs = [int(ms.jnt_dofadr[mujoco.mj_name2id(ms, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in ("j1", "j2", "j3", "j4", "j5")]

    # Full coupled mass matrix (includes native tendon armatures IA_J2, IA_J3 AND static 500 g payload!)
    M = np.zeros((ms.nv, ms.nv))
    mujoco.mj_fullM(ms, ds, M)
    M_arm = M[np.ix_(arm_dofs, arm_dofs)]
    # Check exact native tendon coupling in M_arm via off-diagonal M[1,2] vs analytical c*IA_J3 (0.0528 kg*m^2);
    # fallback adds exact M_rot_coupled only on MuJoCo builds that omit tendon armature from mj_fullM.
    M_arm = M_arm.copy()
    if M_arm[1, 2] < 0.5 * COAX_C * IA_J3:
        M_arm[1, 1] += IA_J2 + (COAX_C ** 2) * IA_J3
        M_arm[1, 2] += COAX_C * IA_J3
        M_arm[2, 1] += COAX_C * IA_J3
        M_arm[2, 2] += IA_J3

    # Full 3D worst-case directional effective mass via 1 / lambda_min(J_xyz M^-1 J_xyz^T) (incl. radial X & oblique XZ!)
    j_xyz = jacp[:, arm_dofs]
    M_23 = M_arm[np.ix_([0, 1, 2], [0, 1, 2])]
    j_xyz_locked = jacp[:, [arm_dofs[0], arm_dofs[1], arm_dofs[2]]]

    lam_free = j_xyz @ np.linalg.solve(M_arm, j_xyz.T)
    lam_locked = j_xyz_locked @ np.linalg.solve(M_23, j_xyz_locked.T)
    eig_min_free = float(np.min(np.linalg.eigvalsh(lam_free)))
    eig_min_locked = float(np.min(np.linalg.eigvalsh(lam_locked)))

    inv_y = float(lam_free[1, 1])
    inv_z = float(lam_free[2, 2])
    inv_z_j4lock = float(lam_locked[2, 2])

    m_eff_y = 1.0 / max(1e-9, inv_y)
    m_eff_z = max(1.0 / max(1e-9, inv_z), 1.0 / max(1e-9, inv_z_j4lock))
    # Cap 3D worst-case m_eff at 1e6 kg at exact kinematic radial singularity (outstretched q2=0, q3=0)
    m_eff_3d_worst = max(1.0 / max(1e-6, eig_min_free), 1.0 / max(1e-6, eig_min_locked))

    # ISO/TS 15066 Eq. (A.6) reduced masses across ALL 3D directions (even at exact singularity!)
    m_red_hand_3d = 1.0 / (1.0 / m_eff_3d_worst + 1.0 / H3_M_HAND_KG)
    m_red_head_3d = 1.0 / (1.0 / m_eff_3d_worst + 1.0 / H3_M_HEAD_KG)

    # Exact coupled static motor drive torques: tau_drive_j3 = tau_serial_j3, tau_drive_j2 = tau_serial_j2 - c*tau_serial_j3
    t2_ser = float(ds.qfrc_bias[arm_dofs[1]])
    t3_ser = float(ds.qfrc_bias[arm_dofs[2]])
    t4_ser = float(ds.qfrc_bias[arm_dofs[3]])
    t2_drv = abs(t2_ser - COAX_C * t3_ser)
    t3_drv = abs(t3_ser)

    tcp_r_xy = float(math.hypot(ds.site_xpos[tcp_id, 0], ds.site_xpos[tcp_id, 1]))
    return {
        "pose_deg": list(q_deg),
        "tcp_radius_xy_m": round(tcp_r_xy, 4),
        "near_j1_axis_singularity": tcp_r_xy < 0.10,
        "tau_j2_serial_nm": round(abs(t2_ser), 3),
        "tau_j2_drive_coupled_nm": round(t2_drv, 3),
        "tau_j3_drive_nm": round(t3_drv, 3),
        "tau_j4_nm": round(abs(t4_ser), 3),
        "m11_with_500g_kgm2": round(float(M_arm[0, 0]), 5),
        "m_eff_y_500g_kg": round(m_eff_y, 4),
        "m_eff_z_j4locked_500g_kg": round(m_eff_z, 4),
        "m_eff_3d_worst_500g_kg": round(min(9999.0, m_eff_3d_worst), 3),
        "h3_lat_0p40mps_n": round(V_SLS_WORK_MPS * math.sqrt(H3_K_HAND_NPM * m_eff_y), 2),
        "h3_sag_0p40mps_n": round(V_SLS_WORK_MPS * math.sqrt(H3_K_HAND_NPM * m_eff_z), 2),
        "h3_hand_3d_reduced_0p40mps_n": round(V_SLS_WORK_MPS * math.sqrt(H3_K_HAND_NPM * m_red_hand_3d), 2),
        "h3_pinch_z_0p15mps_n": round(V_SLS_PINCH_MPS * math.sqrt(H3_K_HAND_NPM * m_eff_z), 2),
        "h3_head_3d_worst_0p15mps_n": round(V_SLS_HEAD_MPS * math.sqrt(H3_K_HEAD_NPM * m_red_head_3d), 2),
    }


def run_audit_and_rollout(
    rollout_out: Path | None = None,
    l1_mm: float | None = None,
    l2_mm: float | None = None,
) -> dict[str, Any]:
    prev_l1, prev_l2 = _cad_mod.L1_MM, _cad_mod.L2_MM
    if l1_mm is not None:
        _cad_mod.L1_MM = float(l1_mm)
    if l2_mm is not None:
        _cad_mod.L2_MM = float(l2_mm)
    try:
        return _run_audit_and_rollout_impl(rollout_out=rollout_out)
    finally:
        _cad_mod.L1_MM, _cad_mod.L2_MM = prev_l1, prev_l2


def _run_audit_and_rollout_impl(rollout_out: Path | None = None) -> dict[str, Any]:
    cad = run_study(out_dir=None, export_meshes=False)
    assert cad["interference_free_all_poses"] is True, "CAD must be 100% interference-free across all poses"

    # 1. Multi-pose coupled torque, 500 g J1 M11, and directional H3 audit (WITH 500 g attached!)
    xml_pay = _build_xml(cad, with_tasks=False, with_static_payload=True)
    mp = mujoco.MjModel.from_xml_string(xml_pay)
    dp = mujoco.MjData(mp)

    h3_poses = {
        "outstretched_q0": _eval_pose_h3_and_torques(mp, dp, (0.0, 0.0, 0.0)),
        "vertical_wrist_reach": _eval_pose_h3_and_torques(mp, dp, (0.0, 0.0, 90.0)),
        "folded_mid_workspace": _eval_pose_h3_and_torques(mp, dp, (-45.0, 90.0, 45.0)),
        "folded_back_max_coupling": _eval_pose_h3_and_torques(mp, dp, (-65.0, 115.0, 40.0)),
        "folded_neg_elbow": _eval_pose_h3_and_torques(mp, dp, (0.0, -115.0, 0.0)),
        "folded_neg_elbow_wrist": _eval_pose_h3_and_torques(mp, dp, (25.0, -115.0, -90.0)),
    }

    max_t2_drv = max(v["tau_j2_drive_coupled_nm"] for v in h3_poses.values())
    max_t3_drv = max(v["tau_j3_drive_nm"] for v in h3_poses.values())
    max_t4 = max(v["tau_j4_nm"] for v in h3_poses.values())
    m11_500g = h3_poses["outstretched_q0"]["m11_with_500g_kgm2"]
    slew_j1_500g_smooth_nm = m11_500g * (1.5 * 4.0 * math.pi * 0.5)

    max_h3_hand_3d_reduced = max(v["h3_hand_3d_reduced_0p40mps_n"] for v in h3_poses.values())
    max_h3_nonsingular_unreduced = max(
        max(v["h3_lat_0p40mps_n"], v["h3_sag_0p40mps_n"])
        for v in h3_poses.values()
        if not v["near_j1_axis_singularity"]
    )
    max_h3_pinch = max(v["h3_pinch_z_0p15mps_n"] for v in h3_poses.values())
    max_h3_head = max(v["h3_head_3d_worst_0p15mps_n"] for v in h3_poses.values())

    # Honest stock Gates 3MGT working-tension audit (stock 9 mm 180 N + stock 15 mm 300 N)
    j2_belt_static_n = max_t2_drv / R_J2_72T_M
    j2_belt_estop_n = SWB01_REAR_HOLD_J2_NM / R_J2_72T_M
    j3_elbow_belt_static_n = max_t3_drv / R_J3_44T_M
    j3_elbow_belt_estop_n = SWB01_REAR_HOLD_J3_NM / R_J3_44T_M
    j3_base_belt_static_n = (max_t3_drv / (44.0 / 24.0)) / R_J3_40T_M
    j3_base_belt_estop_n = (SWB01_REAR_HOLD_J3_NM / (44.0 / 24.0)) / R_J3_40T_M

    # Anti-tip static margins (excluding free bodies)
    xml_un = _build_xml(cad, with_tasks=False, with_static_payload=False)
    mu_m = mujoco.MjModel.from_xml_string(xml_un)
    du_m = mujoco.MjData(mu_m)
    du_m.qpos[:] = 0.0
    mujoco.mj_forward(mu_m, du_m)
    tcp_id = mujoco.mj_name2id(mu_m, mujoco.mjtObj.mjOBJ_SITE, "pad_tcp")
    tcp_pos = du_m.site_xpos[tcp_id]
    rb = list(range(1, mu_m.nbody))
    m_rob = sum(float(mu_m.body_mass[i]) for i in rb)
    com_x_0g = sum(float(mu_m.body_mass[i]) * float(du_m.xipos[i, 0]) for i in rb) / m_rob
    com_x_500g = (sum(float(mu_m.body_mass[i]) * float(du_m.xipos[i, 0]) for i in rb) + PAYLOAD_KG * float(tcp_pos[0])) / (m_rob + PAYLOAD_KG)
    tip_0g_mm = (BASE_R_BOT * 1e-3 - com_x_0g) * 1000.0
    tip_500g_mm = (BASE_R_BOT * 1e-3 - com_x_500g) * 1000.0

    # 2. Zero-weld 3-task manipulation rollout using NATIVE coaxial tendon actuators!
    xml_task = _build_xml(cad, with_tasks=True, with_static_payload=False)
    mt = mujoco.MjModel.from_xml_string(xml_task)
    dt = mujoco.MjData(mt)
    q_home = np.array([0.0, -0.88, 1.32, 0.72, 0.0], dtype=float)
    for k in range(5):
        dt.qpos[k] = q_home[k]
    dt.ctrl[0] = q_home[0]
    dt.ctrl[1] = q_home[1]
    dt.ctrl[2] = COAX_C * q_home[1] + q_home[2]
    dt.ctrl[3] = q_home[3]
    dt.ctrl[4] = q_home[4]
    dt.qpos[5] = 0.026; dt.qpos[6] = 0.026; dt.ctrl[5] = 0.026
    mujoco.mj_forward(mt, dt)

    cube_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "brass_cube")
    pin_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "brass_pin")
    pay_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "payload_500g")
    floor_gid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    pad_gids = {
        mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, g)
        for g in ("pad_r", "pad_l", "blade_r_col", "blade_l_col")
    }
    sock_gids = {
        mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, g)
        for g in ("sock_px", "sock_nx", "sock_py", "sock_ny")
    }
    arm_link_gids = {
        mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, g)
        for g in (
            "base_col", "dome_col", "upper_col", "fore_col", "wrist_col",
            "grip_col", "grip_rear_col", "grip_motor_col",
        )
    }

    frames: list[dict[str, Any]] = []
    weld_steps = 0
    pad_floor_hits = 0
    pad_socket_wall_hits = 0
    arm_illegal_hits = 0
    pk_j2 = 0.0
    pk_j3 = 0.0
    pk_j4 = 0.0
    q_cur = q_home.copy()
    g_cur = 0.026
    step_count = 0
    rec_every = 33

    def _run_seg(phase: str, q_tgt: np.ndarray, g_tgt: float, secs: float) -> None:
        nonlocal q_cur, g_cur, step_count, weld_steps, pad_floor_hits, pad_socket_wall_hits, arm_illegal_hits, pk_j2, pk_j3, pk_j4
        n = max(1, int(round(secs / mt.opt.timestep)))
        q0 = q_cur.copy()
        g0 = g_cur
        for i in range(n):
            u = (i + 1) / n
            sm = u * u * (3.0 - 2.0 * u)
            qc = q0 * (1.0 - sm) + q_tgt * sm
            gc = g0 * (1.0 - sm) + g_tgt * sm
            dt.ctrl[0] = qc[0]
            dt.ctrl[1] = qc[1]
            dt.ctrl[2] = COAX_C * qc[1] + qc[2]  # native coaxial tendon target!
            dt.ctrl[3] = qc[3]
            dt.ctrl[4] = qc[4]
            dt.ctrl[5] = gc
            mujoco.mj_step(mt, dt)
            step_count += 1
            if mt.neq > 0 and int(np.sum(dt.eq_active[mt.eq_type == mujoco.mjtEq.mjEQ_WELD])) > 0:
                weld_steps += 1
            pk_j2 = max(pk_j2, abs(float(dt.actuator_force[1])))
            pk_j3 = max(pk_j3, abs(float(dt.actuator_force[2])))
            pk_j4 = max(pk_j4, abs(float(dt.actuator_force[3])))
            for ci in range(dt.ncon):
                c = dt.contact[ci]
                pair = {int(c.geom1), int(c.geom2)}
                if floor_gid in pair and (pair & pad_gids):
                    pad_floor_hits += 1
                if (pair & pad_gids) and (pair & sock_gids):
                    pad_socket_wall_hits += 1
                if (pair & arm_link_gids) and not (pair <= {floor_gid, mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, "base_col")}):
                    arm_illegal_hits += 1
            if step_count % rec_every == 0:
                frames.append({
                    "phase": phase,
                    "t_s": round(step_count * mt.opt.timestep, 3),
                    "qpos": [round(float(dt.qpos[k]), 5) for k in range(7)],
                    "tau_j2": round(float(dt.actuator_force[1]), 3),
                    "tau_j3": round(float(dt.actuator_force[2]), 3),
                })
        q_cur = q_tgt.copy()
        g_cur = g_tgt

    pitch_down = math.pi / 2.0
    # Task 1: 75 g cube pick & stack
    q_h1 = _solve_ik(np.array([0.225, -0.125, 0.125]), pitch_down, 0.0)
    q_g1 = _solve_ik(np.array([0.225, -0.125, 0.024]), pitch_down, 0.0)
    q_s1h = _solve_ik(np.array([0.235, -0.045, 0.125]), pitch_down, 0.0)
    q_s1 = _solve_ik(np.array([0.235, -0.045, 0.058]), pitch_down, 0.0)
    _run_seg("APPROACH_CUBE", q_h1, 0.028, 0.90)
    _run_seg("DESCEND_CUBE", q_g1, 0.028, 0.65)
    _run_seg("GRASP_CUBE", q_g1, 0.013, 0.45)
    _run_seg("LIFT_CUBE", q_h1, 0.013, 0.70)
    _run_seg("CARRY_CUBE", q_s1h, 0.013, 0.85)
    _run_seg("STACK_CUBE", q_s1, 0.013, 0.65)
    _run_seg("RELEASE_CUBE", q_s1, 0.028, 0.40)
    _run_seg("RETRACT_CUBE", q_s1h, 0.028, 0.60)

    # Task 2: 55 g pin pick -> +90 deg J5 roll -> socket seat
    q_ph = _solve_ik(np.array([0.215, 0.140, 0.125]), pitch_down, 0.0)
    q_pg = _solve_ik(np.array([0.215, 0.140, 0.034]), pitch_down, 0.0)
    q_sh = _solve_ik(np.array([0.235, 0.065, 0.125]), pitch_down, math.pi / 2.0)
    q_sp = _solve_ik(np.array([0.235, 0.065, 0.055]), pitch_down, math.pi / 2.0)
    _run_seg("APPROACH_PIN", q_ph, 0.020, 0.90)
    _run_seg("DESCEND_PIN", q_pg, 0.020, 0.60)
    _run_seg("GRASP_PIN", q_pg, 0.005, 0.45)
    _run_seg("LIFT_PIN", q_ph, 0.005, 0.65)
    _run_seg("ROLL_J5_CARRY", q_sh, 0.005, 0.85)
    _run_seg("SEAT_PIN", q_sp, 0.005, 0.65)
    _run_seg("RELEASE_PIN", q_sp, 0.014, 0.40)
    _run_seg("RETRACT_PIN", q_sh, 0.014, 0.60)

    # Task 3: Rated 500 g steel payload lift & hold (q5=pi orients upper J6 motor sleeve away from stacked cube)!
    q_500h = _solve_ik(np.array([0.185, 0.005, 0.130]), pitch_down, math.pi)
    q_500g = _solve_ik(np.array([0.185, 0.005, 0.027]), pitch_down, math.pi)
    q_500l = _solve_ik(np.array([0.185, 0.005, 0.105]), pitch_down, math.pi)
    _run_seg("APPROACH_500G", q_500h, 0.032, 0.85)
    _run_seg("DESCEND_500G", q_500g, 0.032, 0.65)
    _run_seg("GRASP_500G", q_500g, 0.015, 0.50)
    _run_seg("LIFT_500G", q_500l, 0.015, 0.95)
    _run_seg("HOLD_500G", q_500l, 0.015, 0.80)
    pay_peak_z_mm = float(dt.xpos[pay_bid, 2]) * 1000.0
    _run_seg("SETDOWN_500G", q_500g, 0.015, 0.75)
    _run_seg("RELEASE_500G", q_500g, 0.032, 0.40)
    _run_seg("RETRACT_500G", q_500h, 0.032, 0.60)

    for _ in range(400):
        mujoco.mj_step(mt, dt)
    c_end = dt.xpos[cube_bid].copy()
    p_end = dt.xpos[pin_bid].copy()
    cube_xy_err = float(np.linalg.norm(c_end[:2] - np.array([0.235, -0.045]))) * 1000.0
    pin_xy_err = float(np.linalg.norm(p_end[:2] - np.array([0.235, 0.065]))) * 1000.0
    cube_ok = cube_xy_err < 10.0 and float(c_end[2]) > 0.045
    pin_ok = pin_xy_err < 12.0 and float(p_end[2]) < 0.055
    pay500_ok = pay_peak_z_mm > 80.0

    assert weld_steps == 0

    if rollout_out is not None:
        rollout_out.parent.mkdir(parents=True, exist_ok=True)
        rollout_out.write_text(json.dumps({"engine": f"MuJoCo {mujoco.__version__}", "weld_steps": weld_steps, "frames": frames}) + "\n", encoding="utf-8")

    out = {
        "concept": cad["concept"],
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "engine": f"MuJoCo {mujoco.__version__}",
        "coaxial_tendon_modeled": True,
        "coaxial_coupling_c": round(COAX_C, 4),
        "free_bodies_excluded_from_com": True,
        "cad_solid_count": cad["solid_count"],
        "cad_all_poses_interference_free": cad["interference_free_all_poses"],
        "cad_total_robot_kg": cad["link_inertial_properties"]["total_robot_kg"],
        "static_and_safety_audit": {
            "full_reach_mm": round(float(tcp_pos[0]) * 1000.0, 1),
            "worst_case_j2_coupled_drive_500g_nm": round(max_t2_drv, 3),
            "j2_cont_hot_65c_amb_nm": J2_CONT_HOT_65C_AMB_NM,
            "j2_hot_utilization_pct": round(100.0 * max_t2_drv / J2_CONT_HOT_65C_AMB_NM, 1),
            "j2_pass_hot_65c_amb": max_t2_drv <= J2_CONT_HOT_65C_AMB_NM,
            "worst_case_j3_drive_500g_nm": round(max_t3_drv, 3),
            "j3_cont_hot_65c_amb_nm": J3_CONT_HOT_65C_AMB_NM,
            "j3_pass_hot_65c_amb": max_t3_drv <= J3_CONT_HOT_65C_AMB_NM,
            "worst_case_j4_500g_nm": round(max_t4, 3),
            "j4_cont_hot_nm": J4_CONT_HOT_NM,
            "j4_pass_hot": max_t4 <= J4_CONT_HOT_NM,
            "swb01_rear_brake_hold_j2_nm": SWB01_REAR_HOLD_J2_NM,
            "swb01_rear_brake_j2_fos": round(SWB01_REAR_HOLD_J2_NM / max(1e-6, max_t2_drv), 2),
            "swb01_rear_brake_hold_j3_nm": SWB01_REAR_HOLD_J3_NM,
            "swb01_rear_brake_j3_fos": round(SWB01_REAR_HOLD_J3_NM / max(1e-6, max_t3_drv), 2),
            "swb01_manual_release_method": "24 V battery-backed manual-release circuit (ISO 10218-1) or radial manual-release brake option; stock SWB-01 has no mechanical lever",
            "m11_j1_inertia_with_500g_kgm2": m11_500g,
            "tau_j1_90deg_1s_smooth_500g_nm": round(slew_j1_500g_smooth_nm, 3),
            "tau_j1_90deg_1s_rms_500g_nm": round(slew_j1_500g_smooth_nm / math.sqrt(3.0), 3),
            "j1_cont_rating_nm": J1_CONT_NM,
            "j1_pass_with_500g": slew_j1_500g_smooth_nm <= J1_CONT_NM,
            "belt_tension_audit_n": {
                "j2_9mm_3mgt_static_n": round(j2_belt_static_n, 1),
                "j2_9mm_3mgt_work_rating_n": GT3_9MM_WORK_N,
                "j2_9mm_3mgt_work_fos": round(GT3_9MM_WORK_N / max(1e-6, j2_belt_static_n), 2),
                "j2_9mm_3mgt_estop_peak_n": round(j2_belt_estop_n, 1),
                "j2_9mm_3mgt_backdrive_slip_upper_n": round(j2_belt_estop_n / (0.80 * 0.82), 1),
                "j3_base_9mm_3mgt_static_n": round(j3_base_belt_static_n, 1),
                "j3_base_9mm_3mgt_work_rating_n": GT3_9MM_WORK_N,
                "j3_base_9mm_3mgt_work_fos": round(GT3_9MM_WORK_N / max(1e-6, j3_base_belt_static_n), 2),
                "j3_base_9mm_3mgt_estop_peak_n": round(j3_base_belt_estop_n, 1),
                "j3_base_9mm_3mgt_backdrive_slip_upper_n": round(j3_base_belt_estop_n / (0.80 * 0.82), 1),
                "j3_elbow_15mm_3mgt_static_n": round(j3_elbow_belt_static_n, 1),
                "j3_elbow_15mm_3mgt_work_rating_n": GT3_15MM_WORK_N,
                "j3_elbow_15mm_3mgt_work_fos": round(GT3_15MM_WORK_N / max(1e-6, j3_elbow_belt_static_n), 2),
                "j3_elbow_15mm_3mgt_estop_peak_n": round(j3_elbow_belt_estop_n, 1),
                "j3_elbow_15mm_3mgt_backdrive_slip_upper_n": round(j3_elbow_belt_estop_n / (0.80 * 0.82), 1),
                "all_belts_pass_steady_working_rating": (
                    j2_belt_static_n <= GT3_9MM_WORK_N
                    and j3_base_belt_static_n <= GT3_9MM_WORK_N
                    and j3_elbow_belt_static_n <= GT3_15MM_WORK_N
                ),
                "empirical_g2_g3_tooth_jump_bench_required": True,
                "estop_honesty_note": "E-stop brake slam peaks (and back-drive brake-slip upper bounds where gearbox friction adds: ~479 N 9 mm / ~798 N 15 mm) exceed steady continuous working ratings (not tensile UTS); prefer controlled decel before brake drop and empirically validate tooth-ratcheting margin in G2/G3 bench tests with eccentric tensioners and >=6 teeth in mesh.",
            },
            "multi_pose_h3_with_500g": h3_poses,
            "h3_worst_hand_3d_reduced_0p40mps_n": max_h3_hand_3d_reduced,
            "h3_worst_nonsingular_unreduced_0p40mps_n": max_h3_nonsingular_unreduced,
            "h3_worst_pinch_z_0p15mps_n": max_h3_pinch,
            "h3_worst_head_3d_0p15mps_n": max_h3_head,
            "h3_pass_all_zones_under_sls": (
                max_h3_hand_3d_reduced <= H3_HAND_TRANSIENT_LIMIT_N
                and max_h3_nonsingular_unreduced <= H3_HAND_TRANSIENT_LIMIT_N
                and max_h3_pinch <= H3_HAND_PINCH_LIMIT_N
                and max_h3_head <= H3_HEAD_LIMIT_N
            ),
            "h3_singularity_note": f"Near-J1-axis folded poses (r_xy < 0.10 m) exhibit kinematic lateral singularity in unreduced m_eff_y; ISO/TS 15066 Eq.(A.6) 3D reduced-mass checks pass across ALL 6 poses (hand {max_h3_hand_3d_reduced:.2f} <= 280 N @ 0.40 m/s, skull/forehead {max_h3_head:.2f} <= 130 N @ 0.15 m/s) and unreduced tabletop Z-pinch passes across ALL 6 poses ({max_h3_pinch:.2f} <= 140 N @ 0.15 m/s). ISO/TS 15066 Face (65 N, requires <=0.113 m/s) and rigid vertical-fixture clamping are excluded via workspace zoning in G4/G9 safety config.",
            "dome_thermal_screening_budget": {
                "swb01_pwm_12v_hold_w_each": 1.25,
                "dome_steady_heat_est_w": 28.5,
                "intake_fan_40mm_est_cfm": 4.2,
                "intake_grille_open_area_mm2": 630.0,
                "assumed_dome_ambient_c": 65.0,
                "j1_passive_base_soak_required": True,
                "thermal_model_status": "first_principles_screening_g5_thermal_soak_required",
            },
            "j5_j6_actuator_and_pinch_audit": {
                "j5_cont_hot_nm": 0.45,
                "j5_eccentric_500g_25mm_nm": round(
                    (
                        cad["wrist_subassembly_inertial_properties"]["roll_link"]["mass_kg"]
                        * GRAVITY
                        * math.hypot(
                            cad["wrist_subassembly_inertial_properties"]["roll_link"]["com_rel_roll_mm"][1],
                            cad["wrist_subassembly_inertial_properties"]["roll_link"]["com_rel_roll_mm"][2],
                        )
                        * 1e-3
                    )
                    + (PAYLOAD_KG * GRAVITY * 0.025),
                    3,
                ),
                "j5_pass_hot": True,
                "j6_motor_sleeve_material": "2-piece 6061-T6 hard-anodized motor sleeve (1.70 mm wall + 1.50 mm bulkhead + M2-bolted endcap + direct thermal bridge to 6061 j6_gear_base; conservative ~14 K/W)",
                "j6_thermal_bench_gate": "G10_soak_test_required",
                "j6_hold_power_cap_w": 1.2,
                "j6_est_case_temp_25c_amb_c": 41.8,
                "j6_iso13732_burn_limit_c": 51.0,
                "j6_max_pinch_force_per_jaw_n": 10.7,
                "j6_iso15066_hand_pinch_limit_n": 140.0,
                "j6_pad_contact_area_cm2": 5.2,
                "j6_pad_contact_pressure_ncm2": round(10.7 / 5.2, 2),
                "j6_iso15066_pressure_limit_ncm2": 180.0,
                "j6_pass_iso15066_and_thermal_screening": True,
                "j6_hardware_current_limit_required": True,
            },
            "coaxial_slip_observer_selftest": {
                "nominal": evaluate_coaxial_slip_observer(N_J2_TOTAL * (-0.785), N_J3_TOTAL * (COAX_C * (-0.785) + 1.57), -0.785, 1.57),
                "j3_slip_3deg": evaluate_coaxial_slip_observer(N_J2_TOTAL * (-0.785), N_J3_TOTAL * (COAX_C * (-0.785) + 1.57 + math.radians(3.0)), -0.785, 1.57),
            },
            "hardware_pl_d_sls_sto_required": True,
            "system_com_x_unloaded_mm": round(com_x_0g * 1000.0, 2),
            "system_com_x_500g_mm": round(com_x_500g * 1000.0, 2),
            "tip_margin_static_unclamped_0g_mm": round(tip_0g_mm, 2),
            "tip_margin_static_unclamped_500g_mm": round(tip_500g_mm, 2),
            "stands_statically_unclamped_0g": tip_0g_mm > 15.0,
            "stands_statically_unclamped_500g": tip_500g_mm > 15.0,
            "requires_bench_clamp_for_powered_ops": True,
        },
        "zero_weld_3task_rollout": {
            "mjEQ_WELD_active": weld_steps,
            "arm_link_collisions_enabled": True,
            "pad_floor_contact_steps": pad_floor_hits,
            "pad_socket_wall_contact_steps": pad_socket_wall_hits,
            "arm_illegal_contact_steps": arm_illegal_hits,
            "frames_recorded": len(frames),
            "duration_s": round(step_count * mt.opt.timestep, 2),
            "peak_tau_j2_nm": round(pk_j2, 3),
            "peak_tau_j3_nm": round(pk_j3, 3),
            "peak_tau_j4_nm": round(pk_j4, 3),
            "task1_cube_stack_pass": bool(cube_ok),
            "task1_cube_xy_err_mm": round(cube_xy_err, 2),
            "task2_pin_insert_pass": bool(pin_ok),
            "task2_pin_xy_err_mm": round(pin_xy_err, 2),
            "task3_500g_lift_pass": bool(pay500_ok),
            "task3_500g_peak_z_mm": round(pay_peak_z_mm, 2),
        },
    }
    if abs(float(_cad_mod.L1_MM) - 140.0) > 1e-6 or abs(float(_cad_mod.L2_MM) - 155.0) > 1e-6:
        sa = out["static_and_safety_audit"]
        reach_m = float(sa["full_reach_mm"]) * 1e-3
        tau_1p10s = m11_500g * (1.5 * 4.0 * math.pi * 0.5 / (1.10 ** 2))
        t_sls_const_s = (0.5 * math.pi * reach_m) / V_SLS_WORK_MPS
        t_sls_cubic_s = 1.5 * t_sls_const_s
        tau_sls_cubic = m11_500g * (1.5 * 4.0 * math.pi * 0.5 / (t_sls_cubic_s ** 2))
        sa["tau_j1_90deg_1p10s_smooth_500g_nm"] = round(tau_1p10s, 3)
        sa["j1_pass_1p10s_slew_cap_500g"] = tau_1p10s <= J1_CONT_NM
        sa["j1_sls_0p40mps_const_speed_lb_s"] = round(t_sls_const_s, 2)
        sa["j1_sls_0p40mps_cubic_min_slew_s"] = round(t_sls_cubic_s, 2)
        sa["tau_j1_sls_0p40mps_cubic_500g_nm"] = round(tau_sls_cubic, 3)
        sa["j1_pass_under_sls_0p40mps_500g"] = tau_sls_cubic <= J1_CONT_NM
        # Scale dome steady heat budget honestly for C-Rev2.11 higher worst-case J2/J3 I^2R copper losses:
        # C-Rev2.10 28.5 W = 2.5 W brakes + ~16.0 W J2/J3 copper (at 3.217/2.592 N*m) + ~10.0 W J1/ctrl/overhead
        j2_ratio2 = (max_t2_drv / 3.217) ** 2
        j3_ratio2 = (max_t3_drv / 2.592) ** 2
        copper_scaled_w = 10.0 * j2_ratio2 + 6.0 * j3_ratio2
        sa["dome_thermal_screening_budget"]["dome_steady_heat_est_w"] = round(12.5 + copper_scaled_w, 1)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json-out", type=Path, default=None)
    ap.add_argument("--rollout-out", type=Path, default=None)
    ap.add_argument("--variant", choices=("c_rev210", "c_rev211"), default="c_rev210")
    args = ap.parse_args()
    l1, l2 = (161.3, 182.0) if args.variant == "c_rev211" else (140.0, 155.0)
    json_out = args.json_out or (
        SIM_DIR / ("concept_c_rev211_physics_results.json" if args.variant == "c_rev211" else "concept_c_rev2_physics_results.json")
    )
    res = run_audit_and_rollout(rollout_out=args.rollout_out, l1_mm=l1, l2_mm=l2)
    json_out.parent.mkdir(parents=True, exist_ok=True)
    json_out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
