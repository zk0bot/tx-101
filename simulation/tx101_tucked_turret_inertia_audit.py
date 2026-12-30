#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — MuJoCo 4.2.0 Before vs After Tucked-Turret Inertia Audit.

Compares baseline outward-cantilevered turret motors (2 x 1.52 kg at |Y| = 120 mm,
X = -16 mm) against the staggered inward-crossing tucked layout (2 x 1.52 kg at
Y = 0 mm, mean X = -83.35 mm, Z_m2 = 40 mm, Z_m3 = 106 mm) directly on
simulation/model_A_mu1p2_tilt12.xml via exact parallel-axis inertia & COM math:
  1. J2 & J3 static gravity holding torque (strictly invariant)
  2. J1 yaw mass-matrix entry M_11 & 90 deg / 1.0 s slew torque
  3. H3 ISO/TS 15066 lateral blunt impact force (0.5 m/s, k_eff = 75 kN/m vs 280 N)
  4. Static COM_x & unclamped rear-tip margin (R_base = 65 mm) at 500 g full reach

Status: SIM_SCREENING_ONLY (G2-G15 OPEN).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

SIM_DIR = Path(__file__).resolve().parent
MODEL_XML_PATH = SIM_DIR / "model_A_mu1p2_tilt12.xml"

MOTOR_KG = 1.52
MOTOR_OD_M = 0.060
MOTOR_LEN_M = 0.1625
BASE_RADIUS_M = 0.065
GRAVITY = 9.81
PAYLOAD_KG = 0.500
H3_REF_SPEED_MPS = 0.50
H3_K_EFF_NPM = 75000.0
H3_CEILING_N = 280.0
J1_CONT_TORQUE_NM = 4.72

# Rigid-cylinder inertia about its own axis (Y) and transverse axes (X, Z)
I_CYL_AXIAL = 0.5 * MOTOR_KG * (MOTOR_OD_M / 2.0) ** 2
I_CYL_TRANS = (1.0 / 12.0) * MOTOR_KG * (3.0 * (MOTOR_OD_M / 2.0) ** 2 + MOTOR_LEN_M ** 2)

TURRET_CHASSIS_KG = 0.500  # plates, bearings, pulleys, brackets, shroud allowance
TURRET_TOTAL_KG = TURRET_CHASSIS_KG + 2.0 * MOTOR_KG  # 3.540 kg

LAYOUTS: tuple[dict[str, Any], ...] = (
    {
        "id": "before_outward_ears",
        "label": "Before: Outward Ears (402.5 mm wide)",
        "width_mm": 402.5,
        "motors_xyz_m": [
            (-0.0160, +0.1200, 0.0398),
            (-0.0160, -0.1200, 0.0398),
        ],
    },
    {
        "id": "after_tucked_over_under",
        "label": "After: Tucked Over-Under (198.0 mm wide)",
        "width_mm": 198.0,
        "motors_xyz_m": [
            (-0.07631, 0.0, 0.0400),
            (-0.09038, 0.0, 0.1060),
        ],
    },
)


def _turret_inertial(motors_xyz_m: list[tuple[float, float, float]]) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Compute exact combined COM and diagonal inertia tensor about the combined COM."""
    masses = [TURRET_CHASSIS_KG, MOTOR_KG, MOTOR_KG]
    pts = [(0.0, 0.0, 0.0)] + list(motors_xyz_m)
    m_tot = sum(masses)
    cx = sum(m * p[0] for m, p in zip(masses, pts)) / m_tot
    cy = sum(m * p[1] for m, p in zip(masses, pts)) / m_tot
    cz = sum(m * p[2] for m, p in zip(masses, pts)) / m_tot

    # Chassis base inertia around origin (turret baseline ~0.00075 scaled)
    ixx = 0.00080 + TURRET_CHASSIS_KG * (cy ** 2 + cz ** 2)
    iyy = 0.00085 + TURRET_CHASSIS_KG * (cx ** 2 + cz ** 2)
    izz = 0.00090 + TURRET_CHASSIS_KG * (cx ** 2 + cy ** 2)
    for mx, my, mz in motors_xyz_m:
        dx, dy, dz = mx - cx, my - cy, mz - cz
        ixx += I_CYL_TRANS + MOTOR_KG * (dy ** 2 + dz ** 2)
        iyy += I_CYL_AXIAL + MOTOR_KG * (dx ** 2 + dz ** 2)
        izz += I_CYL_TRANS + MOTOR_KG * (dx ** 2 + dy ** 2)
    return (cx, cy, cz), (ixx, iyy, izz)


def _eval_layout(base_xml: str, lay: dict[str, Any]) -> dict[str, Any]:
    (cx, cy, cz), (ixx, iyy, izz) = _turret_inertial(lay["motors_xyz_m"])
    xml = re.sub(
        r'<inertial pos="0 0 0" mass="1\.35" diaginertia="0\.00203625 0\.0022725 0\.00248625" />',
        f'<inertial pos="{cx:.5f} {cy:.5f} {cz:.5f}" mass="{TURRET_TOTAL_KG:.4f}" diaginertia="{ixx:.6f} {iyy:.6f} {izz:.6f}" />',
        base_xml,
        count=1,
    )
    assert xml != base_xml, "Failed to patch turret inertial"
    # Base stays fixed at 1.60 + 1.10 = 2.70 kg (single J1 motor class, unchanged between layouts)
    xml = re.sub(
        r'<inertial pos="0 0 0" mass="1\.6" diaginertia="0\.0045 0\.0045 0\.0068" />',
        '<inertial pos="0 0 0" mass="2.7000" diaginertia="0.007594 0.007594 0.011475" />',
        xml,
        count=1,
    )

    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qpos[:] = 0.0
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)

    tcp_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")
    jacp = np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jacp, None, tcp_id)
    tau_payload = jacp[2, :] * (PAYLOAD_KG * GRAVITY)

    j1_dof = int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j1")])
    j2_dof = int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j2")])
    j3_dof = int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j3")])

    tau_j2 = abs(float(d.qfrc_bias[j2_dof]) + float(tau_payload[j2_dof]))
    tau_j3 = abs(float(d.qfrc_bias[j3_dof]) + float(tau_payload[j3_dof]))

    M = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    m11 = float(M[j1_dof, j1_dof])
    slew_nm = m11 * (4.0 * (math.pi * 0.5))

    arm_dofs = [
        int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)])
        for jn in ("j1", "j2", "j3", "j4", "j5")
    ]
    M_arm = M[np.ix_(arm_dofs, arm_dofs)]
    jy = jacp[1, arm_dofs].reshape(1, -1)
    m_eff_y = 1.0 / max(1e-9, float((jy @ np.linalg.solve(M_arm, jy.T))[0, 0]))
    h3_force = H3_REF_SPEED_MPS * math.sqrt(H3_K_EFF_NPM * m_eff_y)

    total_mass = float(np.sum(m.body_mass)) + PAYLOAD_KG
    tcp_pos = d.site_xpos[tcp_id]
    com_x = (
        sum(float(m.body_mass[i]) * float(d.xipos[i, 0]) for i in range(1, m.nbody))
        + PAYLOAD_KG * float(tcp_pos[0])
    ) / total_mass
    tip_margin_mm = (BASE_RADIUS_M - com_x) * 1000.0
    overturn_nm = total_mass * GRAVITY * com_x
    clamp_pull_n = max(0.0, (overturn_nm - total_mass * GRAVITY * BASE_RADIUS_M) / 0.100)

    return {
        "id": lay["id"],
        "label": lay["label"],
        "width_mm": lay["width_mm"],
        "turret_com_xyz_mm": [round(cx * 1000.0, 2), round(cy * 1000.0, 2), round(cz * 1000.0, 2)],
        "turret_izz_kgm2": round(izz, 6),
        "tau_j2_grav_500g_nm": round(tau_j2, 4),
        "tau_j3_grav_500g_nm": round(tau_j3, 4),
        "m11_j1_inertia_kgm2": round(m11, 5),
        "tau_j1_90deg_1s_slew_nm": round(slew_nm, 3),
        "j1_within_cont_4p72": slew_nm <= J1_CONT_TORQUE_NM,
        "h3_m_eff_lateral_kg": round(m_eff_y, 4),
        "h3_force_at_0p5mps_n": round(h3_force, 2),
        "h3_pass_280n": h3_force <= H3_CEILING_N,
        "system_com_x_mm": round(com_x * 1000.0, 2),
        "tip_margin_unclamped_mm": round(tip_margin_mm, 2),
        "clamp_pull_at_100mm_n": round(clamp_pull_n, 2),
    }


def run_audit() -> dict[str, Any]:
    base_xml = MODEL_XML_PATH.read_text(encoding="utf-8")
    rows = [_eval_layout(base_xml, lay) for lay in LAYOUTS]
    before, after = rows[0], rows[1]
    return {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "engine": f"MuJoCo {mujoco.__version__}",
        "model_source": "simulation/model_A_mu1p2_tilt12.xml",
        "comparison_summary": {
            "width_reduction_mm": round(before["width_mm"] - after["width_mm"], 2),
            "width_reduction_pct": round((before["width_mm"] - after["width_mm"]) / before["width_mm"] * 100.0, 2),
            "j2_grav_delta_nm": round(abs(after["tau_j2_grav_500g_nm"] - before["tau_j2_grav_500g_nm"]), 6),
            "j3_grav_delta_nm": round(abs(after["tau_j3_grav_500g_nm"] - before["tau_j3_grav_500g_nm"]), 6),
            "m11_delta_pct": round((after["m11_j1_inertia_kgm2"] - before["m11_j1_inertia_kgm2"]) / before["m11_j1_inertia_kgm2"] * 100.0, 2),
            "turret_izz_delta_pct": round((after["turret_izz_kgm2"] - before["turret_izz_kgm2"]) / before["turret_izz_kgm2"] * 100.0, 2),
            "com_x_shift_mm": round(after["system_com_x_mm"] - before["system_com_x_mm"], 2),
            "tip_margin_gain_mm": round(after["tip_margin_unclamped_mm"] - before["tip_margin_unclamped_mm"], 2),
            "h3_force_delta_n": round(after["h3_force_at_0p5mps_n"] - before["h3_force_at_0p5mps_n"], 2),
        },
        "layouts": rows,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json-out", type=Path, default=SIM_DIR / "tucked_turret_inertia_results.json")
    args = ap.parse_args()
    res = run_audit()
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
