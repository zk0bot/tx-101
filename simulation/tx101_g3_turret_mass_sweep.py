#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — MuJoCo 4.2.0 G3 Motor Turret-Mass Impact Audit (H3 / J1 / Tip).

Tests how heavier G3 Branch A motors seated inside the turret/base behind J2
affect:
  1. J2 & J3 static gravity holding torque (should be strictly invariant: 0.000 N*m!)
  2. J1 slew inertia (exact MuJoCo mass-matrix entry M_11 via mj_fullM) & 90 deg slew torque
  3. H3 ISO/TS 15066 lateral blunt impact force at extended TCP (v_ref = 1.0 m/s,
     effective mass from operational-space inertia Lambda = (J_v M^-1 J_v^T)^-1,
     k_eff = 75 kN/m rigid-arm / human-limb screening stiffness vs 280 N ceiling)
  4. Base overturning moment & unclamped rear-tip margin (R_base = 65 mm) at 500 g full reach

Loads the repo's exact Rev 3.3f model_A_mu1p2_tilt12.xml directly.
Status: SIM_SCREENING_ONLY (G2-G15 OPEN, HOLD_PRE_PO).

Usage:
    python simulation/tx101_g3_turret_mass_sweep.py --json-out simulation/g3_turret_mass_sweep_results.json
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

BASE_RADIUS_M = 0.065
GRAVITY = 9.81
PAYLOAD_KG = 0.500
TURRET_PLATE_AND_MISC_KG = 0.500  # 2x126 g plates + bearings/pulleys/brakes allowance
H3_CEILING_N = 280.0
H3_REF_SPEED_MPS = 0.50  # ISO/TS 15066 collaborative lateral speed screen
# ISO/TS 15066 Table A.6 effective body-region spring constants (worst-case skull/forearm screening ~75 kN/m)
H3_K_EFF_NPM = 75000.0
J1_CONT_TORQUE_NM = 4.72
J1_PEAK_TORQUE_NM = 10.0

CONFIGS: tuple[dict[str, Any], ...] = (
    {"id": "baseline_xml",         "label": "Baseline RC2 XML (1.35 kg turret)",        "turret_kg": 1.35, "base_kg": 1.60, "motor_each_kg": 0.425},
    {"id": "pittman_14201_est",    "label": "Pittman 14201 + gearhead (est 1.10 kg ea)","turret_kg": 2.70, "base_kg": 2.28, "motor_each_kg": 1.10},
    {"id": "anaheim_bdpg60_r15",   "label": "Anaheim BDPG-60-110-R15 (1.52 kg ea)",    "turret_kg": 3.54, "base_kg": 2.70, "motor_each_kg": 1.52},
    {"id": "groschopp_pm6015_pl52","label": "Groschopp PM6015 + PL52 (est 2.20 kg ea)", "turret_kg": 4.90, "base_kg": 3.38, "motor_each_kg": 2.20},
)


def _patch_xml_masses(xml_text: str, base_kg: float, turret_kg: float) -> str:
    """Scale base and turret mass & diaginertia proportionally to motor mass."""
    base_scale = base_kg / 1.60
    turret_scale = turret_kg / 1.35

    def _repl_base(m: re.Match[str]) -> str:
        ix, iy, iz = 0.0045 * base_scale, 0.0045 * base_scale, 0.0068 * base_scale
        return f'<inertial pos="0 0 0" mass="{base_kg:.4f}" diaginertia="{ix:.6f} {iy:.6f} {iz:.6f}" />'

    def _repl_turret(m: re.Match[str]) -> str:
        ix, iy, iz = 0.00203625 * turret_scale, 0.0022725 * turret_scale, 0.00248625 * turret_scale
        return f'<inertial pos="0 0 0" mass="{turret_kg:.4f}" diaginertia="{ix:.6f} {iy:.6f} {iz:.6f}" />'

    out = re.sub(
        r'<inertial pos="0 0 0" mass="1\.6" diaginertia="0\.0045 0\.0045 0\.0068" />',
        _repl_base,
        xml_text,
        count=1,
    )
    out = re.sub(
        r'<inertial pos="0 0 0" mass="1\.35" diaginertia="0\.00203625 0\.0022725 0\.00248625" />',
        _repl_turret,
        out,
        count=1,
    )
    assert out != xml_text, "Failed to patch base/turret inertials in model XML"
    return out


def _evaluate_config(base_xml: str, cfg: dict[str, Any]) -> dict[str, Any]:
    xml = _patch_xml_masses(base_xml, cfg["base_kg"], cfg["turret_kg"])
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    # Full horizontal reach q=0
    d.qpos[:] = 0.0
    d.qvel[:] = 0.0
    # Add 500 g payload at TCP via body_mass / site force? Use external force on gripper at TCP for exact static bias!
    tcp_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")
    grip_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "gripper")
    mujoco.mj_forward(m, d)

    # Apply exact 500 g downward load at TCP using xfrc_applied? Compute Jacobian torque cleanly instead!
    jacp = np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jacp, None, tcp_id)
    tau_payload = jacp[2, :] * (PAYLOAD_KG * GRAVITY)  # downward load magnitude

    j1_dof = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j1")]
    j2_dof = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j2")]
    j3_dof = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "j3")]

    tau_j2_grav = abs(float(d.qfrc_bias[j2_dof]) + float(tau_payload[j2_dof]))
    tau_j3_grav = abs(float(d.qfrc_bias[j3_dof]) + float(tau_payload[j3_dof]))

    # Exact joint-space mass matrix M
    M = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    m11_j1 = float(M[j1_dof, j1_dof])

    # Time-optimal bang-bang 90 deg slew in 1.0 s -> alpha = 4 * theta / T^2
    slew_alpha = 4.0 * (math.pi * 0.5) / (1.0 ** 2)  # 6.283 rad/s^2
    tau_j1_slew_1s = m11_j1 * slew_alpha

    # Operational-space effective mass along lateral Y at full horizontal TCP reach
    # Use active arm DOFs (j1..j5) only (exclude finger hinges so M_arm is SPD!)
    arm_dofs = [
        int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)])
        for jn in ("j1", "j2", "j3", "j4", "j5")
    ]
    M_arm = M[np.ix_(arm_dofs, arm_dofs)]
    jy = jacp[1, arm_dofs].reshape(1, -1)
    inv_lambda = float((jy @ np.linalg.solve(M_arm, jy.T))[0, 0])
    m_eff_y_kg = 1.0 / max(1e-9, inv_lambda)
    h3_force_lat_n = H3_REF_SPEED_MPS * math.sqrt(H3_K_EFF_NPM * m_eff_y_kg)

    # Also compute exact total system mass & COM X for unclamped anti-tip margin (R_base = 65 mm)
    total_mass_kg = float(np.sum(m.body_mass)) + PAYLOAD_KG
    tcp_pos = d.site_xpos[tcp_id]
    com_x_m = (
        sum(float(m.body_mass[i]) * float(d.xipos[i, 0]) for i in range(1, m.nbody))
        + PAYLOAD_KG * float(tcp_pos[0])
    ) / total_mass_kg
    overturn_moment_nm = total_mass_kg * GRAVITY * com_x_m
    tip_margin_unclamped_mm = (BASE_RADIUS_M - com_x_m) * 1000.0
    clamp_pull_n_at_100mm = max(0.0, (overturn_moment_nm - total_mass_kg * GRAVITY * BASE_RADIUS_M) / 0.100)

    return {
        "id": cfg["id"],
        "label": cfg["label"],
        "motor_each_kg": cfg["motor_each_kg"],
        "base_kg": cfg["base_kg"],
        "turret_kg": cfg["turret_kg"],
        "total_system_with_500g_kg": round(total_mass_kg, 3),
        "tau_j2_grav_500g_nm": round(tau_j2_grav, 4),
        "tau_j3_grav_500g_nm": round(tau_j3_grav, 4),
        "m11_j1_inertia_kgm2": round(m11_j1, 5),
        "tau_j1_90deg_1s_slew_nm": round(tau_j1_slew_1s, 3),
        "j1_within_cont_4p72": tau_j1_slew_1s <= J1_CONT_TORQUE_NM,
        "j1_within_peak_10p0": tau_j1_slew_1s <= J1_PEAK_TORQUE_NM,
        "h3_m_eff_lateral_kg": round(m_eff_y_kg, 4),
        "h3_force_at_0p5mps_n": round(h3_force_lat_n, 2),
        "h3_pass_280n": h3_force_lat_n <= H3_CEILING_N,
        "system_com_x_mm": round(com_x_m * 1000.0, 2),
        "tip_margin_unclamped_mm": round(tip_margin_unclamped_mm, 2),
        "clamp_pull_at_100mm_n": round(clamp_pull_n_at_100mm, 2),
        "requires_desk_clamp": tip_margin_unclamped_mm < 0.0,
    }


def run_turret_mass_sweep() -> dict[str, Any]:
    base_xml = MODEL_XML_PATH.read_text(encoding="utf-8")
    rows = [_evaluate_config(base_xml, cfg) for cfg in CONFIGS]
    j2_vals = [r["tau_j2_grav_500g_nm"] for r in rows]
    j3_vals = [r["tau_j3_grav_500g_nm"] for r in rows]
    return {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "engine": f"MuJoCo {mujoco.__version__}",
        "model_source": "simulation/model_A_mu1p2_tilt12.xml",
        "h3_assumptions": {
            "ref_speed_mps": H3_REF_SPEED_MPS,
            "k_eff_npm": H3_K_EFF_NPM,
            "ceiling_n": H3_CEILING_N,
        },
        "j2_grav_spread_nm": round(max(j2_vals) - min(j2_vals), 6),
        "j3_grav_spread_nm": round(max(j3_vals) - min(j3_vals), 6),
        "configs": rows,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 G3 motor turret-mass impact audit (MuJoCo 4.2.0).")
    ap.add_argument("--json-out", default=str(SIM_DIR / "g3_turret_mass_sweep_results.json"))
    args = ap.parse_args()
    res = run_turret_mass_sweep()
    out_p = Path(args.json_out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")

    print(
        f"TX-101 G3 Turret-Mass Audit (MuJoCo {mujoco.__version__}) | "
        f"J2 spread={res['j2_grav_spread_nm']:.6f} Nm | J3 spread={res['j3_grav_spread_nm']:.6f} Nm"
    )
    for r in res["configs"]:
        print(
            f"  [{r['id']:<22}] M11={r['m11_j1_inertia_kgm2']:.4f} kg*m2  "
            f"J1_1s={r['tau_j1_90deg_1s_slew_nm']:5.3f}Nm  "
            f"m_eff={r['h3_m_eff_lateral_kg']:.3f}kg  H3={r['h3_force_at_0p5mps_n']:6.2f}N "
            f"(pass={r['h3_pass_280n']})  COM_x={r['system_com_x_mm']:5.1f}mm  clamp={r['clamp_pull_at_100mm_n']:5.2f}N"
        )
    print(f"Saved {out_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
