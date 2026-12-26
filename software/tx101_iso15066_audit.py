# SPDX-License-Identifier: Apache-2.0
"""G9 ISO/TS 15066 operational-space effective mass & v_safe screening (MuJoCo 4.2.0).

Computes exact operational-space effective mass `m_eff(q) = (u^T J M^-1 J^T u)^-1`
directly from MuJoCo 4.2.0's mass matrix (`mj_fullM`) and site Jacobian
(`mj_jacSite`) across representative TX-101 poses, comparing:
  - `COLLABORATIVE` (`1.4 rad/s` default) vs. `SUPERVISED_FAST` (`5.4 rad/s`, gated)
  - Baseline XML vs. full-dress `G11-FTO` (`26.58 g`/finger + `4.3 g` PETG cradle)
  - Chest (`k=25 kN/m, m_H=40 kg, F_lim=280 N`) & Hand (`k=75 kN/m, m_H=0.6 kg, F_lim=280 N`)
  - Pressure check at the `G6`/`G9` EPDM bumper minimum contact area (`A_eff = 1.20 cm^2`)

DISCLAIMER: SIM_SCREENING_ONLY — NOT an ISO/TS 15066 certification. Physical
>= 1 kHz compliant-proxy impact testing remains mandatory to close **OPEN GATE G9**.

Usage:
    python software/tx101_iso15066_audit.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

try:
    from tx101_grasp_benchmark import build_g11_fto_full_dress_xml
except ImportError:  # pragma: no cover
    from software.tx101_grasp_benchmark import build_g11_fto_full_dress_xml

# ISO/TS 15066 Annex A.2 transient screening constants (Table A.2 / A.3 reference bands)
CHEST_K_N_M = 25_000.0
CHEST_MASS_KG = 40.0
CHEST_TRANSIENT_LIMIT_N = 280.0
CHEST_TRANSIENT_LIMIT_N_CM2 = 280.0  # 2 * 140 N/cm^2 quasi-static

HAND_K_N_M = 75_000.0
HAND_MASS_KG = 0.6
HAND_TRANSIENT_LIMIT_N = 280.0

EPDM_MIN_AEFF_CM2 = 1.20  # DESIGN.md §7 / cad/tx101_epdm_bumpers.py
COLLAB_OMEGA_RAD_S = 1.4
FAST_OMEGA_RAD_S = 5.4

SCREENING_POSES: tuple[tuple[str, dict[str, float]], ...] = (
    ("full_extend", {"j2": 0.0, "j3": 0.0, "j4": 0.0}),
    ("tabletop_nom", {"j2": -0.2, "j3": -0.2, "j4": 0.2}),
    ("elbow_tucked", {"j2": -0.35, "j3": -0.95, "j4": 0.4}),
    ("reach_high", {"j2": 0.4, "j3": -0.5, "j4": 0.3}),
)


@dataclass(frozen=True)
class PoseImpactRow:
    variant: str
    pose: str
    omega_rad_s: float
    radius_m: float
    tcp_speed_m_s: float
    m_eff_tangent_kg: float
    m_eff_min_kg: float
    chest_force_n: float
    chest_pressure_n_cm2: float
    chest_v_safe_m_s: float
    chest_pass_280n: bool
    chest_pass_pressure: bool
    hand_force_n: float
    hand_pass_280n: bool


def _impact_metrics(v_rel_m_s: float, m_robot_kg: float, m_human_kg: float, k_n_m: float, f_lim_n: float) -> tuple[float, float]:
    mu_eff = 1.0 / (1.0 / m_robot_kg + 1.0 / m_human_kg)
    denom = math.sqrt(k_n_m * mu_eff)
    return v_rel_m_s * denom, f_lim_n / denom


def run_iso15066_screening(
    *,
    g11_fto_full_dress: bool = False,
    a_eff_cm2: float = EPDM_MIN_AEFF_CM2,
    xml_path: str | Path | None = None,
) -> list[PoseImpactRow]:
    """Compute operational-space m_eff(q) and transient impact forces via MuJoCo 4.2.0."""
    import mujoco
    import numpy as np

    if xml_path is None:
        xml_path = Path(__file__).resolve().parent.parent / "simulation" / "model_A_mu1p2_tilt12.xml"
    if g11_fto_full_dress:
        model = mujoco.MjModel.from_xml_string(build_g11_fto_full_dress_xml(xml_path))
        variant = "g11_fto_full_dress"
    else:
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        variant = "xml_baseline"
    data = mujoco.MjData(model)

    tcp_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
    arm_dofs = [
        int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
        for n in ("j1", "j2", "j3", "j4", "j5")
    ]
    rows: list[PoseImpactRow] = []

    for pose_name, q_map in SCREENING_POSES:
        data.qpos[:] = 0.0
        for n, val in q_map.items():
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
            data.qpos[model.jnt_qposadr[jid]] = val
        mujoco.mj_forward(model, data)

        m_full = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, m_full)
        m_arm = m_full[np.ix_(arm_dofs, arm_dofs)]
        m_inv = np.linalg.inv(m_arm)

        jacp = np.zeros((3, model.nv))
        mujoco.mj_jacSite(model, data, jacp, None, tcp_id)
        j_mat = jacp[:, arm_dofs]
        lambda_inv = j_mat @ m_inv @ j_mat.T
        evals = np.linalg.eigvalsh(lambda_inv)
        m_eff_min = 1.0 / max(float(evals[-1]), 1e-9)

        # Tangent sweep direction perpendicular to radial vector in XY plane (worst j1 yaw strike)
        px, py = float(data.site_xpos[tcp_id][0]), float(data.site_xpos[tcp_id][1])
        r_horiz = math.hypot(px, py)
        u_tan = np.array([-py / max(r_horiz, 1e-9), px / max(r_horiz, 1e-9), 0.0])
        m_tan = 1.0 / max(float(u_tan @ lambda_inv @ u_tan), 1e-9)

        for omega in (COLLAB_OMEGA_RAD_S, FAST_OMEGA_RAD_S):
            v_tcp = r_horiz * omega
            f_chest, v_safe_chest = _impact_metrics(v_tcp, m_tan, CHEST_MASS_KG, CHEST_K_N_M, CHEST_TRANSIENT_LIMIT_N)
            p_chest = f_chest / a_eff_cm2
            f_hand, _ = _impact_metrics(v_tcp, m_tan, HAND_MASS_KG, HAND_K_N_M, HAND_TRANSIENT_LIMIT_N)
            rows.append(
                PoseImpactRow(
                    variant=variant,
                    pose=pose_name,
                    omega_rad_s=omega,
                    radius_m=round(r_horiz, 3),
                    tcp_speed_m_s=round(v_tcp, 3),
                    m_eff_tangent_kg=round(m_tan, 3),
                    m_eff_min_kg=round(m_eff_min, 3),
                    chest_force_n=round(f_chest, 1),
                    chest_pressure_n_cm2=round(p_chest, 1),
                    chest_v_safe_m_s=round(v_safe_chest, 2),
                    chest_pass_280n=f_chest <= CHEST_TRANSIENT_LIMIT_N,
                    chest_pass_pressure=p_chest <= CHEST_TRANSIENT_LIMIT_N_CM2,
                    hand_force_n=round(f_hand, 1),
                    hand_pass_280n=f_hand <= HAND_TRANSIENT_LIMIT_N,
                )
            )
    return rows


def run_full_g9_audit() -> dict:
    base = run_iso15066_screening(g11_fto_full_dress=False)
    fto = run_iso15066_screening(g11_fto_full_dress=True)
    fto_collab = [r for r in fto if r.omega_rad_s == COLLAB_OMEGA_RAD_S]
    fto_fast = [r for r in fto if r.omega_rad_s == FAST_OMEGA_RAD_S]
    return {
        "note": "SIM_SCREENING_ONLY — NOT an ISO/TS 15066 certification. Physical >= 1 kHz G9 proxy test required.",
        "design_md_rigid_deck_6p2_anchor_n": 287.60,
        "a_eff_min_cm2": EPDM_MIN_AEFF_CM2,
        "fto_collab_worst_chest_n": max(r.chest_force_n for r in fto_collab),
        "fto_collab_worst_hand_n": max(r.hand_force_n for r in fto_collab),
        "fto_collab_all_pass": all(r.chest_pass_280n and r.chest_pass_pressure and r.hand_pass_280n for r in fto_collab),
        "fto_fast_worst_chest_n": max(r.chest_force_n for r in fto_fast),
        "fto_fast_worst_hand_n": max(r.hand_force_n for r in fto_fast),
        "baseline": [asdict(r) for r in base],
        "g11_fto_full_dress": [asdict(r) for r in fto],
    }


def main() -> int:
    print(json.dumps(run_full_g9_audit(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
