# SPDX-License-Identifier: Apache-2.0
"""G13 / G12 end-to-end TX-101 arm mass & static horizontal-torque rollup.

Pure Python stdlib (zero third-party runtime deps; MuJoCo 4.2.0 optional for
parity test). Consolidates verified OpenCASCADE masses across all Draft PR #5
CAD scripts against the baseline `simulation/model_A_mu1p2_tilt12.xml` link
budgets and checks static horizontal reach torques (J2, J3, J4) against
Branch A limits from `DESIGN.md` §§3-4 and `BOM.md`.

Zero invented SKUs or prices. SIM_SCREENING_ONLY — physical gates G2-G15
remain OPEN (actual link masses freeze when G3/G6/G13 vendor hardware arrives).

Usage:
    python software/tx101_mass_rollup.py
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass

try:
    from tx101_wrist_screening import (
        FINGER_COM_FROM_BASE_M,
        FINGER_G11_FTO_MASS_KG,
        FINGER_XML_MASS_KG,
        G_MPS2,
        GRIPPER_COM_X_M,
        GRIPPER_MASS_KG,
        HARNESS_GRIPPER_MASS_KG,
        HARNESS_WRIST_MASS_KG,
        L_WRIST_M,
        PAYLOAD_NOMINAL_KG,
        TCP_FROM_J5_M,
        WRIST_CAM_CRADLE_MASS_KG,
        WRIST_CAM_MASS_KG,
        WRIST_CAM_POS_X_M,
        WRIST_COM_X_M,
        WRIST_MASS_KG,
    )
except ImportError:  # pragma: no cover
    from software.tx101_wrist_screening import (
        FINGER_COM_FROM_BASE_M,
        FINGER_G11_FTO_MASS_KG,
        FINGER_XML_MASS_KG,
        G_MPS2,
        GRIPPER_COM_X_M,
        GRIPPER_MASS_KG,
        HARNESS_GRIPPER_MASS_KG,
        HARNESS_WRIST_MASS_KG,
        L_WRIST_M,
        PAYLOAD_NOMINAL_KG,
        TCP_FROM_J5_M,
        WRIST_CAM_CRADLE_MASS_KG,
        WRIST_CAM_MASS_KG,
        WRIST_CAM_POS_X_M,
        WRIST_COM_X_M,
        WRIST_MASS_KG,
    )

# --- Kinematic lengths from Rev 3.3f SSOT / model_A_mu1p2_tilt12.xml (m) ---
L1_UPPER_M = 0.140
L2_FOREARM_M = 0.155

# --- Baseline XML link masses & local COM X (m) ---
BASE_MASS_KG = 1.600
TURRET_MASS_KG = 1.350
HARNESS_TURRET_MASS_KG = 0.01120

UPPER_MASS_KG = 0.140
UPPER_COM_X_M = 0.070
HARNESS_UPPER_MASS_KG = 0.01408

FOREARM_MASS_KG = 0.130
FOREARM_COM_X_M = 0.0775
HARNESS_FOREARM_MASS_KG = 0.01560

# --- Branch A torque caps (DESIGN.md §§3-4, model_A_mu1p2_tilt12.xml) ---
BRANCH_A_J2_J3_CONT_NM = 4.72
BRANCH_A_SINGLE_AXIS_CLAMP_NM = 7.67
BRANCH_A_COUPLED_T2_GRAV_NM = 11.73
BRANCH_A_J4_CAP_NM = 2.40


@dataclass(frozen=True)
class CadPartMass:
    name: str
    link: str
    role: str  # "structural_frame", "additive_upgrade", "stationary_accessory", "commissioning_tool"
    qty: int
    mass_each_g: float
    local_com_x_m: float
    source_script: str

    @property
    def total_mass_g(self) -> float:
        return self.qty * self.mass_each_g


# Grounded OCCT masses from Rev 3.3f build123d (tx101_rc2_g6_proto.py, Warren truss + 34 mm outer flanges)
CAD_PARTS_CATALOG: tuple[CadPartMass, ...] = (
    # Structural frame (already budgeted inside baseline XML link masses)
    CadPartMass("base_turret_plate_6061", "base", "structural_frame", 1, 135.2, 0.0, "tx101_rc2_g6_proto.py"),
    CadPartMass("turret_side_plate_6061", "turret", "structural_frame", 2, 126.0, 0.0, "tx101_rc2_g6_proto.py"),
    CadPartMass("upper_arm_u_channel_5052", "upper_arm", "structural_frame", 1, 113.4, 0.070, "tx101_rc2_g6_proto.py"),
    CadPartMass("forearm_u_channel_5052", "forearm", "structural_frame", 1, 92.3, 0.0775, "tx101_rc2_g6_proto.py"),
    CadPartMass("j4_wrist_clevis_120deg_5052", "wrist", "structural_frame", 1, 34.8, 0.0318, "tx101_rc2_g6_proto.py"),
    CadPartMass("j4_dorsal_bridge_cap_5052", "wrist", "structural_frame", 1, 8.1, 0.0280, "tx101_rc2_g6_proto.py"),
    # Additive moving-link upgrades on Draft PR #5
    CadPartMass("epdm_turret_cheek_top_guard", "turret", "additive_upgrade", 2, 7.4, 0.0, "tx101_epdm_bumpers.py"),
    CadPartMass("belt_tensioner_j2_assembly", "turret", "additive_upgrade", 1, 52.16, 0.0, "tx101_belt_tensioner_audit.py"),
    CadPartMass("epdm_upper_arm_top_guard", "upper_arm", "additive_upgrade", 2, 10.6, 0.058, "tx101_epdm_bumpers.py"),
    CadPartMass("belt_tensioner_j3_assembly", "upper_arm", "additive_upgrade", 1, 52.16, 0.0557, "tx101_belt_tensioner_audit.py"),
    CadPartMass("epdm_forearm_top_guard", "forearm", "additive_upgrade", 2, 7.6, 0.0675, "tx101_epdm_bumpers.py"),
    CadPartMass("f2_belt_access_cover_5052", "forearm", "additive_upgrade", 1, 10.0, 0.0675, "tx101_belt_access_cover.py"),
    CadPartMass("f2_belt_dust_gasket_fdm", "forearm", "additive_upgrade", 1, 1.43, 0.0675, "tx101_belt_access_cover.py"),
    CadPartMass("epdm_j4_clevis_cheek_guard", "wrist", "additive_upgrade", 2, 1.9, 0.0318, "tx101_epdm_bumpers.py"),
    CadPartMass("epdm_j4_distal_nose_guard", "wrist", "additive_upgrade", 1, 2.9, 0.0520, "tx101_epdm_bumpers.py"),
    CadPartMass("wrist_cam_cradle_fdm", "gripper", "additive_upgrade", 1, WRIST_CAM_CRADLE_MASS_KG * 1e3, WRIST_CAM_POS_X_M, "tx101_rc2_g6_proto.py"),
    CadPartMass(
        "g11_fto_finger_delta",
        "gripper",
        "additive_upgrade",
        2,
        (FINGER_G11_FTO_MASS_KG - FINGER_XML_MASS_KG) * 1e3,
        FINGER_COM_FROM_BASE_M,
        "tx101_g11_fto_strain_finger.py",
    ),
    # Stationary & commissioning items (not part of moving J2-J6 inertia)
    CadPartMass("b6_base_plate_6061", "station", "stationary_accessory", 1, 183.8, 0.0, "tx101_b6_battery_dock.py"),
    CadPartMass("b6_dock_riser_5052", "station", "stationary_accessory", 1, 94.9, 0.0, "tx101_b6_battery_dock.py"),
    CadPartMass("b6_tool_battery_shoe_fdm", "station", "stationary_accessory", 1, 36.2, 0.0, "tx101_b6_battery_dock.py"),
    CadPartMass("front_cam_bracket_12deg_5052", "station", "stationary_accessory", 1, 21.9, 0.0, "tx101_rc2_g6_proto.py"),
    CadPartMass("g10_witness_pin_jig_petg", "tool", "commissioning_tool", 1, 35.93, 0.0, "tx101_witness_pin_jig.py"),
)


@dataclass(frozen=True)
class LinkMassSummary:
    link: str
    baseline_xml_mass_g: float
    cad_structural_mass_g: float
    actuator_and_misc_headroom_g: float
    additive_upgrade_mass_g: float
    full_dress_mass_g: float


@dataclass(frozen=True)
class StaticTorqueBreakdown:
    configuration: str
    payload_kg: float
    tau_j2_nm: float
    tau_j3_nm: float
    tau_j4_nm: float
    j2_vs_cont_pct: float
    j2_vs_clamp_pct: float
    j3_vs_cont_pct: float
    j4_vs_cap_pct: float
    within_branch_a_cont: bool
    within_branch_a_clamp: bool
    within_j4_cap: bool


def _baseline_link_masses_g() -> dict[str, float]:
    return {
        "base": BASE_MASS_KG * 1e3,
        "turret": (TURRET_MASS_KG + HARNESS_TURRET_MASS_KG) * 1e3,
        "upper_arm": (UPPER_MASS_KG + HARNESS_UPPER_MASS_KG) * 1e3,
        "forearm": (FOREARM_MASS_KG + HARNESS_FOREARM_MASS_KG) * 1e3,
        "wrist": (WRIST_MASS_KG + HARNESS_WRIST_MASS_KG) * 1e3,
        "gripper": (
            GRIPPER_MASS_KG
            + HARNESS_GRIPPER_MASS_KG
            + WRIST_CAM_MASS_KG
            + 2.0 * FINGER_XML_MASS_KG
        ) * 1e3,
    }


def link_mass_rollup() -> dict:
    """Compute per-link baseline, CAD structural, headroom, and full-dress masses."""
    baseline = _baseline_link_masses_g()
    links: list[LinkMassSummary] = []
    for link in ("base", "turret", "upper_arm", "forearm", "wrist", "gripper"):
        struct_g = sum(p.total_mass_g for p in CAD_PARTS_CATALOG if p.link == link and p.role == "structural_frame")
        add_g = sum(p.total_mass_g for p in CAD_PARTS_CATALOG if p.link == link and p.role == "additive_upgrade")
        base_g = baseline[link]
        links.append(
            LinkMassSummary(
                link=link,
                baseline_xml_mass_g=round(base_g, 2),
                cad_structural_mass_g=round(struct_g, 2),
                actuator_and_misc_headroom_g=round(base_g - struct_g, 2),
                additive_upgrade_mass_g=round(add_g, 2),
                full_dress_mass_g=round(base_g + add_g, 2),
            )
        )

    moving_names = {"upper_arm", "forearm", "wrist", "gripper"}
    moving_baseline_g = sum(x.baseline_xml_mass_g for x in links if x.link in moving_names)
    moving_delta_g = sum(x.additive_upgrade_mass_g for x in links if x.link in moving_names)
    station_acc_g = sum(p.total_mass_g for p in CAD_PARTS_CATALOG if p.role == "stationary_accessory")
    tool_g = sum(p.total_mass_g for p in CAD_PARTS_CATALOG if p.role == "commissioning_tool")
    arm_base_total_g = sum(x.baseline_xml_mass_g for x in links)
    arm_full_total_g = sum(x.full_dress_mass_g for x in links)

    return {
        "links": [asdict(x) for x in links],
        "moving_j2_to_j6_baseline_g": round(moving_baseline_g, 2),
        "moving_j2_to_j6_delta_g": round(moving_delta_g, 2),
        "moving_j2_to_j6_full_dress_g": round(moving_baseline_g + moving_delta_g, 2),
        "arm_total_baseline_g": round(arm_base_total_g, 2),
        "arm_total_full_dress_g": round(arm_full_total_g, 2),
        "stationary_accessories_g": round(station_acc_g, 2),
        "commissioning_tool_removed_before_run_g": round(tool_g, 2),
        "station_total_full_dress_g": round(arm_full_total_g + station_acc_g, 2),
    }


def _baseline_point_masses_from_j2(payload_kg: float) -> list[tuple[str, float, float]]:
    """Return (link, mass_kg, x_from_j2_m) for horizontal q=0 posture."""
    x_j3 = L1_UPPER_M
    x_j4 = x_j3 + L2_FOREARM_M
    x_j5 = x_j4 + L_WRIST_M
    items: list[tuple[str, float, float]] = [
        ("upper_arm", UPPER_MASS_KG, UPPER_COM_X_M),
        ("upper_arm", HARNESS_UPPER_MASS_KG, 0.0),
        ("forearm", FOREARM_MASS_KG, x_j3 + FOREARM_COM_X_M),
        ("forearm", HARNESS_FOREARM_MASS_KG, x_j3),
        ("wrist", WRIST_MASS_KG, x_j4 + WRIST_COM_X_M),
        ("wrist", HARNESS_WRIST_MASS_KG, x_j4),
        ("gripper", GRIPPER_MASS_KG, x_j5 + GRIPPER_COM_X_M),
        ("gripper", HARNESS_GRIPPER_MASS_KG, x_j5),
        ("gripper", WRIST_CAM_MASS_KG, x_j5 + WRIST_CAM_POS_X_M),
        ("gripper", 2.0 * FINGER_XML_MASS_KG, x_j5 + FINGER_COM_FROM_BASE_M),
    ]
    if payload_kg > 0.0:
        items.append(("gripper", payload_kg, x_j5 + TCP_FROM_J5_M))
    return items


def _additive_point_masses_from_j2() -> list[tuple[str, float, float]]:
    x_j3 = L1_UPPER_M
    x_j4 = x_j3 + L2_FOREARM_M
    x_j5 = x_j4 + L_WRIST_M
    link_origin = {"upper_arm": 0.0, "forearm": x_j3, "wrist": x_j4, "gripper": x_j5}
    items: list[tuple[str, float, float]] = []
    for p in CAD_PARTS_CATALOG:
        if p.role == "additive_upgrade" and p.link in link_origin:
            items.append((p.link, p.total_mass_g * 1e-3, link_origin[p.link] + p.local_com_x_m))
    return items


def static_horizontal_torques_nm(
    *,
    full_dress: bool = False,
    payload_kg: float = 0.0,
) -> StaticTorqueBreakdown:
    """Exact static gravity holding torques (N·m) at horizontal reach q=0."""
    x_j3 = L1_UPPER_M
    x_j4 = x_j3 + L2_FOREARM_M
    items = _baseline_point_masses_from_j2(payload_kg)
    if full_dress:
        items.extend(_additive_point_masses_from_j2())

    tau_j2 = sum(m * G_MPS2 * x for _, m, x in items if x > 0.0)
    tau_j3 = sum(m * G_MPS2 * (x - x_j3) for link, m, x in items if link in {"forearm", "wrist", "gripper"})
    tau_j4 = sum(m * G_MPS2 * (x - x_j4) for link, m, x in items if link in {"wrist", "gripper"})

    label = f"{'full_dress' if full_dress else 'baseline'}_{'500g' if payload_kg > 0 else 'empty'}"
    return StaticTorqueBreakdown(
        configuration=label,
        payload_kg=payload_kg,
        tau_j2_nm=round(tau_j2, 6),
        tau_j3_nm=round(tau_j3, 6),
        tau_j4_nm=round(tau_j4, 6),
        j2_vs_cont_pct=round((tau_j2 / BRANCH_A_J2_J3_CONT_NM) * 100.0, 1),
        j2_vs_clamp_pct=round((tau_j2 / BRANCH_A_SINGLE_AXIS_CLAMP_NM) * 100.0, 1),
        j3_vs_cont_pct=round((tau_j3 / BRANCH_A_J2_J3_CONT_NM) * 100.0, 1),
        j4_vs_cap_pct=round((tau_j4 / BRANCH_A_J4_CAP_NM) * 100.0, 1),
        within_branch_a_cont=(tau_j2 <= BRANCH_A_J2_J3_CONT_NM and tau_j3 <= BRANCH_A_J2_J3_CONT_NM),
        within_branch_a_clamp=(tau_j2 <= BRANCH_A_SINGLE_AXIS_CLAMP_NM and tau_j3 <= BRANCH_A_SINGLE_AXIS_CLAMP_NM),
        within_j4_cap=(tau_j4 <= BRANCH_A_J4_CAP_NM),
    )


def build_mass_rollup_report() -> dict:
    torques = [
        asdict(static_horizontal_torques_nm(full_dress=False, payload_kg=0.0)),
        asdict(static_horizontal_torques_nm(full_dress=True, payload_kg=0.0)),
        asdict(static_horizontal_torques_nm(full_dress=False, payload_kg=PAYLOAD_NOMINAL_KG)),
        asdict(static_horizontal_torques_nm(full_dress=True, payload_kg=PAYLOAD_NOMINAL_KG)),
    ]
    return {
        "status": "SIM_SCREENING_ONLY",
        "gates": "OPEN_GATES_G6_G12_G13",
        "rollup": link_mass_rollup(),
        "branch_a_limits_nm": {
            "j2_j3_cont_nm": BRANCH_A_J2_J3_CONT_NM,
            "single_axis_clamp_nm": BRANCH_A_SINGLE_AXIS_CLAMP_NM,
            "coupled_t2_grav_nm": BRANCH_A_COUPLED_T2_GRAV_NM,
            "j4_cap_nm": BRANCH_A_J4_CAP_NM,
        },
        "static_horizontal_torques": torques,
    }


def main() -> int:
    print(json.dumps(build_mass_rollup_report(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
