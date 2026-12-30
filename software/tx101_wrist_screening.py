# SPDX-License-Identifier: Apache-2.0
"""G13 Wrist & Gripper (J4-J6) torque-margin and thermal screening model.

Pure Python stdlib (zero third-party runtime deps). Reuses grounded masses and
lever arms from `simulation/model_A_mu1p2_tilt12.xml`, `cad/tx101_g11_fto_strain_finger.py`,
`cad/tx101_rc2_g6_proto.py`, `DESIGN.md`, and `BOM.md`, plus `drv8873_tj_c` from
`tx101_endurance_sim.py`.

Zero invented SKUs or prices — `J4-J6` motor/gearhead SKUs and `45 C` physical
thermal soaks remain OPEN behind **G13**.

SIM_SCREENING_ONLY: physical gates G2-G15 remain OPEN.

Usage:
    python software/tx101_wrist_screening.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

try:
    from tx101_endurance_sim import (
        DRV8873_RTH_JA_G8_MAX_C_W,
        DRV8873_RTH_JA_TYP_C_W,
        DRV8873_TJ_DESIGN_MAX_C,
        drv8873_tj_c,
    )
except ImportError:  # pragma: no cover
    from software.tx101_endurance_sim import (
        DRV8873_RTH_JA_G8_MAX_C_W,
        DRV8873_RTH_JA_TYP_C_W,
        DRV8873_TJ_DESIGN_MAX_C,
        drv8873_tj_c,
    )

G_MPS2 = 9.81

# --- Grounded masses & geometry from simulation/model_A_mu1p2_tilt12.xml ---
L_WRIST_M = 0.0637              # j4 -> j5
WRIST_MASS_KG = 0.190
WRIST_COM_X_M = 0.0318
HARNESS_WRIST_MASS_KG = 0.00912 # inertial pos=0 in XML
GRIPPER_MASS_KG = 0.190
GRIPPER_COM_X_M = 0.0492        # distal to j5
HARNESS_GRIPPER_MASS_KG = 0.00480  # inertial pos=0 in XML
WRIST_CAM_MASS_KG = 0.0250
WRIST_CAM_POS_X_M = 0.035       # distal to j5
WRIST_CAM_POS_Z_M = 0.032       # off-axis for J5 roll gravity torque
FINGER_XML_MASS_KG = 0.0150     # per finger (baseline XML)
FINGER_COM_FROM_BASE_M = 0.0492 + 0.0493  # distal to j5
TCP_FROM_J5_M = 0.0984          # DESIGN.md §1 / XML site "tcp"

# --- Grounded CAD upgrades (draft PR #5) ---
FINGER_G11_FTO_MASS_KG = 0.02658  # cad/tx101_g11_fto_strain_finger.py (per finger)
WRIST_CAM_CRADLE_MASS_KG = 0.0043 # cad/tx101_rc2_g6_proto.py (PETG shroud)

# --- Grounded task & actuator envelope (DESIGN.md §6, BOM.md, XML) ---
PAYLOAD_NOMINAL_KG = 0.500
LIFT_ACCEL_G = 0.50               # a = 0.5g vertical lift screening
GRIP_SF = 1.50
MU_DESIGN_CLEAN = 1.20
MU_DESIGN_DUSTY = 0.50
JAW_LEVER_M = 0.055               # TX101Config.jaw_lever_mm = 55.0 mm
EGG_BAND_LOW_N = 2.0              # DESIGN.md §6 fragile modulation band
EGG_BAND_HIGH_N = 3.0

BOM_J4_BARE_ANCHOR_NM = 1.065     # BOM.md line 48
BOM_J4_FULL_DRESS_ANCHOR_NM = 1.1483  # BOM.md line 48
XML_J4_TORQUE_CAP_NM = 2.40       # model_A_mu1p2_tilt12.xml actuator a_j4
XML_J5_TORQUE_CAP_NM = 2.00       # model_A_mu1p2_tilt12.xml actuator a_j5
XML_J6_TORQUE_CAP_NM = 6.00       # model_A_mu1p2_tilt12.xml actuator a_j6


@dataclass(frozen=True)
class WristConfig:
    name: str
    finger_mass_each_kg: float
    wrist_cam_cradle_mass_kg: float


CONFIG_XML_BASELINE = WristConfig(
    name="xml_baseline",
    finger_mass_each_kg=FINGER_XML_MASS_KG,
    wrist_cam_cradle_mass_kg=0.0,
)
CONFIG_G11_FTO_FULL_DRESS = WristConfig(
    name="g11_fto_full_dress",
    finger_mass_each_kg=FINGER_G11_FTO_MASS_KG,
    wrist_cam_cradle_mass_kg=WRIST_CAM_CRADLE_MASS_KG,
)


def j4_gravity_torque_nm(
    cfg: WristConfig,
    *,
    payload_kg: float = 0.0,
    world_pitch_rad: float = 0.0,
    vert_accel_g: float = 0.0,
) -> float:
    """Magnitude of static/vertical-accel gravity torque on J4 (N·m).

    `world_pitch_rad = 0.0` is horizontal extension (worst-case gravity lever).
    """
    eff_g = G_MPS2 * (1.0 + vert_accel_g)
    cos_p = abs(math.cos(world_pitch_rad))
    first_moment_kg_m = (
        WRIST_MASS_KG * WRIST_COM_X_M
        + HARNESS_WRIST_MASS_KG * 0.0
        + GRIPPER_MASS_KG * (L_WRIST_M + GRIPPER_COM_X_M)
        + HARNESS_GRIPPER_MASS_KG * (L_WRIST_M + 0.0)
        + (WRIST_CAM_MASS_KG + cfg.wrist_cam_cradle_mass_kg) * (L_WRIST_M + WRIST_CAM_POS_X_M)
        + 2.0 * cfg.finger_mass_each_kg * (L_WRIST_M + FINGER_COM_FROM_BASE_M)
        + payload_kg * (L_WRIST_M + TCP_FROM_J5_M)
    )
    return first_moment_kg_m * eff_g * cos_p


def j5_roll_gravity_torque_nm(
    cfg: WristConfig,
    *,
    roll_rad: float = math.pi / 2.0,
    payload_kg: float = 0.0,
    payload_eccentricity_m: float = 0.0,
    vert_accel_g: float = 0.0,
) -> float:
    """Worst-case J5 roll gravity torque from off-axis wrist cam + eccentric payload."""
    eff_g = G_MPS2 * (1.0 + vert_accel_g)
    cam_mass = WRIST_CAM_MASS_KG + cfg.wrist_cam_cradle_mass_kg
    return abs(math.sin(roll_rad)) * eff_g * (
        cam_mass * WRIST_CAM_POS_Z_M + payload_kg * payload_eccentricity_m
    )


def j6_required_pad_force_n(
    payload_kg: float = PAYLOAD_NOMINAL_KG,
    mu: float = MU_DESIGN_DUSTY,
    *,
    vert_accel_g: float = LIFT_ACCEL_G,
    safety_factor: float = GRIP_SF,
) -> float:
    """Sustained normal force per finger pad (N) from DESIGN.md §6."""
    if mu <= 0.0:
        raise ValueError("mu must be positive")
    return safety_factor * payload_kg * G_MPS2 * (1.0 + vert_accel_g) / (2.0 * mu)


@dataclass(frozen=True)
class J6ForceBandSummary:
    clean_pad_force_n: float
    dusty_pad_force_n: float
    egg_band_low_n: float
    egg_band_high_n: float
    single_jaw_dusty_torque_nm: float
    two_jaw_dusty_torque_nm: float
    single_jaw_egg_low_nm: float
    single_jaw_egg_high_nm: float
    dynamic_range_ratio: float
    within_xml_cap: bool


def evaluate_j6_force_band(jaw_lever_m: float = JAW_LEVER_M) -> J6ForceBandSummary:
    f_clean = j6_required_pad_force_n(PAYLOAD_NOMINAL_KG, MU_DESIGN_CLEAN)
    f_dusty = j6_required_pad_force_n(PAYLOAD_NOMINAL_KG, MU_DESIGN_DUSTY)
    t_dusty_1 = f_dusty * jaw_lever_m
    t_dusty_2 = 2.0 * t_dusty_1
    return J6ForceBandSummary(
        clean_pad_force_n=round(f_clean, 4),
        dusty_pad_force_n=round(f_dusty, 4),
        egg_band_low_n=EGG_BAND_LOW_N,
        egg_band_high_n=EGG_BAND_HIGH_N,
        single_jaw_dusty_torque_nm=round(t_dusty_1, 4),
        two_jaw_dusty_torque_nm=round(t_dusty_2, 4),
        single_jaw_egg_low_nm=round(EGG_BAND_LOW_N * jaw_lever_m, 4),
        single_jaw_egg_high_nm=round(EGG_BAND_HIGH_N * jaw_lever_m, 4),
        dynamic_range_ratio=round(f_dusty / EGG_BAND_LOW_N, 3),
        within_xml_cap=t_dusty_2 <= XML_J6_TORQUE_CAP_NM,
    )


@dataclass(frozen=True)
class J4ThermalSweepPoint:
    ambient_c: float
    r_theta_ja_c_w: float
    duty_fraction: float
    i_hold_peak_a: float
    i_rms_a: float
    drv8873_tj_c: float
    passes_125c: bool


def sweep_j4_driver_thermal(
    *,
    i_hold_peak_a: float = 1.0,
    ambients_c: tuple[float, ...] = (45.0, 55.0),
    r_theta_values_c_w: tuple[float, ...] = (DRV8873_RTH_JA_TYP_C_W, DRV8873_RTH_JA_G8_MAX_C_W),
    duties: tuple[float, ...] = (0.25, 0.50, 0.75, 1.00),
) -> list[J4ThermalSweepPoint]:
    """Parametric DRV8873HPWPR Tj screen for generic 28 mm J4 hold current (no SKU claimed)."""
    pts: list[J4ThermalSweepPoint] = []
    for amb in ambients_c:
        for rth in r_theta_values_c_w:
            for duty in duties:
                i_rms = i_hold_peak_a * math.sqrt(duty)
                tj = drv8873_tj_c(i_rms, amb, rth)
                pts.append(
                    J4ThermalSweepPoint(
                        ambient_c=amb,
                        r_theta_ja_c_w=rth,
                        duty_fraction=duty,
                        i_hold_peak_a=i_hold_peak_a,
                        i_rms_a=round(i_rms, 4),
                        drv8873_tj_c=round(tj, 2),
                        passes_125c=tj <= DRV8873_TJ_DESIGN_MAX_C,
                    )
                )
    return pts


def run_wrist_screening() -> dict:
    tau_xml_noload = j4_gravity_torque_nm(CONFIG_XML_BASELINE, payload_kg=0.0)
    tau_xml_static = j4_gravity_torque_nm(CONFIG_XML_BASELINE, payload_kg=PAYLOAD_NOMINAL_KG)
    tau_xml_lift = j4_gravity_torque_nm(CONFIG_XML_BASELINE, payload_kg=PAYLOAD_NOMINAL_KG, vert_accel_g=LIFT_ACCEL_G)

    tau_fto_noload = j4_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS, payload_kg=0.0)
    tau_fto_static = j4_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS, payload_kg=PAYLOAD_NOMINAL_KG)
    tau_fto_lift = j4_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS, payload_kg=PAYLOAD_NOMINAL_KG, vert_accel_g=LIFT_ACCEL_G)

    delta_fto_nm = tau_fto_static - tau_xml_static
    exceeds_bom_anchor_nm = tau_fto_static - BOM_J4_FULL_DRESS_ANCHOR_NM

    j5_cam_xml = j5_roll_gravity_torque_nm(CONFIG_XML_BASELINE)
    j5_cam_fto = j5_roll_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS)
    j5_ecc_50mm_static = j5_roll_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS, payload_kg=PAYLOAD_NOMINAL_KG, payload_eccentricity_m=0.050)
    j5_ecc_50mm_lift = j5_roll_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS, payload_kg=PAYLOAD_NOMINAL_KG, payload_eccentricity_m=0.050, vert_accel_g=LIFT_ACCEL_G)

    # Full-range J4 pitch angle check (0 deg horiz is worst case; +120 deg clevis folds back)
    angles_deg = (-95.0, -60.0, -30.0, 0.0, 30.0, 60.0, 95.0, 120.0)
    j4_sweep = {
        f"{ang:+.0f}deg": round(
            j4_gravity_torque_nm(CONFIG_G11_FTO_FULL_DRESS, payload_kg=PAYLOAD_NOMINAL_KG, world_pitch_rad=math.radians(ang)),
            4,
        )
        for ang in angles_deg
    }

    j6_band = evaluate_j6_force_band()
    drv_sweep = sweep_j4_driver_thermal(i_hold_peak_a=1.0)
    drv_sweep_high = sweep_j4_driver_thermal(i_hold_peak_a=2.5, duties=(0.50, 1.00))

    return {
        "note": "SIM_SCREENING_ONLY — OPEN GATE G13; zero invented SKUs or prices.",
        "j4_nm": {
            "xml_no_payload": round(tau_xml_noload, 6),
            "xml_0p5kg_static": round(tau_xml_static, 6),
            "xml_0p5kg_0p5g_lift": round(tau_xml_lift, 6),
            "g11_fto_no_payload": round(tau_fto_noload, 6),
            "g11_fto_0p5kg_static": round(tau_fto_static, 6),
            "g11_fto_0p5kg_0p5g_lift": round(tau_fto_lift, 6),
            "g11_fto_mass_penalty_nm": round(delta_fto_nm, 6),
            "bom_bare_anchor_nm": BOM_J4_BARE_ANCHOR_NM,
            "bom_full_dress_anchor_nm": BOM_J4_FULL_DRESS_ANCHOR_NM,
            "fto_minus_bom_full_dress_nm": round(exceeds_bom_anchor_nm, 6),
            "xml_cap_nm": XML_J4_TORQUE_CAP_NM,
            "fto_lift_margin_nm": round(XML_J4_TORQUE_CAP_NM - tau_fto_lift, 6),
            "fto_lift_util_pct": round(100.0 * tau_fto_lift / XML_J4_TORQUE_CAP_NM, 2),
            "world_pitch_static_sweep_nm": j4_sweep,
        },
        "j5_nm": {
            "xml_cam_90deg_roll": round(j5_cam_xml, 6),
            "g11_fto_cam_cradle_90deg_roll": round(j5_cam_fto, 6),
            "ecc_50mm_0p5kg_static": round(j5_ecc_50mm_static, 6),
            "ecc_50mm_0p5kg_0p5g_lift": round(j5_ecc_50mm_lift, 6),
            "xml_cap_nm": XML_J5_TORQUE_CAP_NM,
        },
        "j6_force_band": asdict(j6_band),
        "drv8873_thermal_1p0a": [asdict(p) for p in drv_sweep],
        "drv8873_thermal_2p5a": [asdict(p) for p in drv_sweep_high],
    }


def main() -> int:
    print(json.dumps(run_wrist_screening(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
