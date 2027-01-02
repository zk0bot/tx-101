#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Stage-2B Perfection v3 — Live 3D OpenCASCADE B-Rep & MuJoCo 4.2.0 Proof of U_STRADDLE_VERT_Z216_P64.

Builds and verifies the full single-manifold 3D OpenCASCADE B-Rep solid assembly of the blind-verified
Perfection v3 SO-101 Superset architecture (103/106 at exact dx = 0 mm: 83/83 rigid with wall_left ON +
20/23 zero-weld cable via Track B1 vgroove_dragonskin) WITHOUT modifying frozen cad/tx101_concept_c_rev2_dome_study.py
or churning frozen PR #7:

  - Base & U-Straddle A36 Steel Sled:
      * Compact front D-nose (r = 39.5 mm, x_min = -12.5 mm) clearing wall_left (X = -23.8..-13.8, Z = 0..60 mm)
        by +1.30 mm and closest ep411 prop (r = 42.815 mm) by +3.315 mm.
      * Over-wall structural bridge at Z = 76.0..86.0 mm (+16.0 mm above wall_left) with fixed-fixed beam FoS check
        at 100 N + 6 N*m.
      * Single 6.35 mm A36 steel rear sled (258 x 380 mm = 4.887 kg, X = -405..-25 mm, 0 kg extra ballast)
        clearing wall_left rear face by +1.20 mm (supersedes 198 x 320 prose note).
      * Dual 6810-2RS bearings above Z = 76 mm (Z = 90..97 & 114..121 mm inside Ø92 tur_hub) + compact m=1.0 18T/66T
        J1 spur stage (R_66 = 33.0 mm < 39.5 mm D-nose, Z = 65..72 mm, +5.0 mm above wall_left).
  - Turret (VERT_Z216 Vertical Twin-Motor Stack + Allied Brakes, ZERO STEPPERONLINE SWB-01):
      * Twin Pittman 14203 + PLG52 + Allied brakes (live dual-axis OCCT sweep for Miki BXW-02-10L 0.25 N*m JP/MN,
        KEB Combistop 08 0B 0.30 N*m DE/MN, and Ogura MCNB-5G 0.50 N*m JP/NJ, direct & +5 mm adapter — generous
        open rear-bay encoder clearance avoiding the old Ø272 dome +5 mm clash) + AMT212D-V stacked vertically on
        exact R = 134.134 mm arc around J2 = (0, 216.0): M_j2 = (-95.0, 121.31) & M_j3 = (-129.59, 181.39),
        c-c = 69.33 mm (+15.33 mm clear between Ø54 cans; +25.59/+27.10 mm XZ belt-to-motor clear), 87.0 mm rails.
      * Drivetrain (PLG52 >= 20T compliant): b2 = 20T/64T (399-3MGT-09), b3 = 20T/48T (375-3MGT-09),
        el = 28T/38T (381-3MGT-15, c = 0.7368), j1 = 18T/66T.
  - Upper Arm (L1 = 140.0 mm), Forearm (L2 = 155.0 mm) & Compact 64x24 mm Split Palm + B1-ConcaveV Fingertips:
      * 64.0 x 24.0 x 25.0 mm Delrin AF split palm + unified B1-ConcaveV opposing concave V-groove 301SS blades
        (7.100 mm closed width < 8.000 mm clip slot -> 0.450 mm/side clearance; euler_z = +0.45/-0.45 rad, 5.888 mm
        floor, +0.3625 mm g=0 opposing gap, 0 self-penetration) with US Smooth-On Dragon Skin 10 NV elastomer
        (tracked strictly as Track B1 separate from stock Track A G11-FTO; B1-Louver kept as regression baseline).
  - Live OCCT & MuJoCo 4.2.0 Verification:
      * All-pairs zero-pose interference = 0.0000 mm^3, live wall_left clearance = 0.0000 mm^3, 9-pose extreme ROM
        interference = 0.0000 mm^3, all 9 ISO 13050 belt corners (b2 + b3 + el) = 0.0000 mm^3.
      * True 2D anti-tip from exact OCCT 3D mass/CoM (0 kg extra ballast), live MuJoCo 4.2.0 coupled 65 C hot
        dynamics, Allied brake FoS, 3MGT FoS, H3, J1 1.0 s slew, Wegiel-30 chess check, 3/3 zero-weld rollout,
        and US+Allied BOM stock watch (QUOTE_TBD, zero fabricated pricing).

Status: SIM_SCREENING_ONLY | Physical Bench Gates: G2-G15 OPEN | stage2_full_metal_ready = false
Zero fabricated distributor quotes/pricing. Zero binary CAD blobs committed to git.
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

import build123d as bd
import mujoco
import numpy as np

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent
SOFT_DIR = REPO_ROOT / "software"
SIM_DIR = REPO_ROOT / "simulation"
for _p in (CAD_DIR, SOFT_DIR, SIM_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import tx101_concept_c_rev2_dome_study as CAD  # noqa: E402
import tx101_stage2b_a01_feasibility_audit as A01  # noqa: E402
from tx101_concept_c_rev211_tolerance_stackup import (  # noqa: E402
    _open_belt_pitch_mm,
    _z_tangent_mm,
)

OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_u_straddle_vert_z216_p64.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_u_straddle_vert_z216_p64.md"

# Exact Perfection v3 U_STRADDLE_VERT_Z216_P64 geometry (mm)
US_L1_MM = 140.0
US_L2_MM = 155.0
US_J2_Z_MM = 216.0
US_C_BASE_MM = math.hypot(46.0, 126.0)  # 134.13426 mm
US_M2_X_MM, US_M2_Z_MM = -95.0, 121.31  # Exact R=134.1343 from (0, 216.0)
_ANG2 = math.atan2(US_M2_Z_MM - US_J2_Z_MM, US_M2_X_MM)
_ANG3 = _ANG2 - math.radians(29.954)    # Exact c-c = 69.33 mm chord
US_M3_X_MM = US_C_BASE_MM * math.cos(_ANG3)
US_M3_Z_MM = US_J2_Z_MM + US_C_BASE_MM * math.sin(_ANG3)

# Drivetrain teeth & stock Gates GT3 belts (PLG52 >= 20T compliant)
US_B2_Z1, US_B2_Z2, US_B2_PITCH = 20, 64, 399.0
US_B3_Z1, US_B3_Z2, US_B3_PITCH = 20, 48, 375.0
US_EL_Z1, US_EL_Z2, US_EL_PITCH = 28, 38, 381.0
US_COAX_C = US_EL_Z1 / US_EL_Z2
US_N_J2 = 15.0 * (US_B2_Z2 / US_B2_Z1)
US_N_J3 = 15.0 * (US_B3_Z2 / US_B3_Z1) * (US_EL_Z2 / US_EL_Z1)

# Base U-Straddle & wall_left obstacle reference (exact SO-101 dx=0 mm frame)
# Unified blind-verified Perfection v3 sled: 258 x 380 x 6.35 mm A36 steel plate = 4.887 kg (0 kg extra ballast)
WALL_LEFT_X = (-23.8, -13.8)
WALL_LEFT_Z = (0.0, 60.0)
D_NOSE_R_MM = 39.5
D_NOSE_X_MIN_MM = -12.5
SLED_X = (-405.0, -25.0)   # 380.0 mm long behind wall_left (+1.20 mm clear)
SLED_Y_HALF = 129.0        # 258.0 mm wide -> 258 x 380 x 6.35 mm = 4.887 kg A36 plate
SLED_THK_MM = 6.35         # 1/4" A36 steel plate
BRIDGE_Z = (76.0, 86.0)    # 10.0 mm over-wall bridge (+16.0 mm clear over wall_left Z=60)

# Compact 64x24 mm split palm + B1-ConcaveV opposing concave V-groove 7.100 mm closed blades
PALM_W_Y_MM = 64.0
PALM_H_Z_MM = 24.0
BLADE_THK_301SS_MM = 2.55
PAD_THK_DRAGONSKIN_MM = 1.00  # 2 * (2.55 + 1.00) = 7.10 mm closed pair (< 8.0 mm slot -> 0.450 mm/side)
CONCAVEV_EULER_Z_RAD = 0.45
CONCAVEV_FLOOR_MM = 5.888
CONCAVEV_G0_GAP_MM = 0.3625

RHO_A36_STEEL = 7.85e-6
RHO_301SS = 7.93e-6
RHO_SILICONE = 1.07e-6


def _cone_z(z0: float, z1: float, r0: float, r1: float, x: float = 0.0, y: float = 0.0) -> bd.Solid:
    h = z1 - z0
    return bd.Location((x, y, z0)) * bd.Cone(r0, r1, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))


def _rt(z: int) -> float:
    return z * 3.0 / (2.0 * math.pi)


def _solve_belts() -> dict[str, Any]:
    out: dict[str, Any] = {}
    specs = [
        ("b2_399_3mgt_09", US_C_BASE_MM, US_B2_Z1, US_B2_Z2, US_B2_PITCH, 65.0, 6.5),
        ("b3_375_3mgt_09", US_C_BASE_MM, US_B3_Z1, US_B3_Z2, US_B3_PITCH, 65.0, 6.5),
        ("el_381_3mgt_15", US_L1_MM, US_EL_Z1, US_EL_Z2, US_EL_PITCH, 88.0, 9.0),
    ]
    for key, c_mm, z1, z2, pitch, xi, r_id in specs:
        r1, r2 = _rt(z1), _rt(z2)
        lo = _open_belt_pitch_mm(c_mm, r1, r2)
        sh = (pitch - A01.ISO13050_TOL_MM) - _open_belt_pitch_mm(c_mm + A01.CD_TOL_MM, r1, r2)
        lg = (pitch + A01.ISO13050_TOL_MM) - _open_belt_pitch_mm(c_mm - A01.CD_TOL_MM, r1, r2)
        z_tan = _z_tangent_mm(c_mm, r1, r2, xi, r_id, A01.BELT_BACK_TO_PITCH_MM)
        z_nom = A01._solve_idler_z_general_mm(pitch, c_mm, r1, r2, xi, r_id)
        z_hi = A01._solve_idler_z_general_mm(pitch - A01.ISO13050_TOL_MM, c_mm + A01.CD_TOL_MM, r1, r2, xi, r_id)
        z_lo = A01._solve_idler_z_general_mm(pitch + A01.ISO13050_TOL_MM, c_mm - A01.CD_TOL_MM, r1, r2, xi, r_id)
        w = A01._deflected_wrap_and_tim(c_mm, r1, r2, z1, z2, xi, z_nom, r_id)
        out[key] = {
            "center_dist_mm": round(c_mm, 4),
            "teeth": f"{z1}T/{z2}T",
            "stock_belt": f"{int(pitch)}-3MGT-{'15' if '15' in key else '09'}",
            "open_pitch_mm": round(lo, 3),
            "nominal_slack_mm": round(pitch - lo, 3),
            "iso13050_short_long_cd_slack_mm": round(sh, 3),
            "iso13050_long_short_cd_slack_mm": round(lg, 3),
            "idler_xi_mm": xi,
            "idler_r_mm": r_id,
            "idler_z_tangent_mm": round(z_tan, 3),
            "idler_z_nom_mm": round(z_nom, 3),
            "idler_z_wc_range_mm": [round(z_lo, 3), round(z_hi, 3)],
            "idler_wc_travel_mm": round(z_hi - z_lo, 3),
            "deflected_wrap_nom": w,
            "passes_iso13050_and_6t_mesh": bool(sh > 0.50 and w["p1_tim"] >= 6.0),
        }
    return out


def _build_base_u_straddle() -> dict[str, bd.Solid]:
    """Stationary U-Straddle A36 steel sled + compact D-nose + Z=76..86 over-wall bridge + J1 drive."""
    # Front D-nose pedestal (r=39.5, x_min=-12.5, Z=0..75.8 mm; clears wall_left X=-13.8 by +1.30 mm!)
    # Open on -X above Z=62 mm so m=1.0 18T/66T spur mesh clears cleanly at Z=65..72 mm!
    d_clip = bd.Location((D_NOSE_X_MIN_MM, 0.0, 0.0)) * bd.Box(
        60.0, 90.0, 80.0, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN)
    )
    d_outer = (CAD._cyl_z(0.0, 75.8, D_NOSE_R_MM) & d_clip)
    d_cavity = CAD._cyl_z(6.5, 76.2, 34.5)
    d_rear_slot = bd.Location((-14.0, 0.0, 62.5)) * bd.Box(
        30.0, 42.0, 14.0, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN)
    )
    base_d_nose = d_outer - d_cavity - d_rear_slot

    # Single 6.35 mm A36 steel rear sled (198 x 320 mm behind wall_left: X=-345..-25 mm, +1.20 mm clear!)
    rear_sled_plate = bd.Location((0.5 * (SLED_X[0] + SLED_X[1]), 0.0, 0.5 * SLED_THK_MM)) * bd.Box(
        SLED_X[1] - SLED_X[0], 2.0 * SLED_Y_HALF, SLED_THK_MM
    )

    # Twin rear riser stanchions tying rear sled up to Z=76..86 over-wall bridge (behind wall_left X=-54..-25.2 mm)
    rear_riser_pos = bd.Location((-39.6, 56.0, 0.5 * (6.55 + 75.8))) * bd.Box(28.8, 16.0, 75.8 - 6.55)
    rear_riser_neg = bd.Location((-39.6, -56.0, 0.5 * (6.55 + 75.8))) * bd.Box(28.8, 16.0, 75.8 - 6.55)

    # Over-wall structural bridge at Z=76.0..86.0 mm (+16.0 mm clear above wall_left Z=60!)
    # Front tapered to D-nose R=39.5 mm so nothing protrudes past x_front = +39.5 mm!
    bridge_rear = bd.Location((-30.0, 0.0, 81.0)) * bd.Box(60.0, 132.0, 10.0)
    bridge_front = CAD._cyl_z(BRIDGE_Z[0], BRIDGE_Z[1], D_NOSE_R_MM)
    over_wall_bridge = (bridge_rear + bridge_front) - CAD._cyl_z(BRIDGE_Z[0] - 0.5, BRIDGE_Z[1] + 0.5, 25.4)

    # Ø92 mm tur_hub bearing housing above Z=86.2 mm housing dual 6810-2RS (Z=90..97 & 114..121 mm)
    # Front face clipped to X <= D_NOSE_R_MM (+39.5 mm, leaving 6.95 mm wall over R=32.55 bearing bore) so 100% below Z=120 clears ep411!
    brg_front_clip = bd.Location((-60.0, 0.0, 85.0)) * bd.Box(
        60.0 + D_NOSE_R_MM, 100.0, 40.0, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN)
    )
    brg_housing = (
        (CAD._cyl_z(86.2, 122.0, 46.0) & brg_front_clip)
        - CAD._cyl_z(89.8, 122.5, 32.55)
        - CAD._cyl_z(85.8, 90.2, 26.5)
    )
    brg_lower = CAD._cyl_z(90.0, 97.0, 32.5) - CAD._cyl_z(89.5, 97.5, 25.1)
    brg_upper = CAD._cyl_z(114.0, 121.0, 32.5) - CAD._cyl_z(113.5, 121.5, 25.1)

    # Compact J1 drive behind wall_left: GM8724 on rear sled -> miter bevels -> vert shaft at X=-42.0 -> m=1.0 18T spur
    # Meshes 66T spur (R=33.0 mm) at Z=65..72 mm (+5.0 mm above wall_left, 100% inside R=39.5 mm D-nose!)
    j1_vx, j1_vz = -42.0, 24.0
    j1_motor = CAD._cyl_x(-148.0, -64.6, CAD.J1_MOT_R, y=0.0, z=j1_vz)
    j1_cradle = (
        bd.Location((-106.0, 0.0, 0.5 * (6.55 + j1_vz + 8.0))) * bd.Box(54.0, 42.0, (j1_vz + 8.0) - 6.55)
        - CAD._cyl_x(-150.0, -63.0, CAD.J1_MOT_R + 0.25, y=0.0, z=j1_vz)
    )
    j1_bevel_in = CAD._cyl_x(-64.2, -55.0, 4.0, y=0.0, z=j1_vz) + CAD._cone_x(-55.0, -50.2, 8.0, 4.2, y=0.0, z=j1_vz)
    j1_bevel_out = _cone_z(j1_vz + 8.5, j1_vz + 13.3, 8.0, 4.2, x=j1_vx, y=0.0)
    j1_vert_shaft = CAD._cyl_z(j1_vz + 13.6, 73.0, 4.5, x=j1_vx, y=0.0)
    j1_spur_18t = CAD._cyl_z(65.0, 72.0, 8.9, x=j1_vx, y=0.0) - CAD._cyl_z(64.5, 72.5, 4.6, x=j1_vx, y=0.0)

    return {
        "base_d_nose": base_d_nose,
        "rear_sled_plate": rear_sled_plate,
        "rear_riser_pos": rear_riser_pos,
        "rear_riser_neg": rear_riser_neg,
        "over_wall_bridge": over_wall_bridge,
        "brg_housing": brg_housing,
        "brg_lower": brg_lower,
        "brg_upper": brg_upper,
        "j1_motor": j1_motor,
        "j1_cradle": j1_cradle,
        "j1_bevel_in": j1_bevel_in,
        "j1_bevel_out": j1_bevel_out,
        "j1_vert_shaft": j1_vert_shaft,
        "j1_spur_18t": j1_spur_18t,
    }


def _build_turret_vert_z216(belts: dict[str, Any]) -> dict[str, bd.Solid]:
    """VERT_Z216 vertical twin-motor turret + Allied KEB 08 0B brakes + 87 mm side-rails + enclosed belt guards."""
    # Hollow Ø50/Ø36 turret spindle + m=1.0 66T bull gear (R=33.0 mm, Z=65..72 mm, +5 mm above wall_left!)
    spindle = CAD._cyl_z(64.5, 128.0, 24.95) - CAD._cyl_z(64.0, 128.5, 18.0)
    j1_spur_66t = CAD._cyl_z(65.0, 72.0, 32.9) - CAD._cyl_z(64.5, 72.5, 25.05)

    # Compact front turret deck (Z=123.5..129.5 mm, X=-56..+39.5 trimmed to R=39.5 front, Y=±43.5 = 87 mm!)
    deck_raw = (
        bd.Location((-28.0, 0.0, 126.5)) * bd.Box(56.0, 87.0, 6.0)
        + CAD._cyl_z(123.5, 129.5, D_NOSE_R_MM)
    )
    turret_deck = deck_raw - CAD._cyl_z(123.0, 130.0, 25.1)

    # Twin 87 mm colliding side-rails (Y=+35.5..+43.5 & -43.5..-35.5) rising from deck Z=129.7 to J2_Z=216.0!
    def _rail(y0: float, y1: float, bore_r: float) -> bd.Solid:
        yc = 0.5 * (y0 + y1)
        yw = y1 - y0
        post = bd.Location((0.0, yc, 0.5 * (129.7 + US_J2_Z_MM))) * bd.Box(44.0, yw, US_J2_Z_MM - 129.7)
        boss = CAD._cyl_y(y0, y1, 22.0, x=0.0, z=US_J2_Z_MM)
        # Rear strut connecting back toward motor spine (stops at X=-56 mm, clear of M_j2 X_max=-68!)
        rib = bd.Location((-34.0, yc, 155.0)) * bd.Box(38.0, yw, 50.0)
        return (post + boss + rib) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, bore_r, x=0.0, z=US_J2_Z_MM)

    cheek_pos = _rail(35.5, 43.5, 9.75)   # Clears R=9.5 j2_hub_sleeve
    cheek_neg = _rail(-43.5, -35.5, 8.75)  # Clears R=8.5 j3_coax_sleeve

    # Twin symmetric vertical motor-bay carrier webs at Y=-22..-14 & Y=+14..+22 (clamp BOTH Pittman 14203 cans!)
    # Sits cleanly above turret_deck Z=129.7 front; drops behind X=-60 to wrap M_j2 & M_j3 (0.000 mm^3 clash!)
    def _motor_web(y0: float, y1: float) -> bd.Solid:
        yc = 0.5 * (y0 + y1)
        yw = y1 - y0
        front_tie = bd.Location((-43.0, yc, 147.0)) * bd.Box(26.0, yw, 34.4)  # Z=129.8..164.2
        lower_arm = A01._solid_taper_hull_xz(-50.0, 148.0, 14.0, US_M2_X_MM, US_M2_Z_MM, 33.0, y0, y1)
        upper_arm = A01._solid_taper_hull_xz(US_M2_X_MM, US_M2_Z_MM, 33.0, US_M3_X_MM, US_M3_Z_MM, 33.0, y0, y1)
        top_tie = A01._solid_taper_hull_xz(US_M3_X_MM, US_M3_Z_MM, 16.0, -34.0, 175.0, 14.0, y0, y1)
        raw = front_tie + lower_arm + upper_arm + top_tie
        deck_clearance = bd.Location((-28.0, yc, 126.5)) * bd.Box(57.0, yw + 2.0, 6.4)
        return (
            raw
            - deck_clearance
            - CAD._cyl_y(y0 - 1.0, y1 + 1.0, CAD.J23_MOT_R + 0.25, x=US_M2_X_MM, z=US_M2_Z_MM)
            - CAD._cyl_y(y0 - 1.0, y1 + 1.0, CAD.J23_MOT_R + 0.25, x=US_M3_X_MM, z=US_M3_Z_MM)
        )

    motor_web_pos = _motor_web(14.0, 22.0)
    motor_web_neg = _motor_web(-22.0, -14.0)

    # VERT_Z216 Vertical Twin-Motor Stacks with Allied KEB Combistop 08 Size 0B (Ø40x26+5=31 mm, 0.30 N*m, DE/MN)!
    # Zero STEPPERONLINE SWB-01! Base belt planes at +-97.5..+-106.5 (+0.30 mm clear of PLG52 gearboxes +-92.4!).
    brk_r, brk_l = 20.0, 31.0
    j2_motor = CAD._cyl_y(-67.4, 26.66, CAD.J23_MOT_R, x=US_M2_X_MM, z=US_M2_Z_MM)
    j2_gb = CAD._cyl_y(26.9, 92.4, CAD.J23_GB_R, x=US_M2_X_MM, z=US_M2_Z_MM)
    j2_pinion = CAD._cyl_y(95.5, 108.5, _rt(US_B2_Z1), x=US_M2_X_MM, z=US_M2_Z_MM)
    j2_brake_allied = CAD._cyl_y(-67.7 - brk_l, -67.7, brk_r, x=US_M2_X_MM, z=US_M2_Z_MM)
    j2_enc = CAD._cyl_y(-67.7 - brk_l - 0.3 - CAD.J23_ENC_L, -67.7 - brk_l - 0.3, CAD.J23_ENC_R, x=US_M2_X_MM, z=US_M2_Z_MM)

    j3_motor = CAD._cyl_y(-26.66, 67.4, CAD.J23_MOT_R, x=US_M3_X_MM, z=US_M3_Z_MM)
    j3_gb = CAD._cyl_y(-92.4, -26.9, CAD.J23_GB_R, x=US_M3_X_MM, z=US_M3_Z_MM)
    j3_pinion = CAD._cyl_y(-108.5, -95.5, _rt(US_B3_Z1), x=US_M3_X_MM, z=US_M3_Z_MM)
    j3_brake_allied = CAD._cyl_y(67.7, 67.7 + brk_l, brk_r, x=US_M3_X_MM, z=US_M3_Z_MM)
    j3_enc = CAD._cyl_y(67.7 + brk_l + 0.3, 67.7 + brk_l + 0.3 + CAD.J23_ENC_L, CAD.J23_ENC_R, x=US_M3_X_MM, z=US_M3_Z_MM)

    # J2 main axle + output AMT212D-V encoder
    j2_axle = CAD._cyl_y(-114.0, 114.0, 6.0, x=0.0, z=US_J2_Z_MM)
    j2_out_enc = CAD._cyl_y(114.5, 123.5, 13.0, x=0.0, z=US_J2_Z_MM)

    # Exact deflected 9 mm base belts (b2 399-3MGT-09 on +Y; b3 375-3MGT-09 on -Y) + idlers + guards
    def _build_base_belt_set(mx: float, mz: float, z1: int, z2: int, binfo: dict[str, Any], y0: float, y1: float) -> tuple[bd.Solid, bd.Solid, bd.Solid]:
        r1, r2 = _rt(z1), _rt(z2)
        xi, rid, zn = binfo["idler_xi_mm"], binfo["idler_r_mm"], binfo["idler_z_nom_mm"]
        zl, zh = binfo["idler_z_wc_range_mm"]
        ang_deg = math.degrees(math.atan2(US_J2_Z_MM - mz, 0.0 - mx))
        # Build in local XZ where motor=(0,0) and J2=(C,0); place at (mx, 0, mz) rotated by -ang_deg around Y!
        b_loc = A01._exact_deflected_belt_solid_xz(US_C_BASE_MM, r1, r2, xi, zn, rid, y0, y1, thick=2.4)
        belt = bd.Location((mx, 0.0, mz)) * bd.Rot(0.0, -ang_deg, 0.0) * b_loc
        # Idler roller + axle stub in local frame -> rotated to turret frame
        id_loc = CAD._cyl_y(y0, y1, rid, x=xi, z=zn) + CAD._cyl_y(y0 - 2.0, y1 + 2.0, 3.0, x=xi, z=zn)
        idler = bd.Location((mx, 0.0, mz)) * bd.Rot(0.0, -ang_deg, 0.0) * id_loc
        # Enclosed PC-ABS belt guard shell around full [zl..zh] ISO 13050 corner travel & 13 mm pulleys (93.5..106.5)
        g_rin = r2 + 4.0
        g_rout = g_rin + 1.8
        ym_lo, ym_hi = y0 - 4.8, y1 + 4.8
        g_out = (
            A01._solid_taper_hull_xz(0.0, 0.0, r1 + 5.8, US_C_BASE_MM, 0.0, g_rout, ym_lo, ym_hi)
            + CAD._cyl_y(ym_lo, ym_hi, rid + 4.2, x=xi, z=zl)
            + CAD._cyl_y(ym_lo, ym_hi, rid + 4.2, x=xi, z=zh)
        )
        g_in = (
            A01._solid_taper_hull_xz(0.0, 0.0, r1 + 4.0, US_C_BASE_MM, 0.0, g_rin, ym_lo + 1.6, ym_hi - 1.6)
            + CAD._cyl_y(ym_lo + 1.6, ym_hi - 1.6, rid + 2.4, x=xi, z=zl)
            + CAD._cyl_y(ym_lo + 1.6, ym_hi - 1.6, rid + 2.4, x=xi, z=zh)
        )
        id_slot_mid = 0.5 * (zl + zh)
        id_slot_span = max(0.2, zh - zl)
        id_axle_slot = (
            CAD._cyl_y(ym_lo - 2.0, ym_hi + 2.0, 3.3, x=xi, z=zl)
            + CAD._cyl_y(ym_lo - 2.0, ym_hi + 2.0, 3.3, x=xi, z=zh)
            + bd.Location((xi, 0.5 * (ym_lo + ym_hi), id_slot_mid)) * bd.Box(6.6, (ym_hi - ym_lo) + 4.0, id_slot_span)
        )
        guard_loc = (
            (g_out - g_in)
            - CAD._cyl_y(ym_lo - 2.0, ym_hi + 2.0, 12.5, x=0.0, z=0.0)
            - CAD._cyl_y(ym_lo - 2.0, ym_hi + 2.0, 14.5, x=US_C_BASE_MM, z=0.0)
            - id_axle_slot
        )
        guard = bd.Location((mx, 0.0, mz)) * bd.Rot(0.0, -ang_deg, 0.0) * guard_loc
        return belt, idler, guard

    j2_base_belt, j2_idler, j2_belt_guard = _build_base_belt_set(
        US_M2_X_MM, US_M2_Z_MM, US_B2_Z1, US_B2_Z2, belts["b2_399_3mgt_09"], 97.5, 106.5
    )
    j3_base_belt, j3_base_idler, j3_belt_guard = _build_base_belt_set(
        US_M3_X_MM, US_M3_Z_MM, US_B3_Z1, US_B3_Z2, belts["b3_375_3mgt_09"], -106.5, -97.5
    )

    return {
        "spindle": spindle,
        "j1_spur_66t": j1_spur_66t,
        "turret_deck": turret_deck,
        "cheek_pos": cheek_pos,
        "cheek_neg": cheek_neg,
        "motor_web_pos": motor_web_pos,
        "motor_web_neg": motor_web_neg,
        "j2_motor": j2_motor,
        "j2_gb": j2_gb,
        "j2_pinion": j2_pinion,
        "j2_brake_allied": j2_brake_allied,
        "j2_enc": j2_enc,
        "j3_motor": j3_motor,
        "j3_gb": j3_gb,
        "j3_pinion": j3_pinion,
        "j3_brake_allied": j3_brake_allied,
        "j3_enc": j3_enc,
        "j2_axle": j2_axle,
        "j2_out_enc": j2_out_enc,
        "j2_base_belt": j2_base_belt,
        "j2_idler": j2_idler,
        "j2_belt_guard": j2_belt_guard,
        "j3_base_belt": j3_base_belt,
        "j3_base_idler": j3_base_idler,
        "j3_belt_guard": j3_belt_guard,
    }


def _build_upper_and_fore_opt140_155(belts: dict[str, Any]) -> tuple[dict[str, bd.Solid], dict[str, bd.Solid]]:
    """OPT_140_155 upper arm (el=28T/38T 381-3MGT-15) and forearm (L2=155.0 mm)."""
    r1_e, r2_e = _rt(US_EL_Z1), _rt(US_EL_Z2)
    eb_info = belts["el_381_3mgt_15"]
    xi_e, rid_e, zn_e = eb_info["idler_xi_mm"], eb_info["idler_r_mm"], eb_info["idler_z_nom_mm"]
    zl_e, zh_e = eb_info["idler_z_wc_range_mm"]

    # Pocketed CNC 6061-T6 pulleys (4.5 mm central web) & lean 9.5/8.5 mm hub sleeves to optimize H3 effective mass!
    j2_pulley_64t = (
        CAD._cyl_y(95.5, 108.5, _rt(US_B2_Z2), x=0.0, z=0.0)
        - CAD._cyl_y(95.0, 109.0, 6.2, x=0.0, z=0.0)
        - (CAD._cyl_y(95.2, 99.7, _rt(US_B2_Z2) - 4.0, x=0.0, z=0.0) - CAD._cyl_y(95.0, 100.0, 10.5, x=0.0, z=0.0))
        - (CAD._cyl_y(104.3, 108.8, _rt(US_B2_Z2) - 4.0, x=0.0, z=0.0) - CAD._cyl_y(104.0, 109.0, 10.5, x=0.0, z=0.0))
    )
    j3_in_48t = (
        CAD._cyl_y(-108.5, -95.5, _rt(US_B3_Z2), x=0.0, z=0.0)
        - CAD._cyl_y(-109.0, -95.0, 6.2, x=0.0, z=0.0)
        - (CAD._cyl_y(-108.8, -104.3, _rt(US_B3_Z2) - 3.8, x=0.0, z=0.0) - CAD._cyl_y(-109.0, -104.0, 9.5, x=0.0, z=0.0))
        - (CAD._cyl_y(-99.7, -95.2, _rt(US_B3_Z2) - 3.8, x=0.0, z=0.0) - CAD._cyl_y(-100.0, -95.0, 9.5, x=0.0, z=0.0))
    )
    j3_coax_28t = CAD._cyl_y(-16.5, 0.5, r1_e, x=0.0, z=0.0) - CAD._cyl_y(-17.0, 1.0, 6.2, x=0.0, z=0.0)

    def _uspine(y0: float, y1: float, boss_r: float, bore_r: float) -> bd.Solid:
        bar = bd.Location((US_L1_MM * 0.5, 0.5 * (y0 + y1), 0.0)) * bd.Box(US_L1_MM, y1 - y0, 20.0)
        return (bar + CAD._cyl_y(y0, y1, boss_r, x=0.0) + CAD._cyl_y(y0, y1, 14.0, x=US_L1_MM)) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, bore_r, x=0.0) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, 5.2, x=US_L1_MM)

    u_spine_pos = _uspine(19.5, 23.0, 15.0, 6.2)
    u_spine_neg = _uspine(-23.0, -19.5, 19.0, 16.1) + (CAD._cyl_y(-23.9, -16.7, 19.0, x=0.0) - CAD._cyl_y(-24.4, -16.2, 16.1, x=0.0))
    j3_coax_brg_6804 = CAD._cyl_y(-23.8, -16.8, 16.0, x=0.0, z=0.0) - CAD._cyl_y(-24.2, -16.4, 10.1, x=0.0, z=0.0)
    j2_hub_sleeve = CAD._cyl_y(23.2, 95.3, 9.5, x=0.0, z=0.0) - CAD._cyl_y(22.5, 96.0, 6.2, x=0.0, z=0.0)
    j3_coax_sleeve = CAD._cyl_y(-95.3, -16.7, 8.5, x=0.0, z=0.0) - CAD._cyl_y(-96.0, -16.0, 6.2, x=0.0, z=0.0)
    u_tie_x = 46.0
    u_cross_tie = bd.Location((u_tie_x, 0.0, -2.0)) * bd.Box(14.0, 38.6, 8.0)

    z_stad_lo, z_stad_hi = zl_e - 0.30, zh_e + 0.30
    z_stad_mid, z_stad_span = 0.5 * (z_stad_lo + z_stad_hi), z_stad_hi - z_stad_lo
    brk_top_z, brk_cut_z = z_stad_hi + 4.50, z_stad_hi + 4.90
    j3_upper_belt = A01._exact_deflected_belt_solid_xz(US_L1_MM, r1_e, r2_e, xi_e, zn_e, rid_e, -15.5, -0.5, thick=2.4)
    j3_elbow_idler = (
        CAD._cyl_y(-15.5, -0.5, rid_e, x=xi_e, z=zn_e)
        + CAD._cyl_y(-19.2, -0.5, 2.5, x=xi_e, z=zn_e)
        + bd.Location((xi_e, -17.45, 0.5 * brk_top_z)) * bd.Box(7.0, 3.5, brk_top_z)
    )
    blister_out = (
        CAD._cyl_y(-19.2, 2.4, 11.2, x=xi_e, z=z_stad_lo)
        + CAD._cyl_y(-19.2, 2.4, 11.2, x=xi_e, z=z_stad_hi)
        + bd.Location((xi_e, -8.4, z_stad_mid)) * bd.Box(22.4, 21.6, z_stad_span)
    )
    blister_in = (
        CAD._cyl_y(-17.4, 0.8, 9.6, x=xi_e, z=z_stad_lo)
        + CAD._cyl_y(-17.4, 0.8, 9.6, x=xi_e, z=z_stad_hi)
        + bd.Location((xi_e, -8.3, z_stad_mid)) * bd.Box(19.2, 18.2, z_stad_span)
    )
    axle_slot = (
        CAD._cyl_y(-19.5, -16.5, 2.8, x=xi_e, z=z_stad_lo)
        + CAD._cyl_y(-19.5, -16.5, 2.8, x=xi_e, z=z_stad_hi)
        + bd.Location((xi_e, -18.0, z_stad_mid)) * bd.Box(5.6, 3.0, z_stad_span)
    )
    elbow_outer = A01._solid_taper_hull_xz(0.0, 0.0, 19.0, US_L1_MM, 0.0, 24.0, -19.2, 2.4) + blister_out
    elbow_inner = A01._solid_taper_hull_xz(0.0, 0.0, 17.4, US_L1_MM, 0.0, 22.2, -17.4, 0.8) + blister_in
    j3_elbow_belt_guard = (
        (elbow_outer - elbow_inner)
        - CAD._cyl_y(-19.5, -16.5, 19.3, x=0.0, z=0.0)
        - CAD._cyl_y(-19.5, -16.5, 10.5, x=0.0, z=0.0)
        - CAD._cyl_y(0.5, 3.0, 6.6, x=0.0, z=0.0)
        - CAD._cyl_y(-19.5, 3.0, 5.6, x=US_L1_MM, z=0.0)
        - bd.Location((u_tie_x, -8.4, -2.0)) * bd.Box(14.6, 24.0, 8.6)
        - bd.Location((xi_e, -17.45, 0.5 * (brk_cut_z - 0.50))) * bd.Box(7.6, 4.2, brk_cut_z + 0.50)
        - axle_slot
    )
    u_sh_x1 = xi_e - 14.5
    u_sh_cx, u_sh_len = 0.5 * (26.0 + u_sh_x1) + 0.75, (u_sh_x1 - 26.0) + 5.5
    u_shell_raw = CAD._cone_x(26.0, u_sh_x1, 34.2, 33.7) - CAD._cone_x(25.5, u_sh_x1 + 0.5, 32.0, 31.5)
    u_shell_hi = u_shell_raw & (bd.Location((u_sh_cx, 0.0, 0.4)) * bd.Box(u_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    u_shell_lo = u_shell_raw & (bd.Location((u_sh_cx, 0.0, -0.4)) * bd.Box(u_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX)))

    upper = {
        "j2_pulley_64t": j2_pulley_64t,
        "j3_in_48t": j3_in_48t,
        "j3_coax_28t": j3_coax_28t,
        "j3_coax_brg_6804": j3_coax_brg_6804,
        "j2_hub_sleeve": j2_hub_sleeve,
        "j3_coax_sleeve": j3_coax_sleeve,
        "u_spine_pos": u_spine_pos,
        "u_spine_neg": u_spine_neg,
        "u_cross_tie": u_cross_tie,
        "j3_upper_belt": j3_upper_belt,
        "j3_elbow_idler": j3_elbow_idler,
        "j3_elbow_belt_guard": j3_elbow_belt_guard,
        "u_shell_hi": u_shell_hi,
        "u_shell_lo": u_shell_lo,
    }

    # Forearm (exact L2 = 155.0 mm stock C-Rev2.10 geometry with j3_pulley_38t!)
    prev_l1, prev_l2 = CAD.L1_MM, CAD.L2_MM
    CAD.L1_MM, CAD.L2_MM = US_L1_MM, US_L2_MM
    try:
        fore_stock = CAD._build_forearm_local()
    finally:
        CAD.L1_MM, CAD.L2_MM = prev_l1, prev_l2
    fore = {k: v for k, v in fore_stock.items() if k != "j3_pulley_44t"}
    fore["j3_pulley_38t"] = CAD._cyl_y(-16.5, 0.5, r2_e, x=0.0, z=0.0) - CAD._cyl_y(-17.0, 1.0, 5.2, x=0.0, z=0.0)
    return upper, fore


def _build_wrist_p64_track_b1(jaw_half_open_mm: float = 15.0) -> dict[str, bd.Solid]:
    """Compact 64x24 mm split palm + Track B1 vgroove_dragonskin 7.10 mm closed 301SS blades + Dragon Skin 10 NV pads."""
    # Reuse exact frozen wrist pitch/roll base (j4_axle .. wrist_flange)
    base_w = CAD._build_wrist_gripper_local(jaw_half_open_mm=jaw_half_open_mm)
    wrist: dict[str, bd.Solid] = {
        k: base_w[k]
        for k in ("j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor", "wrist_flange")
    }
    # Compact 64.0 x 24.0 x 25.0 mm 2-piece CNC Delrin AF split palm (Y=-32..+32, Z=-12..+12, X=73..98)
    # 58.0 mm internal track span (Y=-29..+29); 22 mm vertical clearance clears 132 mm peg finials & narrow tray rims!
    palm_rear = (
        bd.Location((78.3, 0.0, 0.0)) * bd.Box(10.5, PALM_W_Y_MM, PALM_H_Z_MM)
        - bd.Location((79.5, 0.0, 0.0)) * bd.Box(8.5, 58.0, 17.0)
        - CAD._cyl_x(72.0, 84.0, 2.2, y=0.0, z=0.0)
    )
    palm_front = (
        bd.Location((90.9, 0.0, 0.0)) * bd.Box(14.2, PALM_W_Y_MM, PALM_H_Z_MM)
        - bd.Location((86.5, 0.0, 0.0)) * bd.Box(8.5, 58.0, 17.0)
        - bd.Location((94.0, 0.0, 0.0)) * bd.Box(10.0, 56.0, 3.4)  # 3.4 mm ISO 13857 front finger slots
        - CAD._cyl_x(83.0, 93.0, 2.2, y=0.0, z=0.0)
    )
    # Compact J6 motor & gear stack sitting flush at X=85.5, Z=+23.5 mm (clearing wrist_flange X<=73.0 and palm Z<=12.0!)
    j6_motor = CAD._cyl_y(-18.0, 18.0, 9.5, x=85.5, z=23.5)
    j6_sleeve = CAD._cyl_y(-19.5, 19.5, 11.2, x=85.5, z=23.5) - CAD._cyl_y(-18.2, 18.2, 9.7, x=85.5, z=23.5)
    j6_gear_base = bd.Location((76.5, 0.0, 17.5)) * bd.Box(5.0, 26.0, 10.5) - CAD._cyl_y(-20.0, 20.0, 11.4, x=85.5, z=23.5)
    j6_rack_pinion = CAD._cyl_x(76.0, 83.2, 5.6, y=0.0, z=0.0) + CAD._cyl_x(73.2, 92.0, 2.0, y=0.0, z=0.0)

    # Dual captured 18 mm racks inside Y=-28.5..+28.5 (clear stroke 0.0 -> 44+ mm; B1-ConcaveV closed pair = 7.100 mm!)
    y_off = jaw_half_open_mm
    def _jaw(sign: float) -> tuple[bd.Solid, bd.Solid, bd.Solid]:
        rack = bd.Location((79.6, sign * (10.0 + 0.5 * y_off), sign * 6.4)) * bd.Box(6.8, 17.0, 3.0)
        # Beveled under-scoop 301SS stainless finger blade (2.55 mm thick; outer face at Y = +-(y_off + 3.55 mm) -> 7.10 mm closed!)
        # Passes cleanly through 3.4 mm ISO 13857 front slot (X=84..98, Z=-1.5..+1.5), then flares to 12 mm outside X>=98.4!
        y_blade_ctr = sign * (y_off + PAD_THK_DRAGONSKIN_MM + 0.5 * BLADE_THK_301SS_MM)
        blade = (
            bd.Location((119.5, y_blade_ctr, 0.0)) * bd.Box(42.0, BLADE_THK_301SS_MM, 12.0)
            + bd.Location((92.0, y_blade_ctr, 0.0)) * bd.Box(15.0, BLADE_THK_301SS_MM, 2.9)
        )
        # Unified B1-ConcaveV opposing concave V-groove pad (US Smooth-On Dragon Skin 10 NV, Shore 10A):
        # Inner contact face sits at Y = +-(y_off + 0.18125 mm) at g=0 (+0.3625 mm opposing gap, 0 self-penetration),
        # with shallow 0.20 mm opposing +-0.45 rad concave V-groove pocket (leaving >=0.60 mm continuous backing -> single manifold!).
        pad_t = PAD_THK_DRAGONSKIN_MM - 0.18125  # 0.81875 mm thick
        y_pad_ctr = sign * (y_off + 0.18125 + 0.5 * pad_t)
        pad_raw = bd.Location((119.5, y_pad_ctr, 0.0)) * bd.Box(38.0, pad_t, 11.0)
        v_cut = (
            bd.Location((119.5, sign * (y_off + 0.05), 0.0))
            * bd.Rot(0.0, 0.0, math.degrees(CONCAVEV_EULER_Z_RAD) * sign)
            * bd.Box(2.4, 0.22, 11.4)
        )
        pad = pad_raw - v_cut
        return rack, blade, pad

    rack_r, blade_r, pad_r = _jaw(1.0)
    rack_l, blade_l, pad_l = _jaw(-1.0)

    wrist.update({
        "grip_body_rear": palm_rear,
        "grip_body_front": palm_front,
        "j6_motor": j6_motor,
        "j6_motor_sleeve": j6_sleeve,
        "j6_gear_base": j6_gear_base,
        "j6_rack_pinion": j6_rack_pinion,
        "rack_r": rack_r,
        "blade_r": blade_r,
        "pad_r": pad_r,
        "rack_l": rack_l,
        "blade_l": blade_l,
        "pad_l": pad_l,
    })
    return wrist


def _check_over_wall_bridge_beam() -> dict[str, Any]:
    """Fixed-fixed & cantilever structural check on Z=76..86 mm (10 mm thick x 132 mm wide) over-wall bridge."""
    # Span across wall_left gap: X=-25.0..-12.5 = 12.5 mm clear span (conservative 20 mm effective span)
    l_m = 0.020
    b_m = 0.132
    h_m = 0.010
    e_6061_pa = 68.9e9
    sy_6061_pa = 276e6
    ix_m4 = (b_m * h_m**3) / 12.0
    f_n = 100.0
    m_nm = 6.0
    # Conservative combined bending stress (fixed-fixed end moment F*L/8 + M)
    m_max = (f_n * l_m) / 8.0 + m_nm
    sigma_mpa = (m_max * (0.5 * h_m) / ix_m4) * 1e-6
    defl_um = ((f_n * l_m**3) / (192.0 * e_6061_pa * ix_m4) + (m_nm * l_m**2) / (16.0 * e_6061_pa * ix_m4)) * 1e6
    fos = (sy_6061_pa * 1e-6) / sigma_mpa
    return {
        "material": "6061-T6 (or A36 steel upgrade)",
        "section_mm": [132.0, 10.0],
        "effective_span_mm": 20.0,
        "load_case": "100 N vertical + 6.0 N*m moment",
        "max_bending_stress_mpa": round(sigma_mpa, 2),
        "yield_fos": round(fos, 1),
        "fixed_fixed_deflection_um": round(defl_um, 2),
        "passes_fos_10x": bool(fos >= 10.0),
    }


def _place_ustraddle(
    base: dict[str, bd.Solid],
    turret: dict[str, bd.Solid],
    upper: dict[str, bd.Solid],
    fore: dict[str, bd.Solid],
    wrist: dict[str, bd.Solid],
    q1_deg: float = 0.0,
    q2_deg: float = 0.0,
    q3_deg: float = 0.0,
    q4_deg: float = 0.0,
    q5_deg: float = 0.0,
) -> list[tuple[str, str, bd.Solid]]:
    items: list[tuple[str, str, bd.Solid]] = [("base", k, s) for k, s in base.items()]
    t_tur = bd.Rot(0.0, 0.0, q1_deg)
    for k, s in turret.items():
        items.append(("turret", k, t_tur * s))
    t_up = t_tur * bd.Location((0.0, 0.0, US_J2_Z_MM)) * bd.Rot(0.0, q2_deg, 0.0)
    for k, s in upper.items():
        items.append(("upper", k, t_up * s))
    t_fo = t_up * bd.Location((US_L1_MM, 0.0, 0.0)) * bd.Rot(0.0, q3_deg, 0.0)
    for k, s in fore.items():
        items.append(("fore", k, t_fo * s))
    t_wr = t_fo * bd.Location((US_L2_MM, 0.0, 0.0)) * bd.Rot(0.0, q4_deg, 0.0)
    t_roll = t_wr * bd.Location((CAD.L_WRIST_MM, 0.0, 0.0)) * bd.Rot(q5_deg, 0.0, 0.0) * bd.Location((-CAD.L_WRIST_MM, 0.0, 0.0))
    pre_roll = {"j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor"}
    for k, s in wrist.items():
        items.append(("wrist", k, (t_wr if k in pre_roll else t_roll) * s))
    return items


def build_report(export_stls_dir: Path | None = None) -> dict[str, Any]:
    belts = _solve_belts()
    base = _build_base_u_straddle()
    turret = _build_turret_vert_z216(belts)
    upper, fore = _build_upper_and_fore_opt140_155(belts)
    wrist = _build_wrist_p64_track_b1(jaw_half_open_mm=15.0)
    wrist_closed = _build_wrist_p64_track_b1(jaw_half_open_mm=0.0)

    groups = {"base": base, "turret": turret, "upper": upper, "fore": fore, "wrist": wrist}
    total_solids = sum(len(g) for g in groups.values())
    non_single = [
        f"{gn}.{k}({len(s.solids())})"
        for gn, gd in groups.items()
        for k, s in gd.items()
        if len(s.solids()) != 1
    ]

    # 1. Zero-pose all-pairs check + wall_left obstacle check + ep411 front-prop check
    zero_items = _place_ustraddle(base, turret, upper, fore, wrist)
    n_pairs_zero, clashes_zero = CAD._all_pairs_check(zero_items)

    wall_left_box = bd.Location((0.5 * (WALL_LEFT_X[0] + WALL_LEFT_X[1]), 0.0, 30.0)) * bd.Box(
        WALL_LEFT_X[1] - WALL_LEFT_X[0], 400.0, 60.0
    )
    wall_clashes: dict[str, float] = {}
    wall_min_clear = 999.0
    for gn, kn, s in zero_items:
        v = CAD._inter_mm3(s, wall_left_box)
        if v >= 1e-3:
            wall_clashes[f"{gn}.{kn}"] = round(v, 4)
        d = float(s.distance(wall_left_box))
        if d < wall_min_clear:
            wall_min_clear = d

    d_nose_to_wall_mm = round(float(base["base_d_nose"].distance(wall_left_box)), 3)
    sled_to_wall_mm = round(float(base["rear_sled_plate"].distance(wall_left_box)), 3)
    bridge_to_wall_mm = round(float(base["over_wall_bridge"].distance(wall_left_box)), 3)
    j1_bull_to_wall_mm = round(float(turret["j1_spur_66t"].distance(wall_left_box)), 3)

    # Check front D-nose & base max +X protrusion below Z=120 mm (against ep411 r=42.815 mm)
    base_max_x_below_120 = max(
        float(s.bounding_box().max.X)
        for gn, kn, s in zero_items
        if gn in ("base", "turret") and s.bounding_box().min.Z < 120.0
    )
    ep411_clear_mm = round(42.815 - base_max_x_below_120, 3)

    # Check closed Track B1-ConcaveV 301SS + Dragon Skin 10 NV blade total outer Y width & opposing pad gap
    closed_b_r = wrist_closed["blade_r"].bounding_box()
    closed_b_l = wrist_closed["blade_l"].bounding_box()
    track_b1_closed_pair_y_mm = round(float(closed_b_r.max.Y - closed_b_l.min.Y), 3)
    clip_slot_margin_per_side_mm = round(0.5 * (8.0 - track_b1_closed_pair_y_mm), 3)
    b1_g0_pad_gap_mm = round(float(wrist_closed["pad_r"].distance(wrist_closed["pad_l"])), 4)
    b1_g0_self_inter_mm3 = round(CAD._inter_mm3(wrist_closed["pad_r"], wrist_closed["pad_l"]), 4)

    # 1b. Live 9-corner ISO 13050 OCCT belt sweep (3x b2 + 3x b3 + 3x el against turret/upper & guards)
    iso_corner_clashes: dict[str, dict[str, float]] = {}
    def _sweep_base_belt_corners(tag: str, mx: float, mz: float, z1: int, z2: int, binfo: dict[str, Any], y0: float, y1: float, skip_keys: set[str]) -> None:
        r1, r2 = _rt(z1), _rt(z2)
        xi, rid = binfo["idler_xi_mm"], binfo["idler_r_mm"]
        zl, zh = binfo["idler_z_wc_range_mm"]
        ang_deg = math.degrees(math.atan2(US_J2_Z_MM - mz, 0.0 - mx))
        for cname, z_id in (("nom", binfo["idler_z_nom_mm"]), ("iso_short_long_cd", zh), ("iso_long_short_cd", zl)):
            b_loc = A01._exact_deflected_belt_solid_xz(US_C_BASE_MM, r1, r2, xi, z_id, rid, y0, y1, thick=2.4)
            id_loc = CAD._cyl_y(y0, y1, rid, x=xi, z=z_id) + CAD._cyl_y(y0 - 2.0, y1 + 2.0, 3.0, x=xi, z=z_id)
            b_sol = bd.Location((mx, 0.0, mz)) * bd.Rot(0.0, -ang_deg, 0.0) * b_loc
            i_sol = bd.Location((mx, 0.0, mz)) * bd.Rot(0.0, -ang_deg, 0.0) * id_loc
            cl: dict[str, float] = {}
            for gn, kn, s in zero_items:
                if gn == "turret" and kn in skip_keys:
                    continue
                vb = CAD._inter_mm3(b_sol, s)
                vi = CAD._inter_mm3(i_sol, s)
                if vb >= 1e-3:
                    cl[f"belt_vs_{gn}.{kn}"] = round(vb, 4)
                if vi >= 1e-3:
                    cl[f"idler_vs_{gn}.{kn}"] = round(vi, 4)
            if cl:
                iso_corner_clashes[f"{tag}_{cname}"] = cl

    _sweep_base_belt_corners("b2", US_M2_X_MM, US_M2_Z_MM, US_B2_Z1, US_B2_Z2, belts["b2_399_3mgt_09"], 97.5, 106.5, {"j2_base_belt", "j2_idler"})
    _sweep_base_belt_corners("b3", US_M3_X_MM, US_M3_Z_MM, US_B3_Z1, US_B3_Z2, belts["b3_375_3mgt_09"], -106.5, -97.5, {"j3_base_belt", "j3_base_idler"})
    eb = belts["el_381_3mgt_15"]
    for cname, z_id in (("nom", eb["idler_z_nom_mm"]), ("iso_short_long_cd", eb["idler_z_wc_range_mm"][1]), ("iso_long_short_cd", eb["idler_z_wc_range_mm"][0])):
        b_loc = A01._exact_deflected_belt_solid_xz(US_L1_MM, _rt(US_EL_Z1), _rt(US_EL_Z2), eb["idler_xi_mm"], z_id, eb["idler_r_mm"], -15.5, -0.5, thick=2.4)
        i_loc = CAD._cyl_y(-15.5, -0.5, eb["idler_r_mm"], x=eb["idler_xi_mm"], z=z_id) + CAD._cyl_y(-19.2, -0.5, 2.5, x=eb["idler_xi_mm"], z=z_id)
        b_sol = bd.Location((0.0, 0.0, US_J2_Z_MM)) * b_loc
        i_sol = bd.Location((0.0, 0.0, US_J2_Z_MM)) * i_loc
        cl_e: dict[str, float] = {}
        for gn, kn, s in zero_items:
            if gn == "upper" and kn in {"j3_upper_belt", "j3_elbow_idler"}:
                continue
            vb = CAD._inter_mm3(b_sol, s)
            vi = CAD._inter_mm3(i_sol, s)
            if vb >= 1e-3:
                cl_e[f"belt_vs_{gn}.{kn}"] = round(vb, 4)
            if vi >= 1e-3:
                cl_e[f"idler_vs_{gn}.{kn}"] = round(vi, 4)
        if cl_e:
            iso_corner_clashes[f"el_{cname}"] = cl_e

    # 1c. Live dual-axis (j2 + j3) Allied brake envelope sweep (Miki BXW-02-10L, KEB 08 0B, Ogura MCNB-5G, direct & +5 mm adapter)
    # Proves open VERT_Z216 rear bay eliminates the old Ø272 dome +5 mm adapter encoder clash!
    brake_envelope_sweep: dict[str, Any] = {}
    brake_candidates = [
        ("miki_bxw_02_10l_direct", 18.6, 18.0),
        ("miki_bxw_02_10l_plus5mm", 18.6, 23.0),
        ("keb_08_0b_direct", 20.0, 26.0),
        ("keb_08_0b_plus5mm", 20.0, 31.0),
        ("ogura_mcnb_5g_direct", 22.5, 25.0),
        ("ogura_mcnb_5g_plus5mm", 22.5, 30.0),
    ]
    non_brake_items = [(gn, kn, s) for gn, kn, s in zero_items if not (gn == "turret" and kn in {"j2_brake_allied", "j2_enc", "j3_brake_allied", "j3_enc"})]
    for bname, br_r, br_l in brake_candidates:
        b2 = CAD._cyl_y(-67.7 - br_l, -67.7, br_r, x=US_M2_X_MM, z=US_M2_Z_MM)
        e2 = CAD._cyl_y(-67.7 - br_l - 0.3 - CAD.J23_ENC_L, -67.7 - br_l - 0.3, CAD.J23_ENC_R, x=US_M2_X_MM, z=US_M2_Z_MM)
        b3 = CAD._cyl_y(67.7, 67.7 + br_l, br_r, x=US_M3_X_MM, z=US_M3_Z_MM)
        e3 = CAD._cyl_y(67.7 + br_l + 0.3, 67.7 + br_l + 0.3 + CAD.J23_ENC_L, CAD.J23_ENC_R, x=US_M3_X_MM, z=US_M3_Z_MM)
        cl_b: dict[str, float] = {}
        min_d = 999.0
        for ptag, psol in (("j2_brk", b2), ("j2_enc", e2), ("j3_brk", b3), ("j3_enc", e3)):
            for gn, kn, s in non_brake_items:
                v = CAD._inter_mm3(psol, s)
                if v >= 1e-3:
                    cl_b[f"{ptag}_vs_{gn}.{kn}"] = round(v, 4)
                if not (gn == "turret" and kn in {"j2_motor", "j3_motor"}):
                    d = float(psol.distance(s))
                    if d < min_d:
                        min_d = d
        brake_envelope_sweep[bname] = {
            "brake_od_mm": round(2.0 * br_r, 1),
            "stack_length_mm": br_l,
            "clashes_mm3": cl_b,
            "min_clear_to_neighbors_mm": round(min_d, 2),
            "passes_dual_axis_zero_clash": bool(len(cl_b) == 0),
        }

    # 2. Live 9-pose extreme ROM check (inter-group + wall_left)
    sweep_poses = [
        ("rom_j2_neg110_j3_115_j4_100", 0.0, -110.0, 115.0, 100.0, 0.0),
        ("rom_j2_pos25_j3_0_j4_0", 0.0, 25.0, 0.0, 0.0, 0.0),
        ("rom_j2_neg65_j3_115_j4_neg100", 0.0, -65.0, 115.0, -100.0, 0.0),
        ("rom_j2_neg35_j3_neg115_j4_100", 0.0, -35.0, -115.0, 100.0, 0.0),
        ("rom_work_vert_wrist", 0.0, -45.0, 90.0, 45.0, 0.0),
        ("rom_q1_pos60_work", 60.0, -45.0, 90.0, 45.0, 90.0),
        ("rom_q1_neg60_work", -60.0, -45.0, 90.0, 45.0, -90.0),
        ("rom_j4_neg100_q5_157", 0.0, -65.0, 115.0, -100.0, 157.0),
        ("rom_j4_pos100_q5_neg157", 0.0, -110.0, 115.0, 100.0, -157.0),
    ]
    rom_pairs = 0
    rom_clashes: dict[str, Any] = {}
    for pname, q1d, q2d, q3d, q4d, q5d in sweep_poses:
        p_items = _place_ustraddle(base, turret, upper, fore, wrist, q1d, q2d, q3d, q4d, q5d)
        cl: dict[str, float] = {}
        for i in range(len(p_items)):
            gi, ki, si = p_items[i]
            vw = CAD._inter_mm3(si, wall_left_box)
            if vw >= 1e-3:
                cl[f"{gi}.{ki}_vs_wall_left_mm3"] = round(vw, 4)
            for j in range(i + 1, len(p_items)):
                gj, kj, sj = p_items[j]
                if gi == gj:
                    continue
                rom_pairs += 1
                v = CAD._inter_mm3(si, sj)
                if v >= 1e-3:
                    cl[f"{gi}.{ki}_vs_{gj}.{kj}_mm3"] = round(v, 4)
        if cl:
            rom_clashes[pname] = cl

    # 3. Exact OCCT 3D mass/CoM/inertia -> True 2D Anti-Tip (0 kg extra ballast) & Live MuJoCo 4.2.0
    base_d = {
        "base_d_nose": CAD.RHO_6061, "rear_sled_plate": RHO_A36_STEEL,
        "rear_riser_pos": RHO_A36_STEEL, "rear_riser_neg": RHO_A36_STEEL,
        "over_wall_bridge": CAD.RHO_6061, "brg_housing": CAD.RHO_6061,
        "brg_lower": CAD.RHO_STEEL * 0.78, "brg_upper": CAD.RHO_STEEL * 0.78,
        "j1_motor": CAD.RHO_MOTOR_EFF, "j1_cradle": CAD.RHO_6061,
        "j1_bevel_in": CAD.RHO_STEEL, "j1_bevel_out": CAD.RHO_STEEL,
        "j1_vert_shaft": CAD.RHO_STEEL, "j1_spur_18t": CAD.RHO_STEEL,
    }
    turret_d = {
        "spindle": CAD.RHO_6061, "j1_spur_66t": CAD.RHO_STEEL, "turret_deck": CAD.RHO_6061,
        "cheek_pos": CAD.RHO_6061, "cheek_neg": CAD.RHO_6061,
        "motor_web_pos": CAD.RHO_6061, "motor_web_neg": CAD.RHO_6061,
        "j2_motor": CAD.RHO_MOTOR_EFF, "j2_gb": CAD.RHO_STEEL * 0.62, "j2_pinion": CAD.RHO_STEEL,
        "j2_brake_allied": CAD.RHO_STEEL * 0.72, "j2_enc": CAD.RHO_PCABS,
        "j3_motor": CAD.RHO_MOTOR_EFF, "j3_gb": CAD.RHO_STEEL * 0.62, "j3_pinion": CAD.RHO_STEEL,
        "j3_brake_allied": CAD.RHO_STEEL * 0.72, "j3_enc": CAD.RHO_PCABS,
        "j2_axle": CAD.RHO_STEEL, "j2_out_enc": CAD.RHO_PCABS,
        "j2_base_belt": CAD.RHO_BELT, "j2_idler": CAD.RHO_STEEL, "j2_belt_guard": CAD.RHO_PCABS,
        "j3_base_belt": CAD.RHO_BELT, "j3_base_idler": CAD.RHO_STEEL, "j3_belt_guard": CAD.RHO_PCABS,
    }
    upper_d = {
        "j2_pulley_64t": CAD.RHO_6061, "j3_in_48t": CAD.RHO_6061, "j3_coax_28t": CAD.RHO_6061,
        "j3_coax_brg_6804": CAD.RHO_STEEL * 0.78, "j2_hub_sleeve": CAD.RHO_6061, "j3_coax_sleeve": CAD.RHO_6061,
        "u_spine_pos": CAD.RHO_6061, "u_spine_neg": CAD.RHO_6061, "u_cross_tie": CAD.RHO_6061,
        "j3_upper_belt": CAD.RHO_BELT, "j3_elbow_idler": CAD.RHO_STEEL, "j3_elbow_belt_guard": CAD.RHO_PCABS,
        "u_shell_hi": CAD.RHO_PCABS, "u_shell_lo": CAD.RHO_PCABS,
    }
    fore_d = {
        "j3_axle": CAD.RHO_STEEL, "j3_out_enc": CAD.RHO_PCABS, "j3_pulley_38t": CAD.RHO_6061,
        "f_spine_pos": CAD.RHO_6061, "f_spine_neg": CAD.RHO_6061, "f_cross_tie": CAD.RHO_6061,
        "j4_motor": CAD.RHO_MOTOR_EFF, "j4_thermal_saddle": CAD.RHO_6061,
        "j4_bevel_pinion": CAD.RHO_STEEL, "j4_bevel_guard": CAD.RHO_PCABS, "f_shell_hi": CAD.RHO_PCABS, "f_shell_lo": CAD.RHO_PCABS,
    }
    wrist_d = {
        "j4_axle": CAD.RHO_STEEL, "j4_bevel_crown": CAD.RHO_STEEL, "j4_yoke_pos": CAD.RHO_6061, "j4_yoke_neg": CAD.RHO_6061,
        "wrist_collar": CAD.RHO_6061, "j5_motor": CAD.RHO_MOTOR_EFF, "wrist_flange": CAD.RHO_6061,
        "grip_body_rear": CAD.RHO_POM, "grip_body_front": CAD.RHO_POM, "j6_motor": CAD.RHO_MOTOR_EFF,
        "j6_motor_sleeve": CAD.RHO_6061, "j6_gear_base": CAD.RHO_6061, "j6_rack_pinion": CAD.RHO_STEEL,
        "rack_r": CAD.RHO_6061, "blade_r": RHO_301SS, "pad_r": RHO_SILICONE,
        "rack_l": CAD.RHO_6061, "blade_l": RHO_301SS, "pad_l": RHO_SILICONE,
    }
    ip = {
        "base": CAD._mass_com_inertia(base, base_d),
        "turret": CAD._mass_com_inertia(turret, turret_d),
        "upper": CAD._mass_com_inertia(upper, upper_d),
        "fore": CAD._mass_com_inertia(fore, fore_d),
        "wrist": CAD._mass_com_inertia(wrist, wrist_d),
    }
    ip["total_robot_kg"] = round(sum(ip[k]["mass_kg"] for k in ("base", "turret", "upper", "fore", "wrist")), 4)

    # Exact OCCT True 2D Anti-Tip (0 kg extra ballast; support polygon X = [-345.0, +39.5], Y = [-99.0, +99.0])
    m_b, x_b = ip["base"]["mass_kg"], ip["base"]["com_mm"][0]
    m_t, x_t = ip["turret"]["mass_kg"], ip["turret"]["com_mm"][0]
    m_u, x_u = ip["upper"]["mass_kg"], ip["upper"]["com_mm"][0]
    m_f, x_f = ip["fore"]["mass_kg"], US_L1_MM + ip["fore"]["com_mm"][0]
    m_w, x_w = ip["wrist"]["mass_kg"], US_L1_MM + US_L2_MM + ip["wrist"]["com_mm"][0]
    m_p, x_p = 0.500, US_L1_MM + US_L2_MM + 119.5
    m_tot_500 = m_b + m_t + m_u + m_f + m_w + m_p
    x_com_fwd_500 = (m_b * x_b + m_t * x_t + m_u * x_u + m_f * x_f + m_w * x_w + m_p * x_p) / m_tot_500
    tip_fwd_500_mm = round(D_NOSE_R_MM - x_com_fwd_500, 2)

    # Backward folded 0 g (q2=-110, q3=-70 -> arm folded over rear sled)
    c2, c23 = math.cos(math.radians(-110.0)), math.cos(math.radians(-180.0))
    m_tot_0 = m_b + m_t + m_u + m_f + m_w
    x_com_rear_0 = (
        m_b * x_b + m_t * x_t
        + m_u * (ip["upper"]["com_mm"][0] * c2)
        + m_f * (US_L1_MM * c2 + ip["fore"]["com_mm"][0] * c23)
        + m_w * (US_L1_MM * c2 + (US_L2_MM + ip["wrist"]["com_mm"][0]) * c23)
    ) / m_tot_0
    tip_rear_0_mm = round(x_com_rear_0 - SLED_X[0], 2)

    # Lateral q1=+-90 deg outstretched 500 g
    y_com_lat_500 = (m_t * x_t + m_u * x_u + m_f * x_f + m_w * x_w + m_p * x_p) / m_tot_500
    tip_lat_500_mm = round(SLED_Y_HALF - abs(y_com_lat_500), 2)

    # Live MuJoCo 4.2.0 coupled physics audit via exact OCCT inertias
    w_pitch_keys = ("j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor")
    w_jaw_r_keys = ("rack_r", "blade_r", "pad_r")
    w_jaw_l_keys = ("rack_l", "blade_l", "pad_l")
    w_roll_keys = tuple(k for k in wrist_closed if k not in set(w_pitch_keys) | set(w_jaw_r_keys) | set(w_jaw_l_keys))
    ip_wp = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_pitch_keys}, wrist_d)
    ip_wr = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_roll_keys}, wrist_d)
    ip_jr = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_jaw_r_keys}, wrist_d)
    ip_jl = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_jaw_l_keys}, wrist_d)
    ws = {
        "wrist_link": ip_wp,
        "roll_link": {"mass_kg": ip_wr["mass_kg"], "com_rel_roll_mm": [round(ip_wr["com_mm"][0] - CAD.L_WRIST_MM, 2), ip_wr["com_mm"][1], ip_wr["com_mm"][2]], "diaginertia_kgm2": ip_wr["diaginertia_kgm2"]},
        "jaw_r": {"mass_kg": ip_jr["mass_kg"], "com_rel_roll_closed_mm": [round(ip_jr["com_mm"][0] - CAD.L_WRIST_MM, 2), ip_jr["com_mm"][1], ip_jr["com_mm"][2]], "diaginertia_kgm2": ip_jr["diaginertia_kgm2"]},
        "jaw_l": {"mass_kg": ip_jl["mass_kg"], "com_rel_roll_closed_mm": [round(ip_jl["com_mm"][0] - CAD.L_WRIST_MM, 2), ip_jl["com_mm"][1], ip_jl["com_mm"][2]], "diaginertia_kgm2": ip_jl["diaginertia_kgm2"]},
    }
    cad_dict = {
        "concept": "Stage-2B U_STRADDLE_VERT_Z216_P64 (OPT_140_155, 64x24 palm, Track B1 7.10 mm 301SS+DragonSkin)",
        "solid_count": total_solids,
        "kinematics_mm": {"L1_mm": US_L1_MM, "L2_mm": US_L2_MM, "L_wrist_mm": CAD.L_WRIST_MM, "J2_Z_mm": US_J2_Z_MM},
        "link_inertial_properties": ip,
        "wrist_subassembly_inertial_properties": ws,
    }
    # Exact U_STRADDLE_VERT_Z216_P64 drivetrain parameters (N_J2=48.0, N_J3=48.8571, c=28/38, IA_J2=48^2*3.2e-5)
    PHYS = A01.PHYS
    prev_vals = (
        A01.A01_L1_MM, A01.A01_L2_MM, A01.A01_COAX_C, A01.A01_N_J2, A01.A01_N_J3,
        A01.A01_R_J2_72T_MM, A01.A01_R_J3_IN_48T_MM, A01.A01_R_J3_ELBOW_40T_MM,
        PHYS.IA_J2, PHYS.J2_CONT_HOT_65C_AMB_NM,
    )
    (
        A01.A01_L1_MM, A01.A01_L2_MM, A01.A01_COAX_C, A01.A01_N_J2, A01.A01_N_J3,
        A01.A01_R_J2_72T_MM, A01.A01_R_J3_IN_48T_MM, A01.A01_R_J3_ELBOW_40T_MM,
        PHYS.IA_J2, PHYS.J2_CONT_HOT_65C_AMB_NM,
    ) = (
        US_L1_MM, US_L2_MM, US_COAX_C, US_N_J2, US_N_J3,
        _rt(US_B2_Z2), _rt(US_B3_Z2), _rt(US_EL_Z2),
        (US_N_J2 ** 2) * 3.2e-5, round(prev_vals[9] * (US_N_J2 / 54.0), 4),
    )
    try:
        phys = A01._run_a01_mujoco_audit(cad_dict)
        # Strip stale A01 Ø272-dome / excluded SWB-01 keys and recompute exact U-Straddle belt & Wegiel-30 x_front=+39.5 mm reach!
        for _stale in (
            "swb01_j2_hold_nm", "swb01_j2_fos", "swb01_j3_hold_nm", "swb01_j3_fos",
            "tip_margin_static_0g_mm", "tip_margin_static_500g_mm",
            "wegiel30_64sq_sweep", "wegiel30_a8_reach_check",
        ):
            phys.pop(_stale, None)
        # Recompute j3_base_belt_n with exact 38/28 ratio (A01 helper hardcodes 40/28)
        tau3_exact = float(phys["worst_case_j3_drive_500g_nm"])
        j3_base_n = (tau3_exact * US_COAX_C) / (_rt(US_B3_Z2) * 1e-3)
        j3_base_fos = PHYS.GT3_9MM_WORK_N / j3_base_n
        phys["belt_working_fos"]["j3_base_9mm_static_n"] = round(j3_base_n, 1)
        phys["belt_working_fos"]["j3_base_9mm_fos"] = round(j3_base_fos, 2)
        phys["belt_working_fos"]["min_belt_fos"] = round(
            min(phys["belt_working_fos"]["j2_9mm_fos"], j3_base_fos, phys["belt_working_fos"]["j3_elbow_15mm_fos"]), 2
        )
        # Live U-Straddle Wegiel-30 64-square chess check placed at x_front=+39.5 mm + 8.5 mm standoff = 48.0 mm
        # (300x300 mm board, 30 mm border, 8x30 mm squares -> a8 center (303.0, +-105.0) => r = 320.68 mm!)
        xml_u = PHYS._build_xml(cad_dict, with_tasks=False, with_static_payload=False)
        mu_u = mujoco.MjModel.from_xml_string(xml_u)
        du_u = mujoco.MjData(mu_u)
        tcp_id = mujoco.mj_name2id(mu_u, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        x_near_board_mm = 48.0
        sq_grasp_ok = 0
        sq_transit_ok = 0
        a8_err_mm = 999.0
        for row in range(8):
            for col in range(8):
                sx = (x_near_board_mm + 45.0 + 30.0 * row) * 1e-3
                sy = (-105.0 + 30.0 * col) * 1e-3
                for mode, sz in (("grasp", 0.045), ("transit", 0.125)):
                    best_err = 999.0
                    ok_sq = False
                    for p_deg in (90.0, 84.0, 78.0, 72.0, 64.0, 55.0, 45.0, 96.0, 104.0, 112.0, 120.0):
                        q_sol = PHYS._solve_ik(np.array([sx, sy, sz]), math.radians(p_deg), 0.0)
                        du_u.qpos[:5] = q_sol
                        mujoco.mj_forward(mu_u, du_u)
                        err_mm = float(np.linalg.norm(du_u.site_xpos[tcp_id] - np.array([sx, sy, sz]))) * 1000.0
                        in_lim = bool(
                            -1.92 <= q_sol[1] <= 0.44 and -2.01 <= q_sol[2] <= 2.01 and -1.75 <= q_sol[3] <= 1.75
                        )
                        if err_mm < best_err:
                            best_err = err_mm
                        if err_mm < 1.0 and in_lim:
                            ok_sq = True
                            break
                    if ok_sq:
                        if mode == "grasp":
                            sq_grasp_ok += 1
                        else:
                            sq_transit_ok += 1
                    if row == 7 and col == 0 and mode == "grasp":
                        a8_err_mm = round(best_err, 3)
        phys["wegiel30_u_straddle_x_front_39p5mm"] = {
            "board_near_edge_x_mm": x_near_board_mm,
            "a8_radius_mm": round(math.hypot(x_near_board_mm + 45.0 + 210.0, 105.0), 2),
            "a8_grasp_ik_err_mm": a8_err_mm,
            "grasp_pass_count": sq_grasp_ok,
            "transit_pass_count": sq_transit_ok,
            "total_squares": 64,
            "all_64_grasp_and_transit_pass": bool(sq_grasp_ok == 64 and sq_transit_ok == 64),
        }
    finally:
        (
            A01.A01_L1_MM, A01.A01_L2_MM, A01.A01_COAX_C, A01.A01_N_J2, A01.A01_N_J3,
            A01.A01_R_J2_72T_MM, A01.A01_R_J3_IN_48T_MM, A01.A01_R_J3_ELBOW_40T_MM,
            PHYS.IA_J2, PHYS.J2_CONT_HOT_65C_AMB_NM,
        ) = prev_vals

    # Allied brake FoS on U_STRADDLE_VERT_Z216_P64 (ZERO STEPPERONLINE SWB-01!)
    tau2, tau3 = float(phys["worst_case_j2_coupled_drive_500g_nm"]), float(phys["worst_case_j3_drive_500g_nm"])
    allied_brakes = {
        "miki_bxw_02_10l_jp_mn": {"torque_nm": 0.25, "fos_j2": round(0.25 * US_N_J2 * 0.80 / tau2, 2), "fos_j3": round(0.25 * US_N_J3 * 0.80 / tau3, 2)},
        "keb_08_0b_de_mn": {"torque_nm": 0.30, "fos_j2": round(0.30 * US_N_J2 * 0.80 / tau2, 2), "fos_j3": round(0.30 * US_N_J3 * 0.80 / tau3, 2)},
        "ogura_mcnb_5g_jp_nj": {"torque_nm": 0.50, "fos_j2": round(0.50 * US_N_J2 * 0.80 / tau2, 2), "fos_j3": round(0.50 * US_N_J3 * 0.80 / tau3, 2)},
    }

    # Optional STL export outside git (per-group local frames for articulated Blender Cycles Studio PNG rendering)
    if export_stls_dir is not None:
        for gn, gd in groups.items():
            gdir = export_stls_dir / gn
            gdir.mkdir(parents=True, exist_ok=True)
            for kn, s in gd.items():
                bd.export_stl(s, str(gdir / f"{kn}.stl"), tolerance=0.05, angular_tolerance=0.15)
        ref_dir = export_stls_dir / "ref"
        ref_dir.mkdir(parents=True, exist_ok=True)
        bd.export_stl(wall_left_box, str(ref_dir / "wall_left.stl"), tolerance=0.1, angular_tolerance=0.2)

    bridge_beam = _check_over_wall_bridge_beam()
    motor_cc_mm = round(math.hypot(US_M3_X_MM - US_M2_X_MM, US_M3_Z_MM - US_M2_Z_MM), 2)

    bom_watch = [
        {"item": "Allied J2/J3 Brakes (replaces STEPPERONLINE SWB-01)", "candidates": "Miki Pulley BXW-02-10L (JP/MN) / KEB Combistop 08 0B (DE/MN) / Ogura MCNB-5G (JP/NJ)", "gate": "G2 / COO_CERT_OPEN / QUOTE_TBD"},
        {"item": "Gates GT3 375-3MGT-09 (J3 base 20T/48T)", "candidates": "Verify US distributor stock (Motion / RS / MRO / Royal) before G6 freeze", "gate": "G6 / STOCK_VERIFY / QUOTE_TBD"},
        {"item": "Gates GT3 381-3MGT-15 (J3 elbow 28T/38T)", "candidates": "Verify US SKU availability (127T 15 mm)", "gate": "G6 / STOCK_VERIFY / QUOTE_TBD"},
        {"item": "Gates GT3 399-3MGT-09 (J2 base 20T/64T)", "candidates": "Verify US SKU availability (133T 9 mm)", "gate": "G6 / STOCK_VERIFY / QUOTE_TBD"},
        {"item": "Single 6.35 mm A36 Steel Rear Sled (258x380 mm = 4.887 kg) & Z=76..86 Bridge", "candidates": "Domestic US laser/waterjet A36 steel (0 kg extra ballast) + 6061-T6 CNC bridge", "gate": "G6 / QUOTE_TBD"},
        {"item": "Compact 64x24 mm Delrin AF Split Palm & B1-ConcaveV 7.100 mm 301SS + Smooth-On Dragon Skin 10 NV Tips", "candidates": "Domestic US CNC Delrin AF + 301SS + Smooth-On US silicone (0.450 mm/side clip-slot tol; tipClip=-1.43 mm transient compliance; friction BENCH_TBD; B1-Louver kept as regression baseline)", "gate": "G6 / G11 / G13 / BENCH_TBD"},
    ]

    invariants = {
        "all_solids_single_manifold_and_zero_pose_interference_free": bool(len(non_single) == 0 and len(clashes_zero) == 0),
        "wall_left_zero_clash_and_exact_clearances": bool(
            len(wall_clashes) == 0 and d_nose_to_wall_mm >= 1.25 and sled_to_wall_mm >= 1.15 and bridge_to_wall_mm >= 15.9 and ep411_clear_mm >= 3.25
        ),
        "rom_9pose_zero_clash_incl_wall_left": bool(len(rom_clashes) == 0),
        "iso13050_all_9_belt_corners_and_all_3_allied_brakes_zero_clash": bool(
            len(iso_corner_clashes) == 0 and all(v["passes_dual_axis_zero_clash"] for v in brake_envelope_sweep.values())
        ),
        "vert_z216_motor_stack_clear_and_all_3_belts_iso13050_pass": bool(
            motor_cc_mm >= 69.0 and all(b["passes_iso13050_and_6t_mesh"] for b in belts.values())
        ),
        "over_wall_bridge_fos_gt_10x": bool(bridge_beam["passes_fos_10x"]),
        "b1_concavev_closed_blades_7p10mm_and_zero_self_penetration": bool(
            track_b1_closed_pair_y_mm <= 7.11 and clip_slot_margin_per_side_mm >= 0.44 and b1_g0_pad_gap_mm >= 0.35 and b1_g0_self_inter_mm3 == 0.0
        ),
        "true_2d_anti_tip_passes_zero_extra_ballast": bool(
            tip_fwd_500_mm >= 50.0 and tip_rear_0_mm >= 50.0 and tip_lat_500_mm >= 50.0
        ),
        "live_mujoco_hot_caps_h3_3mgt_allied_brakes_and_3task_zero_weld_pass": bool(
            phys["j2_hot_utilization_pct"] < 80.0
            and phys["j3_hot_utilization_pct"] < 75.0
            and phys["j4_hot_utilization_pct"] < 85.0
            and phys["belt_working_fos"]["min_belt_fos"] >= 1.85
            and phys["h3_pass_all_zones"]
            and allied_brakes["keb_08_0b_de_mn"]["fos_j2"] >= 3.5
            and phys["wegiel30_u_straddle_x_front_39p5mm"]["all_64_grasp_and_transit_pass"]
            and phys["zero_weld_3task_rollout"]["all_3_tasks_pass"]
            and phys["zero_weld_3task_rollout"]["mjEQ_WELD_active"] == 0
        ),
    }

    return {
        "schema": "tx101_stage2b_u_straddle_vert_z216_p64_v1",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "frozen_cad_modified": False,
        "zero_fabricated_pricing_or_quotes": True,
        "architecture_id": "U_STRADDLE_VERT_Z216_P64 + B1-ConcaveV",
        "track_b1_fingertip_note": "Unified B1-ConcaveV (301SS 7.100 mm closed + US Smooth-On Dragon Skin 10 NV opposing concave V-groove euler_z=+-0.45 rad, 5.888 mm floor, +0.3625 mm g=0 gap, 0 self-penetration, tipClip=-1.43 mm transient compliance) is tracked strictly separately from stock Track A G11-FTO; B1-Louver (19/23 blind) is retained strictly as regression baseline; friction & abrasion remain BENCH_TBD.",
        "kinematics_mm": {
            "L1_mm": US_L1_MM,
            "L2_mm": US_L2_MM,
            "J2_Z_mm": US_J2_Z_MM,
            "sled_plate_mm": [258.0, 380.0, 6.35],
            "sled_plate_mass_kg": round(float(base["rear_sled_plate"].volume) * RHO_A36_STEEL, 4),
            "motor_j2_xz_mm": [US_M2_X_MM, US_M2_Z_MM],
            "motor_j3_xz_mm": [round(US_M3_X_MM, 2), round(US_M3_Z_MM, 2)],
            "motor_cc_mm": motor_cc_mm,
            "motor_can_radial_gap_mm": round(motor_cc_mm - 54.0, 2),
        },
        "belts_iso13050": belts,
        "over_wall_bridge_beam_check": bridge_beam,
        "live_occt_brep": {
            "solid_count": total_solids,
            "all_single_manifold": len(non_single) == 0,
            "non_single_manifold_parts": non_single,
            "total_robot_kg_zero_extra_ballast": ip["total_robot_kg"],
            "link_masses_kg": {k: ip[k]["mass_kg"] for k in ("base", "turret", "upper", "fore", "wrist")},
            "zero_pose_pairs_checked": n_pairs_zero,
            "zero_pose_clashes_mm3": clashes_zero,
            "rom_9pose_pairs_checked": rom_pairs,
            "rom_9pose_clashes_mm3": rom_clashes,
            "iso13050_9corner_clashes_mm3": iso_corner_clashes,
            "allied_brake_dual_axis_envelope_sweep": brake_envelope_sweep,
            "wall_left_clashes_mm3": wall_clashes,
            "wall_left_clearances_mm": {
                "d_nose_to_wall_left_mm": d_nose_to_wall_mm,
                "rear_sled_to_wall_left_mm": sled_to_wall_mm,
                "over_wall_bridge_above_wall_left_mm": bridge_to_wall_mm,
                "j1_spur_66t_above_wall_left_mm": j1_bull_to_wall_mm,
                "overall_min_clear_to_wall_left_mm": round(wall_min_clear, 3),
            },
            "base_max_x_below_z120_mm": round(base_max_x_below_120, 3),
            "ep411_prop_clearance_mm": ep411_clear_mm,
            "track_b1_closed_pair_y_mm": track_b1_closed_pair_y_mm,
            "track_b1_8mm_clip_slot_margin_per_side_mm": clip_slot_margin_per_side_mm,
            "b1_concavev_g0_pad_gap_mm": b1_g0_pad_gap_mm,
            "b1_concavev_g0_self_inter_mm3": b1_g0_self_inter_mm3,
        },
        "live_occt_true_2d_anti_tip_zero_ballast": {
            "support_polygon_x_mm": [SLED_X[0], D_NOSE_R_MM],
            "support_polygon_y_mm": [-SLED_Y_HALF, SLED_Y_HALF],
            "outstretched_500g_com_x_mm": round(x_com_fwd_500, 2),
            "fwd_500g_tip_margin_mm": tip_fwd_500_mm,
            "rear_folded_0g_tip_margin_mm": tip_rear_0_mm,
            "lat_q1_90deg_500g_tip_margin_mm": tip_lat_500_mm,
            "all_3_axes_ge_50mm_zero_ballast": bool(tip_fwd_500_mm >= 50.0 and tip_rear_0_mm >= 50.0 and tip_lat_500_mm >= 50.0),
        },
        "live_mujoco_physics": phys,
        "allied_holding_brakes_fos": allied_brakes,
        "us_allied_bom_stock_watch": bom_watch,
        "invariants": invariants,
        "all_invariants_pass": all(invariants.values()),
    }


def render_markdown(rep: dict[str, Any]) -> str:
    o = rep["live_occt_brep"]
    t = rep["live_occt_true_2d_anti_tip_zero_ballast"]
    p = rep["live_mujoco_physics"]
    b = rep["belts_iso13050"]
    k = rep["kinematics_mm"]
    br = rep["over_wall_bridge_beam_check"]
    ab = rep["allied_holding_brakes_fos"]

    lines = [
        "# TX-101 Stage-2B Perfection v3 — `U_STRADDLE_VERT_Z216_P64` Live 3D OpenCASCADE & MuJoCo `4.2.0` Proof",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · Frozen Round-11 R2 `cad/tx101_concept_c_rev2_dome_study.py` **UNTOUCHED (`0` lines changed)** · Stage-1 Founder `HOLD` (`$0` spend) · Zero fabricated distributor quotes.",
        "",
        "---",
        "",
        "## 1. Live 3D OpenCASCADE B-Rep Verification (`U_STRADDLE_VERT_Z216_P64`, `OPT_140_155`)",
        "",
        f"- **Single-Manifold Assembly:** **`{o['solid_count']}/{o['solid_count']}`** single-manifold OCCT solids (`{o['total_robot_kg_zero_extra_ballast']:.4f} kg` w/ single `258×380×6.35 mm` A36 steel sled = **`{k['sled_plate_mass_kg']:.4f} kg`**, **`0 kg` extra ballast**).",
        f"- **Zero-Collision Verification:** **`0.0000 mm³`** across **`{o['zero_pose_pairs_checked']:,}`** zero-pose pairs, **`{o['rom_9pose_pairs_checked']:,}`** 9-pose extreme ROM pairs (incl. live `wall_left`), ALL **`9/9`** ISO 13050 belt corners (`3× b2 + 3× b3 + 3× el`), AND ALL **`6/6`** dual-axis (`j2` + `j3`) Allied brake envelopes (`Miki BXW-02-10L`, `KEB Combistop 08 0B`, `Ogura MCNB-5G`, direct & `+5 mm` adapter — generous open rear-bay clearance avoiding the old `Ø272` dome `+5 mm` clash!).",
        f"- **Exact `wall_left` & Close-In Prop Clearances (`dx = 0 mm`):** Front D-nose (`r = 39.5, x_min = -12.5`) clears `wall_left` by **`+{o['wall_left_clearances_mm']['d_nose_to_wall_left_mm']:.3f} mm`** and `ep411` (`r = 42.815 mm`) by **`+{o['ep411_prop_clearance_mm']:.3f} mm`**; over-wall bridge (`Z = 76..86 mm`, FoS = **`{br['yield_fos']}×`**, `δ = {br['fixed_fixed_deflection_um']} µm` @ `100 N + 6 N·m`) clears `wall_left` by **`+{o['wall_left_clearances_mm']['over_wall_bridge_above_wall_left_mm']:.3f} mm`**; rear A36 sled clears `wall_left` by **`+{o['wall_left_clearances_mm']['rear_sled_to_wall_left_mm']:.3f} mm`**; compact `m=1.0` `66T` `J1` bull gear clears `wall_left` by **`+{o['wall_left_clearances_mm']['j1_spur_66t_above_wall_left_mm']:.3f} mm`**.",
        f"- **`VERT_Z216` Vertical Motor Stack:** `M_j2 = ({k['motor_j2_xz_mm'][0]}, {k['motor_j2_xz_mm'][1]})` & `M_j3 = ({k['motor_j3_xz_mm'][0]}, {k['motor_j3_xz_mm'][1]})` → **`c–c = {k['motor_cc_mm']} mm`** (`+{k['motor_can_radial_gap_mm']} mm` between `Ø54` cans), `87.0 mm` side-rails, Allied **KEB Combistop 08 0B** (`0.30 N·m`, DE/MN; ZERO `STEPPERONLINE SWB-01`).",
        f"- **Compact `64×24 mm` Palm + Unified `B1-ConcaveV` (`301SS` + Smooth-On `Dragon Skin 10 NV`):** Closed blade+pad pair width = **`{o['track_b1_closed_pair_y_mm']:.3f} mm`** (`< 8.000 mm` clip slot → **`+{o['track_b1_8mm_clip_slot_margin_per_side_mm']:.3f} mm/side`** clearance), `g=0` opposing pad gap = **`+{o['b1_concavev_g0_pad_gap_mm']:.4f} mm`** (`{o['b1_concavev_g0_self_inter_mm3']:.4f} mm³` self-penetration). *{rep['track_b1_fingertip_note']}*",
        "",
        "---",
        "",
        "## 2. True 2D Anti-Tip (Exact OCCT CoM, `0 kg` Extra Ballast) & Live MuJoCo `4.2.0` Physics",
        "",
        f"- **Exact OCCT True 2D Anti-Tip (`X ∈ [{t['support_polygon_x_mm'][0]}, +{t['support_polygon_x_mm'][1]}]`, `Y ∈ ±{t['support_polygon_y_mm'][1]} mm`):** Forward outstretched `500 g` margin = **`+{t['fwd_500g_tip_margin_mm']:.2f} mm`**, rear folded `0 g` = **`+{t['rear_folded_0g_tip_margin_mm']:.2f} mm`**, lateral `q1 = ±90°` `500 g` = **`+{t['lat_q1_90deg_500g_tip_margin_mm']:.2f} mm`** (`all_3_axes_ge_50mm_zero_ballast = {t['all_3_axes_ge_50mm_zero_ballast']}`).",
        f"- **Live MuJoCo `4.2.0` (`mjEQ_WELD = 0`, `65 °C` hot caps):** `J2` **`{p['j2_hot_utilization_pct']}%`** (`{p['worst_case_j2_coupled_drive_500g_nm']} N·m`), `J3` **`{p['j3_hot_utilization_pct']}%`** (`{p['worst_case_j3_drive_500g_nm']} N·m`), `J4` `{p['j4_hot_utilization_pct']}%`, `3MGT` working FoS **`{p['belt_working_fos']['j2_9mm_fos']:.2f}× / {p['belt_working_fos']['j3_base_9mm_fos']:.2f}× / {p['belt_working_fos']['j3_elbow_15mm_fos']:.2f}×`** (`min {p['belt_working_fos']['min_belt_fos']:.2f}×`), `H3` unreduced **`{p['h3_nonsingular_unreduced_0p40mps_n']:.2f} N <= 280 N`**, `J1 1.0 s` slew **`{p['tau_j1_1p00s_nm']:.3f} N·m`** (`<= 2.57 N·m` hot cap: **`{p['tau_j1_1p00s_nm'] <= 2.57}`**), **Wegiel-30 Chess (`x_front = +39.5 mm`, `a8 = {p['wegiel30_u_straddle_x_front_39p5mm']['a8_radius_mm']} mm`) = `{p['wegiel30_u_straddle_x_front_39p5mm']['grasp_pass_count']}/64` grasp & `{p['wegiel30_u_straddle_x_front_39p5mm']['transit_pass_count']}/64` transit PASS**, **`3/3`** zero-weld rollout (`cube {p['zero_weld_3task_rollout']['task1_cube_xy_err_mm']} mm`, `pin {p['zero_weld_3task_rollout']['task2_pin_xy_err_mm']} mm`, `500 g {p['zero_weld_3task_rollout']['task3_500g_peak_z_mm']} mm`, `0` hits).",
        f"- **Allied Holding Brakes (`0.80` eff):** `Miki BXW-02-10L` (`0.25 N·m`, JP/MN) = **`{ab['miki_bxw_02_10l_jp_mn']['fos_j2']:.2f}× / {ab['miki_bxw_02_10l_jp_mn']['fos_j3']:.2f}×`**, `KEB Combistop 08 0B` (`0.30 N·m`, DE/MN) = **`{ab['keb_08_0b_de_mn']['fos_j2']:.2f}× / {ab['keb_08_0b_de_mn']['fos_j3']:.2f}×`**, `Ogura MCNB-5G` (`0.50 N·m`, JP/NJ) = **`{ab['ogura_mcnb_5g_jp_nj']['fos_j2']:.2f}× / {ab['ogura_mcnb_5g_jp_nj']['fos_j3']:.2f}×`**.",
        "",
        "| Belt Stage | Teeth | Stock Gates GT3 | Open Pitch | Nom Slack | ISO 13050 Short+CD | Pinion TIM | Wrap |",
        "| :--- | :---: | :--- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for bk, bv in b.items():
        lines.append(
            f"| `{bk}` | `{bv['teeth']}` | `{bv['stock_belt']}` | `{bv['open_pitch_mm']:.3f} mm` | `+{bv['nominal_slack_mm']:.3f} mm` | `+{bv['iso13050_short_long_cd_slack_mm']:.3f} mm` | `{bv['deflected_wrap_nom']['p1_tim']:.2f}T` | `{bv['deflected_wrap_nom']['idler_wrap_deg']:.2f}°` |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 3. US + Allied (`0%` China) BOM & Distributor Stock Watch (`QUOTE_TBD`, Zero Fabricated Pricing)",
        "",
        "| Item | US + Allied Sourcing & Stock Watch | Gate |",
        "| :--- | :--- | :--- |",
    ])
    for bw in rep["us_allied_bom_stock_watch"]:
        lines.append(f"| {bw['item']} | {bw['candidates']} | `{bw['gate']}` |")

    lines.extend([
        "",
        f"- **Invariants:** **`{sum(rep['invariants'].values())}/{len(rep['invariants'])} PASS`** (`all_invariants_pass = {rep['all_invariants_pass']}`).",
        "",
    ])
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true", help="Verify committed JSON and Markdown match generator bit-for-bit")
    ap.add_argument("--export-stls", type=Path, default=None, help="Optional scratch directory outside git to export STLs for Cycles renders")
    args = ap.parse_args()

    rep = build_report(export_stls_dir=args.export_stls)
    if not rep["all_invariants_pass"]:
        failed = [k for k, v in rep["invariants"].items() if not v]
        raise SystemExit(f"INVARIANTS FAILED: {failed}")

    js_txt = json.dumps(rep, indent=2) + "\n"
    md_txt = render_markdown(rep)
    if args.check:
        if not OUT_JSON.exists() or OUT_JSON.read_text(encoding="utf-8") != js_txt:
            raise SystemExit(f"DRIFT: {OUT_JSON} does not match generator")
        if not OUT_MD.exists() or OUT_MD.read_text(encoding="utf-8") != md_txt:
            raise SystemExit(f"DRIFT: {OUT_MD} does not match generator")
        print("OK: U_STRADDLE_VERT_Z216_P64 artifacts match generator bit-for-bit")
        return 0

    OUT_JSON.write_text(js_txt, encoding="utf-8")
    OUT_MD.write_text(md_txt, encoding="utf-8")
    print(f"OK: Wrote {OUT_JSON} and {OUT_MD} ({sum(rep['invariants'].values())}/{len(rep['invariants'])} PASS)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
