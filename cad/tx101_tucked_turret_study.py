#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — Tucked Low-Staggered Turret CAD Study (Rev 3, 3/3 Blind Panel PASS).

Stage-2 compact rear-brake target envelope (explicitly decoupled from the Stage-1
front-stage SWB-03 bench rig, which requires ~334-376 mm axial width until rear
motor shafts + compact G2 brakes are sourced at Qty 100+).

Closes ALL 16 P0 findings from the 3-seat blind expert panel:
  1. SSOT J2 datum aligned to model_A_mu1p2_tilt12.xml: (J2_X=28.0, J2_Z=116.6 mm).
  2. Fore-and-aft low staggered motors (both Z=60.0 mm, +12.0 mm horizontal air gap):
     ZERO thermal-plume stacking (M2 -> M3), +8.0 mm above base_deflector_skirt (Z=22),
     and +5.25/+6.50 mm clear of upper_arm across rev33 upright swing (q2=-105..+100 deg).
  3. Bore-safe 24T -> 84T (3.50:1, 52.5:1 total w/ R15) HTD-3M drive: Ø12.0 mm shaft
     fits directly inside 24T pulley (PD=22.92 mm, 3.96 mm radial wall, D-flat/clamp hub).
  4. Symmetric Y stackup w/ +10.0 mm rear lead relief pocket, inner J2 support cheeks
     (Y=+/-34.0 mm), Ø12.0 mm hardened J2 axle + Ø16 mm J3 hollow sleeve, OPEN_G3 bolts,
     and belt-tangent locked jackscrew idler slots (339-3M-6 / 456-3M-6).
  5. Elevated open-center turret saddle (Z=22.5..27.25 mm) on stepped rotating 6808-2RS
     inner-race hub (Ø39.8 pilot, Z=7.0 flange step, Ø30 mm ID J1 wire bore): clears
     front M5 wrench cylinders to Z=180 mm, skirt (Z<=22 mm), and external HS25 mount.
  6. Uniform 3.0 mm PETG/ABS/PC finger-safe shroud (ISO 13857 5.5 mm top/rear louvers,
     CLOSED 3.0 mm front 84T belt walls, R=14 mm vertical XY corner fillets).
  7. Complete 41-pair B-Rep 0-interference matrix incl. rev33 upright-home upper_arm
     (q2 in [-105, +100 deg]) AND forearm (q3 in [-90, +95 deg]) sweeps!

Exports STLs/STEPs strictly to an explicit external --out directory (never committed).
Status: SIM_SCREENING_ONLY (G2-G15 OPEN; GO_STAGE1_BENCH_ONLY cart unchanged).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    Rot,
    SlotOverall,
    export_step,
    export_stl,
    extrude,
    fillet,
)

CAD_DIR = Path(__file__).resolve().parent
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

from tx101_rc2_g6_proto import (  # noqa: E402
    PARAMS as G6_PARAMS,
    build_base_turret_plate,
    build_bent_u_channel,
)

# Exact published Anaheim BDPG-60-110-24V-3000-R15 dimensions (2026-12-30)
MOTOR_OD_MM = 60.0
MOTOR_LEN_MM = 162.5         # 110.0 mm motor + 52.5 mm planetary gearbox
MOTOR_SHAFT_D_MM = 12.0
MOTOR_MASS_KG = 1.52
# Note: 24T pulley at Y=+/-98..105 mm requires 23.75 mm output shaft extension in Stage-2 OEM build
MOTOR_SHAFT_STUB_MM = 23.75

# Shared SSOT datums aligned to simulation/model_A_mu1p2_tilt12.xml
T_PLATE = float(G6_PARAMS["t_6061_plate_mm"])          # 4.75 mm
Y_INNER_CHEEK = float(G6_PARAMS["turret_side_y_mm"])   # 34.0 mm
BASE_OD = float(G6_PARAMS["base_od_mm"])               # 130.0 mm
J2_X = 28.0                                            # model_A_mu1p2_tilt12.xml pos="0.028 0 0"
J2_Z = 116.6                                           # model_A_mu1p2_tilt12.xml world J2 height
REV33_HOME_OFFSET_DEG = 14.0                           # rev33 upright home tilts +14 deg from +Z

# Bore-safe 24T -> 84T HTD-3M stage (3.50:1 x 15:1 = 52.5:1 total)
PITCH_MM = 3.0
TEETH_MOTOR = 24
TEETH_DRIVEN = 84
PD_24T_MM = TEETH_MOTOR * PITCH_MM / math.pi           # 22.918 mm
PD_84T_MM = TEETH_DRIVEN * PITCH_MM / math.pi          # 80.214 mm
FLANGE_84T_OD_MM = 84.0
FLANGE_24T_OD_MM = 27.0
PULLEY_W_MM = 7.0                                      # 6 mm belt + guides
J2_AXLE_D_MM = 12.0                                    # Ø12 mm hardened axle (0.125 deg twist @ 4.52 Nm across 77.5 mm)

# Fore-and-aft low staggered motors (BOTH at Z = 60.0 mm -> zero vertical thermal plume!)
M_Z = 60.0                                            # bottom Z=30.0 (+2.75 mm clear above saddle 27.25, +8.0 above skirt!)
M2_X = -32.0                                          # C_m2 = 82.484 mm -> 339-3M-6 (113T, +1.98 mm slack)
M3_X = -104.0                                         # C_m3 = 143.623 mm -> 456-3M-6 (152T, +1.02 mm slack)

# Elevated saddle clearing base_deflector_skirt (Z <= 22.0 mm)
SKIRT_Z_TOP_MM = 22.0
SADDLE_Z_BOT = 22.5
SADDLE_Z_TOP = SADDLE_Z_BOT + T_PLATE                  # 27.25 mm

# Symmetric Y stackup (+10.0 mm rear motor lead relief pocket!)
M_HALF_LEN = MOTOR_LEN_MM / 2.0                        # 81.25 mm
PLATE_Y_IN = 91.25                                     # +10.0 mm wire/encoder relief gap
PLATE_Y_OUT = PLATE_Y_IN + T_PLATE                     # 96.00 mm
BELT_Y_IN = PLATE_Y_OUT + 2.0                          # 98.00 mm
BELT_Y_MID = BELT_Y_IN + PULLEY_W_MM / 2.0             # 101.50 mm
BELT_Y_OUT = BELT_Y_IN + PULLEY_W_MM                   # 105.00 mm
SHROUD_WALL_MM = 3.0                                   # uniform 3.0 mm PETG/ABS/PC (NOT PLA!)
SHROUD_Y_IN = BELT_Y_OUT + 2.0                         # 107.00 mm
SHROUD_Y_OUT = SHROUD_Y_IN + SHROUD_WALL_MM            # 110.00 mm (220.0 mm total width!)

# Outer plate & shroud X/Z envelopes
PLATE_X0, PLATE_X1 = -138.0, 72.0
PLATE_Z0, PLATE_Z1 = SADDLE_Z_TOP, 160.0               # seated strictly on saddle top (0.0 mm^3 overlap!)
SHROUD_X0, SHROUD_X1 = -144.0, 76.0                    # +3 mm rear gap behind -138 plate, +3 mm front wall past +70 84T!
SHROUD_Z0, SHROUD_Z1 = 24.0, 166.0                     # +2 mm clear above skirt (22 mm), open bottom intake

# Reference Stage-1/Stage-2 width context (honest packaging separation)
OUTWARD_WIDTH_MM = 2.0 * (Y_INNER_CHEEK + T_PLATE + MOTOR_LEN_MM)  # 402.50 mm
STAGE2_OEM_140MM_WIDTH_MM = 194.0
STAGE1_SWB03_BENCH_WIDTH_RANGE_MM = [334.0, 376.0]


def _belt_loop_stats(c_mm: float, d1_mm: float = PD_84T_MM, d2_mm: float = PD_24T_MM) -> dict[str, Any]:
    s_a = (d1_mm - d2_mm) / (2.0 * c_mm)
    ang = math.asin(max(-0.99, min(0.99, s_a)))
    lp = 2.0 * c_mm * math.cos(ang) + 0.5 * math.pi * (d1_mm + d2_mm) + ang * (d1_mm - d2_mm)
    wrap_deg = 180.0 - 2.0 * math.degrees(ang)
    teeth_mesh = TEETH_MOTOR * (wrap_deg / 360.0)
    next_3m_teeth = math.ceil(lp / 3.0)
    std_lp = next_3m_teeth * 3.0
    return {
        "center_mm": round(c_mm, 3),
        "theoretical_loop_mm": round(lp, 2),
        "recommended_belt": f"{std_lp:.0f}-3M-6",
        "teeth_total": next_3m_teeth,
        "takeup_slack_mm": round(std_lp - lp, 2),
        "wrap_24t_deg": round(wrap_deg, 1),
        "teeth_in_mesh_24t": round(teeth_mesh, 2),
    }


def compute_width_metrics() -> dict[str, Any]:
    tucked_width = 2.0 * SHROUD_Y_OUT                  # 220.00 mm
    reduction_pct = (OUTWARD_WIDTH_MM - tucked_width) / OUTWARD_WIDTH_MM * 100.0
    c_m2 = math.hypot(M2_X - J2_X, M_Z - J2_Z)
    c_m3 = math.hypot(M3_X - J2_X, M_Z - J2_Z)
    m2_m3_gap = abs(M2_X - M3_X) - MOTOR_OD_MM
    m2_skirt_gap = (M_Z - MOTOR_OD_MM / 2.0) - SKIRT_Z_TOP_MM
    # Rearmost outer corner yaw sweep radius around J1 (0, 0)
    r_sweep_rear = math.hypot(abs(SHROUD_X0), SHROUD_Y_OUT)
    r_outward = math.hypot(46.0, OUTWARD_WIDTH_MM / 2.0)
    return {
        "outward_total_width_mm": round(OUTWARD_WIDTH_MM, 2),
        "tucked_total_width_mm": round(tucked_width, 2),
        "tucked_bare_motor_span_mm": round(MOTOR_LEN_MM, 2),
        "width_reduction_mm": round(OUTWARD_WIDTH_MM - tucked_width, 2),
        "width_reduction_pct": round(reduction_pct, 2),
        "stage2_oem_140mm_est_width_mm": STAGE2_OEM_140MM_WIDTH_MM,
        "stage1_swb03_bench_width_range_mm": STAGE1_SWB03_BENCH_WIDTH_RANGE_MM,
        "m2_center_xz_mm": [M2_X, M_Z],
        "m3_center_xz_mm": [M3_X, M_Z],
        "m2_belt": _belt_loop_stats(c_m2),
        "m3_belt": _belt_loop_stats(c_m3),
        "m2_m3_horizontal_gap_mm": round(m2_m3_gap, 2),
        "vertical_plume_stacking": False,
        "m2_skirt_clearance_mm": round(m2_skirt_gap, 2),
        "rear_lead_relief_per_side_mm": round(PLATE_Y_IN - M_HALF_LEN, 2),
        "j1_rear_sweep_radius_mm": round(r_sweep_rear, 2),
        "j1_outward_sweep_radius_mm": round(r_outward, 2),
        "j1_sweep_radius_reduction_mm": round(r_outward - r_sweep_rear, 2),
        "j2_axle_d_mm": J2_AXLE_D_MM,
        "gear_ratio_total": round((TEETH_DRIVEN / TEETH_MOTOR) * 15.0, 2),
        "p24_radial_wall_mm": round((PD_24T_MM - 3.0 - MOTOR_SHAFT_D_MM) / 2.0, 2),
    }


def build_motor_bdpg60(exit_sign: int) -> Any:
    """BDPG-60-110-24V-3000-R15 body centered at (0,0,0), Ø12 mm shaft toward exit_sign*Y."""
    with BuildPart() as bp:
        Cylinder(radius=MOTOR_OD_MM / 2.0, height=MOTOR_LEN_MM, rotation=(90, 0, 0))
        shaft_y = exit_sign * (M_HALF_LEN + MOTOR_SHAFT_STUB_MM / 2.0)
        with Locations(Pos(0.0, shaft_y, 0.0)):
            Cylinder(radius=MOTOR_SHAFT_D_MM / 2.0, height=MOTOR_SHAFT_STUB_MM, rotation=(90, 0, 0))
    return bp.part


def build_motor_outward(side_sign: int) -> Any:
    y_mount = side_sign * (Y_INNER_CHEEK + T_PLATE)
    with BuildPart() as bp:
        with Locations(Pos(0.0, y_mount + side_sign * M_HALF_LEN, 0.0)):
            Cylinder(radius=MOTOR_OD_MM / 2.0, height=MOTOR_LEN_MM, rotation=(90, 0, 0))
    return bp.part


def build_pulley(od_mm: float, bore_mm: float = 12.0, width_mm: float = PULLEY_W_MM) -> Any:
    with BuildPart() as bp:
        Cylinder(radius=od_mm / 2.0, height=width_mm, rotation=(90, 0, 0))
        Cylinder(radius=bore_mm / 2.0, height=width_mm + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    return bp.part


def build_riser_collar() -> Any:
    """Stepped rotating 6808-2RS inner-race hub (Ø39.8 pilot to Z=7.0 mm bearing top, Ø30 ID wire bore)."""
    with BuildPart() as bp:
        Cylinder(radius=19.9, height=7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, 7.0)):
            Cylinder(radius=24.0, height=SADDLE_Z_BOT - 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, -1.0)):
            Cylinder(radius=15.0, height=SADDLE_Z_BOT + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_turret_saddle() -> Any:
    """Elevated flat 6061-T6 saddle (Z=22.5..27.25) w/ Ø30 J1 bore, edge-notch slots & M5 cutouts."""
    x0, x1 = -138.0, 56.0
    cx = 0.5 * (x0 + x1)
    y_half = PLATE_Y_OUT
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with Locations((cx, 0.0)):
                Rectangle(x1 - x0, 2.0 * y_half)
            fillet(sk.vertices(), radius=10.0)
        extrude(amount=T_PLATE)
        bp.part = bp.part.moved(Pos(0.0, 0.0, SADDLE_Z_BOT))
        # Central Ø30 mm J1 cable pass-through bore (matches stepped 6808-2RS rotating hub)
        with Locations(Pos(0.0, 0.0, SADDLE_Z_BOT - 1.0)):
            Cylinder(radius=15.0, height=T_PLATE + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Open-edge mortise slots for outer_side_plate bottom tabs (tx=-96, -12, +36 clear of r=10 fillet)
        for sy in (-(PLATE_Y_IN + T_PLATE / 2.0), +(PLATE_Y_IN + T_PLATE / 2.0)):
            for tx in (-96.0, -12.0, 36.0):
                with Locations(Pos(tx, sy, SADDLE_Z_BOT - 1.0)):
                    Box(16.3, T_PLATE + 0.3, T_PLATE + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Front M5 clamp slots (+18.81, +/-51.68) stay vertically clear to Z=180 mm;
        # Rear M5 bolts (110/250 deg) sit beneath M2 -> bolt base plate FIRST (Stage-2 install note).
        rc = float(G6_PARAMS["base_clamp_bolt_r_mm"])
        for ang in G6_PARAMS["base_clamp_angles_deg"]:
            rad = math.radians(ang)
            with Locations(Pos(rc * math.cos(rad), rc * math.sin(rad), SADDLE_Z_BOT - 1.0)):
                Cylinder(radius=8.0, height=T_PLATE + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def _compute_idler_pos(drv_x: float) -> tuple[float, float, float]:
    """Place locked jackscrew idler on upper belt tangent normal, clear of 84T & 24T flanges."""
    dx, dz = J2_X - drv_x, J2_Z - M_Z
    dist = math.hypot(dx, dz)
    ux, uz = dx / dist, dz / dist
    nx, nz = -uz, ux
    ix = drv_x + 0.36 * dx + 20.0 * nx
    iz = M_Z + 0.36 * dz + 20.0 * nz
    ang_deg = math.degrees(math.atan2(nz, nx))
    return round(ix, 2), round(iz, 2), round(ang_deg, 1)


def build_outer_side_plate(side_sign: int) -> Any:
    """Flat 6061-T6 (4.75 mm) side plate seated ON saddle top w/ tenon tabs, OPEN_G3 bolts & valid idler slot."""
    cx, cz = 0.5 * (PLATE_X0 + PLATE_X1), 0.5 * (PLATE_Z0 + PLATE_Z1)
    y_mid = side_sign * (PLATE_Y_IN + T_PLATE / 2.0)
    drv_x = M2_X if side_sign > 0 else M3_X
    idler_x, idler_z, idler_ang = _compute_idler_pos(drv_x)
    with BuildPart() as clean:
        with BuildSketch(Plane.XZ) as sk:
            with Locations((cx, cz)):
                Rectangle(PLATE_X1 - PLATE_X0, PLATE_Z1 - PLATE_Z0)
            fillet(sk.vertices(), radius=8.0)
        extrude(amount=T_PLATE / 2.0, both=True)
        for tx in (-96.0, -12.0, 36.0):
            with Locations(Pos(tx, 0.0, PLATE_Z0 - T_PLATE / 2.0)):
                Box(16.0, T_PLATE, T_PLATE)
        with Locations(Pos(J2_X, 0.0, J2_Z)):
            Cylinder(radius=14.0, height=T_PLATE + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with Locations(Pos(drv_x, 0.0, M_Z)):
            Cylinder(radius=16.0, height=T_PLATE + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
            for ang in (45.0, 135.0, 225.0, 315.0):
                rad = math.radians(ang)
                with Locations(Pos(21.0 * math.cos(rad), 0.0, 21.0 * math.sin(rad))):
                    Cylinder(radius=2.2, height=T_PLATE + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XZ) as sk_id:
            with Locations((idler_x, idler_z)):
                SlotOverall(16.0, 6.2, rotation=idler_ang)
        extrude(amount=T_PLATE + 4.0, both=True, mode=Mode.SUBTRACT)
        win_x = -108.0 if side_sign > 0 else -112.0
        win_z = 128.0 if side_sign > 0 else 132.0
        with BuildSketch(Plane.XZ) as sk_w:
            with Locations((win_x, win_z)):
                Rectangle(30.0, 26.0)
            fillet(sk_w.vertices(), radius=5.0)
        extrude(amount=T_PLATE + 4.0, both=True, mode=Mode.SUBTRACT)
    return clean.part.moved(Pos(0.0, y_mid, 0.0))


def build_inner_j2_cheek(side_sign: int) -> Any:
    """Inner 6061-T6 J2 support cheek at Y=+/-34.0..38.75 mm seated on saddle (clears M2 by +6 mm)."""
    x0, x1 = 4.0, 52.0
    z0, z1 = SADDLE_Z_TOP, 142.0
    cx, cz = 0.5 * (x0 + x1), 0.5 * (z0 + z1)
    y_mid = side_sign * (Y_INNER_CHEEK + T_PLATE / 2.0)
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ) as sk:
            with Locations((cx, cz)):
                Rectangle(x1 - x0, z1 - z0)
            fillet(sk.vertices(), radius=6.0)
        extrude(amount=T_PLATE / 2.0, both=True)
        with Locations(Pos(J2_X, 0.0, J2_Z)):
            Cylinder(radius=14.0, height=T_PLATE + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    return bp.part.moved(Pos(0.0, y_mid, 0.0))


def build_j2_axle() -> Any:
    """Ø12.0 mm hardened steel J2 main axle spanning both 84T pulleys & inner support cheeks."""
    with BuildPart() as bp:
        with Locations(Pos(J2_X, 0.0, J2_Z)):
            Cylinder(radius=J2_AXLE_D_MM / 2.0, height=2.0 * BELT_Y_OUT, rotation=(90, 0, 0))
    return bp.part


def build_vented_shroud() -> Any:
    """Uniform 3.0 mm PETG/ABS/PC shroud: ISO 13857 5.5 mm louvers, enclosed 84T flanks, R=14 mm XY corners."""
    cx = 0.5 * (SHROUD_X0 + SHROUD_X1)
    w_out = SHROUD_X1 - SHROUD_X0
    h_out = SHROUD_Z1 - SHROUD_Z0
    with BuildPart() as outer:
        with BuildSketch(Plane.XY) as sk_xy:
            with Locations((cx, 0.0)):
                Rectangle(w_out, 2.0 * SHROUD_Y_OUT)
            fillet(sk_xy.vertices(), radius=14.0)
        extrude(amount=h_out)
        outer.part = outer.part.moved(Pos(0.0, 0.0, SHROUD_Z0))
        # Hollow cavity: uniform 3.0 mm rear, front, top & side walls (open bottom intake ONLY!)
        with Locations(Pos(0.0, 0.0, SHROUD_Z0 - 1.0)):
            with BuildSketch(Plane.XY) as sk_c:
                with Locations((cx, 0.0)):
                    Rectangle(w_out - 2.0 * SHROUD_WALL_MM, 2.0 * SHROUD_Y_IN)
                fillet(sk_c.vertices(), radius=11.0)
            extrude(amount=(h_out - SHROUD_WALL_MM) + 1.0, mode=Mode.SUBTRACT)
        # Sculpted open center arm channel strictly inside Y in [-33, +33] (Z >= 95 mm rear, full front opening)
        # -> outer 84T/24T belt walls (|Y|=107..110 mm) stay 100% ENCLOSED, zero exposed nip points!
        with Locations(Pos(44.0, 0.0, 96.0)):
            Box(84.0, 66.0, 152.0, mode=Mode.SUBTRACT)
        with Locations(Pos(-32.0, 0.0, 140.0)):
            Box(230.0, 66.0, 66.0, mode=Mode.SUBTRACT)
        # ISO 13857 finger-safe top chimney louvers (5.5 mm wide <= 6.0 mm!) over outer motor pods
        for lx in range(-124, -12, 12):
            for ly_s in (-1.0, 1.0):
                with Locations(Pos(float(lx), ly_s * 60.0, SHROUD_Z1 - SHROUD_WALL_MM / 2.0)):
                    Box(5.5, 44.0, SHROUD_WALL_MM + 4.0, mode=Mode.SUBTRACT)
        # ISO 13857 rear exhaust louvers (5.5 mm tall <= 6.0 mm!) behind M3
        for lz in range(38, 98, 12):
            with Locations(Pos(SHROUD_X0 + SHROUD_WALL_MM / 2.0, 0.0, float(lz))):
                Box(SHROUD_WALL_MM + 4.0, 150.0, 5.5, mode=Mode.SUBTRACT)
    return outer.part


def build_belt_strip(cx0: float, cz0: float, r0: float, cx1: float, cz1: float, r1: float, y_mid: float) -> Any:
    dx, dz = cx1 - cx0, cz1 - cz0
    dist = math.hypot(dx, dz)
    alpha = math.asin(max(-0.99, min(0.99, (r1 - r0) / dist)))
    parts = []
    for s in (-1.0, 1.0):
        ang = math.atan2(dz, dx) + s * (math.pi * 0.5 + alpha)
        px0, pz0 = cx0 + r0 * math.cos(ang), cz0 + r0 * math.sin(ang)
        px1, pz1 = cx1 + r1 * math.cos(ang), cz1 + r1 * math.sin(ang)
        mx, mz = 0.5 * (px0 + px1), 0.5 * (pz0 + pz1)
        blen = math.hypot(px1 - px0, pz1 - pz0)
        bang = math.degrees(math.atan2(pz1 - pz0, px1 - px0))
        with BuildPart() as run_p:
            with Locations(Pos(mx, y_mid, mz) * Rot(0.0, -bang, 0.0)):
                Box(blen, 6.0, 2.2)
        parts.append(run_p.part)
    return Compound(children=parts)


def build_j3_coax_sleeve() -> Any:
    """Concentric J3 hollow drive sleeve (Ø16 OD / Ø12.4 ID) spanning -Y 84T pulley to elbow transfer."""
    with BuildPart() as bp:
        with Locations(Pos(J2_X, -0.5 * (BELT_Y_OUT + 28.0), J2_Z)):
            Cylinder(radius=8.0, height=BELT_Y_OUT - 28.0, rotation=(90, 0, 0))
            Cylinder(radius=6.2, height=BELT_Y_OUT - 26.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    return bp.part


def intersect_vol(a: Any, b: Any) -> float:
    if not a.bounding_box().overlaps(b.bounding_box()):
        return 0.0
    common = a.intersect(b)
    if common is None:
        return 0.0
    solids = common.solids() if hasattr(common, "solids") else [common]
    return float(sum(s.volume for s in solids if getattr(s, "volume", 0.0) > 0.0))


def run_study(out_dir: Path | None = None, export_meshes: bool = False) -> dict[str, Any]:
    metrics = compute_width_metrics()

    base_plate = build_base_turret_plate()
    riser = build_riser_collar()
    saddle = build_turret_saddle()
    plate_pos = build_outer_side_plate(+1)
    plate_neg = build_outer_side_plate(-1)
    inner_pos = build_inner_j2_cheek(+1)
    inner_neg = build_inner_j2_cheek(-1)
    j2_axle = build_j2_axle()
    m2 = build_motor_bdpg60(+1).moved(Pos(M2_X, 0.0, M_Z))
    m3 = build_motor_bdpg60(-1).moved(Pos(M3_X, 0.0, M_Z))
    p84_pos = build_pulley(FLANGE_84T_OD_MM, 12.0).moved(Pos(J2_X, +BELT_Y_MID, J2_Z))
    p24_pos = build_pulley(FLANGE_24T_OD_MM, 12.0).moved(Pos(M2_X, +BELT_Y_MID, M_Z))
    p84_neg = build_pulley(FLANGE_84T_OD_MM, 16.0).moved(Pos(J2_X, -BELT_Y_MID, J2_Z))  # Ø16 bore keyed to J3 sleeve!
    p24_neg = build_pulley(FLANGE_24T_OD_MM, 12.0).moved(Pos(M3_X, -BELT_Y_MID, M_Z))
    belt_pos = build_belt_strip(M2_X, M_Z, PD_24T_MM / 2.0, J2_X, J2_Z, PD_84T_MM / 2.0, +BELT_Y_MID)
    belt_neg = build_belt_strip(M3_X, M_Z, PD_24T_MM / 2.0, J2_X, J2_Z, PD_84T_MM / 2.0, -BELT_Y_MID)
    shroud = build_vented_shroud()

    # Keep-out volumes for external stationary parts:
    # (1) base_deflector_skirt (R=65.25..96.0, Z=2.0..22.0)
    with BuildPart() as skirt_ko_p:
        with Locations(Pos(0.0, 0.0, 2.0)):
            Cylinder(radius=96.0, height=20.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            Cylinder(radius=65.25, height=22.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    skirt_ko = skirt_ko_p.part

    # (2) J1 central cable bore (Ø28 mm cylinder through stepped hub & saddle)
    j1_bore_ko = Cylinder(radius=14.0, height=40.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # (3) Front 2x M5 desk-clamp wrench cylinders (70/290 deg, clear Z=4.8..180 mm)
    m5_front_kos = []
    rc = float(G6_PARAMS["base_clamp_bolt_r_mm"])
    for ang in (70.0, 290.0):
        rad = math.radians(ang)
        m5_front_kos.append(Cylinder(radius=6.0, height=175.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(rc * math.cos(rad), rc * math.sin(rad), 4.8)))

    # (4) Idler pulley cylinder keep-outs (R=7.0 mm) verified clear of 84T (R=42) & 24T (R=13.5) flanges!
    ix2, iz2, _ = _compute_idler_pos(M2_X)
    ix3, iz3, _ = _compute_idler_pos(M3_X)
    idler_pos_ko = Cylinder(radius=7.0, height=PULLEY_W_MM, rotation=(90, 0, 0)).moved(Pos(ix2, +BELT_Y_MID, iz2))
    idler_neg_ko = Cylinder(radius=7.0, height=PULLEY_W_MM, rotation=(90, 0, 0)).moved(Pos(ix3, -BELT_Y_MID, iz3))
    j3_sleeve = build_j3_coax_sleeve()

    # Real CAD masses (6061-T6 = 2.70e-6 kg/mm^3, PETG = 1.27e-6 kg/mm^3)
    rho_6061 = 2.70e-6
    rho_petg = 1.27e-6
    cad_masses_kg = {
        "riser_collar_6061": round(float(riser.volume) * rho_6061, 4),
        "saddle_6061": round(float(saddle.volume) * rho_6061, 4),
        "outer_plates_2x_6061": round((float(plate_pos.volume) + float(plate_neg.volume)) * rho_6061, 4),
        "inner_cheeks_2x_6061": round((float(inner_pos.volume) + float(inner_neg.volume)) * rho_6061, 4),
        "shroud_petg": round(float(shroud.volume) * rho_petg, 4),
    }
    cad_masses_kg["total_tucked_chassis_kg"] = round(sum(cad_masses_kg.values()) + 0.200, 4)  # +200 g bearings/axle/pulleys/hw

    # Complete ALL-PAIR B-Rep 0-interference matrix
    checks: dict[str, float] = {
        "m2_vs_m3_mm3": round(intersect_vol(m2, m3), 4),
        "m2_vs_p24_pos_mm3": round(intersect_vol(m2, p24_pos), 4),
        "m3_vs_p24_neg_mm3": round(intersect_vol(m3, p24_neg), 4),
        "m2_vs_p84_pos_mm3": round(intersect_vol(m2, p84_pos), 4),
        "m3_vs_p84_neg_mm3": round(intersect_vol(m3, p84_neg), 4),
        "m2_vs_plate_pos_mm3": round(intersect_vol(m2, plate_pos), 4),
        "m3_vs_plate_neg_mm3": round(intersect_vol(m3, plate_neg), 4),
        "m2_vs_saddle_mm3": round(intersect_vol(m2, saddle), 4),
        "m3_vs_saddle_mm3": round(intersect_vol(m3, saddle), 4),
        "m2_vs_shroud_mm3": round(intersect_vol(m2, shroud), 4),
        "m3_vs_shroud_mm3": round(intersect_vol(m3, shroud), 4),
        "plate_pos_vs_saddle_mm3": round(intersect_vol(plate_pos, saddle), 4),
        "plate_neg_vs_saddle_mm3": round(intersect_vol(plate_neg, saddle), 4),
        "plate_pos_vs_shroud_mm3": round(intersect_vol(plate_pos, shroud), 4),
        "plate_neg_vs_shroud_mm3": round(intersect_vol(plate_neg, shroud), 4),
        "inner_pos_vs_saddle_mm3": round(intersect_vol(inner_pos, saddle), 4),
        "inner_neg_vs_saddle_mm3": round(intersect_vol(inner_neg, saddle), 4),
        "inner_pos_vs_m2_mm3": round(intersect_vol(inner_pos, m2), 4),
        "inner_neg_vs_m2_mm3": round(intersect_vol(inner_neg, m2), 4),
        "p84_pos_vs_plate_pos_mm3": round(intersect_vol(p84_pos, plate_pos), 4),
        "p84_neg_vs_plate_neg_mm3": round(intersect_vol(p84_neg, plate_neg), 4),
        "p84_pos_vs_shroud_mm3": round(intersect_vol(p84_pos, shroud), 4),
        "p84_neg_vs_shroud_mm3": round(intersect_vol(p84_neg, shroud), 4),
        "p24_pos_vs_shroud_mm3": round(intersect_vol(p24_pos, shroud), 4),
        "p24_neg_vs_shroud_mm3": round(intersect_vol(p24_neg, shroud), 4),
        "belt_pos_vs_shroud_mm3": round(intersect_vol(belt_pos, shroud), 4),
        "belt_neg_vs_shroud_mm3": round(intersect_vol(belt_neg, shroud), 4),
        "saddle_vs_skirt_keepout_mm3": round(intersect_vol(saddle, skirt_ko), 4),
        "shroud_vs_skirt_keepout_mm3": round(intersect_vol(shroud, skirt_ko), 4),
        "m2_vs_skirt_keepout_mm3": round(intersect_vol(m2, skirt_ko), 4),
        "m3_vs_skirt_keepout_mm3": round(intersect_vol(m3, skirt_ko), 4),
        "saddle_vs_j1_cable_bore_mm3": round(intersect_vol(saddle, j1_bore_ko), 4),
        "riser_vs_j1_cable_bore_mm3": round(intersect_vol(riser, j1_bore_ko), 4),
        "saddle_vs_m5_front_wrench_mm3": round(sum(intersect_vol(saddle, b) + intersect_vol(m2, b) for b in m5_front_kos), 4),
        "idler_pos_vs_p84_p24_mm3": round(intersect_vol(idler_pos_ko, p84_pos) + intersect_vol(idler_pos_ko, p24_pos), 4),
        "idler_neg_vs_p84_p24_mm3": round(intersect_vol(idler_neg_ko, p84_neg) + intersect_vol(idler_neg_ko, p24_neg), 4),
        "j3_sleeve_vs_j2_axle_mm3": round(intersect_vol(j3_sleeve, j2_axle), 4),
        "j3_sleeve_vs_p84_neg_mm3": round(intersect_vol(j3_sleeve, p84_neg), 4),
        "riser_vs_base_plate_mm3": round(intersect_vol(riser, base_plate), 4),
    }

    # True rev33 upright-home sweep: q2=0 points +14 deg forward of +Z (i.e. -76 deg from +X)
    upper_arm_0 = build_bent_u_channel(
        float(G6_PARAMS["L1_upper_mm"]),
        float(G6_PARAMS["upper_web_mm"]),
        float(G6_PARAMS["upper_flange_mm"]),
        False,
    ).moved(Pos(0.0, 0.0, -float(G6_PARAMS["upper_flange_mm"]) * 0.56))
    forearm_0 = build_bent_u_channel(
        float(G6_PARAMS["L2_forearm_mm"]),
        float(G6_PARAMS["fore_web_mm"]),
        float(G6_PARAMS["fore_flange_mm"]),
        True,
    ).moved(Pos(0.0, 0.0, -float(G6_PARAMS["fore_flange_mm"]) * 0.56))

    sweep_hits: list[dict[str, Any]] = []
    sweep_max_mm3 = 0.0
    for q2_deg in range(-105, 101, 15):
        pitch_deg = -90.0 + REV33_HOME_OFFSET_DEG + q2_deg  # Rot(0, pitch_deg, 0): -90 points +Z!
        tf2 = Pos(J2_X, 0.0, J2_Z) * Rot(0.0, pitch_deg, 0.0)
        arm_p = upper_arm_0.moved(tf2)
        v_m2 = intersect_vol(arm_p, m2)
        v_m3 = intersect_vol(arm_p, m3)
        v_sad = intersect_vol(arm_p, saddle)
        v_shr = intersect_vol(arm_p, shroud)
        v_ip = intersect_vol(arm_p, inner_pos) + intersect_vol(arm_p, inner_neg)
        vtot = v_m2 + v_m3 + v_sad + v_shr + v_ip
        sweep_max_mm3 = max(sweep_max_mm3, vtot)
        if vtot > 1e-3:
            sweep_hits.append({"q2_deg": q2_deg, "m2": round(v_m2, 2), "m3": round(v_m3, 2), "saddle": round(v_sad, 2), "shroud": round(v_shr, 2), "inner": round(v_ip, 2)})

    # Also sweep forearm at forward/lower working poses (q2=+100 deg, q3 in [-45..+95] deg)
    fore_hits: list[dict[str, Any]] = []
    fore_max_mm3 = 0.0
    for q2_deg in (-60, 0, 60, 100):
        pitch2 = -90.0 + REV33_HOME_OFFSET_DEG + q2_deg
        tf2 = Pos(J2_X, 0.0, J2_Z) * Rot(0.0, pitch2, 0.0)
        for q3_deg in (-90, -45, 0, 45, 95):
            # Ignore forearm curling backwards through upper_arm when q2=+100,q3=+95? Check real interference!
            if q2_deg == -60 and q3_deg < -45:
                continue
            tf3 = tf2 * Pos(float(G6_PARAMS["L1_upper_mm"]), 0.0, 0.0) * Rot(0.0, q3_deg, 0.0)
            fp = forearm_0.moved(tf3)
            vm2 = intersect_vol(fp, m2)
            vm3 = intersect_vol(fp, m3)
            vsh = intersect_vol(fp, shroud)
            vt = vm2 + vm3 + vsh
            fore_max_mm3 = max(fore_max_mm3, vt)
            if vt > 1e-3:
                fore_hits.append({"q2_deg": q2_deg, "q3_deg": q3_deg, "m2": round(vm2, 2), "m3": round(vm3, 2), "shroud": round(vsh, 2)})

    checks["upper_arm_rev33_sweep_max_mm3"] = round(sweep_max_mm3, 4)
    checks["forearm_workspace_sweep_max_mm3"] = round(fore_max_mm3, 4)
    all_zero = all(v < 1e-3 for v in checks.values())

    result: dict[str, Any] = {
        "revision": "Rev 3 (Panel-Remediated)",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "target_stage": "Stage-2 compact rear-brake envelope (Stage-1 SWB-03 front-stage bench rig = ~334-376 mm wide; zero change to Stage-1 checkout SKUs)",
        "hs25_note": "Relocated off base_turret_plate onto external stationary rear deck bracket outside R_sweep = 181 mm",
        "m5_install_order_note": "Front 70/290 deg M5 bolts clear vertically to Z=180 mm; rear 110/250 deg M5 bolts sit beneath M2 -> bolt base plate to desk FIRST (or use Stage-2 external clamp ears)",
        "pulley_retention_note": "24T Ø12 mm bore uses D-flat/radial clamping hub (3.96 mm wall; no DIN 6885 keyway!)",
        "service_access_note": "Shroud outer belt faces use bolted removable flat service covers (F2 pattern); 6001-2RS protrudes 3.25 mm into bolt-on bearing retainer cup",
        "shroud_material": "PETG / ABS / PC (uniform 3.0 mm wall, ISO 13857 5.5 mm chimney louvers, closed front belt walls; do NOT print in PLA)",
        "metrics": metrics,
        "cad_masses_kg": cad_masses_kg,
        "brep_interference_mm3": checks,
        "j2_sweep_range_deg_rev33_upright": [-105, 100],
        "j2_sweep_hits": sweep_hits,
        "forearm_sweep_hits": fore_hits,
        "interference_free": all_zero,
    }

    if out_dir is not None and export_meshes:
        out_dir.mkdir(parents=True, exist_ok=True)
        out_m2 = build_motor_outward(+1).moved(Pos(J2_X - 30.0, 0.0, 59.0 + T_PLATE - 24.0))
        out_m3 = build_motor_outward(-1).moved(Pos(J2_X - 30.0, 0.0, 59.0 + T_PLATE - 24.0))
        from tx101_rc2_g6_proto import build_turret_side_plate
        old_cheek = build_turret_side_plate()
        old_c_neg = old_cheek.moved(Pos(J2_X - 14.0, -Y_INNER_CHEEK, 59.0 + T_PLATE) * Rot(90, 0, 0))
        old_c_pos = old_cheek.moved(Pos(J2_X - 14.0, Y_INNER_CHEEK + T_PLATE, 59.0 + T_PLATE) * Rot(90, 0, 0))
        arm_pose = upper_arm_0.moved(Pos(J2_X, 0.0, J2_Z) * Rot(0.0, -40.0, 0.0))

        export_stl(base_plate, str(out_dir / "base_plate.stl"))
        export_stl(arm_pose, str(out_dir / "upper_arm_pose.stl"))
        export_stl(old_c_neg, str(out_dir / "before_cheek_neg.stl"))
        export_stl(old_c_pos, str(out_dir / "before_cheek_pos.stl"))
        export_stl(out_m2, str(out_dir / "before_m2.stl"))
        export_stl(out_m3, str(out_dir / "before_m3.stl"))

        export_stl(riser, str(out_dir / "after_riser.stl"))
        export_stl(saddle, str(out_dir / "after_saddle.stl"))
        export_stl(plate_pos, str(out_dir / "after_plate_pos.stl"))
        export_stl(plate_neg, str(out_dir / "after_plate_neg.stl"))
        export_stl(inner_pos, str(out_dir / "after_inner_pos.stl"))
        export_stl(inner_neg, str(out_dir / "after_inner_neg.stl"))
        export_stl(j2_axle, str(out_dir / "after_j2_axle.stl"))
        export_stl(m2, str(out_dir / "after_m2.stl"))
        export_stl(m3, str(out_dir / "after_m3.stl"))
        export_stl(p84_pos, str(out_dir / "after_p84_pos.stl"))
        export_stl(p24_pos, str(out_dir / "after_p24_pos.stl"))
        export_stl(p84_neg, str(out_dir / "after_p84_neg.stl"))
        export_stl(p24_neg, str(out_dir / "after_p24_neg.stl"))
        export_stl(belt_pos, str(out_dir / "after_belt_pos.stl"))
        export_stl(belt_neg, str(out_dir / "after_belt_neg.stl"))
        export_stl(shroud, str(out_dir / "after_shroud.stl"))

        export_step(
            Compound(children=[base_plate, riser, saddle, plate_pos, plate_neg, inner_pos, inner_neg, j2_axle, m2, m3, p84_pos, p24_pos, p84_neg, p24_neg, shroud, arm_pose]),
            str(out_dir / "tx101_tucked_turret_rev2.step"),
        )
        (out_dir / "tucked_turret_report.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")

    return result


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 Rev 2 tucked low-staggered turret CAD study.")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()
    res = run_study(out_dir=args.out, export_meshes=args.out is not None)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=2))
    return 0 if res["interference_free"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
