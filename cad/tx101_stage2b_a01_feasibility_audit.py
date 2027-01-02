#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Stage-2B Candidate A01 — Live OpenCASCADE B-Rep & MuJoCo 4.2.0 Feasibility Audit.

Non-destructive, zero frozen-CAD churn engineering verification of Stage-2B Pareto candidate
A01 (L1 = 143.0 mm, L2 = 198.0 mm, c = 28T/40T = 0.70, b3 = 18T/48T, J1 = 18T/66T zero-CD-churn,
Ø272 mm saucer) against the frozen Round-11 R2 Concept C-Rev2.11 baseline (L1 = 161.3 mm,
L2 = 182.0 mm, c = 24T/44T = 0.5455, b3 = 20T/40T, J1 = 18T/66T, Ø272 mm, 426-3MGT-15) and
candidate B03 (J1 = 18T/72T, +4.5 mm CD shift).

Directly verifies in live OpenCASCADE (build123d) + live MuJoCo 4.2.0 WITHOUT modifying
cad/tx101_concept_c_rev2_dome_study.py:
  1. ISO 13050 Belt Mountability, Idler Packaging & PLG52 Output-Shaft Bore Audit:
     - J3 base belt b3 = 18T -> 48T at C_base = 134.134 mm: explicitly FALSIFIES 369-3MGT-09
       (-0.399 mm unmountable at ISO 13050 -0.50 mm short belt + +0.05 mm CD) and verifies
       stock 372-3MGT-09 (+3.200 mm nom / +2.601..+3.800 mm WC) with a Gates-compliant Ø18.0 mm
       smooth backside roller across all 3 ISO 13050 corners in live OCCT.
     - HARD HARDWARE CATCH (PLG52 Ø12 mm keyed output shaft): 18T 3MGT tooth-root radius is
       only R_root = 6.99 mm (Ø13.99 mm), so a standard PLG52 Ø12 mm DIN 6885 4x1.8 mm keyway
       (R_key = 7.80 mm) cuts -0.81 mm directly through the tooth roots (and even a stepped
       Ø10 mm keyed shaft leaves only +0.59 mm steel ligament). Quantifies drop-in Stage-2B
       upgrades: A01-20T (b3 = 20T/54T, 384-3MGT-09, J2/J3 = 68.4%/68.4%, SWB 3.60x, FoS 2.06x,
       +1.55/+1.95 mm wall on Ø10 keyed / Ø12 D-flat, zero extra pinion SKU) and A01-22T
       (b3 = 22T/58T, 393-3MGT-09, +1.10 mm wall over unmodified Ø12 mm DIN 6885 keyway; or
       24T/60T for +2.06 mm wall).
     - J3 elbow belt c = 28T -> 40T at L1 = 143.0 mm: proves stock 390-3MGT-15 (+1.770 mm nom /
       +1.17..+2.37 mm WC) with a Gates-compliant Ø18.0 mm backside roller at xi = 95.0 mm
       (WC z_i = 15.00..18.57 mm -> ONLY 3.57 mm slot travel, 36.8% less travel & 5.76 mm lower
       blister than C-Rev2.11's S3-fixed 5.64 mm / 24.33 mm).
  2. Live 99-Solid OpenCASCADE B-Rep All-Pairs (4,851 pairs), 3-Corner Base & Elbow Belt
     Checks, & Extreme 9-Pose ROM Sweep:
     - Reuses exact unmodified base (12/12), wrist/gripper (24/24), and unchanged turret/arm
       solids from frozen dome_study.py, replacing ONLY the A01 modified solids (75/99 unchanged,
       24/99 modified; zero J1 base/spindle churn vs B03).
     - Verifies 0.0000 mm^3 interference across all 4,851 zero-pose pairs, all 34,146 9-pose
       ROM pairs, AND all 3 ISO 13050 corners on BOTH the base (372-3MGT-09) and elbow
       (390-3MGT-15) belts with exact min 3D clearance to fore.f_shell_hi.
  3. Live MuJoCo 4.2.0 Coupled Physics Audit, Full 64/64 Wegiel-30 Board Sweep & Zero-Weld
     3-Task Rollout:
     - Feeds exact live OCCT B-Rep link masses, COMs, and inertia tensors directly into MuJoCo
       4.2.0 with native coaxial tendon c = 28/40 = 0.70 and N_J3 = 57.1429 (15 * 48/18 * 40/28).
     - Verifies 6-pose coupled static torques (J2/J3/J4), SWB-01 brakes, all 3 Gates 3MGT
       working FoS, I^2*R dome heat budget, 3D-eigenvalue H3 impact, J1 M11 + SLS slew caps,
       static anti-tip margins, live 64/64 Wegiel-30 grasp+transit sweep & a8 (r = 413.55 mm @
       40 deg tilt), AND 3/3 zero-weld tasks (mjEQ_WELD = 0, 0 illegal contacts).
  4. ZVD & 2.5 deg STO Coaxial Slip Observer Transfer:
     - Quantifies exact A01 firmware parameter updates (c = 0.70, N_J3 = 57.1429, 1-tooth = 9.00 deg)
       and empirical G2/G3 elbow torsional stiffness floor K_theta,J3 vs C-Rev2.11 (94.1 N*m/rad).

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
import tx101_concept_c_rev2_physics_audit as PHYS  # noqa: E402
from tx101_concept_c_rev211_tolerance_stackup import (  # noqa: E402
    _deflected_belt_length_mm,
    _open_belt_pitch_mm,
    _z_tangent_mm,
)

OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_feasibility_audit.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_feasibility_audit.md"
PHYS_210_JSON = SIM_DIR / "concept_c_rev2_physics_results.json"
PHYS_211_JSON = SIM_DIR / "concept_c_rev211_physics_results.json"

# Locked A01 Stage-2B Pareto geometry & drivetrain constants
A01_L1_MM = 143.0
A01_L2_MM = 198.0
A01_COAX_C = 28.0 / 40.0  # 0.7000
A01_N_J2 = 15.0 * (72.0 / 20.0)  # 54.0000
A01_N_J3 = 15.0 * (48.0 / 18.0) * (40.0 / 28.0)  # 57.142857...
A01_R_J3_PINION_18T_MM = 18.0 * 3.0 / (2.0 * math.pi)
A01_R_J3_IN_48T_MM = 48.0 * 3.0 / (2.0 * math.pi)
A01_R_J3_COAX_28T_MM = 28.0 * 3.0 / (2.0 * math.pi)
A01_R_J3_ELBOW_40T_MM = 40.0 * 3.0 / (2.0 * math.pi)
A01_R_J2_72T_MM = 72.0 * 3.0 / (2.0 * math.pi)

# Gates 3MGT back-to-pitch offset (2.41 - 1.14 - 0.38 = 0.89 mm) & ISO 13050 tolerance
BELT_BACK_TO_PITCH_MM = 0.89
ISO13050_TOL_MM = 0.50
CD_TOL_MM = 0.05

# A01 J3 base & elbow smooth flat backside idler parameters (Gates-compliant Ø18.0 mm rollers)
A01_BASE_IDLER_R_MM = 9.0
A01_BASE_IDLER_XI_MM = 67.0
A01_ELBOW_IDLER_R_MM = 9.0
A01_ELBOW_IDLER_XI_MM = 95.0

# C-Rev2.11 baseline constants for side-by-side comparison
REV211_L1_MM = 161.3
REV211_L2_MM = 182.0
REV211_COAX_C = 24.0 / 44.0
REV211_N_J3 = 55.0
REV211_R_J3_ELBOW_44T_MM = 44.0 * 3.0 / (2.0 * math.pi)


def _solve_idler_z_general_mm(
    target_pitch_mm: float,
    c_mm: float,
    r1_mm: float,
    r2_mm: float,
    xi_mm: float,
    r_idler_mm: float,
    z_lo_search: float = 0.5,
) -> float:
    """Bisection solver for backside idler Z height down to z_lo_search."""
    hi = _z_tangent_mm(c_mm, r1_mm, r2_mm, xi_mm, r_idler_mm, BELT_BACK_TO_PITCH_MM) - 1e-7
    lo = z_lo_search
    l_lo = _deflected_belt_length_mm(c_mm, r1_mm, r2_mm, xi_mm, lo, r_idler_mm, BELT_BACK_TO_PITCH_MM)
    l_hi = _deflected_belt_length_mm(c_mm, r1_mm, r2_mm, xi_mm, hi, r_idler_mm, BELT_BACK_TO_PITCH_MM)
    if not (l_hi <= target_pitch_mm <= l_lo):
        raise ValueError(f"Target {target_pitch_mm:.3f} mm outside [{l_hi:.3f}, {l_lo:.3f}] mm")
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if _deflected_belt_length_mm(c_mm, r1_mm, r2_mm, xi_mm, mid, r_idler_mm, BELT_BACK_TO_PITCH_MM) > target_pitch_mm:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _deflected_wrap_and_tim(
    c_mm: float,
    r1_mm: float,
    r2_mm: float,
    z1_teeth: int,
    z2_teeth: int,
    xi_mm: float,
    zi_mm: float,
    r_idler_mm: float,
) -> dict[str, float]:
    """Exact wrap angles (deg) and teeth-in-mesh on P1, P2, and backside idler."""
    ri = r_idler_mm + BELT_BACK_TO_PITCH_MM
    d1 = math.hypot(xi_mm, zi_mm)
    d2 = math.hypot(c_mm - xi_mm, zi_mm)
    a1 = math.atan2(zi_mm, xi_mm)
    b1 = a1 + math.acos((r1_mm + ri) / d1)
    a2 = math.atan2(zi_mm, xi_mm - c_mm)
    b2 = a2 - math.acos((r2_mm + ri) / d2)
    phi_bot = math.asin((r2_mm - r1_mm) / c_mm)
    b_bot = -0.5 * math.pi - phi_bot

    end1 = b1 - 2.0 * math.pi
    while end1 > b_bot:
        end1 -= 2.0 * math.pi
    wrap1_rad = abs(b_bot - end1)

    i0 = b1 + math.pi
    i1 = b2 + math.pi
    while i1 < i0:
        i1 += 2.0 * math.pi
    wrap_i_rad = abs(i1 - i0)

    p2_end = b_bot
    while p2_end > b2:
        p2_end -= 2.0 * math.pi
    wrap2_rad = abs(b2 - p2_end)

    return {
        "p1_wrap_deg": round(math.degrees(wrap1_rad), 2),
        "p1_tim": round(z1_teeth * wrap1_rad / (2.0 * math.pi), 2),
        "p2_wrap_deg": round(math.degrees(wrap2_rad), 2),
        "p2_tim": round(z2_teeth * wrap2_rad / (2.0 * math.pi), 2),
        "idler_wrap_deg": round(math.degrees(wrap_i_rad), 2),
    }


def _exact_deflected_belt_solid_xz(
    c_mm: float,
    r1_mm: float,
    r2_mm: float,
    xi_mm: float,
    zi_mm: float,
    r_idler_mm: float,
    y0: float,
    y1: float,
    thick: float = 2.4,
) -> bd.Solid:
    """Single-manifold deflected 3MGT belt solid using exact Wave-57 b_bot = -pi/2 - phi_bot."""
    r1_in, r2_in = r1_mm + 0.6, r2_mm + 0.6
    r1_out, r2_out = r1_in + thick, r2_in + thick
    ri_out = r_idler_mm + 0.25
    ri_in = ri_out + thick

    def _loop_pts(ra: float, rb: float, ri: float, n_arc: int = 24) -> list[tuple[float, float]]:
        d1 = math.hypot(xi_mm, zi_mm)
        d2 = math.hypot(c_mm - xi_mm, zi_mm)
        a1 = math.atan2(zi_mm, xi_mm)
        b1 = a1 + math.acos((ra + ri) / d1)
        a2 = math.atan2(zi_mm, xi_mm - c_mm)
        b2 = a2 - math.acos((rb + ri) / d2)
        phi_bot = math.asin((rb - ra) / c_mm)
        b_bot = -0.5 * math.pi - phi_bot

        pts: list[tuple[float, float]] = []
        end1 = b1 - 2.0 * math.pi
        while end1 > b_bot:
            end1 -= 2.0 * math.pi
        for k in range(n_arc + 1):
            th = b_bot + (end1 - b_bot) * (k / n_arc)
            pts.append((ra * math.cos(th), ra * math.sin(th)))
        i0 = b1 + math.pi
        i1 = b2 + math.pi
        while i1 < i0:
            i1 += 2.0 * math.pi
        for k in range(n_arc // 2 + 1):
            th = i0 + (i1 - i0) * (k / (n_arc // 2))
            pts.append((xi_mm + ri * math.cos(th), zi_mm + ri * math.sin(th)))
        p2_end = b_bot
        while p2_end > b2:
            p2_end -= 2.0 * math.pi
        for k in range(n_arc + 1):
            th = b2 + (p2_end - b2) * (k / n_arc)
            pts.append((c_mm + rb * math.cos(th), rb * math.sin(th)))
        return pts

    outer_pts = _loop_pts(r1_out, r2_out, ri_out)
    inner_pts = _loop_pts(r1_in, r2_in, ri_in)
    outer_w = bd.Wire.make_polygon([bd.Vector(u, y0, v) for u, v in outer_pts])
    inner_w = bd.Wire.make_polygon([bd.Vector(u, y0, v) for u, v in inner_pts])
    face = bd.Face(outer_w, [inner_w])
    return bd.extrude(face, amount=y1 - y0, dir=(0, 1, 0))


def _solid_taper_hull_xz(
    x1: float, z1: float, r1: float, x2: float, z2: float, r2: float, y0: float, y1: float,
) -> bd.Solid:
    dx, dz = x2 - x1, z2 - z1
    dist = math.hypot(dx, dz)
    ang_deg = math.degrees(math.atan2(dz, dx))
    c1 = CAD._cyl_y(y0, y1, r1, x=0.0, z=0.0)
    c2 = CAD._cyl_y(y0, y1, r2, x=dist, z=0.0)
    pts = [(0.0, r1), (dist, r2), (dist, -r2), (0.0, -r1)]
    with bd.BuildPart() as bp:
        with bd.BuildSketch(bd.Plane.XZ.offset(-y0)):
            with bd.BuildLine():
                bd.Polyline(*pts, close=True)
            bd.make_face()
        bd.extrude(amount=-(y1 - y0))
    return bd.Location((x1, 0.0, z1)) * bd.Rot(0, -ang_deg, 0) * (c1 + c2 + bp.part.solids()[0])


def _audit_a01_belts() -> dict[str, Any]:
    """Exact ISO 13050 analytical mountability & idler travel audit for A01's 2 changed belts."""
    # 1. J3 Base Belt: b3 = 18T -> 48T at unmodified C_base = hypot(46, 216 - 90) = 134.1343 mm
    c_base = math.hypot(CAD.J23_X_OFF, CAD.J2_Z_MM - CAD.J23_Z_MM)
    l_base_open = _open_belt_pitch_mm(c_base, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM)
    b3_candidates = {}
    for code, pitch in (("366-3MGT-09", 366.0), ("369-3MGT-09", 369.0), ("372-3MGT-09", 372.0)):
        nom_slack = pitch - l_base_open
        short_slack = (pitch - ISO13050_TOL_MM) - _open_belt_pitch_mm(
            c_base + CD_TOL_MM, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM
        )
        long_slack = (pitch + ISO13050_TOL_MM) - _open_belt_pitch_mm(
            c_base - CD_TOL_MM, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM
        )
        b3_candidates[code] = {
            "nominal_slack_mm": round(nom_slack, 3),
            "iso13050_short_long_cd_slack_mm": round(short_slack, 3),
            "iso13050_long_short_cd_slack_mm": round(long_slack, 3),
            "iso13050_mountable": bool(short_slack > 0.0),
        }

    # Exact deflected geometry for winning 372-3MGT-09 w/ Gates-compliant Ø18.0 mm smooth roller
    xi_b = A01_BASE_IDLER_XI_MM
    r_id_b = A01_BASE_IDLER_R_MM
    z_b_tan = _z_tangent_mm(c_base, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM, xi_b, r_id_b, BELT_BACK_TO_PITCH_MM)
    z_b_nom = _solve_idler_z_general_mm(372.0, c_base, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM, xi_b, r_id_b)
    z_b_hi = _solve_idler_z_general_mm(371.5, c_base + CD_TOL_MM, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM, xi_b, r_id_b)
    z_b_lo = _solve_idler_z_general_mm(372.5, c_base - CD_TOL_MM, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM, xi_b, r_id_b)
    phi_b = math.asin((A01_R_J3_IN_48T_MM - A01_R_J3_PINION_18T_MM) / c_base)
    z_b_bot = -(A01_R_J3_PINION_18T_MM + xi_b * math.sin(phi_b)) / math.cos(phi_b)
    base_bot_gap_mm = (z_b_lo - r_id_b - 2.4) - (z_b_bot + 0.6)

    # Map local base belt frame P1=(+46, 90) -> P2=(0, 216) back to turret (X, Z)
    ux, uz = -CAD.J23_X_OFF / c_base, (CAD.J2_Z_MM - CAD.J23_Z_MM) / c_base
    vx, vz = uz, -ux  # outward (+X, +Z) normal
    turret_b_nom = (CAD.J23_X_OFF + xi_b * ux + z_b_nom * vx, CAD.J23_Z_MM + xi_b * uz + z_b_nom * vz)
    turret_b_hi = (CAD.J23_X_OFF + xi_b * ux + z_b_hi * vx, CAD.J23_Z_MM + xi_b * uz + z_b_hi * vz)
    turret_b_lo = (CAD.J23_X_OFF + xi_b * ux + z_b_lo * vx, CAD.J23_Z_MM + xi_b * uz + z_b_lo * vz)
    base_roller_blister_r_lid_hi_mm = math.hypot(turret_b_hi[0] + 11.4, 112.4)
    base_wrap_nom = _deflected_wrap_and_tim(
        c_base, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM, 18, 48, xi_b, z_b_nom, r_id_b
    )
    short_369_mm = b3_candidates["369-3MGT-09"]["iso13050_short_long_cd_slack_mm"]

    # 2. J3 Elbow Belt: c = 28T -> 40T at L1 = 143.0 mm, stock 390-3MGT-15
    l_el_open = _open_belt_pitch_mm(A01_L1_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM)
    xi_e = A01_ELBOW_IDLER_XI_MM
    r_id_e = A01_ELBOW_IDLER_R_MM
    z_e_tan = _z_tangent_mm(A01_L1_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM, xi_e, r_id_e, BELT_BACK_TO_PITCH_MM)
    z_e_nom = _solve_idler_z_general_mm(390.0, A01_L1_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM, xi_e, r_id_e)
    z_e_hi = _solve_idler_z_general_mm(389.5, A01_L1_MM + CD_TOL_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM, xi_e, r_id_e)
    z_e_lo = _solve_idler_z_general_mm(390.5, A01_L1_MM - CD_TOL_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM, xi_e, r_id_e)
    phi_e = math.asin((A01_R_J3_ELBOW_40T_MM - A01_R_J3_COAX_28T_MM) / A01_L1_MM)
    z_e_bot = -(A01_R_J3_COAX_28T_MM + xi_e * math.sin(phi_e)) / math.cos(phi_e)
    elbow_bot_gap_mm = (z_e_lo - r_id_e - 2.4) - (z_e_bot + 0.6)
    elbow_wrap_nom = _deflected_wrap_and_tim(
        A01_L1_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM, 28, 40, xi_e, z_e_nom, r_id_e
    )

    # Compare vs C-Rev2.11 S3-fixed elbow slot travel (5.641 mm, 18.687..24.328 mm)
    r24 = 24.0 * 3.0 / (2.0 * math.pi)
    r44 = 44.0 * 3.0 / (2.0 * math.pi)
    z211_hi = _solve_idler_z_general_mm(425.5, REV211_L1_MM + CD_TOL_MM, r24, r44, 115.0, 9.0)
    z211_lo = _solve_idler_z_general_mm(426.5, REV211_L1_MM - CD_TOL_MM, r24, r44, 115.0, 9.0)

    return {
        "j3_base_belt_18t_48t": {
            "c_base_mm": round(c_base, 4),
            "r_18t_mm": round(A01_R_J3_PINION_18T_MM, 4),
            "r_48t_mm": round(A01_R_J3_IN_48T_MM, 4),
            "open_pitch_mm": round(l_base_open, 4),
            "catalog_candidates": b3_candidates,
            "recommended_belt": "372-3MGT-09",
            "falsified_belt": (
                f"369-3MGT-09 ({short_369_mm:+.3f} mm unmountable at ISO 13050 -0.50 mm short belt + +0.05 mm CD)"
            ),
            "idler_roller_od_mm": 18.0,
            "idler_local_xi_mm": xi_b,
            "idler_local_z_tangent_mm": round(z_b_tan, 3),
            "idler_local_z_nom_mm": round(z_b_nom, 3),
            "idler_local_z_wc_range_mm": [round(z_b_lo, 3), round(z_b_hi, 3)],
            "idler_wc_travel_mm": round(z_b_hi - z_b_lo, 3),
            "idler_turret_xz_nom_mm": [round(turret_b_nom[0], 2), round(turret_b_nom[1], 2)],
            "idler_turret_xz_wc_lo_mm": [round(turret_b_lo[0], 2), round(turret_b_lo[1], 2)],
            "idler_turret_xz_wc_hi_mm": [round(turret_b_hi[0], 2), round(turret_b_hi[1], 2)],
            "bottom_span_clearance_wc_mm": round(base_bot_gap_mm, 2),
            "roller_blister_r_vs_dome_lid_mm": round(base_roller_blister_r_lid_hi_mm, 2),
            "dome_lid_rim_limit_mm": 129.8,
            "stays_inside_dome_lid_rim": bool(base_roller_blister_r_lid_hi_mm < 129.8),
            "deflected_wrap_and_tim_nom": base_wrap_nom,
            "passes_6t_min_mesh": bool(base_wrap_nom["p1_tim"] >= 6.0),
        },
        "j3_elbow_belt_28t_40t": {
            "l1_mm": A01_L1_MM,
            "r_28t_mm": round(A01_R_J3_COAX_28T_MM, 4),
            "r_40t_mm": round(A01_R_J3_ELBOW_40T_MM, 4),
            "open_pitch_mm": round(l_el_open, 4),
            "recommended_belt": "390-3MGT-15",
            "nominal_slack_mm": round(390.0 - l_el_open, 3),
            "iso13050_short_long_cd_slack_mm": round(
                389.5 - _open_belt_pitch_mm(A01_L1_MM + CD_TOL_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM), 3
            ),
            "iso13050_long_short_cd_slack_mm": round(
                390.5 - _open_belt_pitch_mm(A01_L1_MM - CD_TOL_MM, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM), 3
            ),
            "idler_roller_od_mm": 18.0,
            "idler_xi_mm": xi_e,
            "idler_z_tangent_mm": round(z_e_tan, 3),
            "idler_z_nom_mm": round(z_e_nom, 3),
            "idler_z_wc_range_mm": [round(z_e_lo, 3), round(z_e_hi, 3)],
            "idler_wc_travel_mm": round(z_e_hi - z_e_lo, 3),
            "rev211_s3_wc_travel_mm": round(z211_hi - z211_lo, 3),
            "travel_reduction_vs_rev211_pct": round(100.0 * (1.0 - (z_e_hi - z_e_lo) / (z211_hi - z211_lo)), 1),
            "blister_top_lower_than_rev211_mm": round(z211_hi - z_e_hi, 2),
            "bottom_span_clearance_wc_mm": round(elbow_bot_gap_mm, 2),
            "deflected_wrap_and_tim_nom": elbow_wrap_nom,
            "passes_6t_min_mesh": bool(elbow_wrap_nom["p1_tim"] >= 6.0),
        },
    }


def _build_a01_cad_and_verify(belt_info: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any]]:
    """Build exact 99-solid live OpenCASCADE A01 B-Rep without modifying frozen dome_study.py."""
    # 1. Reuse exact unmodified base (12/12) & wrist/gripper (24/24) solids from frozen dome_study.py
    base = CAD._build_base_stationary()
    wrist = CAD._build_wrist_gripper_local()

    # 2. Build turret reusing 33/37 frozen solids, upgrading ONLY the 4 A01 J3 base-belt solids
    turret = CAD._build_turret_dome()
    c_base = belt_info["j3_base_belt_18t_48t"]["c_base_mm"]
    xi_b = A01_BASE_IDLER_XI_MM
    zi_b = belt_info["j3_base_belt_18t_48t"]["idler_local_z_nom_mm"]
    ix_b, iz_b = belt_info["j3_base_belt_18t_48t"]["idler_turret_xz_nom_mm"]
    ang_base_deg = math.degrees(math.atan2(CAD.J2_Z_MM - CAD.J23_Z_MM, -CAD.J23_X_OFF))

    turret["j3_pinion"] = CAD._cyl_y(-106.5, -93.5, A01_R_J3_PINION_18T_MM, x=CAD.J23_X_OFF, z=CAD.J23_Z_MM)
    # Build in local +Z-outward belt frame at +Y=[95.5..104.5], then Rot(180,0,0) flips Y->[-104.5,-95.5]
    # and +Z_local -> -Z_local so Rot(0,-ang_base_deg,0) maps +Z_local cleanly onto exterior (+vx, +vz)!
    j3_belt_local = _exact_deflected_belt_solid_xz(
        c_base,
        A01_R_J3_PINION_18T_MM,
        A01_R_J3_IN_48T_MM,
        xi_b,
        zi_b,
        A01_BASE_IDLER_R_MM,
        95.5,
        104.5,
        thick=2.4,
    )
    turret["j3_base_belt"] = (
        bd.Location((CAD.J23_X_OFF, 0.0, CAD.J23_Z_MM))
        * bd.Rot(0, -ang_base_deg, 0)
        * bd.Rot(180.0, 0.0, 0.0)
        * j3_belt_local
    )
    # Gates-compliant Ø18.0 mm smooth flat backside roller anchored to turret_deck via X=60.0 stem
    stem_x = 60.0
    turret["j3_base_idler"] = (
        CAD._cyl_y(-104.5, -95.5, A01_BASE_IDLER_R_MM, x=ix_b, z=iz_b)
        + CAD._cyl_y(-108.8, -95.5, 3.5, x=ix_b, z=iz_b)
        + bd.Location((0.5 * (ix_b + stem_x), -107.0, iz_b)) * bd.Box(abs(stem_x - ix_b) + 5.0, 3.6, 7.0)
        + bd.Location((stem_x, -107.0, 0.5 * (59.2 + iz_b))) * bd.Box(5.0, 3.6, iz_b - 59.2)
    )
    # Expanded j3_belt_guard clearing 48T pulley (R=22.92 + 3.0 belt + 1.08 clear = R_in 27.0, R_out 28.8)
    # and Ø18.0 mm backside roller across all 3 ISO 13050 corners (raised stem-box ceiling iz_b+8.0 / +6.4
    # for >=+2.4 mm nominal ceiling clearance over short-belt idler arm top) inside R=129.8 mm dome_lid rim
    ix_b_lo, iz_b_lo = belt_info["j3_base_belt_18t_48t"]["idler_turret_xz_wc_lo_mm"]
    ix_b_hi, iz_b_hi = belt_info["j3_base_belt_18t_48t"]["idler_turret_xz_wc_hi_mm"]
    lo_y, hi_y = -112.4, -89.0
    ym, yw = 0.5 * (lo_y + hi_y), hi_y - lo_y
    bx = 0.5 * (ix_b + stem_x)
    bw = abs(stem_x - ix_b) + 12.0
    outer_h = (
        _solid_taper_hull_xz(CAD.J23_X_OFF, CAD.J23_Z_MM, 23.8, 0.0, CAD.J2_Z_MM, 28.8, lo_y, hi_y)
        + CAD._cyl_y(lo_y, hi_y, 11.4, x=ix_b_lo, z=iz_b_lo)
        + CAD._cyl_y(lo_y, hi_y, 11.4, x=ix_b_hi, z=iz_b_hi)
        + bd.Location((bx, ym, 0.5 * (125.2 + iz_b_hi + 8.0))) * bd.Box(bw, yw, (iz_b_hi + 8.0) - 125.2)
    )
    inner_h = (
        _solid_taper_hull_xz(CAD.J23_X_OFF, CAD.J23_Z_MM, 22.0, 0.0, CAD.J2_Z_MM, 27.0, lo_y + 1.6, hi_y - 1.6)
        + CAD._cyl_y(lo_y + 1.6, hi_y - 1.6, 9.8, x=ix_b_lo, z=iz_b_lo)
        + CAD._cyl_y(lo_y + 1.6, hi_y - 1.6, 9.8, x=ix_b_hi, z=iz_b_hi)
        + bd.Location((bx, ym, 0.5 * (124.2 + iz_b_hi + 6.4))) * bd.Box(bw - 3.0, yw - 3.2, (iz_b_hi + 6.4) - 124.2)
    )
    turret["j3_belt_guard"] = (
        ((outer_h - inner_h) & CAD._cyl_z(125.2, 275.0, 129.8))
        - CAD._cyl_y(lo_y - 2.0, hi_y + 2.0, 12.5, x=0.0, z=CAD.J2_Z_MM)
    )
    # Exact live OCCT max radial vertex of post-clip j3_belt_guard & its inner cavity (closes P2-2)
    guard_max_r_mm = round(
        max(math.hypot(float(v.X), float(v.Y)) for v in turret["j3_belt_guard"].vertices()), 2
    )
    inner_cav_clipped = inner_h & CAD._cyl_z(125.2, 275.0, 129.8)
    guard_inner_max_r_mm = round(
        max(math.hypot(float(v.X), float(v.Y)) for v in inner_cav_clipped.vertices()), 2
    )

    # 3. Build A01 Upper Arm (L1 = 143.0 mm, j3_in_48t, j3_coax_28t, 390-3MGT-15, Ø18 mm backside roller)
    j2_pulley_72t = CAD._cyl_y(93.5, 106.5, A01_R_J2_72T_MM, x=0.0, z=0.0) - CAD._cyl_y(93.0, 107.0, 6.2, x=0.0, z=0.0)
    j3_in_48t = CAD._cyl_y(-106.5, -93.5, A01_R_J3_IN_48T_MM, x=0.0, z=0.0) - CAD._cyl_y(-107.0, -93.0, 6.2, x=0.0, z=0.0)
    j3_coax_28t = CAD._cyl_y(-16.5, 0.5, A01_R_J3_COAX_28T_MM, x=0.0, z=0.0) - CAD._cyl_y(-17.0, 1.0, 6.2, x=0.0, z=0.0)

    def _uspine(y0: float, y1: float, j2_boss_r: float, j2_bore_r: float) -> bd.Solid:
        bar = bd.Location((A01_L1_MM * 0.5, 0.5 * (y0 + y1), 0.0)) * bd.Box(A01_L1_MM, y1 - y0, 20.0)
        b0 = CAD._cyl_y(y0, y1, j2_boss_r, x=0.0)
        b1 = CAD._cyl_y(y0, y1, 14.0, x=A01_L1_MM)
        return (bar + b0 + b1) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, j2_bore_r, x=0.0) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, 5.2, x=A01_L1_MM)

    u_spine_pos = _uspine(19.5, 23.0, j2_boss_r=15.0, j2_bore_r=6.2)
    u_spine_neg = (
        _uspine(-23.0, -19.5, j2_boss_r=19.0, j2_bore_r=16.1)
        + (CAD._cyl_y(-23.9, -16.7, 19.0, x=0.0) - CAD._cyl_y(-24.4, -16.2, 16.1, x=0.0))
    )
    j3_coax_brg_6804 = CAD._cyl_y(-23.8, -16.8, 16.0, x=0.0, z=0.0) - CAD._cyl_y(-24.2, -16.4, 10.1, x=0.0, z=0.0)
    j2_hub_sleeve = CAD._cyl_y(23.2, 93.3, 12.0, x=0.0, z=0.0) - CAD._cyl_y(22.5, 94.0, 6.2, x=0.0, z=0.0)
    j3_coax_sleeve = CAD._cyl_y(-93.3, -16.7, 10.0, x=0.0, z=0.0) - CAD._cyl_y(-94.0, -16.0, 6.2, x=0.0, z=0.0)

    u_tie_x = 64.0
    u_cross_tie = bd.Location((u_tie_x, 0.0, 0.0)) * bd.Box(16.0, 38.6, 10.0)

    xi_e = A01_ELBOW_IDLER_XI_MM
    zi_e_nom = belt_info["j3_elbow_belt_28t_40t"]["idler_z_nom_mm"]
    zi_e_lo, zi_e_hi = belt_info["j3_elbow_belt_28t_40t"]["idler_z_wc_range_mm"]
    # Stadium blister covering full ISO 13050 WC [15.00..18.57 mm] w/ margin -> [14.80..18.80 mm] (4.00 mm slot)
    z_stad_lo, z_stad_hi = 14.80, 18.80
    z_stad_mid = 0.5 * (z_stad_lo + z_stad_hi)
    z_stad_span = z_stad_hi - z_stad_lo
    brk_top_z = z_stad_hi + 4.50  # 23.30 mm hardened steel M5 slotted bracket top (6.1 mm lower than C-Rev2.11!)
    brk_cut_z = brk_top_z + 0.40  # 23.70 mm guard slot clearance

    j3_upper_belt = _exact_deflected_belt_solid_xz(
        A01_L1_MM,
        A01_R_J3_COAX_28T_MM,
        A01_R_J3_ELBOW_40T_MM,
        xi_e,
        zi_e_nom,
        A01_ELBOW_IDLER_R_MM,
        -15.5,
        -0.5,
        thick=2.4,
    )
    j3_elbow_idler = (
        CAD._cyl_y(-15.5, -0.5, A01_ELBOW_IDLER_R_MM, x=xi_e, z=zi_e_nom)
        + CAD._cyl_y(-19.2, -0.5, 2.5, x=xi_e, z=zi_e_nom)
        + bd.Location((xi_e, -17.45, 0.5 * brk_top_z)) * bd.Box(7.0, 3.5, brk_top_z)
    )
    blister_r_out, blister_r_in = 11.2, 9.6
    blister_out = (
        CAD._cyl_y(-19.2, 2.4, blister_r_out, x=xi_e, z=z_stad_lo)
        + CAD._cyl_y(-19.2, 2.4, blister_r_out, x=xi_e, z=z_stad_hi)
        + bd.Location((xi_e, -8.4, z_stad_mid)) * bd.Box(2.0 * blister_r_out, 21.6, z_stad_span)
    )
    blister_in = (
        CAD._cyl_y(-17.4, 0.8, blister_r_in, x=xi_e, z=z_stad_lo)
        + CAD._cyl_y(-17.4, 0.8, blister_r_in, x=xi_e, z=z_stad_hi)
        + bd.Location((xi_e, -8.3, z_stad_mid)) * bd.Box(2.0 * blister_r_in, 18.2, z_stad_span)
    )
    axle_slot = (
        CAD._cyl_y(-19.5, -16.5, 2.8, x=xi_e, z=z_stad_lo)
        + CAD._cyl_y(-19.5, -16.5, 2.8, x=xi_e, z=z_stad_hi)
        + bd.Location((xi_e, -18.0, z_stad_mid)) * bd.Box(5.6, 3.0, z_stad_span)
    )
    # Guard cavity sized for 28T (R_out_belt=16.37 -> R_in=17.4, R_out=19.0) -> 40T (R_out_belt=22.10 -> R_in=23.2, R_out=25.0)
    elbow_outer = _solid_taper_hull_xz(0.0, 0.0, 19.0, A01_L1_MM, 0.0, 25.0, -19.2, 2.4) + blister_out
    elbow_inner = _solid_taper_hull_xz(0.0, 0.0, 17.4, A01_L1_MM, 0.0, 23.2, -17.4, 0.8) + blister_in
    j3_elbow_belt_guard = (
        (elbow_outer - elbow_inner)
        - CAD._cyl_y(-19.5, -16.5, 19.3, x=0.0, z=0.0)
        - CAD._cyl_y(-19.5, -16.5, 10.5, x=0.0, z=0.0)
        - CAD._cyl_y(0.5, 3.0, 6.6, x=0.0, z=0.0)
        - CAD._cyl_y(-19.5, 3.0, 5.6, x=A01_L1_MM, z=0.0)
        - bd.Location((u_tie_x, -8.4, 0.0)) * bd.Box(16.6, 24.0, 10.6)
        - bd.Location((xi_e, -17.45, 0.5 * (brk_cut_z - 0.50))) * bd.Box(7.6, 4.2, brk_cut_z + 0.50)
        - axle_slot
    )

    u_sh_x1 = xi_e - blister_r_out - 3.3  # 80.5 mm (clears blister by 3.3 mm)
    u_sh_cx = 0.5 * (26.0 + u_sh_x1) + 0.75
    u_sh_len = (u_sh_x1 - 26.0) + 5.5
    u_shell_raw = CAD._cone_x(26.0, u_sh_x1, 34.2, 33.7) - CAD._cone_x(25.5, u_sh_x1 + 0.5, 32.0, 31.5)
    u_shell_hi = u_shell_raw & (bd.Location((u_sh_cx, 0.0, 0.4)) * bd.Box(u_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    u_shell_lo = u_shell_raw & (bd.Location((u_sh_cx, 0.0, -0.4)) * bd.Box(u_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX)))

    upper = {
        "j2_pulley_72t": j2_pulley_72t,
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

    # 4. Build A01 Forearm (L2 = 198.0 mm, j3_pulley_40t, proximal f_cross_tie at X=68 mm, aligned vents)
    j3_axle = CAD._cyl_y(-28.0, 28.0, 5.0, x=0.0, z=0.0)
    j3_out_enc = CAD._cyl_y(28.3, 37.3, 13.0, x=0.0, z=0.0)
    j3_pulley_40t = CAD._cyl_y(-16.5, 0.5, A01_R_J3_ELBOW_40T_MM, x=0.0, z=0.0) - CAD._cyl_y(-17.0, 1.0, 5.2, x=0.0, z=0.0)

    def _fspine(y0: float, y1: float) -> bd.Solid:
        bar = bd.Location((A01_L2_MM * 0.5, 0.5 * (y0 + y1), 0.0)) * bd.Box(A01_L2_MM, y1 - y0, 16.0)
        b0 = CAD._cyl_y(y0, y1, 13.0, x=0.0)
        b1 = CAD._cyl_y(y0, y1, 11.5, x=A01_L2_MM)
        return (bar + b0 + b1) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, 5.2, x=0.0) - CAD._cyl_y(y0 - 1.0, y1 + 1.0, 4.2, x=A01_L2_MM)

    f_spine_pos = _fspine(24.0, 27.5)
    f_spine_neg = _fspine(-27.5, -24.0)
    dx2 = A01_L2_MM - 155.0  # +43.0 mm
    j4_motor = CAD._cyl_x(62.0 + dx2, 62.0 + dx2 + CAD.J4_MOT_L, CAD.J4_MOT_R)
    j4_thermal_saddle = (
        bd.Location((94.0 + dx2, 0.0, 0.0)) * bd.Box(48.0, 47.6, 32.0)
        - CAD._cyl_x(60.0 + dx2, 128.0 + dx2, CAD.J4_MOT_R + 0.2)
    )
    j4_bevel_pinion = CAD._cyl_x(126.2 + dx2, 142.8 + dx2, 4.0) + CAD._cone_x(142.8 + dx2, 147.3 + dx2, 8.13, 5.13)

    # Stock proximal f_sh_x0 = 50.5 mm (A01 blister is 5.76 mm lower than C-Rev2.11 S3 -> test stock 50.5 mm!)
    f_sh_x0 = 50.5
    f_sh_x1 = 122.0 + dx2  # 165.0 mm
    f_sh_cx = 0.5 * (f_sh_x0 + f_sh_x1)
    f_sh_len = (f_sh_x1 - f_sh_x0) + 4.0
    f_shell_raw = CAD._cone_x(f_sh_x0, f_sh_x1, 33.0, 32.5) - CAD._cone_x(f_sh_x0 - 0.5, f_sh_x1 + 0.5, 30.5, 30.0)
    for vx in (112.0, 134.0, 156.0):
        f_shell_raw = f_shell_raw - (bd.Location((vx, 0.0, 0.0)) * bd.Box(3.5, 16.0, 74.0))
    f_shell_hi = f_shell_raw & (bd.Location((f_sh_cx, 0.0, 0.4)) * bd.Box(f_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    f_shell_lo = f_shell_raw & (bd.Location((f_sh_cx, 0.0, -0.4)) * bd.Box(f_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX)))

    j4_drum = (
        (CAD._cyl_y(-11.5, 11.5, 14.3, x=A01_L2_MM, z=0.0) + CAD._cyl_x(139.0 + dx2, 147.0 + dx2, 10.6, y=0.0, z=0.0))
        - CAD._cyl_y(-10.1, 10.1, 13.1, x=A01_L2_MM, z=0.0)
        - CAD._cyl_x(140.8 + dx2, 148.0 + dx2, 9.4, y=0.0, z=0.0)
        - CAD._cyl_y(-12.0, 12.0, 4.4, x=A01_L2_MM, z=0.0)
        - CAD._cyl_x(137.0 + dx2, 141.2 + dx2, 4.6, y=0.0, z=0.0)
    )
    j4_lugs = (
        bd.Location((133.5 + dx2, 17.4, 0.0)) * bd.Box(14.0, 12.8, 10.0)
        + bd.Location((133.5 + dx2, -17.4, 0.0)) * bd.Box(14.0, 12.8, 10.0)
        + bd.Location((139.8 + dx2, 11.2, 0.0)) * bd.Box(10.0, 2.4, 10.0)
        + bd.Location((139.8 + dx2, -11.2, 0.0)) * bd.Box(10.0, 2.4, 10.0)
    )
    j4_bevel_guard = j4_drum + j4_lugs
    # Proximal f_cross_tie at X = 68.0 mm (bisecting X=0..113 mm unbraced spine ahead of j4_thermal_saddle X=113..161!)
    f_cross_tie = bd.Location((68.0, 0.0, 0.0)) * bd.Box(16.0, 47.6, 10.0)

    fore = {
        "j3_axle": j3_axle,
        "j3_out_enc": j3_out_enc,
        "j3_pulley_40t": j3_pulley_40t,
        "f_spine_pos": f_spine_pos,
        "f_spine_neg": f_spine_neg,
        "f_cross_tie": f_cross_tie,
        "j4_motor": j4_motor,
        "j4_thermal_saddle": j4_thermal_saddle,
        "j4_bevel_pinion": j4_bevel_pinion,
        "j4_bevel_guard": j4_bevel_guard,
        "f_shell_hi": f_shell_hi,
        "f_shell_lo": f_shell_lo,
    }

    # 5. Live 4,851-pair zero-pose + 9 extreme ROM all-pairs interference check (using A01 L1/L2)
    prev_l1, prev_l2 = CAD.L1_MM, CAD.L2_MM
    CAD.L1_MM, CAD.L2_MM = A01_L1_MM, A01_L2_MM
    try:
        zero_items = CAD._place_robot(base, turret, upper, fore, wrist, q2_deg=0.0, q3_deg=0.0, q4_deg=0.0)
        n_pairs_zero, clashes_zero = CAD._all_pairs_check(zero_items)

        sweep_poses = [
            ("rom_j2_neg110_j3_115_j4_100", -110.0, 115.0, 100.0, 0.0, 17.7),
            ("rom_j2_pos25_j3_0_j4_0", 25.0, 0.0, 0.0, 0.0, 17.7),
            ("rom_j2_neg65_j3_115_j4_neg100", -65.0, 115.0, -100.0, 0.0, 17.7),
            ("rom_j2_neg35_j3_neg115_j4_100", -35.0, -115.0, 100.0, 0.0, 17.7),
            ("rom_work_vert_wrist", -45.0, 90.0, 45.0, 0.0, 17.7),
            ("rom_j4_neg100_q5_90_open", -65.0, 115.0, -100.0, 90.0, 34.5),
            ("rom_j4_neg100_q5_180_open", -65.0, 115.0, -100.0, 180.0, 34.5),
            ("rom_j4_pos100_q5_90_open", -110.0, 115.0, 100.0, 90.0, 34.5),
            ("rom_j4_pos100_q5_180_open", -110.0, 115.0, 100.0, 180.0, 34.5),
        ]
        rom_pairs_total = 0
        rom_clashes: dict[str, Any] = {}
        for pname, q2d, q3d, q4d, q5d, ho in sweep_poses:
            w_pose = wrist if ho == 17.7 else CAD._build_wrist_gripper_local(jaw_half_open_mm=ho)
            p_items = CAD._place_robot(base, turret, upper, fore, w_pose, q2_deg=q2d, q3_deg=q3d, q4_deg=q4d, q5_deg=q5d)
            cl: dict[str, float] = {}
            for i in range(len(p_items)):
                gi, ki, si = p_items[i]
                for j in range(i + 1, len(p_items)):
                    gj, kj, sj = p_items[j]
                    if gi == gj:
                        continue
                    rom_pairs_total += 1
                    v = CAD._inter_mm3(si, sj)
                    if v >= 1e-3:
                        cl[f"{gi}.{ki}_vs_{gj}.{kj}_mm3"] = v
            if cl:
                rom_clashes[pname] = cl

        # Exact min 3D Euclidean clearance between A01 j3_elbow_belt_guard and fore.f_shell_hi at q3 = -115 deg
        tf_neg115 = bd.Location((A01_L1_MM, 0.0, 0.0)) * bd.Rot(0, -115.0, 0)
        f_hi_neg115 = tf_neg115 * fore["f_shell_hi"]
        f_lo_pos115 = (bd.Location((A01_L1_MM, 0.0, 0.0)) * bd.Rot(0, 115.0, 0)) * fore["f_shell_lo"]
        min_clear_guard_f_hi_neg115 = round(float(upper["j3_elbow_belt_guard"].distance(f_hi_neg115)), 4)
        min_clear_guard_f_lo_pos115 = round(float(upper["j3_elbow_belt_guard"].distance(f_lo_pos115)), 4)

        # Also check ISO 13050 short/long belt extreme solids inside BOTH A01 elbow guard AND A01 base guard
        corner_clashes: dict[str, float] = {}
        for cname, zc, cc in (
            ("short_389p5_long_cd_143p05", zi_e_hi, A01_L1_MM + CD_TOL_MM),
            ("nom_390p0_nom_cd_143p00", zi_e_nom, A01_L1_MM),
            ("long_390p5_short_cd_142p95", zi_e_lo, A01_L1_MM - CD_TOL_MM),
        ):
            b_c = _exact_deflected_belt_solid_xz(
                cc, A01_R_J3_COAX_28T_MM, A01_R_J3_ELBOW_40T_MM, xi_e, zc, A01_ELBOW_IDLER_R_MM, -15.5, -0.5, thick=2.4
            )
            r_c = CAD._cyl_y(-15.5, -0.5, A01_ELBOW_IDLER_R_MM, x=xi_e, z=zc)
            corner_clashes[cname] = round(
                CAD._inter_mm3(b_c, upper["j3_elbow_belt_guard"]) + CAD._inter_mm3(r_c, upper["j3_elbow_belt_guard"]), 4
            )

        base_corner_clashes: dict[str, float] = {}
        base_corner_min_clear_mm: dict[str, float] = {}
        zi_b_lo, zi_b_hi = belt_info["j3_base_belt_18t_48t"]["idler_local_z_wc_range_mm"]
        for cname, zc, cc, (ixc, izc) in (
            ("short_371p5_long_cd", zi_b_hi, c_base + CD_TOL_MM, (ix_b_hi, iz_b_hi)),
            ("nom_372p0_nom_cd", zi_b, c_base, (ix_b, iz_b)),
            ("long_372p5_short_cd", zi_b_lo, c_base - CD_TOL_MM, (ix_b_lo, iz_b_lo)),
        ):
            b_loc = _exact_deflected_belt_solid_xz(
                cc, A01_R_J3_PINION_18T_MM, A01_R_J3_IN_48T_MM, xi_b, zc, A01_BASE_IDLER_R_MM, 95.5, 104.5, thick=2.4
            )
            b_tur = bd.Location((CAD.J23_X_OFF, 0.0, CAD.J23_Z_MM)) * bd.Rot(0, -ang_base_deg, 0) * bd.Rot(180.0, 0.0, 0.0) * b_loc
            id_tur = (
                CAD._cyl_y(-104.5, -95.5, A01_BASE_IDLER_R_MM, x=ixc, z=izc)
                + CAD._cyl_y(-108.8, -95.5, 3.5, x=ixc, z=izc)
                + bd.Location((0.5 * (ixc + stem_x), -107.0, izc)) * bd.Box(abs(stem_x - ixc) + 5.0, 3.6, 7.0)
                + bd.Location((stem_x, -107.0, 0.5 * (59.2 + izc))) * bd.Box(5.0, 3.6, izc - 59.2)
            )
            clash_v = (
                CAD._inter_mm3(b_tur, turret["j3_belt_guard"])
                + CAD._inter_mm3(id_tur, turret["j3_belt_guard"])
                + CAD._inter_mm3(b_tur, turret["dome_lid_pos"])
                + CAD._inter_mm3(id_tur, turret["dome_lid_pos"])
                + CAD._inter_mm3(b_tur, id_tur)
            )
            base_corner_clashes[cname] = round(clash_v, 4)
            base_corner_min_clear_mm[cname] = round(
                min(
                    float(b_tur.distance(turret["j3_belt_guard"])),
                    float(id_tur.distance(turret["j3_belt_guard"])),
                ),
                4,
            )
    finally:
        CAD.L1_MM, CAD.L2_MM = prev_l1, prev_l2

    # 6. Compute exact OCCT B-Rep link inertial properties for MuJoCo 4.2.0
    base_d = {
        "base_plate": CAD.RHO_6061, "base_shell": CAD.RHO_6061, "brg_housing": CAD.RHO_6061,
        "brg_lower": CAD.RHO_STEEL * 0.78, "brg_upper": CAD.RHO_STEEL * 0.78,
        "j1_motor": CAD.RHO_MOTOR_EFF, "j1_cradle": CAD.RHO_6061,
        "j1_bevel_in": CAD.RHO_STEEL, "j1_bevel_out": CAD.RHO_STEEL, "j1_vert_shaft": CAD.RHO_STEEL,
        "j1_vert_brg_tower": CAD.RHO_6061, "j1_spur_18t": CAD.RHO_STEEL,
    }
    turret_d = {
        "spindle": CAD.RHO_6061, "j1_spur_66t": CAD.RHO_STEEL, "turret_deck": CAD.RHO_6061,
        "dome_pos_x": CAD.RHO_6061, "dome_neg_x": CAD.RHO_6061, "port_cover_j2": CAD.RHO_6061, "port_cover_j3": CAD.RHO_6061,
        "dome_lid_pos": CAD.RHO_6061, "dome_lid_neg": CAD.RHO_6061,
        "j2_enc": CAD.RHO_PCABS, "j2_brake": CAD.RHO_STEEL * 0.72, "j2_motor": CAD.RHO_MOTOR_EFF, "j2_gb": CAD.RHO_STEEL * 0.62, "j2_pinion": CAD.RHO_STEEL,
        "j3_enc": CAD.RHO_PCABS, "j3_brake": CAD.RHO_STEEL * 0.72, "j3_motor": CAD.RHO_MOTOR_EFF, "j3_gb": CAD.RHO_STEEL * 0.62, "j3_pinion": CAD.RHO_STEEL,
        "cradle_j2": CAD.RHO_6061, "strap_j2": CAD.RHO_6061, "cradle_j3": CAD.RHO_6061, "strap_j3": CAD.RHO_6061,
        "j2_outboard_stanchion": CAD.RHO_6061, "j3_outboard_stanchion": CAD.RHO_6061, "cooling_fan": CAD.RHO_PCABS, "fan_shroud": CAD.RHO_6061,
        "cheek_pos": CAD.RHO_6061, "cheek_neg": CAD.RHO_6061, "j2_axle": CAD.RHO_STEEL, "j2_out_enc": CAD.RHO_PCABS,
        "j2_base_belt": CAD.RHO_BELT, "j3_base_belt": CAD.RHO_BELT,
        "j2_idler": CAD.RHO_STEEL, "j3_base_idler": CAD.RHO_STEEL, "j2_belt_guard": CAD.RHO_PCABS, "j3_belt_guard": CAD.RHO_PCABS,
    }
    upper_d = {
        "j2_pulley_72t": CAD.RHO_6061, "j3_in_48t": CAD.RHO_6061, "j3_coax_28t": CAD.RHO_6061,
        "j3_coax_brg_6804": CAD.RHO_STEEL * 0.78, "j2_hub_sleeve": CAD.RHO_6061, "j3_coax_sleeve": CAD.RHO_6061,
        "u_spine_pos": CAD.RHO_6061, "u_spine_neg": CAD.RHO_6061, "u_cross_tie": CAD.RHO_6061,
        "j3_upper_belt": CAD.RHO_BELT, "j3_elbow_idler": CAD.RHO_STEEL, "j3_elbow_belt_guard": CAD.RHO_PCABS,
        "u_shell_hi": CAD.RHO_PCABS, "u_shell_lo": CAD.RHO_PCABS,
    }
    fore_d = {
        "j3_axle": CAD.RHO_STEEL, "j3_out_enc": CAD.RHO_PCABS, "j3_pulley_40t": CAD.RHO_6061,
        "f_spine_pos": CAD.RHO_6061, "f_spine_neg": CAD.RHO_6061, "f_cross_tie": CAD.RHO_6061,
        "j4_motor": CAD.RHO_MOTOR_EFF, "j4_thermal_saddle": CAD.RHO_6061,
        "j4_bevel_pinion": CAD.RHO_STEEL, "j4_bevel_guard": CAD.RHO_PCABS, "f_shell_hi": CAD.RHO_PCABS, "f_shell_lo": CAD.RHO_PCABS,
    }
    wrist_d = {
        "j4_axle": CAD.RHO_STEEL, "j4_bevel_crown": CAD.RHO_STEEL, "j4_yoke_pos": CAD.RHO_6061, "j4_yoke_neg": CAD.RHO_6061,
        "wrist_collar": CAD.RHO_6061, "j5_motor": CAD.RHO_MOTOR_EFF, "wrist_flange": CAD.RHO_6061,
        "j6_gear_base": CAD.RHO_6061, "grip_body_rear": CAD.RHO_POM, "grip_body_front": CAD.RHO_POM,
        "j6_motor_sleeve": CAD.RHO_6061, "j6_motor_endcap": CAD.RHO_6061, "j6_bevel_cap": CAD.RHO_PCABS,
        "j6_motor": CAD.RHO_MOTOR_EFF, "j6_bevel_in": CAD.RHO_STEEL,
        "j6_input_pinion": CAD.RHO_STEEL, "j6_transfer_gear": CAD.RHO_STEEL, "j6_rack_pinion": CAD.RHO_STEEL,
        "rack_r": CAD.RHO_6061, "rack_l": CAD.RHO_6061, "blade_r": CAD.RHO_6061, "blade_l": CAD.RHO_6061,
        "pad_r": CAD.RHO_G11_FTO, "pad_l": CAD.RHO_G11_FTO,
    }

    ip = {
        "base": CAD._mass_com_inertia(base, base_d),
        "turret": CAD._mass_com_inertia(turret, turret_d),
        "upper": CAD._mass_com_inertia(upper, upper_d),
        "fore": CAD._mass_com_inertia(fore, fore_d),
        "wrist": CAD._mass_com_inertia(wrist, wrist_d),
    }
    ip["total_robot_kg"] = round(sum(ip[k]["mass_kg"] for k in ("base", "turret", "upper", "fore", "wrist")), 4)

    # Exact per-subassembly wrist inertias (identical to C-Rev2.11!)
    wrist_closed = CAD._build_wrist_gripper_local(jaw_half_open_mm=0.0)
    w_pitch_keys = ("j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor")
    w_jaw_r_keys = ("rack_r", "blade_r", "pad_r")
    w_jaw_l_keys = ("rack_l", "blade_l", "pad_l")
    w_roll_keys = tuple(k for k in wrist_closed if k not in set(w_pitch_keys) | set(w_jaw_r_keys) | set(w_jaw_l_keys))
    ip_w_pitch = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_pitch_keys}, wrist_d)
    ip_w_roll = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_roll_keys}, wrist_d)
    ip_w_jr = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_jaw_r_keys}, wrist_d)
    ip_w_jl = CAD._mass_com_inertia({k: wrist_closed[k] for k in w_jaw_l_keys}, wrist_d)
    ws = {
        "wrist_link": ip_w_pitch,
        "roll_link": {
            "mass_kg": ip_w_roll["mass_kg"],
            "com_rel_roll_mm": [round(ip_w_roll["com_mm"][0] - CAD.L_WRIST_MM, 2), ip_w_roll["com_mm"][1], ip_w_roll["com_mm"][2]],
            "diaginertia_kgm2": ip_w_roll["diaginertia_kgm2"],
        },
        "jaw_r": {
            "mass_kg": ip_w_jr["mass_kg"],
            "com_rel_roll_closed_mm": [round(ip_w_jr["com_mm"][0] - CAD.L_WRIST_MM, 2), ip_w_jr["com_mm"][1], ip_w_jr["com_mm"][2]],
            "diaginertia_kgm2": ip_w_jr["diaginertia_kgm2"],
        },
        "jaw_l": {
            "mass_kg": ip_w_jl["mass_kg"],
            "com_rel_roll_closed_mm": [round(ip_w_jl["com_mm"][0] - CAD.L_WRIST_MM, 2), ip_w_jl["com_mm"][1], ip_w_jl["com_mm"][2]],
            "diaginertia_kgm2": ip_w_jl["diaginertia_kgm2"],
        },
    }

    # Check single-manifold count across all 99 solids
    non_single = []
    for gname, gdict in (("base", base), ("turret", turret), ("upper", upper), ("fore", fore), ("wrist", wrist)):
        for k, s in gdict.items():
            if len(s.solids()) != 1:
                non_single.append(f"{gname}.{k}({len(s.solids())})")

    # Forearm Vierendeel lateral bending gain with f_cross_tie at X=68 mm ahead of j4_thermal_saddle (X=113..161)
    # Longest unbraced spine segment on L2=198 mm: max(60.0 [0..60], 37.0 [76..113], 37.0 [161..198]) = 60.0 mm
    unbraced_max_a01_mm = max(68.0 - 8.0, (94.0 + dx2 - 24.0) - (68.0 + 8.0), A01_L2_MM - (94.0 + dx2 + 24.0))
    # Compared against unbraced proximal span without f_cross_tie (0..113 mm = 113 mm)
    unbraced_without_tie_mm = 94.0 + dx2 - 24.0
    vierendeel_stiffness_gain = (unbraced_without_tie_mm / unbraced_max_a01_mm) ** 3

    a01_cad_dict = {
        "concept": "Stage-2B Candidate A01 (L1=143.0/L2=198.0, c=28/40=0.70, b3=18/48, J1=18/66, 390-3MGT-15)",
        "solid_count": len(base) + len(turret) + len(upper) + len(fore) + len(wrist),
        "kinematics_mm": {"L1_mm": A01_L1_MM, "L2_mm": A01_L2_MM, "L_wrist_mm": CAD.L_WRIST_MM, "J2_Z_mm": CAD.J2_Z_MM},
        "link_inertial_properties": ip,
        "wrist_subassembly_inertial_properties": ws,
    }
    cad_audit = {
        "solid_count": a01_cad_dict["solid_count"],
        "all_single_manifold": len(non_single) == 0,
        "non_single_manifold_parts": non_single,
        "total_robot_kg": ip["total_robot_kg"],
        "zero_pose_pairs_checked": n_pairs_zero,
        "zero_pose_clashes_mm3": clashes_zero,
        "rom_9pose_pairs_checked": rom_pairs_total,
        "rom_9pose_clashes_mm3": rom_clashes,
        "iso13050_elbow_corner_clashes_mm3": corner_clashes,
        "iso13050_base_corner_clashes_mm3": base_corner_clashes,
        "iso13050_base_corner_min_guard_clear_mm": base_corner_min_clear_mm,
        "j3_belt_guard_actual_max_r_mm": guard_max_r_mm,
        "j3_belt_guard_inner_cavity_max_r_mm": guard_inner_max_r_mm,
        "j3_belt_guard_min_rim_corner_wall_mm": round(guard_max_r_mm - guard_inner_max_r_mm, 2),
        "all_poses_interference_free": bool(
            len(clashes_zero) == 0
            and len(rom_clashes) == 0
            and all(v == 0.0 for v in corner_clashes.values())
            and all(v == 0.0 for v in base_corner_clashes.values())
        ),
        "min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm": min_clear_guard_f_hi_neg115,
        "min_3d_clear_elbow_guard_to_f_shell_lo_q3_pos115_mm": min_clear_guard_f_lo_pos115,
        "clears_stock_f_sh_x0_50p5mm_without_trim": bool(min_clear_guard_f_hi_neg115 > 0.40),
        "forearm_f_cross_tie_x_mm": 68.0,
        "forearm_max_unbraced_spine_span_mm": round(unbraced_max_a01_mm, 1),
        "forearm_vierendeel_stiffness_gain_x": round(vierendeel_stiffness_gain, 2),
        "link_masses_kg": {k: ip[k]["mass_kg"] for k in ("base", "turret", "upper", "fore", "wrist")},
    }
    return a01_cad_dict, cad_audit


def _run_a01_mujoco_audit(a01_cad: dict[str, Any]) -> dict[str, Any]:
    """Run live MuJoCo 4.2.0 6-pose coupled dynamics + zero-weld 3-task rollout on exact A01 OCCT inertias."""
    ia_j3_a01 = (A01_N_J3 ** 2) * 3.2e-5  # 0.104490 kg*m^2
    eta_j3 = 0.82 * (0.95 ** 2)
    hot_fac = 0.88 * math.sqrt(90.0 / 130.0)
    j3_cont_hot_a01 = 0.15 * A01_N_J3 * eta_j3 * hot_fac
    swb_j3_hold_a01 = 0.25 * A01_N_J3 * 0.80

    prev_c, prev_ia3 = PHYS.COAX_C, PHYS.IA_J3
    prev_l1, prev_l2 = CAD.L1_MM, CAD.L2_MM
    PHYS.COAX_C, PHYS.IA_J3 = A01_COAX_C, ia_j3_a01
    CAD.L1_MM, CAD.L2_MM = A01_L1_MM, A01_L2_MM
    try:
        # 1. 6-pose coupled static + 3D-eigenvalue H3 audit (with 500 g payload attached)
        xml_pay = PHYS._build_xml(a01_cad, with_tasks=False, with_static_payload=True)
        mp = mujoco.MjModel.from_xml_string(xml_pay)
        dp = mujoco.MjData(mp)
        h3_poses = {
            "outstretched_q0": PHYS._eval_pose_h3_and_torques(mp, dp, (0.0, 0.0, 0.0)),
            "vertical_wrist_reach": PHYS._eval_pose_h3_and_torques(mp, dp, (0.0, 0.0, 90.0)),
            "folded_mid_workspace": PHYS._eval_pose_h3_and_torques(mp, dp, (-45.0, 90.0, 45.0)),
            "folded_back_max_coupling": PHYS._eval_pose_h3_and_torques(mp, dp, (-65.0, 115.0, 40.0)),
            "folded_neg_elbow": PHYS._eval_pose_h3_and_torques(mp, dp, (0.0, -115.0, 0.0)),
            "folded_neg_elbow_wrist": PHYS._eval_pose_h3_and_torques(mp, dp, (25.0, -115.0, -90.0)),
        }

        max_t2 = max(v["tau_j2_drive_coupled_nm"] for v in h3_poses.values())
        max_t3 = max(v["tau_j3_drive_nm"] for v in h3_poses.values())
        max_t4 = max(v["tau_j4_nm"] for v in h3_poses.values())
        m11_500g = h3_poses["outstretched_q0"]["m11_with_500g_kgm2"]
        tau_j1_1s = m11_500g * (1.5 * 4.0 * math.pi * 0.5)
        tau_j1_1p10s = tau_j1_1s / (1.10 ** 2)
        tau_j1_2p80s_cubic = tau_j1_1s / (2.80 ** 2)
        tau_j1_3p50s_quintic = (m11_500g * (10.0 / math.sqrt(3.0)) * (0.5 * math.pi) / (3.50 ** 2))

        max_h3_hand = max(v["h3_hand_3d_reduced_0p40mps_n"] for v in h3_poses.values())
        max_h3_unred = max(
            max(v["h3_lat_0p40mps_n"], v["h3_sag_0p40mps_n"])
            for v in h3_poses.values()
            if not v["near_j1_axis_singularity"]
        )
        max_h3_pinch = max(v["h3_pinch_z_0p15mps_n"] for v in h3_poses.values())
        max_h3_head = max(v["h3_head_3d_worst_0p15mps_n"] for v in h3_poses.values())

        # Belt steady working forces & FoS
        j2_belt_n = max_t2 / (A01_R_J2_72T_MM * 1e-3)
        j3_el_belt_n = max_t3 / (A01_R_J3_ELBOW_40T_MM * 1e-3)
        j3_base_belt_n = (max_t3 / (40.0 / 28.0)) / (A01_R_J3_IN_48T_MM * 1e-3)
        j2_fos = PHYS.GT3_9MM_WORK_N / j2_belt_n
        j3_base_fos = PHYS.GT3_9MM_WORK_N / j3_base_belt_n
        j3_el_fos = PHYS.GT3_15MM_WORK_N / j3_el_belt_n

        # Static anti-tip margins (free bodies excluded)
        xml_un = PHYS._build_xml(a01_cad, with_tasks=False, with_static_payload=False)
        mu_m = mujoco.MjModel.from_xml_string(xml_un)
        du_m = mujoco.MjData(mu_m)
        du_m.qpos[:] = 0.0
        mujoco.mj_forward(mu_m, du_m)
        tcp_id = mujoco.mj_name2id(mu_m, mujoco.mjtObj.mjOBJ_SITE, "pad_tcp")
        tcp_pos = du_m.site_xpos[tcp_id].copy()
        rb = list(range(1, mu_m.nbody))
        m_rob = sum(float(mu_m.body_mass[i]) for i in rb)
        com_x_0g = sum(float(mu_m.body_mass[i]) * float(du_m.xipos[i, 0]) for i in rb) / m_rob
        com_x_500g = (
            sum(float(mu_m.body_mass[i]) * float(du_m.xipos[i, 0]) for i in rb)
            + PHYS.PAYLOAD_KG * float(tcp_pos[0])
        ) / (m_rob + PHYS.PAYLOAD_KG)
        tip_0g_mm = (CAD.BASE_R_BOT * 1e-3 - com_x_0g) * 1000.0
        tip_500g_mm = (CAD.BASE_R_BOT * 1e-3 - com_x_500g) * 1000.0

        # Wegiel Royal 30 far-corner a8 (r = 413.55 mm, z = 0.032 m, 40-deg outward wrist tilt per wegiel30_parity.py)
        a8_r_m = 0.41355
        a8_pitch_rad = math.pi / 2.0 - math.radians(40.0)
        q_a8 = PHYS._solve_ik(np.array([a8_r_m, 0.0, 0.032]), a8_pitch_rad, 0.0)
        du_m.qpos[:5] = q_a8
        mujoco.mj_forward(mu_m, du_m)
        a8_tcp = du_m.site_xpos[tcp_id].copy()
        a8_err_mm = float(np.linalg.norm(a8_tcp - np.array([a8_r_m, 0.0, 0.032]))) * 1000.0
        a8_t2_ser = float(du_m.qfrc_bias[1])
        a8_t3_ser = float(du_m.qfrc_bias[2])
        a8_t2_drv = abs(a8_t2_ser - A01_COAX_C * a8_t3_ser)
        a8_t3_drv = abs(a8_t3_ser)

        # Full 64/64 Wegiel Royal 30 board grasp (z=0.032 m) + transit (z=0.115 m) IK/FK sweep (closes P2-4)
        # Board at wood_near = 145 mm, border = 27.5 mm -> first rank center X = 172.5 + 15.05 = 187.55 mm,
        # 8x8 grid pitch = 30.10 mm, Y in [-105.35..+105.35 mm], allowed wrist tilt in [0..40 deg].
        sq_grasp_pass = 0
        sq_transit_pass = 0
        sq_min_joint_margin_deg = 999.0
        for row in range(8):
            sx = (187.55 + row * 30.10) * 1e-3
            for col in range(8):
                sy = (-105.35 + col * 30.10) * 1e-3
                for mode, sz in (("grasp", 0.032), ("transit", 0.115)):
                    ok_sq = False
                    for tilt_deg in (0.0, 15.0, 28.0, 40.0):
                        q_try = PHYS._solve_ik(np.array([sx, sy, sz]), math.pi / 2.0 - math.radians(tilt_deg), 0.0)
                        if not (-1.92 <= q_try[1] <= 0.44 and -2.01 <= q_try[2] <= 2.01 and -1.75 <= q_try[3] <= 1.75):
                            continue
                        du_m.qpos[:5] = q_try
                        mujoco.mj_forward(mu_m, du_m)
                        err_mm = float(np.linalg.norm(du_m.site_xpos[tcp_id] - np.array([sx, sy, sz]))) * 1000.0
                        if err_mm < 0.5:
                            ok_sq = True
                            m_deg = min(
                                math.degrees(q_try[1] - (-1.92)),
                                math.degrees(0.44 - q_try[1]),
                                math.degrees(q_try[2] - (-2.01)),
                                math.degrees(2.01 - q_try[2]),
                                math.degrees(q_try[3] - (-1.75)),
                                math.degrees(1.75 - q_try[3]),
                            )
                            sq_min_joint_margin_deg = min(sq_min_joint_margin_deg, m_deg)
                            break
                    if ok_sq:
                        if mode == "grasp":
                            sq_grasp_pass += 1
                        else:
                            sq_transit_pass += 1

        # 2. Live zero-weld 3-task manipulation rollout (cube, pin, 500 g lift)
        xml_task = PHYS._build_xml(a01_cad, with_tasks=True, with_static_payload=False)
        mt = mujoco.MjModel.from_xml_string(xml_task)
        dt = mujoco.MjData(mt)
        q_home = np.array([0.0, -0.88, 1.32, 0.72, 0.0], dtype=float)
        dt.qpos[:5] = q_home
        dt.ctrl[0] = q_home[0]
        dt.ctrl[1] = q_home[1]
        dt.ctrl[2] = A01_COAX_C * q_home[1] + q_home[2]
        dt.ctrl[3] = q_home[3]
        dt.ctrl[4] = q_home[4]
        dt.qpos[5] = 0.026
        dt.qpos[6] = 0.026
        dt.ctrl[5] = 0.026
        mujoco.mj_forward(mt, dt)

        cube_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "brass_cube")
        pin_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "brass_pin")
        pay_bid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_BODY, "payload_500g")
        floor_gid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        base_gid = mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, "base_col")
        arm_link_gids = {
            mujoco.mj_name2id(mt, mujoco.mjtObj.mjOBJ_GEOM, g)
            for g in ("base_col", "dome_col", "upper_col", "fore_col", "wrist_col", "grip_col", "grip_rear_col", "grip_motor_col")
        }

        weld_steps = 0
        arm_illegal_hits = 0
        q_cur = q_home.copy()
        g_cur = 0.026

        def _seg(q_tgt: np.ndarray, g_tgt: float, secs: float) -> None:
            nonlocal q_cur, g_cur, weld_steps, arm_illegal_hits
            n = max(1, int(round(secs / mt.opt.timestep)))
            q0, g0 = q_cur.copy(), g_cur
            for i in range(n):
                u = (i + 1) / n
                sm = u * u * (3.0 - 2.0 * u)
                qc = q0 * (1.0 - sm) + q_tgt * sm
                gc = g0 * (1.0 - sm) + g_tgt * sm
                dt.ctrl[0] = qc[0]
                dt.ctrl[1] = qc[1]
                dt.ctrl[2] = A01_COAX_C * qc[1] + qc[2]
                dt.ctrl[3] = qc[3]
                dt.ctrl[4] = qc[4]
                dt.ctrl[5] = gc
                mujoco.mj_step(mt, dt)
                if mt.neq > 0 and int(np.sum(dt.eq_active[mt.eq_type == mujoco.mjtEq.mjEQ_WELD])) > 0:
                    weld_steps += 1
                for ci in range(dt.ncon):
                    pair = {int(dt.contact[ci].geom1), int(dt.contact[ci].geom2)}
                    if (pair & arm_link_gids) and not (pair <= {floor_gid, base_gid}):
                        arm_illegal_hits += 1
            q_cur, g_cur = q_tgt.copy(), g_tgt

        pitch_down = math.pi / 2.0
        for p_a, p_g, p_sh, p_s, g_open, g_grasp, q5_drop in (
            (np.array([0.225, -0.125, 0.125]), np.array([0.225, -0.125, 0.024]), np.array([0.235, -0.045, 0.125]), np.array([0.235, -0.045, 0.058]), 0.028, 0.013, 0.0),
            (np.array([0.215, 0.140, 0.125]), np.array([0.215, 0.140, 0.034]), np.array([0.235, 0.065, 0.125]), np.array([0.235, 0.065, 0.055]), 0.020, 0.005, math.pi / 2.0),
        ):
            _seg(PHYS._solve_ik(p_a, pitch_down, 0.0), g_open, 0.85)
            _seg(PHYS._solve_ik(p_g, pitch_down, 0.0), g_open, 0.60)
            _seg(PHYS._solve_ik(p_g, pitch_down, 0.0), g_grasp, 0.45)
            _seg(PHYS._solve_ik(p_a, pitch_down, 0.0), g_grasp, 0.65)
            _seg(PHYS._solve_ik(p_sh, pitch_down, q5_drop), g_grasp, 0.80)
            _seg(PHYS._solve_ik(p_s, pitch_down, q5_drop), g_grasp, 0.60)
            _seg(PHYS._solve_ik(p_s, pitch_down, q5_drop), g_open, 0.40)
            _seg(PHYS._solve_ik(p_sh, pitch_down, q5_drop), g_open, 0.55)

        q_500h = PHYS._solve_ik(np.array([0.185, 0.005, 0.130]), pitch_down, math.pi)
        q_500g = PHYS._solve_ik(np.array([0.185, 0.005, 0.027]), pitch_down, math.pi)
        q_500l = PHYS._solve_ik(np.array([0.185, 0.005, 0.105]), pitch_down, math.pi)
        _seg(q_500h, 0.032, 0.80)
        _seg(q_500g, 0.032, 0.60)
        _seg(q_500g, 0.015, 0.50)
        _seg(q_500l, 0.015, 0.90)
        _seg(q_500l, 0.015, 0.70)
        pay_peak_z_mm = float(dt.xpos[pay_bid, 2]) * 1000.0
        _seg(q_500g, 0.015, 0.70)
        _seg(q_500g, 0.032, 0.40)
        _seg(q_500h, 0.032, 0.55)
        for _ in range(400):
            mujoco.mj_step(mt, dt)

        c_end = dt.xpos[cube_bid].copy()
        p_end = dt.xpos[pin_bid].copy()
        cube_xy_err = float(np.linalg.norm(c_end[:2] - np.array([0.235, -0.045]))) * 1000.0
        pin_xy_err = float(np.linalg.norm(p_end[:2] - np.array([0.235, 0.065]))) * 1000.0
        cube_ok = bool(cube_xy_err < 10.0 and float(c_end[2]) > 0.045)
        pin_ok = bool(pin_xy_err < 12.0 and float(p_end[2]) < 0.055)
        pay_ok = bool(pay_peak_z_mm > 80.0)
    finally:
        PHYS.COAX_C, PHYS.IA_J3 = prev_c, prev_ia3
        CAD.L1_MM, CAD.L2_MM = prev_l1, prev_l2

    # Dome I^2*R heat screening anchored linearly to C-Rev2.10 (28.5 W) & C-Rev2.11 (34.3 W)
    p210 = json.loads(PHYS_210_JSON.read_text(encoding="utf-8"))["static_and_safety_audit"]
    p211 = json.loads(PHYS_211_JSON.read_text(encoding="utf-8"))["static_and_safety_audit"]
    s210 = (p210["worst_case_j2_coupled_drive_500g_nm"] / PHYS.J2_CONT_HOT_65C_AMB_NM) ** 2 + (
        p210["worst_case_j3_drive_500g_nm"] / PHYS.J3_CONT_HOT_65C_AMB_NM
    ) ** 2
    s211 = (p211["worst_case_j2_coupled_drive_500g_nm"] / PHYS.J2_CONT_HOT_65C_AMB_NM) ** 2 + (
        p211["worst_case_j3_drive_500g_nm"] / PHYS.J3_CONT_HOT_65C_AMB_NM
    ) ** 2
    slope_w = (34.3 - 28.5) / (s211 - s210)
    base_w = 28.5 - slope_w * s210
    s_a01 = (max_t2 / PHYS.J2_CONT_HOT_65C_AMB_NM) ** 2 + (max_t3 / j3_cont_hot_a01) ** 2
    dome_heat_a01_w = base_w + slope_w * s_a01

    return {
        "engine": f"MuJoCo {mujoco.__version__}",
        "coaxial_coupling_c": round(A01_COAX_C, 4),
        "n_j2_total": A01_N_J2,
        "n_j3_total": round(A01_N_J3, 4),
        "full_reach_mm": round(float(tcp_pos[0]) * 1000.0, 1),
        "worst_case_j2_coupled_drive_500g_nm": round(max_t2, 3),
        "j2_cont_hot_65c_amb_nm": PHYS.J2_CONT_HOT_65C_AMB_NM,
        "j2_hot_utilization_pct": round(100.0 * max_t2 / PHYS.J2_CONT_HOT_65C_AMB_NM, 1),
        "worst_case_j3_drive_500g_nm": round(max_t3, 3),
        "j3_cont_hot_65c_amb_nm": round(j3_cont_hot_a01, 3),
        "j3_hot_utilization_pct": round(100.0 * max_t3 / j3_cont_hot_a01, 1),
        "worst_case_j4_500g_nm": round(max_t4, 3),
        "j4_hot_utilization_pct": round(100.0 * max_t4 / PHYS.J4_CONT_HOT_NM, 1),
        "swb01_j2_hold_nm": PHYS.SWB01_REAR_HOLD_J2_NM,
        "swb01_j2_fos": round(PHYS.SWB01_REAR_HOLD_J2_NM / max_t2, 2),
        "swb01_j3_hold_nm": round(swb_j3_hold_a01, 2),
        "swb01_j3_fos": round(swb_j3_hold_a01 / max_t3, 2),
        "belt_working_fos": {
            "j2_9mm_static_n": round(j2_belt_n, 1),
            "j2_9mm_fos": round(j2_fos, 2),
            "j3_base_9mm_static_n": round(j3_base_belt_n, 1),
            "j3_base_9mm_fos": round(j3_base_fos, 2),
            "j3_elbow_15mm_static_n": round(j3_el_belt_n, 1),
            "j3_elbow_15mm_fos": round(j3_el_fos, 2),
            "min_belt_fos": round(min(j2_fos, j3_base_fos, j3_el_fos), 2),
        },
        "dome_heat_i2r_screening_w": round(dome_heat_a01_w, 1),
        "dome_heat_savings_vs_rev211_w": round(34.3 - dome_heat_a01_w, 1),
        "m11_j1_500g_kgm2": m11_500g,
        "tau_j1_1p00s_nm": round(tau_j1_1s, 3),
        "tau_j1_1p10s_nm": round(tau_j1_1p10s, 3),
        "tau_j1_2p80s_cubic_sls_nm": round(tau_j1_2p80s_cubic, 3),
        "tau_j1_3p50s_quintic_sls_nm": round(tau_j1_3p50s_quintic, 3),
        "h3_hand_3d_reduced_0p40mps_n": max_h3_hand,
        "h3_nonsingular_unreduced_0p40mps_n": max_h3_unred,
        "h3_pinch_z_0p15mps_n": max_h3_pinch,
        "h3_head_3d_0p15mps_n": max_h3_head,
        "h3_pass_all_zones": bool(
            max_h3_hand <= PHYS.H3_HAND_TRANSIENT_LIMIT_N
            and max_h3_unred <= PHYS.H3_HAND_TRANSIENT_LIMIT_N
            and max_h3_pinch <= PHYS.H3_HAND_PINCH_LIMIT_N
            and max_h3_head <= PHYS.H3_HEAD_LIMIT_N
        ),
        "tip_margin_static_0g_mm": round(tip_0g_mm, 2),
        "tip_margin_static_500g_mm": round(tip_500g_mm, 2),
        "wegiel30_64sq_sweep": {
            "grasp_pass_count": sq_grasp_pass,
            "transit_pass_count": sq_transit_pass,
            "total_squares": 64,
            "min_joint_limit_margin_deg": round(sq_min_joint_margin_deg, 2),
            "all_64_grasp_and_transit_pass": bool(sq_grasp_pass == 64 and sq_transit_pass == 64),
        },
        "wegiel30_a8_reach_check": {
            "a8_radius_mm": 413.55,
            "ik_err_mm": round(a8_err_mm, 3),
            "q_deg": [round(math.degrees(v), 2) for v in q_a8],
            "j2_static_0g_nm": round(a8_t2_drv, 3),
            "j2_static_0g_hot_pct": round(100.0 * a8_t2_drv / PHYS.J2_CONT_HOT_65C_AMB_NM, 1),
            "j3_static_0g_nm": round(a8_t3_drv, 3),
            "j3_static_0g_hot_pct": round(100.0 * a8_t3_drv / j3_cont_hot_a01, 1),
            "reachable_inside_joint_limits": bool(
                a8_err_mm < 1.0 and -1.92 <= q_a8[1] <= 0.44 and -2.01 <= q_a8[2] <= 2.01 and -1.75 <= q_a8[3] <= 1.75
            ),
        },
        "zero_weld_3task_rollout": {
            "mjEQ_WELD_active": weld_steps,
            "arm_illegal_contact_steps": arm_illegal_hits,
            "task1_cube_pass": cube_ok,
            "task1_cube_xy_err_mm": round(cube_xy_err, 2),
            "task2_pin_pass": pin_ok,
            "task2_pin_xy_err_mm": round(pin_xy_err, 2),
            "task3_500g_lift_pass": pay_ok,
            "task3_500g_peak_z_mm": round(pay_peak_z_mm, 2),
            "all_3_tasks_pass": bool(cube_ok and pin_ok and pay_ok and weld_steps == 0 and arm_illegal_hits == 0),
        },
    }


def _plg52_pinion_bore_audit(a01_phys: dict[str, Any]) -> dict[str, Any]:
    """First-principles PLG52 output-shaft bore & keyway feasibility audit (closes P1-1).

    Standard AMETEK Pittman / Dunkermotoren PLG52 output shaft is Ø12.0 mm (R=6.00 mm) with
    DIN 6885 4x1.8 mm keyway (R_key = 7.80 mm); custom stepped Ø10 mm shaft matching
    dome_study.py:409 outboard stanchion (R=5.2 mm bore) has DIN 6885 3x1.4 mm keyway (R_key=6.40 mm).
    3MGT tooth root: R_root = R_pitch - 0.38 (PLD) - 1.22 (groove) = R_pitch - 1.60 mm.
    """
    c_base = math.hypot(CAD.J23_X_OFF, CAD.J2_Z_MM - CAD.J23_Z_MM)
    t3_nm = a01_phys["worst_case_j3_drive_500g_nm"]
    eta_j3 = 0.82 * (0.95 ** 2)
    hot_fac = 0.88 * math.sqrt(90.0 / 130.0)

    pinion_walls = {}
    for z1 in (18, 20, 22, 24):
        rp = z1 * 3.0 / (2.0 * math.pi)
        rr = rp - 1.60
        pinion_walls[f"{z1}T"] = {
            "pitch_dia_mm": round(2.0 * rp, 2),
            "tooth_root_dia_mm": round(2.0 * rr, 2),
            "r_root_mm": round(rr, 2),
            "wall_over_12mm_din6885_keyway_mm": round(rr - 7.80, 2),
            "wall_over_12mm_d_flat_mm": round(rr - 6.00, 2),
            "wall_over_10mm_din6885_keyway_mm": round(rr - 6.40, 2),
            "viable_on_unmodified_12mm_keyed_plg52": bool((rr - 7.80) >= 1.0),
            "viable_on_10mm_keyed_or_12mm_d_flat": bool((rr - 6.40) >= 1.5 and (rr - 6.00) >= 1.5),
        }

    # Drop-in Stage-2B base-stage upgrades preserving A01's 143/198 & c=28/40=0.70 elbow
    variants = {}
    for name, z1, z2, belt_pitch in (
        ("A01_raw_18T_48T", 18, 48, 372),
        ("A01_20T_54T", 20, 54, 384),
        ("A01_22T_58T", 22, 58, 393),
        ("A01_24T_60T", 24, 60, 399),
    ):
        r1 = z1 * 3.0 / (2.0 * math.pi)
        r2 = z2 * 3.0 / (2.0 * math.pi)
        l_open = _open_belt_pitch_mm(c_base, r1, r2)
        l_open_hi = _open_belt_pitch_mm(c_base + CD_TOL_MM, r1, r2)
        n3 = 15.0 * (z2 / z1) * (40.0 / 28.0)
        j3_hot = 0.15 * n3 * eta_j3 * hot_fac
        f_base = (t3_nm / (40.0 / 28.0)) / (r2 * 1e-3)
        variants[name] = {
            "b3_teeth": f"{z1}T/{z2}T",
            "driven_pulley_r_mm": round(r2, 2),
            "stock_belt": f"{belt_pitch}-3MGT-09",
            "iso13050_short_long_cd_slack_mm": round((belt_pitch - ISO13050_TOL_MM) - l_open_hi, 2),
            "n_j3_total": round(n3, 2),
            "j3_hot_pct_at_a01_3p216nm": round(100.0 * t3_nm / j3_hot, 1),
            "swb01_j3_fos": round((0.25 * n3 * 0.80) / t3_nm, 2),
            "j3_base_belt_fos": round(PHYS.GT3_9MM_WORK_N / f_base, 2),
            "plg52_shaft_status": (
                "BLOCKED_ON_STD_12MM_KEYED_PLG52 (keyway cuts -0.81 mm through tooth roots; requires custom OEM integral-pinion or <=8 mm shaft)"
                if z1 == 18
                else (
                    "VIABLE_ON_10MM_KEYED_OR_12MM_D_FLAT (same 20T pinion SKU as J2 & C-Rev2.11; +1.55/+1.95 mm wall)"
                    if z1 == 20
                    else (
                        "VIABLE_ON_UNMODIFIED_12MM_KEYED_PLG52 (+1.10 mm wall over DIN 6885 4x1.8 keyway; still 6.7 mm smaller than J2 72T)"
                        if z1 == 22
                        else "VIABLE_ON_UNMODIFIED_12MM_KEYED_PLG52 (+2.06 mm wall over DIN 6885 4x1.8 keyway)"
                    )
                )
            ),
        }

    return {
        "raw_a01_18t_plg52_shaft_blocked": not pinion_walls["18T"]["viable_on_10mm_keyed_or_12mm_d_flat"],
        "pinion_tooth_root_walls_mm": pinion_walls,
        "base_stage_upgrade_matrix": variants,
        "recommended_g6_resolution": (
            "Do NOT release raw b3=18T/48T on a standard Ø12 mm keyed PLG52 output shaft (keyway breaks "
            "through tooth roots by -0.81 mm). Adopt A01-20T (20T/54T, 384-3MGT-09: matches J2/C-Rev2.11 "
            "20T pinion SKU on stepped Ø10 mm keyed or Ø12 mm D-flat shaft, 68.4%/68.4% J2/J3 balance, "
            "SWB 3.60x, base FoS 2.06x) OR A01-22T (22T/58T, 393-3MGT-09: clears unmodified Ø12 mm "
            "DIN 6885 4x1.8 keyed PLG52 with +1.10 mm wall, 70.0% J3, SWB 3.51x, base FoS 2.21x)."
        ),
    }


def _zvd_and_sto_transfer(a01_phys: dict[str, Any]) -> dict[str, Any]:
    """Quantify A01 ZVD belt-flex & 2.5 deg STO coaxial slip observer updates vs C-Rev2.11."""
    # Torsional stiffness K_theta ~ EA * R_output^2 / L_span (for identical 15 mm Gates 3MGT-15 belt)
    stiff_scale = ((A01_R_J3_ELBOW_40T_MM / REV211_R_J3_ELBOW_44T_MM) ** 2) * (REV211_L1_MM / A01_L1_MM)
    # Required minimum K_theta,J3 so static 500 g belt windup leaves >= 0.70 deg margin below 2.50 deg STO
    # theta_windup_max = 2.50 - 0.70 = 1.80 deg = 0.0314159 rad -> K_min = tau_j3_max / 0.0314159
    max_windup_rad = math.radians(2.50 - 0.70)
    k_floor_rev211 = math.ceil((2.954 / max_windup_rad) * 10.0) / 10.0  # 94.1 N*m/rad (matches Wave 64 ZVD study)
    k_floor_a01 = math.ceil((a01_phys["worst_case_j3_drive_500g_nm"] / max_windup_rad) * 10.0) / 10.0
    return {
        "coaxial_coupling_c_rev211": round(REV211_COAX_C, 4),
        "coaxial_coupling_c_a01": round(A01_COAX_C, 4),
        "n_j3_rev211": REV211_N_J3,
        "n_j3_a01": round(A01_N_J3, 4),
        "one_tooth_belt_jump_deg_rev211": round(360.0 / 44.0, 2),
        "one_tooth_belt_jump_deg_a01": round(360.0 / 40.0, 2),
        "elbow_belt_stiffness_scale_a01_vs_rev211": round(stiff_scale, 3),
        "k_theta_j3_sto_floor_rev211_nm_rad": round(k_floor_rev211, 1),
        "k_theta_j3_sto_floor_a01_nm_rad": round(k_floor_a01, 1),
        "sto_margin_note": (
            "A01's 40T elbow pulley + 143 mm span scales passive belt torsional stiffness by "
            f"{stiff_scale:.3f}x while raising worst-case 500 g J3 torque to {a01_phys['worst_case_j3_drive_500g_nm']:.3f} N*m, "
            f"lifting the empirical G2/G3 STO stiffness floor from {k_floor_rev211:.1f} to {k_floor_a01:.1f} N*m/rad "
            f"(+{100.0 * (k_floor_a01 / k_floor_rev211 - 1.0):.1f}% tighter; empirical K_theta remains BENCH_TBD in G2/G3; "
            "firmware r3 equation must update c=0.70, N_J3=57.1429)."
        ),
    }


def _part_churn_inventory() -> dict[str, Any]:
    """Complete 99/99 part churn accounting: A01 vs C-Rev2.11 and A01 vs B03."""
    modified_turret = ["j3_pinion", "j3_base_belt", "j3_base_idler", "j3_belt_guard"]
    modified_upper = [
        "j3_in_48t (replaces j3_in_40t)",
        "j3_coax_28t (replaces j3_coax_24t)",
        "u_spine_pos",
        "u_spine_neg",
        "u_cross_tie",
        "j3_upper_belt",
        "j3_elbow_idler",
        "j3_elbow_belt_guard",
        "u_shell_hi",
        "u_shell_lo",
    ]
    modified_fore = [
        "j3_pulley_40t (replaces j3_pulley_44t)",
        "f_spine_pos",
        "f_spine_neg",
        "f_cross_tie",
        "j4_motor (repositioned +16.0 mm)",
        "j4_thermal_saddle (repositioned +16.0 mm)",
        "j4_bevel_pinion (repositioned +16.0 mm)",
        "j4_bevel_guard (repositioned +16.0 mm)",
        "f_shell_hi",
        "f_shell_lo",
    ]
    n_mod = len(modified_turret) + len(modified_upper) + len(modified_fore)
    return {
        "total_solids": 99,
        "a01_unchanged_count": 99 - n_mod,
        "a01_modified_or_repositioned_count": n_mod,
        "a01_unchanged_pct": round(100.0 * (99 - n_mod) / 99.0, 1),
        "base_unchanged": "12/12 (ZERO J1 CD churn vs B03's +4.5 mm J1 18T/72T CD shift)",
        "wrist_gripper_unchanged": "24/24 (ZERO wrist/gripper churn)",
        "turret_modified_4_of_37": modified_turret,
        "upper_modified_10_of_14": modified_upper,
        "fore_modified_or_repositioned_10_of_12": modified_fore,
        "b03_extra_j1_churn_note": (
            "Candidate B03 (J1=18T/72T = 90T at m=1.5) shifts J1 center distance by +4.5 mm (63.0 -> 67.5 mm), "
            "forcing rework on base_plate, j1_cradle, j1_vert_brg_tower, j1_spur_66t->72t, and spindle clearances "
            "for negligible dynamic benefit because ISO/TS 15066 0.40 m/s SLS already caps J1 slew at >=2.80 s cubic."
        ),
    }


def build_report() -> dict[str, Any]:
    p211 = json.loads(PHYS_211_JSON.read_text(encoding="utf-8"))
    p211_s = p211["static_and_safety_audit"]

    belt_info = _audit_a01_belts()
    a01_cad, cad_audit = _build_a01_cad_and_verify(belt_info)
    a01_phys = _run_a01_mujoco_audit(a01_cad)
    plg52_audit = _plg52_pinion_bore_audit(a01_phys)
    zvd_info = _zvd_and_sto_transfer(a01_phys)
    churn = _part_churn_inventory()

    invariants = {
        "all_99_solids_single_manifold": cad_audit["all_single_manifold"],
        "zero_pose_and_9_rom_and_all_base_elbow_belt_corners_interference_free": cad_audit["all_poses_interference_free"],
        "j3_base_369_falsified_and_372_iso13050_mountable": bool(
            not belt_info["j3_base_belt_18t_48t"]["catalog_candidates"]["369-3MGT-09"]["iso13050_mountable"]
            and belt_info["j3_base_belt_18t_48t"]["catalog_candidates"]["372-3MGT-09"]["iso13050_mountable"]
            and cad_audit["j3_belt_guard_actual_max_r_mm"] <= 129.8
            and cad_audit["j3_belt_guard_min_rim_corner_wall_mm"] >= 1.5
            and belt_info["j3_base_belt_18t_48t"]["passes_6t_min_mesh"]
        ),
        "j3_elbow_390_iso13050_mountable_and_lower_travel_than_rev211": bool(
            belt_info["j3_elbow_belt_28t_40t"]["iso13050_short_long_cd_slack_mm"] > 0.0
            and belt_info["j3_elbow_belt_28t_40t"]["idler_wc_travel_mm"]
            < belt_info["j3_elbow_belt_28t_40t"]["rev211_s3_wc_travel_mm"]
            and belt_info["j3_elbow_belt_28t_40t"]["passes_6t_min_mesh"]
        ),
        "plg52_18t_shaft_blocker_flagged_and_20t_22t_upgrades_quantified": bool(
            plg52_audit["raw_a01_18t_plg52_shaft_blocked"]
            and plg52_audit["pinion_tooth_root_walls_mm"]["20T"]["viable_on_10mm_keyed_or_12mm_d_flat"]
            and plg52_audit["pinion_tooth_root_walls_mm"]["22T"]["viable_on_unmodified_12mm_keyed_plg52"]
        ),
        "stock_f_shell_50p5mm_clears_a01_blister_at_q3_neg115": cad_audit["clears_stock_f_sh_x0_50p5mm_without_trim"],
        "j2_j3_j4_within_hot_65c_caps_and_j2_drops_over_13p5pts": bool(
            a01_phys["j2_hot_utilization_pct"] <= 70.0
            and a01_phys["j3_hot_utilization_pct"] <= 70.0
            and a01_phys["j4_hot_utilization_pct"] <= 80.0
            and (p211_s["j2_hot_utilization_pct"] - a01_phys["j2_hot_utilization_pct"]) >= 13.5
        ),
        "all_3_belts_fos_ge_1p75_and_h3_all_zones_pass": bool(
            a01_phys["belt_working_fos"]["min_belt_fos"] >= 1.75 and a01_phys["h3_pass_all_zones"]
        ),
        "wegiel30_64sq_and_a8_reachable_and_3task_zero_weld_pass": bool(
            a01_phys["wegiel30_64sq_sweep"]["all_64_grasp_and_transit_pass"]
            and a01_phys["wegiel30_a8_reach_check"]["reachable_inside_joint_limits"]
            and a01_phys["zero_weld_3task_rollout"]["all_3_tasks_pass"]
        ),
    }

    j2_drop_pts = round(p211_s["j2_hot_utilization_pct"] - a01_phys["j2_hot_utilization_pct"], 1)
    min_fos_211 = min(
        p211_s["belt_tension_audit_n"]["j2_9mm_3mgt_work_fos"],
        p211_s["belt_tension_audit_n"]["j3_base_9mm_3mgt_work_fos"],
        p211_s["belt_tension_audit_n"]["j3_elbow_15mm_3mgt_work_fos"],
    )
    fos_gain_pct = round(100.0 * (a01_phys["belt_working_fos"]["min_belt_fos"] / min_fos_211 - 1.0), 1)
    h3_delta_n = round(a01_phys["h3_nonsingular_unreduced_0p40mps_n"] - p211_s["h3_worst_nonsingular_unreduced_0p40mps_n"], 2)

    return {
        "schema": "tx101_stage2b_a01_feasibility_audit_v1",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "frozen_cad_churn_lines": 0,
        "recommendation": (
            f"RECOMMEND A01-family geometry (143/198, c=28/40=0.70, 390-3MGT-15, J1=18/66 zero CD churn) "
            f"as the preferred post-PR #7 Stage-2B OCCT rebuild over B03, WITH ONE MANDATORY BASE-PINION UPGRADE: "
            f"raw b3=18T/48T is BLOCKED on a standard Ø12 mm keyed PLG52 output shaft (18T R_root=6.99 mm vs "
            f"R_key=7.80 mm -> -0.81 mm tooth-root breakthrough), so step the J3 base stage up to A01-20T "
            f"(20T/54T, 384-3MGT-09: zero extra pinion SKU on Ø10 keyed/Ø12 D-flat, 68.4%/68.4% balance, SWB 3.60x, "
            f"base FoS 2.06x) or A01-22T (22T/58T, 393-3MGT-09: +1.10 mm wall over unmodified Ø12 DIN 6885 keyway). "
            f"Live 99-solid OCCT + MuJoCo 4.2.0 proves -{j2_drop_pts} pts J2 hot torque "
            f"({p211_s['j2_hot_utilization_pct']}% -> {a01_phys['j2_hot_utilization_pct']}%), balanced J2/J3 "
            f"({a01_phys['j2_hot_utilization_pct']}%/{a01_phys['j3_hot_utilization_pct']}%), "
            f"-{a01_phys['dome_heat_savings_vs_rev211_w']} W I^2*R dome heat "
            f"(34.3 -> {a01_phys['dome_heat_i2r_screening_w']} W), +{fos_gain_pct}% min 3MGT working FoS "
            f"({min_fos_211}x -> {a01_phys['belt_working_fos']['min_belt_fos']}x), "
            f"{belt_info['j3_elbow_belt_28t_40t']['travel_reduction_vs_rev211_pct']}% less elbow idler slot travel "
            f"({belt_info['j3_elbow_belt_28t_40t']['rev211_s3_wc_travel_mm']} -> "
            f"{belt_info['j3_elbow_belt_28t_40t']['idler_wc_travel_mm']} mm) & "
            f"{belt_info['j3_elbow_belt_28t_40t']['blister_top_lower_than_rev211_mm']} mm lower blister clearing "
            f"stock f_sh_x0=50.5 mm at q3=-115 deg (+{cad_audit['min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm']} mm), "
            f"0.0000 mm^3 across all {cad_audit['zero_pose_pairs_checked']} zero-pose + "
            f"{cad_audit['rom_9pose_pairs_checked']} ROM + 3 base & 3 elbow ISO 13050 corners, "
            f"64/64 Wegiel-30 grasp+transit + 3/3 zero-weld tasks, and {churn['a01_unchanged_count']}/99 "
            f"({churn['a01_unchanged_pct']}%) unchanged solids — with honest trade-offs: +{h3_delta_n} N higher H3 "
            f"unreduced ({a01_phys['h3_nonsingular_unreduced_0p40mps_n']} <= 280 N) and tighter G2/G3 elbow stiffness "
            f"floor K_theta,J3 >= {zvd_info['k_theta_j3_sto_floor_a01_nm_rad']} N*m/rad "
            f"(vs {zvd_info['k_theta_j3_sto_floor_rev211_nm_rad']})."
        ),
        "baseline_rev211_anchor": {
            "L1_L2_mm": [REV211_L1_MM, REV211_L2_MM],
            "full_reach_mm": p211_s["full_reach_mm"],
            "coaxial_coupling_c": round(REV211_COAX_C, 4),
            "j2_hot_pct": p211_s["j2_hot_utilization_pct"],
            "j3_hot_pct": round(100.0 * p211_s["worst_case_j3_drive_500g_nm"] / PHYS.J3_CONT_HOT_65C_AMB_NM, 1),
            "min_belt_fos": min(
                p211_s["belt_tension_audit_n"]["j2_9mm_3mgt_work_fos"],
                p211_s["belt_tension_audit_n"]["j3_base_9mm_3mgt_work_fos"],
                p211_s["belt_tension_audit_n"]["j3_elbow_15mm_3mgt_work_fos"],
            ),
            "swb01_j2_j3_fos": [p211_s["swb01_rear_brake_j2_fos"], p211_s["swb01_rear_brake_j3_fos"]],
            "dome_heat_w": 34.3,
            "h3_unred_n": p211_s["h3_worst_nonsingular_unreduced_0p40mps_n"],
            "total_robot_kg": p211["cad_total_robot_kg"],
        },
        "belt_and_idler_audit": belt_info,
        "plg52_pinion_bore_audit": plg52_audit,
        "live_occt_brep_audit": cad_audit,
        "live_mujoco_physics_audit": a01_phys,
        "zvd_and_sto_transfer": zvd_info,
        "part_churn_99_inventory": churn,
        "invariants": invariants,
        "all_invariants_pass": all(invariants.values()),
    }


def render_markdown(rep: dict[str, Any]) -> str:
    b211 = rep["baseline_rev211_anchor"]
    b_base = rep["belt_and_idler_audit"]["j3_base_belt_18t_48t"]
    b_el = rep["belt_and_idler_audit"]["j3_elbow_belt_28t_40t"]
    plg = rep["plg52_pinion_bore_audit"]
    cad = rep["live_occt_brep_audit"]
    ph = rep["live_mujoco_physics_audit"]
    zvd = rep["zvd_and_sto_transfer"]
    ch = rep["part_churn_99_inventory"]
    n_pass = sum(1 for v in rep["invariants"].values() if v)
    n_tot = len(rep["invariants"])

    lines = [
        "# TX-101 Stage-2B Candidate `A01` — Live OpenCASCADE B-Rep & MuJoCo `4.2.0` Feasibility Audit",
        "",
        f"> **Status:** `{rep['status']}` · **Physical Gates:** `{rep['open_gates']}` · **`stage2_full_metal_ready = false`** · **`mjEQ_WELD = 0`** · **Frozen CAD Churn:** `{rep['frozen_cad_churn_lines']}` lines · **Invariants:** **`{n_pass}/{n_tot} PASS`**",
        "> **Scope:** Non-destructive Stage-2B engineering audit of Pareto candidate **`A01`** (`L1=143.0/L2=198.0 mm`, `c=28T/40T=0.70`, `b3=18T/48T`, `J1=18T/66T`, `Ø272 mm`) vs frozen Round-11 R2 **`Concept C-Rev2.11`** (`161.3/182.0 mm`, `c=24T/44T`, `b3=20T/40T`, `426-3MGT-15`) and **`B03`** (`J1=18T/72T`). Zero fabricated distributor quotes; zero binary CAD blobs.",
        "",
        "## 1. Executive Recommendation",
        "",
        f"- **{rep['recommendation']}**",
        "",
        "## 2. Side-by-Side Live OCCT + MuJoCo `4.2.0` Comparison (`C-Rev2.11` vs `A01`)",
        "",
        "| Metric (500 g Rated Payload, `65 °C` Hot Caps) | Frozen `C-Rev2.11` Anchor | Stage-2B `A01` (Live OCCT + MuJoCo) | Delta / Verdict |",
        "| :--- | :---: | :---: | :--- |",
        f"| Link Lengths `L1 / L2` & Full Reach `R` | `161.3 / 182.0 mm` (`R={b211['full_reach_mm']} mm`) | **`143.0 / 198.0 mm`** (`R={ph['full_reach_mm']} mm`) | `-2.3 mm` reach (`64/64` grasp+transit, `a8` `r=413.55 mm` @ `40°` tilt IK err `{ph['wegiel30_a8_reach_check']['ik_err_mm']} mm`) |",
        f"| Coaxial Ratio `c` & Total `J3` Reduction `N_J3` | `24/44 = 0.5455` (`N_J3=55.0`) | **`28/40 = 0.7000`** (`N_J3={ph['n_j3_total']}`) | Balanced coupled torque split |",
        f"| Live OCCT B-Rep Solids & Total Mass | `99/99` (`{b211['total_robot_kg']} kg`) | **`{cad['solid_count']}/99`** (`{cad['total_robot_kg']} kg`, `0.0000 mm³`) | `{round((cad['total_robot_kg'] - b211['total_robot_kg'])*1000, 1):+.1f} g`; `75/99` (`{ch['a01_unchanged_pct']}%`) unchanged |",
        f"| Coupled `J2` Hot Utilization (`4.62 N·m` cap) | `{b211['j2_hot_pct']}%` (`3.801 N·m`) | **`{ph['j2_hot_utilization_pct']}%`** (`{ph['worst_case_j2_coupled_drive_500g_nm']} N·m`) | **`{ph['j2_hot_utilization_pct'] - b211['j2_hot_pct']:+.1f} pts`** major thermal/torque win |",
        f"| Coupled `J3` Hot Utilization (`4.47` vs `{ph['j3_cont_hot_65c_amb_nm']} N·m` cap) | `{b211['j3_hot_pct']}%` (`2.954 N·m`) | **`{ph['j3_hot_utilization_pct']}%`** (`{ph['worst_case_j3_drive_500g_nm']} N·m`) | Perfectly balanced with `J2` |",
        f"| `SWB-01` Rear Brake Static FoS (`J2 / J3`) | `{b211['swb01_j2_j3_fos'][0]}× / {b211['swb01_j2_j3_fos'][1]}×` | **`{ph['swb01_j2_fos']}× / {ph['swb01_j3_fos']}×`** | Higher min brake FoS (`{ph['swb01_j2_fos'] - b211['swb01_j2_j3_fos'][0]:+.2f}×` on `J2`) |",
        f"| Min Gates `3MGT` Steady Working FoS | `{b211['min_belt_fos']}×` (`J2 9 mm`) | **`{ph['belt_working_fos']['min_belt_fos']}×`** (`J2 {ph['belt_working_fos']['j2_9mm_fos']}×`, `J3b {ph['belt_working_fos']['j3_base_9mm_fos']}×`, `J3e {ph['belt_working_fos']['j3_elbow_15mm_fos']}×`) | **`+{round(100*(ph['belt_working_fos']['min_belt_fos']/b211['min_belt_fos'] - 1), 1)}%`** min working FoS |",
        f"| Dome `I²R` Heat Budget Screening (`G5` Soak) | `{b211['dome_heat_w']} W` | **`{ph['dome_heat_i2r_screening_w']} W`** | **`-{ph['dome_heat_savings_vs_rev211_w']} W`** lower dome copper loss |",
        f"| ISO/TS 15066 `H3` Non-Singular Unreduced (`<=280 N`) | `{b211['h3_unred_n']} N` | `{ph['h3_nonsingular_unreduced_0p40mps_n']} N` *(hand `{ph['h3_hand_3d_reduced_0p40mps_n']}`, pinch `{ph['h3_pinch_z_0p15mps_n']}`, head `{ph['h3_head_3d_0p15mps_n']} N`)* | Honest trade-off: `+{round(ph['h3_nonsingular_unreduced_0p40mps_n'] - b211['h3_unred_n'], 2)} N` (still `< 280 N`) |",
        f"| Elbow Belt & ISO 13050 WC Idler Slot Travel | `426-3MGT-15` (`{b_el['rev211_s3_wc_travel_mm']} mm` travel) | **`390-3MGT-15`** (`{b_el['idler_wc_travel_mm']} mm` travel) | **`-{b_el['travel_reduction_vs_rev211_pct']}%` travel**, blister `{b_el['blister_top_lower_than_rev211_mm']} mm` lower |",
        f"| `q3 = -115°` Guard vs Stock `f_shell_hi` (`50.5 mm`) | Clashed `95.39 mm³` (needed `54.0 mm` trim) | **`+{cad['min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm']} mm`** 3D clear (`0.0000 mm³`) | Clears unmodified `f_sh_x0 = 50.5 mm`! |",
        f"| Zero-Weld 3-Task Rollout (`mjEQ_WELD = 0`) | `3/3 PASS` (`0` illegal hits) | **`3/3 PASS`** (`cube {ph['zero_weld_3task_rollout']['task1_cube_xy_err_mm']} mm`, `pin {ph['zero_weld_3task_rollout']['task2_pin_xy_err_mm']} mm`, `500 g {ph['zero_weld_3task_rollout']['task3_500g_peak_z_mm']} mm`, `0` hits) | Full manipulation parity verified |",
        "",
        "## 3. Critical Packaging Findings & Mechanical Traps Caught",
        "",
        "1. **HARD `PLG52` OUTPUT-SHAFT BLOCKER ON RAW `b3 = 18T/48T` — Upgrade to `A01-20T` (`20T/54T`) or `A01-22T` (`22T/58T`):**",
        f"   - Real `18T 3MGT` tooth-root diameter is only **`Ø{plg['pinion_tooth_root_walls_mm']['18T']['tooth_root_dia_mm']} mm`** (`R_root = {plg['pinion_tooth_root_walls_mm']['18T']['r_root_mm']} mm`). On a standard `PLG52` `Ø12.0 mm` output shaft with DIN 6885 `4×1.8 mm` keyway (`R_key = 7.80 mm`), the keyway cuts **`{plg['pinion_tooth_root_walls_mm']['18T']['wall_over_12mm_din6885_keyway_mm']} mm` directly through the tooth roots** (even a stepped `Ø10 mm` keyed shaft leaves only `+{plg['pinion_tooth_root_walls_mm']['18T']['wall_over_10mm_din6885_keyway_mm']} mm` steel ligament).",
        f"   - **Resolution:** {plg['recommended_g6_resolution']}",
        "",
        "| Base-Stage Candidate (`c = 28T/40T`, `143/198 mm`) | Stock Belt (ISO 13050 Short+CD) | `N_J3` | `J3` Hot % | `SWB-01` `J3` | `J3` Base FoS | `PLG52` Shaft Feasibility |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :--- |",
        *(
            f"| **`{v['b3_teeth']}` (`{k}`)** | `{v['stock_belt']}` (`{v['iso13050_short_long_cd_slack_mm']:+.2f} mm`) | `{v['n_j3_total']}` | `{v['j3_hot_pct_at_a01_3p216nm']}%` | `{v['swb01_j3_fos']}×` | `{v['j3_base_belt_fos']}×` | {v['plg52_shaft_status']} |"
            for k, v in plg["base_stage_upgrade_matrix"].items()
        ),
        "",
        "2. **`J3` Base Belt (`b3 = 18T -> 48T` at `C_base = 134.134 mm`) — `369-3MGT-09` FALSIFIED, `372-3MGT-09` MANDATORY:**",
        f"   - Exact open pitch is **`{b_base['open_pitch_mm']} mm`**. Stock `369-3MGT-09` (`+0.200 mm` nom) goes **`{b_base['catalog_candidates']['369-3MGT-09']['iso13050_short_long_cd_slack_mm']} mm` UNMOUNTABLE** at the ISO 13050 `-0.50 mm` short-belt + `+0.05 mm` CD corner.",
        f"   - Stock **`372-3MGT-09`** (`+{b_base['catalog_candidates']['372-3MGT-09']['nominal_slack_mm']} mm` nom, `+{b_base['catalog_candidates']['372-3MGT-09']['iso13050_short_long_cd_slack_mm']}..+{b_base['catalog_candidates']['372-3MGT-09']['iso13050_long_short_cd_slack_mm']} mm` WC) tensions cleanly with a Gates-compliant **`Ø18.0 mm` smooth flat backside roller** at `xi = {b_base['idler_local_xi_mm']} mm` (turret `X = {b_base['idler_turret_xz_nom_mm'][0]}, Z = {b_base['idler_turret_xz_nom_mm'][1]} mm`, WC travel **`{b_base['idler_wc_travel_mm']} mm`**, bottom-span clear `+{b_base['bottom_span_clearance_wc_mm']} mm`, `18T` deflected TIM **`{b_base['deflected_wrap_and_tim_nom']['p1_tim']}T >> 6T`**). Expanded `j3_belt_guard` (`R_in = 27.0 / R_out = 28.8 mm` over `48T`, raised stem ceiling) clears ALL `3` ISO 13050 base corners with `0.0000 mm³` interference (roller blister `R = {b_base['roller_blister_r_vs_dome_lid_mm']} mm`; post-clip outer guard max vertex `R = {cad['j3_belt_guard_actual_max_r_mm']} <= 129.8 mm`, inner cavity max `R = {cad['j3_belt_guard_inner_cavity_max_r_mm']} mm`, min rim-corner wall `{cad['j3_belt_guard_min_rim_corner_wall_mm']} mm`).",
        "3. **`J3` Elbow Belt (`c = 28T -> 40T` at `L1 = 143.0 mm`, `390-3MGT-15`) — Cleaner Tensioning & Zero Forearm Shell Trim:**",
        f"   - Open pitch **`{b_el['open_pitch_mm']} mm`** (`+{b_el['nominal_slack_mm']} mm` nom, `+{b_el['iso13050_short_long_cd_slack_mm']}..+{b_el['iso13050_long_short_cd_slack_mm']} mm` WC) puts the `Ø18.0 mm` backside roller at `xi = {b_el['idler_xi_mm']} mm, z_nom = {b_el['idler_z_nom_mm']} mm` (`WC [{b_el['idler_z_wc_range_mm'][0]}..{b_el['idler_z_wc_range_mm'][1]}] mm`, **`{b_el['idler_wc_travel_mm']} mm`** travel vs `C-Rev2.11`'s `{b_el['rev211_s3_wc_travel_mm']} mm`, `28T` TIM **`{b_el['deflected_wrap_and_tim_nom']['p1_tim']}T >> 6T`**).",
        f"   - Live OCCT verifies **`0.0000 mm³`** across all `{cad['zero_pose_pairs_checked']}` zero-pose pairs, all `{cad['rom_9pose_pairs_checked']}` 9-pose ROM pairs, all `3` base & `3` elbow ISO 13050 belt tolerance corners, with **`+{cad['min_3d_clear_elbow_guard_to_f_shell_hi_q3_neg115_mm']} mm`** 3D clearance to stock `fore.f_shell_hi` (`f_sh_x0 = 50.5 mm`) at `q3 = -115°` and **`{cad['forearm_vierendeel_stiffness_gain_x']}×`** forearm Vierendeel stiffness gain (`f_cross_tie` at `X = {cad['forearm_f_cross_tie_x_mm']} mm`, max unbraced spine `{cad['forearm_max_unbraced_spine_span_mm']} mm`).",
        "4. **ZVD & `2.5°` STO Coaxial Slip Observer Firmware Impact (`BENCH_TBD`):**",
        f"   - {zvd['sto_margin_note']}",
        f"   - `1-tooth` elbow jump angle increases from `{zvd['one_tooth_belt_jump_deg_rev211']}°` (`44T`) to **`{zvd['one_tooth_belt_jump_deg_a01']}°`** (`40T`) — even easier to trip the `2.5°` STO observer.",
        "5. **Complete `99/99` Part Churn (`A01` vs `B03`):**",
        f"   - **`{ch['a01_unchanged_count']}/99` (`{ch['a01_unchanged_pct']}%`) UNCHANGED** (`base` `{ch['base_unchanged']}`, `wrist/gripper` `{ch['wrist_gripper_unchanged']}`) and **`{ch['a01_modified_or_repositioned_count']}/99`** modified/repositioned (`4` turret, `10` upper, `10` fore).",
        f"   - **Why `A01` beats `B03`:** {ch['b03_extra_j1_churn_note']}",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true", help="Verify committed JSON/MD match generator bit-for-bit")
    args = ap.parse_args()

    rep = build_report()
    if not rep["all_invariants_pass"]:
        failed = [k for k, v in rep["invariants"].items() if not v]
        raise SystemExit(f"A01 feasibility audit invariant failures: {failed}")

    json_txt = json.dumps(rep, indent=2) + "\n"
    md_txt = render_markdown(rep)
    if args.check:
        if OUT_JSON.read_text(encoding="utf-8") != json_txt or OUT_MD.read_text(encoding="utf-8") != md_txt:
            raise SystemExit("DRIFT: committed A01 feasibility JSON/MD do not match generator")
        print("OK: concept_c_rev211_stage2b_a01_feasibility_audit.json and .md match generator bit-for-bit (all invariants PASS)")
        return 0

    OUT_JSON.write_text(json_txt, encoding="utf-8")
    OUT_MD.write_text(md_txt, encoding="utf-8")
    n_pass = sum(1 for v in rep["invariants"].values() if v)
    print(f"OK: Wrote {OUT_JSON} and {OUT_MD} ({n_pass}/{len(rep['invariants'])} invariants PASS)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
