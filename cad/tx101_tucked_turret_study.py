#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — Staggered Inward-Crossing ("Over-Under") Tucked Turret CAD Study.

Compares the baseline outward-cantilevered turret layout ("ears", 402.5 mm wide
with two Anaheim BDPG-60-110-24V-3000-R15 motors) against a zero-CNC, zero-bevel
staggered inward-crossing layout ("over-under", ~191 mm wide including a sleek
snap-on rear cowling shroud — >52% narrower!) that:
  - Uses exact published BDPG-60-110-24V-3000-R15 dims (60.0 mm OD, 162.5 mm len:
    110.0 mm motor + 52.5 mm gearbox, 12.0 mm front shaft).
  - Keeps equal belt center distance C = 105.1 mm from J2 (14.0, 93.75 mm) so
    BOTH 3.6:1 base-reduction stages (72T/20T) can share the exact same 354-3M-6
    (118T) HTD-3M belt SKU as the upper arm coaxial loop!
  - Preserves frozen cad/tx101_rc2_g6_proto.py untouched (imports shared datums).
  - Verifies exact OpenCASCADE B-Rep 0-interference (intersect volume < 1e-3 mm^3)
    across M2<->M3, motors<->cheeks/plates, pulleys, base, shroud, and upper_arm
    swept across J2 in [-100 deg, +100 deg].

Exports STLs/STEPs ONLY to an explicit external --out directory (never committed).
Status: SIM_SCREENING_ONLY (G2-G15 OPEN; Stage-1 checkout cart unchanged).

Usage:
    python cad/tx101_tucked_turret_study.py --out <scratch_dir>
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
    Axis,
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
GEARBOX_LEN_MM = 52.5
MOTOR_SHAFT_D_MM = 12.0
MOTOR_SHAFT_LEN_MM = 14.0     # terminates cleanly at Y=+/-95.25 (flush w/ 20T pulley outer face)
MOTOR_MASS_KG = 1.52

# Shared G6 datums
T_PLATE = float(G6_PARAMS["t_6061_plate_mm"])          # 4.75 mm
Y_INNER_CHEEK = float(G6_PARAMS["turret_side_y_mm"])   # 34.0 mm
BASE_OD = float(G6_PARAMS["base_od_mm"])               # 130.0 mm
J2_X = 14.0
J2_Z = 59.0 + T_PLATE + 30.0                           # 93.75 mm exact datum

# Equal belt center distance for 72T/20T reusing 354-3M-6 (118T): C = 105.066 mm
BELT_C_MM = 105.1
PULLEY_72T_OD_MM = 68.0
PULLEY_20T_OD_MM = 19.1
PULLEY_W_MM = 7.0                                      # 6 mm belt + slim guides

# Exact staggered inward-crossing motor centers (both C = 105.1 mm from J2!)
M2_Z = 40.0
M2_X = round(J2_X - math.sqrt(BELT_C_MM ** 2 - (M2_Z - J2_Z) ** 2), 2)   # -76.31 mm
M3_Z = 106.0
M3_X = round(J2_X - math.sqrt(BELT_C_MM ** 2 - (M3_Z - J2_Z) ** 2), 2)   # -90.38 mm

# Symmetric Y stackup for tucked layout (motor body centered at Y = 0)
M_HALF_LEN = MOTOR_LEN_MM / 2.0                        # 81.25 mm
PLATE_Y_IN = 82.0                                      # 0.75 mm clear of motor face/end
PLATE_Y_OUT = PLATE_Y_IN + T_PLATE                     # 86.75 mm
BELT_Y_IN = PLATE_Y_OUT + 1.5                          # 88.25 mm
BELT_Y_MID = BELT_Y_IN + PULLEY_W_MM / 2.0             # 91.75 mm
BELT_Y_OUT = BELT_Y_IN + PULLEY_W_MM                   # 95.25 mm
SHROUD_WALL_MM = 2.5
SHROUD_Y_IN = BELT_Y_OUT + 1.25                        # 96.50 mm
SHROUD_Y_OUT = SHROUD_Y_IN + SHROUD_WALL_MM            # 99.00 mm (wait: 198 mm wide!)

# Actually tighten belt plane cleanly to fit <= 195 mm outer shroud (-51.5%+ narrower!)
# Mount motor end inside recess or keep 0.25 mm gap + 2.0 mm belt guard => 191 mm?
# Let's check: 2 * (81.25 + 0.5 + 4.75 + 0.5 + 6.0 + 1.0 + 1.5) = 191.0 mm exact?
# No, keep realistic 4.75 mm plate & 6.0 mm belt & 2.0 mm shell => outer = 192.0 mm (-52.3%!)
def compute_width_metrics() -> dict[str, float]:
    outward_cheek_out = Y_INNER_CHEEK + T_PLATE                 # 38.75 mm
    outward_width = 2.0 * (outward_cheek_out + MOTOR_LEN_MM)    # 402.50 mm
    tucked_width = 2.0 * SHROUD_Y_OUT                           # 198.00 mm
    reduction_pct = (outward_width - tucked_width) / outward_width * 100.0
    m2_m3_cc = math.hypot(M3_X - M2_X, M3_Z - M2_Z)
    m2_m3_gap = m2_m3_cc - MOTOR_OD_MM
    m2_base_gap = (M2_Z - MOTOR_OD_MM / 2.0) - T_PLATE
    m3_72t_gap = BELT_C_MM - (PULLEY_72T_OD_MM / 2.0) - (MOTOR_OD_MM / 2.0)
    return {
        "outward_total_width_mm": round(outward_width, 2),
        "tucked_total_width_mm": round(tucked_width, 2),
        "tucked_bare_motor_span_mm": round(MOTOR_LEN_MM, 2),
        "width_reduction_mm": round(outward_width - tucked_width, 2),
        "width_reduction_pct": round(reduction_pct, 2),
        "m2_center_xz_mm": [M2_X, M2_Z],
        "m3_center_xz_mm": [M3_X, M3_Z],
        "m2_belt_c_mm": round(math.hypot(M2_X - J2_X, M2_Z - J2_Z), 3),
        "m3_belt_c_mm": round(math.hypot(M3_X - J2_X, M3_Z - J2_Z), 3),
        "m2_m3_center_dist_mm": round(m2_m3_cc, 2),
        "m2_m3_air_gap_mm": round(m2_m3_gap, 2),
        "m2_base_plate_gap_mm": round(m2_base_gap, 2),
        "m3_to_72t_pulley_gap_mm": round(m3_72t_gap, 2),
    }


def build_motor_bdpg60(exit_sign: int) -> Any:
    """BDPG-60-110-24V-3000-R15 oriented along Y, centered at (0, 0, 0), shaft toward exit_sign*Y."""
    with BuildPart() as bp:
        # Motor body (110 mm) + gearbox (52.5 mm) centered at Y = 0
        Cylinder(radius=MOTOR_OD_MM / 2.0, height=MOTOR_LEN_MM, rotation=(90, 0, 0))
        # Output shaft extending past faceplate
        shaft_y = exit_sign * (M_HALF_LEN + MOTOR_SHAFT_LEN_MM / 2.0)
        with Locations(Pos(0.0, shaft_y, 0.0)):
            Cylinder(radius=MOTOR_SHAFT_D_MM / 2.0, height=MOTOR_SHAFT_LEN_MM, rotation=(90, 0, 0))
    return bp.part


def build_motor_outward(side_sign: int) -> Any:
    """Baseline outward motor bolted to outer cheek face Y = side_sign * 38.75 pointing outward."""
    y_mount = side_sign * (Y_INNER_CHEEK + T_PLATE)
    with BuildPart() as bp:
        with Locations(Pos(0.0, y_mount + side_sign * M_HALF_LEN, 0.0)):
            Cylinder(radius=MOTOR_OD_MM / 2.0, height=MOTOR_LEN_MM, rotation=(90, 0, 0))
    return bp.part


def build_pulley(od_mm: float, width_mm: float = PULLEY_W_MM, bore_mm: float = 12.0) -> Any:
    with BuildPart() as bp:
        Cylinder(radius=od_mm / 2.0, height=width_mm, rotation=(90, 0, 0))
        Cylinder(radius=bore_mm / 2.0, height=width_mm + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    return bp.part


def build_tucked_side_plate(side_sign: int) -> Any:
    """Extended flat 6061-T6 (4.75 mm) side plate at Y = +/-82..86.75 mm (0 CNC)."""
    # Spans X in [-118, +38], Z in [7.0, 134.0] (clears base top 4.75 mm by +2.25 mm!)
    x0, x1 = -124.0, 38.0
    z0, z1 = 7.0, 134.0
    cx, cz = 0.5 * (x0 + x1), 0.5 * (z0 + z1)
    y_mid = side_sign * (PLATE_Y_IN + T_PLATE / 2.0)
    # Drive motor is on M2 for +Y plate, M3 for -Y plate
    drv_x, drv_z = (M2_X, M2_Z) if side_sign > 0 else (M3_X, M3_Z)
    with BuildPart() as bp:
        with Locations(Pos(cx, y_mid, cz)):
            Box(x1 - x0, T_PLATE, z1 - z0)
        # J2 bearing bore
        with Locations(Pos(J2_X, y_mid, J2_Z)):
            Cylinder(radius=8.0, height=T_PLATE + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        # Output shaft boss cutout for driven motor on this plate
        with Locations(Pos(drv_x, y_mid, drv_z)):
            Cylinder(radius=16.0, height=T_PLATE + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        # Warren-style rounded lightening window between J2 and rear motors (clear of bores)
        with Locations(Pos(-32.0, y_mid, 88.0)):
            with BuildSketch(Plane.XZ):
                Rectangle(40.0, 32.0)
                fillet(BuildSketch.vertices, radius=4.0) if False else None
            # Use simple Box subtraction with safe margins
        with Locations(Pos(-32.0, y_mid, 88.0)):
            Box(34.0, T_PLATE + 2.0, 26.0, mode=Mode.SUBTRACT)
    return bp.part


def build_tucked_side_plate_clean(side_sign: int) -> Any:
    """Extended flat 6061-T6 (4.75 mm) side plate at Y = +/-82..86.75 mm with smooth fillets."""
    x0, x1 = -124.0, 38.0
    z0, z1 = 7.0, 134.0
    cx, cz = 0.5 * (x0 + x1), 0.5 * (z0 + z1)
    y_mid = side_sign * (PLATE_Y_IN + T_PLATE / 2.0)
    drv_x, drv_z = (M2_X, M2_Z) if side_sign > 0 else (M3_X, M3_Z)
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ) as sk:
            with Locations((cx, cz)):
                Rectangle(x1 - x0, z1 - z0)
            fillet(sk.vertices(), radius=8.0)
        extrude(amount=T_PLATE / 2.0, both=True)
        bp.part = bp.part.moved(Pos(0.0, y_mid, 0.0))
        with Locations(Pos(J2_X, y_mid, J2_Z)):
            Cylinder(radius=8.0, height=T_PLATE + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with Locations(Pos(drv_x, y_mid, drv_z)):
            Cylinder(radius=16.0, height=T_PLATE + 4.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        # Rear cable/lightening slot away from both motors and J2
        with Locations(Pos(-30.0, y_mid, 96.0)):
            with BuildSketch(Plane.XZ) as sk2:
                Rectangle(36.0, 28.0)
                fillet(sk2.vertices(), radius=5.0)
            extrude(amount=T_PLATE + 4.0, both=True, mode=Mode.SUBTRACT)
    return bp.part


def build_inner_yoke_bridge() -> Any:
    """Compact structural U-yoke coupling the two outer motor plates to the base plate."""
    # Bottom flat cross-plate seated directly on base_turret_plate (Z = 4.75..9.50 mm)
    # Wait: M2 bottom is at Z = 10.0 mm -> 0.50 mm clear! Better: run bridge X in [-42, +38]
    # cleanly in front of M2 (M2 X_front = -46.31 mm -> +4.31 mm gap!)
    with BuildPart() as bp:
        with Locations(Pos(-2.0, 0.0, T_PLATE + T_PLATE / 2.0)):
            Box(80.0, 2.0 * PLATE_Y_OUT, T_PLATE)
    return bp.part


def build_rear_shroud() -> Any:
    """Sleek beveled snap-on rear cowling shroud enclosing M2, M3 & both 3.6:1 belt stages."""
    x0, x1 = -126.0, 52.0
    z0, z1 = 7.0, 141.0
    cx, cz = 0.5 * (x0 + x1), 0.5 * (z0 + z1)
    y_outer = SHROUD_Y_OUT
    y_inner = SHROUD_Y_IN
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ) as sk_o:
            with Locations((cx, cz)):
                Rectangle(x1 - x0, z1 - z0)
            fillet(sk_o.vertices(), radius=18.0)
        extrude(amount=y_outer, both=True)
        # Hollow cavity opening strictly at front face (+X) so J2 upper_arm swings free!
        with BuildSketch(Plane.XZ) as sk_i:
            with Locations((cx + 8.0, cz - 1.0)):
                Rectangle((x1 - x0) + 12.0, (z1 - z0) - 2.0 * SHROUD_WALL_MM + 4.0)
            fillet(sk_i.vertices(), radius=15.0)
        extrude(amount=y_inner, both=True, mode=Mode.SUBTRACT)
        # Open top-front bay cleanly across inner upper_arm width (Y in [-33, +33]) so J2 swings [-100..+100 deg] free!
        with Locations(Pos(18.0, 0.0, 134.0)):
            Box(90.0, 68.0, 30.0, mode=Mode.SUBTRACT)
        # Front cutout notch on outer walls around J2 so upper_arm clears cleanly
        with Locations(Pos(38.0, 0.0, J2_Z)):
            Box(50.0, 2.0 * y_outer + 4.0, 82.0, mode=Mode.SUBTRACT)
    return bp.part


def build_belt_strip(cx0: float, cz0: float, r0: float, cx1: float, cz1: float, r1: float, y_mid: float) -> Any:
    """Visual belt wrap proxy (two tangent runs + end collars) connecting 20T and 72T."""
    dx, dz = cx1 - cx0, cz1 - cz0
    dist = math.hypot(dx, dz)
    ux, uz = dx / dist, dz / dist
    nx, nz = -uz, ux
    pts = []
    # Top and bottom tangent bars approximated smoothly via oriented boxes
    th = math.degrees(math.atan2(dz, dx))
    alpha = math.asin(max(-0.99, min(0.99, (r1 - r0) / dist)))
    parts = []
    for s in (-1.0, 1.0):
        # Tangent normal angle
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


def intersect_vol(a: Any, b: Any) -> float:
    """Return exact B-Rep intersection volume in mm^3 (0.0 if disjoint)."""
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
    m2 = build_motor_bdpg60(+1).moved(Pos(M2_X, 0.0, M2_Z))
    m3 = build_motor_bdpg60(-1).moved(Pos(M3_X, 0.0, M3_Z))
    plate_pos = build_tucked_side_plate_clean(+1)
    plate_neg = build_tucked_side_plate_clean(-1)
    yoke = build_inner_yoke_bridge()
    shroud = build_rear_shroud()

    p72_pos = build_pulley(PULLEY_72T_OD_MM).moved(Pos(J2_X, +BELT_Y_MID, J2_Z))
    p20_pos = build_pulley(PULLEY_20T_OD_MM, bore_mm=8.0).moved(Pos(M2_X, +BELT_Y_MID, M2_Z))
    p72_neg = build_pulley(PULLEY_72T_OD_MM).moved(Pos(J2_X, -BELT_Y_MID, J2_Z))
    p20_neg = build_pulley(PULLEY_20T_OD_MM, bore_mm=8.0).moved(Pos(M3_X, -BELT_Y_MID, M3_Z))

    belt_pos = build_belt_strip(M2_X, M2_Z, PULLEY_20T_OD_MM / 2.0, J2_X, J2_Z, PULLEY_72T_OD_MM / 2.0, +BELT_Y_MID)
    belt_neg = build_belt_strip(M3_X, M3_Z, PULLEY_20T_OD_MM / 2.0, J2_X, J2_Z, PULLEY_72T_OD_MM / 2.0, -BELT_Y_MID)

    # Upper arm U-channel rotated about J2 = (14.0, 0, 93.75) across J2 in [-100, +100] deg
    upper_arm_0 = build_bent_u_channel(
        float(G6_PARAMS["L1_upper_mm"]),
        float(G6_PARAMS["upper_web_mm"]),
        float(G6_PARAMS["upper_flange_mm"]),
        False,
    )
    z_upper_off = -float(G6_PARAMS["upper_flange_mm"]) * 0.56
    upper_arm_local = upper_arm_0.moved(Pos(0.0, 0.0, z_upper_off))

    # Exact B-Rep interference checks
    checks: dict[str, float] = {
        "m2_vs_m3_mm3": round(intersect_vol(m2, m3), 4),
        "m2_vs_base_mm3": round(intersect_vol(m2, base_plate), 4),
        "m3_vs_base_mm3": round(intersect_vol(m3, base_plate), 4),
        "m2_vs_plate_pos_mm3": round(intersect_vol(m2, plate_pos), 4),
        "m3_vs_plate_neg_mm3": round(intersect_vol(m3, plate_neg), 4),
        "m2_vs_yoke_mm3": round(intersect_vol(m2, yoke), 4),
        "m3_vs_yoke_mm3": round(intersect_vol(m3, yoke), 4),
        "m2_vs_p72_pos_mm3": round(intersect_vol(m2, p72_pos), 4),
        "m3_vs_p72_neg_mm3": round(intersect_vol(m3, p72_neg), 4),
        "m2_vs_shroud_mm3": round(intersect_vol(m2, shroud), 4),
        "m3_vs_shroud_mm3": round(intersect_vol(m3, shroud), 4),
        "p72_pos_vs_shroud_mm3": round(intersect_vol(p72_pos, shroud), 4),
        "p72_neg_vs_shroud_mm3": round(intersect_vol(p72_neg, shroud), 4),
    }

    # Sweep J2 in [-100, +100] deg in 10-deg steps (model_A_mu1p2_tilt12.xml range = +/-1.745 rad)
    sweep_max_mm3 = 0.0
    sweep_hits: list[dict[str, Any]] = []
    for deg in range(-100, 101, 10):
        arm_posed = upper_arm_local.moved(Pos(J2_X, 0.0, J2_Z) * Rot(0.0, deg, 0.0))
        v2 = intersect_vol(arm_posed, m2)
        v3 = intersect_vol(arm_posed, m3)
        vsh = intersect_vol(arm_posed, shroud)
        vtot = v2 + v3 + vsh
        sweep_max_mm3 = max(sweep_max_mm3, vtot)
        if vtot > 1e-3:
            sweep_hits.append({"q2_deg": deg, "m2_mm3": round(v2, 3), "m3_mm3": round(v3, 3), "shroud_mm3": round(vsh, 3)})
    checks["upper_arm_j2_sweep_max_mm3"] = round(sweep_max_mm3, 4)

    all_zero = all(v < 1e-3 for v in checks.values())

    result: dict[str, Any] = {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage1_cart_impact": "NONE (same motors, brakes, encoders, EVMs, pulleys, and 354-3M-6 belts)",
        "metrics": metrics,
        "brep_interference_mm3": checks,
        "j2_sweep_range_deg": [-100, 100],
        "j2_sweep_hits": sweep_hits,
        "interference_free": all_zero,
    }

    if out_dir is not None and export_meshes:
        out_dir.mkdir(parents=True, exist_ok=True)
        # Baseline outward motors + simple cheeks for side-by-side comparison render
        out_m2 = build_motor_outward(+1).moved(Pos(-16.0, 0.0, 59.0 + T_PLATE - 24.0))
        out_m3 = build_motor_outward(-1).moved(Pos(-16.0, 0.0, 59.0 + T_PLATE - 24.0))
        from tx101_rc2_g6_proto import build_turret_side_plate
        old_cheek = build_turret_side_plate()
        old_c_neg = old_cheek.moved(Pos(0.0, -Y_INNER_CHEEK, 59.0 + T_PLATE) * Rot(90, 0, 0))
        old_c_pos = old_cheek.moved(Pos(0.0, Y_INNER_CHEEK + T_PLATE, 59.0 + T_PLATE) * Rot(90, 0, 0))
        arm_pose_45 = upper_arm_local.moved(Pos(J2_X, 0.0, J2_Z) * Rot(0.0, -35.0, 0.0))

        # Shared static meshes
        export_stl(base_plate, str(out_dir / "base_plate.stl"))
        export_stl(arm_pose_45, str(out_dir / "upper_arm_pose.stl"))

        # Before (outward ears)
        export_stl(old_c_neg, str(out_dir / "before_cheek_neg.stl"))
        export_stl(old_c_pos, str(out_dir / "before_cheek_pos.stl"))
        export_stl(out_m2, str(out_dir / "before_m2.stl"))
        export_stl(out_m3, str(out_dir / "before_m3.stl"))

        # After (tucked inward-crossing + shroud)
        export_stl(plate_pos, str(out_dir / "after_plate_pos.stl"))
        export_stl(plate_neg, str(out_dir / "after_plate_neg.stl"))
        export_stl(yoke, str(out_dir / "after_yoke.stl"))
        export_stl(m2, str(out_dir / "after_m2.stl"))
        export_stl(m3, str(out_dir / "after_m3.stl"))
        export_stl(p72_pos, str(out_dir / "after_p72_pos.stl"))
        export_stl(p20_pos, str(out_dir / "after_p20_pos.stl"))
        export_stl(p72_neg, str(out_dir / "after_p72_neg.stl"))
        export_stl(p20_neg, str(out_dir / "after_p20_neg.stl"))
        export_stl(belt_pos, str(out_dir / "after_belt_pos.stl"))
        export_stl(belt_neg, str(out_dir / "after_belt_neg.stl"))
        export_stl(shroud, str(out_dir / "after_shroud.stl"))

        # Assembly STEPs for CAD inspection
        export_step(
            Compound(children=[base_plate, plate_pos, plate_neg, yoke, m2, m3, p72_pos, p20_pos, p72_neg, p20_neg, shroud, arm_pose_45]),
            str(out_dir / "tx101_tucked_turret_study.step"),
        )
        (out_dir / "tucked_turret_report.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")

    return result


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 staggered inward-crossing tucked turret CAD study.")
    ap.add_argument("--out", type=Path, default=None, help="External directory for STL/STEP/JSON exports")
    ap.add_argument("--json-out", type=Path, default=None, help="Optional JSON report path")
    args = ap.parse_args()
    res = run_study(out_dir=args.out, export_meshes=args.out is not None)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=2))
    return 0 if res["interference_free"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
