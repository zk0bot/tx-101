#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Parametric Gate G6 Sheet-Metal & Tooling CAD Prototype (Pre-G3 Draft).

Builds garage-manufacturable, zero-CNC structural parts using SendCutSend-compatible
alloys strictly matching DESIGN.md §1 (F1) and analysis/supply-chain.md:
  - 6061-T6 flat plates (0.187" = 4.75 mm / 0.100" = 2.54 mm, ZERO bending)
  - 5052-H32 bent U-channels & brackets (0.100" = 2.54 mm, press-brake formable)
  - FDM-printable G11 4-corner waffle silicone pad mold (Dragon Skin 10 NV)

Key Garage-Founder Innovations Encoded Parametrically:
  1. Laser-cut 3.2 mm M3 hex-key witness holes at q = 0 (98x drift reduction vs.
     un-jigged midpoint drift, $0 cost).
  2. Tab-and-slot poka-yoke features for self-jigging square assembly without a
     granite plate or machinist vise.
  3. Asymmetric locked jackscrew idler slot enforcing D3 open-belt routing (blocks
     crossed-belt 6.47x copper loss penalty).
  4. F3 elbow fold relief + split side-access belt-service cutout (F2).
  5. Recessed dorsal wrist-camera cradle mitigating base/turret collision envelope.
  6. Exact 12.0 deg down-tilted front camera bracket (step4_fov.py verified).

NOTE: Motor bolt patterns and exact bearing/brake stack-ups are symbolic
placeholders marked OPEN_G2 / OPEN_G3. Do NOT send DXFs for production cutting
until G2, G3, and G13 freeze final vendor datums.

Usage:
    python cad/tx101_rc2_g6_proto.py --out /tmp/tx101_g6_out
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    Cylinder,
    ExportDXF,
    Locations,
    Mode,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    Rot,
    SlotOverall,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

# ---------------------------------------------------------------------------
# Parametric Dimensions (Single Source of Truth — synced to Rev 3.3f SSOT)
# ---------------------------------------------------------------------------
_SSOT_PATH = Path(__file__).resolve().parent / "tx101_rev33f_ssot.json"
_SSOT_KIN = (
    json.loads(_SSOT_PATH.read_text(encoding="utf-8"))["kinematics_mm"]
    if _SSOT_PATH.exists()
    else {"L1_upper_arm": 140.0, "L2_forearm": 155.0, "L_wrist": 63.7}
)

PARAMS = {
    "status": "PRE_G3_REV33F_WARREN_DRAFT",
    # Stock thicknesses (DESIGN.md §1, F1)
    "t_6061_plate_mm": 4.75,      # 0.187" flat 6061-T6 turret/base plates
    "t_5052_sheet_mm": 2.54,      # 0.100" press-brake bent 5052-H32 channels
    # Kinematics (cad/tx101_rev33f_ssot.json)
    "L1_upper_mm": float(_SSOT_KIN["L1_upper_arm"]),  # 140.0 mm (354-3M-6 118T belt)
    "L2_forearm_mm": float(_SSOT_KIN["L2_forearm"]),  # 155.0 mm
    "wrist_mm": float(_SSOT_KIN["L_wrist"]),          # 63.7 mm (J4 -> J5)
    # Turret bearings & base (BOM.md: 2x 6808-2RS 40x52x7 mm)
    "base_od_mm": 130.0,
    "brg_6808_od_mm": 52.0,
    "brg_f688_od_mm": 16.0,       # F688-2RS shaft/idler bore placeholder
    # 4x M5 desk-clamp tangential slots (>= 6.0 mm washer clearance from cheeks, HS25 & +Y notch)
    "base_clamp_bolt_r_mm": 55.0,
    "base_clamp_angles_deg": [70.0, 110.0, 250.0, 290.0],
    "base_clamp_slot_len_mm": 12.0,
    "base_clamp_slot_w_mm": 5.5,
    # Bend radius (SendCutSend 5052-H32 0.100" >= 0.8t = 2.03 mm; use 1.0t = 2.54 mm)
    "bend_r_inner_mm": 2.54,
    # Turret cheek plate placement (Y = +/-34.0 mm, bottom at z = 4.75 mm flush on base)
    "turret_side_y_mm": 34.0,
    # Tab-and-slot poka-yoke
    "witness_m3_d_mm": 3.2,       # Slip-fit for standard M3 hex key at q=0
    "j2_witness_y_mm": 53.0,      # R = 23.0 mm from J2 bore (30.0) -> 0.947° WC (< 1.0° HomingConfig)
    "tab_w_mm": 14.0,
    "tab_clear_mm": 0.15,         # Laser kerf + fit allowance
    # Locked jackscrew idler take-up (Rev 3.3f upper 354-3M-6 loop 352.0 mm, 2.0 mm take-up; base belts vary by ratio)
    "idler_slot_len_mm": 12.0,
    "idler_slot_w_mm": 5.2,       # M5 jackscrew / shoulder bolt
    "idler_asym_offset_mm": 7.5,  # Asymmetric D3 open-belt side lock
    # Channel cross-sections (sized for >= 5 mm ligaments around F688-2RS bore & clean telescoping nesting)
    "upper_web_mm": 48.0,         # Inner clear = 42.92 mm > forearm outer 37.0 mm (2.96 mm/side!)
    "upper_flange_mm": 34.0,      # BoreZ=19.04 -> inner floor -16.50 vs forearm -15.68 (+0.82 mm Z clear!)
    "fore_web_mm": 37.0,
    "fore_flange_mm": 28.0,
    # Camera mounts (DESIGN.md §7, step4_fov.py)
    "front_cam_tilt_deg": 12.0,
    "wrist_cam_pcb_mm": 30.0,
    "wrist_cam_depth_mm": 12.0,
    # G15 chassis-mount 25 W dump resistor footprint (HS25 class, 18 mm M3 spacing on base plate)
    "hs25_mount_spacing_mm": 18.0,
    "hs25_mount_offset_x_mm": -46.0,
    # J4 +120 deg wrist clevis (5052-H32, nests over forearm_u_channel 37 mm outer -> 42.92 mm inner clear!)
    "j4_clevis_len_mm": 52.0,
    "j4_clevis_web_mm": 48.0,
    "j4_clevis_flange_mm": 34.0,  # BoreZ=19.04 -> inner floor -16.50 vs forearm -15.68 (+0.82 mm Z clear!)
    # J4 dorsal bridge cap (5052-H32 inverted-U nesting INSIDE J4 clevis at distal end, flush top!)
    "j4_bridge_len_mm": 20.0,
    "j4_bridge_flange_mm": 14.0,
    "j4_bridge_fit_clear_mm": 0.55,  # slip-fit per side inside 42.92 mm clevis inner clear -> 41.82 mm outer (clears ±0.25 bend drift!)
    "j4_bridge_x_center_mm": 28.0,    # distal region (clear of forearm nose at X <= +18 mm)
    # Densities (kg/m^3 -> g/mm^3 = 1e-6)
    "rho_6061_kg_m3": 2700.0,
    "rho_5052_kg_m3": 2680.0,
}

# Material helper
MM3_TO_KG_6061 = PARAMS["rho_6061_kg_m3"] * 1e-9
MM3_TO_KG_5052 = PARAMS["rho_5052_kg_m3"] * 1e-9


def _triangle_inset_pts(p0, p1, p2, inset: float) -> list[tuple[float, float]] | None:
    """Inward-offset a 2D triangle by uniform perpendicular distance `inset`."""
    pts = [p0, p1, p2]
    area2 = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1])
    if area2 < 0:
        pts = [p0, p2, p1]
    elif abs(area2) < 1e-6:
        return None
    lines = []
    for i in range(3):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % 3]
        dx, dy = bx - ax, by - ay
        ln = math.hypot(dx, dy)
        if ln < 1e-6:
            return None
        nx, ny = -dy / ln, dx / ln
        lines.append((ax + nx * inset, ay + ny * inset, dx / ln, dy / ln))
    out = []
    for i in range(3):
        x1, y1, ux1, uy1 = lines[(i - 1) % 3]
        x2, y2, ux2, uy2 = lines[i]
        det = ux1 * uy2 - uy1 * ux2
        if abs(det) < 1e-6:
            return None
        t = ((x2 - x1) * uy2 - (y2 - y1) * ux2) / det
        out.append((x1 + t * ux1, y1 + t * uy1))
    ia = (out[1][0] - out[0][0]) * (out[2][1] - out[0][1]) - (out[2][0] - out[0][0]) * (out[1][1] - out[0][1])
    if ia <= 2.0:
        return None
    return out


def subtract_warren_truss_2d(
    x_start: float,
    x_end: float,
    y_lo: float,
    y_hi: float,
    n_bays: int = 5,
    rib_mm: float = 4.8,
    fillet_r: float = 1.8,
    sketch_mode: Mode = Mode.SUBTRACT,
) -> int:
    """Add or subtract alternating filleted isosceles Warren-truss triangles inside current BuildSketch."""
    span = x_end - x_start
    half_pitch = span / (n_bays + 1)
    h = y_hi - y_lo
    cut = 0
    for i in range(n_bays):
        xa = x_start + i * half_pitch
        xb = x_start + (i + 2) * half_pitch
        xm = 0.5 * (xa + xb)
        if i % 2 == 0:
            p0, p1, p2 = (xa, y_lo), (xb, y_lo), (xm, y_hi)
        else:
            p0, p1, p2 = (xa, y_hi), (xb, y_hi), (xm, y_lo)
        inset_pts = _triangle_inset_pts(p0, p1, p2, inset=rib_mm * 0.55)
        if inset_pts is None:
            continue
        edges = [
            math.hypot(inset_pts[(k + 1) % 3][0] - inset_pts[k][0], inset_pts[(k + 1) % 3][1] - inset_pts[k][1])
            for k in range(3)
        ]
        r_safe = min(fillet_r, min(edges) * 0.24, h * 0.16)
        if r_safe < 0.8:
            continue
        tri = Polygon(*inset_pts, align=None, mode=sketch_mode)
        tri_verts = [
            v for v in tri.vertices() if any(math.hypot(v.X - px, v.Y - py) < 0.05 for px, py in inset_pts)
        ]
        if tri_verts:
            fillet(tri_verts, radius=r_safe)
        cut += 1
    return cut


def build_base_turret_plate():
    """Flat 6061-T6 (0.187") base plate: 6808-2RS bore, 4x M5 mounts, M3 witness hole."""
    t = PARAMS["t_6061_plate_mm"]
    r_base = PARAMS["base_od_mm"] / 2.0
    r_brg = PARAMS["brg_6808_od_mm"] / 2.0
    with BuildPart() as bp:
        Cylinder(radius=r_base, height=t, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Center 6808-2RS bearing housing bore
        Cylinder(radius=r_brg, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # 4x M5 tangential desk-clamp slots outside turret cheeks (zero mortise overlap!)
        rc = PARAMS["base_clamp_bolt_r_mm"]
        for ang in PARAMS["base_clamp_angles_deg"]:
            rad = math.radians(ang)
            x, y = rc * math.cos(rad), rc * math.sin(rad)
            with Locations(Pos(x, y, -0.5) * Rot(0, 0, ang + 90.0)):
                with BuildSketch(Plane.XY):
                    SlotOverall(PARAMS["base_clamp_slot_len_mm"], PARAMS["base_clamp_slot_w_mm"])
                extrude(amount=t + 2, mode=Mode.SUBTRACT)
        # M3 hex-key witness hole at q1 = 0 (+X datum)
        with Locations(Pos(42.0, 0.0, -0.5)):
            Cylinder(radius=PARAMS["witness_m3_d_mm"] / 2.0, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Asymmetric poka-yoke locating notch on turret side (+Y only)
        with Locations(Pos(0.0, r_base - 2.0, -0.5)):
            Box(12.0, 6.0, t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Real mating mortise slots for turret_side_plate bottom tabs (zero interference!)
        slot_len = PARAMS["tab_w_mm"] + 2 * PARAMS["tab_clear_mm"]
        slot_w = t + 2 * PARAMS["tab_clear_mm"]
        for side_y in (-PARAMS["turret_side_y_mm"] - t / 2.0, PARAMS["turret_side_y_mm"] + t / 2.0):
            for tx in (-26.0, 26.0):
                with Locations(Pos(tx, side_y, -0.5)):
                    Box(slot_len, slot_w, t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # G15: 2x M3 mounting holes for 25 W chassis-mount brake-chopper dump resistor (free base-plate heatsink!)
        hs_x = PARAMS["hs25_mount_offset_x_mm"]
        hs_dy = PARAMS["hs25_mount_spacing_mm"] / 2.0
        for hy in (-hs_dy, hs_dy):
            with Locations(Pos(hs_x, hy, -0.5)):
                Cylinder(radius=PARAMS["witness_m3_d_mm"] / 2.0, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_turret_side_plate():
    """Flat 6061-T6 (0.187") turret cheek plate with G3 placeholder mount & D3 idler slot."""
    t = PARAMS["t_6061_plate_mm"]
    w, h = 92.0, 118.0
    with BuildPart() as bp:
        Box(w, h, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # J2 coaxial shaft bore at top (y = +30 mm)
        with Locations(Pos(14.0, 30.0, -0.5)):
            Cylinder(radius=PARAMS["brg_f688_od_mm"] / 2.0, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # OPEN_G3 placeholder motor boss cutout (y = -24 mm, 42 mm bolt circle)
        with Locations(Pos(-16.0, -24.0, -0.5)):
            Cylinder(radius=14.0, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for ang in (0, 90, 180, 270):
                rad = math.radians(ang)
                with Locations(Pos(21.0 * math.cos(rad), 21.0 * math.sin(rad), 0.0)):
                    Cylinder(radius=2.1, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Asymmetric locked jackscrew idler slot (D3 open-belt side lock)
        with Locations(Pos(22.0, 2.0 + PARAMS["idler_asym_offset_mm"], -0.5) * Rot(0, 0, 90)):
            with BuildSketch(Plane.XY):
                SlotOverall(PARAMS["idler_slot_len_mm"], PARAMS["idler_slot_w_mm"])
            extrude(amount=t + 2, mode=Mode.SUBTRACT)
        # M3 hex-key witness hole at q2 = 0 (R = 23.0 mm -> WC angular error 0.947° < 1.0°)
        with Locations(Pos(14.0, PARAMS["j2_witness_y_mm"], -0.5)):
            Cylinder(radius=PARAMS["witness_m3_d_mm"] / 2.0, height=t + 2, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Handguard-inspired filleted triangular Warren-truss lightening bay (clear of J2/M/idler/tabs)
        with Locations(Pos(0.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                subtract_warren_truss_2d(-38.0, -10.0, 14.0, 48.0, n_bays=2, rib_mm=4.8, fillet_r=2.0, sketch_mode=Mode.ADD)
            extrude(amount=t + 2, mode=Mode.SUBTRACT)
        # Poka-yoke bottom tabs for square seating into base plate
        for tx in (-26.0, 26.0):
            with Locations(Pos(tx, -h / 2.0 - t / 2.0, t / 2.0)):
                Box(PARAMS["tab_w_mm"], t, t, mode=Mode.ADD)
    return bp.part


def build_bent_u_channel(length_mm: float, web_mm: float, flange_mm: float, split_access: bool = False):
    """5052-H32 (0.100") boxed U-channel with >=1.0t bend fillets, coaxial bores, F3 relief, witness hole & idler slot."""
    t = PARAMS["t_5052_sheet_mm"]
    r_in = PARAMS["bend_r_inner_mm"]
    r_out = r_in + t
    L_tot = length_mm + 36.0
    with BuildPart() as bp:
        # Build U-channel cross-section directly in Plane.XY: X=web, Y=flange, extrude along +Z.
        # Use implicit extrude immediately after each BuildSketch so pending_faces is cleared (0 left behind)!
        with BuildSketch(Plane.XY) as sk_outer:
            Rectangle(web_mm, flange_mm, align=(Align.CENTER, Align.MIN))
            fillet(sk_outer.vertices().group_by(Axis.Y)[0], radius=r_out)
        extrude(amount=L_tot)
        with BuildSketch(Plane.XY) as sk_inner:
            with Locations((0.0, t)):
                Rectangle(web_mm - 2 * t, flange_mm - t + 1.0, align=(Align.CENTER, Align.MIN))
            fillet(sk_inner.vertices().group_by(Axis.Y)[0], radius=r_in)
        extrude(amount=L_tot, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after U-channel extrude"
        # Map (web=X, flange=Y, len=Z) -> (len=X, web=Y, flange=Z): R = [[0,0,1],[1,0,0],[0,1,0]] = Rot(90,0,90)?
        # Verify: Rot(0,90,0) maps (x,y,z)->(z,y,-x); then Rot(90,0,0) maps (z,y,-x)->(z,x,y)!
        # Wait: in build123d A * B applies B first then A! So Rot(90, 0, 0) * Rot(0, 90, 0) gives (z, x, y).
        # Then shift X by -18.0 so J_in pivot sits at X = 0.
        bp.part = bp.part.moved(Pos(-18.0, 0.0, 0.0) * Rot(90, 0, 0) * Rot(0, 90, 0))

        bore_z = flange_mm * 0.56
        # Coaxial joint bores through both side walls (Y axis)
        for bx in (0.0, length_mm):
            with Locations(Pos(bx, 0.0, bore_z) * Rot(90, 0, 0)):
                Cylinder(radius=PARAMS["brg_f688_od_mm"] / 2.0, height=web_mm + 6, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))

        # F3 elbow fold relief notch on distal top edge with rounded 2.5 mm corners (prevents self-touch at +97 deg)
        with Locations(Pos(length_mm + 11.0, 0.0, flange_mm - 3.5) * Rot(90, 0, 0)):
            with BuildSketch(Plane.XY) as sk_f3:
                Rectangle(14.0, 8.0, align=(Align.CENTER, Align.MIN))
                fillet(sk_f3.vertices().group_by(Axis.Y)[0], radius=2.5)
            extrude(amount=web_mm / 2.0 + 2.0, both=True, mode=Mode.SUBTRACT)

        # Asymmetric D3 locked jackscrew idler slot (side wall +Y ONLY)
        with Locations(Pos(length_mm * 0.48, web_mm / 2.0 - t / 2.0, bore_z) * Rot(90, 0, 0)):
            with BuildSketch(Plane.XY):
                SlotOverall(PARAMS["idler_slot_len_mm"], PARAMS["idler_slot_w_mm"])
            extrude(amount=t + 4.0, both=True, mode=Mode.SUBTRACT)

        # M3 hex-key witness holes at q=0 alignment datum through both side walls
        with Locations(Pos(length_mm * 0.22, 0.0, flange_mm * 0.34) * Rot(90, 0, 0)):
            Cylinder(radius=PARAMS["witness_m3_d_mm"] / 2.0, height=web_mm + 6, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))

        # F2 split side-access belt inspection/replacement window (forearm) with rounded 2.5 mm corners
        if split_access:
            with Locations(Pos(length_mm * 0.50, -web_mm / 2.0, flange_mm * 0.56) * Rot(90, 0, 0)):
                with BuildSketch(Plane.XY) as sk_win:
                    Rectangle(length_mm * 0.42, flange_mm * 0.42)
                    fillet(sk_win.vertices(), radius=2.5)
                extrude(amount=t + 4.0, both=True, mode=Mode.SUBTRACT)
            # 4x M3 captive screws framing split cover plate
            for sx in (length_mm * 0.26, length_mm * 0.74):
                for sz in (flange_mm * 0.30, flange_mm * 0.82):
                    with Locations(Pos(sx, -web_mm / 2.0, sz) * Rot(90, 0, 0)):
                        Cylinder(radius=1.7, height=t + 4.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            # Note: forearm `zk0.bot` branding is specified as a fiber-laser-mark callout
            # (zero-depth surface etch — avoids 0 mm pocket corners in sheet-metal B-Rep DFM).

        # Weight-reduction / harness routing slots in web -> AR-handguard-inspired Warren-truss bay
        # (preserves >= 3t bend setback from flanges and >= 12 mm margins from coaxial bores)
        web_half_clear = (web_mm - 2.0 * t) * 0.5 - 5.5
        with Locations(Pos(0.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                subtract_warren_truss_2d(
                    22.0, length_mm - 22.0, -web_half_clear, web_half_clear,
                    n_bays=5, rib_mm=4.8, fillet_r=2.1, sketch_mode=Mode.ADD,
                )
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)

    return bp.part


def build_front_cam_bracket_12deg():
    """5052-H32 (0.100") front camera L-bracket with exact 12.0 deg down-tilt (step4_fov.py)."""
    t = PARAMS["t_5052_sheet_mm"]
    tilt = PARAMS["front_cam_tilt_deg"]
    with BuildPart() as bp:
        # Desk base foot
        Box(42.0, 36.0, t, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Upright mast tilted 12 deg forward (+X)
        with Locations(Pos(0.0, 0.0, t) * Rot(0, tilt, 0)):
            Box(t, 36.0, 56.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Camera lens clearance bore + 4x M2/M3 mounting holes
            with Locations(Pos(0.0, 0.0, 42.0) * Rot(0, 90, 0)):
                Cylinder(radius=8.5, height=t + 4.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
                for dy, dz in ((-11, -11), (-11, 11), (11, -11), (11, 11)):
                    with Locations(Pos(dz, dy, 0.0)):
                        Cylinder(radius=1.6, height=t + 4.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # 2x M5 base mounting holes
        for sx in (-13.0, 13.0):
            with Locations(Pos(sx, 0.0, -0.5)):
                Cylinder(radius=2.7, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_wrist_cam_cradle_fdm():
    """FDM PETG/PLA recessed dorsal wrist-camera shroud (non-conductive, lightweight, uniform 2.0 mm walls)."""
    t = 2.0
    w = PARAMS["wrist_cam_pcb_mm"] + 2 * t + 1.0  # 35.0 mm outer (fits cleanly on 41.82 mm J4 bridge cap)
    d = PARAMS["wrist_cam_depth_mm"] + t         # 14.0 mm outer
    h = 26.0
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk_ext:
            Rectangle(d, w)
            fillet(sk_ext.vertices(), radius=1.5)
        extrude(amount=h)
        # Hollow recessed PCB bay (zero protruding camera box!)
        with Locations(Pos(t / 2.0, 0.0, t)):
            Box(d - t + 1.0, PARAMS["wrist_cam_pcb_mm"] + 1.0, h - t + 1.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Front lens window (+X face)
        with Locations(Pos(d / 2.0, 0.0, 14.0) * Rot(0, 90, 0)):
            Cylinder(radius=7.5, height=t + 4.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # 2x M3 vertical base mounting holes matching j4_dorsal_bridge_cap_5052 (spacing +/-12 mm)
        for sy in (-12.0, 12.0):
            with Locations(Pos(0.0, sy, -0.5)):
                Cylinder(radius=1.7, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_j4_wrist_clevis_120deg():
    """5052-H32 (0.100") J4 wrist clevis sized for +120 deg inward pitch rescue & bolted inner dorsal bridge."""
    t = PARAMS["t_5052_sheet_mm"]
    r_in = PARAMS["bend_r_inner_mm"]
    r_out = r_in + t
    length_mm = PARAMS["j4_clevis_len_mm"]
    web_mm = PARAMS["j4_clevis_web_mm"]
    flange_mm = PARAMS["j4_clevis_flange_mm"]
    bx = PARAMS["j4_bridge_x_center_mm"]
    with BuildPart() as bp:
        # Clean filleted U-clevis in Plane.XY (implicit extrude clears pending_faces!)
        with BuildSketch(Plane.XY) as sk_o:
            Rectangle(web_mm, flange_mm, align=(Align.CENTER, Align.MIN))
            fillet(sk_o.vertices().group_by(Axis.Y)[0], radius=r_out)
        extrude(amount=length_mm)
        with BuildSketch(Plane.XY) as sk_i:
            with Locations((0.0, t)):
                Rectangle(web_mm - 2 * t, flange_mm - t + 1.0, align=(Align.CENTER, Align.MIN))
            fillet(sk_i.vertices().group_by(Axis.Y)[0], radius=r_in)
        extrude(amount=length_mm, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after clevis extrude"
        bp.part = bp.part.moved(Pos(-14.0, 0.0, 0.0) * Rot(90, 0, 0) * Rot(0, 90, 0))
        # J4 coaxial pivot bore (clears +120 deg swing around forearm nose!)
        with Locations(Pos(0.0, 0.0, flange_mm * 0.56) * Rot(90, 0, 0)):
            Cylinder(radius=PARAMS["brg_f688_od_mm"] / 2.0, height=web_mm + 6, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # +120 deg proximal underside relief notch (prevents forearm flange interference!)
        with Locations(Pos(-14.0, 0.0, flange_mm - 4.0) * Rot(90, 0, 0)):
            with BuildSketch(Plane.XY) as sk_rel:
                Rectangle(12.0, 10.0, align=(Align.CENTER, Align.MIN))
                fillet(sk_rel.vertices().group_by(Axis.Y)[0], radius=2.5)
            extrude(amount=web_mm / 2.0 + 2.0, both=True, mode=Mode.SUBTRACT)
        # 2x M3 distal side-wall bolt holes matching j4_dorsal_bridge_cap_5052 flanges
        with Locations(Pos(bx, 0.0, flange_mm - 8.5) * Rot(90, 0, 0)):
            Cylinder(radius=1.7, height=web_mm + 6, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # Rounded distal top corner relief for snag-free cable exit
        with Locations(Pos(length_mm - 14.0, 0.0, flange_mm) * Rot(90, 0, 0)):
            with BuildSketch(Plane.XY) as sk_dist:
                Rectangle(6.0, 6.0)
                fillet(sk_dist.vertices(), radius=2.5)
            extrude(amount=web_mm / 2.0 + 2.0, both=True, mode=Mode.SUBTRACT)
    return bp.part


def build_j4_dorsal_bridge_cap():
    """5052-H32 (0.100") inverted-U bridge cap nesting INSIDE distal J4 clevis (flush top, 0 overlap)."""
    t = PARAMS["t_5052_sheet_mm"]
    r_in = PARAMS["bend_r_inner_mm"]
    r_out = r_in + t
    length_mm = PARAMS["j4_bridge_len_mm"]
    clevis_inner_w = PARAMS["j4_clevis_web_mm"] - 2.0 * t
    outer_w = clevis_inner_w - 2.0 * PARAMS["j4_bridge_fit_clear_mm"]  # 42.62 mm (0.15 mm/side slip-fit!)
    inner_w = outer_w - 2.0 * t
    flange_h = PARAMS["j4_bridge_flange_mm"]
    with BuildPart() as bp:
        # Inverted-U cross-section built in Plane.XY (top web at Y=flange_h, flanges hang down to Y=0)
        with BuildSketch(Plane.XY) as sk_o:
            Rectangle(outer_w, flange_h, align=(Align.CENTER, Align.MIN))
            fillet(sk_o.vertices().group_by(Axis.Y)[-1], radius=r_out)
        extrude(amount=length_mm)
        with BuildSketch(Plane.XY) as sk_i:
            with Locations((0.0, -1.0)):
                Rectangle(inner_w, flange_h - t + 1.0, align=(Align.CENTER, Align.MIN))
            fillet(sk_i.vertices().group_by(Axis.Y)[-1], radius=r_in)
        extrude(amount=length_mm, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after bridge cap extrude"
        # Rotate into arm frame: X=length (centered at 0), Y=width, Z=height (flush top at Z=flange_h)
        bp.part = bp.part.moved(Pos(-length_mm / 2.0, 0.0, 0.0) * Rot(90, 0, 0) * Rot(0, 90, 0))
        # 2x M3 through-holes in downward side flanges matching J4 clevis distal holes (Z_clevis = 19.5 -> Z_cap = 14.0 - 8.5 = 5.5)
        with Locations(Pos(0.0, 0.0, flange_h - 8.5) * Rot(90, 0, 0)):
            Cylinder(radius=1.7, height=outer_w + 6.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # 2x vertical M3 mounting holes on flat top web matching wrist_cam_cradle_fdm (spacing +/-12 mm)
        for sy in (-12.0, 12.0):
            with Locations(Pos(0.0, sy, flange_h - t - 0.5)):
                Cylinder(radius=1.7, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_g11_waffle_pad_mold():
    """$2 FDM-printable mold for casting Dragon Skin 10 NV 4-corner waffle pads (G11)."""
    with BuildPart() as bp:
        # Outer mold block (68 x 38 x 10 mm — >= 3.4 mm leak-proof silicone wall around M3 pins)
        Box(68.0, 38.0, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Main pad cavity (50 x 26 x 4 mm) matching RC2 pad footprint
        with Locations(Pos(0.0, 0.0, 6.0)):
            Box(50.0, 26.0, 5.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # 4 deep corner waffle wells (18 x 10 x +2.5 mm raised grip nubs!)
        for dx, dy in ((-15.0, -8.0), (-15.0, 8.0), (15.0, -8.0), (15.0, 8.0)):
            with Locations(Pos(dx, dy, 3.5)):
                Box(18.0, 10.0, 3.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # 2x M3 alignment pin holes for lid clamping (at +/-30 mm -> 3.4 mm inner wall, 2.4 mm outer wall)
        for px in (-30.0, 30.0):
            with Locations(Pos(px, 0.0, -0.5)):
                Cylinder(radius=1.6, height=12.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_flat_dxf_profiles(out_dir: Path) -> list[str]:
    """Export clean 2D laser-cut DXF outlines for flat 6061-T6 plates (SendCutSend G6 prep)."""
    dxfs = []
    t = PARAMS["t_6061_plate_mm"]
    # Base turret plate 2D outline (1:1 parity with build_base_turret_plate)
    r_base = PARAMS["base_od_mm"] / 2.0
    rc = PARAMS["base_clamp_bolt_r_mm"]
    with BuildSketch(Plane.XY) as sk_base:
        Circle(r_base)
        Circle(PARAMS["brg_6808_od_mm"] / 2.0, mode=Mode.SUBTRACT)
        for ang in PARAMS["base_clamp_angles_deg"]:
            rad = math.radians(ang)
            with Locations(Pos(rc * math.cos(rad), rc * math.sin(rad)) * Rot(0, 0, ang + 90.0)):
                SlotOverall(PARAMS["base_clamp_slot_len_mm"], PARAMS["base_clamp_slot_w_mm"], mode=Mode.SUBTRACT)
        with Locations(Pos(0.0, r_base - 2.0)):
            Rectangle(12.0, 6.0, mode=Mode.SUBTRACT)
        for side_y in (-PARAMS["turret_side_y_mm"] - t / 2.0, PARAMS["turret_side_y_mm"] + t / 2.0):
            for tx in (-26.0, 26.0):
                with Locations(Pos(tx, side_y)):
                    Rectangle(PARAMS["tab_w_mm"] + 2 * PARAMS["tab_clear_mm"], t + 2 * PARAMS["tab_clear_mm"], mode=Mode.SUBTRACT)
        hs_x = PARAMS["hs25_mount_offset_x_mm"]
        hs_dy = PARAMS["hs25_mount_spacing_mm"] / 2.0
        for hy in (-hs_dy, hs_dy):
            with Locations(Pos(hs_x, hy)):
                Circle(PARAMS["witness_m3_d_mm"] / 2.0, mode=Mode.SUBTRACT)
        with Locations(Pos(42.0, 0.0)):
            Circle(PARAMS["witness_m3_d_mm"] / 2.0, mode=Mode.SUBTRACT)
    p_base = out_dir / "flat_6061_base_turret_plate.dxf"
    dxf_b = ExportDXF()  # defaults to Unit.MM
    dxf_b.add_shape(sk_base.sketch)
    dxf_b.write(str(p_base))
    dxfs.append(p_base.name)

    # Turret side plate 2D outline (1:1 parity with build_turret_side_plate incl. bottom tabs)
    w_s, h_s = 92.0, 118.0
    with BuildSketch(Plane.XY) as sk_side:
        Rectangle(w_s, h_s)
        for tx in (-26.0, 26.0):
            with Locations(Pos(tx, -h_s / 2.0 - t / 2.0)):
                Rectangle(PARAMS["tab_w_mm"], t, mode=Mode.ADD)
        with Locations(Pos(14.0, 30.0)):
            Circle(PARAMS["brg_f688_od_mm"] / 2.0, mode=Mode.SUBTRACT)
        with Locations(Pos(-16.0, -24.0)):
            Circle(14.0, mode=Mode.SUBTRACT)
            for ang in (0, 90, 180, 270):
                rad = math.radians(ang)
                with Locations(Pos(21.0 * math.cos(rad), 21.0 * math.sin(rad))):
                    Circle(2.1, mode=Mode.SUBTRACT)
        with Locations(Pos(22.0, 2.0 + PARAMS["idler_asym_offset_mm"]) * Rot(0, 0, 90)):
            SlotOverall(PARAMS["idler_slot_len_mm"], PARAMS["idler_slot_w_mm"], mode=Mode.SUBTRACT)
        with Locations(Pos(14.0, PARAMS["j2_witness_y_mm"])):
            Circle(PARAMS["witness_m3_d_mm"] / 2.0, mode=Mode.SUBTRACT)
        # 1:1 parity Warren-truss lightening bay matching build_turret_side_plate()
        subtract_warren_truss_2d(-38.0, -10.0, 14.0, 48.0, n_bays=2, rib_mm=4.8, fillet_r=2.0)
    p_side = out_dir / "flat_6061_turret_side_plate.dxf"
    dxf_s = ExportDXF()
    dxf_s.add_shape(sk_side.sketch)
    dxf_s.write(str(p_side))
    # Annotate dedicated non-cut laser-mark DXF layer (ignored by contour-area nesting parsers)
    try:
        import ezdxf

        doc_s = ezdxf.readfile(str(p_side))
        if "ZK0_LASER_MARK" not in doc_s.layers:
            doc_s.layers.add("ZK0_LASER_MARK", color=30)
        msp = doc_s.modelspace()
        msp.add_text(
            "zk0.bot",
            height=5.5,
            dxfattribs={"layer": "ZK0_LASER_MARK", "insert": (-34.0, 50.0)},
        )
        doc_s.saveas(str(p_side))
    except Exception:
        pass
    dxfs.append(p_side.name)
    return dxfs


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 RC2 G6 parametric CAD prototype.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/DXF/JSON")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    parts = {
        "base_turret_plate_6061": (build_base_turret_plate(), MM3_TO_KG_6061),
        "turret_side_plate_6061": (build_turret_side_plate(), MM3_TO_KG_6061),
        "upper_arm_u_channel_5052": (
            build_bent_u_channel(PARAMS["L1_upper_mm"], PARAMS["upper_web_mm"], PARAMS["upper_flange_mm"], False),
            MM3_TO_KG_5052,
        ),
        "forearm_u_channel_5052": (
            build_bent_u_channel(PARAMS["L2_forearm_mm"], PARAMS["fore_web_mm"], PARAMS["fore_flange_mm"], True),
            MM3_TO_KG_5052,
        ),
        "front_cam_bracket_12deg_5052": (build_front_cam_bracket_12deg(), MM3_TO_KG_5052),
        "j4_wrist_clevis_120deg_5052": (build_j4_wrist_clevis_120deg(), MM3_TO_KG_5052),
        "j4_dorsal_bridge_cap_5052": (build_j4_dorsal_bridge_cap(), MM3_TO_KG_5052),
        "wrist_cam_cradle_fdm": (build_wrist_cam_cradle_fdm(), 1.27e-6),  # PETG ~1270 kg/m^3
        "g11_waffle_pad_mold_fdm": (build_g11_waffle_pad_mold(), 1.24e-6),  # PLA ~1240 kg/m^3
    }

    report = {"params": PARAMS, "parts": {}, "dxfs": []}
    for name, (solid, rho) in parts.items():
        valid = bool(solid.is_valid)
        vol = float(solid.volume)
        mass_g = vol * rho * 1000.0
        bb = solid.bounding_box()
        step_p = out_dir / f"{name}.step"
        stl_p = out_dir / f"{name}.stl"
        export_step(solid, str(step_p))
        export_stl(solid, str(stl_p))
        report["parts"][name] = {
            "is_valid_brep": valid,
            "volume_mm3": round(vol, 1),
            "est_mass_g": round(mass_g, 1),
            "bbox_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        }
        assert valid, f"Invalid B-Rep generated for {name}"

    # Simple kinematic assembly STEP (q = [0,0,0,0]) — side plates seated flush on base plate (z = 4.75 mm)
    # symmetric at inner faces Y = +/-34.00 mm, and all coaxial bores sharing exact BORE_Z datum (93.75 mm)!
    t_pl = PARAMS["t_6061_plate_mm"]
    y_side = PARAMS["turret_side_y_mm"]
    j4_x = 14.0 + PARAMS["L1_upper_mm"] + PARAMS["L2_forearm_mm"]
    bore_z = 59.0 + t_pl + 30.0  # 93.75 mm exact J2 bore height of turret_side_plate
    z_upper = bore_z - PARAMS["upper_flange_mm"] * 0.56
    z_fore = bore_z - PARAMS["fore_flange_mm"] * 0.56
    z_clevis = bore_z - PARAMS["j4_clevis_flange_mm"] * 0.56
    clevis_top_z = z_clevis + PARAMS["j4_clevis_flange_mm"]
    placed = [
        parts["base_turret_plate_6061"][0],
        parts["turret_side_plate_6061"][0].moved(Pos(0.0, -y_side, 59.0 + t_pl) * Rot(90, 0, 0)),
        parts["turret_side_plate_6061"][0].moved(Pos(0.0, y_side + t_pl, 59.0 + t_pl) * Rot(90, 0, 0)),
        parts["upper_arm_u_channel_5052"][0].moved(Pos(14.0, 0.0, z_upper)),
        parts["forearm_u_channel_5052"][0].moved(Pos(14.0 + PARAMS["L1_upper_mm"], 0.0, z_fore)),
        parts["j4_wrist_clevis_120deg_5052"][0].moved(Pos(j4_x, 0.0, z_clevis)),
        parts["j4_dorsal_bridge_cap_5052"][0].moved(Pos(j4_x + PARAMS["j4_bridge_x_center_mm"], 0.0, clevis_top_z - PARAMS["j4_bridge_flange_mm"])),
        parts["wrist_cam_cradle_fdm"][0].moved(Pos(j4_x + PARAMS["j4_bridge_x_center_mm"], 0.0, clevis_top_z)),
    ]
    assy = Compound(children=placed)
    export_step(assy, str(out_dir / "tx101_g6_proto_assembly.step"))

    report["dxfs"] = build_flat_dxf_profiles(out_dir)
    (out_dir / "metrology_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
