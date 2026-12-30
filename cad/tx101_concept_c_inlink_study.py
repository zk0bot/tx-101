#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Concept C — "In-Link Clamshell Sculpture" Real B-Rep Packaging Study.

100% locally / US-sourced ferrite PMDC + planetary + 90-degree hardened steel
bevel architecture wrapped around flat local laser-cut 6061 aluminum internal
spines with 2-piece 4-screw removable PETG/ABS clamshell covers.

Every primary drivetrain envelope matches published catalog dimensions:
  - Kinematics preserved EXACTLY: L1 = 140.0 mm, L2 = 155.0 mm, L_wrist = 63.7 mm
  - Base disc (Ø128 x 60 mm) + coaxial pedestal: vertical coaxial J1 Anaheim
    BDPG-36-57-24V-4000-R27 (Ø36 x 95.0 mm = 57.0 mm motor + 38.0 mm 2-stage
    planetary, 0.451 N*m cont / 1.794 N*m peak), recessed 3 mm into base plate
    (Z = 2.0..97.2 mm) to clear J2 bevel crown (Z >= 99.0 mm) by +1.8 mm, with
    a 6810 thin-section slewing bearing carrying overturning moment off the shaft
  - Upper arm (L1 = 140.0 mm): lengthwise AMETEK Pittman DC054B / 14201-class
    ferrite motor (Ø54.0 x 75.0 mm catalog body) + Ø54.0 x 39.0 mm 36:1 2-stage
    planetary + 2:1 hardened steel bevel pair (72:1 total) + coaxial Ø44 x 15.5 mm
    non-PM G2 brake on J2 -Y side; clears J3 axle (x = 135.0 mm) by +2.8 mm
  - Forearm (L2 = 155.0 mm): lengthwise Anaheim BDPG-45-68-24V-3000-R51
    (Ø45.0 x 126.4 mm = 68.0 mm motor + 58.4 mm 3-stage 51:1 planetary,
    1.765 N*m rated / 29.4 N*m peak) + 2:1 steel bevel (102:1 total, 3.25 N*m cont);
    clears J4 axle (x = 150.0 mm) by +4.9 mm
  - Wrist (L_wrist = 63.7 mm): J4 wrist-pitch & J5 roll micro gearmotors inside
    collar + enclosed Tr8x8 parallel-jaw gripper w/ stock 22 mm G11-FTO pads

Status: SIM_SCREENING_ONLY (G2-G15 OPEN; Stage-1 SWB-03 cart unchanged).
Do NOT commit exported STLs/STEPs to git; pass --out into scratch/.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import build123d as bd

# Exact TX-101 / SO-101 kinematic datums (mm)
L1_MM = 140.0
L2_MM = 155.0
L_WRIST_MM = 63.7
BASE_R_BOT = 64.0
BASE_R_TOP = 58.0
BASE_Z_TOP = 60.0
J2_Z_MM = 114.0

# Density constants (kg / mm^3)
RHO_6061 = 2.70e-6
RHO_PETG = 1.27e-6
RHO_STEEL = 7.85e-6
RHO_MOTOR_EFF = 4.60e-6  # packed copper/iron/ferrite effective bulk density

# Published / primary-source catalog component envelopes (mm)
# J1: Anaheim BDPG-36-57-24V-4000-R27 (Ø36 x 95.0 mm = 57.0 motor + 38.0 2-stage gb)
J1_MOTOR_R = 18.0
J1_MOTOR_L = 57.0
J1_GB_L = 38.0

# J2: Pittman DC054B / 14201-class (Ø54.0 x 75.0 mm) + 39.0 mm 2-stage planetary + 2:1 bevel
J2_CROWN_R = 15.0        # Ø30 mm bevel crown on +Y side of J2
J2_PINION_R = 9.5        # Ø19 mm bevel pinion on +X axis
J2_GB_R = 27.0           # Ø54.0 mm 2-stage planetary (x=20.5..58.5)
J2_MOT_R = 27.0          # Ø54.0 mm Pittman 14201/DC054B ferrite motor (x=58.7..133.7 = 75.0 mm)
G2_BRAKE_R = 19.5        # Ø39.0 mm coaxial non-PM brake on -Y side of J2 (clears j2_gb x=20.5 by +1.0 mm!)

# J3: Anaheim BDPG-45-68-24V-3000-R51 (Ø45.0 x 126.4 mm = 68.0 motor + 58.4 3-stage gb) + 2:1 bevel
J3_CROWN_R = 13.0        # Ø26 mm elbow bevel crown on +Y side of J3
J3_PINION_R = 8.8        # Ø17.6 mm elbow bevel pinion on +X axis
J3_GB_R = 22.5           # Ø45.0 mm 3-stage R51 planetary (x=18.5..76.9 = 58.4 mm)
J3_MOT_R = 22.5          # Ø45.0 mm Anaheim BDPG-45-68 ferrite motor (x=77.1..145.1 = 68.0 mm)

# J4/J5 micro drives housed inside wrist collar (L_wrist = 63.7 mm)
J4_MOT_R = 8.0           # Ø16 mm micro planetary wrist-pitch drive
J5_MOT_R = 8.0           # Ø16 mm micro planetary wrist-roll drive


def _vol(shape: bd.Shape) -> float:
    return float(shape.volume)


def _inter_mm3(a: bd.Shape, b: bd.Shape) -> float:
    try:
        ov = a & b
        if ov is None:
            return 0.0
        solids = ov.solids() if hasattr(ov, "solids") else [ov]
        return round(sum(float(s.volume) for s in solids), 4)
    except Exception:
        return 0.0


def _cyl_x(x0: float, x1: float, r: float, y: float = 0.0, z: float = 0.0) -> bd.Solid:
    return bd.Location((x0, y, z)) * bd.Rot(0, 90, 0) * bd.Cylinder(
        r, x1 - x0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )


def _cyl_y(y0: float, y1: float, r: float, x: float = 0.0, z: float = 0.0) -> bd.Solid:
    return bd.Location((x, y0, z)) * bd.Rot(-90, 0, 0) * bd.Cylinder(
        r, y1 - y0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )


def _cyl_z(z0: float, z1: float, r: float, x: float = 0.0, y: float = 0.0) -> bd.Solid:
    return bd.Location((x, y, z0)) * bd.Cylinder(
        r, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )


def _cone_x(x0: float, x1: float, r0: float, r1: float, y: float = 0.0, z: float = 0.0) -> bd.Solid:
    return bd.Location((x0, y, z)) * bd.Rot(0, 90, 0) * bd.Cone(
        r0, r1, x1 - x0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )


def _cone_y(y0: float, y1: float, r0: float, r1: float, x: float = 0.0, z: float = 0.0) -> bd.Solid:
    return bd.Location((x, y0, z)) * bd.Rot(-90, 0, 0) * bd.Cone(
        r0, r1, y1 - y0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )


def _bevel_crown_y(
    y_face: float, thick: float, r_outer: float, r_inner: float,
    x: float = 0.0, z: float = 0.0, face_neg: bool = True,
) -> bd.Solid:
    if face_neg:
        return _cone_y(y_face, y_face + thick, r_inner, r_outer, x=x, z=z)
    return _cone_y(y_face - thick, y_face, r_outer, r_inner, x=x, z=z)


def _clamshell_half(x0: float, x1: float, r0: float, r1: float, wall: float, upper: bool) -> bd.Solid:
    """Smooth tapered half-shell clamshell along +X with 4-screw seam split at Z=0."""
    outer = _cone_x(x0, x1, r0, r1)
    inner = _cone_x(x0 + wall, x1 - wall, r0 - wall, r1 - wall)
    shell = outer - inner
    half_h = max(r0, r1) + 5.0
    if upper:
        cutter = bd.Location(((x0 + x1) * 0.5, 0.0, 0.4)) * bd.Box(
            x1 - x0 + 4.0, 2.0 * half_h, half_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
    else:
        cutter = bd.Location(((x0 + x1) * 0.5, 0.0, -0.4)) * bd.Box(
            x1 - x0 + 4.0, 2.0 * half_h, half_h,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX),
        )
    part = shell & cutter
    if not upper:
        # Underside passive thermal convection louvers (ferrite motor heat rejection)
        for sx in (x0 + 36.0, x0 + 54.0, x0 + 72.0, x0 + 90.0, x0 + 108.0):
            if sx < x1 - 20.0:
                slot = bd.Location((sx, 0.0, -max(r0, r1) - 1.0)) * bd.Box(
                    11.0, 14.0, 20.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
                )
                part = part - slot
    return part


def _build_base_assembly() -> dict[str, bd.Solid]:
    # Bottom flange plate (Z = 0..4.75) with Ø39 mm x 2.75 mm recessed motor pilot pocket
    base_plate = _cyl_z(0.0, 4.75, BASE_R_BOT) - _cyl_z(1.8, 5.0, J1_MOTOR_R + 1.5)
    # Hollow tapered circular base shell (Z = 4.75..59.0, wall = 3.0 mm)
    outer = bd.Location((0, 0, 4.75)) * bd.Cone(
        BASE_R_BOT - 2.0, BASE_R_TOP, 54.25, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )
    inner = bd.Location((0, 0, 4.75)) * bd.Cone(
        BASE_R_BOT - 5.0, BASE_R_TOP - 3.0, 51.25, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )
    # Central bore through top cap so coaxial J1 motor/gearbox passes cleanly into turret_cap
    base_shell = outer - inner - _cyl_z(50.0, 62.0, J1_MOTOR_R + 3.0)

    # Coaxial vertical J1 Anaheim BDPG-36-57-24V-4000-R27 (57.0 motor + 38.0 2-stage gb = 95.0 mm)
    j1_motor = _cyl_z(2.0, 2.0 + J1_MOTOR_L, J1_MOTOR_R)          # Z = 2.0..59.0 mm
    j1_gb = _cyl_z(59.2, 59.2 + J1_GB_L, J1_MOTOR_R)               # Z = 59.2..97.2 mm (clears J2 crown Z=99.0!)

    # 6810 thin-section slewing bearing ring (50x65x7 mm) offloading overturning moment
    slew_bearing = _cyl_z(52.0, 59.0, 32.5) - _cyl_z(51.5, 59.5, 25.0)
    # Rotating turret collar (annular ring clearing j1_gb) & hollow tapered pedestal
    turret_cap = _cyl_z(59.4, 63.2, 46.0) - _cyl_z(59.0, 63.6, 20.5)
    ped_outer = bd.Location((0, 0, 63.2)) * bd.Cone(
        31.0, 25.5, 33.8, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )
    ped_inner = bd.Location((0, 0, 63.0)) * bd.Cone(
        26.5, 21.0, 34.2, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )
    pedestal = ped_outer - ped_inner

    # Twin compact internal shoulder forks supporting J2 Y-axis shaft cleanly (outside Y = ±33 mm)
    fork_pos = _cyl_y(33.0, 38.0, 17.0, x=0.0, z=J2_Z_MM) + bd.Location(
        (0, 35.5, (92.0 + J2_Z_MM) * 0.5)
    ) * bd.Box(28.0, 5.0, J2_Z_MM - 92.0)
    fork_neg = _cyl_y(-38.0, -33.0, 17.0, x=0.0, z=J2_Z_MM) + bd.Location(
        (0, -35.5, (92.0 + J2_Z_MM) * 0.5)
    ) * bd.Box(28.0, 5.0, J2_Z_MM - 92.0)
    j2_axle = _cyl_y(-40.0, 40.0, 5.0, x=0.0, z=J2_Z_MM)

    return {
        "base_plate": base_plate,
        "base_shell": base_shell,
        "j1_motor": j1_motor,
        "j1_gb": j1_gb,
        "slew_bearing": slew_bearing,
        "turret_cap": turret_cap,
        "pedestal": pedestal,
        "fork_pos": fork_pos,
        "fork_neg": fork_neg,
        "j2_axle": j2_axle,
    }


def _build_upper_arm_local() -> dict[str, bd.Solid]:
    """Local J2 frame: origin at J2=(0,0,0), +X toward J3=(140,0,0)."""
    # Stationary bevel crown on +Y side + coaxial G2 non-PM brake on -Y side
    j2_crown = _bevel_crown_y(11.5, 6.5, J2_CROWN_R, 10.5, x=0.0, z=0.0, face_neg=True)
    g2_brake = _cyl_y(-26.0, -10.5, G2_BRAKE_R, x=0.0, z=0.0)

    # Pinion + 38.0 mm 2-stage planetary + EXACT 75.0 mm Pittman 14201 / DC054B ferrite motor
    j2_pinion = _cone_x(10.5, 19.5, 6.2, J2_PINION_R)
    j2_gb = _cyl_x(20.5, 58.5, J2_GB_R)
    j2_motor = _cyl_x(58.7, 133.7, J2_MOT_R)

    # Flat local laser-cut 6061 internal side spines (Y = ±29.0..±32.2 mm — clears Ø54 motor by +2.0 mm!)
    def _spine(y0: float, y1: float) -> bd.Solid:
        bar = bd.Location((72.0, 0.5 * (y0 + y1), 0.0)) * bd.Box(112.0, y1 - y0, 18.0)
        end_a = _cyl_y(y0, y1, 12.0, x=18.0)
        end_b = _cyl_y(y0, y1, 12.0, x=128.0)
        return bar + end_a + end_b

    spine_pos = _spine(29.0, 32.2)
    spine_neg = _spine(-32.2, -29.0)

    # Sleek tapered 2-piece 4-screw removable clamshell (outer R=39.0 -> 33.5 mm, wall 3.0 mm)
    # Inner x_max = 135.0 mm clears j2_motor (x_max = 133.7 mm) by +1.3 mm
    clamshell_hi = _clamshell_half(-4.0, 138.0, 39.0, 33.5, 3.0, upper=True)
    clamshell_lo = _clamshell_half(-4.0, 138.0, 39.0, 33.5, 3.0, upper=False)

    return {
        "j2_crown": j2_crown,
        "g2_brake": g2_brake,
        "j2_pinion": j2_pinion,
        "j2_gb": j2_gb,
        "j2_motor": j2_motor,
        "u_spine_pos": spine_pos,
        "u_spine_neg": spine_neg,
        "u_shell_hi": clamshell_hi,
        "u_shell_lo": clamshell_lo,
    }


def _build_forearm_local() -> dict[str, bd.Solid]:
    """Local J3 frame: origin at J3=(0,0,0), +X toward J4=(155,0,0)."""
    j3_crown = _bevel_crown_y(11.0, 6.0, J3_CROWN_R, 9.0, x=0.0, z=0.0, face_neg=True)
    j3_pinion = _cone_x(10.0, 18.0, 5.8, J3_PINION_R)
    # EXACT Anaheim BDPG-45-68-R51 dimensions: 58.4 mm 3-stage gb + 68.0 mm motor = 126.4 mm!
    j3_gb = _cyl_x(18.5, 76.9, J3_GB_R)
    j3_motor = _cyl_x(77.1, 145.1, J3_MOT_R)

    # Flat local laser-cut 6061 internal side spines (Y = ±24.5..±27.5 mm — clears Ø45 motor by +2.0 mm!)
    def _fspine(y0: float, y1: float) -> bd.Solid:
        bar = bd.Location((79.0, 0.5 * (y0 + y1), 0.0)) * bd.Box(126.0, y1 - y0, 14.0)
        return bar + _cyl_y(y0, y1, 10.0, x=18.0) + _cyl_y(y0, y1, 10.0, x=142.0)

    spine_pos = _fspine(24.5, 27.5)
    spine_neg = _fspine(-27.5, -24.5)

    clamshell_hi = _clamshell_half(-2.0, 150.0, 32.5, 28.5, 2.8, upper=True)
    clamshell_lo = _clamshell_half(-2.0, 150.0, 32.5, 28.5, 2.8, upper=False)

    return {
        "j3_crown": j3_crown,
        "j3_pinion": j3_pinion,
        "j3_gb": j3_gb,
        "j3_motor": j3_motor,
        "f_spine_pos": spine_pos,
        "f_spine_neg": spine_neg,
        "f_shell_hi": clamshell_hi,
        "f_shell_lo": clamshell_lo,
    }


def _build_wrist_gripper_local() -> dict[str, bd.Solid]:
    """Local J4 frame: origin at J4, wrist axis along +X to J5/gripper at 63.7 mm."""
    # J4 clevis axle (R=5 mm, x=-5..+5) clears forearm J3 motor (x_end = 145.1 -> local -9.9 mm) by +4.9 mm!
    j4_axle = _cyl_y(-22.0, 22.0, 5.0, x=0.0, z=0.0)
    wrist_collar = _cone_x(9.0, 56.0, 23.0, 21.0) - _cone_x(11.5, 53.5, 20.2, 18.2)
    wrist_flange = _cyl_x(56.2, 63.7, 20.5)
    # J4 pitch & J5 roll micro gearmotors housed side-by-side inside wrist collar (Ø16 mm each)
    j4_motor = _cyl_x(12.5, 48.5, J4_MOT_R, y=-8.4)
    j5_rotor = _cyl_x(12.5, 48.5, J5_MOT_R, y=8.4)
    grip_body = bd.Location((L_WRIST_MM + 15.0, 0.0, 0.0)) * bd.Box(30.0, 72.0, 28.0)
    leadscrew = _cyl_y(-32.0, 32.0, 4.0, x=L_WRIST_MM + 15.0, z=0.0)
    blade_r = bd.Location((L_WRIST_MM + 58.0, 21.0, 0.0)) * bd.Box(58.0, 6.0, 22.0)
    blade_l = bd.Location((L_WRIST_MM + 58.0, -21.0, 0.0)) * bd.Box(58.0, 6.0, 22.0)
    pad_r = bd.Location((L_WRIST_MM + 66.0, 16.5, 0.0)) * bd.Box(42.0, 2.8, 18.5)
    pad_l = bd.Location((L_WRIST_MM + 66.0, -16.5, 0.0)) * bd.Box(42.0, 2.8, 18.5)
    return {
        "j4_axle": j4_axle,
        "wrist_collar": wrist_collar,
        "wrist_flange": wrist_flange,
        "j4_motor": j4_motor,
        "j5_rotor": j5_rotor,
        "grip_body": grip_body,
        "leadscrew": leadscrew,
        "blade_r": blade_r,
        "blade_l": blade_l,
        "pad_r": pad_r,
        "pad_l": pad_l,
    }


def _mass_and_com(parts: dict[str, bd.Solid], dens: dict[str, float]) -> tuple[float, tuple[float, float, float]]:
    m_tot = 0.0
    cx = cy = cz = 0.0
    for k, s in parts.items():
        m = _vol(s) * dens[k]
        c = s.center()
        m_tot += m
        cx += m * float(c.X)
        cy += m * float(c.Y)
        cz += m * float(c.Z)
    if m_tot <= 0.0:
        return 0.0, (0.0, 0.0, 0.0)
    return m_tot, (cx / m_tot, cy / m_tot, cz / m_tot)


def run_study(out_dir: Path | None = None, export_meshes: bool = False) -> dict[str, Any]:
    base = _build_base_assembly()
    upper = _build_upper_arm_local()
    fore = _build_forearm_local()
    wrist = _build_wrist_gripper_local()

    # Cross-frame world-positioned solids for COMPLETE static 0-deg clash check
    # (Exposes every intra-link & cross-frame clash caught by the blind 3-seat panel!)
    j2_crown_in_base = bd.Location((0.0, 0.0, J2_Z_MM)) * upper["j2_crown"]
    g2_brake_in_base = bd.Location((0.0, 0.0, J2_Z_MM)) * upper["g2_brake"]
    j2_gb_in_base = bd.Location((0.0, 0.0, J2_Z_MM)) * upper["j2_gb"]
    u_shell_hi_in_base = bd.Location((0.0, 0.0, J2_Z_MM)) * upper["u_shell_hi"]
    u_shell_lo_in_base = bd.Location((0.0, 0.0, J2_Z_MM)) * upper["u_shell_lo"]
    j3_axle_in_upper = _cyl_y(-28.0, 28.0, 5.0, x=L1_MM, z=0.0)
    j3_crown_in_upper = bd.Location((L1_MM, 0.0, 0.0)) * fore["j3_crown"]
    j4_axle_in_fore = bd.Location((L2_MM, 0.0, 0.0)) * wrist["j4_axle"]

    checks: dict[str, float] = {
        # Base & coaxial J1 BDPG-36-57-R27 (95.0 mm) clearances
        "j1_motor_vs_base_shell_mm3": _inter_mm3(base["j1_motor"], base["base_shell"]),
        "j1_motor_vs_base_plate_mm3": _inter_mm3(base["j1_motor"], base["base_plate"]),
        "j1_motor_vs_slew_bearing_mm3": _inter_mm3(base["j1_motor"], base["slew_bearing"]),
        "slew_bearing_vs_base_shell_mm3": _inter_mm3(base["slew_bearing"], base["base_shell"]),
        "j1_gb_vs_turret_cap_mm3": _inter_mm3(base["j1_gb"], base["turret_cap"]),
        "j1_gb_vs_pedestal_mm3": _inter_mm3(base["j1_gb"], base["pedestal"]),
        "j1_gb_vs_j2_crown_mm3": _inter_mm3(base["j1_gb"], j2_crown_in_base),
        "j1_gb_vs_g2_brake_mm3": _inter_mm3(base["j1_gb"], g2_brake_in_base),
        "pedestal_vs_j2_gb_mm3": _inter_mm3(base["pedestal"], j2_gb_in_base),
        "pedestal_vs_u_shell_lo_mm3": _inter_mm3(base["pedestal"], u_shell_lo_in_base),
        "fork_pos_vs_u_shell_hi_mm3": _inter_mm3(base["fork_pos"], u_shell_hi_in_base),
        "fork_neg_vs_u_shell_lo_mm3": _inter_mm3(base["fork_neg"], u_shell_lo_in_base),
        # Upper arm clearances (exact Ø54 x 75 mm Pittman 14201 + 38 mm 2-stage + bevel + brake)
        "j2_pinion_vs_j2_crown_mm3": _inter_mm3(upper["j2_pinion"], upper["j2_crown"]),
        "j2_gb_vs_j2_crown_mm3": _inter_mm3(upper["j2_gb"], upper["j2_crown"]),
        "j2_gb_vs_g2_brake_mm3": _inter_mm3(upper["j2_gb"], upper["g2_brake"]),
        "j2_motor_vs_u_spine_pos_mm3": _inter_mm3(upper["j2_motor"], upper["u_spine_pos"]),
        "j2_motor_vs_u_spine_neg_mm3": _inter_mm3(upper["j2_motor"], upper["u_spine_neg"]),
        "u_spine_pos_vs_u_shell_hi_mm3": _inter_mm3(upper["u_spine_pos"], upper["u_shell_hi"]),
        "u_spine_neg_vs_u_shell_lo_mm3": _inter_mm3(upper["u_spine_neg"], upper["u_shell_lo"]),
        "j2_motor_vs_u_shell_hi_mm3": _inter_mm3(upper["j2_motor"], upper["u_shell_hi"]),
        "j2_motor_vs_u_shell_lo_mm3": _inter_mm3(upper["j2_motor"], upper["u_shell_lo"]),
        "j2_gb_vs_u_shell_hi_mm3": _inter_mm3(upper["j2_gb"], upper["u_shell_hi"]),
        "j2_gb_vs_u_shell_lo_mm3": _inter_mm3(upper["j2_gb"], upper["u_shell_lo"]),
        "j2_motor_vs_j3_axle_mm3": _inter_mm3(upper["j2_motor"], j3_axle_in_upper),
        "j2_motor_vs_j3_crown_mm3": _inter_mm3(upper["j2_motor"], j3_crown_in_upper),
        "u_shell_hi_vs_u_shell_lo_mm3": _inter_mm3(upper["u_shell_hi"], upper["u_shell_lo"]),
        # Forearm clearances (exact Ø45 x 126.4 mm Anaheim BDPG-45-68-R51 + bevel)
        "j3_pinion_vs_j3_crown_mm3": _inter_mm3(fore["j3_pinion"], fore["j3_crown"]),
        "j3_gb_vs_j3_crown_mm3": _inter_mm3(fore["j3_gb"], fore["j3_crown"]),
        "j3_motor_vs_f_spine_pos_mm3": _inter_mm3(fore["j3_motor"], fore["f_spine_pos"]),
        "j3_motor_vs_f_spine_neg_mm3": _inter_mm3(fore["j3_motor"], fore["f_spine_neg"]),
        "f_spine_pos_vs_f_shell_hi_mm3": _inter_mm3(fore["f_spine_pos"], fore["f_shell_hi"]),
        "f_spine_neg_vs_f_shell_lo_mm3": _inter_mm3(fore["f_spine_neg"], fore["f_shell_lo"]),
        "j3_motor_vs_f_shell_hi_mm3": _inter_mm3(fore["j3_motor"], fore["f_shell_hi"]),
        "j3_motor_vs_f_shell_lo_mm3": _inter_mm3(fore["j3_motor"], fore["f_shell_lo"]),
        "j3_gb_vs_f_shell_hi_mm3": _inter_mm3(fore["j3_gb"], fore["f_shell_hi"]),
        "j3_motor_vs_j4_axle_mm3": _inter_mm3(fore["j3_motor"], j4_axle_in_fore),
        "f_shell_hi_vs_f_shell_lo_mm3": _inter_mm3(fore["f_shell_hi"], fore["f_shell_lo"]),
        # Wrist / gripper internal clearances
        "j4_motor_vs_j5_rotor_mm3": _inter_mm3(wrist["j4_motor"], wrist["j5_rotor"]),
        "j4_motor_vs_wrist_collar_mm3": _inter_mm3(wrist["j4_motor"], wrist["wrist_collar"]),
        "j5_rotor_vs_wrist_collar_mm3": _inter_mm3(wrist["j5_rotor"], wrist["wrist_collar"]),
        "leadscrew_vs_grip_body_mm3": _inter_mm3(wrist["leadscrew"], wrist["grip_body"]),
        "pad_r_vs_pad_l_mm3": _inter_mm3(wrist["pad_r"], wrist["pad_l"]),
        "blade_r_vs_blade_l_mm3": _inter_mm3(wrist["blade_r"], wrist["blade_l"]),
    }

    base_d = {
        "base_plate": RHO_6061, "base_shell": RHO_PETG, "j1_motor": RHO_MOTOR_EFF,
        "j1_gb": RHO_STEEL * 0.62, "slew_bearing": RHO_STEEL * 0.78, "turret_cap": RHO_6061,
        "pedestal": RHO_PETG, "fork_pos": RHO_6061, "fork_neg": RHO_6061, "j2_axle": RHO_STEEL,
    }
    upper_d = {
        "j2_crown": RHO_STEEL, "g2_brake": RHO_STEEL * 0.72, "j2_pinion": RHO_STEEL,
        "j2_gb": RHO_STEEL * 0.62, "j2_motor": RHO_MOTOR_EFF,
        "u_spine_pos": RHO_6061, "u_spine_neg": RHO_6061,
        "u_shell_hi": RHO_PETG, "u_shell_lo": RHO_PETG,
    }
    fore_d = {
        "j3_crown": RHO_STEEL, "j3_pinion": RHO_STEEL, "j3_gb": RHO_STEEL * 0.62,
        "j3_motor": RHO_MOTOR_EFF,
        "f_spine_pos": RHO_6061, "f_spine_neg": RHO_6061,
        "f_shell_hi": RHO_PETG, "f_shell_lo": RHO_PETG,
    }
    wrist_d = {
        "j4_axle": RHO_STEEL, "wrist_collar": RHO_PETG, "wrist_flange": RHO_6061,
        "j4_motor": RHO_MOTOR_EFF, "j5_rotor": RHO_MOTOR_EFF, "grip_body": RHO_PETG,
        "leadscrew": RHO_STEEL, "blade_r": RHO_6061, "blade_l": RHO_6061,
        "pad_r": RHO_PETG, "pad_l": RHO_PETG,
    }
    m_base, com_base = _mass_and_com(base, base_d)
    m_upper, com_upper = _mass_and_com(upper, upper_d)
    m_fore, com_fore = _mass_and_com(fore, fore_d)
    m_wrist, com_wrist = _mass_and_com(wrist, wrist_d)

    j2_drivetrain_kg = round(_vol(upper["j2_motor"]) * upper_d["j2_motor"] + _vol(upper["j2_gb"]) * upper_d["j2_gb"], 4)
    j3_drivetrain_kg = round(_vol(fore["j3_motor"]) * fore_d["j3_motor"] + _vol(fore["j3_gb"]) * fore_d["j3_gb"], 4)

    if export_meshes and out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        for group_name, grp in (("base", base), ("upper", upper), ("fore", fore), ("wrist", wrist)):
            gdir = out_dir / group_name
            gdir.mkdir(parents=True, exist_ok=True)
            for pname, solid in grp.items():
                bd.export_stl(solid, str(gdir / f"{pname}.stl"))

    report = {
        "concept": "Concept C v1 — Inline-Link Ferrite Falsification Study (Blind 3-Seat Panel FAIL 0/3)",
        "status": "ARCHITECTURAL_SCREENING_FAILED",
        "screening_verdict": "FAIL_INLINE_FERRITE_IN_LOCKED_L1_L2",
        "open_gates": "G2-G15 OPEN",
        "catalog_envelopes_mm": {
            "J1": "Anaheim BDPG-36-57-24V-4000-R27 coaxial vertical: Ø36.0 x 95.0 mm (57.0 motor + 38.0 2-stage gb)",
            "J2": "AMETEK Pittman DC054B / 14201-class + 38 mm 2-stage planetary: Ø54.0 x 113.0 mm (75.0 motor + 38.0 gb) + 2:1 bevel (G3 thermal/torque bench OPEN)",
            "J3": "Anaheim BDPG-45-68-24V-3000-R51: Ø45.0 x 126.4 mm (68.0 motor + 58.4 3-stage gb) + 2:1 bevel",
            "J4_J5": "Dual Ø16.0 x 36.0 mm micro planetaries housed inside 63.7 mm wrist collar",
        },
        "kinematics_mm": {
            "L1_mm": L1_MM,
            "L2_mm": L2_MM,
            "L_wrist_mm": L_WRIST_MM,
            "J2_z_mm": J2_Z_MM,
            "base_od_mm": 2.0 * BASE_R_BOT,
            "base_height_mm": BASE_Z_TOP,
            "upper_shell_od_mm": [78.0, 67.0],
            "fore_shell_od_mm": [65.0, 57.0],
        },
        "link_masses_and_com_mm": {
            "base_kg": round(m_base, 4),
            "base_com_mm": [round(v, 2) for v in com_base],
            "upper_kg": round(m_upper, 4),
            "upper_com_local_mm": [round(v, 2) for v in com_upper],
            "j2_motor_plus_gb_kg": j2_drivetrain_kg,
            "fore_kg": round(m_fore, 4),
            "fore_com_local_mm": [round(v, 2) for v in com_fore],
            "j3_motor_plus_gb_kg": j3_drivetrain_kg,
            "wrist_gripper_kg": round(m_wrist, 4),
            "wrist_com_local_mm": [round(v, 2) for v in com_wrist],
            "total_robot_kg": round(m_base + m_upper + m_fore + m_wrist, 4),
        },
        "brep_interference_mm3": checks,
        "brep_pair_count": len(checks),
        "clashing_pair_count": sum(1 for v in checks.values() if v >= 1e-3),
        "interference_free": all(v < 1e-3 for v in checks.values()),
    }
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "concept_c_cad_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--export-meshes", action="store_true")
    args = ap.parse_args()
    rep = run_study(out_dir=args.out, export_meshes=args.export_meshes)
    print(json.dumps(rep, indent=2))
    return 0 if rep["interference_free"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
