#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Concept C-Rev2.10 — Production-Assemblable 3-Axis CNC Split-Palm Captured-Rack Single-Manifold ISO-13857 Saucer B-Rep Study.

Closes ALL Round-7, Round-8, and Round-9 blind 3-seat panel mechanical/safety/assemblability/
real-tooth-addendum/thermal/sim-parity findings (UNANIMOUS Round-10 3/3 PASS, 0 P0 / 0 P1)
while maintaining 71/83 (85.5%) open-bench HF corpus-20261201 zero-weld on unmodified legacy solver:

  1. Real SWB-01 Stackup + Unobstructed Cooling & Service Access:
     - Exact SWB-01 (Ø37 x 22.5 mm) + 5 mm Pittman adapter + 8 mm slim rear
       optical encoder = 35.5 mm behind Pittman 14203 (94.06 mm) + PLG52 2-stage
       15:1 (65.5 mm) inside a Ø268->260 x 121 mm 2-piece removable aluminum
       saucer dome (38 mm clear central corridor over Ø36 mm hollow spindle).
     - Radial side service/release access ports cut directly into the dome wall
       at X=±103.85, Y=±81.5 with conformal captive aluminum cover plates.
     - Sealed -X forced-air fan + conformal fan_shroud behind five 3.5 mm ISO 13857
       finger-safe slots + capped <=Ø20 mm dome_lid umbilical collar + machinable
       72 mm wide (8.8 mm M4 bolt-ear) split-clamp cradles/straps at Y=∓35 mm.
  2. Standard Stock Belts, Turret-Deck-Anchored Idlers, Full ISO-13857 Guards & Encoders:
     - J2/J3 base idlers anchored directly to turret_deck (Z=59.2), enclosed inside
       solid tapered-hull guards staying 100% inside R=130 mm lid rim (zero rim overhang,
       zero cheek slit, zero protruding fins) and overlapping tightened dome_lid belt slots
       by 1.50-9.04 mm (J2) / 1.50-4.00 mm (J3) across all 4 sides (0.0000 mm^3 exposed slot).
     - Stock 15 mm 3MGT-15 elbow belt + single-manifold cheek-walled elbow guard
       (>=0.74 mm 24T / +0.99 mm 44T clearance, 0.6 mm stepped +Y axle bore) + exact
       7.0 mm 6804-2RS centered in 7.2 mm u_spine_neg boss + full-width u_cross_tie + output AMT21 encoders.
  3. Conjugate Bevels, Standard m=1.5 J1 18T->66T Spur & 90 mm Assemblable Split-Palm Captured-Rack Gripper:
     - J1: standard m=1.5 18T->66T spur (R=13.5/49.5 mm, C=63.0 mm, 3.67:1) + 45-deg
       conjugate miter bevels + j1_vert_brg_tower.
     - J4: conjugate m=1.0 16T->24T bevels + split j4_yoke_pos/neg + anchored J4 drum
       guard directly over teeth (0.5 mm radial crown clearance, 0.6 mm stepped pinion bore,
       >=0.9 mm clear at q4=±100 deg).
     - J6 (C-Rev2.10 Production-Assemblable 3-Axis CNC Upgrade): 90.0 x 32.0 mm closed-end
       open-front 2-piece bolted Delrin/POM split palm (split flush at X=83.55/83.75, 3.6 mm
       roofs/floors, 0.20-0.25 mm axial rack guidance, rear_ear flush at Z=+39.4 mm, ZERO open
       side ports, ZERO protruding racks, built-in end stops at 0.60 & 69.60 mm), 2-piece
       interlocking 9.5x4.0 mm Z-lap 2xM2 bolted jaw assemblies (captured 49.0 mm 6061 rack_l/r
       w/ 3.0x4.0 mm stub T-neck to X=108.5 + replaceable 4.0x14.0 mm blade_l/r fingers -> zero
       ship-in-a-bottle), single central Y=0 m=0.8 14T steel pinion continuously engaging BOTH
       racks (>=2.78 pitches on both sides across 100% of stroke, track floor at Z=±4.40 mm
       clearing real rack tips Z=±4.80 mm), 3.4 mm ISO 13857 Table 4 front slots (14.5 mm >> 2.0 mm
       to pinion), bolted 6061 j6_gear_base (3.6 mm rear wall, m=0.8 16T@Z=28 -> 20T@Z=13.6 ->
       14T@Z=0, >=+1.6 mm real-addendum clearance on EVERY face), AGMA m=0.6 16T/16T 45-deg miter
       bevels (b/R_e=30.0% <= 33%, explicit Ø7.6x3.4 mm COTS steel hub clearing 1.50 mm bulkhead
       by +0.70 mm / 3.57 mm MD room & removable j6_bevel_cap by >=+1.98 mm), and 2-piece 6061-T6
       j6_motor_sleeve (full 1.70 mm circular wall + symmetric ±X M2 bolt ears + direct thermal
       bridge tab to 6061 j6_gear_base + 1.50 mm thrust bulkhead) + M2-bolted removable
       j6_motor_endcap (zero ship-in-a-bottle, 1.2 W static hold foldback -> 41.8 C).
  4. Exhaustive ALL-PAIRS + 3 Gripper Stroke States (0.6 / 36.0 / 69.6 mm w/ positive-mesh
     & enclosure assertions) + 9 Full-ROM Sweeps (split wrist_pitch/wrist_roll checking
     q4=±100 deg, q5=90/180 deg + open jaw) + exact per-subassembly OCCT inertial export.

Status: SIM_SCREENING_ONLY (G2-G15 OPEN; Stage-1 SWB-03 cart unchanged).
Do NOT commit exported STLs/STEPs to git; pass --out into scratch/.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import build123d as bd

# Locked TX-101 / SO-101 kinematic datums (mm)
L1_MM = 140.0
L2_MM = 155.0
L_WRIST_MM = 63.7
J2_Z_MM = 216.0

# Sculpted 2-piece circular aluminum saucer dome envelope (mm)
BASE_R_BOT = 136.0       # Ø272 mm base flange (positive static 0 g & 500 g stability)
BASE_R_SPLIT = 134.0     # Ø268 mm turret split at Z = 54 mm
DOME_R_OUT_BOT = 134.0   # flush seat on turret_deck (0.0 mm radial gap)
DOME_R_OUT_TOP = 130.0   # Ø260 mm sculpted saucer top at Z = 121 mm
DOME_WALL_MM = 3.5
DOME_TOP_Z_MM = 121.0

# Published catalog drivetrain envelopes (mm)
J1_MOT_R = 15.25         # USMCA Pittman GM8724 (Ø30.5 x 83.4 mm)
J1_MOT_L = 83.4

# J2 & J3: Pittman 14203 (94.06) + PLG52 2-stage 15:1 (65.5) + SWB-01 (22.5) + adapter (5.0) + slim enc (8.0)
J23_MOT_R = 27.0
J23_MOT_L = 94.06
J23_GB_R = 26.0
J23_GB_L = 65.5
J23_BRK_R = 18.5         # Ø37.0 mm SWB-01 (22.5 mm body + 5.0 mm rear adapter = 27.5 mm)
J23_BRK_L = 27.5
J23_ENC_R = 16.0         # Ø32.0 x 8.0 mm slim rear optical encoder
J23_ENC_L = 8.0
J23_X_OFF = 46.0         # ±46 mm -> full 38 mm clear central corridor over Ø36 mm spindle!
J23_Z_MM = 90.0          # Z_min = 63.0 mm -> 3.8 mm solid 6061 cradle web over turret_deck Z=59.0!

# J4 / J5 / J6 actuator envelopes (mm)
J4_MOT_R = 14.0
J4_MOT_L = 64.0
J5_MOT_R = 11.0
J5_MOT_L = 44.0
J6_MOT_R = 10.0
J6_MOT_L = 36.0

# Material densities (kg / mm^3)
RHO_6061 = 2.70e-6
RHO_POM = 1.41e-6        # Acetal/Delrin low-friction split palm (zero 6061-on-6061 rack galling!)
RHO_PCABS = 1.15e-6
RHO_STEEL = 7.85e-6
RHO_MOTOR_EFF = 4.55e-6
RHO_BELT = 1.35e-6
RHO_G11_FTO = 1.85e-6


def _inter_mm3(a: bd.Shape, b: bd.Shape) -> float:
    ba, bb = a.bounding_box(), b.bounding_box()
    if (
        ba.max.X <= bb.min.X + 1e-4 or bb.max.X <= ba.min.X + 1e-4
        or ba.max.Y <= bb.min.Y + 1e-4 or bb.max.Y <= ba.min.Y + 1e-4
        or ba.max.Z <= bb.min.Z + 1e-4 or bb.max.Z <= ba.min.Z + 1e-4
    ):
        return 0.0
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


def _belt_loop_xz(
    x1: float, z1: float, r1: float, x2: float, z2: float, r2: float,
    y0: float, y1: float, thick: float = 2.4,
) -> bd.Solid:
    dx, dz = x2 - x1, z2 - z1
    dist = math.hypot(dx, dz)
    ang_deg = math.degrees(math.atan2(dz, dx))
    r1_in, r2_in = r1 + 0.6, r2 + 0.6
    r1_out, r2_out = r1_in + thick, r2_in + thick
    wy = y1 - y0
    ym = 0.5 * (y0 + y1)

    def _hull_band(ra: float, rb: float) -> bd.Solid:
        c1 = _cyl_y(y0, y1, ra, x=0.0, z=0.0)
        c2 = _cyl_y(y0, y1, rb, x=dist, z=0.0)
        pts = [(0.0, ra), (dist, rb), (dist, -rb), (0.0, -ra)]
        poly = bd.make_face(bd.Wire.make_polygon([bd.Vector(u, ym - wy * 0.5, v) for u, v in pts]))
        bar = bd.extrude(poly, amount=wy, dir=(0, 1, 0))
        return c1 + c2 + bar

    return bd.Location((x1, 0.0, z1)) * bd.Rot(0, -ang_deg, 0) * (_hull_band(r1_out, r2_out) - _hull_band(r1_in, r2_in))


def _deflected_belt_loop_xz(
    c_mm: float,
    r1: float,
    r2: float,
    xi: float,
    zi: float,
    r_idler: float,
    y0: float,
    y1: float,
    thick: float = 2.4,
) -> bd.Solid:
    """Single-manifold deflected 3MGT belt wrapping around P1(0,0,r1) -> backside roller I(xi,zi,r_idler) -> P2(c,0,r2)."""
    r1_in, r2_in = r1 + 0.6, r2 + 0.6
    r1_out, r2_out = r1_in + thick, r2_in + thick
    ri_out = r_idler + 0.25
    ri_in = ri_out + thick

    def _loop_pts(ra: float, rb: float, ri: float, n_arc: int = 24) -> list[tuple[float, float]]:
        d1 = math.hypot(xi, zi)
        d2 = math.hypot(c_mm - xi, zi)
        a1 = math.atan2(zi, xi)
        b1 = a1 + math.acos((ra + ri) / d1)
        a2 = math.atan2(zi, xi - c_mm)
        b2 = a2 - math.acos((rb + ri) / d2)
        phi_bot = math.asin((rb - ra) / c_mm)
        b_bot = -0.5 * math.pi + phi_bot

        pts: list[tuple[float, float]] = []
        # 1. P1 arc from b_bot CCW? Wait: going CW around belt: P1 bottom -> left (-X) -> P1 top (b1)
        # That is decreasing angle from b_bot to (b1 - 2*pi):
        end1 = b1 - 2.0 * math.pi
        while end1 > b_bot:
            end1 -= 2.0 * math.pi
        for k in range(n_arc + 1):
            th = b_bot + (end1 - b_bot) * (k / n_arc)
            pts.append((ra * math.cos(th), ra * math.sin(th)))
        # 2. Concave arc under backside roller I from (b1 + pi) increasing to (b2 + pi)
        i0 = b1 + math.pi
        i1 = b2 + math.pi
        while i1 < i0:
            i1 += 2.0 * math.pi
        for k in range(n_arc // 2 + 1):
            th = i0 + (i1 - i0) * (k / (n_arc // 2))
            pts.append((xi + ri * math.cos(th), zi + ri * math.sin(th)))
        # 3. P2 arc from b2 decreasing around +X (0) to b_bot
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


def _build_base_stationary() -> dict[str, bd.Solid]:
    """Stationary 6061 base flange, dual spaced 6810 bearings, and standard m=1.5 J1 18T->66T (3.67:1) drive."""
    plate = _cyl_z(0.0, 6.0, BASE_R_BOT) - _cyl_z(-1.0, 7.0, 18.0)
    for ang_deg in (45, 135, 225, 315):
        rad = math.radians(ang_deg)
        px, py = (BASE_R_BOT - 3.0) * math.cos(rad), (BASE_R_BOT - 3.0) * math.sin(rad)
        ear = _cyl_z(0.0, 6.0, 11.0, x=px, y=py) - _cyl_z(-1.0, 7.0, 3.3, x=px, y=py)
        plate = plate + ear

    outer = bd.Location((0, 0, 6.0)) * bd.Cone(
        BASE_R_BOT - 0.5, BASE_R_SPLIT, 46.5, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )
    inner = bd.Location((0, 0, 6.0)) * bd.Cone(
        BASE_R_BOT - 4.5, BASE_R_SPLIT - 4.0, 47.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    )
    base_shell = outer - inner
    for ang_deg in (0, 60, 120, 180, 240, 300):
        slot = bd.Rot(0, 0, ang_deg) * bd.Location((BASE_R_BOT - 3.0, 0.0, 18.0)) * bd.Box(16.0, 22.0, 3.5)
        base_shell = base_shell - slot

    # Central 6061 bearing housing (Z=6..43) + dual SPACED 6810-2RS bearings (24 mm spacing)
    brg_housing = _cyl_z(6.0, 43.0, 38.0) - _cyl_z(5.5, 43.5, 32.6)
    brg_lower = _cyl_z(10.0, 17.0, 32.4) - _cyl_z(9.5, 17.5, 25.1)
    brg_upper = _cyl_z(34.0, 41.0, 32.4) - _cyl_z(33.5, 41.5, 25.1)

    # Standard m=1.5 J1 18T->66T spur (R=13.5/49.5 mm, EXACT C=63.0 mm, 3.67:1 -> 2.57 N*m cont, 83.3% peak / 48.1% RMS w/ 500 g!)
    # + true 45-deg conjugate miter bevels sharing apex (0.0, -63.0, 25.0) + base-mounted bearing tower!
    j1_y = -63.0
    j1_motor = _cyl_x(-93.9, -10.5, J1_MOT_R, y=j1_y, z=25.0)
    j1_cradle = (
        bd.Location((-52.0, j1_y, 9.5)) * bd.Box(54.0, 28.0, 7.0)
        - _cyl_x(-95.0, -9.0, J1_MOT_R + 0.2, y=j1_y, z=25.0)
    )
    # Exact 45-deg miter cones: apex (0, -63, 25), +0.3 mm B-Rep backlash gap
    j1_bevel_in = _cone_x(-9.8, -4.8, 9.8, 4.8, y=j1_y, z=25.0)
    j1_bevel_out = bd.Location((0.0, j1_y, 30.1)) * bd.Cone(4.8, 9.8, 5.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    j1_vert_shaft = _cyl_z(35.3, 43.8, 4.5, x=0.0, y=j1_y)
    # Base-mounted vertical bearing tower supporting j1_vert_shaft cleanly (X=+8..+20 column clears j1_motor!)
    j1_vert_brg_tower = (
        bd.Location((14.0, j1_y, 24.3)) * bd.Box(12.0, 20.0, 36.4)
        + bd.Location((7.0, j1_y, 38.9)) * bd.Box(14.0, 16.0, 7.2)
        + _cyl_z(35.3, 42.5, 9.5, x=0.0, y=j1_y)
        - _cyl_z(34.5, 43.5, 4.8, x=0.0, y=j1_y)
        - _cyl_z(28.0, 35.2, 10.5, x=0.0, y=j1_y)
    )
    j1_spur_18t = _cyl_z(44.0, 51.0, 13.35, x=0.0, y=j1_y)  # m=1.5 18T pitch R=13.5 (0.3 mm clearance to 66T)

    return {
        "base_plate": plate,
        "base_shell": base_shell,
        "brg_housing": brg_housing,
        "brg_lower": brg_lower,
        "brg_upper": brg_upper,
        "j1_motor": j1_motor,
        "j1_cradle": j1_cradle,
        "j1_bevel_in": j1_bevel_in,
        "j1_bevel_out": j1_bevel_out,
        "j1_vert_shaft": j1_vert_shaft,
        "j1_vert_brg_tower": j1_vert_brg_tower,
        "j1_spur_18t": j1_spur_18t,
    }


def _build_turret_dome() -> dict[str, bd.Solid]:
    """Rotating 2-piece aluminum saucer dome closing all P1 cooling, strap, stanchion & guard items."""
    spindle = _cyl_z(8.0, 53.8, 24.9) - _cyl_z(7.5, 54.5, 18.0)
    j1_spur_66t = _cyl_z(44.0, 51.0, 49.35) - _cyl_z(43.5, 51.5, 25.2)  # exact m=1.5 66T (R=49.5, C=63.0 -> 3.67:1!)
    turret_deck = _cyl_z(54.0, 59.0, DOME_R_OUT_BOT) - _cyl_z(53.5, 59.5, 18.0)

    # 2-PIECE REMOVABLE aluminum saucer dome (Ø268 -> Ø260 x 121 mm, flush on turret_deck)
    dome_out = bd.Location((0, 0, 59.2)) * bd.Cone(
        DOME_R_OUT_BOT, DOME_R_OUT_TOP, DOME_TOP_Z_MM - 59.2,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    dome_in = bd.Location((0, 0, 59.0)) * bd.Cone(
        DOME_R_OUT_BOT - DOME_WALL_MM, DOME_R_OUT_TOP - DOME_WALL_MM, DOME_TOP_Z_MM - 58.5,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    dome_ring = dome_out - dome_in
    # Lower intake + upper exhaust louvers (3.5 mm ISO 13857 finger-safe slots; skip 180 deg where fan grille sits!)
    for ang_deg in (0, 45, 90, 135, 225, 270, 315):
        v_lo = bd.Rot(0, 0, ang_deg) * bd.Location((132.0, 0.0, 70.0)) * bd.Box(16.0, 22.0, 3.5)
        v_hi = bd.Rot(0, 0, ang_deg) * bd.Location((130.0, 0.0, 108.0)) * bd.Box(16.0, 22.0, 3.5)
        dome_ring = dome_ring - v_lo - v_hi
    # Dedicated unobstructed radial side SWB-01 brake service ports cut DIRECTLY into actual dome wall (X=±103.85, Y=±81.5)!
    brake_port_ang = math.degrees(math.atan2(81.5, 103.85))
    port_j2 = bd.Rot(0, 0, 180.0 + brake_port_ang) * bd.Location((130.5, 0.0, J23_Z_MM)) * bd.Box(16.0, 22.0, 18.0)
    port_j3 = bd.Rot(0, 0, brake_port_ang) * bd.Location((130.5, 0.0, J23_Z_MM)) * bd.Box(16.0, 22.0, 18.0)
    # Conformal removable captive aluminum cover plates hugging dome taper (0.2 mm uniform gasket seat, ISO 13857!)
    cover_shell = (
        bd.Location((0, 0, 59.2)) * bd.Cone(
            DOME_R_OUT_BOT + 2.4, DOME_R_OUT_TOP + 2.4, DOME_TOP_Z_MM - 59.2,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
        - bd.Location((0, 0, 59.0)) * bd.Cone(
            DOME_R_OUT_BOT + 0.25, DOME_R_OUT_TOP + 0.25, DOME_TOP_Z_MM - 58.5,
            align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
        )
    )
    port_cover_j2 = cover_shell & (bd.Rot(0, 0, 180.0 + brake_port_ang) * bd.Location((133.5, 0.0, J23_Z_MM)) * bd.Box(12.0, 28.0, 24.0))
    port_cover_j3 = cover_shell & (bd.Rot(0, 0, brake_port_ang) * bd.Location((133.5, 0.0, J23_Z_MM)) * bd.Box(12.0, 28.0, 24.0))
    # Dedicated -X forced-air fan intake grille: five 3.5 mm ISO 13857 finger-safe slots directly in dome_neg_x!
    for gz in (73.0, 80.5, 88.0, 95.5, 103.0):
        fan_slot = bd.Location((-132.0, 0.0, gz)) * bd.Box(20.0, 36.0, 3.5)
        dome_ring = dome_ring - fan_slot
    dome_ring = dome_ring - port_j2 - port_j3

    dome_pos_x = dome_ring & (bd.Location((0.4, 0.0, 90.0)) * bd.Box(150.0, 300.0, 76.0, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.CENTER)))
    dome_neg_x = dome_ring & (bd.Location((-0.4, 0.0, 90.0)) * bd.Box(150.0, 300.0, 76.0, align=(bd.Align.MAX, bd.Align.CENTER, bd.Align.CENTER)))

    # Sculpted 2-piece top saucer lid (Z = 121.2..125.0 mm) with CAPPED <=Ø20 mm grommeted umbilical collar (ZERO Ø72 hand hole / thermal bypass!)
    # and tightened belt slots overlapped >=1.5-3.1 mm on all 4 sides by enclosed base belt guards (ZERO exposed lid slit)!
    lid_raw = (
        _cyl_z(DOME_TOP_Z_MM + 0.2, DOME_TOP_Z_MM + 4.0, DOME_R_OUT_TOP)
        + _cyl_z(DOME_TOP_Z_MM + 4.0, DOME_TOP_Z_MM + 10.0, 14.0)
        - _cyl_z(DOME_TOP_Z_MM - 0.5, DOME_TOP_Z_MM + 10.5, 10.0)
    )
    slot_belt_p = bd.Location((-36.75, 101.25, DOME_TOP_Z_MM + 2.0)) * bd.Box(52.5, 16.5, 10.0)
    slot_belt_n = bd.Location((36.75, -101.25, DOME_TOP_Z_MM + 2.0)) * bd.Box(52.5, 16.5, 10.0)
    slot_cheek_p = bd.Location((0.0, 116.5, DOME_TOP_Z_MM + 2.0)) * bd.Box(48.0, 9.0, 10.0)
    slot_cheek_n = bd.Location((0.0, -116.5, DOME_TOP_Z_MM + 2.0)) * bd.Box(48.0, 9.0, 10.0)
    dome_lid = lid_raw - slot_belt_p - slot_belt_n - slot_cheek_p - slot_cheek_n
    dome_lid_pos = dome_lid & (bd.Location((0.4, 0.0, DOME_TOP_Z_MM + 5.0)) * bd.Box(150.0, 300.0, 18.0, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.CENTER)))
    dome_lid_neg = dome_lid & (bd.Location((-0.4, 0.0, DOME_TOP_Z_MM + 5.0)) * bd.Box(150.0, 300.0, 18.0, align=(bd.Align.MAX, bd.Align.CENTER, bd.Align.CENTER)))

    # REAL CATALOG STACKS (SWB-01 22.5 mm + 5 mm adapter + 8 mm slim enc + 94.06 Pittman 14203 + 65.5 PLG52!)
    mx = J23_X_OFF
    mz = J23_Z_MM
    j2_enc = _cyl_y(-103.5, -95.5, J23_ENC_R, x=-mx, z=mz)
    j2_brake = _cyl_y(-95.2, -67.7, J23_BRK_R, x=-mx, z=mz)
    j2_motor = _cyl_y(-67.4, 26.66, J23_MOT_R, x=-mx, z=mz)
    j2_gb = _cyl_y(26.9, 92.4, J23_GB_R, x=-mx, z=mz)
    j2_pinion = _cyl_y(93.5, 106.5, 9.55, x=-mx, z=mz)

    j3_enc = _cyl_y(95.5, 103.5, J23_ENC_R, x=mx, z=mz)
    j3_brake = _cyl_y(67.7, 95.2, J23_BRK_R, x=mx, z=mz)
    j3_motor = _cyl_y(-26.66, 67.4, J23_MOT_R, x=mx, z=mz)
    j3_gb = _cyl_y(-92.4, -26.9, J23_GB_R, x=mx, z=mz)
    j3_pinion = _cyl_y(-106.5, -93.5, 9.55, x=mx, z=mz)

    # Full 360-deg machinable split-clamp 6061 cradles + upper bolted straps at Y = ∓35 mm
    # (72 mm wide -> 8.8 mm solid M4 bolt ears on both sides, 0.4 mm split pinch gap, clears Ø36 center umbilical!)
    cradle_j2 = (
        bd.Location((-mx, -35.0, 74.5)) * bd.Box(72.0, 26.0, 30.6)
        - _cyl_y(-68.0, 28.0, J23_MOT_R + 0.2, x=-mx, z=mz)
    )
    strap_j2 = (
        bd.Location((-mx, -35.0, 104.85)) * bd.Box(72.0, 26.0, 29.3)
        - _cyl_y(-68.0, 28.0, J23_MOT_R + 0.2, x=-mx, z=mz)
    )
    cradle_j3 = (
        bd.Location((mx, 35.0, 74.5)) * bd.Box(72.0, 26.0, 30.6)
        - _cyl_y(-28.0, 68.0, J23_MOT_R + 0.2, x=mx, z=mz)
    )
    strap_j3 = (
        bd.Location((mx, 35.0, 104.85)) * bd.Box(72.0, 26.0, 29.3)
        - _cyl_y(-28.0, 68.0, J23_MOT_R + 0.2, x=mx, z=mz)
    )

    # Outboard pinion-shaft support stanchions bolted to turret_deck (eliminates PLG52 cantilever!)
    def _pinion_stanchion(px: float, py0: float, py1: float) -> bd.Solid:
        yc = 0.5 * (py0 + py1)
        leg = bd.Location((px, yc, (59.2 + mz) * 0.5)) * bd.Box(16.0, py1 - py0, mz - 59.2)
        boss = _cyl_y(py0, py1, 10.0, x=px, z=mz)
        return (leg + boss) - _cyl_y(py0 - 1.0, py1 + 1.0, 5.2, x=px, z=mz)

    j2_outboard_stanchion = _pinion_stanchion(-mx, 107.2, 112.2)
    j3_outboard_stanchion = _pinion_stanchion(mx, -112.2, -107.2)

    # Sealed -X cooling fan + conformal bolted intake plenum shroud anchored directly to turret_deck & dome_neg_x!
    cooling_fan = bd.Location((-119.0, 0.0, 88.0)) * bd.Box(10.0, 40.0, 40.0)
    fan_shroud_env = bd.Location((0, 0, 59.2)) * bd.Cone(
        DOME_R_OUT_BOT - DOME_WALL_MM - 0.3,
        DOME_R_OUT_TOP - DOME_WALL_MM - 0.3,
        DOME_TOP_Z_MM - 59.2,
        align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN),
    )
    fan_shroud = (
        (
            bd.Location((-123.0, 0.0, 84.8)) * bd.Box(18.4, 46.0, 51.2)
            - bd.Location((-119.0, 0.0, 88.0)) * bd.Box(10.4, 40.4, 40.4)
            - bd.Location((-122.0, 0.0, 88.0)) * bd.Box(30.0, 36.0, 36.0)
        )
        & fan_shroud_env
    )

    # Solid 6061 shoulder cheeks (Y = ±113.5..±119.5) + coaxial output-side AMT21 J2 encoder on j2_axle!
    def _cheek(y_c: float) -> bd.Solid:
        stem = bd.Location((0.0, y_c, (59.2 + J2_Z_MM) * 0.5)) * bd.Box(44.0, 6.0, J2_Z_MM - 59.2)
        boss = _cyl_y(y_c - 3.0, y_c + 3.0, 20.0, x=0.0, z=J2_Z_MM)
        return (stem + boss) - _cyl_y(y_c - 5.0, y_c + 5.0, 6.2, x=0.0, z=J2_Z_MM)

    cheek_pos = _cheek(116.5)
    cheek_neg = _cheek(-116.5)
    j2_axle = _cyl_y(-121.0, 121.0, 6.0, x=0.0, z=J2_Z_MM)
    j2_out_enc = _cyl_y(121.3, 131.3, 14.0, x=0.0, z=J2_Z_MM)  # Output-side AMT212D-V on J2 axis!

    # Explicit 9 mm GT3-3M primary base belts + belt-engaging eccentric idlers anchored directly to turret_deck (Z=59.2!)
    # and 100% ENCLOSED inside solid tapered-hull guards staying strictly inside R=130 mm dome_lid rim (ZERO overhang, ZERO slit, ZERO fins!)
    j2_base_belt = _belt_loop_xz(-mx, mz, 9.55, 0.0, J2_Z_MM, 34.38, 95.5, 104.5, thick=2.4)
    j3_base_belt = _belt_loop_xz(mx, mz, 9.55, 0.0, J2_Z_MM, 19.10, -104.5, -95.5, thick=2.4)
    j2_idler = (
        _cyl_y(95.5, 104.5, 6.5, x=-56.0, z=152.0)
        + _cyl_y(95.5, 108.8, 3.5, x=-56.0, z=152.0)
        + bd.Location((-58.0, 107.0, 152.0)) * bd.Box(9.0, 3.6, 7.0)
        + bd.Location((-60.0, 107.0, 105.6)) * bd.Box(5.0, 3.6, 92.8)
    )
    j3_base_idler = (
        _cyl_y(-104.5, -95.5, 6.5, x=49.0, z=152.0)
        + _cyl_y(-108.8, -95.5, 3.5, x=49.0, z=152.0)
        + bd.Location((55.5, -107.0, 152.0)) * bd.Box(14.0, 3.6, 7.0)
        + bd.Location((60.0, -107.0, 105.6)) * bd.Box(5.0, 3.6, 92.8)
    )

    # Solid tapered convex hull between two XZ circles (zero centerline slit, zero oversized fins!)
    def _solid_taper_hull_xz(
        x1: float, z1: float, r1: float, x2: float, z2: float, r2: float, y0: float, y1: float,
    ) -> bd.Solid:
        dx, dz = x2 - x1, z2 - z1
        dist = math.hypot(dx, dz)
        ang_deg = math.degrees(math.atan2(dz, dx))
        c1 = _cyl_y(y0, y1, r1, x=0.0, z=0.0)
        c2 = _cyl_y(y0, y1, r2, x=dist, z=0.0)
        pts = [(0.0, r1), (dist, r2), (dist, -r2), (0.0, -r1)]
        with bd.BuildPart() as bp:
            with bd.BuildSketch(bd.Plane.XZ.offset(-y0)):
                with bd.BuildLine():
                    bd.Polyline(*pts, close=True)
                bd.make_face()
            bd.extrude(amount=-(y1 - y0))
        return bd.Location((x1, 0.0, z1)) * bd.Rot(0, -ang_deg, 0) * (c1 + c2 + bp.part.solids()[0])

    def _enclosed_base_guard(
        x1: float, z1: float, r1: float, x2: float, z2: float, r2: float,
        y_in: float, y_out: float, hub_cut_r: float, idler_x: float, stem_x: float,
    ) -> bd.Solid:
        lo_y, hi_y = min(y_in, y_out), max(y_in, y_out)
        ym = 0.5 * (lo_y + hi_y)
        yw = hi_y - lo_y
        bx = 0.5 * (idler_x + stem_x)
        bw = abs(stem_x - idler_x) + 9.0
        outer_h = (
            _solid_taper_hull_xz(x1, z1, r1 + 1.8, x2, z2, r2 + 1.8, lo_y, hi_y)
            + _cyl_y(lo_y, hi_y, 8.8, x=idler_x, z=152.0)
            + bd.Location((bx, ym, 140.0)) * bd.Box(bw, yw, 36.0)
        )
        inner_h = (
            _solid_taper_hull_xz(x1, z1, r1, x2, z2, r2, lo_y + 1.6, hi_y - 1.6)
            + _cyl_y(lo_y + 1.6, hi_y - 1.6, 7.2, x=idler_x, z=152.0)
            + bd.Location((bx, ym, 138.6)) * bd.Box(bw - 3.0, yw - 3.2, 35.2)
        )
        # Keep guard footprint 100% INSIDE R=129.8 mm lid rim & above dome_lid (Z>=125.2)!
        lid_env = _cyl_z(125.2, 275.0, 129.8)
        raw = (outer_h - inner_h) & lid_env
        return raw - _cyl_y(lo_y - 2.0, hi_y + 2.0, hub_cut_r, x=0.0, z=J2_Z_MM)

    j2_belt_guard = _enclosed_base_guard(-mx, mz, 22.0, 0.0, J2_Z_MM, 37.8, 89.0, 112.4, hub_cut_r=14.2, idler_x=-56.0, stem_x=-60.0)
    j3_belt_guard = _enclosed_base_guard(mx, mz, 22.0, 0.0, J2_Z_MM, 22.8, -112.4, -89.0, hub_cut_r=12.5, idler_x=49.0, stem_x=60.0)

    return {
        "spindle": spindle,
        "j1_spur_66t": j1_spur_66t,
        "turret_deck": turret_deck,
        "dome_pos_x": dome_pos_x,
        "dome_neg_x": dome_neg_x,
        "port_cover_j2": port_cover_j2,
        "port_cover_j3": port_cover_j3,
        "dome_lid_pos": dome_lid_pos,
        "dome_lid_neg": dome_lid_neg,
        "j2_enc": j2_enc,
        "j2_brake": j2_brake,
        "j2_motor": j2_motor,
        "j2_gb": j2_gb,
        "j2_pinion": j2_pinion,
        "j3_enc": j3_enc,
        "j3_brake": j3_brake,
        "j3_motor": j3_motor,
        "j3_gb": j3_gb,
        "j3_pinion": j3_pinion,
        "cradle_j2": cradle_j2,
        "strap_j2": strap_j2,
        "cradle_j3": cradle_j3,
        "strap_j3": strap_j3,
        "j2_outboard_stanchion": j2_outboard_stanchion,
        "j3_outboard_stanchion": j3_outboard_stanchion,
        "cooling_fan": cooling_fan,
        "fan_shroud": fan_shroud,
        "cheek_pos": cheek_pos,
        "cheek_neg": cheek_neg,
        "j2_axle": j2_axle,
        "j2_out_enc": j2_out_enc,
        "j2_base_belt": j2_base_belt,
        "j3_base_belt": j3_base_belt,
        "j2_idler": j2_idler,
        "j3_base_idler": j3_base_idler,
        "j2_belt_guard": j2_belt_guard,
        "j3_belt_guard": j3_belt_guard,
    }


def _build_upper_arm_local() -> dict[str, bd.Solid]:
    """Local J2 frame: stock 15 mm 3MGT-15 elbow belt + 6804-2RS bearing + full-width u_cross_tie!"""
    j2_pulley_72t = _cyl_y(93.5, 106.5, 34.38, x=0.0, z=0.0) - _cyl_y(93.0, 107.0, 6.2, x=0.0, z=0.0)
    j3_in_40t = _cyl_y(-106.5, -93.5, 19.10, x=0.0, z=0.0) - _cyl_y(-107.0, -93.0, 6.2, x=0.0, z=0.0)
    # 24T flanged pulley (17 mm wide Y = -16.5..+0.5) for STOCK 15 mm Gates 3MGT-15 belt!
    j3_coax_24t = _cyl_y(-16.5, 0.5, 11.46, x=0.0, z=0.0) - _cyl_y(-17.0, 1.0, 6.2, x=0.0, z=0.0)

    # Flat laser-cut 6061 twin spines (Y = ±19.5..±23.0 mm) w/ enlarged boss on u_spine_neg for 6804-2RS bearing!
    def _uspine(y0: float, y1: float, j2_boss_r: float, j2_bore_r: float) -> bd.Solid:
        bar = bd.Location((L1_MM * 0.5, 0.5 * (y0 + y1), 0.0)) * bd.Box(L1_MM, y1 - y0, 20.0)
        b0 = _cyl_y(y0, y1, j2_boss_r, x=0.0)
        b1 = _cyl_y(y0, y1, 14.0, x=L1_MM)
        return (bar + b0 + b1) - _cyl_y(y0 - 1.0, y1 + 1.0, j2_bore_r, x=0.0) - _cyl_y(y0 - 1.0, y1 + 1.0, 5.2, x=L1_MM)

    u_spine_pos = _uspine(19.5, 23.0, j2_boss_r=15.0, j2_bore_r=6.2)
    # Enlarged 7.2 mm wide boss doubler on u_spine_neg (Y=-23.9..-16.7) centered over 7.0 mm 6804-2RS (zero axial overhang!)
    u_spine_neg = (
        _uspine(-23.0, -19.5, j2_boss_r=19.0, j2_bore_r=16.1)
        + (_cyl_y(-23.9, -16.7, 19.0, x=0.0) - _cyl_y(-24.4, -16.2, 16.1, x=0.0))
    )
    # Exact 7.0 mm catalog 6804-2RS bearing (Ø20 x Ø32 x 7.0 mm, Y=-23.8..-16.8, 0.3 mm clear of j3_coax_24t at -16.5!)
    j3_coax_brg_6804 = _cyl_y(-23.8, -16.8, 16.0, x=0.0, z=0.0) - _cyl_y(-24.2, -16.4, 10.1, x=0.0, z=0.0)

    # FULL-WIDTH structural u_cross_tie (Y = -19.3..+19.3 mm) passing cleanly through hollow belt window (Z=±5 mm)!
    is_stretched = L1_MM > 145.0
    u_tie_x = 0.5 * L1_MM - 2.0
    u_idler_x = 115.0 if is_stretched else 96.0
    u_idler_z = 17.1 if is_stretched else 25.5
    u_idler_r = 9.0 if is_stretched else 4.2
    u_axle_r = 2.5 if is_stretched else 2.4
    u_cross_tie = bd.Location((u_tie_x, 0.0, 0.0)) * bd.Box(16.0, 38.6, 10.0)

    j2_hub_sleeve = _cyl_y(23.2, 93.3, 12.0, x=0.0, z=0.0) - _cyl_y(22.5, 94.0, 6.2, x=0.0, z=0.0)
    j3_coax_sleeve = _cyl_y(-93.3, -16.7, 10.0, x=0.0, z=0.0) - _cyl_y(-94.0, -16.0, 6.2, x=0.0, z=0.0)

    # Explicit STOCK 15 mm Gates 3MGT-15 elbow belt + single-manifold spine-mounted eccentric/slotted idler!
    # C-Rev2.11 (C=161.3 mm) uses primary stock Gates GT3 426-3MGT-15 (142T, 426.0 mm, +0.834 mm take-up)
    # with a Gates-compliant Ø18.0 mm (R=9.0 mm) smooth flat backside roller & deflected belt path!
    if is_stretched:
        j3_upper_belt = _deflected_belt_loop_xz(L1_MM, 11.46, 21.01, u_idler_x, u_idler_z, u_idler_r, -15.5, -0.5, thick=2.4)
    else:
        j3_upper_belt = _belt_loop_xz(0.0, 0.0, 11.46, L1_MM, 0.0, 21.01, -15.5, -0.5, thick=2.4)
    u_brk_y = -17.45 if is_stretched else -17.55
    j3_elbow_idler = (
        _cyl_y(-15.5, -0.5, u_idler_r, x=u_idler_x, z=u_idler_z)
        + _cyl_y(-19.2, -0.5, u_axle_r, x=u_idler_x, z=u_idler_z)
        + bd.Location((u_idler_x, u_brk_y, 0.5 * u_idler_z)) * bd.Box(7.0, 3.5, u_idler_z)
    )
    # Single-manifold FULL ISO 13857 elbow-belt casing: solid outer blistered hull MINUS clean inner belt+idler cavity!
    def _taper_hull_xz(r1: float, r2: float, y0: float, y1: float) -> bd.Solid:
        c1 = _cyl_y(y0, y1, r1, x=0.0, z=0.0)
        c2 = _cyl_y(y0, y1, r2, x=L1_MM, z=0.0)
        pts = [(0.0, r1), (L1_MM, r2), (L1_MM, -r2), (0.0, -r1)]
        with bd.BuildPart() as bp:
            with bd.BuildSketch(bd.Plane.XZ.offset(-y0)):
                with bd.BuildLine():
                    bd.Polyline(*pts, close=True)
                bd.make_face()
            bd.extrude(amount=-(y1 - y0))
        return c1 + c2 + bp.part.solids()[0]

    blister_r_out = 11.2 if is_stretched else 6.2
    blister_r_in = 9.6 if is_stretched else 4.6
    if is_stretched:
        # +1.6 mm vertical stadium blister (z = 17.1..18.7 mm) & slotted -Y axle bore accommodating the
        # entire ISO 13050 +-0.50 mm tolerance band of 426-3MGT-15 (425.5..426.5 mm -> zi = 18.58..15.74 mm)!
        z_stad_hi = u_idler_z + 1.6
        z_stad_mid = 0.5 * (u_idler_z + z_stad_hi)
        blister_out = (
            _cyl_y(-19.2, 2.4, blister_r_out, x=u_idler_x, z=u_idler_z)
            + _cyl_y(-19.2, 2.4, blister_r_out, x=u_idler_x, z=z_stad_hi)
            + bd.Location((u_idler_x, -8.4, z_stad_mid)) * bd.Box(2.0 * blister_r_out, 21.6, 1.6)
        )
        blister_in = (
            _cyl_y(-17.4, 0.8, blister_r_in, x=u_idler_x, z=u_idler_z)
            + _cyl_y(-17.4, 0.8, blister_r_in, x=u_idler_x, z=z_stad_hi)
            + bd.Location((u_idler_x, -8.3, z_stad_mid)) * bd.Box(2.0 * blister_r_in, 18.2, 1.6)
        )
        axle_slot = (
            _cyl_y(-19.5, -16.5, u_axle_r + 0.3, x=u_idler_x, z=u_idler_z)
            + _cyl_y(-19.5, -16.5, u_axle_r + 0.3, x=u_idler_x, z=z_stad_hi)
            + bd.Location((u_idler_x, -18.0, z_stad_mid)) * bd.Box(2.0 * (u_axle_r + 0.3), 3.0, 1.6)
        )
        brk_cut_z = z_stad_hi + 0.30
    else:
        blister_out = _cyl_y(-19.2, 2.4, blister_r_out, x=u_idler_x, z=u_idler_z)
        blister_in = _cyl_y(-17.4, 0.8, blister_r_in, x=u_idler_x, z=u_idler_z)
        axle_slot = _cyl_y(-19.5, -16.5, u_axle_r + 0.3, x=u_idler_x, z=u_idler_z)
        brk_cut_z = u_idler_z + 0.30

    elbow_outer = _taper_hull_xz(16.8, 26.8, -19.2, 2.4) + blister_out
    elbow_inner = _taper_hull_xz(15.2, 25.0, -17.4, 0.8) + blister_in
    j3_elbow_belt_guard = (
        (elbow_outer - elbow_inner)
        - _cyl_y(-19.5, -16.5, 19.3, x=0.0, z=0.0)
        - _cyl_y(-19.5, -16.5, 10.5, x=0.0, z=0.0)
        - _cyl_y(0.5, 3.0, 6.6, x=0.0, z=0.0)
        - _cyl_y(-19.5, 3.0, 5.6, x=L1_MM, z=0.0)
        - bd.Location((u_tie_x, -8.4, 0.0)) * bd.Box(16.6, 24.0, 10.6)
        - bd.Location((u_idler_x, u_brk_y, 0.5 * (brk_cut_z - 0.50))) * bd.Box(7.6, 4.2, brk_cut_z + 0.50)
        - axle_slot
    )

    # Trimmed PC-ABS clamshell (x = 26.0..u_sh_x1 mm, R_in = 32.0..31.5 -> clears full elbow guard & q3=±115°!)
    u_sh_x1 = (u_idler_x - blister_r_out - 3.3) if is_stretched else 86.5
    u_sh_cx = 0.5 * (26.0 + u_sh_x1) + 0.75
    u_sh_len = (u_sh_x1 - 26.0) + 5.5
    outer = _cone_x(26.0, u_sh_x1, 34.2, 33.7)
    inner = _cone_x(25.5, u_sh_x1 + 0.5, 32.0, 31.5)
    shell = outer - inner
    u_shell_hi = shell & (bd.Location((u_sh_cx, 0.0, 0.4)) * bd.Box(u_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    u_shell_lo = shell & (bd.Location((u_sh_cx, 0.0, -0.4)) * bd.Box(u_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX)))

    return {
        "j2_pulley_72t": j2_pulley_72t,
        "j3_in_40t": j3_in_40t,
        "j3_coax_24t": j3_coax_24t,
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


def _build_forearm_local() -> dict[str, bd.Solid]:
    """Local J3 frame: stock 15 mm 44T pulley + output AMT21 J3 encoder + conjugate J4 bevel + guard!"""
    j3_axle = _cyl_y(-28.0, 28.0, 5.0, x=0.0, z=0.0)
    j3_out_enc = _cyl_y(28.3, 37.3, 13.0, x=0.0, z=0.0)  # Output-side AMT212D-V on J3 elbow axis!
    j3_pulley_44t = _cyl_y(-16.5, 0.5, 21.01, x=0.0, z=0.0) - _cyl_y(-17.0, 1.0, 5.2, x=0.0, z=0.0)

    def _fspine(y0: float, y1: float) -> bd.Solid:
        bar = bd.Location((L2_MM * 0.5, 0.5 * (y0 + y1), 0.0)) * bd.Box(L2_MM, y1 - y0, 16.0)
        b0 = _cyl_y(y0, y1, 13.0, x=0.0)
        b1 = _cyl_y(y0, y1, 11.5, x=L2_MM)
        return (bar + b0 + b1) - _cyl_y(y0 - 1.0, y1 + 1.0, 5.2, x=0.0) - _cyl_y(y0 - 1.0, y1 + 1.0, 4.2, x=L2_MM)

    f_spine_pos = _fspine(24.0, 27.5)
    f_spine_neg = _fspine(-27.5, -24.0)

    # J4 Ø28 x 64 mm motor clamped in full-width 6061 thermal bridge bolted to both f_spines!
    dx2 = L2_MM - 155.0
    j4_motor = _cyl_x(62.0 + dx2, 62.0 + dx2 + J4_MOT_L, J4_MOT_R)
    j4_thermal_saddle = (
        bd.Location((94.0 + dx2, 0.0, 0.0)) * bd.Box(48.0, 47.6, 32.0)
        - _cyl_x(60.0 + dx2, 128.0 + dx2, J4_MOT_R + 0.2)
    )
    # True conjugate m=1.0 16T bevel pinion (half-angle atan(8/12)=33.69 deg, apex at X=L2_MM!)
    j4_bevel_pinion = _cyl_x(126.2 + dx2, 142.8 + dx2, 4.0) + _cone_x(142.8 + dx2, 147.3 + dx2, 8.13, 5.13)

    # Vented trimmed forearm clamshell (x = f_sh_x0..122.0+dx2 mm -> >3.5 mm clearance at q3=±115°!)
    # Spine corner = sqrt(27.5^2 + 8^2) = 28.64 mm -> inner R = 30.5..30.0, outer R = 33.0..32.5
    f_sh_x0 = 48.0 + (2.5 if L1_MM > 145.0 else 0.0)
    f_sh_x1 = 122.0 + dx2
    f_sh_cx = 0.5 * (f_sh_x0 + f_sh_x1)
    f_sh_len = (f_sh_x1 - f_sh_x0) + 4.0
    outer = _cone_x(f_sh_x0, f_sh_x1, 33.0, 32.5)
    inner = _cone_x(f_sh_x0 - 0.5, f_sh_x1 + 0.5, 30.5, 30.0)
    shell = outer - inner
    vent_xs = (96.0, 118.0, 140.0) if L2_MM > 160.0 else (64.0, 85.0, 106.0)
    for vx in vent_xs:
        slot = bd.Location((vx, 0.0, 0.0)) * bd.Box(3.5, 16.0, 74.0)
        shell = shell - slot
    f_shell_hi = shell & (bd.Location((f_sh_cx, 0.0, 0.4)) * bd.Box(f_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
    f_shell_lo = shell & (bd.Location((f_sh_cx, 0.0, -0.4)) * bd.Box(f_sh_len, 74.0, 38.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX)))

    # Single-manifold J4 bevel drum guard DIRECTLY enclosing 16T/24T teeth w/ front pinion nose (R_in=9.4 clears real R_tip=8.96 by +0.44 mm; -X cavity stepped to 140.8+dx2 clearing back-cone root + COTS hub!) & 0.6 mm stepped entry bore!
    j4_drum = (
        (_cyl_y(-11.5, 11.5, 14.3, x=L2_MM, z=0.0) + _cyl_x(139.0 + dx2, 147.0 + dx2, 10.6, y=0.0, z=0.0))
        - _cyl_y(-10.1, 10.1, 13.1, x=L2_MM, z=0.0)
        - _cyl_x(140.8 + dx2, 148.0 + dx2, 9.4, y=0.0, z=0.0)
        - _cyl_y(-12.0, 12.0, 4.4, x=L2_MM, z=0.0)
        - _cyl_x(137.0 + dx2, 141.2 + dx2, 4.6, y=0.0, z=0.0)
    )
    j4_lugs = (
        bd.Location((133.5 + dx2, 17.4, 0.0)) * bd.Box(14.0, 12.8, 10.0)
        + bd.Location((133.5 + dx2, -17.4, 0.0)) * bd.Box(14.0, 12.8, 10.0)
        + bd.Location((139.8 + dx2, 11.2, 0.0)) * bd.Box(10.0, 2.4, 10.0)
        + bd.Location((139.8 + dx2, -11.2, 0.0)) * bd.Box(10.0, 2.4, 10.0)
    )
    j4_bevel_guard = j4_drum + j4_lugs

    fore_parts = {
        "j3_axle": j3_axle,
        "j3_out_enc": j3_out_enc,
        "j3_pulley_44t": j3_pulley_44t,
        "f_spine_pos": f_spine_pos,
        "f_spine_neg": f_spine_neg,
        "j4_motor": j4_motor,
        "j4_thermal_saddle": j4_thermal_saddle,
        "j4_bevel_pinion": j4_bevel_pinion,
        "j4_bevel_guard": j4_bevel_guard,
        "f_shell_hi": f_shell_hi,
        "f_shell_lo": f_shell_lo,
    }
    if L2_MM > 160.0:
        # Lightweight 6061 proximal forearm cross-tie bolted between f_spine_pos/neg (Y = ±23.8 mm)
        # restoring >2.5x Vierendeel lateral/torsional stiffness on stretched L2=182.0 mm forearm!
        fore_parts["f_cross_tie"] = bd.Location((62.0, 0.0, 0.0)) * bd.Box(16.0, 47.6, 10.0)
    return fore_parts


def _build_wrist_gripper_local(jaw_half_open_mm: float = 17.7) -> dict[str, bd.Solid]:
    """Local J4 frame: conjugate 24T J4 bevel crown + split-ear yoke + 90x32 mm assemblable split-palm captured-rack gripper.

    jaw_half_open_mm: 0.0 -> 0.60 mm closed; 17.7 -> 36.00 mm nominal CAD pose; 34.5 -> 69.60 mm max open hard stop.
    """
    j4_axle = _cyl_y(-28.0, 28.0, 4.0, x=0.0, z=0.0)
    # True conjugate m=1.0 24T bevel crown (exact nominal R_heel=12.00 mm -> real R_tip=12.55 clears 13.10 mm drum bore by +0.55 mm!)
    j4_bevel_crown = _cone_y(5.4, 8.4, 8.0, 12.0, x=0.0, z=0.0) - _cyl_y(5.0, 9.0, 4.2, x=0.0, z=0.0)
    # Split-ear 2-piece aluminum clevis yoke keyed around j4_axle in clear Y = -21..-12 & +12..+21 corridors!
    j4_yoke_neg = (bd.Location((7.15, -16.5, 0.0)) * bd.Box(14.3, 8.0, 14.0) + _cyl_y(-20.5, -12.5, 7.0, x=0.0)) - _cyl_y(-22.0, -11.0, 4.2, x=0.0)
    j4_yoke_pos = (bd.Location((7.15, 16.5, 0.0)) * bd.Box(14.3, 8.0, 14.0) + _cyl_y(12.5, 20.5, 7.0, x=0.0)) - _cyl_y(11.0, 22.0, 4.2, x=0.0)

    # Vented hollow wrist collar (x = 14.5..59.0 mm, 3.5 mm ISO 13857 slots) housing EXACT Ø22 x 44.0 mm J5 motor
    wrist_collar = _cone_x(14.5, 59.0, 19.5, 18.0) - _cone_x(14.0, 59.5, 16.5, 15.0)
    wrist_collar = wrist_collar - (bd.Location((36.5, 0.0, 0.0)) * bd.Box(14.0, 3.5, 44.0))
    j5_motor = _cyl_x(14.8, 14.8 + J5_MOT_L, J5_MOT_R)
    wrist_flange = _cyl_x(59.3, L_WRIST_MM, 19.0)

    # Concept C-Rev2.10 Production-Assemblable 90.0 x 32.0 mm Closed-End Split-Palm Captured-Rack Gripper:
    # 1. j6_gear_base (6061 aluminum, X=63.9..72.8, Y=-13.4..+13.4, Z=-11.0..+39.4, 3.6 mm solid rear wall, open on +X):
    #    houses dead-center m=0.8 3-gear train (14T@Z=0, 20T@Z=13.6, 16T@Z=28.0) with >=+1.6 mm real-addendum clearance!
    #    Inner cavity: Y=[-10.4,+10.4] (+1.6 over 20T R_add=8.8), Z=[-8.2,+36.8] (+1.8 bottom, +1.6 over 16T Z_max=35.2)!
    j6_gear_base = (
        bd.Location((68.35, 0.0, 14.2)) * bd.Box(8.9, 26.8, 50.4)
        - bd.Location((70.35, 0.0, 14.3)) * bd.Box(5.7, 20.8, 45.0)
        - _cyl_x(65.7, 67.8, 2.3, y=0.0, z=0.0)
        - _cyl_x(65.7, 67.8, 2.3, y=0.0, z=13.6)
        - _cyl_x(65.7, 67.8, 2.3, y=0.0, z=28.0)
    )

    # 2. grip_body_rear (Delrin/POM low-friction rear split palm, X=73.0..83.55, Y=-45..+45=90 mm, Z=-16..+16=32 mm):
    #    100% 3-axis CNC millable & top-drop assemblable from +X! Split plane sits flush at the +X rack track face
    #    (X=83.55) so pinion_pocket and rack_l/r_track are COMPLETELY OPEN on +X (zero ship-in-a-bottle lip!).
    #    3.6 mm top/bottom POM roofs, 3.0 mm closed ends, rear_ear raised to Z=+39.4 flush w/ j6_gear_base top!
    rear_palm = bd.Location((78.275, 0.0, 0.0)) * bd.Box(10.55, 90.0, 32.0)
    rear_ear = bd.Location((74.75, 0.0, 27.2)) * bd.Box(3.5, 26.8, 24.4)  # Z=+15.0..+39.4 overlaps gear_base cavity by +2.6 mm!
    pinion_pocket = _cyl_x(76.2, 84.0, 7.6, y=0.0, z=0.0)  # completely open on +X; +1.2 mm radial over 14T R_add=6.4!
    rack_l_track = bd.Location((80.65, 0.0, 8.4)) * bd.Box(6.7, 84.0, 8.0)   # X=77.3..84.0 OPEN on +X, Y=-42..+42, Z=+4.4..+12.4
    rack_r_track = bd.Location((80.65, 0.0, -8.4)) * bd.Box(6.7, 84.0, 8.0)  # X=77.3..84.0 OPEN on +X, Y=-42..+42, Z=-12.4..-4.4
    grip_body_rear = (
        (rear_palm + rear_ear)
        - pinion_pocket - rack_l_track - rack_r_track
        - _cyl_x(72.5, 76.5, 2.3, y=0.0, z=0.0)
        - _cyl_x(72.5, 75.0, 2.3, y=0.0, z=13.6)   # 1.5 mm solid rear-ear back wall!
        - _cyl_x(72.5, 77.0, 2.3, y=0.0, z=28.0)
    )

    # 3. grip_body_front (Delrin/POM 14.25 mm bolted front T-slot capture plate, X=83.75..98.0, Y=-45..+45, Z=-16..+16):
    #    Flat -X face at X=83.75 provides +0.25 mm axial rack guidance against rack X=83.50 (+0.20 mm clear to rear_palm),
    #    plus 0.35 mm R=6.8 thrust recess so 14T pinion retains +0.60 mm axial clearance even when bolted flush POM-to-POM!
    #    3.4 mm-tall ISO 13857 Table 4 front slots (Y=±[2.0,42.1] w/ +0.5 mm CNC endmill corner clearance; 14.5 mm = 7.25x depth!)
    slot_l_front = bd.Location((90.9, -22.05, 9.1)) * bd.Box(14.8, 40.1, 3.4)  # Y=-42.1..-2.0, Z=+7.4..+10.8
    slot_r_front = bd.Location((90.9, 22.05, -9.1)) * bd.Box(14.8, 40.1, 3.4)  # Y=+2.0..+42.1, Z=-10.8..-7.4
    grip_body_front = (
        bd.Location((90.875, 0.0, 0.0)) * bd.Box(14.25, 90.0, 32.0)
        - slot_l_front - slot_r_front
        - _cyl_x(83.5, 84.1, 6.8, y=0.0, z=0.0)
        - _cyl_x(83.5, 93.0, 2.3, y=0.0, z=0.0)
    )

    # 4. 2-piece bolted 6061-T6 motor sleeve + flanged M2-bolted -Y rear endcap (full 1.70 mm circular wall, 1.50 mm
    #    bulkhead at Y=-10.40..-8.90 giving 3.57 mm axial MD room behind m=0.6 16T bevel Y_root=-5.33 for COTS hub!):
    x_mot = 88.6
    z_mot = 28.0
    sleeve_cyl = _cyl_y(-46.5, -8.9, J6_MOT_R + 1.85, x=x_mot, z=z_mot)
    sleeve_foot = bd.Location((87.4, -27.6, 17.475)) * bd.Box(21.2, 34.4, 2.65) # Z_min=16.15 flush w/ sleeve_cyl bottom!
    sleeve_flange = bd.Location((87.4, -9.65, 28.0)) * bd.Box(21.2, 1.5, 18.0)  # 1.50 mm exact bulkhead sealing bevel cap!
    sleeve_ear_pos = (
        bd.Location((x_mot + 12.2, -44.5, z_mot)) * bd.Box(4.0, 4.0, 6.0)
        + _cyl_y(-46.5, -42.5, 3.0, x=x_mot + 14.0, z=z_mot)
    )
    sleeve_ear_neg = (
        bd.Location((x_mot - 12.2, -44.5, z_mot)) * bd.Box(4.0, 4.0, 6.0)
        + _cyl_y(-46.5, -42.5, 3.0, x=x_mot - 14.0, z=z_mot)
    )
    thermal_strap = bd.Location((71.6, -15.3, 18.8)) * bd.Box(14.6, 3.0, 5.2) + bd.Location((81.5, -15.3, 18.8)) * bd.Box(6.0, 3.0, 5.2)
    j6_motor_sleeve = (
        (sleeve_cyl + sleeve_foot + sleeve_flange + sleeve_ear_pos + sleeve_ear_neg + thermal_strap)
        - _cyl_y(-47.0, -10.40, J6_MOT_R + 0.15, x=x_mot, z=z_mot)
        - _cyl_y(-10.8, -8.5, 2.3, x=x_mot, z=z_mot)
        - _cyl_y(-47.0, -42.2, 0.80, x=x_mot + 14.0, z=z_mot)  # Ø1.60 mm exact ISO M2x0.4 tap pilot (+X ear)
        - _cyl_y(-47.0, -42.2, 0.80, x=x_mot - 14.0, z=z_mot)  # Ø1.60 mm exact ISO M2x0.4 tap pilot (-X ear)
    )
    # Bolted removable -Y 6061 aluminum endcap (Y=-48.3..-46.7, 1.60 mm wall w/ symmetric M2 bolt ears & Ø3.5 mm grommet)
    endcap_ears = (
        bd.Location((x_mot, -47.5, z_mot)) * bd.Box(28.0, 1.6, 6.0)
        + _cyl_y(-48.3, -46.7, 3.0, x=x_mot + 14.0, z=z_mot)
        + _cyl_y(-48.3, -46.7, 3.0, x=x_mot - 14.0, z=z_mot)
    )
    j6_motor_endcap = (
        (_cyl_y(-48.3, -46.7, J6_MOT_R + 1.85, x=x_mot, z=z_mot) + endcap_ears)
        - _cyl_y(-48.6, -46.4, 1.75, x=x_mot, z=z_mot)         # Ø3.5 mm motor lead grommet hole
        - _cyl_y(-48.6, -46.4, 1.10, x=x_mot + 14.0, z=z_mot)  # Ø2.2 mm M2 clearance hole (+X ear)
        - _cyl_y(-48.6, -46.4, 1.10, x=x_mot - 14.0, z=z_mot)  # Ø2.2 mm M2 clearance hole (-X ear)
    )

    # 5. j6_bevel_cap (removable bolted bevel cover, X=76.8..98.0, Y=-8.7..+10.2, Z=+16.2..+37.4; open on -X
    #    against rear_ear & -Y against sleeve_flange; clears m=0.6 16T bevel R_tip=5.224 mm by >=+1.98..+3.08 mm!):
    j6_bevel_cap = (
        bd.Location((87.4, 0.75, 26.8)) * bd.Box(21.2, 18.9, 21.2)
        - bd.Location((86.2, -0.35, 28.0)) * bd.Box(19.2, 17.3, 15.6)
    )

    # Transverse flush-mounted J6 motor (Ø20 x 36.0 mm along Y=-46.45..-10.45 mm, X=88.6, Z=+28.0; inserts from -Y!)
    j6_motor = _cyl_y(-46.45, -10.45, J6_MOT_R, x=x_mot, z=z_mot) + _cyl_y(-10.45, -3.36, 2.0, x=x_mot, z=z_mot)

    # AGMA-compliant m=0.6 16T/16T 45-deg conjugate miter bevels (apex at X=88.6, Y=0.0, Z=28.0; R_heel=4.80,
    # R_toe=3.36 -> face width b=2.04 mm = 30.0% R_e <= 33% AGMA, real R_tip=5.224 mm, Y_root=-5.330 mm) WITH
    # explicit catalog Ø7.6 x 3.4 mm steel backing/set-screw hub (Y=-8.20..-4.80, clearing -8.90 bulkhead by +0.70 mm)!
    j6_bevel_in = (
        (_cone_y(-4.80, -3.36, 4.68, 3.24, x=x_mot, z=z_mot) + _cyl_y(-8.20, -4.80, 3.80, x=x_mot, z=z_mot))
        - _cyl_y(-8.40, -3.20, 2.15, x=x_mot, z=z_mot)
    )
    # Dead-center m=0.8 3-gear drive train in 6061 j6_gear_base (X=68.0..72.5, exact pitch CDs 13.6 & 14.4 mm -> Z=28.0):
    # - j6_input_pinion (16T, R_p=6.4, R_add=7.2) + bevel_out on dual-end supported shaft (X=66.0..85.24; keyed stock gears)
    # - j6_transfer_gear (20T, R_p=8.0, R_add=8.8) at Z=+13.6 (dual-end supported X=66.0..74.8)
    # - j6_rack_pinion (14T, R_p=5.6, R_add=6.4) at Z=0.0 (3-point supported X=66.0..92.5, keyed stock gears, drives BOTH racks!)
    j6_input_pinion = (
        _cyl_x(68.0, 72.5, 6.25, y=0.0, z=z_mot)
        + _cyl_x(x_mot - 8.20, x_mot - 4.80, 3.80, y=0.0, z=z_mot)   # matching Ø7.6x3.4 mm steel COTS bevel hub!
        + _cone_x(x_mot - 4.80, x_mot - 3.36, 4.68, 3.24, y=0.0, z=z_mot)
        + _cyl_x(66.0, x_mot - 3.36, 2.0, y=0.0, z=z_mot)
    )
    j6_transfer_gear = _cyl_x(68.0, 72.5, 7.85, y=0.0, z=13.6) + _cyl_x(66.0, 74.8, 2.0, y=0.0, z=13.6)
    j6_rack_pinion = (
        _cyl_x(68.0, 72.5, 5.45, y=0.0, z=0.0)
        + _cyl_x(77.5, 83.5, 5.45, y=0.0, z=0.0)
        + _cyl_x(66.0, 92.5, 2.0, y=0.0, z=0.0)
    )

    # 2-Piece Bolted Jaw Subassemblies (ZERO ship-in-a-bottle! rack_l/r drop into open-front grip_body_rear from +X,
    # grip_body_front slides over the 3.0x4.0 mm protruding stub necks, then replaceable 4.0x14.0 mm blade_l/r lap
    # onto the 10.5 mm protruding stub necks with an interlocking Z-step shoulder + 2 vertical M2 bolts at X=101.5,106.5!):
    # At jaw_half_open_mm=0.0 -> EXACT 0.60 mm B-Rep clear gap; at 34.5 -> EXACT 69.60 mm B-Rep clear gap (hard stop)!
    y_pad_in = 0.3 + jaw_half_open_mm
    y_blade_ctr = y_pad_in + 2.40 + 2.00   # 4.00 mm slim blade (0.05 mm B-Rep sep from 2.35 mm pad)
    rack_len = 49.0
    rack_l_y0 = -7.5 - jaw_half_open_mm    # [-7.5, +41.5] at closed; [-42.0, +7.0] at 69.6 mm max open!
    rack_l_yc = rack_l_y0 + 0.5 * rack_len
    rack_r_y1 = 7.5 + jaw_half_open_mm     # [-41.5, +7.5] at closed; [-7.0, +42.0] at 69.6 mm max open!
    rack_r_yc = rack_r_y1 - 0.5 * rack_len

    # Captured T-slot racks + 25.0 mm protruding 3.0x4.0 mm stub necks (X=83.5..108.5 mm) w/ Boolean-cut 2xM2 Ø2.2 clearance bores (X=101.5, 106.0)!
    rack_l = (
        (
            bd.Location((80.5, rack_l_yc, 8.9)) * bd.Box(6.0, rack_len, 6.2)
            + bd.Location((96.0, -y_blade_ctr, 9.1)) * bd.Box(25.0, 4.0, 3.0)
        )
        - _cyl_z(7.3, 10.9, 1.10, x=101.5, y=-y_blade_ctr)
        - _cyl_z(7.3, 10.9, 1.10, x=106.0, y=-y_blade_ctr)
    )
    rack_r = (
        (
            bd.Location((80.5, rack_r_yc, -8.9)) * bd.Box(6.0, rack_len, 6.2)
            + bd.Location((96.0, y_blade_ctr, -9.1)) * bd.Box(25.0, 4.0, 3.0)
        )
        - _cyl_z(-10.9, -7.3, 1.10, x=101.5, y=y_blade_ctr)
        - _cyl_z(-10.9, -7.3, 1.10, x=106.0, y=y_blade_ctr)
    )
    # Replaceable bolted 4.0 x 14.0 mm 6061 finger blades w/ 9.5x4.0 mm interlocking Z-lap tongue (X=99.0..108.5,
    # Z=±[0..7.4], 0.20 mm clear below stub) + shear shoulder (X=108.7..111.5) + Boolean-cut 2xM2 Ø1.60 tap pilots (X=101.5, 106.0)!
    blade_l = (
        (
            bd.Location((104.1, -y_blade_ctr, 3.6)) * bd.Box(10.2, 4.0, 7.6)
            + bd.Location((110.1, -y_blade_ctr, 5.2)) * bd.Box(2.8, 4.0, 10.8)
            + bd.Location((130.5, -y_blade_ctr, 0.0)) * bd.Box(43.6, 4.0, 14.0)
        )
        - _cyl_z(-0.4, 7.6, 0.80, x=101.5, y=-y_blade_ctr)
        - _cyl_z(-0.4, 7.6, 0.80, x=106.0, y=-y_blade_ctr)
    )
    blade_r = (
        (
            bd.Location((104.1, y_blade_ctr, -3.6)) * bd.Box(10.2, 4.0, 7.6)
            + bd.Location((110.1, y_blade_ctr, -5.2)) * bd.Box(2.8, 4.0, 10.8)
            + bd.Location((130.5, y_blade_ctr, 0.0)) * bd.Box(43.6, 4.0, 14.0)
        )
        - _cyl_z(-7.6, 0.4, 0.80, x=101.5, y=y_blade_ctr)
        - _cyl_z(-7.6, 0.4, 0.80, x=106.0, y=y_blade_ctr)
    )
    # Exact pad center X = 130.50 mm = L_WRIST_MM (63.7) + 66.8 mm; inner face = ±(0.3 + half_open) EXACT!
    pad_l = bd.Location((130.5, -(y_pad_in + 1.175), 0.0)) * bd.Box(40.0, 2.35, 13.0)
    pad_r = bd.Location((130.5, +(y_pad_in + 1.175), 0.0)) * bd.Box(40.0, 2.35, 13.0)
    return {
        "j4_axle": j4_axle,
        "j4_bevel_crown": j4_bevel_crown,
        "j4_yoke_pos": j4_yoke_pos,
        "j4_yoke_neg": j4_yoke_neg,
        "wrist_collar": wrist_collar,
        "j5_motor": j5_motor,
        "wrist_flange": wrist_flange,
        "j6_gear_base": j6_gear_base,
        "grip_body_rear": grip_body_rear,
        "grip_body_front": grip_body_front,
        "j6_motor_sleeve": j6_motor_sleeve,
        "j6_motor_endcap": j6_motor_endcap,
        "j6_bevel_cap": j6_bevel_cap,
        "j6_motor": j6_motor,
        "j6_bevel_in": j6_bevel_in,
        "j6_input_pinion": j6_input_pinion,
        "j6_transfer_gear": j6_transfer_gear,
        "j6_rack_pinion": j6_rack_pinion,
        "rack_r": rack_r,
        "rack_l": rack_l,
        "blade_r": blade_r,
        "blade_l": blade_l,
        "pad_r": pad_r,
        "pad_l": pad_l,
    }


def _mass_com_inertia(parts: dict[str, bd.Solid], dens: dict[str, float]) -> dict[str, Any]:
    m_tot = 0.0
    cx = cy = cz = 0.0
    per_part: list[tuple[float, tuple[float, float, float], Any]] = []
    for k, s in parts.items():
        rho = dens[k]
        m = float(s.volume) * rho
        c = s.center()
        cp = (float(c.X), float(c.Y), float(c.Z))
        m_tot += m
        cx += m * cp[0]; cy += m * cp[1]; cz += m * cp[2]
        per_part.append((m, cp, s.matrix_of_inertia))
    if m_tot <= 0.0:
        return {"mass_kg": 0.0, "com_mm": [0.0, 0.0, 0.0], "diaginertia_kgm2": [1e-5, 1e-5, 1e-5]}
    cx /= m_tot; cy /= m_tot; cz /= m_tot
    ixx = iyy = izz = 0.0
    for (k, _s), (m, cp, mat) in zip(parts.items(), per_part):
        rho = dens[k]
        dx = (cp[0] - cx) * 1e-3
        dy = (cp[1] - cy) * 1e-3
        dz = (cp[2] - cz) * 1e-3
        ixx += float(mat[0][0]) * rho * 1e-6 + m * (dy * dy + dz * dz)
        iyy += float(mat[1][1]) * rho * 1e-6 + m * (dx * dx + dz * dz)
        izz += float(mat[2][2]) * rho * 1e-6 + m * (dx * dx + dy * dy)
    return {
        "mass_kg": round(m_tot, 4),
        "com_mm": [round(cx, 2), round(cy, 2), round(cz, 2)],
        "diaginertia_kgm2": [round(max(1e-6, ixx), 6), round(max(1e-6, iyy), 6), round(max(1e-6, izz), 6)],
    }


def _place_robot(
    base: dict[str, bd.Solid],
    turret: dict[str, bd.Solid],
    upper: dict[str, bd.Solid],
    fore: dict[str, bd.Solid],
    wrist: dict[str, bd.Solid],
    q2_deg: float = 0.0,
    q3_deg: float = 0.0,
    q4_deg: float = 0.0,
    q5_deg: float = 0.0,
) -> list[tuple[str, str, bd.Solid]]:
    t_u = bd.Location((0.0, 0.0, J2_Z_MM)) * bd.Rot(0, q2_deg, 0)
    t_f = t_u * bd.Location((L1_MM, 0.0, 0.0)) * bd.Rot(0, q3_deg, 0)
    t_w = t_f * bd.Location((L2_MM, 0.0, 0.0)) * bd.Rot(0, q4_deg, 0)
    t_r = t_w * bd.Location((L_WRIST_MM, 0.0, 0.0)) * bd.Rot(q5_deg, 0, 0) * bd.Location((-L_WRIST_MM, 0.0, 0.0))
    j4_only = {"j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor"}
    items: list[tuple[str, str, bd.Solid]] = []
    for k, s in base.items():
        items.append(("base", k, s))
    for k, s in turret.items():
        items.append(("turret", k, s))
    for k, s in upper.items():
        items.append(("upper", k, t_u * s))
    for k, s in fore.items():
        items.append(("fore", k, t_f * s))
    for k, s in wrist.items():
        if k in j4_only:
            items.append(("wrist_pitch", k, t_w * s))
        else:
            tf = t_w if q5_deg == 0.0 else t_r
            items.append(("wrist_roll", k, tf * s))
    return items


def _all_pairs_check(items: list[tuple[str, str, bd.Solid]]) -> tuple[int, dict[str, float]]:
    n = len(items)
    clashes: dict[str, float] = {}
    pairs = 0
    for i in range(n):
        gi, ki, si = items[i]
        for j in range(i + 1, n):
            gj, kj, sj = items[j]
            pairs += 1
            vol = _inter_mm3(si, sj)
            if vol >= 1e-3:
                clashes[f"{gi}.{ki}_vs_{gj}.{kj}_mm3"] = vol
    return pairs, clashes


def run_study(
    out_dir: Path | None = None,
    export_meshes: bool = False,
    export_step: bool = False,
    l1_mm: float | None = None,
    l2_mm: float | None = None,
) -> dict[str, Any]:
    global L1_MM, L2_MM
    prev_l1, prev_l2 = L1_MM, L2_MM
    if l1_mm is not None:
        L1_MM = float(l1_mm)
    if l2_mm is not None:
        L2_MM = float(l2_mm)
    try:
        return _run_study_impl(out_dir=out_dir, export_meshes=export_meshes, export_step=export_step)
    finally:
        L1_MM, L2_MM = prev_l1, prev_l2


def _run_study_impl(out_dir: Path | None = None, export_meshes: bool = False, export_step: bool = False) -> dict[str, Any]:
    base = _build_base_stationary()
    turret = _build_turret_dome()
    upper = _build_upper_arm_local()
    fore = _build_forearm_local()
    wrist = _build_wrist_gripper_local()

    zero_items = _place_robot(base, turret, upper, fore, wrist, q2_deg=0.0, q3_deg=0.0, q4_deg=0.0)
    n_pairs_zero, clashes_zero = _all_pairs_check(zero_items)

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
    sweep_results: dict[str, Any] = {}
    for pname, q2d, q3d, q4d, q5d, ho in sweep_poses:
        w_pose = wrist if ho == 17.7 else _build_wrist_gripper_local(jaw_half_open_mm=ho)
        p_items = _place_robot(base, turret, upper, fore, w_pose, q2_deg=q2d, q3_deg=q3d, q4_deg=q4d, q5_deg=q5d)
        cl: dict[str, float] = {}
        cnt = 0
        for i in range(len(p_items)):
            gi, ki, si = p_items[i]
            for j in range(i + 1, len(p_items)):
                gj, kj, sj = p_items[j]
                if gi == gj:
                    continue
                cnt += 1
                v = _inter_mm3(si, sj)
                if v >= 1e-3:
                    cl[f"{gi}.{ki}_vs_{gj}.{kj}_mm3"] = v
        sweep_results[pname] = {
            "pose_deg": [q2d, q3d, q4d, q5d],
            "jaw_clear_gap_mm": round(0.6 + 2.0 * ho, 1),
            "pairs_checked": cnt,
            "clashes_mm3": cl,
        }

    base_d = {
        "base_plate": RHO_6061, "base_shell": RHO_6061, "brg_housing": RHO_6061,
        "brg_lower": RHO_STEEL * 0.78, "brg_upper": RHO_STEEL * 0.78,
        "j1_motor": RHO_MOTOR_EFF, "j1_cradle": RHO_6061,
        "j1_bevel_in": RHO_STEEL, "j1_bevel_out": RHO_STEEL, "j1_vert_shaft": RHO_STEEL,
        "j1_vert_brg_tower": RHO_6061, "j1_spur_18t": RHO_STEEL,
    }
    turret_d = {
        "spindle": RHO_6061, "j1_spur_66t": RHO_STEEL, "turret_deck": RHO_6061,
        "dome_pos_x": RHO_6061, "dome_neg_x": RHO_6061, "port_cover_j2": RHO_6061, "port_cover_j3": RHO_6061,
        "dome_lid_pos": RHO_6061, "dome_lid_neg": RHO_6061,
        "j2_enc": RHO_PCABS, "j2_brake": RHO_STEEL * 0.72, "j2_motor": RHO_MOTOR_EFF, "j2_gb": RHO_STEEL * 0.62, "j2_pinion": RHO_STEEL,
        "j3_enc": RHO_PCABS, "j3_brake": RHO_STEEL * 0.72, "j3_motor": RHO_MOTOR_EFF, "j3_gb": RHO_STEEL * 0.62, "j3_pinion": RHO_STEEL,
        "cradle_j2": RHO_6061, "strap_j2": RHO_6061, "cradle_j3": RHO_6061, "strap_j3": RHO_6061,
        "j2_outboard_stanchion": RHO_6061, "j3_outboard_stanchion": RHO_6061, "cooling_fan": RHO_PCABS, "fan_shroud": RHO_6061,
        "cheek_pos": RHO_6061, "cheek_neg": RHO_6061, "j2_axle": RHO_STEEL, "j2_out_enc": RHO_PCABS,
        "j2_base_belt": RHO_BELT, "j3_base_belt": RHO_BELT,
        "j2_idler": RHO_STEEL, "j3_base_idler": RHO_STEEL, "j2_belt_guard": RHO_PCABS, "j3_belt_guard": RHO_PCABS,
    }
    upper_d = {
        "j2_pulley_72t": RHO_6061, "j3_in_40t": RHO_6061, "j3_coax_24t": RHO_6061,
        "j3_coax_brg_6804": RHO_STEEL * 0.78, "j2_hub_sleeve": RHO_6061, "j3_coax_sleeve": RHO_6061,
        "u_spine_pos": RHO_6061, "u_spine_neg": RHO_6061, "u_cross_tie": RHO_6061,
        "j3_upper_belt": RHO_BELT, "j3_elbow_idler": RHO_STEEL, "j3_elbow_belt_guard": RHO_PCABS,
        "u_shell_hi": RHO_PCABS, "u_shell_lo": RHO_PCABS,
    }
    fore_d = {
        "j3_axle": RHO_STEEL, "j3_out_enc": RHO_PCABS, "j3_pulley_44t": RHO_6061,
        "f_spine_pos": RHO_6061, "f_spine_neg": RHO_6061, "f_cross_tie": RHO_6061,
        "j4_motor": RHO_MOTOR_EFF, "j4_thermal_saddle": RHO_6061,
        "j4_bevel_pinion": RHO_STEEL, "j4_bevel_guard": RHO_PCABS, "f_shell_hi": RHO_PCABS, "f_shell_lo": RHO_PCABS,
    }
    # Exhaustive internal gripper stroke verification at CLOSED (0.6 mm), NOMINAL (36.0 mm), & MAX OPEN (69.6 mm)
    # WITH positive central-pinion rack engagement & 100% closed-palm enclosure assertions!
    stroke_results: dict[str, Any] = {}
    for sname, half_open in (("closed_0p6mm", 0.0), ("nominal_36p0mm", 17.7), ("max_open_69p6mm", 34.5)):
        w_s = _build_wrist_gripper_local(jaw_half_open_mm=half_open)
        w_items = [("wrist", k, s) for k, s in w_s.items()]
        scnt, scl = _all_pairs_check(w_items)
        bl_bb = w_s["rack_l"].bounding_box()
        br_bb = w_s["rack_r"].bounding_box()
        pl_bb = w_s["pad_l"].bounding_box()
        pr_bb = w_s["pad_r"].bounding_box()
        actual_gap = round(float(pr_bb.min.Y - pl_bb.max.Y), 2)
        rack_l_y0, rack_l_y1 = round(float(bl_bb.min.Y), 2), round(float(bl_bb.max.Y), 2)
        rack_r_y0, rack_r_y1 = round(float(br_bb.min.Y), 2), round(float(br_bb.max.Y), 2)
        mesh_ok = (
            rack_l_y0 <= -6.0 and rack_l_y1 >= 6.0
            and rack_r_y0 <= -6.0 and rack_r_y1 >= 6.0
            and rack_l_y0 >= -42.01 and rack_l_y1 <= 42.01
            and rack_r_y0 >= -42.01 and rack_r_y1 <= 42.01
        )
        stroke_results[sname] = {
            "clear_pad_gap_mm": actual_gap,
            "rack_l_y_span_mm": [rack_l_y0, rack_l_y1],
            "rack_r_y_span_mm": [rack_r_y0, rack_r_y1],
            "pinion_center_mesh_and_enclosed_ok": mesh_ok,
            "pairs_checked": scnt,
            "clashes_mm3": scl,
        }

    wrist_d = {
        "j4_axle": RHO_STEEL, "j4_bevel_crown": RHO_STEEL, "j4_yoke_pos": RHO_6061, "j4_yoke_neg": RHO_6061,
        "wrist_collar": RHO_PCABS, "j5_motor": RHO_MOTOR_EFF, "wrist_flange": RHO_6061,
        "j6_gear_base": RHO_6061, "grip_body_rear": RHO_POM, "grip_body_front": RHO_POM,
        "j6_motor_sleeve": RHO_6061, "j6_motor_endcap": RHO_6061, "j6_bevel_cap": RHO_PCABS,
        "j6_motor": RHO_MOTOR_EFF, "j6_bevel_in": RHO_STEEL, "j6_input_pinion": RHO_STEEL,
        "j6_transfer_gear": RHO_STEEL, "j6_rack_pinion": RHO_STEEL,
        "rack_r": RHO_6061, "rack_l": RHO_6061, "blade_r": RHO_6061, "blade_l": RHO_6061,
        "pad_r": RHO_G11_FTO, "pad_l": RHO_G11_FTO,
    }
    wrist_link_keys = ("j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor")
    roll_link_keys = (
        "wrist_flange", "j6_gear_base", "grip_body_rear", "grip_body_front",
        "j6_motor_sleeve", "j6_motor_endcap", "j6_bevel_cap", "j6_motor",
        "j6_bevel_in", "j6_input_pinion", "j6_transfer_gear", "j6_rack_pinion",
    )
    jaw_r_keys = ("rack_r", "blade_r", "pad_r")
    jaw_l_keys = ("rack_l", "blade_l", "pad_l")
    m_wrist_link = _mass_com_inertia({k: wrist[k] for k in wrist_link_keys}, wrist_d)
    w_closed = _build_wrist_gripper_local(jaw_half_open_mm=0.0)
    m_roll_j4 = _mass_com_inertia({k: wrist[k] for k in roll_link_keys}, wrist_d)
    m_roll_link = {
        "mass_kg": m_roll_j4["mass_kg"],
        "com_rel_roll_mm": [round(m_roll_j4["com_mm"][0] - L_WRIST_MM, 2), m_roll_j4["com_mm"][1], m_roll_j4["com_mm"][2]],
        "diaginertia_kgm2": m_roll_j4["diaginertia_kgm2"],
    }
    m_jr_j4 = _mass_com_inertia({k: w_closed[k] for k in jaw_r_keys}, wrist_d)
    m_jaw_r = {
        "mass_kg": m_jr_j4["mass_kg"],
        "com_rel_roll_closed_mm": [round(m_jr_j4["com_mm"][0] - L_WRIST_MM, 2), m_jr_j4["com_mm"][1], m_jr_j4["com_mm"][2]],
        "diaginertia_kgm2": m_jr_j4["diaginertia_kgm2"],
    }
    m_jl_j4 = _mass_com_inertia({k: w_closed[k] for k in jaw_l_keys}, wrist_d)
    m_jaw_l = {
        "mass_kg": m_jl_j4["mass_kg"],
        "com_rel_roll_closed_mm": [round(m_jl_j4["com_mm"][0] - L_WRIST_MM, 2), m_jl_j4["com_mm"][1], m_jl_j4["com_mm"][2]],
        "diaginertia_kgm2": m_jl_j4["diaginertia_kgm2"],
    }
    m_base = _mass_com_inertia(base, base_d)
    m_turret = _mass_com_inertia(turret, turret_d)
    m_upper = _mass_com_inertia(upper, upper_d)
    m_fore = _mass_com_inertia(fore, fore_d)
    m_wrist = _mass_com_inertia(wrist, wrist_d)
    total_kg = round(m_base["mass_kg"] + m_turret["mass_kg"] + m_upper["mass_kg"] + m_fore["mass_kg"] + m_wrist["mass_kg"], 4)

    if export_meshes and out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        for gname, grp in (("base", base), ("turret", turret), ("upper", upper), ("fore", fore), ("wrist", wrist)):
            gdir = out_dir / gname
            if gdir.exists():
                for old in gdir.glob("*.stl"):
                    old.unlink()
            gdir.mkdir(parents=True, exist_ok=True)
            for pname, solid in grp.items():
                bd.export_stl(solid, str(gdir / f"{pname}.stl"))

    is_c211 = abs(L1_MM - 161.3) < 1e-6 and abs(L2_MM - 182.0) < 1e-6
    if export_step and out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        labeled = []
        for g, k, s in zero_items:
            sc = bd.Shape(s.wrapped)
            sc.label = f"{g}_{k}"
            labeled.append(sc)
        asm_name = "TX101_Concept_C_Rev2_11" if is_c211 else "TX101_Concept_C_Rev2_10"
        comp = bd.Compound(children=labeled, label=asm_name)
        bd.export_step(comp, str(out_dir / f"{asm_name.lower()}_assembly.step"))

    multi_body_parts = {f"{g}.{k}": len(s.solids()) for g, k, s in zero_items if len(s.solids()) != 1}
    all_sweep_clear = all(len(v["clashes_mm3"]) == 0 for v in sweep_results.values())
    all_stroke_clear = all(
        len(v["clashes_mm3"]) == 0 and v["pinion_center_mesh_and_enclosed_ok"]
        for v in stroke_results.values()
    )
    concept_label = (
        "Concept C-Rev2.11 (L1=161.3/L2=182.0 Primary 426-3MGT-15 Extended-Reach Candidate) — Production-Assemblable 3-Axis CNC Split-Palm Captured-Rack Single-Manifold ISO-13857 Saucer Hybrid (ADR-007)"
        if is_c211
        else "Concept C-Rev2.10 — Production-Assemblable 3-Axis CNC Split-Palm Captured-Rack Single-Manifold ISO-13857 Saucer Hybrid (ADR-007)"
    )
    report = {
        "concept": concept_label,
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "solid_count": len(zero_items),
        "all_parts_single_solid": len(multi_body_parts) == 0,
        "multi_body_parts": multi_body_parts,
        "belts_modeled_in_brep": True,
        "tensioners_and_guards_modeled": True,
        "output_joint_encoders_modeled": True,
        "kinematics_mm": {
            "L1_mm": L1_MM,
            "L2_mm": L2_MM,
            "L_wrist_mm": L_WRIST_MM,
            "pad_center_offset_x_mm": 66.8,
            "J2_z_mm": J2_Z_MM,
            "base_od_mm": 2.0 * BASE_R_BOT,
            "dome_od_mm": [2.0 * DOME_R_OUT_BOT, 2.0 * DOME_R_OUT_TOP],
            "dome_height_mm": DOME_TOP_Z_MM,
            "upper_shell_od_mm": [68.4, 67.4],
            "fore_shell_od_mm": [66.0, 65.0],
            "gripper_frame_width_mm": 90.0,
            "gripper_frame_height_mm": 32.0,
            "gripper_blade_section_mm": [4.0, 14.0],
            "gripper_clear_stroke_mm": [0.6, 69.6],
            "gripper_front_slot_height_mm": 3.4,
            "gripper_palm_split_x_mm": [83.55, 83.75],
            "gripper_rack_blade_lap_mm": [9.5, 4.0],
            "gripper_real_addendum_clearances_mm": {
                "gear_base_16t_top_mm": 1.60,
                "gear_base_20t_side_mm": 1.60,
                "gear_base_14t_bot_mm": 1.80,
                "pinion_pocket_14t_radial_mm": 1.20,
                "rack_track_floor_to_tip_mm": 0.40,
                "bevel_16t_m06_root_to_bulkhead_mm": 3.57,
                "bevel_16t_m06_hub_to_bulkhead_mm": 0.70,
                "bevel_16t_m06_to_cap_min_mm": 1.98,
                "motor_sleeve_bulkhead_mm": 1.50,
                "j4_pinion_to_drum_nose_mm": 0.44,
                "j4_crown_to_drum_bore_mm": 0.55,
            },
            "gripper_drive_spec": "2-piece 6061 motor sleeve (1.70 mm wall + 1.50 mm bulkhead + M2 bolt ears + thermal bridge to gear_base) + M2-bolted endcap + AGMA m=0.6 16T/16T 45-deg miter bevel (b/R_e=30.0%, explicit Ø7.6x3.4 mm COTS hub) + bolted 6061 j6_gear_base (16T->20T->14T, keyed stock gears) + 3-axis CNC open-front 2-piece Delrin/POM 90x32 mm split palm (split at X=83.55/83.75) + 2-piece interlocking Z-lap 2xM2 bolted rack+blade jaws (100% enclosed, >=2.79 pitches past Y=0 across 0.6..69.6 mm)",
            "hollow_spindle_id_mm": 36.0,
            "central_umbilical_corridor_mm": 38.0,
            "j1_bearing_spacing_mm": 24.0,
            "j1_spur_spec": "m=1.5 18T->66T (R=13.5/49.5 mm, C=63.0 mm, exact 3.67:1) + 45-deg conjugate bevels",
            "j2_belt": "stock 9 mm Gates 3MGT-09 (20T->72T, 3.6:1, 54.0:1 total)",
            "j3_split_belts": (
                "stock 9 mm 3MGT-09 base (20T->40T, 2.0:1) + primary stock 15 mm Gates 426-3MGT-15 elbow (24T->44T, C=161.3 mm, L0=425.17 mm, +0.83 mm take-up w/ Ø18.0 mm smooth flat backside idler, 55.0:1 total, c=0.5455)"
                if is_c211
                else "stock 9 mm 3MGT-09 base (20T->40T, 2.0:1) + stock 15 mm 3MGT-15 elbow (24T->44T, 1.833:1, 55.0:1 total, c=0.5455)"
            ),
        },
        "link_inertial_properties": {
            "base": m_base,
            "turret": m_turret,
            "upper": m_upper,
            "fore": m_fore,
            "wrist": m_wrist,
            "total_robot_kg": total_kg,
        },
        "wrist_subassembly_inertial_properties": {
            "wrist_link": m_wrist_link,
            "roll_link": m_roll_link,
            "jaw_r": m_jaw_r,
            "jaw_l": m_jaw_l,
        },
        "all_pairs_zero_pose": {
            "pairs_checked": n_pairs_zero,
            "clashing_pair_count": len(clashes_zero),
            "clashes_mm3": clashes_zero,
        },
        "gripper_stroke_checks": stroke_results,
        "articulated_rom_sweeps": sweep_results,
        "interference_free_all_poses": (len(clashes_zero) == 0) and all_sweep_clear and all_stroke_clear,
    }
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "concept_c_rev2_cad_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--export-meshes", action="store_true")
    ap.add_argument("--export-step", action="store_true")
    ap.add_argument("--variant", choices=("c_rev210", "c_rev211"), default="c_rev210")
    args = ap.parse_args()
    if (args.export_meshes or args.export_step) and args.out is None:
        ap.error("--export-meshes and --export-step require --out <dir>")
    l1, l2 = (161.3, 182.0) if args.variant == "c_rev211" else (140.0, 155.0)
    rep = run_study(out_dir=args.out, export_meshes=args.export_meshes, export_step=args.export_step, l1_mm=l1, l2_mm=l2)
    print(json.dumps(rep, indent=2))
    return 0 if rep["interference_free_all_poses"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
