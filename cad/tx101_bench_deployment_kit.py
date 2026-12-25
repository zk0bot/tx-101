#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Soup-to-Nuts Production Bench-Deployment Kit CAD + A-to-Z Manifest.

Zero-CNC universal bench-deployment CAD assembly mounting directly under TX-101's
fixed_base_plate_6061 (Z=0.0..4.75 mm):
  - 38 mm butcher-block / laminate benchtop (700 x 600 mm, Z=-42.75..-4.75 mm)
  - 4.75 mm ESD workspace mat (Z=-4.75..0.0 mm) flush with TX-101 base, cube & front_cam
  - Universal 4-in-1 6061-T6 sub-plate (Z=-4.75..0.0 mm) supporting dual steel C-clamps
    (SO-101 zero-drill default, 15-65 mm bench thickness), 100x100 VESA / 25 mm optical
    breadboard M6 slots, and 4040 T-slot mounting holes
  - 2x Forged Steel C-clamps w/ non-marring 3 mm EPDM pads & chrome T-handles
  - Yellow/Red NC Latching E-Stop box (G4) outside arm reach w/ lid & bench fasteners
  - 24 V / 15 A (360 W) PSU brick (LRS-350-24 class) + AC mains cord
  - Optional B6 Modular Tool-Battery/LiFePO4 UPS dock (XT60 jumper)
  - Linux Host Mini-PC / Jetson Orin Nano + powered USB-3.0 hub
  - Overhead top_cam aluminum desk-clamp boom (Z=580 mm)
  - All 11 routed cable harnesses as 3D swept tubes secured by 6x PETG P-clips w/ M4 screws

PRE_G6_CAD_SCREENING: export binaries to /tmp only (zero binary CAD blobs in git).

Usage:
    python cad/tx101_bench_deployment_kit.py --out /tmp/tx101_bench_kit_out
    python cad/tx101_bench_deployment_kit.py --out /tmp/tx101_bench_kit_out --manifest-out docs/tx101_soup_to_nuts_manifest.json
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
from pathlib import Path

from build123d import (
    Align,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    Line,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    Rot,
    SlotOverall,
    Spline,
    export_step,
    export_stl,
    extrude,
    make_face,
    sweep,
)

BENCH_Z_TOP = -4.75
BENCH_T = 38.0
BENCH_X0, BENCH_X1 = -168.0, 532.0   # 700 mm deep
BENCH_Y0, BENCH_Y1 = -300.0, 300.0   # 600 mm wide

COLORS = {
    "butcher_block":      Color(0.56, 0.39, 0.23),
    "esd_mat":            Color(0.11, 0.16, 0.19),
    "subplate_6061":      Color(0.68, 0.72, 0.76),
    "forged_steel":       Color(0.26, 0.29, 0.34),
    "chrome_steel":       Color(0.86, 0.89, 0.92),
    "bolt_steel":         Color(0.20, 0.22, 0.26),
    "epdm_pad":           Color(0.06, 0.07, 0.08),
    "estop_yellow":       Color(0.95, 0.74, 0.06),
    "estop_red":          Color(0.82, 0.08, 0.08),
    "psu_silver":         Color(0.70, 0.73, 0.77),
    "psu_black":          Color(0.10, 0.12, 0.15),
    "b6_blue_petg":       Color(0.08, 0.30, 0.66),
    "minipc_charcoal":    Color(0.13, 0.15, 0.19),
    "hub_slate":          Color(0.18, 0.21, 0.26),
    "boom_black_al":      Color(0.12, 0.13, 0.15),
    "dark_lens":          Color(0.04, 0.05, 0.09),
    "cable_ac_black":     Color(0.08, 0.08, 0.09),
    "cable_24v_red":      Color(0.84, 0.14, 0.12),
    "cable_gnd_dark":     Color(0.15, 0.16, 0.18),
    "cable_brake_orange": Color(0.94, 0.42, 0.08),
    "cable_aux_green":    Color(0.12, 0.68, 0.28),
    "cable_usb_cyan":     Color(0.10, 0.56, 0.82),
    "yellow_xt60":        Color(0.95, 0.72, 0.06),
    "pclip_petg":         Color(0.10, 0.36, 0.74),
}


def _shcs(nom_d: float, head_h: float, pos, axis_rot=(0.0, 0.0, 0.0)):
    head_r = nom_d * 0.85
    hex_r = nom_d * 0.44
    pts = [(hex_r * math.cos(math.radians(a)), hex_r * math.sin(math.radians(a))) for a in range(0, 360, 60)]
    with BuildPart() as bp:
        Cylinder(radius=head_r, height=head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations((0, 0, head_h - head_h * 0.56)):
            with BuildSketch(Plane.XY):
                with BuildLine():
                    for i in range(6):
                        Line(pts[i], pts[(i + 1) % 6])
                make_face()
            extrude(amount=head_h * 0.65, mode=Mode.SUBTRACT)
    return bp.part.moved(Pos(*pos) * Rot(*axis_rot))


def _cable(pts: list[tuple[float, float, float]], radius: float):
    with BuildPart() as bp:
        with BuildLine() as path:
            Spline(pts)
        with BuildSketch(Plane(origin=pts[0], z_dir=path.line % 0)):
            Circle(radius)
        sweep(path=path.line)
    return bp.part


def _add_c_clamp(add, prefix: str, edge_x: float, cy: float, z_top_plate: float = 0.0, z_bot_desk: float = BENCH_Z_TOP - BENCH_T):
    """Forged steel C-clamp biting bench edge at X=edge_x, Y=cy (single unioned C-frame)."""
    spine_x = edge_x - 36.0
    frame = (
        Box(58.0, 22.0, 12.0, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Pos(spine_x, cy, z_top_plate + 3.0))
        + Box(14.0, 22.0, (z_top_plate + 15.0) - (z_bot_desk - 38.0), align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Pos(spine_x, cy, z_bot_desk - 38.0))
        + Box(58.0, 22.0, 13.0, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(Pos(spine_x, cy, z_bot_desk - 38.0))
    )
    add(frame, f"{prefix}_frame", "forged_steel")
    add(Cylinder(13.0, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(edge_x + 16.0, cy, z_top_plate)),
        f"{prefix}_pad_top", "epdm_pad")
    add(Cylinder(13.0, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(edge_x + 16.0, cy, z_bot_desk - 3.0)),
        f"{prefix}_pad_bot", "epdm_pad")
    add(Cylinder(5.5, 48.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(edge_x + 16.0, cy, z_bot_desk - 51.0)),
        f"{prefix}_screw", "chrome_steel")
    add(Cylinder(3.6, 56.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
        Pos(edge_x + 16.0, cy, z_bot_desk - 54.8) * Rot(90, 0, 0)), f"{prefix}_t_handle", "chrome_steel")


def _add_pclip(add, prefix: str, pos: tuple[float, float, float]):
    x, y, z = pos
    add(Box(14.0, 10.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(x, y, z)),
        f"{prefix}_body", "pclip_petg")
    add(_shcs(4.0, 2.5, (x + 4.5, y, z + 6.05)), f"{prefix}_m4", "bolt_steel")


def build_manifest() -> dict:
    """Authoritative A-to-Z soup-to-nuts fastener, mounting, power, and wire-harness manifest."""
    fasteners = [
        {"group": "F-01", "location": "TX-101 base <-> Universal sub-plate", "spec": "ISO 4762 M6x16 SHCS (A2-70) + DIN 125 M6 washer + DIN 985 M6 nyloc nut", "qty": 4, "threadlocker": "Nyloc (none)", "torque_nm": 8.0},
        {"group": "F-02", "location": "Mode 2 optical/VESA 100x100 bench mount (alt)", "spec": "ISO 4762 M6x55 SHCS + DIN 9021 M6 fender washer + DIN 985 M6 nyloc", "qty": 4, "threadlocker": "Loctite 243 optional", "torque_nm": 8.5},
        {"group": "F-03", "location": "Mode 3 4040 T-slot rail mount (alt)", "spec": "ISO 4762 M6x16 SHCS + DIN 125 M6 washer + M6 drop-in T-nut", "qty": 4, "threadlocker": "Loctite 243", "torque_nm": 8.0},
        {"group": "F-04", "location": "Mode 1 Dual steel C-clamps (SO-101 default)", "spec": "Forged steel C-clamp 65 mm opening, >=400 N preload ea., 3 mm EPDM pads", "qty": 2, "threadlocker": "N/A (hand-lock T-handle)", "torque_nm": None},
        {"group": "F-05", "location": "Pedestal standoffs (fixed base -> stator ring)", "spec": "ISO 4762 M4x45 SHCS + DIN 125 M4 washer", "qty": 4, "threadlocker": "Loctite 243", "torque_nm": 2.4},
        {"group": "F-06", "location": "J1 hollow spindle -> rotating turret deck", "spec": "ISO 4762 M4x12 SHCS + DIN 125 M4 washer", "qty": 6, "threadlocker": "Loctite 243", "torque_nm": 2.4},
        {"group": "F-07", "location": "M1/M2/M3 primary motor flanges", "spec": "ISO 4762 M3x10 / M4x12 SHCS (per G3 motor freeze)", "qty": 12, "threadlocker": "Loctite 243", "torque_nm": 1.8},
        {"group": "F-08", "location": "M2/M3 0 W spring brake endbells", "spec": "ISO 4762 M3x8 SHCS", "qty": 6, "threadlocker": "Loctite 243", "torque_nm": 1.1},
        {"group": "F-09", "location": "ADR-08 J2 CNC hubs & J2 72T drive clamp", "spec": "ISO 4762 M3x10 SHCS", "qty": 10, "threadlocker": "Loctite 243", "torque_nm": 1.1},
        {"group": "F-10", "location": "F2 forearm belt access cover + TPU gasket", "spec": "ISO 4762 M3x8 SHCS", "qty": 4, "threadlocker": "None (field-serviceable)", "torque_nm": 0.9},
        {"group": "F-11", "location": "J4/J5 planetary motor flanges & coupler", "spec": "ISO 4762 M2.5x8 / M3x8 SHCS", "qty": 12, "threadlocker": "Loctite 243", "torque_nm": 0.8},
        {"group": "F-12", "location": "J6 4-gear spur yoke & G11-FTO jaw root lugs", "spec": "ISO 4762 M3x8 SHCS + 4x d5x22.6 mm dowel pins (ISO 8734)", "qty": 8, "threadlocker": "Loctite 243", "torque_nm": 0.9},
        {"group": "F-13", "location": "DRV8873 PCB standoffs (base rear deck)", "spec": "M3x6 brass M-F standoffs + ISO 7380 M3x6 BHCS", "qty": 8, "threadlocker": "None", "torque_nm": 0.6},
        {"group": "F-14", "location": "G4 E-stop enclosure lid & bench mount", "spec": "M4x12 SHCS (lid, 4x) + M5x16 wood/machine screw (bench, 2x)", "qty": 6, "threadlocker": "None", "torque_nm": 1.5},
        {"group": "F-15", "location": "PSU LRS-350-24 barrier & chassis", "spec": "M4 terminal barrier screws + 2x M4 bench tie-down", "qty": 6, "threadlocker": "None", "torque_nm": 1.2},
        {"group": "F-16", "location": "Cable routing P-clips (6x PETG)", "spec": "ISO 7380 M4x12 BHCS + DIN 125 M4 washer", "qty": 6, "threadlocker": "None", "torque_nm": 1.0},
        {"group": "F-17", "location": "Top_cam boom clamp & camera mount", "spec": "Aluminum desk C-clamp + 1/4\"-20 stainless thumbscrew", "qty": 2, "threadlocker": "N/A", "torque_nm": None},
    ]
    cables = [
        {"id": "W-01", "route": "AC Mains Wall -> PSU LRS-350-24", "spec": "18 AWG 3-conductor IEC-C14 cord, PE ground bonded", "shielded": False, "connector": "IEC-C14 / NEMA 5-15P", "length_m": 1.8, "rating": "125/250 VAC, 10 A"},
        {"id": "W-02", "route": "PSU 24V -> G4 E-Stop Input (K1)", "spec": "14 AWG silicone twin (+24V red / GND black), inline 15 A fuse", "shielded": False, "connector": "Fork lugs + XT60", "length_m": 0.55, "rating": "24 VDC, 15 A"},
        {"id": "W-03", "route": "G4 E-Stop Pole 1 -> TX-101 Downstream P-2 Bus", "spec": "14 AWG silicone twin (+24V red / GND black)", "shielded": False, "connector": "Keyed Amass XT60", "length_m": 0.45, "rating": "24 VDC, 15 A (360 W)"},
        {"id": "W-04", "route": "G4 E-Stop Pole 2 -> J2/J3 0W Brake Coils", "spec": "18 AWG orange twin, coil-side 24V TVS+D fast-decay clamp", "shielded": False, "connector": "2-pin JST-SM / Molex", "length_m": 0.65, "rating": "24 VDC, 2 A (<4 ms drop)"},
        {"id": "W-05", "route": "G4 E-Stop Aux Contact -> MCU nSLEEP / E-Stop In", "spec": "22 AWG twisted pair (green/white)", "shielded": True, "connector": "JST-XH 2-pin", "length_m": 0.50, "rating": "5 V / 3.3 V logic"},
        {"id": "W-06", "route": "Optional B6 UPS Dock -> Auxiliary OR-ing Header", "spec": "14 AWG silicone twin w/ ideal-diode OR-ing (<=2 ms switchover)", "shielded": False, "connector": "Keyed Amass XT60", "length_m": 0.50, "rating": "18-24 VDC, 15 A"},
        {"id": "W-07", "route": "Base PCB -> J1..J6 Motors (24V PWM Trunk)", "spec": "20 AWG high-flex silicone pairs (5 harness segments)", "shielded": False, "connector": "Molex Micro-Fit 3.0", "length_m": 0.90, "rating": "24 VDC, 4 A/ch"},
        {"id": "W-08", "route": "Base MCU -> AMT21 RS-485 & Home Switches", "spec": "26 AWG shielded twisted pair (5V/A/B/GND)", "shielded": True, "connector": "JST-GH / locking", "length_m": 0.95, "rating": "5 VDC logic"},
        {"id": "W-09", "route": "J5 Roll Crossing -> G11-FTO Tactile Daughter PCB", "spec": "28 AWG shielded high-flex PTFE/silicone (I2C + buffered piezo)", "shielded": True, "connector": "Keyed XT30 + JST-GH", "length_m": 0.25, "rating": "3.3/5 V, >=320 deg flex"},
        {"id": "W-10", "route": "Linux Host / Jetson -> TX-101 Controller MCU", "spec": "Galvanically isolated USB-C 2.0 data cable (1 kHz MCU, 50 Hz stream)", "shielded": True, "connector": "USB-C (latch/strain-relief)", "length_m": 1.0, "rating": "5 V isolated, 2 Mbps CDC"},
        {"id": "W-11", "route": "3x UVC Cameras (top/front/wrist) -> Powered USB-3 Hub", "spec": "3x shielded USB-A/C cables pinned by /dev/v4l/by-path/", "shielded": True, "connector": "USB-A / USB-C", "length_m": 1.2, "rating": "USB 3.0, <120 Mbps MJPEG"},
    ]
    return {
        "schema": "tx101-soup-to-nuts-manifest/v1",
        "status": "SIM_SCREENING_ONLY_G2_G15_OPEN",
        "bench_parameters": {
            "workspace_mm": [700, 600, 500],
            "bench_thickness_range_mm": [15, 65],
            "nominal_bench_slab_mm": BENCH_T,
            "esd_mat_mm": 4.75,
            "arm_max_reach_mm": 415.0,
            "estop_pos_xy_mm": [-75.0, -245.0],
            "top_cam_height_mm": 580.0,
            "front_cam_tilt_deg": 12.0,
        },
        "mounting_modes": [
            {"id": "mode_1_c_clamps", "recommended": True, "label": "Dual Forged Steel C-Clamps (SO-101 style)", "min_preload_n_each": 400.0, "target_sf": 3.0, "collaborative_only": False},
            {"id": "mode_2_m6_vesa", "recommended": False, "label": "4x M6 Bolts / 100x100 VESA / 25 mm Optical Breadboard", "target_sf": 10.0, "collaborative_only": False},
            {"id": "mode_3_4040_tslot", "recommended": False, "label": "2020 / 4040 Extrusion M6 T-Slot Nuts", "target_sf": 8.0, "collaborative_only": False},
            {"id": "mode_4_weighted_plate", "recommended": False, "label": "7 kg Weighted Sorbothane Plate (mu=0.70)", "mass_kg": 7.0, "mu": 0.70, "target_sf": 1.8, "collaborative_only": True},
        ],
        "power_modes": [
            {"id": "mode_a_wall_psu", "recommended": True, "label": "24 V / 15 A (360 W) Enclosed Wall PSU + G4/G15", "voltage_v": 24.0, "current_a": 15.0, "power_w": 360.0},
            {"id": "mode_b_b6_ups", "recommended": False, "label": "Modular B6 18-20 V Tool-Battery / LiFePO4 UPS Dock", "switchover_ms": 2.0, "runtime_h_band": [3.7, 5.2]},
            {"id": "mode_c_lab_psu", "recommended": False, "label": "Current-Limited Bench Lab PSU (G3/G15 Commissioning)", "voltage_v": 24.0, "current_limit_a": 3.0},
        ],
        "fastener_groups": fasteners,
        "total_fastener_count": sum(f["qty"] for f in fasteners),
        "cable_harness": cables,
    }


def build_kit_parts() -> list[tuple]:
    items = []

    def add(solid, label: str, mat: str):
        solid.label = label
        solid.color = COLORS[mat]
        items.append((solid, label, mat))

    bw, bd = BENCH_X1 - BENCH_X0, BENCH_Y1 - BENCH_Y0
    add(Box(bw, bd, BENCH_T, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(
        Pos(BENCH_X0, 0.0, BENCH_Z_TOP - BENCH_T)), "benchtop_butcher_block_38mm", "butcher_block")
    add(Box(388.0, 360.0, 4.75, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(
        Pos(92.0, 0.0, BENCH_Z_TOP)), "esd_workspace_mat_4p75mm", "esd_mat")

    with BuildPart() as bp_sp:
        with BuildSketch(Plane.XY):
            with Locations((-38.0, 0.0)):
                Rectangle(256.0, 284.0)
            for sx in (-125.0, -25.0):
                for sy in (-50.0, 50.0):
                    with Locations((sx, sy)):
                        SlotOverall(20.0, 6.6)
            for sx in (-130.0, 50.0):
                for sy in (-100.0, 100.0):
                    with Locations((sx, sy)):
                        Circle(3.3, mode=Mode.SUBTRACT)
            with Locations((-112.0, -90.0)):
                Circle(12.0, mode=Mode.SUBTRACT)
        extrude(amount=4.75)
    add(bp_sp.part.moved(Pos(0.0, 0.0, BENCH_Z_TOP)), "universal_subplate_6061", "subplate_6061")

    for idx, (bx, by) in enumerate(((67.0, 0.0), (-26.0, 65.0), (-26.0, -65.0), (-136.0, 0.0))):
        add(Cylinder(6.0, 1.4, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, 4.80)),
            f"base_m6_washer_{idx+1}", "chrome_steel")
        add(_shcs(6.0, 4.5, (bx, by, 6.25)), f"base_m6_shcs_{idx+1}", "bolt_steel")

    _add_c_clamp(add, "c_clamp_L", BENCH_X0, -118.0)
    _add_c_clamp(add, "c_clamp_R", BENCH_X0, 118.0)

    ex, ey = -75.0, -245.0
    add(Box(70.0, 70.0, 46.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(ex, ey, BENCH_Z_TOP)),
        "estop_box_yellow", "estop_yellow")
    add(Cylinder(13.0, 14.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(ex, ey, BENCH_Z_TOP + 46.1)),
        "estop_collar", "psu_black")
    add(Cylinder(22.0, 11.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(ex, ey, BENCH_Z_TOP + 60.2)),
        "estop_mushroom_red", "estop_red")
    for k, (dx, dy) in enumerate(((-28, -28), (28, -28), (-28, 28), (28, 28))):
        add(_shcs(4.0, 2.2, (ex + dx, ey + dy, BENCH_Z_TOP + 46.1)), f"estop_lid_bolt_{k+1}", "bolt_steel")

    px, py = -88.0, 224.0
    add(Box(136.0, 96.0, 32.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(px, py, BENCH_Z_TOP)),
        "psu_24v_15a_chassis", "psu_silver")
    add(Box(18.0, 78.0, 16.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(px - 68.0, py, BENCH_Z_TOP + 6.0)),
        "psu_terminal_strip", "psu_black")

    bx, by = 340.0, 232.0
    add(Box(136.0, 108.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, BENCH_Z_TOP)),
        "b6_dock_base_6061", "subplate_6061")
    add(Box(104.0, 88.0, 26.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, BENCH_Z_TOP + 6.1)),
        "b6_dock_riser", "psu_silver")
    add(Box(90.0, 74.0, 14.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, BENCH_Z_TOP + 32.2)),
        "b6_battery_shoe_fdm", "b6_blue_petg")
    add(Box(16.0, 12.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Pos(bx - 56.0, by, BENCH_Z_TOP + 18.0)),
        "b6_xt60_port", "yellow_xt60")

    hx, hy = 75.0, -242.0
    add(Box(128.0, 102.0, 38.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(hx, hy, BENCH_Z_TOP)),
        "host_minipc_jetson", "minipc_charcoal")
    add(Box(86.0, 36.0, 18.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(hx + 114.0, hy - 14.0, BENCH_Z_TOP)),
        "powered_usb3_hub", "hub_slate")

    bm_x = 120.0
    add(Box(48.0, 48.0, 36.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 - 6.0, BENCH_Z_TOP)),
        "top_cam_clamp_base", "boom_black_al")
    add(Box(24.0, 24.0, 580.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 - 12.0, BENCH_Z_TOP + 36.1)),
        "top_cam_mast", "boom_black_al")
    add(Box(22.0, 210.0, 22.0, align=(Align.CENTER, Align.MAX, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 - 12.0, BENCH_Z_TOP + 594.0)),
        "top_cam_arm", "boom_black_al")
    add(Box(34.0, 56.0, 24.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Pos(bm_x, 95.0, BENCH_Z_TOP + 580.0)),
        "top_cam_housing", "dark_lens")
    add(Cylinder(9.0, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bm_x, 95.0, BENCH_Z_TOP + 557.8)),
        "top_cam_lens", "dark_lens")

    add(_cable([(-160.0, 224.0, 8.0), (-188.0, 224.0, 4.0), (-212.0, 200.0, -35.0), (-220.0, 180.0, -110.0)], 3.8),
        "wire_ac_mains", "cable_ac_black")
    add(_cable([(-145.0, 182.0, 6.0), (-158.0, 110.0, 4.0), (-158.0, -120.0, 4.0), (-110.0, -225.0, 14.0)], 3.2),
        "wire_24v_psu_to_estop", "cable_24v_red")
    add(_cable([(-98.0, -210.0, 12.0), (-132.0, -140.0, 4.0), (-148.0, -68.0, 8.0), (-142.0, -18.0, 16.0)], 3.0),
        "wire_24v_estop_to_arm", "cable_24v_red")
    add(_cable([(-66.0, -210.0, 12.0), (-106.0, -140.0, 4.0), (-126.0, -70.0, 6.0), (-118.0, -18.0, 16.0)], 2.2),
        "wire_brake_pole2_orange", "cable_brake_orange")
    add(_cable([(-54.0, -210.0, 10.0), (-82.0, -146.0, 3.5), (-100.0, -82.0, 6.0), (-106.0, -28.0, 14.0)], 1.6),
        "wire_estop_aux_green", "cable_aux_green")
    add(_cable([(282.0, 232.0, 13.0), (190.0, 272.0, 4.0), (45.0, 272.0, 4.0), (-20.0, 232.0, 12.0)], 2.8),
        "wire_b6_ups_xt60", "cable_gnd_dark")
    add(_cable([(28.0, -191.0, 12.0), (-10.0, -148.0, 4.0), (-78.0, -90.0, 6.0), (-96.0, -32.0, 14.0)], 2.0),
        "wire_usbc_host_to_mcu", "cable_usb_cyan")
    add(_cable([(202.0, -238.0, 4.0), (232.0, -205.0, 4.0), (242.0, -162.0, 18.0)], 1.8),
        "wire_usb_front_cam", "cable_usb_cyan")
    add(_cable([(175.0, -238.0, 4.0), (110.0, -175.0, 4.0), (-20.0, -130.0, 4.0), (-92.0, -42.0, 12.0)], 1.6),
        "wire_usb_wrist_cam", "cable_usb_cyan")
    add(_cable([(232.0, -256.0, 4.0), (360.0, -248.0, 4.0), (435.0, -120.0, 4.0), (435.0, 260.0, 4.0), (bm_x, BENCH_Y1 - 6.0, 24.0)], 1.8),
        "wire_usb_top_cam", "cable_usb_cyan")

    for idx, pos in enumerate([
        (-158.0, 80.0, BENCH_Z_TOP),
        (-158.0, -80.0, BENCH_Z_TOP),
        (-125.0, -155.0, BENCH_Z_TOP),
        (-15.0, -160.0, BENCH_Z_TOP),
        (115.0, 272.0, BENCH_Z_TOP),
        (360.0, -248.0, BENCH_Z_TOP),
    ]):
        _add_pclip(add, f"pclip_{idx+1}", pos)

    return items


def main() -> int:
    ap = argparse.ArgumentParser(description="Build TX-101 zero-CNC bench deployment CAD kit & manifest.")
    ap.add_argument("--out", type=Path, default=Path("/tmp/tx101_bench_kit_out"), help="Output directory for STEP/STLs")
    ap.add_argument("--manifest-out", type=Path, default=None, help="Optional path to write soup-to-nuts manifest JSON")
    args = ap.parse_args()

    out_dir = args.out
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    items = build_kit_parts()
    step_path = out_dir / "tx101_bench_deployment_kit.step"
    export_step(Compound(children=[s for s, _, _ in items]), step_path)

    by_mat: dict[str, list] = {}
    for s, lbl, mat in items:
        assert s.is_valid, f"Invalid solid: {lbl}"
        by_mat.setdefault(mat, []).append(s)
    stl_entries = []
    for mat, sols in by_mat.items():
        p = out_dir / f"{mat}.stl"
        export_stl(Compound(children=sols), p)
        stl_entries.append({"material": mat, "path": str(p)})
    (out_dir / "stls.json").write_text(json.dumps(stl_entries, indent=2))

    man = build_manifest()
    man_path = args.manifest_out if args.manifest_out else (out_dir / "tx101_soup_to_nuts_manifest.json")
    man_path.parent.mkdir(parents=True, exist_ok=True)
    man_path.write_text(json.dumps(man, indent=2) + "\n")

    print(json.dumps({
        "status": "OK",
        "step": str(step_path),
        "solid_count": len(items),
        "manifest": str(man_path),
        "total_fasteners": man["total_fastener_count"],
        "cable_count": len(man["cable_harness"]),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
