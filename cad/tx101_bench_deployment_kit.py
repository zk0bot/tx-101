#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 2 Soup-to-Nuts Production Bench-Deployment Kit CAD + Manifest.

Zero-CNC universal bench-deployment CAD assembly incorporating all blind 4-expert audit fixes:
  - True tip reach R_max = 480 mm (760 x 700 x 38 mm benchtop: X=-228..+532, Y=-350..+350)
  - Zero C-clamp cable crushing (24 V trunk routed inboard at X=-170, >=29 mm clear of pads)
  - E-Stop outside reach at (+495, -295) (R=576 mm > 480 mm)
  - IP2X grounded PSU enclosure w/ fused IEC-C14 inlet in rear dead zone (-150, +268)
  - B6 UPS dock + OR-ing junction box in rear dead zone (-150, -268)
  - Linux Mini-PC + powered USB-3 hub outside reach at (+455, +280) (R=534 mm > 480 mm)
  - Edge-mounted front_cam mast (532, 0, 220, 12 deg tilt) & 3030 top_cam boom (110, 100, 550)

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
BENCH_X0, BENCH_X1 = -228.0, 532.0
BENCH_Y0, BENCH_Y1 = -350.0, 350.0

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
    "psu_ip2x_slate":     Color(0.19, 0.22, 0.26),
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
    fasteners = [
        {"group": "F-01", "location": "TX-101 base <-> Universal sub-plate (tapped M6)", "spec": "ISO 4762 M6x16 SHCS (A2-70) + DIN 125 M6 washer", "qty": 4, "threadlocker": "Loctite 243", "torque_nm": 8.0},
        {"group": "F-02", "location": "Mode 2 optical/VESA 100x100 bench mount (alt)", "spec": "ISO 4762 M6x55 SHCS + DIN 9021 M6 fender washer + DIN 985 M6 nyloc", "qty": 4, "threadlocker": "Loctite 243 optional", "torque_nm": 8.5},
        {"group": "F-03", "location": "Mode 3 4040 T-slot rail mount (alt)", "spec": "ISO 4762 M6x16 SHCS + DIN 125 M6 washer + M6 drop-in T-nut", "qty": 4, "threadlocker": "Loctite 243", "torque_nm": 8.0},
        {"group": "F-04", "location": "Mode 1 Dual steel C-clamps (SO-101 default)", "spec": "Forged steel C-clamp 65 mm opening, >=400 N preload ea., 3 mm EPDM pads", "qty": 2, "threadlocker": "N/A (hand-lock T-handle)", "torque_nm": None},
        {"group": "F-05", "location": "Pedestal standoffs (fixed base -> stator ring)", "spec": "ISO 4762 M4x45 SHCS + DIN 125 M4 washer", "qty": 4, "threadlocker": "Loctite 243", "torque_nm": 2.4},
        {"group": "F-06", "location": "J1 flanged hollow spindle -> turret deck + gussets", "spec": "ISO 4762 M4x12 SHCS + DIN 125 M4 washer", "qty": 14, "threadlocker": "Loctite 243", "torque_nm": 2.4},
        {"group": "F-07", "location": "M1/M2/M3 primary motor flanges (M1 FHCS flush)", "spec": "ISO 10642 M3 FHCS (M1) + ISO 4762 M3x10 (M2/M3)", "qty": 12, "threadlocker": "Loctite 243", "torque_nm": 1.8},
        {"group": "F-08", "location": "M2/M3 0 W spring brake endbells", "spec": "ISO 4762 M3x8 SHCS", "qty": 6, "threadlocker": "Loctite 243", "torque_nm": 1.1},
        {"group": "F-09", "location": "ADR-08 J2 CNC hubs & J2 72T drive clamp", "spec": "ISO 4762 M3x10 SHCS", "qty": 10, "threadlocker": "Loctite 243", "torque_nm": 1.1},
        {"group": "F-10", "location": "F2 upper_j2 belt hatch + TPU gasket (PEM nuts)", "spec": "ISO 4762 M3x8 SHCS + 4x CLS-M3-2 PEM nuts", "qty": 4, "threadlocker": "None (field-serviceable)", "torque_nm": 0.9},
        {"group": "F-11", "location": "Centered forearm J4 & forward J5 motor flanges", "spec": "ISO 4762 M2.5x8 / M3x8 SHCS", "qty": 12, "threadlocker": "Loctite 243", "torque_nm": 0.8},
        {"group": "F-12", "location": "J6 ISO m=1.25 gear yoke, shrouds & jaw root bolts", "spec": "ISO 4762 M3x8 SHCS + 4x d5x22.6 ISO 8734 pins w/ E-clips", "qty": 8, "threadlocker": "Loctite 243", "torque_nm": 0.9},
        {"group": "F-13", "location": "DRV8873 PCB standoffs + IP2X shroud", "spec": "M3x6 brass standoffs + ISO 7380 M3x6 BHCS", "qty": 8, "threadlocker": "None", "torque_nm": 0.6},
        {"group": "F-14", "location": "G4 E-stop enclosure lid & bench mount", "spec": "M4x12 SHCS (lid, 4x) + M5x16 bench (2x)", "qty": 6, "threadlocker": "None", "torque_nm": 1.5},
        {"group": "F-15", "location": "IP2X PSU enclosure lid, IEC inlet & bench mount", "spec": "M4x12 SHCS + 2x M4 bench tie-down", "qty": 6, "threadlocker": "None", "torque_nm": 1.2},
        {"group": "F-16", "location": "Cable routing P-clips (6x PETG)", "spec": "ISO 7380 M4x12 BHCS + DIN 125 M4 washer", "qty": 6, "threadlocker": "None", "torque_nm": 1.0},
        {"group": "F-17", "location": "Top_cam 3030 mast C-clamp + front_cam edge clamp", "spec": "Dual aluminum desk C-clamps + 2x 1/4\"-20 thumbscrews", "qty": 4, "threadlocker": "N/A", "torque_nm": None},
    ]
    cables = [
        {"id": "W-01", "route": "AC Mains Wall -> IP2X PSU Fused IEC-C14 Inlet", "spec": "18 AWG 3-cond IEC-C14 cord, PE bonded, enclosed mains", "shielded": False, "connector": "IEC-C14 / NEMA 5-15P", "length_m": 1.8, "rating": "125/250 VAC, 10 A"},
        {"id": "W-02", "route": "IP2X PSU 24V -> G4 E-Stop Input (K1, inboard X=-170)", "spec": "14 AWG silicone twin, inline 15 A fuse (>=29 mm clear of C-clamps)", "shielded": False, "connector": "Fork lugs + XT60", "length_m": 1.05, "rating": "24 VDC, 15 A"},
        {"id": "W-03", "route": "G4 E-Stop Pole 1 -> TX-101 Downstream P-2 Bus", "spec": "14 AWG silicone twin (+24V red / GND black)", "shielded": False, "connector": "Keyed Amass XT60", "length_m": 0.90, "rating": "24 VDC, 15 A (360 W)"},
        {"id": "W-04", "route": "G4 E-Stop Pole 2 -> J2/J3 0W Brake Coils", "spec": "18 AWG orange twin, coil-side 24V TVS+D fast-decay clamp", "shielded": False, "connector": "2-pin JST-SM / Molex", "length_m": 0.95, "rating": "24 VDC, 2 A (<4 ms drop)"},
        {"id": "W-05", "route": "G4 E-Stop Aux Contact -> MCU nSLEEP / E-Stop In", "spec": "22 AWG twisted pair (green/white)", "shielded": True, "connector": "JST-XH 2-pin", "length_m": 0.90, "rating": "5 V / 3.3 V logic"},
        {"id": "W-06", "route": "Optional B6 UPS Dock -> Enclosed OR-ing Junction Box", "spec": "14 AWG silicone twin w/ ideal-diode OR-ing (<=2 ms switchover)", "shielded": False, "connector": "Keyed Amass XT60", "length_m": 0.65, "rating": "18-24 VDC, 15 A"},
        {"id": "W-07", "route": "Base PCB -> Open Hollow J1 Bore -> J1..J6 Motors", "spec": "20 AWG high-flex silicone pairs (5 harness segments)", "shielded": False, "connector": "Molex Micro-Fit 3.0", "length_m": 0.95, "rating": "24 VDC, 4 A/ch"},
        {"id": "W-08", "route": "Base MCU -> Off-Axis M1 AMT21 + J2..J6 RS-485", "spec": "26 AWG shielded twisted pair (5V/A/B/GND)", "shielded": True, "connector": "JST-GH / locking", "length_m": 1.00, "rating": "5 VDC logic"},
        {"id": "W-09", "route": "J5 Roll Crossing -> G11-FTO Tactile Daughter PCB", "spec": "28 AWG shielded high-flex PTFE/silicone (buried piezo + I2C)", "shielded": True, "connector": "Keyed dorsal XT30", "length_m": 0.25, "rating": "3.3/5 V, >=320 deg flex"},
        {"id": "W-10", "route": "Linux Host / Jetson -> TX-101 Controller MCU", "spec": "Galvanically isolated USB-C 2.0 data cable (1 kHz MCU, 50 Hz stream)", "shielded": True, "connector": "USB-C (latch/strain-relief)", "length_m": 1.10, "rating": "5 V isolated, 2 Mbps CDC"},
        {"id": "W-11", "route": "3x UVC Cameras (top/front/wrist) -> Powered USB-3 Hub", "spec": "3x shielded USB-A/C pinned by /dev/v4l/by-path/ (top routed up 3030 mast)", "shielded": True, "connector": "USB-A / USB-C", "length_m": 1.50, "rating": "USB 3.0, <120 Mbps MJPEG"},
    ]
    return {
        "schema": "tx101-soup-to-nuts-manifest/v2-audited",
        "status": "SIM_SCREENING_ONLY_G2_G15_OPEN",
        "bench_parameters": {
            "workspace_mm": [760, 700, 550],
            "bench_thickness_range_mm": [15, 65],
            "nominal_bench_slab_mm": BENCH_T,
            "esd_mat_mm": 4.75,
            "arm_max_reach_mm": 480.0,
            "j1_hard_stop_deg": 110.0,
            "estop_pos_xy_mm": [495.0, -295.0],
            "psu_pos_xy_mm": [-150.0, 268.0],
            "b6_pos_xy_mm": [-150.0, -268.0],
            "minipc_pos_xy_mm": [455.0, 280.0],
            "top_cam_xyz_mm": [110.0, 100.0, 550.0],
            "front_cam_xyz_mm": [532.0, 0.0, 220.0],
            "front_cam_tilt_deg": 12.0,
            "c_clamp_pad_x_range_mm": [-225.0, -199.0],
            "power_cable_inboard_x_mm": -170.0,
            "ip2x_psu_enclosure": True,
        },
        "rev2_audit_metrics": {
            "wrist_j4_width_mm": 44.0,
            "wrist_j4_asym_mm": 0.0,
            "roll_j5_width_mm": 76.0,
            "roll_j5_asym_mm": 0.0,
            "j4_bevel_module_mm": 1.0,
            "j6_gear_module_mm": 1.25,
            "f2_hatch_link": "upper_j2",
            "wrist_cam_parent": "roll_j5",
            "j5_motor_oriented_forward": True,
            "j6_gear_shroud": True,
            "piezo_buried_under_pad": True,
            "j1_hollow_bore_open_mm": 28.0,
        },
        "mounting_modes": [
            {"id": "mode_1_c_clamps", "recommended": True, "label": "Dual Forged Steel C-Clamps (SO-101 style)", "min_preload_n_each": 400.0, "target_sf": 3.0, "collaborative_only": False},
            {"id": "mode_2_m6_vesa", "recommended": False, "label": "4x M6 Bolts / 100x100 VESA / 25 mm Optical Breadboard", "target_sf": 10.0, "collaborative_only": False},
            {"id": "mode_3_4040_tslot", "recommended": False, "label": "2020 / 4040 Extrusion M6 T-Slot Nuts", "target_sf": 8.0, "collaborative_only": False},
            {"id": "mode_4_weighted_plate", "recommended": False, "label": "7 kg Weighted Sorbothane Plate (mu=0.70)", "mass_kg": 7.0, "mu": 0.70, "target_sf": 1.8, "collaborative_only": True},
        ],
        "power_modes": [
            {"id": "mode_a_wall_psu", "recommended": True, "label": "IP2X 24 V / 15 A (360 W) Enclosed PSU + IEC-C14 + G4/G15", "voltage_v": 24.0, "current_a": 15.0, "power_w": 360.0},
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
    add(Box(388.0, 400.0, 4.75, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(
        Pos(92.0, 0.0, BENCH_Z_TOP)), "esd_workspace_mat_4p75mm", "esd_mat")

    with BuildPart() as bp_sp:
        with BuildSketch(Plane.XY):
            with Locations((-68.0, 0.0)):
                Rectangle(316.0, 284.0)
            for sx in (-125.0, -25.0):
                for sy in (-50.0, 50.0):
                    with Locations((sx, sy)):
                        SlotOverall(20.0, 6.6, mode=Mode.SUBTRACT)
            for sx in (-140.0, 50.0):
                for sy in (-100.0, 100.0):
                    with Locations((sx, sy)):
                        Circle(3.3, mode=Mode.SUBTRACT)
            with Locations((-154.0, 0.0)):
                Circle(3.4, mode=Mode.SUBTRACT)
        extrude(amount=4.75)
    add(bp_sp.part.moved(Pos(0.0, 0.0, BENCH_Z_TOP)), "universal_subplate_6061", "subplate_6061")

    for idx, (bx, by) in enumerate(((67.0, 0.0), (-26.0, 65.0), (-26.0, -65.0), (-154.0, 0.0))):
        add(Cylinder(6.0, 1.4, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, 4.80)),
            f"base_m6_washer_{idx+1}", "chrome_steel")
        add(_shcs(6.0, 4.5, (bx, by, 6.25)), f"base_m6_shcs_{idx+1}", "bolt_steel")

    _add_c_clamp(add, "c_clamp_L", BENCH_X0, -125.0)
    _add_c_clamp(add, "c_clamp_R", BENCH_X0, 125.0)

    ex, ey = 495.0, -295.0
    add(Box(70.0, 70.0, 46.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(ex, ey, BENCH_Z_TOP)),
        "estop_box_yellow", "estop_yellow")
    add(Cylinder(13.0, 14.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(ex, ey, BENCH_Z_TOP + 46.1)),
        "estop_collar", "psu_black")
    add(Cylinder(22.0, 11.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(ex, ey, BENCH_Z_TOP + 60.2)),
        "estop_mushroom_red", "estop_red")
    for k, (dx, dy) in enumerate(((-28, -28), (28, -28), (-28, 28), (28, 28))):
        add(_shcs(4.0, 2.2, (ex + dx, ey + dy, BENCH_Z_TOP + 46.1)), f"estop_lid_bolt_{k+1}", "bolt_steel")

    px, py = -150.0, 268.0
    add(Box(148.0, 112.0, 48.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(px, py, BENCH_Z_TOP)),
        "psu_ip2x_enclosure", "psu_ip2x_slate")
    add(Box(12.0, 32.0, 24.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Pos(px - 76.0, py, BENCH_Z_TOP + 22.0)),
        "psu_iec_c14_inlet", "psu_black")

    bx, by = -150.0, -268.0
    add(Box(136.0, 108.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, BENCH_Z_TOP)),
        "b6_dock_base_6061", "subplate_6061")
    add(Box(104.0, 88.0, 28.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, BENCH_Z_TOP + 6.1)),
        "b6_oring_enclosure", "psu_ip2x_slate")
    add(Box(90.0, 74.0, 14.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bx, by, BENCH_Z_TOP + 34.2)),
        "b6_battery_shoe_fdm", "b6_blue_petg")
    add(Box(16.0, 12.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Pos(bx + 58.0, by, BENCH_Z_TOP + 18.0)),
        "b6_xt60_port", "yellow_xt60")

    hx, hy = 455.0, 280.0
    add(Box(128.0, 102.0, 38.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(hx, hy, BENCH_Z_TOP)),
        "host_minipc_jetson", "minipc_charcoal")
    add(Box(86.0, 36.0, 18.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(hx - 118.0, hy + 26.0, BENCH_Z_TOP)),
        "powered_usb3_hub", "hub_slate")

    add(Box(36.0, 44.0, 26.0, align=(Align.MAX, Align.CENTER, Align.MIN)).moved(Pos(BENCH_X1, 0.0, BENCH_Z_TOP)),
        "front_cam_edge_clamp", "boom_black_al")
    add(Box(24.0, 24.0, 232.0, align=(Align.MAX, Align.CENTER, Align.MIN)).moved(Pos(BENCH_X1, 0.0, BENCH_Z_TOP + 26.1)),
        "front_cam_mast", "boom_black_al")
    add(Box(18.0, 38.0, 22.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
        Pos(BENCH_X1 - 12.0, 0.0, 220.0) * Rot(0.0, 12.0, 0.0)), "front_cam_module_ssot", "dark_lens")

    bm_x = 110.0
    clamp_t = (
        Box(44.0, 48.0, 24.0, align=(Align.CENTER, Align.MAX, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 + 14.0, BENCH_Z_TOP))
        + Box(44.0, 14.0, 82.0, align=(Align.CENTER, Align.MIN, Align.MIN)).moved(Pos(bm_x, BENCH_Y1, BENCH_Z_TOP - 58.0))
        + Box(44.0, 48.0, 14.0, align=(Align.CENTER, Align.MAX, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 + 14.0, BENCH_Z_TOP - 58.0))
    )
    add(clamp_t, "top_cam_desk_c_clamp", "boom_black_al")
    add(Box(30.0, 30.0, 560.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 - 16.0, BENCH_Z_TOP + 24.1)),
        "top_cam_mast_3030", "boom_black_al")
    add(Box(28.0, 250.0, 28.0, align=(Align.CENTER, Align.MAX, Align.MIN)).moved(Pos(bm_x, BENCH_Y1 - 16.0, 558.0)),
        "top_cam_arm", "boom_black_al")
    add(Box(16.0, 72.0, 12.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(
        Pos(bm_x, BENCH_Y1 - 44.0, 540.0) * Rot(45.0, 0.0, 0.0)), "top_cam_gusset_45deg", "subplate_6061")
    add(Box(34.0, 56.0, 24.0, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(Pos(bm_x, 100.0, 550.0)),
        "top_cam_housing_ssot", "dark_lens")
    add(Cylinder(9.0, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Pos(bm_x, 100.0, 528.0)),
        "top_cam_lens", "dark_lens")

    add(_cable([(-226.0, 268.0, 20.0), (-255.0, 268.0, 10.0), (-272.0, 250.0, -45.0), (-278.0, 230.0, -110.0)], 3.8),
        "wire_ac_mains", "cable_ac_black")
    add(_cable([(-150.0, 212.0, 12.0), (-170.0, 140.0, 4.0), (-170.0, -120.0, 4.0), (140.0, -322.0, 4.0), (460.0, -295.0, 12.0)], 3.0),
        "wire_24v_psu_to_estop", "cable_24v_red")
    add(_cable([(460.0, -280.0, 12.0), (160.0, -310.0, 4.0), (-162.0, -140.0, 4.0), (-142.0, -18.0, 16.0)], 2.8),
        "wire_24v_estop_to_arm", "cable_24v_red")
    add(_cable([(460.0, -268.0, 10.0), (170.0, -296.0, 4.0), (-154.0, -135.0, 4.0), (-124.0, -18.0, 16.0)], 2.0),
        "wire_brake_pole2_orange", "cable_brake_orange")
    add(_cable([(460.0, -256.0, 9.0), (175.0, -282.0, 3.5), (-145.0, -128.0, 3.5), (-110.0, -26.0, 14.0)], 1.6),
        "wire_estop_aux_green", "cable_aux_green")
    add(_cable([(-92.0, -268.0, 13.0), (-105.0, -180.0, 4.0), (-132.0, -110.0, 4.0), (-138.0, -30.0, 14.0)], 2.6),
        "wire_b6_ups_to_oring", "cable_gnd_dark")
    add(_cable([(391.0, 280.0, 12.0), (220.0, 315.0, 4.0), (-40.0, 310.0, 4.0), (-108.0, 30.0, 14.0)], 1.9),
        "wire_usbc_host_to_mcu", "cable_usb_cyan")
    add(_cable([(380.0, 306.0, 4.0), (495.0, 300.0, 4.0), (520.0, 140.0, 4.0), (520.0, 10.0, 22.0)], 1.7),
        "wire_usb_front_cam", "cable_usb_cyan")
    add(_cable([(337.0, 324.0, 4.0), (210.0, 336.0, 4.0), (110.0, 334.0, 4.0), (110.0, 334.0, 560.0)], 1.7),
        "wire_usb_top_cam_full", "cable_usb_cyan")

    for idx, pos in enumerate([
        (-170.0, 75.0, 0.0),
        (-170.0, -75.0, 0.0),
        (160.0, -310.0, BENCH_Z_TOP),
        (360.0, -298.0, BENCH_Z_TOP),
        (210.0, 315.0, BENCH_Z_TOP),
        (495.0, 220.0, BENCH_Z_TOP),
    ]):
        _add_pclip(add, f"pclip_{idx+1}", pos)

    return items


def main() -> int:
    ap = argparse.ArgumentParser(description="Build TX-101 Rev 2 bench deployment CAD kit & manifest.")
    ap.add_argument("--out", type=Path, default=Path("/tmp/tx101_bench_kit_out"))
    ap.add_argument("--manifest-out", type=Path, default=None)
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
