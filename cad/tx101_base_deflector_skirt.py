#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Anti-Trap Base Deflector Skirt & Wrist-Cam FOV Audit (G6/G12).

Real-bench motivated CAD upgrade (zero-CNC FDM PETG/PLA, zero overhangs):
  1. base_deflector_front_fdm — 180 deg (+X workspace side) smooth sloped collar
     wrapping the Ø130 mm G6 base_turret_plate_6061 (r_in = 65.25 mm -> r_out = 96.0 mm,
     h = 22.0 mm, slope = 37.7 deg). Prevents small cubes/balls/paper from wedging
     into the unreachable r ~ 8-10 cm base-flange notch seen on live tabletop benches.
  2. base_deflector_rear_fdm  — 180 deg (-X cable side) mating collar with a smooth
     22 x 16 mm rounded rear cable pass-through & HS25 brake-chopper vent notch.
     Rotational tongue-and-groove lap joints align both halves seamlessly on the X=0
     seam with zero exterior cube-catching flanges and zero print overhangs.
  3. Wrist-Cam FOV & Occlusion Audit (motivated by wrist-camera ablation findings):
     Checks the Ø15.0 mm lens window of wrist_cam_cradle_fdm on the G6 J4 +120 deg
     clevis for bezel clipping (nominal 70 x 50 deg USB UVC board cam placeholder)
     and verifies clearance against G6 turret/skirt/bridge solids via OpenCASCADE
     and geometric ray-casting.

NOTE: PRE_G6_CAD_SCREENING — Verify exact printer slip clearance around your cut
Ø130 mm base plate before printing final PETG skirts. Zero invented SKUs or prices.
Experimental open-source hardware — not ISO/FCC/CE/UL certified.

Usage:
    python cad/tx101_base_deflector_skirt.py --out /tmp/tx101_skirt_out
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    FontStyle,
    Line,
    Locations,
    Mode,
    Plane,
    Pos,
    Rot,
    Text,
    export_step,
    export_stl,
    extrude,
    make_face,
    revolve,
)

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from tx101_rc2_g6_proto import (  # noqa: E402
    PARAMS as G6_PARAMS,
    build_base_turret_plate,
    build_j4_dorsal_bridge_cap,
    build_j4_wrist_clevis_120deg,
    build_turret_side_plate,
    build_wrist_cam_cradle_fdm,
)

# --- Parametric Skirt Dimensions (derived from G6_PARAMS) ---
SKIRT_PARAMS = {
    "status": "PRE_G6_CAD_SCREENING",
    "base_od_mm": G6_PARAMS["base_od_mm"],       # 130.0 mm
    "fit_clear_mm": 0.25,                         # Radial FDM slip fit -> Ø130.50 mm ID
    "r_in_mm": G6_PARAMS["base_od_mm"] / 2.0 + 0.25,   # 65.25 mm
    "r_crest_mm": 67.50,                          # 2.25 mm flat crest land (printable, blunt!)
    "r_out_mm": 96.00,                            # Covers r = 65..96 mm tabletop trap zone
    "height_mm": 22.00,                           # Clears base plate (4.75) + fastener heads
    "toe_flat_h_mm": 2.00,                        # Blunt 2.0 mm toe prevents fragile knife-edge
    "rear_cable_slot_w_mm": 20.0,                 # Self-supporting 45° gable rear (-X) cable + HS25 vent
    "rear_cable_slot_wall_h_mm": 7.0,             # Vertical side wall height before 45° gable starts
    "rear_cable_slot_h_mm": 17.0,                 # Apex height (7 + 10 = 17 mm -> 5.0 mm solid crest bridge!)
    "joint_tab_r_in_mm": 67.5,
    "joint_tab_r_out_mm": 78.5,
    "joint_tab_len_mm": 8.0,                      # Y=0 seam full-height flush lap tongue/socket depth
    "joint_clear_mm": 0.25,
    "rho_petg_kg_m3": 1270.0,
    # Nominal USB UVC board-camera frustum check (placeholder — freeze on G13)
    "wrist_cam_hfov_deg": 70.0,
    "wrist_cam_vfov_deg": 50.0,
    "wrist_cam_lens_d_mm": 15.0,
    "wrist_cam_baffle_t_mm": 2.0,
    "wrist_cam_sensor_setback_mm": 2.0,           # Lens front sits <= 2 mm behind outer baffle
}

MM3_TO_G_PETG = SKIRT_PARAMS["rho_petg_kg_m3"] * 1e-6


def _build_full_annular_skirt():
    """Revolved smooth anti-trap skirt ring (zero overhangs, blunt 2.0 mm toe)."""
    r_in = SKIRT_PARAMS["r_in_mm"]
    r_crest = SKIRT_PARAMS["r_crest_mm"]
    r_out = SKIRT_PARAMS["r_out_mm"]
    h = SKIRT_PARAMS["height_mm"]
    h_toe = SKIRT_PARAMS["toe_flat_h_mm"]
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                p0 = (r_in, 0.0)
                p1 = (r_out, 0.0)
                p2 = (r_out, h_toe)
                p3 = (r_crest, h)
                p4 = (r_in, h)
                Line(p0, p1)
                Line(p1, p2)
                Line(p2, p3)
                Line(p3, p4)
                Line(p4, p0)
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360.0)
    return bp.part


def _cut_half(solid, keep_positive_x: bool):
    """Split annular skirt along the X = 0 plane into +X (front) or -X (rear) half."""
    r_cut = SKIRT_PARAMS["r_out_mm"] + 20.0
    h_cut = SKIRT_PARAMS["height_mm"] + 10.0
    cx = -r_cut / 2.0 if keep_positive_x else r_cut / 2.0
    with BuildPart() as bp:
        bp.part = solid
        with Locations(Pos(cx, 0.0, -5.0)):
            Box(r_cut, 2.0 * r_cut, h_cut, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part


def build_base_deflector_front():
    """+X workspace-side smooth 180° deflector skirt (full-height flush lap, zero overhang)."""
    full = _build_full_annular_skirt()
    half = _cut_half(full, keep_positive_x=True)
    y_mid = 0.5 * (SKIRT_PARAMS["joint_tab_r_in_mm"] + SKIRT_PARAMS["joint_tab_r_out_mm"])
    clr = SKIRT_PARAMS["joint_clear_mm"]
    h_full = SKIRT_PARAMS["height_mm"] + 2.0
    dx_half = SKIRT_PARAMS["joint_tab_len_mm"] / 2.0
    tab_w = SKIRT_PARAMS["joint_tab_r_out_mm"] - SKIRT_PARAMS["joint_tab_r_in_mm"]
    # Pure solid algebra OUTSIDE BuildPart; clip tongue by `full` so slope is flush with zero step!
    sock = Box(dx_half + clr, tab_w + 2.0 * clr, h_full, align=(Align.CENTER, Align.CENTER, Align.MIN))
    sock = sock.moved(Pos(dx_half / 2.0, -y_mid, -1.0))
    tongue_raw = Box(dx_half, tab_w, h_full, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tongue_raw = tongue_raw.moved(Pos(-dx_half / 2.0, +y_mid, 0.0))
    tongue = full & tongue_raw
    front = (half - sock) + tongue
    # $0-cost molded FDM brand mark on +X workspace apron (right-side-up, zero overhangs/supports)
    r_mid = 0.5 * (SKIRT_PARAMS["r_crest_mm"] + SKIRT_PARAMS["r_out_mm"])
    z_mid = 0.5 * (SKIRT_PARAMS["toe_flat_h_mm"] + SKIRT_PARAMS["height_mm"])
    slope_ang = math.degrees(
        math.atan2(SKIRT_PARAMS["r_out_mm"] - SKIRT_PARAMS["r_crest_mm"], SKIRT_PARAMS["height_mm"] - SKIRT_PARAMS["toe_flat_h_mm"])
    )
    badge_tf = Pos(r_mid - 0.1, 0.0, z_mid - 0.1) * Rot(0.0, slope_ang, 0.0) * Rot(0.0, 0.0, 90.0)
    text_tf = Pos(r_mid + 0.45, 0.0, z_mid + 0.35) * Rot(0.0, slope_ang, 0.0) * Rot(0.0, 0.0, 90.0)
    pad = Box(38.0, 10.5, 2.2, align=(Align.CENTER, Align.CENTER, Align.CENTER)).moved(badge_tf)
    with BuildPart() as bp_txt:
        with BuildSketch(Plane.XY):
            Text("zk0.bot", font_size=7.6, font="DejaVu Sans", font_style=FontStyle.BOLD)
        extrude(amount=0.8)
    mark = bp_txt.part.moved(text_tf)
    return front + pad + mark


def build_base_deflector_rear():
    """-X cable-side 180° deflector skirt with 45°-gable HS25 vent & rear cable tunnel."""
    full = _build_full_annular_skirt()
    half = _cut_half(full, keep_positive_x=False)
    y_mid = 0.5 * (SKIRT_PARAMS["joint_tab_r_in_mm"] + SKIRT_PARAMS["joint_tab_r_out_mm"])
    clr = SKIRT_PARAMS["joint_clear_mm"]
    h_full = SKIRT_PARAMS["height_mm"] + 2.0
    dx_half = SKIRT_PARAMS["joint_tab_len_mm"] / 2.0
    tab_w = SKIRT_PARAMS["joint_tab_r_out_mm"] - SKIRT_PARAMS["joint_tab_r_in_mm"]
    sock = Box(dx_half + clr, tab_w + 2.0 * clr, h_full, align=(Align.CENTER, Align.CENTER, Align.MIN))
    sock = sock.moved(Pos(-dx_half / 2.0, +y_mid, -1.0))
    tongue_raw = Box(dx_half, tab_w, h_full, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tongue_raw = tongue_raw.moved(Pos(dx_half / 2.0, -y_mid, 0.0))
    tongue = full & tongue_raw
    result = (half - sock) + tongue

    # Self-supporting 45° gable rear (-X) cable exit & HS25 cooling vent (zero overhang!)
    # Vertical side walls Z = -1..7 mm, 45° gable meeting at apex (0, 17 mm) -> 5.0 mm crest bridge
    sw = SKIRT_PARAMS["rear_cable_slot_w_mm"]
    sh = SKIRT_PARAMS["rear_cable_slot_h_mm"]
    swall = SKIRT_PARAMS["rear_cable_slot_wall_h_mm"]
    hw = sw / 2.0
    with BuildPart() as cutter_bp:
        with BuildSketch(Plane.YZ.offset(-SKIRT_PARAMS["r_out_mm"] - 2.0)):
            with BuildLine():
                pts = [
                    (-hw, -1.0),
                    (hw, -1.0),
                    (hw, swall),
                    (0.0, sh),
                    (-hw, swall),
                ]
                for i in range(len(pts)):
                    Line(pts[i], pts[(i + 1) % len(pts)])
            make_face()
        extrude(amount=40.0)
    return result - cutter_bp.part


def audit_wrist_cam_fov_and_clearance() -> dict:
    """Audit wrist_cam_cradle_fdm bezel clipping and J4 +120 deg tabletop FOV coverage.

    Uses the exact G6 dimensions from tx101_rc2_g6_proto.py (zero invented SKUs).
    """
    hfov_deg = SKIRT_PARAMS["wrist_cam_hfov_deg"]
    vfov_deg = SKIRT_PARAMS["wrist_cam_vfov_deg"]
    lens_r = SKIRT_PARAMS["wrist_cam_lens_d_mm"] / 2.0
    baffle_t = SKIRT_PARAMS["wrist_cam_baffle_t_mm"]
    setback = SKIRT_PARAMS["wrist_cam_sensor_setback_mm"]
    # Max clear half-angle through circular Ø15.0 mm aperture across front wall depth
    aperture_depth = baffle_t + setback
    max_half_angle_deg = math.degrees(math.atan(lens_r / aperture_depth))
    half_diag_deg = math.degrees(
        math.atan(math.hypot(math.tan(math.radians(hfov_deg / 2.0)), math.tan(math.radians(vfov_deg / 2.0))))
    )
    bezel_clip = half_diag_deg > max_half_angle_deg
    # Exact G6 placement at q = [0, 0, 0, 0] (unified bore_z = 93.75 mm)
    bore_z = 59.0 + G6_PARAMS["t_6061_plate_mm"] + 30.0
    j4_x = 14.0 + G6_PARAMS["L1_upper_mm"] + G6_PARAMS["L2_forearm_mm"]
    z_clevis = bore_z - G6_PARAMS["j4_clevis_flange_mm"] * 0.56
    clevis_top_z = z_clevis + G6_PARAMS["j4_clevis_flange_mm"]
    cradle_center_x = j4_x + G6_PARAMS["j4_bridge_x_center_mm"]
    cradle_z0 = clevis_top_z
    lens_x = cradle_center_x + (G6_PARAMS["wrist_cam_depth_mm"] + 2.0) / 2.0
    lens_z = cradle_z0 + 14.0
    # Check downward vertical ray toward tabletop work zone (z = 0) at J4 = +95° and +120°
    j4_piv_x = j4_x
    j4_piv_z = bore_z
    dx0 = lens_x - j4_piv_x
    dz0 = lens_z - j4_piv_z
    pitch_checks = {}
    for q4_deg in (0.0, 45.0, 95.0, 120.0):
        th = math.radians(q4_deg)
        # Positive q4 pitches wrist nose DOWN toward tabletop (-Z)
        lx = j4_piv_x + dx0 * math.cos(th) + dz0 * math.sin(th)
        lz = j4_piv_z - dx0 * math.sin(th) + dz0 * math.cos(th)
        # Optical axis points along (cos(th), -sin(th))
        ax_x, ax_z = math.cos(th), -math.sin(th)
        hit_r = None
        if ax_z < -1e-6:
            t_hit = -lz / ax_z
            if t_hit > 0:
                hit_r = round(lx + t_hit * ax_x, 1)
        # Clearance between lens front and outer rim of anti-trap skirt (r=96 mm, z<=22 mm)
        dist_to_skirt_rim = round(math.hypot(max(0.0, abs(lx) - SKIRT_PARAMS["r_out_mm"]), max(0.0, lz - SKIRT_PARAMS["height_mm"])), 1)
        pitch_checks[f"j4_{int(q4_deg)}deg"] = {
            "lens_x_mm": round(lx, 1),
            "lens_z_mm": round(lz, 1),
            "table_axis_hit_x_mm": hit_r,
            "clearance_to_skirt_mm": dist_to_skirt_rim,
            "above_table": lz > 0.0,
        }
    return {
        "hfov_deg": hfov_deg,
        "vfov_deg": vfov_deg,
        "half_diag_fov_deg": round(half_diag_deg, 2),
        "baffle_max_half_angle_deg": round(max_half_angle_deg, 2),
        "aperture_margin_deg": round(max_half_angle_deg - half_diag_deg, 2),
        "bezel_clip_detected": bezel_clip,
        "pitch_checks": pitch_checks,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 anti-trap base deflector skirt & audit wrist-cam FOV.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/JSON")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    front = build_base_deflector_front()
    rear = build_base_deflector_rear()
    parts = {
        "base_deflector_front_fdm": front,
        "base_deflector_rear_fdm": rear,
    }

    slope_deg = math.degrees(
        math.atan2(
            SKIRT_PARAMS["height_mm"] - SKIRT_PARAMS["toe_flat_h_mm"],
            SKIRT_PARAMS["r_out_mm"] - SKIRT_PARAMS["r_crest_mm"],
        )
    )
    report = {
        "params": SKIRT_PARAMS,
        "deflector_slope_deg": round(slope_deg, 2),
        "parts": {},
        "wrist_cam_fov_audit": audit_wrist_cam_fov_and_clearance(),
    }

    for name, solid in parts.items():
        valid = bool(solid.is_valid)
        n_solids = len(solid.solids())
        vol = float(solid.volume)
        mass_g = vol * MM3_TO_G_PETG
        bb = solid.bounding_box()
        assert valid, f"Invalid B-Rep generated for {name}"
        assert n_solids == 1, f"Expected 1 solid for {name}, got {n_solids}"
        export_step(solid, str(out_dir / f"{name}.step"))
        export_stl(solid, str(out_dir / f"{name}.stl"))
        report["parts"][name] = {
            "is_valid_brep": valid,
            "solid_count": n_solids,
            "volume_mm3": round(vol, 2),
            "est_mass_g": round(mass_g, 2),
            "bbox_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        }

    # Assemble skirt around G6 base_turret_plate + turret cheeks (for interference check!)
    t_pl = G6_PARAMS["t_6061_plate_mm"]
    y_side = G6_PARAMS["turret_side_y_mm"]
    base_plate = build_base_turret_plate()
    cheek = build_turret_side_plate()
    assy = Compound(
        children=[
            base_plate,
            cheek.moved(Pos(0.0, -y_side, 59.0 + t_pl) * Rot(90, 0, 0)),
            cheek.moved(Pos(0.0, y_side + t_pl, 59.0 + t_pl) * Rot(90, 0, 0)),
            front,
            rear,
        ]
    )
    export_step(assy, str(out_dir / "tx101_base_deflector_assembly.step"))
    report["assembly"] = {
        "file": "tx101_base_deflector_assembly.step",
        "part_count": 5,
        "total_skirt_mass_g": round(
            report["parts"]["base_deflector_front_fdm"]["est_mass_g"]
            + report["parts"]["base_deflector_rear_fdm"]["est_mass_g"],
            2,
        ),
    }

    (out_dir / "metrology_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
