#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 ADR-08 — Optional Drop-In 2.5D CNC Endurance Bearing Hubs (`v1-Pro-Hubs`).

Builds ONLY the 2 single-setup flat 6061-T6 2.5D CNC parts from ADR-08 that
eliminate ~90% of laser-bore runout risk while keeping all 9 primary frame
plates 100% zero-CNC (`v1-Core` default):

  1. `j1_hollow_turret_hub_cnc` (12.0 mm 6061-T6, underside of `base_turret_plate`):
       - ISO H7 `6808-2RS` bearing pocket (nominal Ø52.00 mm, +0.03/-0.00 mm finish)
       - Ø44.00 mm hollow-shaft center cable pass-through (clears 40 mm inner ring
         & 2RS seal while leaving a 4.0 mm radial outer-race thrust shoulder)
       - 6x M4 counterbored bolt circle (PCD 68.0 mm, R=34.0 mm) -- clears base
         desk-clamp slots (R=55 mm), HS25 holes (R=46.9 mm), & q1=0 witness (42 mm)
       - Zero modification to the base perimeter; bolt circle is additive/drop-in.

  2. `j2j3_coaxial_bearing_hub_cnc` (10.0 mm 6061-T6, face of `turret_side_plate`):
       - ISO H7 `F688-2RS` coaxial bearing pocket (nominal Ø16.00 mm, +0.018/-0.00 mm
         finish, 5.5 mm deep) with Ø12.00 mm through-bore (2.0 mm outer-race lip)
       - 3x M3 counterbored ear bosses (R=20.0 mm @ 0, 135, 225 deg) clear of the
         D3 asymmetric locked-idler slot and motor cutout
       - 1x q2=0 Ø3.20 mm witness-pin boss at (0, +23.0 mm) matching
         `j2_witness_y_mm = 53.0 mm` (R=23.0 mm -> 0.947 deg WC < 1.0 deg) 1:1.

Empirical promotion gate (G3/G6): promote from optional to mandatory for
multi-week continuous duty ONLY if laser bores + Loctite 609/680 exceed 0.10 mm
radial runout or cause 48 h belt-tension ripple.

PRE_G6_CAD_SCREENING: zero invented SKUs/prices; export to /tmp only (zero
binary CAD blobs committed to git).

Usage:
    python cad/tx101_cnc_bearing_hubs.py --out /tmp/tx101_cnc_hubs_out
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from build123d import (
    Align,
    Box,
    Compound,
    Cylinder,
    Locations,
    Pos,
    Rot,
    export_step,
    export_stl,
)

# Single-source-of-truth import from the zero-CNC baseline
try:
    from tx101_rc2_g6_proto import (
        MM3_TO_KG_6061,
        PARAMS as G6_PARAMS,
        build_base_turret_plate,
        build_turret_side_plate,
    )
except ImportError:  # pragma: no cover
    from cad.tx101_rc2_g6_proto import (
        MM3_TO_KG_6061,
        PARAMS as G6_PARAMS,
        build_base_turret_plate,
        build_turret_side_plate,
    )

HUB_PARAMS = {
    "status": "PRE_G6_CAD_SCREENING_ADR08_OPTIONAL_2P5D_CNC",
    # J1 hollow-shaft turret hub (6808-2RS: 40 x 52 x 7 mm)
    "j1_hub_t_mm": 12.0,
    "j1_hub_od_mm": 82.0,
    "j1_h7_bore_mm": G6_PARAMS["brg_6808_od_mm"],  # 52.00 (+0.030/-0.000 CNC H7)
    "j1_h7_depth_mm": 7.5,                           # 7.0 mm bearing + 0.5 mm chamfer/snap room
    "j1_hollow_bore_mm": 44.0,                       # clears 40 mm ID + seal; 4.0 mm outer-race lip
    "j1_bolt_pcd_mm": 68.0,                          # R=34.0 mm (7.0 mm wall to pocket, 3.25 mm outer)
    "j1_bolt_angles_deg": [0.0, 60.0, 120.0, 180.0, 240.0, 300.0],
    "j1_bolt_d_mm": 4.5,                             # M4 clearance
    "j1_cbore_d_mm": 7.5,                            # M4 SHCS head clearance
    "j1_cbore_depth_mm": 4.4,
    # J2/J3 coaxial bearing & AMT21 hub (F688-2RS: 8 x 16 x 5 mm)
    "j2_hub_t_mm": 10.0,
    "j2_core_od_mm": 28.0,                           # R=14.0 mm (clears D3 idler slot by >2.2 mm)
    "j2_h7_bore_mm": G6_PARAMS["brg_f688_od_mm"],    # 16.00 (+0.018/-0.000 CNC H7)
    "j2_h7_depth_mm": 5.5,                           # 5.0 mm bearing + 0.5 mm chamfer/snap room
    "j2_through_bore_mm": 12.0,                      # 2.0 mm radial outer-race seating shoulder
    "j2_ear_r_mm": 20.0,
    "j2_ear_angles_deg": [0.0, 135.0, 225.0],
    "j2_ear_od_mm": 12.0,
    "j2_bolt_d_mm": 3.4,                             # M3 clearance
    "j2_cbore_d_mm": 6.2,                            # M3 SHCS head clearance
    "j2_cbore_depth_mm": 3.4,
    "j2_witness_r_mm": G6_PARAMS["j2_witness_y_mm"] - 30.0,  # exact 23.0 mm from J2 bore (1:1)
    "j2_witness_ear_od_mm": 10.5,
    "j2_witness_d_mm": G6_PARAMS["witness_m3_d_mm"],         # 3.20 mm M3 hex-key pin
    "promotion_runout_gate_mm": 0.10,
}


def build_j1_hollow_turret_hub_cnc():
    """Single-setup 2.5D CNC 6061-T6 hollow-shaft J1 6808-2RS bearing hub (z in [0, 12])."""
    t = HUB_PARAMS["j1_hub_t_mm"]
    r_out = HUB_PARAMS["j1_hub_od_mm"] / 2.0
    r_h7 = HUB_PARAMS["j1_h7_bore_mm"] / 2.0
    d_h7 = HUB_PARAMS["j1_h7_depth_mm"]
    r_hol = HUB_PARAMS["j1_hollow_bore_mm"] / 2.0
    r_pcd = HUB_PARAMS["j1_bolt_pcd_mm"] / 2.0

    # Pure solid algebra (zero implicit BuildPart state leaks)
    hub = Cylinder(radius=r_out, height=t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # Hollow-shaft center cable pass-through
    hub = hub - Cylinder(radius=r_hol, height=t + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, 0.0, -1.0)
    )
    # ISO H7 6808-2RS bearing pocket entering from TOP (z = t - d_h7 .. t, mates to base plate)
    hub = hub - Cylinder(radius=r_h7, height=d_h7 + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, 0.0, t - d_h7)
    )
    # 6x M4 mounting holes + underside counterbores (1-axis machining along Z)
    for ang in HUB_PARAMS["j1_bolt_angles_deg"]:
        rad = math.radians(ang)
        bx, by = r_pcd * math.cos(rad), r_pcd * math.sin(rad)
        hub = hub - Cylinder(
            radius=HUB_PARAMS["j1_bolt_d_mm"] / 2.0,
            height=t + 2.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).moved(Pos(bx, by, -1.0))
        hub = hub - Cylinder(
            radius=HUB_PARAMS["j1_cbore_d_mm"] / 2.0,
            height=HUB_PARAMS["j1_cbore_depth_mm"] + 1.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).moved(Pos(bx, by, -1.0))
    # Subtle +Y indexing flat matching base_turret_plate poka-yoke orientation
    hub = hub - Box(16.0, 4.0, t + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, r_out - 0.5, -1.0)
    )
    hub.label = "j1_hollow_turret_hub_cnc"
    return hub


def _ear_bridge(angle_deg: float, reach_mm: float, width_mm: float, height_mm: float):
    """Rectangular connecting bridge between core ring and an ear boss."""
    br = Box(reach_mm, width_mm, height_mm, align=(Align.MIN, Align.CENTER, Align.MIN))
    return br.moved(Rot(0.0, 0.0, angle_deg))


def build_j2j3_coaxial_bearing_hub_cnc():
    """Single-setup 2.5D CNC 6061-T6 J2/J3 F688-2RS coaxial bearing hub (z in [0, 10])."""
    t = HUB_PARAMS["j2_hub_t_mm"]
    r_core = HUB_PARAMS["j2_core_od_mm"] / 2.0
    r_h7 = HUB_PARAMS["j2_h7_bore_mm"] / 2.0
    d_h7 = HUB_PARAMS["j2_h7_depth_mm"]
    r_thru = HUB_PARAMS["j2_through_bore_mm"] / 2.0
    r_ear = HUB_PARAMS["j2_ear_r_mm"]
    r_ear_od = HUB_PARAMS["j2_ear_od_mm"] / 2.0
    r_wit = HUB_PARAMS["j2_witness_r_mm"]
    r_wit_od = HUB_PARAMS["j2_witness_ear_od_mm"] / 2.0

    # Union core + 3 M3 ear lobes + +Y witness ear lobe cleanly via solid algebra
    hub = Cylinder(radius=r_core, height=t, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for ang in HUB_PARAMS["j2_ear_angles_deg"]:
        rad = math.radians(ang)
        ex, ey = r_ear * math.cos(rad), r_ear * math.sin(rad)
        hub = hub + _ear_bridge(ang, r_ear, HUB_PARAMS["j2_ear_od_mm"], t)
        hub = hub + Cylinder(radius=r_ear_od, height=t, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Pos(ex, ey, 0.0)
        )
    # +Y witness-pin ear (exact R = 23.0 mm matching j2_witness_y_mm = 53.0 mm on cheek)
    hub = hub + _ear_bridge(90.0, r_wit, HUB_PARAMS["j2_witness_ear_od_mm"], t)
    hub = hub + Cylinder(radius=r_wit_od, height=t, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, r_wit, 0.0)
    )

    # Subtract coaxial through-bore & ISO H7 F688-2RS pocket (from mating bottom face z=0..5.5)
    hub = hub - Cylinder(radius=r_thru, height=t + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, 0.0, -1.0)
    )
    hub = hub - Cylinder(radius=r_h7, height=d_h7 + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, 0.0, -1.0)
    )

    # Subtract 3x M3 mounting holes + top counterbores
    for ang in HUB_PARAMS["j2_ear_angles_deg"]:
        rad = math.radians(ang)
        ex, ey = r_ear * math.cos(rad), r_ear * math.sin(rad)
        hub = hub - Cylinder(
            radius=HUB_PARAMS["j2_bolt_d_mm"] / 2.0,
            height=t + 2.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).moved(Pos(ex, ey, -1.0))
        hub = hub - Cylinder(
            radius=HUB_PARAMS["j2_cbore_d_mm"] / 2.0,
            height=HUB_PARAMS["j2_cbore_depth_mm"] + 1.0,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).moved(Pos(ex, ey, t - HUB_PARAMS["j2_cbore_depth_mm"]))

    # Subtract q2=0 witness hole at (0, +23.0 mm)
    hub = hub - Cylinder(
        radius=HUB_PARAMS["j2_witness_d_mm"] / 2.0,
        height=t + 2.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).moved(Pos(0.0, r_wit, -1.0))

    hub.label = "j2j3_coaxial_bearing_hub_cnc"
    return hub


def _part_metrics(solid, name: str) -> dict:
    bb = solid.bounding_box()
    vol = float(solid.volume)
    return {
        "name": name,
        "valid": bool(solid.is_valid),
        "volume_mm3": round(vol, 2),
        "mass_g_6061": round(vol * MM3_TO_KG_6061 * 1000.0, 2),
        "bbox_mm": [round(float(bb.size.X), 2), round(float(bb.size.Y), 2), round(float(bb.size.Z), 2)],
    }


def _check_min_clearances() -> dict:
    """Analytical checks confirming zero interference against baseline G6 features."""
    # J1 hub vs base desk-clamp slots (R=55, slot w=5.5 -> inner edge R=52.25)
    j1_r_out = HUB_PARAMS["j1_hub_od_mm"] / 2.0
    j1_vs_clamp_mm = (G6_PARAMS["base_clamp_bolt_r_mm"] - G6_PARAMS["base_clamp_slot_w_mm"] / 2.0) - j1_r_out
    # J1 hub vs HS25 holes at (-46, +-9)
    hs_r = math.hypot(G6_PARAMS["hs25_mount_offset_x_mm"], G6_PARAMS["hs25_mount_spacing_mm"] / 2.0)
    j1_vs_hs25_mm = (hs_r - G6_PARAMS["witness_m3_d_mm"] / 2.0) - j1_r_out
    # J1 hub M4 counterbore vs Ø52 H7 pocket
    j1_pcd_r = HUB_PARAMS["j1_bolt_pcd_mm"] / 2.0
    j1_cbore_wall_to_h7_mm = (j1_pcd_r - HUB_PARAMS["j1_cbore_d_mm"] / 2.0) - (HUB_PARAMS["j1_h7_bore_mm"] / 2.0)
    # J2 hub core vs D3 asymmetric idler slot top semicircle at (22, 2+7.5+3.4 = 12.9, r=2.6) relative to (14, 30)
    slot_dx = 22.0 - 14.0
    slot_top_dy = (2.0 + G6_PARAMS["idler_asym_offset_mm"] + (G6_PARAMS["idler_slot_len_mm"] - G6_PARAMS["idler_slot_w_mm"]) / 2.0) - 30.0
    j2_core_vs_idler_mm = math.hypot(slot_dx, slot_top_dy) - G6_PARAMS["idler_slot_w_mm"] / 2.0 - HUB_PARAMS["j2_core_od_mm"] / 2.0
    # J2 hub witness wall to F688 H7 bore
    j2_witness_wall_to_h7_mm = HUB_PARAMS["j2_witness_r_mm"] - HUB_PARAMS["j2_witness_d_mm"] / 2.0 - HUB_PARAMS["j2_h7_bore_mm"] / 2.0
    # J2 hub 0 deg ear vs cheek right edge (x=+46 vs bore 14 -> 32 mm available)
    j2_ear_to_cheek_edge_mm = 32.0 - (HUB_PARAMS["j2_ear_r_mm"] + HUB_PARAMS["j2_ear_od_mm"] / 2.0)
    # J2 hub +Y witness ear vs cheek top edge (y=+59 vs bore 30 -> 29 mm available)
    j2_witness_ear_to_top_mm = 29.0 - (HUB_PARAMS["j2_witness_r_mm"] + HUB_PARAMS["j2_witness_ear_od_mm"] / 2.0)
    return {
        "j1_vs_desk_clamp_slots_mm": round(j1_vs_clamp_mm, 2),
        "j1_vs_hs25_holes_mm": round(j1_vs_hs25_mm, 2),
        "j1_cbore_wall_to_h7_mm": round(j1_cbore_wall_to_h7_mm, 2),
        "j2_core_vs_d3_idler_slot_mm": round(j2_core_vs_idler_mm, 2),
        "j2_witness_wall_to_h7_mm": round(j2_witness_wall_to_h7_mm, 2),
        "j2_ear_to_cheek_right_edge_mm": round(j2_ear_to_cheek_edge_mm, 2),
        "j2_witness_ear_to_cheek_top_mm": round(j2_witness_ear_to_top_mm, 2),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Build ADR-08 optional 2.5D CNC bearing hubs.")
    ap.add_argument("--out", type=Path, required=True, help="Output directory (e.g. /tmp/tx101_cnc_hubs_out)")
    args = ap.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)

    j1_hub = build_j1_hollow_turret_hub_cnc()
    j2_hub = build_j2j3_coaxial_bearing_hub_cnc()

    export_step(j1_hub, out / "j1_hollow_turret_hub_cnc.step")
    export_stl(j1_hub, out / "j1_hollow_turret_hub_cnc.stl")
    export_step(j2_hub, out / "j2j3_coaxial_bearing_hub_cnc.step")
    export_stl(j2_hub, out / "j2j3_coaxial_bearing_hub_cnc.stl")

    # Mated reference assembly: base_turret_plate + j1_hub underside + turret_side_plate + j2_hub on cheek
    base_ref = build_base_turret_plate()
    base_ref.label = "base_turret_plate_ref"
    j1_mated = j1_hub.moved(Pos(0.0, 0.0, -HUB_PARAMS["j1_hub_t_mm"]))
    j1_mated.label = "j1_hollow_turret_hub_cnc_mated"

    # Place cheek upright with inner face at Y = +34.0 mm (outer face +38.75 mm), matching symmetric G6 assembly
    t_base = G6_PARAMS["t_6061_plate_mm"]
    cheek_h = 118.0
    cheek_y = G6_PARAMS["turret_side_y_mm"] + t_base
    cheek_ref = build_turret_side_plate().moved(
        Pos(0.0, cheek_y, t_base + cheek_h / 2.0) * Rot(90.0, 0.0, 0.0)
    )
    cheek_ref.label = "turret_side_plate_ref"
    # Mate j2_hub onto outer +Y face (+38.75 mm) of cheek centered on J2 bore (x=14.0, local y=+30.0)
    j2_mated = j2_hub.moved(
        Pos(14.0, cheek_y, t_base + cheek_h / 2.0 + 30.0) * Rot(-90.0, 0.0, 0.0)
    )
    j2_mated.label = "j2j3_coaxial_bearing_hub_cnc_mated"

    asm = Compound(children=[base_ref, j1_mated, cheek_ref, j2_mated])
    export_step(asm, out / "tx101_cnc_bearing_hubs_assembly.step")

    clearances = _check_min_clearances()
    assert all(v > 0.0 for v in clearances.values()), f"Clearance failure: {clearances}"

    summary = {
        "status": HUB_PARAMS["status"],
        "params": HUB_PARAMS,
        "parts": [
            _part_metrics(j1_hub, "j1_hollow_turret_hub_cnc"),
            _part_metrics(j2_hub, "j2j3_coaxial_bearing_hub_cnc"),
        ],
        "clearances_mm": clearances,
        "assembly_volume_mm3": round(float(asm.volume), 2),
        "tolerance_notes": {
            "j1_6808_bore_mm": "52.00 +0.030/-0.000 (ISO H7 light press/locational fit)",
            "j2_f688_bore_mm": "16.00 +0.018/-0.000 (ISO H7 light press/locational fit)",
            "j1_witness_q1": "42.00 mm radius on base plate (outside Ø82 mm hub flange)",
            "j2_witness_q2": "23.00 mm radius from J2 bore (1:1 match to j2_witness_y_mm = 53.0 mm)",
        },
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
