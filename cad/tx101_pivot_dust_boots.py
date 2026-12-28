#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 G6/G12 — TPU 95A Split Pivot Dust-Boot & Bearing Shield Kit.

Protects exposed F688-2RS bearing faces and inner pivot gaps at J2, J3, and J4
against garage dust, metal fines, and lint without adding high drag, cutting
adhesive, or obstructing F3 (+97 deg), J4 (+120 deg), or M3 q=0 witness pins.

Directly derives exact gap widths from `cad/tx101_rc2_g6_proto.py` (PARAMS):
  - J2 (cheek inner Y=29.25 to upper_arm outer Y=24.00): 5.25 mm/side
      -> `j2_pivot_dust_boot_tpu` (4.60 mm axial width, 0.325 mm running gap/side)
  - J3 (upper inner Y=21.46 to forearm outer Y=18.50):   2.96 mm/side
      -> `j3_pivot_dust_shield_tpu` (2.40 mm axial width, 0.280 mm running gap/side)
  - J4 (clevis inner Y=21.46 to forearm outer Y=18.50):  2.96 mm/side
      -> `j4_wrist_dust_shield_tpu` (2.40 mm axial width, 0.280 mm running gap/side)

Each shield prints FLAT on the build plate (0.0 mm^2 overhang, zero supports),
features a 1.0 mm radial split slot for zero-tool wrap-on installation over
assembled shafts, and includes a shallow outer zip-tie/retaining-band groove.

PRE_G6_CAD_SCREENING: export to /tmp only (zero binary CAD blobs in git);
zero invented SKUs or prices.

Usage:
    python cad/tx101_pivot_dust_boots.py --out /tmp/tx101_boots_out
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from build123d import (
    Align,
    Box,
    Compound,
    Cone,
    Cylinder,
    Pos,
    Rot,
    export_step,
    export_stl,
)

try:
    from tx101_rc2_g6_proto import (
        PARAMS as G6_PARAMS,
        build_bent_u_channel,
        build_turret_side_plate,
    )
except ImportError:  # pragma: no cover
    from cad.tx101_rc2_g6_proto import (
        PARAMS as G6_PARAMS,
        build_bent_u_channel,
        build_turret_side_plate,
    )

RHO_TPU_95A_KG_M3 = 1210.0
MM3_TO_G_TPU = RHO_TPU_95A_KG_M3 * 1e-6

# Exact derived axial gaps from G6 PARAMS (turret cheeks symmetric with inner faces at Y = +/-turret_side_y_mm)
J2_GAP_MM = G6_PARAMS["turret_side_y_mm"] - G6_PARAMS["upper_web_mm"] / 2.0
UPPER_INNER_MM = G6_PARAMS["upper_web_mm"] - 2.0 * G6_PARAMS["t_5052_sheet_mm"]
J3_GAP_MM = (UPPER_INNER_MM - G6_PARAMS["fore_web_mm"]) / 2.0
CLEVIS_INNER_MM = G6_PARAMS["j4_clevis_web_mm"] - 2.0 * G6_PARAMS["t_5052_sheet_mm"]
J4_GAP_MM = (CLEVIS_INNER_MM - G6_PARAMS["fore_web_mm"]) / 2.0

BOOT_SPECS = {
    "j2_pivot_dust_boot_tpu": {
        "id_mm": G6_PARAMS["brg_f688_od_mm"] + 0.40,  # 16.40 mm slip over F688-2RS OD
        "od_mm": 28.0,
        "width_mm": 4.60,                              # centered in 10.00 mm gap (2.70 mm/side w/ spacer washer)
        "gap_mm": round(J2_GAP_MM, 3),
        "groove_depth_mm": 0.80,
        "groove_w_mm": 1.60,
        "split_w_mm": 1.20,
        "qty_per_arm": 2,
    },
    "j3_pivot_dust_shield_tpu": {
        "id_mm": G6_PARAMS["brg_f688_od_mm"] + 0.40,  # 16.40 mm
        "od_mm": 26.0,
        "width_mm": 2.40,                              # fits 2.96 mm gap (0.280 mm/side)
        "gap_mm": round(J3_GAP_MM, 3),
        "groove_depth_mm": 0.0,                        # thin axial labyrinth ring
        "groove_w_mm": 0.0,
        "split_w_mm": 1.20,
        "qty_per_arm": 2,
    },
    "j4_wrist_dust_shield_tpu": {
        "id_mm": G6_PARAMS["brg_f688_od_mm"] + 0.40,  # 16.40 mm
        "od_mm": 24.0,                                 # clears J4 +120 deg & 28 mm flange
        "width_mm": 2.40,                              # fits 2.96 mm gap (0.280 mm/side)
        "gap_mm": round(J4_GAP_MM, 3),
        "groove_depth_mm": 0.0,
        "groove_w_mm": 0.0,
        "split_w_mm": 1.20,
        "qty_per_arm": 2,
    },
}


def build_split_dust_ring(spec: dict, label: str):
    """Build flat-printing TPU 95A split dust-boot/shield collar (z in [0, width])."""
    r_in = spec["id_mm"] / 2.0
    r_out = spec["od_mm"] / 2.0
    w = spec["width_mm"]
    ring = Cylinder(radius=r_out, height=w, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ring = ring - Cylinder(radius=r_in, height=w + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Pos(0.0, 0.0, -1.0)
    )
    # Optional outer zip-tie / retaining-band groove with 45° top taper (0.0 mm^2 TPU overhang!)
    gd = spec["groove_depth_mm"]
    gw = spec["groove_w_mm"]
    if gd > 0.0 and gw > 0.0:
        z_bot = (w - gw) / 2.0
        # Outer ring minus sloped V-bevel band: vertical lower wall -> flat floor -> 45° upper ramp
        r_fl = r_out - gd
        cutter = Cylinder(radius=r_out + 1.0, height=gw, align=(Align.CENTER, Align.CENTER, Align.MIN))
        cutter = cutter - Cylinder(radius=r_fl, height=gw + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Pos(0.0, 0.0, -0.1)
        )
        # 45° upper bevel (r_fl -> r_out over z = z_bot + gw .. z_bot + gw + gd)
        ramp = Cylinder(radius=r_out + 1.0, height=gd, align=(Align.CENTER, Align.CENTER, Align.MIN))
        ramp = ramp - Cone(bottom_radius=r_fl, top_radius=r_out, height=gd, align=(Align.CENTER, Align.CENTER, Align.MIN))
        ring = ring - cutter.moved(Pos(0.0, 0.0, z_bot))
        ring = ring - ramp.moved(Pos(0.0, 0.0, z_bot + gw))
    # Radial split slot along -Y for zero-tool wrap-on installation
    sw = spec["split_w_mm"]
    ring = ring - Box(sw, r_out + 4.0, w + 2.0, align=(Align.CENTER, Align.MIN, Align.MIN)).moved(
        Pos(0.0, -(r_out + 2.0), -1.0)
    )
    ring.label = label
    return ring


def _part_metrics(solid, name: str, spec: dict) -> dict:
    bb = solid.bounding_box()
    vol = float(solid.volume)
    m_each = vol * MM3_TO_G_TPU
    return {
        "name": name,
        "valid": bool(solid.is_valid),
        "qty_per_arm": spec["qty_per_arm"],
        "volume_each_mm3": round(vol, 2),
        "mass_each_g_tpu": round(m_each, 2),
        "mass_pair_g_tpu": round(m_each * spec["qty_per_arm"], 2),
        "axial_gap_mm": spec["gap_mm"],
        "running_clear_per_side_mm": round((spec["gap_mm"] - spec["width_mm"]) / 2.0, 3),
        "bbox_mm": [round(float(bb.size.X), 2), round(float(bb.size.Y), 2), round(float(bb.size.Z), 2)],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Build G6/G12 TPU 95A split pivot dust-boot shields.")
    ap.add_argument("--out", type=Path, required=True, help="Output directory (e.g. /tmp/tx101_boots_out)")
    args = ap.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)

    solids = {}
    metrics = []
    for name, spec in BOOT_SPECS.items():
        part = build_split_dust_ring(spec, name)
        solids[name] = part
        export_step(part, out / f"{name}.step")
        export_stl(part, out / f"{name}.stl")
        metrics.append(_part_metrics(part, name, spec))

    # Mated verification assembly around J2/J3 coaxial pivot (cheek + upper_arm + forearm + boots)
    t_base = G6_PARAMS["t_6061_plate_mm"]
    cheek_y = G6_PARAMS["turret_side_y_mm"]
    j2_z = t_base + 59.0 + 30.0  # matches G6 assembly: 4.75 + 118/2 + 30 = 93.75 mm
    upper_bore_z = G6_PARAMS["upper_flange_mm"] * 0.56
    fore_bore_z = G6_PARAMS["fore_flange_mm"] * 0.56

    cheek_pos = build_turret_side_plate().moved(Pos(0.0, cheek_y + t_base, t_base + 59.0) * Rot(90.0, 0.0, 0.0))
    cheek_pos.label = "turret_cheek_pos_y_ref"
    upper_ref = build_bent_u_channel(
        G6_PARAMS["L1_upper_mm"], G6_PARAMS["upper_web_mm"], G6_PARAMS["upper_flange_mm"]
    ).moved(Pos(14.0, 0.0, j2_z - upper_bore_z))
    upper_ref.label = "upper_arm_ref"
    # Seat forearm_ref at q3 = 0 deg (post-F-04 upper_flange_mm=34.0 gives +0.82 mm bottom-web clearance
    # AND aligns j4_wrist_dust_shield_mated concentrically on the real J4 bore at (309.0, y, 93.75))
    j3_x = 14.0 + G6_PARAMS["L1_upper_mm"]
    fore_ref = build_bent_u_channel(
        G6_PARAMS["L2_forearm_mm"], G6_PARAMS["fore_web_mm"], G6_PARAMS["fore_flange_mm"], split_access=True
    ).moved(Pos(j3_x, 0.0, j2_z - fore_bore_z))
    fore_ref.label = "forearm_ref"

    # Seat J2 boot centered in +Y gap [24.00 .. 29.25] -> center 26.625 (width 4.60 -> 24.325 .. 28.925)
    j2_w = BOOT_SPECS["j2_pivot_dust_boot_tpu"]["width_mm"]
    j2_y_center = (G6_PARAMS["upper_web_mm"] / 2.0) + J2_GAP_MM / 2.0
    j2_boot_mated = solids["j2_pivot_dust_boot_tpu"].moved(
        Pos(14.0, j2_y_center + j2_w / 2.0, j2_z) * Rot(90.0, 0.0, 0.0)
    )
    j2_boot_mated.label = "j2_pivot_dust_boot_mated"

    # Seat J3 shield centered in +Y gap [18.50 .. 21.46] -> center 19.98 (width 2.40 -> 18.78 .. 21.18)
    j3_w = BOOT_SPECS["j3_pivot_dust_shield_tpu"]["width_mm"]
    j3_y_center = (G6_PARAMS["fore_web_mm"] / 2.0) + J3_GAP_MM / 2.0
    j3_shield_mated = solids["j3_pivot_dust_shield_tpu"].moved(
        Pos(14.0 + G6_PARAMS["L1_upper_mm"], j3_y_center + j3_w / 2.0, j2_z) * Rot(90.0, 0.0, 0.0)
    )
    j3_shield_mated.label = "j3_pivot_dust_shield_mated"

    # Seat J4 shield centered in +Y wrist gap [18.50 .. 21.46]
    j4_w = BOOT_SPECS["j4_wrist_dust_shield_tpu"]["width_mm"]
    j4_shield_mated = solids["j4_wrist_dust_shield_tpu"].moved(
        Pos(14.0 + G6_PARAMS["L1_upper_mm"] + G6_PARAMS["L2_forearm_mm"], j3_y_center + j4_w / 2.0, j2_z)
        * Rot(90.0, 0.0, 0.0)
    )
    j4_shield_mated.label = "j4_wrist_dust_shield_mated"

    asm = Compound(children=[cheek_pos, upper_ref, fore_ref, j2_boot_mated, j3_shield_mated, j4_shield_mated])
    export_step(asm, out / "tx101_pivot_dust_boots_assembly.step")

    total_mass_g = round(sum(m["mass_pair_g_tpu"] for m in metrics), 2)
    j2_witness_clear_mm = round(
        (G6_PARAMS["j2_witness_y_mm"] - 30.0)
        - G6_PARAMS["witness_m3_d_mm"] / 2.0
        - BOOT_SPECS["j2_pivot_dust_boot_tpu"]["od_mm"] / 2.0,
        2,
    )
    assert j2_witness_clear_mm > 0.0, f"J2 boot hits witness pin: {j2_witness_clear_mm}"

    summary = {
        "status": "PRE_G6_CAD_SCREENING",
        "material": "TPU 95A FDM (rho=1210 kg/m^3, 100% solid B-Rep estimate)",
        "total_kit_mass_g_6pcs": total_mass_g,
        "j2_witness_pin_clearance_mm": j2_witness_clear_mm,
        "parts": metrics,
        "assembly_volume_mm3": round(float(asm.volume), 2),
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
