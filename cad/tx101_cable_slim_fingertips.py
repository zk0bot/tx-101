#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Optional Bolt-On 1.2 x 6.4 mm Cable-Clip Slim Fingertips (304 SS).

Drops directly onto the existing 2x M3 distal holes (X = 88.0, 108.0 mm) of
`cad/tx101_g11_fto_strain_finger.py` with ZERO changes to frozen PO-2 sheet metal.

Purpose (from HF zk0bot/sim-scene-solutions corpus-20261201/ cable sweep, 2026-12-28):
  - Standard G11-FTO pads (2 x 4.0 mm) + 5.0 mm cable = 13.0 mm stack, which jams
    outside the 8.00 mm inner channel of `clip_jaw_a/b` (0/23 zero-weld).
  - Laser-cut flat 0.9 mm (20 ga) 304 stainless steel blade + 0.3 mm textured
    silicone grip tape = 1.2 mm per blade:
      * Closed press width (0.6 mm gap + 2 x 1.2 mm) = 3.0 mm (<< 8.0 mm slot, +5.0 mm margin).
      * Side-pinch stack w/ 5.0 mm cable (2 x 1.2 + 5.0) = 7.4 mm (< 8.0 mm slot, +0.6 mm margin).
      * Two-stage pull-across + top-down press (`press_dz = 10-14 mm`) achieved TX-101's
        first-ever zero-weld HF cable pass on `cable/spec/spec06` (1/23 open-loop;
        remaining scenes constrained by narrow-blade floor-drag slip during pickup).

Status: SIM_SCREENING_ONLY / EXPERIMENTAL_ACCESSORY (G2-G15 OPEN).
Process: Zero-CNC flat laser/waterjet cut from 0.9 mm 304 SS sheet (20 ga).

Usage:
    python cad/tx101_cable_slim_fingertips.py --out /tmp/tx101_cable_slim_out
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Polygon,
    Pos,
    export_step,
    extrude,
    fillet,
)

CABLE_SLIM_PARAMS = {
    "status": "SIM_SCREENING_ONLY / EXPERIMENTAL_ACCESSORY",
    "material": "304 Stainless Steel (20 ga, 0.9 mm flat laser-cut) + 0.3 mm silicone grip tape",
    "distal_hole_xs_mm": (88.0, 108.0),
    "hole_spacing_mm": 20.0,
    "m3_clearance_r_mm": 1.65,
    "base_len_mm": 30.0,          # spans X = 83..113 mm (covers both M3 holes)
    "base_w_mm": 22.0,            # matches G11-FTO beam width flush
    "blade_ss_t_mm": 0.9,         # 20 ga 304 SS flat laser-cut spine
    "grip_tape_t_mm": 0.3,        # thin textured silicone grip tape
    "total_blade_t_mm": 1.2,      # 0.9 + 0.3 = 1.2 mm per blade
    "tip_ext_mm": 30.0,           # extends past base to X = 143 mm
    "tip_w_mm": 6.4,              # slim tip fits cleanly inside 8.00 mm clip channel
    "closed_gap_mm": 0.6,         # Rev 3.3f closed jaw gap
    "clip_slot_w_mm": 8.0,        # HF clip_jaw_a/b inner channel width
    "cable_dia_mm": 5.0,          # HF cable diameter
    "e_304ss_gpa": 193.0,         # Young's modulus for annealed 304 SS
    "sy_304ss_mpa": 205.0,        # 0.2% offset yield strength for annealed 304 SS
    "rho_304ss_kg_m3": 8000.0,
}


def compute_cable_clip_clearance(pinch_load_n: float = 5.0) -> dict:
    """First-principles clip-slot clearance & 304 SS cantilever bending check."""
    p = CABLE_SLIM_PARAMS
    blade_t = p["total_blade_t_mm"]
    closed_press_w = p["closed_gap_mm"] + 2.0 * blade_t
    side_pinch_w = p["cable_dia_mm"] + 2.0 * blade_t

    # Euler-Bernoulli cantilever approximation for narrow tip section (conservative!)
    # b = tip_w_mm, h = blade_ss_t_mm, L = 12 mm effective tip overhang under localized press/pinch
    # plus full 30 mm free-extension screening check.
    b = p["tip_w_mm"] * 1e-3
    h = p["blade_ss_t_mm"] * 1e-3
    e_pa = p["e_304ss_gpa"] * 1e9
    i_m4 = b * (h ** 3) / 12.0
    l_full = p["tip_ext_mm"] * 1e-3
    defl_full_5n_mm = (pinch_load_n * (l_full ** 3) / (3.0 * e_pa * i_m4)) * 1e3
    # Bending stress at tip root if constant 6.4 mm width (conservative; real part tapers to 22 mm!)
    sigma_full_mpa = (pinch_load_n * l_full * (h / 2.0) / i_m4) * 1e-6

    return {
        "blade_ss_t_mm": p["blade_ss_t_mm"],
        "grip_tape_t_mm": p["grip_tape_t_mm"],
        "total_blade_t_mm": blade_t,
        "tip_w_mm": p["tip_w_mm"],
        "clip_slot_w_mm": p["clip_slot_w_mm"],
        "closed_press_width_mm": round(closed_press_w, 2),
        "closed_press_margin_mm": round(p["clip_slot_w_mm"] - closed_press_w, 2),
        "side_pinch_stack_mm": round(side_pinch_w, 2),
        "side_pinch_margin_mm": round(p["clip_slot_w_mm"] - side_pinch_w, 2),
        "pinch_load_n": pinch_load_n,
        "i_tip_mm4": round(i_m4 * 1e12, 4),
        "tip_deflection_30mm_const_w_mm": round(defl_full_5n_mm, 3),
        "root_stress_30mm_const_w_mpa": round(sigma_full_mpa, 1),
        "yield_304ss_mpa": p["sy_304ss_mpa"],
        "stress_fos_conservative": round(p["sy_304ss_mpa"] / max(1e-9, sigma_full_mpa), 2),
    }


def _loc(x: float, y: float, z: float):
    return Locations(Pos(x, y, z))


def build_cable_slim_fingertip():
    """Single-piece flat laser-cut 0.9 mm 304 SS cable-clip slim fingertip."""
    p = CABLE_SLIM_PARAMS
    tb = p["blade_ss_t_mm"]
    bw = p["base_w_mm"] / 2.0
    tw = p["tip_w_mm"] / 2.0
    x0 = 0.0
    x_base = p["base_len_mm"]
    x_taper_end = x_base + 14.0
    x_tip = x_base + p["tip_ext_mm"]

    # Smooth tapered silhouette: 22 mm G11-FTO base -> 6.4 mm slim tip (zero sharp stress risers)
    outline_pts = [
        (x0, -bw),
        (x_base, -bw),
        (x_taper_end, -tw),
        (x_tip, -tw),
        (x_tip, tw),
        (x_taper_end, tw),
        (x_base, bw),
        (x0, bw),
    ]

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Polygon(*outline_pts, align=None)
            fillet(sk.vertices(), radius=1.5)
        extrude(amount=tb)
        assert len(bp.pending_faces) == 0

        # 2x M3 through-holes aligned to G11-FTO beam distal holes (spacing 20.0 mm)
        for hx in (5.0, 5.0 + p["hole_spacing_mm"]):
            with _loc(hx, 0.0, -0.5):
                Cylinder(
                    radius=p["m3_clearance_r_mm"],
                    height=tb + 1.0,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
        assert len(bp.pending_faces) == 0

    return bp.part


def main() -> int:
    ap = argparse.ArgumentParser(description="Export TX-101 1.2 x 6.4 mm cable-clip slim fingertip STEP.")
    ap.add_argument("--out", default="/tmp/tx101_cable_slim_out")
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    part = build_cable_slim_fingertip()
    assert part.is_valid, "Cable slim fingertip solid must be B-Rep valid"
    step_path = out_dir / "tx101_cable_slim_fingertip.step"
    export_step(part, str(step_path))
    vol_mm3 = float(part.volume)
    mass_g = vol_mm3 * 1e-9 * CABLE_SLIM_PARAMS["rho_304ss_kg_m3"] * 1000.0
    rep = {
        "step": str(step_path),
        "status": CABLE_SLIM_PARAMS["status"],
        "is_valid": bool(part.is_valid),
        "volume_mm3": round(vol_mm3, 1),
        "mass_each_g": round(mass_g, 2),
        "hf_cable_zero_weld_proof": "1/23 (cable/spec/spec06 PASS, welds=0; drag-slip limits remaining 22)",
        "cable_clip_clearance": compute_cable_clip_clearance(),
    }
    (out_dir / "tx101_cable_slim_fingertip_report.json").write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(rep, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
