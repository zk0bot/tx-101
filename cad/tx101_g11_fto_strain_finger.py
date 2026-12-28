#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — FTO-Clean Strain-Gauge Flexure Gripper Finger CAD (Gate G11-FTO).

Zero-CNC, patent-clean alternative to vacuum-potted MEMS barometric tactile pads
(see docs/ip_legal_and_fto_screening.md — G0-IP). Built strictly on 1938
public-domain prior art (Simmons/Ruge bonded foil strain-gauge Wheatstone bridge)
paired with a passive, unpotted Dragon Skin 10 NV 4-corner waffle grip pad:
  - ZERO embedded barometer inside elastomer
  - ZERO vacuum pump / degassing chamber required
  - Peel-and-swap wearable silicone grip pad (zero wiring in elastomer)
  - Direct Newtons force output -> drop-in compatible with SoftCloseStateMachine

Parts generated (single-source stock from tx101_rc2_g6_proto.PARAMS):
  1. g11_fto_flexure_beam_6061  — 0.100" (2.54 mm) flat 6061-T6 laser-cut
                                  parallel-guide binocular flexure (DXF exported)
  2. g11_fto_pad_backing_fdm    — FDM PETG bolt-on pocket carrier (zero overhangs)
  3. g11_fto_passive_waffle_pad — Unpotted Dragon Skin 10 NV 4-corner waffle pad
                                  matching existing g11_waffle_pad_mold_fdm

Exported DXF (Unit.MM):
  - flat_6061_g11_fto_flexure_beam.dxf

NOTE: PRE_G11_FTO_CAD_SCREENING — Euler-Bernoulli beam estimates are analytical
screening values only. Bond-line creep, bridge noise floor, and >= 60 raw-egg
grasps remain OPEN GATE G11 physical bench validations.

Usage:
    python cad/tx101_g11_fto_strain_finger.py --out /tmp/tx101_fto_finger_out
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from build123d import (
    Align,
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
    Pos,
    Rectangle,
    SlotCenterToCenter,
    export_step,
    export_stl,
    extrude,
    fillet,
)

# Support both `python cad/tx101_g11_fto_strain_finger.py` and module imports
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from tx101_rc2_g6_proto import PARAMS as G6_PARAMS  # noqa: E402

FTO_PARAMS = {
    "status": "PRE_G11_FTO_CAD_SCREENING",
    "ip_status": "FTO_CLEAN_PUBLIC_DOMAIN_PRIOR_ART",
    # Stock thickness shared with flat 0.100" 6061-T6 sheet (DESIGN.md §1, F1)
    "t_6061_mm": G6_PARAMS["t_5052_sheet_mm"],  # 2.54 mm (0.100")
    "beam_len_mm": 124.0,
    "beam_w_mm": 22.0,
    "beam_corner_r_mm": 3.0,
    # Parallel-guide binocular flexure: web = 1.0 * t = 2.54 mm (laser-safe!)
    "flex_web_h_mm": 2.54,
    "flex_l_mm": 30.0,            # Center-to-center spacing of binocular slot
    "flex_x_start_center_mm": 30.0,
    # Mounting holes (M3 through-bolts)
    "root_hole_xs_mm": (7.0, 16.0),
    "distal_hole_xs_mm": (88.0, 108.0),
    # Bolt-on FDM PETG pad pocket carrier (holds passive 50 x 26 mm waffle pad)
    "carrier_len_mm": 54.0,       # 50 mm pad + 2 x 2.0 mm rim lip
    "carrier_w_mm": 30.0,         # 26 mm pad + 2 x 2.0 mm rim lip
    "carrier_base_t_mm": 2.4,
    "carrier_lip_h_mm": 2.2,
    "carrier_x_center_mm": 97.0,  # Spans X in [70.0, 124.0] (flush inside beam_len_mm=124.0, clear of slot X<=68.46!)
    # Passive unpotted Dragon Skin 10 NV 4-corner waffle pad (matches g11_waffle_pad_mold_fdm!)
    "pad_len_mm": 50.0,
    "pad_w_mm": 26.0,
    "pad_base_t_mm": 4.0,
    "pad_nub_l_mm": 18.0,
    "pad_nub_w_mm": 10.0,
    "pad_nub_h_mm": 2.5,
    # Material properties for analytical Euler-Bernoulli screening
    "E_6061_mpa": 68900.0,
    "Sy_6061_mpa": 276.0,
    "gauge_factor": 2.0,
    "v_excite_v": 5.0,
    "rho_6061_kg_m3": G6_PARAMS["rho_6061_kg_m3"],
    "rho_petg_kg_m3": 1270.0,
    "rho_silicone_kg_m3": 1070.0,  # Dragon Skin 10 NV typical cured density
}


def compute_flexure_mechanics() -> dict:
    """Analytical Euler-Bernoulli screening for binocular parallel-guide flexure."""
    E = FTO_PARAMS["E_6061_mpa"]
    Sy = FTO_PARAMS["Sy_6061_mpa"]
    b = FTO_PARAMS["t_6061_mm"]
    h = FTO_PARAMS["flex_web_h_mm"]
    L = FTO_PARAMS["flex_l_mm"]
    gf = FTO_PARAMS["gauge_factor"]
    v_ex = FTO_PARAMS["v_excite_v"]

    Z = (b * h * h) / 6.0         # mm^3 (single web section modulus)
    I = (b * h * h * h) / 12.0    # mm^4 (single web second moment)

    loads = {}
    for label, f_n in (("contact_0p5N", 0.5), ("rigid_2p0N", 2.0), ("design_11p04N", 11.04), ("max_15p0N", 15.0)):
        m_hinge = f_n * (L / 4.0)           # N*mm per hinge (guided twin-beam S-bend)
        sigma = m_hinge / Z                 # MPa
        eps = sigma / E                     # dimensionless strain
        eps_ue = eps * 1e6                  # microstrain
        # Full 4-gauge Wheatstone bridge (2 tension + 2 compression): dV/V = GF * eps
        mv_per_v = gf * eps * 1000.0
        mv_out = mv_per_v * v_ex
        defl_mm = (f_n * (L ** 3)) / (24.0 * E * I)
        fos = Sy / sigma if sigma > 0 else float("inf")
        loads[label] = {
            "force_n": f_n,
            "m_hinge_n_mm": round(m_hinge, 2),
            "sigma_mpa": round(sigma, 2),
            "strain_ue": round(eps_ue, 1),
            "bridge_mv_per_v": round(mv_per_v, 4),
            "bridge_mv_at_5v": round(mv_out, 3),
            "tip_deflection_mm": round(defl_mm, 4),
            "fos_yield": round(fos, 2),
        }
    return {
        "note": "Analytical Euler-Bernoulli screening only — verify strain & creep physically on G11 bench.",
        "web_b_mm": b,
        "web_h_mm": h,
        "flex_l_mm": L,
        "section_modulus_z_mm3": round(Z, 3),
        "loads": loads,
    }


def build_g11_fto_flexure_beam_6061():
    """Flat 6061-T6 (0.100") binocular parallel-guide flexure beam (zero bends)."""
    t = FTO_PARAMS["t_6061_mm"]
    L = FTO_PARAMS["beam_len_mm"]
    W = FTO_PARAMS["beam_w_mm"]
    slot_w = W - 2.0 * FTO_PARAMS["flex_web_h_mm"]  # 16.92 mm -> leaves exact 2.54 mm top & bottom webs
    slot_cx = FTO_PARAMS["flex_x_start_center_mm"] + FTO_PARAMS["flex_l_mm"] / 2.0

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            with Locations((L / 2.0, 0.0)):
                Rectangle(L, W)
                fillet(sk.vertices(), radius=FTO_PARAMS["beam_corner_r_mm"])
        extrude(amount=t)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after beam extrude"

        # Binocular parallel-guide flexure cutout (SlotCenterToCenter keeps 4 equal-thickness hinges)
        with Locations(Pos(slot_cx, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                SlotCenterToCenter(FTO_PARAMS["flex_l_mm"], slot_w)
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after flexure slot subtract"

        # Root M3 mounting holes (bolt to jaw pivot horn)
        for rx in FTO_PARAMS["root_hole_xs_mm"]:
            with Locations(Pos(rx, 0.0, -0.5)):
                Cylinder(radius=1.65, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Distal M3 carrier mounting holes
        for dx in FTO_PARAMS["distal_hole_xs_mm"]:
            with Locations(Pos(dx, 0.0, -0.5)):
                Cylinder(radius=1.65, height=t + 2.0, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

    return bp.part


def build_g11_fto_pad_backing_fdm():
    """FDM PETG bolt-on pocket carrier holding passive unpotted waffle pad (zero overhangs)."""
    cL = FTO_PARAMS["carrier_len_mm"]
    cW = FTO_PARAMS["carrier_w_mm"]
    tb = FTO_PARAMS["carrier_base_t_mm"]
    hl = FTO_PARAMS["carrier_lip_h_mm"]
    pL = FTO_PARAMS["pad_len_mm"] + 0.3  # 0.15 mm/side drop-in pad clearance
    pW = FTO_PARAMS["pad_w_mm"] + 0.3
    cx = FTO_PARAMS["carrier_x_center_mm"]

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(cL, cW)
            fillet(sk.vertices(), radius=2.0)
        extrude(amount=tb + hl)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after carrier outer extrude"

        # Pocket recess on top (+Z) face for passive silicone waffle pad
        with Locations(Pos(0.0, 0.0, tb)):
            with BuildSketch(Plane.XY) as sk_p:
                Rectangle(pL, pW)
                fillet(sk_p.vertices(), radius=1.0)
            extrude(amount=hl + 1.0, mode=Mode.SUBTRACT)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after pocket subtract"

        # 2x M3 through-holes aligned to flexure beam distal holes
        for dx in FTO_PARAMS["distal_hole_xs_mm"]:
            with Locations(Pos(dx - cx, 0.0, -0.5)):
                Cylinder(radius=1.65, height=tb + 1.5, mode=Mode.SUBTRACT, align=(Align.CENTER, Align.CENTER, Align.MIN))

    return bp.part


def build_g11_fto_passive_waffle_pad():
    """Unpotted Dragon Skin 10 NV 4-corner waffle grip pad (matches g11_waffle_pad_mold_fdm)."""
    pL = FTO_PARAMS["pad_len_mm"]
    pW = FTO_PARAMS["pad_w_mm"]
    pt = FTO_PARAMS["pad_base_t_mm"]
    nl = FTO_PARAMS["pad_nub_l_mm"]
    nw = FTO_PARAMS["pad_nub_w_mm"]
    nh = FTO_PARAMS["pad_nub_h_mm"]

    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk_pad:
            Rectangle(pL, pW)
            fillet(sk_pad.vertices(), radius=1.2)  # Clears 1.0 mm pocket corner fillet with zero pinch
        extrude(amount=pt)
        assert len(bp.pending_faces) == 0, "pending_faces must be empty after pad base extrude"

        for dx, dy in ((-15.0, -8.0), (-15.0, 8.0), (15.0, -8.0), (15.0, 8.0)):
            with Locations(Pos(dx, dy, pt)):
                Box(nl, nw, nh, mode=Mode.ADD, align=(Align.CENTER, Align.CENTER, Align.MIN))

    return bp.part


def build_beam_dxf(out_dir: Path) -> str:
    """Export 2D laser-cut DXF outline for flat 6061-T6 flexure beam (Unit.MM)."""
    L = FTO_PARAMS["beam_len_mm"]
    W = FTO_PARAMS["beam_w_mm"]
    slot_w = W - 2.0 * FTO_PARAMS["flex_web_h_mm"]
    slot_cx = FTO_PARAMS["flex_x_start_center_mm"] + FTO_PARAMS["flex_l_mm"] / 2.0

    with BuildSketch(Plane.XY) as sk:
        with Locations((L / 2.0, 0.0)):
            Rectangle(L, W)
            fillet(sk.vertices(), radius=FTO_PARAMS["beam_corner_r_mm"])
        with Locations(Pos(slot_cx, 0.0)):
            SlotCenterToCenter(FTO_PARAMS["flex_l_mm"], slot_w, mode=Mode.SUBTRACT)
        for hx in FTO_PARAMS["root_hole_xs_mm"] + FTO_PARAMS["distal_hole_xs_mm"]:
            with Locations(Pos(hx, 0.0)):
                Circle(1.65, mode=Mode.SUBTRACT)
    p = out_dir / "flat_6061_g11_fto_flexure_beam.dxf"
    d = ExportDXF()
    d.add_shape(sk.sketch)
    d.write(str(p))
    return p.name


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 G11-FTO strain-gauge flexure finger CAD.")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/DXF/JSON")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    parts = {
        "g11_fto_flexure_beam_6061": (build_g11_fto_flexure_beam_6061(), FTO_PARAMS["rho_6061_kg_m3"] * 1e-6),
        "g11_fto_pad_backing_fdm": (build_g11_fto_pad_backing_fdm(), FTO_PARAMS["rho_petg_kg_m3"] * 1e-6),
        "g11_fto_passive_waffle_pad": (build_g11_fto_passive_waffle_pad(), FTO_PARAMS["rho_silicone_kg_m3"] * 1e-6),
    }

    report: dict = {
        "params": FTO_PARAMS,
        "flexure_mechanics": compute_flexure_mechanics(),
        "parts": {},
        "dxfs": [],
    }
    total_mass_g = 0.0
    for name, (solid, g_per_mm3) in parts.items():
        valid = bool(solid.is_valid)
        assert valid, f"Invalid B-Rep generated for {name}"
        vol = float(solid.volume)
        mass_g = vol * g_per_mm3
        total_mass_g += mass_g
        bb = solid.bounding_box()
        export_step(solid, str(out_dir / f"{name}.step"))
        export_stl(solid, str(out_dir / f"{name}.stl"))
        report["parts"][name] = {
            "is_valid_brep": valid,
            "volume_mm3": round(vol, 1),
            "est_mass_g": round(mass_g, 2),
            "bbox_mm": [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)],
        }

    # Stacked finger assembly (pad carrier flush on beam top face Z=2.54; silicone pad dropped into pocket Z=4.94)
    # Wait: beam top is Z = t (2.54). Carrier sits at Z = 2.54..7.14. Pocket floor is Z = 2.54 + 2.4 = 4.94.
    # Pad sits flush at Z = 4.94..11.44 (zero overlap!).
    t_b = FTO_PARAMS["t_6061_mm"]
    cx = FTO_PARAMS["carrier_x_center_mm"]
    tb = FTO_PARAMS["carrier_base_t_mm"]
    placed = [
        parts["g11_fto_flexure_beam_6061"][0],
        parts["g11_fto_pad_backing_fdm"][0].moved(Pos(cx, 0.0, t_b)),
        parts["g11_fto_passive_waffle_pad"][0].moved(Pos(cx, 0.0, t_b + tb)),
    ]
    assy = Compound(children=placed)
    assy_path = out_dir / "tx101_g11_fto_finger_assembly.step"
    export_step(assy, str(assy_path))
    report["dxfs"] = [build_beam_dxf(out_dir)]
    report["assembly"] = {
        "step_file": assy_path.name,
        "solid_count": len(placed),
        "total_volume_mm3": round(float(assy.volume), 1),
        "total_est_mass_g": round(total_mass_g, 2),
    }

    (out_dir / "g11_fto_finger_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
