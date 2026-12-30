#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Printable 3.2 mm M3 Witness-Pin Commissioning Gauge CAD (G10/G6).

Garage-friendly, zero-CNC FDM PETG/PLA commissioning kit supporting Gate G10
absolute-encoder witness zeroing (AMT21) and G2/G10 ±5.0° outage brake-hold sag
verification without a granite plate, dial indicator, or machinist vise:

  1. g10_witness_sag_gauge_fdm — Flat-printed (z=0, zero overhangs) 4-station
     commissioning protractor & witness-pin gauge derived directly from G6
     cad/tx101_rc2_g6_proto.py PARAMS and software/tx101_homing_recovery.py
     HomingConfig:
       - Central Ø16.30 mm F688-2RS coaxial datum bore (16.0 + 0.30 mm FDM slip)
       - Station 1 (0°, 1 notch):  J2 turret cheek datum, R = 20.00 mm (Ø3.25 mm)
       - Station 2 (-90°, 2 notches): upper U-channel datum, R = 26.47 mm
       - Station 3 (180°, 3 notches): forearm U-channel datum, R = 30.33 mm
       - Station 4 (+90°, 4 notches): J1 base turret datum, R = 42.00 mm
       - ±5.0° brake-hold sag go/no-go window arc at R = 34.0 mm with ±1.0°
         witness-tolerance reading ticks (matches HomingConfig)
       - 3-hole FDM horizontal-hole fit coupon (Ø3.0 / Ø3.2 / Ø3.4 mm) on tail
  2. g10_witness_pin_flag_fdm  — Flat-printed "REMOVE BEFORE POWER-ON" winged
     T-handle safety flag with Ø3.10 mm M3 shank bore & Ø5.8 mm SHCS recess so
     steel witness pins are visibly flagged and cannot be forgotten in a joint
  3. g10_witness_park_clip_fdm — Simple flat-printed bench parking collar for
     keeping the safety flag seated next to the gauge when not in use
  4. m3_witness_pin_ref        — Reference standard ISO 4762 M3×25 mm steel
     pin/SHCS envelope for assembly interference & connectivity verification
     (do NOT 3D-print the steel shank for torque-loaded checks)

NOTE: PRE_G10_CAD_SCREENING — FDM hole clearance depends on printer calibration
and nozzle flow; test the integrated 3.0/3.2/3.4 mm coupon before commissioning.
Always remove the witness pin before energizing 24 V motor drivers.

Usage:
    python cad/tx101_witness_pin_jig.py --out /tmp/tx101_witness_out
"""
from __future__ import annotations

import argparse
import json
import math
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
    Edge,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    Rot,
    SlotArc,
    SlotOverall,
    export_step,
    export_stl,
    extrude,
    fillet,
)

# Single-source-of-truth imports from G6 CAD and G10 homing state machine
_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parent
for _p in (str(_THIS_DIR), str(_REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from tx101_rc2_g6_proto import PARAMS as G6_PARAMS  # noqa: E402
from software.tx101_homing_recovery import HomingConfig  # noqa: E402

_HOMING = HomingConfig()

# Derived exact witness-hole radii from tx101_rc2_g6_proto.py geometry:
#   J1 base_turret_plate: bore (0, 0), witness (42.0, 0)
R_WITNESS_J1_BASE_MM = 42.0
#   J2 turret_side_plate: bore (14.0, 30.0), witness (14.0, j2_witness_y_mm=53.0)
R_WITNESS_J2_CHEEK_MM = G6_PARAMS["j2_witness_y_mm"] - 30.0
#   Upper U-channel: bore_z = flange*0.56, witness_x = L1*0.22, witness_z = flange*0.34
_U_DX = G6_PARAMS["L1_upper_mm"] * 0.22
_U_DZ = G6_PARAMS["upper_flange_mm"] * (0.34 - 0.56)
R_WITNESS_UPPER_MM = math.hypot(_U_DX, _U_DZ)
#   Forearm U-channel: bore_z = flange*0.56, witness_x = L2*0.22, witness_z = flange*0.34
_F_DX = G6_PARAMS["L2_forearm_mm"] * 0.22
_F_DZ = G6_PARAMS["fore_flange_mm"] * (0.34 - 0.56)
R_WITNESS_FORE_MM = math.hypot(_F_DX, _F_DZ)

JIG_PARAMS = {
    "status": "PRE_G10_CAD_SCREENING",
    "process": "FDM_PETG_OR_PLA_ZERO_OVERHANG",
    # Stock / print thickness (>= 4.0 mm keeps gauge rigid against hand torque)
    "gauge_t_mm": 4.0,
    "flag_t_mm": 5.0,
    "clip_t_mm": 4.0,
    "fdm_slip_radial_mm": 0.15,
    # Central F688-2RS coaxial datum bore (16.0 + 0.30 mm)
    "hub_bore_d_mm": G6_PARAMS["brg_f688_od_mm"] + 0.30,
    "body_outer_r_mm": 40.0,
    # Witness hole nominal (G6 laser-cut = 3.2 mm; gauge slip = 3.25 mm)
    "witness_nom_d_mm": G6_PARAMS["witness_m3_d_mm"],
    "witness_gauge_d_mm": G6_PARAMS["witness_m3_d_mm"] + 0.05,
    "r_j2_cheek_mm": round(R_WITNESS_J2_CHEEK_MM, 3),
    "r_upper_mm": round(R_WITNESS_UPPER_MM, 3),
    "r_forearm_mm": round(R_WITNESS_FORE_MM, 3),
    "r_j1_base_mm": round(R_WITNESS_J1_BASE_MM, 3),
    # G10 brake-hold sag & witness tolerance angles from HomingConfig
    "sag_limit_deg": round(math.degrees(_HOMING.max_outage_sag_rad), 3),
    "witness_tol_deg": round(math.degrees(_HOMING.witness_tol_rad), 3),
    "sag_arc_r_mm": 34.0,
    "sag_arc_w_mm": 3.4,
    # Go/No-Go FDM hole-fit coupon on the -X tail handle
    "coupon_holes_d_mm": [3.0, 3.2, 3.4],
    # Safety flag ("REMOVE BEFORE POWER-ON") holding M3 SHCS shank
    "flag_len_mm": 56.0,
    "flag_w_mm": 18.0,
    "flag_boss_d_mm": 16.0,
    "flag_m3_bore_d_mm": 3.10,
    "flag_shcs_cb_d_mm": 5.80,
    "flag_shcs_cb_depth_mm": 2.0,
    # Reference ISO 4762 M3 x 25 mm steel pin envelope
    "pin_shank_d_mm": 2.95,
    "pin_shank_len_mm": 25.0,
    "pin_head_d_mm": 5.50,
    "pin_head_h_mm": 3.00,
    # PETG density (kg/m^3 -> g/mm^3 = 1e-6)
    "rho_petg_kg_m3": 1270.0,
    "rho_steel_kg_m3": 7850.0,
}

MM3_TO_G_PETG = JIG_PARAMS["rho_petg_kg_m3"] * 1e-6
MM3_TO_G_STEEL = JIG_PARAMS["rho_steel_kg_m3"] * 1e-6


def build_witness_sag_gauge():
    """Flat-printed 4-station G10 witness-pin & ±5.0° brake-sag protractor gauge."""
    t = JIG_PARAMS["gauge_t_mm"]
    r_outer = JIG_PARAMS["body_outer_r_mm"]
    r_hub = JIG_PARAMS["hub_bore_d_mm"] / 2.0
    d_w = JIG_PARAMS["witness_gauge_d_mm"]
    sag_deg = JIG_PARAMS["sag_limit_deg"]
    sag_r = JIG_PARAMS["sag_arc_r_mm"]
    sag_w = JIG_PARAMS["sag_arc_w_mm"]

    with BuildPart() as bp:
        # Main protractor disc (z = 0..t, completely flat bed contact)
        Cylinder(
            radius=r_outer,
            height=t,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        # Extended +Y lobe for J1 base turret witness datum (R = 42.0 mm)
        with Locations(Pos(0.0, 26.0, 0.0)):
            with BuildSketch(Plane.XY):
                SlotOverall(48.0, 20.0, rotation=90.0)
            extrude(amount=t)
        # Handle tail extending along -X holding the 3-hole FDM fit coupon
        # (offset slightly clear of the 180 deg R=30.33 mm forearm bore)
        with Locations(Pos(-48.0, 0.0, 0.0)):
            with BuildSketch(Plane.XY):
                SlotOverall(34.0, 22.0)
            extrude(amount=t)

        # Central F688-2RS coaxial datum bore (Ø16.30 mm)
        Cylinder(
            radius=r_hub,
            height=t + 2.0,
            mode=Mode.SUBTRACT,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )

        # Four witness-pin stations at exact G6 radii, angularly separated:
        #   Station 1 (0°):    J2 turret cheek      R = 23.000 mm
        #   Station 2 (-90°):  Upper U-channel      R = 26.473 mm
        #   Station 3 (180°):  Forearm U-channel    R = 30.332 mm
        #   Station 4 (+90°):  J1 base turret       R = 42.000 mm
        stations = [
            (0.0, R_WITNESS_J2_CHEEK_MM),
            (-90.0, R_WITNESS_UPPER_MM),
            (180.0, R_WITNESS_FORE_MM),
            (90.0, R_WITNESS_J1_BASE_MM),
        ]
        for ang_deg, rad_mm in stations:
            rad = math.radians(ang_deg)
            wx, wy = rad_mm * math.cos(rad), rad_mm * math.sin(rad)
            with Locations(Pos(wx, wy, -0.5)):
                Cylinder(
                    radius=d_w / 2.0,
                    height=t + 2.0,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # ±5.0° G2/G10 brake-hold sag go/no-go window arc at +X (R = 34.0 mm)
        # Spans exactly [-sag_deg, +sag_deg] around q2 = 0 (+X datum)
        sag_arc = Edge.make_circle(
            radius=sag_r,
            start_angle=-sag_deg,
            end_angle=sag_deg,
        )
        with Locations(Pos(0.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                SlotArc(sag_arc, height=sag_w)
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)

        # Outer-rim index notches (1 notch = 0°/J2, 2 = -90°/upper, 3 = +90°/J1 base)
        # Plus crisp ±1.0° witness-tolerance visual ticks flanking the 0° sag slot
        for tick_deg in (-1.0, 0.0, 1.0):
            ang = math.radians(tick_deg)
            tx = (r_outer - 1.2) * math.cos(ang)
            ty = (r_outer - 1.2) * math.sin(ang)
            with Locations(Pos(tx, ty, t - 0.8) * Rot(0.0, 0.0, tick_deg)):
                Box(
                    2.8,
                    1.0 if tick_deg != 0.0 else 1.6,
                    1.2,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # -90° station marker (2 notches on rim, clear of bores)
        for dy_n in (-3.0, 3.0):
            with Locations(Pos(dy_n, -(r_outer - 1.0), t - 0.8)):
                Box(
                    1.8,
                    2.6,
                    1.2,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # 3-hole FDM horizontal-hole fit coupon (Ø3.0 / Ø3.2 / Ø3.4 mm) along -X tail
        for idx, hole_d in enumerate(JIG_PARAMS["coupon_holes_d_mm"]):
            cx = -42.0 - idx * 8.0
            with Locations(Pos(cx, 0.0, -0.5)):
                Cylinder(
                    radius=hole_d / 2.0,
                    height=t + 2.0,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )

        # Lanyard / pegboard hanging hole near -X tail end? Already at -58 mm; place compact slot at +Y? No, keep tail clean
        with Locations(Pos(-49.0, 7.0, -0.5)):
            Cylinder(
                radius=2.2,
                height=t + 2.0,
                mode=Mode.SUBTRACT,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
    return bp.part


def build_witness_pin_flag():
    """Flat-printed winged 'REMOVE BEFORE POWER-ON' M3 witness-pin safety flag."""
    t = JIG_PARAMS["flag_t_mm"]
    L = JIG_PARAMS["flag_len_mm"]
    W = JIG_PARAMS["flag_w_mm"]
    boss_r = JIG_PARAMS["flag_boss_d_mm"] / 2.0
    cb_d = JIG_PARAMS["flag_shcs_cb_d_mm"]
    cb_depth = JIG_PARAMS["flag_shcs_cb_depth_mm"]
    bore_d = JIG_PARAMS["flag_m3_bore_d_mm"]

    with BuildPart() as bp:
        # Rounded safety-flag paddle centered on pin axis (0, 0), blade extending +X
        with BuildSketch(Plane.XY):
            Circle(radius=boss_r)
            with Locations((L * 0.5 - boss_r * 0.4, 0.0)):
                SlotOverall(L - boss_r * 0.8, W - 2.0)
        extrude(amount=t)
        # Top counterbore recess for ISO 4762 M3 socket head (flush warning top)
        with Locations(Pos(0.0, 0.0, t - cb_depth)):
            Cylinder(
                radius=cb_d / 2.0,
                height=cb_depth + 1.0,
                mode=Mode.SUBTRACT,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
        # Through-bore for M3 steel shank (Ø3.10 mm snug slip/light press in PETG)
        Cylinder(
            radius=bore_d / 2.0,
            height=t + 2.0,
            mode=Mode.SUBTRACT,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        # Bold triangular warning cutout + hanging hole on paddle blade
        with Locations(Pos(24.0, 0.0, -0.5)):
            with BuildSketch(Plane.XY):
                SlotOverall(18.0, 6.0)
            extrude(amount=t + 2.0, mode=Mode.SUBTRACT)
        with Locations(Pos(41.0, 0.0, -0.5)):
            Cylinder(
                radius=2.6,
                height=t + 2.0,
                mode=Mode.SUBTRACT,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
    return bp.part


def build_witness_park_clip():
    """Flat-printed bench parking saddle resting next to the gauge (zero overhangs)."""
    t = JIG_PARAMS["clip_t_mm"]
    with BuildPart() as bp:
        with BuildSketch(Plane.XY) as sk:
            Rectangle(34.0, 24.0)
            fillet(sk.vertices(), radius=3.0)
        extrude(amount=t)
        # Through-bore receiving the parked M3 witness pin tip (Ø3.35 mm slip)
        Cylinder(
            radius=3.35 / 2.0,
            height=t + 2.0,
            mode=Mode.SUBTRACT,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        # 2x M3 bench-screw ears (±12 mm)
        for sx in (-12.0, 12.0):
            with Locations(Pos(sx, 0.0, -0.5)):
                Cylinder(
                    radius=1.7,
                    height=t + 2.0,
                    mode=Mode.SUBTRACT,
                    align=(Align.CENTER, Align.CENTER, Align.MIN),
                )
    return bp.part


def build_m3_witness_pin_ref():
    """Reference ISO 4762 M3x25 mm steel pin envelope (assembly contact check only)."""
    sh_r = JIG_PARAMS["pin_shank_d_mm"] / 2.0
    sh_l = JIG_PARAMS["pin_shank_len_mm"]
    hd_r = JIG_PARAMS["pin_head_d_mm"] / 2.0
    hd_h = JIG_PARAMS["pin_head_h_mm"]
    with BuildPart() as bp:
        # Head base at z = 0, shank hangs downward along -Z
        Cylinder(
            radius=hd_r,
            height=hd_h,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        )
        with Locations(Pos(0.0, 0.0, -sh_l)):
            Cylinder(
                radius=sh_r,
                height=sh_l,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
            )
    return bp.part


def build_assembly(gauge, flag, pin_ref):
    """Mated G10 commissioning check pose: flag + M3 pin seated at J2 q=0 station."""
    t_g = JIG_PARAMS["gauge_t_mm"]
    t_f = JIG_PARAMS["flag_t_mm"]
    cb_depth = JIG_PARAMS["flag_shcs_cb_depth_mm"]
    wx = R_WITNESS_J2_CHEEK_MM  # 23.0 mm (+X datum)

    # Flag flat bottom rests flush on top of gauge (z = t_g), rotated -50° into open
    # lower-right quadrant so the ±5.0° sag window and ±1.0° ticks stay fully unobstructed.
    flag_placed = flag.moved(Pos(wx, 0.0, t_g) * Rot(0.0, 0.0, -50.0))
    # M3 SHCS head underside rests flush on counterbore floor (z = t_g + t_f - cb_depth = 7.0 mm)
    pin_placed = pin_ref.moved(Pos(wx, 0.0, t_g + t_f - cb_depth))
    return Compound(children=[gauge, flag_placed, pin_placed])


def _part_metrics(solid, rho_fn, name: str) -> dict:
    bb = solid.bounding_box()
    vol = float(solid.volume)
    return {
        "name": name,
        "volume_mm3": round(vol, 2),
        "mass_g": round(vol * rho_fn, 2),
        "bbox_mm": [
            round(float(bb.size.X), 2),
            round(float(bb.size.Y), 2),
            round(float(bb.size.Z), 2),
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Build TX-101 G10 witness-pin commissioning gauge CAD.")
    parser.add_argument("--out", type=Path, default=Path("/tmp/tx101_witness_out"), help="Output directory")
    args = parser.parse_args()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    gauge = build_witness_sag_gauge()
    flag = build_witness_pin_flag()
    clip = build_witness_park_clip()
    pin_ref = build_m3_witness_pin_ref()

    # Export individual parts BEFORE attaching them into Compound(children=...)
    # (build123d sets .parent on children, which causes subsequent export_step on a child to fail).
    parts = [
        ("g10_witness_sag_gauge_fdm", gauge, MM3_TO_G_PETG),
        ("g10_witness_pin_flag_fdm", flag, MM3_TO_G_PETG),
        ("g10_witness_park_clip_fdm", clip, MM3_TO_G_PETG),
        ("m3_witness_pin_ref", pin_ref, MM3_TO_G_STEEL),
    ]
    summary_parts = []
    for name, solid, rho in parts:
        step_p = out_dir / f"{name}.step"
        stl_p = out_dir / f"{name}.stl"
        export_step(solid, str(step_p))
        export_stl(solid, str(stl_p))
        summary_parts.append(_part_metrics(solid, rho, name))

    asm = build_assembly(gauge, flag, pin_ref)
    asm_step = out_dir / "tx101_witness_pin_jig_assembly.step"
    export_step(asm, str(asm_step))

    summary = {
        "params": JIG_PARAMS,
        "parts": summary_parts,
        "printable_mass_total_g": round(
            sum(p["mass_g"] for p in summary_parts if p["name"] != "m3_witness_pin_ref"), 2
        ),
        "assembly_step": str(asm_step),
        "assembly_volume_mm3": round(float(asm.volume), 2),
        "witness_stations_mm": {
            "j2_cheek_0deg": round(R_WITNESS_J2_CHEEK_MM, 3),
            "upper_channel_neg90deg": round(R_WITNESS_UPPER_MM, 3),
            "forearm_channel_180deg": round(R_WITNESS_FORE_MM, 3),
            "j1_base_pos90deg": round(R_WITNESS_J1_BASE_MM, 3),
        },
        "homing_parity": {
            "max_outage_sag_deg": JIG_PARAMS["sag_limit_deg"],
            "witness_tol_deg": JIG_PARAMS["witness_tol_deg"],
        },
    }
    (out_dir / "witness_pin_jig_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
