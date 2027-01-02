#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Stage-2 Concept C-Rev2.11 First-Article Machining & RFQ Tolerance Pack Generator.

Builds a machine-readable, machinist-ready RFQ & First-Article Inspection (FAI)
specification for all 55 custom-fabricated parts of Concept C-Rev2.11 (32 CNC 6061-T6,
2 CNC Delrin/POM, 9 Laser-Cut 6061-T6 Plates, 10 PC-ABS FR Print/Mold, 2 Custom G11-FTO
Tactile Pads; plus 44 COTS accounted = 99/99 zero silent omissions), verified directly
against live OpenCASCADE B-Rep bounding boxes and docs/concept_c_rev211_part_schedule.json.

Emits:
  - docs/concept_c_rev211_rfq_pack.json
  - docs/concept_c_rev211_rfq_pack.md

Honesty & Spend Fences:
  - SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN · stage2_full_metal_ready = false
  - Zero fabricated distributor or machine-shop quotes (zero currency figures)
  - Zero supplier outreach executed · Stage-1 bench order on Founder HOLD (zero spend)
  - Zero binary CAD blobs committed to git (STEP/STL/DXF generated on demand outside git)
"""
from __future__ import annotations

import json
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

import tx101_concept_c_rev2_dome_study as CAD  # noqa: E402

SCHED_JSON = REPO_ROOT / "docs" / "concept_c_rev211_part_schedule.json"
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.md"

CNC_STOCK_ALLOWANCE_MM_PER_SIDE = 3.0  # +6.0 mm total per axis on billet stock
LASER_KERF_BORDER_MM_PER_SIDE = 5.0    # +10.0 mm XY blank margin matching laser_dxfs.py

# Explicit critical tolerances, fits, finish overrides, and FAI callouts per part.
CRITICAL_FIT_SPECS: dict[str, dict[str, Any]] = {
    "base.brg_housing": {
        "iso_fit_callout": "Dual 6810-2RS housing bores Ø65.000 +0.030/-0.000 mm (H7); coaxiality <= 0.025 mm",
        "surface_finish_ra_um": 0.8,
        "finish_spec": "Raw / masked on Ø65 H7 bores; Type II clear anodize optional exterior",
        "cmm_checkpoint": "CMM-01: Dual Ø65 H7 bore diameter, cylindricity <= 0.015 mm, bore coaxiality <= 0.025 mm, 24.00 +/-0.05 mm bearing center-to-center spacing (17.00 mm inner shoulder spacing between 7.0 mm 6810-2RS seats)",
    },
    "turret.spindle": {
        "iso_fit_callout": "Dual 6810-2RS journals Ø50.000 +/-0.008 mm (js6); Ø36.0 mm hollow umbilical bore w/ R>=1.0 mm deburred entry",
        "surface_finish_ra_um": 0.8,
        "finish_spec": "Raw precision-ground/turned Ø50 js6 journals (mask if anodized)",
        "cmm_checkpoint": "CMM-02: Dual Ø50 js6 journal OD, runout <= 0.015 mm to Ø36.0 mm through-bore",
    },
    "upper.u_spine_neg": {
        "iso_fit_callout": "6804-2RS coaxial elbow bore Ø32.000 +0.025/-0.000 mm (H7) in 7.2 mm boss; C = 161.30 +/-0.05 mm; inboard idler-bracket mating face Y = -19.50 mm (mates hardened steel j3_elbow_idler bracket w/ M5 Ø5.0 mm / 5.6 mm slot across 5.80 mm G6 combined vertical travel z_i = 18.60..24.40 mm absorbing +/-0.50 mm belt + +/-0.05 mm CD = 5.641 mm WC vs 4.569 mm belt-only under exact b_bot = -pi/2 - phi_bot)",
        "surface_finish_ra_um": 0.8,
        "finish_spec": "Type II matte anodize exterior; mask Ø32 H7 bearing bore & Y = -19.50 mm idler-bracket face",
        "cmm_checkpoint": "CMM-03: Ø32 H7 bore size, C = 161.30 +/-0.05 mm center distance, Y = -19.50 mm idler-bracket mating face flatness <= 0.05 mm (mating j3_elbow_idler bracket M5 5.6 mm slot w/ 5.80 mm G6 vertical travel z_i = 18.60..24.40 mm)",
    },
    "upper.j3_coax_sleeve": {
        "iso_fit_callout": "6804-2RS inner bearing journal Ø20.000 +/-0.0065 mm (js6); concentricity <= 0.020 mm",
        "surface_finish_ra_um": 0.8,
        "finish_spec": "Raw precision-turned Ø20 js6 journal",
        "cmm_checkpoint": "CMM-04: Ø20 js6 OD, wall concentricity <= 0.020 mm across full 76.6 mm length",
    },
    "wrist.j6_gear_base": {
        "iso_fit_callout": "3x rear-wall F684ZZ bearing pockets Ø9.000 +0.015/-0.000 mm (H7) at Z = 0.0, 13.6, 28.0 mm (mates 3x opposing grip_body_rear seats; G6 PRE-MACHINING ACTION S4B-1: add 2x Ø11.50 +/-0.10 x 1.25 +/-0.05 mm flange relief counterbores on mating wrist.wrist_flange +X face [closed circular at Z=0.0; intentional clean open-rim C-relief breaking R=19.00 mm by 0.35-0.40 mm at Z=13.6] & extend 3x shafts to X=63.00 mm w/ 0.30 mm inner-race thrust washers so 1.00 mm F684ZZ flange clears flush-bolted wrist_flange); 16T->20T->14T gear center true position +/-0.025 mm",
        "surface_finish_ra_um": 0.8,
        "finish_spec": "Raw 6061-T6 (preserves H7 pockets & direct thermal-bridge pad to j6_motor_sleeve)",
        "cmm_checkpoint": "CMM-05: Mated pair 3x Ø9 H7 F684ZZ pockets in j6_gear_base rear wall + 3x opposing grip_body_rear seats (verify S4B-1 wrist_flange relief & S4B-2 hybrid 2x MR74ZZ Ø6.985 +/-0.010 x 2.50 mm POM press-fit [Z=0, 13.6] + 1x Ø9 H7 F684ZZ [Z=28.0] before cutting), shaft center-to-center pitch & coaxiality +/-0.025 mm, 3.60 mm rear wall flatness <= 0.03 mm",
    },
    "wrist.grip_body_rear": {
        "iso_fit_callout": "G6 PRE-MACHINING ACTION S4B-2 (hybrid 4x F684ZZ + 2x MR74ZZ total across J6 gearbox): mill 2x blind stepped Ø6.985 +/-0.010 x 2.50 +0.05/-0.00 mm light Delrin/POM press-fit pockets at Z = 0.0 & 13.6 mm for catalog shielded MR74ZZ (Ø4xØ7x2.50 mm; 8.04x / 4.28x static FoS @ 10.7 N/jaw; 0.70 / 1.00 mm integral +X POM shoulders, Ø5.20 mm clearance bore leaving 0.50 mm blind wall behind bore / 0.60 mm behind extended X=75.70 mm transfer shaft) + 1x Ø9.000 +0.015/-0.000 mm (H7) stepped bore at Z = 28.0 mm for +X-flanged F684ZZ (0.50 mm integral -X POM step, C0r~225 N -> 2.77x static FoS vs 81.22 N cantilevered bevel reaction, flange inside open bevel_cap cavity +2.65 mm clear); 2x Ø3.000 +0.010/-0.000 mm (H7) ISO 2338 dowel holes; T-slot rack track depth 6.25 +/-0.03 mm (0.19-0.31 mm WC axial clearance); built-in 0.60/69.60 mm end stops",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "As-machined DuPont Delrin 150 homopolymer (stress-relieved, zero coolant crazing)",
        "cmm_checkpoint": "CMM-06: S4B-2 hybrid opposing seats (2x MR74ZZ Ø6.985 +/-0.010 x 2.50 mm blind POM press-fit @ Z=0, 13.6 + 1x Ø9 H7 F684ZZ w/ 0.50 mm -X step @ Z=28.0) & 2x Ø3 H7 dowel alignment, T-slot pocket depth 6.25 +/-0.03 mm, 3.60 mm roof thickness",
    },
    "wrist.grip_body_front": {
        "iso_fit_callout": "2x Ø3.000 +0.010/-0.000 mm (H7) ISO 2338 dowel holes; 3.40 +/-0.10 mm ISO 13857 front slots; standalone thickness 14.25 +/-0.05 mm (14.30 mm nominal / 14.22..14.38 mm WC flush-bolted distance from front face to 14T pinion at X=83.50 mm = 7.11x ISO 13857 Table 4 2.0 mm min)",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "As-machined DuPont Delrin 150 homopolymer (stress-relieved, flush POM-to-POM split at X=83.55 mm)",
        "cmm_checkpoint": "CMM-07: ISO 13857 slot height 3.40 +/-0.10 mm, standalone plate thickness 14.25 +/-0.05 mm (14.30 mm nominal flush-bolted distance to 14T pinion), flush split mating flatness <= 0.05 mm",
    },
    "wrist.j6_motor_sleeve": {
        "iso_fit_callout": "Ø20.30 +/-0.05 mm motor thermal-grease bore (0.15 mm radial gap on Ø20.0 mm motor); 1.70 mm wall + 1.50 mm bulkhead; symmetric +/-X M2 bolt ears",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "MIL-A-8625 Type III Hard Anodize (25-50 um) exterior; mask 0.40 mm thermal-bridge contact pad to j6_gear_base",
        "cmm_checkpoint": "CMM-08: Ø20.30 +/-0.05 mm bore, 1.50 mm bulkhead thickness, thermal-bridge lap step flatness <= 0.05 mm",
    },
    "wrist.rack_r": {
        "iso_fit_callout": "m=0.8 spur rack tooth pitch +/-0.025 mm; post-Type-III-hard-anodize axial width 6.00 +/-0.03 mm (finish-grind 5.975 +/-0.020 mm pre-anodize for 0.0125 mm/side buildup); 9.5x4.0 mm Z-lap +/-0.05 mm w/ 2x Ø2.20 +/-0.05 mm M2 clearance holes, ASME Y14.5 cylindrical TP Ø0.05 mm (0.025 mm radial zone) at X=101.50, 106.00 mm",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Type III Hard Anodize (12.5 um/side controlled buildup to 6.00 +/-0.03 mm final width) or raw w/ PTFE dry film",
        "cmm_checkpoint": "CMM-09: m=0.8 pitch error <= 0.025 mm over 49.0 mm span, post-anodize axial width 6.00 +/-0.03 mm, Z-lap step +/-0.05 mm, 2x Ø2.20 +/-0.05 mm clearance bores TP Ø0.05 mm at X=101.50, 106.00 mm",
    },
    "wrist.rack_l": {
        "iso_fit_callout": "m=0.8 spur rack tooth pitch +/-0.025 mm; post-Type-III-hard-anodize axial width 6.00 +/-0.03 mm (finish-grind 5.975 +/-0.020 mm pre-anodize for 0.0125 mm/side buildup); 9.5x4.0 mm Z-lap +/-0.05 mm w/ 2x Ø2.20 +/-0.05 mm M2 clearance holes, ASME Y14.5 cylindrical TP Ø0.05 mm (0.025 mm radial zone) at X=101.50, 106.00 mm",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Type III Hard Anodize (12.5 um/side controlled buildup to 6.00 +/-0.03 mm final width) or raw w/ PTFE dry film",
        "cmm_checkpoint": "CMM-09: m=0.8 pitch error <= 0.025 mm over 49.0 mm span, post-anodize axial width 6.00 +/-0.03 mm, Z-lap step +/-0.05 mm, 2x Ø2.20 +/-0.05 mm clearance bores TP Ø0.05 mm at X=101.50, 106.00 mm",
    },
    "wrist.blade_r": {
        "iso_fit_callout": "4.0x14.0 mm jaw blade; 9.5x4.0 mm interlocking Z-lap +/-0.05 mm w/ 2x M2x0.4 tapped holes (Ø1.60 mm pilot), ASME Y14.5 cylindrical TP Ø0.05 mm (0.025 mm radial zone) at X=101.50, 106.00 mm; X=108.7 mm shear shoulder; >= R1.5 mm jaw-neck fillets",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Type II matte dark anodize (deburred edges)",
        "cmm_checkpoint": "CMM-10: Z-lap fit & 2x M2x0.4 tapped holes TP Ø0.05 mm at X=101.50, 106.00 mm to rack_r / rack_l, jaw-neck fillet >= R1.5 mm, pad mounting face parallelism <= 0.05 mm",
    },
    "wrist.blade_l": {
        "iso_fit_callout": "4.0x14.0 mm jaw blade; 9.5x4.0 mm interlocking Z-lap +/-0.05 mm w/ 2x M2x0.4 tapped holes (Ø1.60 mm pilot), ASME Y14.5 cylindrical TP Ø0.05 mm (0.025 mm radial zone) at X=101.50, 106.00 mm; X=108.7 mm shear shoulder; >= R1.5 mm jaw-neck fillets",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Type II matte dark anodize (deburred edges)",
        "cmm_checkpoint": "CMM-10: Z-lap fit & 2x M2x0.4 tapped holes TP Ø0.05 mm at X=101.50, 106.00 mm to rack_r / rack_l, jaw-neck fillet >= R1.5 mm, pad mounting face parallelism <= 0.05 mm",
    },
    "wrist.wrist_flange": {
        "iso_fit_callout": "ISO 2768-mK (+/-0.10 mm); 4x M3x10 bolt pattern to j6_gear_base; G6 PRE-MACHINING ACTION S4B-1: add 2x Ø11.50 +/-0.10 x 1.25 +/-0.05 mm relief counterbores on +X mating face at Z = 0.0 (closed circular pocket) & Z = 13.6 mm (intentional clean open-rim C-relief breaking R=19.00 mm OD by 0.35-0.40 mm to avoid fragile CNC burr lip; 3.15 mm remaining solid web) to clear flush-bolted F684ZZ 1.00 mm flanges",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "MIL-A-8625 Type II matte anodize (mask +X j6_gear_base datum face)",
        "cmm_checkpoint": "Standard FAI + verify S4B-1 2x Ø11.50 x 1.25 mm F684ZZ flange relief counterbores (incl. clean deburred open-rim C-relief at Z=13.6) prior to cutting",
    },
    "upper.j3_elbow_belt_guard": {
        "iso_fit_callout": "+/-0.20 mm PC-ABS general; G6 PRE-FABRICATION ACTION S3: MANDATORY pre-G6 CAD revision (fix dome_study.py:210 b_bot=-pi/2-phi_bot, shift nominal u_idler_z 17.10 -> 20.93 mm, raise stadium span to z_stad = 18.60..24.80 mm [z_axle_limit = 25.10 mm] & brk_cut_z >= 29.80 mm; paired w/ fore.f_shell_hi/lo proximal trim f_sh_x0: 50.5 -> 54.0 mm) before printing/molding so WC short-belt + long-CD (z_i = 24.328 mm) + +/-0.20 mm PC-ABS tol stays >= +0.572 mm axle-slot clear & >= +0.272 mm top-boss clear",
        "surface_finish_ra_um": 3.2,
        "finish_spec": "UL 94 V-0 PC-ABS matte charcoal; clean support removal on 2-piece clamshell split seams",
        "cmm_checkpoint": "Dry-fit check verifying S3 mandatory z_stad = 18.60..24.80 mm stadium blister & brk_cut_z >= 29.80 mm across full 5.80 mm idler travel (z_i = 18.60..24.40 mm) & q3=-115 deg clearance to trimmed fore.f_shell_hi",
    },
    "fore.f_shell_hi": {
        "iso_fit_callout": "+/-0.20 mm PC-ABS general; G6 PRE-FABRICATION ACTION S3: MANDATORY +3.5 mm proximal trim (f_sh_x0: 50.5 -> 54.0 mm, span X = 54.0..149.0 mm, keeping R_out=33.0..32.5 / R_in=30.5..30.0 & vx=96,118,140 mm top vents) eliminating the 95.39 mm3 q3=-115 deg clash against raised S3 j3_elbow_belt_guard with +0.7563 mm 3D clearance (> 0.40 mm dual PC-ABS tol) while covering 100% of f_cross_tie (X = 54.0..70.0 mm)",
        "surface_finish_ra_um": 3.2,
        "finish_spec": "UL 94 V-0 PC-ABS matte charcoal; clean support removal on clamshell split seam",
        "cmm_checkpoint": "Dry-fit check confirming S3 proximal edge at X = 54.0 mm clears raised j3_elbow_belt_guard at q3 = -115 deg by >= +0.35 mm after dual PC-ABS tolerances & covers f_cross_tie",
    },
    "fore.f_shell_lo": {
        "iso_fit_callout": "+/-0.20 mm PC-ABS general; G6 PRE-FABRICATION ACTION S3 (symmetric clamshell match): trim proximal edge symmetrically with fore.f_shell_hi (f_sh_x0: 50.5 -> 54.0 mm, span X = 54.0..149.0 mm) eliminating the 3.5 mm proximal clamshell overhang step while retaining 100% f_cross_tie (X = 54.0..70.0 mm) coverage & zero internal forearm interference",
        "surface_finish_ra_um": 3.2,
        "finish_spec": "UL 94 V-0 PC-ABS matte charcoal; clean support removal on clamshell split seam",
        "cmm_checkpoint": "Dry-fit check confirming flush proximal clamshell alignment with trimmed fore.f_shell_hi at X = 54.0 mm & zero internal interference",
    },
    "upper.u_cross_tie": {
        "iso_fit_callout": "2x Ø3.000 H7 dowel holes + 4x M4 tapped ends; 38.60 +/-0.05 mm spine-to-spine width",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Raw deburred 6061-T6 (or Type II clear anodize masking Ø3 H7)",
        "cmm_checkpoint": "CMM-11: Spine-to-spine width 38.60 +/-0.05 mm (u_cross_tie) / 47.60 +/-0.05 mm (f_cross_tie) & end perpendicularity <= 0.03 mm",
    },
    "fore.f_cross_tie": {
        "iso_fit_callout": "2x Ø3.000 H7 dowel holes + 4x M3 tapped ends; 47.60 +/-0.05 mm spine-to-spine width (C-Rev2.11 NEW part)",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Raw deburred 6061-T6 (or Type II clear anodize masking Ø3 H7)",
        "cmm_checkpoint": "CMM-11: Spine-to-spine width 38.60 +/-0.05 mm (u_cross_tie) / 47.60 +/-0.05 mm (f_cross_tie) & end perpendicularity <= 0.03 mm",
    },
    "fore.j4_thermal_saddle": {
        "iso_fit_callout": "Split pinch bore Ø28.80 +0.10/-0.00 mm (allows ~20% compression of 0.5 mm TIM pad on Ø28.0 mm j4_motor; confirm final bore to selected TIM datasheet at G6 drawing release); 47.60 +/-0.05 mm spine mounting span",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Raw un-anodized 6061-T6 (maximum thermal conduction to f_spine_pos/neg)",
        "cmm_checkpoint": "CMM-12: Ø28.80 mm split TIM-bore concentricity & 47.60 +/-0.05 mm flange parallelism",
    },
    "base.j1_cradle": {
        "iso_fit_callout": "ISO 2768-mK (+/-0.10 mm); single-piece 54.0 mm-long half-saddle Ø30.5 mm nominal motor cradle bore (GM8724; Ø30.9 mm STEP clearance bore; passive thermal conduction into base_plate)",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Raw deburred 6061-T6 (un-anodized half-saddle for J1 GM8724 motor conduction)",
        "cmm_checkpoint": "Standard caliper/bore-gauge FAI check",
    },
    "base.j1_vert_brg_tower": {
        "iso_fit_callout": "ISO 2768-mK (+/-0.10 mm); vertical bearing/bushing journal bore concentric to Ø9.0 mm steel j1_vert_shaft",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Raw deburred 6061-T6 (or Type II clear anodize masking shaft bore)",
        "cmm_checkpoint": "Standard bore-gauge & base-squareness FAI check",
    },
    "turret.fan_shroud": {
        "iso_fit_callout": "ISO 2768-mK (+/-0.10 mm); rectangular 40x40x10 mm axial fan mounting pocket + 0.30 mm gasket seat to dome_neg_x",
        "surface_finish_ra_um": 1.6,
        "finish_spec": "Type II matte anodize exterior (or raw deburred internal plenum shroud)",
        "cmm_checkpoint": "Standard caliper & 40x40 mm fan dry-fit check",
    },
}

RAW_THERMAL_CLAMPS = {
    "turret.cradle_j2", "turret.strap_j2", "turret.cradle_j3", "turret.strap_j3",
}

# Canonical 8 high-BTF sheet/shell migration parts matching cad/tx101_concept_c_rev211_bom_manifest.py
CANONICAL_HIGH_BTF_SHELL_PARTS: frozenset[str] = frozenset({
    "base.base_shell",
    "turret.dome_pos_x",
    "turret.dome_neg_x",
    "turret.dome_lid_pos",
    "turret.dome_lid_neg",
    "turret.port_cover_j2",
    "turret.port_cover_j3",
    "upper.u_spine_neg",
})

MATERIAL_CERTS: dict[str, dict[str, str]] = {
    "6061-T6 Aluminum": {
        "standard": "AMS 4027 / ASTM B209 (plate/bar) — USMCA / domestic mill test report (MTR) required",
        "general_tolerance": "ISO 2768-mK (+/-0.10 mm CNC general; +/-0.13 mm fiber-laser plate profile)",
        "default_finish": "MIL-A-8625 Type II matte anodize on exterior shells/links; raw deburred on internal thermal saddles & flat laser plates; mask all H7/js6 bores",
    },
    "Acetal / Delrin POM": {
        "standard": "ASTM D6778 Homopolymer (DuPont Delrin 150 or equivalent; NO copolymer substitution on rack tracks)",
        "general_tolerance": "ISO 2768-m (+/-0.08 mm general; +/-0.03 mm T-slot guidance; H7 on Ø3 mm dowel bores)",
        "default_finish": "As-machined Ra <= 1.6 um from stress-relieved billet; dry-air or water-miscible coolant only (no stress-cracking solvents)",
    },
    "PC-ABS (FR)": {
        "standard": "UL 94 V-0 flame-retardant PC-ABS (SLA/SLS/MJF/FDM prototype; injection mold at volume)",
        "general_tolerance": "+/-0.20 mm general; verify 0.0000 mm3 clash clearance on j3_elbow_belt_guard (pre-G6 mandatory z_stad = 18.60..24.80 mm stadium blister & brk_cut_z >= 29.80 mm)",
        "default_finish": "Vapor-smoothed or fine bead-blasted matte charcoal; clean support removal on clamshell split seams",
    },
    "FR4/G11 + Silicone": {
        "standard": "NEMA G11/FR4 carrier + foil strain-gauge bridge + Shore-A molded silicone elastomer (LPS28DFW strictly lab-only)",
        "general_tolerance": "+/-0.10 mm footprint (40.0 x 13.0 x 2.35 mm); dead-weight calibrated per G11",
        "default_finish": "Bonded zero-delamination elastomer contact face; clean solder-mask strain-gauge relief",
    },
}


def _live_occt_bboxes() -> dict[str, list[float]]:
    """Build Concept C-Rev2.11 live in OpenCASCADE and return exact bbox_mm per subassembly.part."""
    prev_l1, prev_l2 = CAD.L1_MM, CAD.L2_MM
    try:
        CAD.L1_MM, CAD.L2_MM = 161.3, 182.0
        groups = {
            "base": CAD._build_base_stationary(),
            "turret": CAD._build_turret_dome(),
            "upper": CAD._build_upper_arm_local(),
            "fore": CAD._build_forearm_local(),
            "wrist": CAD._build_wrist_gripper_local(),
        }
    finally:
        CAD.L1_MM, CAD.L2_MM = prev_l1, prev_l2

    out: dict[str, list[float]] = {}
    for sub_name, parts_dict in groups.items():
        for pname, solid in parts_dict.items():
            bb = solid.bounding_box()
            out[f"{sub_name}.{pname}"] = [
                round(float(bb.max.X - bb.min.X), 2),
                round(float(bb.max.Y - bb.min.Y), 2),
                round(float(bb.max.Z - bb.min.Z), 2),
            ]
    return out


def _stock_envelope(process: str, bbox_mm: list[float]) -> dict[str, Any]:
    dx, dy, dz = bbox_mm
    if process in ("3-Axis CNC 6061-T6", "3-Axis CNC Delrin/POM"):
        add = 2.0 * CNC_STOCK_ALLOWANCE_MM_PER_SIDE
        sx, sy, sz = round(dx + add, 2), round(dy + add, 2), round(dz + add, 2)
        return {
            "stock_form": "Rectangular billet / bar (+3.0 mm allowance per side)",
            "stock_mm": [sx, sy, sz],
            "stock_volume_cm3": round((sx * sy * sz) / 1000.0, 2),
        }
    if process == "Laser-Cut 6061-T6 Plate":
        dims = sorted([dx, dy, dz])
        gauge = dims[0]
        bx = round(dims[2] + 2.0 * LASER_KERF_BORDER_MM_PER_SIDE, 2)
        by = round(dims[1] + 2.0 * LASER_KERF_BORDER_MM_PER_SIDE, 2)
        return {
            "stock_form": f"Flat 6061-T6 sheet gauge {gauge:.1f} mm (+5.0 mm kerf/border per side)",
            "stock_mm": [bx, by, round(gauge, 2)],
            "stock_volume_cm3": round((bx * by * gauge) / 1000.0, 2),
        }
    if process == "PC-ABS Print / Mold":
        return {
            "stock_form": "Additive build envelope (SLS/MJF/SLA/FDM UL 94 V-0 PC-ABS)",
            "stock_mm": [dx, dy, dz],
            "stock_volume_cm3": round((dx * dy * dz) / 1000.0, 2),
        }
    return {
        "stock_form": "Custom G11/FR4 + molded silicone pad assembly",
        "stock_mm": [dx, dy, dz],
        "stock_volume_cm3": round((dx * dy * dz) / 1000.0, 2),
    }


def build_rfq_pack() -> dict[str, Any]:
    sched = json.loads(SCHED_JSON.read_text(encoding="utf-8"))
    live_bboxes = _live_occt_bboxes()

    cnc_audit = sched["cnc_billet_dfm_audit"]
    high_waste_set = set(CANONICAL_HIGH_BTF_SHELL_PARTS)

    rfq_parts: list[dict[str, Any]] = []
    cots_accounted = 0
    max_bbox_drift_mm = 0.0
    bucket_counts: dict[str, int] = defaultdict(int)
    bucket_mass_g: dict[str, float] = defaultdict(float)

    for p in sched["parts"]:
        key = f"{p['subassembly']}.{p['part']}"
        assert key in live_bboxes, f"Missing live OCCT solid: {key}"
        live_bb = live_bboxes[key]
        sched_bb = p["bbox_mm"]
        drift = max(abs(a - b) for a, b in zip(live_bb, sched_bb))
        max_bbox_drift_mm = max(max_bbox_drift_mm, drift)

        if p["process"].startswith("COTS"):
            cots_accounted += 1
            continue

        stock = _stock_envelope(p["process"], live_bb)
        spec = CRITICAL_FIT_SPECS.get(key)
        is_high_btf = key in high_waste_set

        if spec is not None:
            iso_fit = spec["iso_fit_callout"]
            ra_um = spec["surface_finish_ra_um"]
            finish = spec["finish_spec"]
            cmm = spec["cmm_checkpoint"]
        elif key in RAW_THERMAL_CLAMPS:
            iso_fit = "ISO 2768-mK (+/-0.10 mm); split motor-clamp bore +0.10/-0.00 mm"
            ra_um = 1.6
            finish = "Raw deburred 6061-T6 (un-anodized bore for motor thermal conduction)"
            cmm = "Standard caliper/bore-gauge FAI check"
        elif p["process"] == "Laser-Cut 6061-T6 Plate":
            iso_fit = "Fiber-laser profile +/-0.13 mm; flatness <= 0.30 mm/100 mm; 0.0000% DXF area parity"
            ra_um = 3.2
            finish = "Raw deburred 6061-T6 plate (tumbled/hand-deburred; Type II anodize optional)"
            cmm = "DXF 1:1 profile overlay + hole-center pitch check (+/-0.13 mm)"
        elif p["process"] == "PC-ABS Print / Mold":
            iso_fit = "+/-0.20 mm general; confirm zero rub on guard/clamshell split seams"
            ra_um = 3.2
            finish = "UL 94 V-0 PC-ABS matte charcoal; clean support removal"
            cmm = "Dry-fit assembly check on CAD datum bosses (check mandatory pre-G6 z_stad = 18.60..24.80 mm stadium blister on elbow guard)"
        elif p["process"] == "Custom G11-FTO Tactile Pad":
            iso_fit = "+/-0.10 mm (40.0 x 13.0 x 2.35 mm); G11-FTO strain-gauge default (LPS28DFW lab-only)"
            ra_um = 3.2
            finish = "Zero-delamination molded Shore-A silicone pad on FR4/G11 carrier"
            cmm = "Dead-weight calibration & zero-crush egg <= 2.5 N/jaw per G11 test card"
        else:
            iso_fit = "ISO 2768-mK (+/-0.10 mm general CNC)"
            ra_um = 1.6
            finish = "MIL-A-8625 Type II matte anodize (mask mating dowel/datum faces)"
            cmm = "Standard FAI dimensional check against STEP solid"

        btf_note = (
            "HIGH_BTF_MIGRATION_CANDIDATE (Qty 1 CNC prototype; migrate to rolled/spun sheet or laser-plate+collar at volume)"
            if is_high_btf
            else "STANDARD"
        )

        bucket_counts[p["process"]] += 1
        bucket_mass_g[p["process"]] += float(p["mass_g"])

        rfq_parts.append(
            {
                "part_id": key,
                "subassembly": p["subassembly"],
                "part": p["part"],
                "process": p["process"],
                "material": p["material"],
                "delta_vs_c_rev210": p["delta_vs_c_rev210"],
                "part_bbox_mm": live_bb,
                "part_volume_cm3": p["volume_cm3"],
                "part_mass_g": p["mass_g"],
                "stock_form": stock["stock_form"],
                "stock_envelope_mm": stock["stock_mm"],
                "stock_volume_cm3": stock["stock_volume_cm3"],
                "iso_fit_callout": iso_fit,
                "surface_finish_ra_um": ra_um,
                "finish_spec": finish,
                "cmm_checkpoint": cmm,
                "btf_flag": btf_note,
            }
        )

    cmm_checkpoints = [
        {"id": "CMM-01", "part_id": "base.brg_housing", "spec": CRITICAL_FIT_SPECS["base.brg_housing"]["cmm_checkpoint"]},
        {"id": "CMM-02", "part_id": "turret.spindle", "spec": CRITICAL_FIT_SPECS["turret.spindle"]["cmm_checkpoint"]},
        {"id": "CMM-03", "part_id": "upper.u_spine_neg", "spec": CRITICAL_FIT_SPECS["upper.u_spine_neg"]["cmm_checkpoint"]},
        {"id": "CMM-04", "part_id": "upper.j3_coax_sleeve", "spec": CRITICAL_FIT_SPECS["upper.j3_coax_sleeve"]["cmm_checkpoint"]},
        {"id": "CMM-05", "part_id": "wrist.j6_gear_base / wrist.grip_body_rear", "spec": CRITICAL_FIT_SPECS["wrist.j6_gear_base"]["cmm_checkpoint"]},
        {"id": "CMM-06", "part_id": "wrist.grip_body_rear", "spec": CRITICAL_FIT_SPECS["wrist.grip_body_rear"]["cmm_checkpoint"]},
        {"id": "CMM-07", "part_id": "wrist.grip_body_front", "spec": CRITICAL_FIT_SPECS["wrist.grip_body_front"]["cmm_checkpoint"]},
        {"id": "CMM-08", "part_id": "wrist.j6_motor_sleeve", "spec": CRITICAL_FIT_SPECS["wrist.j6_motor_sleeve"]["cmm_checkpoint"]},
        {"id": "CMM-09", "part_id": "wrist.rack_r / wrist.rack_l", "spec": CRITICAL_FIT_SPECS["wrist.rack_r"]["cmm_checkpoint"]},
        {"id": "CMM-10", "part_id": "wrist.blade_r / wrist.blade_l", "spec": CRITICAL_FIT_SPECS["wrist.blade_r"]["cmm_checkpoint"]},
        {"id": "CMM-11", "part_id": "upper.u_cross_tie / fore.f_cross_tie", "spec": CRITICAL_FIT_SPECS["fore.f_cross_tie"]["cmm_checkpoint"]},
        {"id": "CMM-12", "part_id": "fore.j4_thermal_saddle", "spec": CRITICAL_FIT_SPECS["fore.j4_thermal_saddle"]["cmm_checkpoint"]},
    ]

    pack: dict[str, Any] = {
        "schema": "tx101_stage2_rfq_tolerance_pack_v1",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "zero_fabricated_quotes": True,
        "zero_supplier_outreach_executed": True,
        "stage1_founder_hold_zero_spend": True,
        "zero_binary_blobs_in_git": True,
        "live_occt_max_bbox_drift_mm": round(max_bbox_drift_mm, 4),
        "total_cad_solids_accounted": len(rfq_parts) + cots_accounted,
        "custom_fabricated_part_count": len(rfq_parts),
        "cots_part_count_excluded_from_shop_rfq": cots_accounted,
        "high_btf_shell_part_count": len(high_waste_set),
        "high_btf_shell_parts": sorted(high_waste_set),
        "summary_by_rfq_bucket": {
            k: {"count": bucket_counts[k], "part_mass_g": round(bucket_mass_g[k], 2)}
            for k in sorted(bucket_counts)
        },
        "material_certifications": MATERIAL_CERTS,
        "cmm_first_article_checkpoints": cmm_checkpoints,
        "rfq_parts": rfq_parts,
    }
    return pack


def verify_rfq_invariants(pack: dict[str, Any]) -> dict[str, Any]:
    sched = json.loads(SCHED_JSON.read_text(encoding="utf-8"))
    parts = pack["rfq_parts"]
    by_id = {p["part_id"]: p for p in parts}

    cnc_parts = [p for p in parts if p["process"] in ("3-Axis CNC 6061-T6", "3-Axis CNC Delrin/POM")]
    laser_parts = [p for p in parts if p["process"] == "Laser-Cut 6061-T6 Plate"]
    print_parts = [p for p in parts if p["process"] == "PC-ABS Print / Mold"]
    pad_parts = [p for p in parts if p["process"] == "Custom G11-FTO Tactile Pad"]

    cnc_stock_ok = all(
        all(s >= b + 5.99 for s, b in zip(p["stock_envelope_mm"], p["part_bbox_mm"]))
        for p in cnc_parts
    )
    laser_stock_ok = all(
        sorted(p["stock_envelope_mm"])[0] == sorted(p["part_bbox_mm"])[0]
        and sorted(p["stock_envelope_mm"])[1] >= sorted(p["part_bbox_mm"])[1] + 9.99
        and sorted(p["stock_envelope_mm"])[2] >= sorted(p["part_bbox_mm"])[2] + 9.99
        for p in laser_parts
    )
    h7_js6_required = (
        ("base.brg_housing", "H7"),
        ("turret.spindle", "js6"),
        ("upper.u_spine_neg", "H7"),
        ("upper.j3_coax_sleeve", "js6"),
        ("wrist.j6_gear_base", "H7"),
        ("wrist.grip_body_rear", "H7"),
    )
    h7_js6_ok = all(
        pid in by_id and fit_tok in by_id[pid]["iso_fit_callout"]
        for pid, fit_tok in h7_js6_required
    )
    waste_by_fq = {p["part_fq"]: float(p["waste_cm3"]) for p in sched["cnc_billet_dfm_audit"]["parts_by_waste"]}
    proc_by_fq = {p["part_fq"]: p["recommended_q100_process"] for p in sched["cnc_billet_dfm_audit"]["parts_by_waste"]}
    high_btf_flagged = [p["part_id"] for p in parts if p["btf_flag"].startswith("HIGH_BTF")]
    high_btf_waste_sum = sum(waste_by_fq.get(pid, 0.0) for pid in high_btf_flagged)
    json_str = json.dumps(pack)

    checks = {
        "zero_silent_omissions_99_of_99": (
            pack["total_cad_solids_accounted"] == 99
            and pack["custom_fabricated_part_count"] == 55
            and pack["cots_part_count_excluded_from_shop_rfq"] == 44
        ),
        "exact_process_bucket_counts": (
            len(cnc_parts) == 34 and len(laser_parts) == 9 and len(print_parts) == 10 and len(pad_parts) == 2
        ),
        "live_occt_bbox_zero_drift": pack["live_occt_max_bbox_drift_mm"] <= 0.01,
        "cnc_stock_envelopes_exceed_part_bbox": cnc_stock_ok and len(cnc_parts) == 34,
        "laser_stock_envelopes_exact_gauge_and_kerf": laser_stock_ok and len(laser_parts) == 9,
        "all_6_critical_h7_js6_bearing_parts_polarity_ok": h7_js6_ok,
        "high_btf_8_shells_match_schedule_and_waste_sum": (
            set(high_btf_flagged) == set(CANONICAL_HIGH_BTF_SHELL_PARTS)
            and len(high_btf_flagged) == sched["cnc_billet_dfm_audit"]["high_waste_migration_part_count"] == 8
            and abs(high_btf_waste_sum - float(sched["cnc_billet_dfm_audit"]["high_waste_migration_cm3"])) <= 0.05
            and all("Lathe" not in proc_by_fq.get(pid, "") for pid in high_btf_flagged)
        ),
        "rack_clearance_and_blade_tapped_polarity_ok": (
            "Ø2.20 +/-0.05 mm M2 clearance" in by_id["wrist.rack_r"]["iso_fit_callout"]
            and "Ø2.20 +/-0.05 mm M2 clearance" in by_id["wrist.rack_l"]["iso_fit_callout"]
            and "6.00 +/-0.03 mm" in by_id["wrist.rack_r"]["iso_fit_callout"]
            and "TP Ø0.05 mm" in by_id["wrist.rack_r"]["iso_fit_callout"]
            and "M2x0.4 tapped" in by_id["wrist.blade_r"]["iso_fit_callout"]
            and "M2x0.4 tapped" in by_id["wrist.blade_l"]["iso_fit_callout"]
            and "TP Ø0.05 mm" in by_id["wrist.blade_r"]["iso_fit_callout"]
        ),
        "cmm_12_checkpoints_present": len(pack["cmm_first_article_checkpoints"]) == 12,
        "honesty_and_zero_quote_fences": (
            pack["status"] == "SIM_SCREENING_ONLY"
            and pack["open_gates"] == "G2-G15 OPEN"
            and pack["stage2_full_metal_ready"] is False
            and pack["zero_fabricated_quotes"] is True
            and pack["zero_supplier_outreach_executed"] is True
            and pack["stage1_founder_hold_zero_spend"] is True
            and "$" not in json_str
        ),
    }
    passed = sum(1 for v in checks.values() if v)
    return {
        "passed": passed == len(checks),
        "checks_passed": passed,
        "checks_total": len(checks),
        "checks": checks,
    }


def render_markdown(pack: dict[str, Any], inv: dict[str, Any]) -> str:
    lines = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` — First-Article Machining & RFQ Tolerance Pack",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)*",
        "> **Zero-Quote & Zero-Outreach Fence:** **Zero fabricated machine-shop or vendor quotes** (zero currency figures) and **zero supplier outreach executed**. All STEP/STL/DXF deliverables are generated on demand outside git (`0` binary blobs in repo).",
        f"> **Live OpenCASCADE Parity:** `{pack['total_cad_solids_accounted']}/99` unique solids accounted (`{pack['custom_fabricated_part_count']}` custom-fabricated shop RFQ parts + `{pack['cots_part_count_excluded_from_shop_rfq']}` pure COTS = `99/99`; note that the `2` custom `G11-FTO` tactile pads `wrist.pad_l/r` appear both here and in [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md)'s `46` modeled COTS+tactile list; max live OCCT bbox drift `{pack['live_occt_max_bbox_drift_mm']:.4f} mm`; `{inv['checks_passed']}/{inv['checks_total']}` automated invariants PASS).",
        "",
        "---",
        "",
        "## 1. RFQ Lot Summary by Fabrication Process (`55` Custom Parts)",
        "",
        "| Fabrication Bucket | Part Count | Net Finished Mass (g) | On-Demand CAD Deliverable (Outside Git) |",
        "| :--- | :---: | :---: | :--- |",
    ]
    deliverable_map = {
        "3-Axis CNC 6061-T6": "Individual `.step` solids via `cad/export_concept_c_rev2_release_pack.py --variant c_rev211 --with-step`",
        "3-Axis CNC Delrin/POM": "Individual `.step` solids (`grip_body_rear`, `grip_body_front`) via `--with-step`",
        "Laser-Cut 6061-T6 Plate": "`9/9` flat-plate + `4/4` nested gauge DXFs via `cad/tx101_concept_c_rev211_laser_dxfs.py`",
        "PC-ABS Print / Mold": "Individual `.stl` / `.step` solids via `cad/export_concept_c_rev2_release_pack.py --with-parts`",
        "Custom G11-FTO Tactile Pad": "FR4/G11 + foil strain-gauge pad build spec (`G11-FTO` default; `LPS28DFW` strictly lab-only)",
    }
    for bucket, stats in pack["summary_by_rfq_bucket"].items():
        lines.append(f"| **{bucket}** | `{stats['count']}` | `{stats['part_mass_g']:.2f}` | {deliverable_map.get(bucket, '—')} |")
    total_mass = sum(s["part_mass_g"] for s in pack["summary_by_rfq_bucket"].values())
    lines.append(f"| **TOTAL CUSTOM RFQ PARTS** | **`{pack['custom_fabricated_part_count']}`** | **`{total_mass:.2f}`** | Plus `{pack['cots_part_count_excluded_from_shop_rfq']}` modeled COTS = **`99/99`** zero silent omissions |")
    lines.extend([
        "",
        "> **High-BTF Cost-Down Flag (`8` Shells = `93.6%` of Naive CNC Billet Waste):** "
        + ", ".join(f"`{pid}`" for pid in pack["high_btf_shell_parts"])
        + " — quote as 3-axis CNC for Qty-1 first-article bring-up, then migrate to rolled/spun sheet or laser-plate-with-collar at volume (zero physics change; see [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md) §4–§5).",
        "",
        "---",
        "",
        "## 2. Material Certifications, General Tolerances & Surface Finish Standards",
        "",
        "| Material | Mandatory Certification Standard | General Tolerance Class | Default Finish & Masking Rule |",
        "| :--- | :--- | :--- | :--- |",
    ])
    for mat, spec in pack["material_certifications"].items():
        lines.append(f"| **{mat}** | {spec['standard']} | {spec['general_tolerance']} | {spec['default_finish']} |")

    lines.extend([
        "",
        "---",
        "",
        "## 3. Mandatory First-Article CMM / Inspection Checkpoints (`12` Checks — Feeds Gate `G6`)",
        "",
        "| Checkpoint ID | Part(s) | Mandatory First-Article Verification Criterion |",
        "| :---: | :--- | :--- |",
    ])
    for chk in pack["cmm_first_article_checkpoints"]:
        lines.append(f"| **`{chk['id']}`** | `{chk['part_id']}` | {chk['spec']} |")

    lines.extend([
        "",
        "---",
        "",
        "## 4. Complete `55/55` Custom-Part RFQ Schedule (Live OCCT Stock Envelopes & Callouts)",
        "",
        "> **Machinist Drawing-Precedence Note (STEP B-Rep Clearance Offsets):** Exported `.step` solids intentionally carry `0.1–0.2 mm` radial clash-verification clearance offsets (e.g., `turret.spindle` `49.8 mm` vs `Ø50.000 js6`; `base.brg_housing` `Ø65.2 mm` vs `Ø65 H7`; `upper.u_spine_neg` `Ø32.2 mm` vs `Ø32 H7`). Machine **all `H7`/`js6`/TIM bores and journals strictly to the G6 2D drawing callouts below**, never by scaling STEP mesh clearances.",
        "",
        "| Part (`sub.part`) | Process | Material | Live Part BBox (mm) | Raw Stock Envelope (mm) | `Ra` (µm) | Critical Fit / Tolerance Callout | Finish & BTF Note |",
        "| :--- | :--- | :--- | :---: | :---: | :---: | :--- | :--- |",
    ])
    for p in pack["rfq_parts"]:
        pb = "×".join(f"{x:.1f}" for x in p["part_bbox_mm"])
        sb = "×".join(f"{x:.1f}" for x in p["stock_envelope_mm"])
        btf_tag = " **[HIGH-BTF MIGRATION]**" if p["btf_flag"].startswith("HIGH_BTF") else ""
        lines.append(
            f"| `{p['part_id']}` | {p['process']} | {p['material']} | `{pb}` | `{sb}` | `{p['surface_finish_ra_um']:.1f}` | {p['iso_fit_callout']} | {p['finish_spec']}{btf_tag} |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 5. Related Stage-2 Artifacts",
        "",
        "- Single-hub release index: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)",
        "- `99/99`-part manufacturing schedule & CNC BTF audit: [`docs/concept_c_rev211_manufacturing_schedule.md`](concept_c_rev211_manufacturing_schedule.md)",
        "- `G6` detail-drawing & bench-protocol pack: [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md)",
        "- Physical bench acceptance test cards (`G2–G15`): [`docs/concept_c_rev211_bench_test_cards.md`](concept_c_rev211_bench_test_cards.md)",
        "- Complete COTS & `19`-bin `G6` hardware kitting pack: [`docs/concept_c_rev211_hardware_kit.md`](concept_c_rev211_hardware_kit.md)",
        "",
    ])
    return "\n".join(lines)


def main() -> int:
    pack = build_rfq_pack()
    inv = verify_rfq_invariants(pack)
    if not inv["passed"]:
        print(f"FAIL: RFQ pack invariants failed: {inv}", file=sys.stderr)
        return 1
    OUT_JSON.write_text(json.dumps(pack, indent=2) + "\n", encoding="utf-8")
    md = render_markdown(pack, inv)
    OUT_MD.write_text(md, encoding="utf-8")
    print(
        f"OK: Wrote Concept C-Rev2.11 RFQ pack ({pack['custom_fabricated_part_count']} custom + "
        f"{pack['cots_part_count_excluded_from_shop_rfq']} COTS = {pack['total_cad_solids_accounted']}/99 solids, "
        f"{inv['checks_passed']}/{inv['checks_total']} invariants PASS, max_bbox_drift={pack['live_occt_max_bbox_drift_mm']:.4f} mm) "
        f"-> {OUT_JSON.relative_to(REPO_ROOT)} & {OUT_MD.relative_to(REPO_ROOT)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
