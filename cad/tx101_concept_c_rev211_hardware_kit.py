#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Stage-2 Concept C-Rev2.11 Complete COTS, Belt, Bearing & G6 Fastener Kitting Schedule.

Cross-checks 100% of the 46 modeled COTS / tactile-pad B-Rep solids from
docs/concept_c_rev211_part_schedule.json (zero silent omissions), computes exact
open-belt pitch lengths and ISO 13050 +-0.50 mm short-belt mountability margins
directly from live cad/tx101_concept_c_rev2_dome_study.py constants, and rolls up
every unmodeled G6 assembly fastener, dowel pin, miniature bearing, E-clip, TIM pad,
silicone gasket, and umbilical grommet specified in docs/concept_c_rev26_g6_detail_pack.md.

Zero fabricated distributor prices or vendor quotes.
Status: SIM_SCREENING_ONLY (G2-G15 OPEN; stage2_full_metal_ready = false).
"""
from __future__ import annotations

import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

import tx101_concept_c_rev2_dome_study as CAD  # noqa: E402

SCHEDULE_JSON = REPO_ROOT / "docs" / "concept_c_rev211_part_schedule.json"
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_hardware_kit.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_hardware_kit.md"

ISO_13050_TOL_MM = 0.50


def _open_belt_pitch_mm(center_dist_mm: float, teeth_1: int, teeth_2: int, pitch_mm: float = 3.0) -> float:
    r1 = teeth_1 * pitch_mm / (2.0 * math.pi)
    r2 = teeth_2 * pitch_mm / (2.0 * math.pi)
    dr = abs(r2 - r1)
    phi = math.asin(dr / center_dist_mm)
    return 2.0 * center_dist_mm * math.cos(phi) + math.pi * (r1 + r2) + 2.0 * dr * phi


# Complete 1-to-1 specification map for all 46 modeled COTS / tactile-pad B-Rep solids.
MODELED_COTS_SPECS: dict[str, dict[str, Any]] = {
    # --- A. Motors, Gearboxes & Brakes (10 B-Rep solids) ---
    "base.j1_motor": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "AMETEK Pittman GM8724 brushed DC gearmotor (24 V, Ø30.5×83.4 mm)",
        "coo_gate": "USMCA PA/MX — written factory COO verification OPEN",
    },
    "turret.j2_motor": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "AMETEK Pittman 14203 brushed DC motor (24 V, Ø54.0×94.1 mm, custom >=32 mm rear shaft)",
        "coo_gate": "USMCA PA/MX — custom rear-shaft drawing & COO OPEN",
    },
    "turret.j2_gb": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "PLG52 planetary gearbox mated to Pittman 14203 (Ø52.0×65.5 mm)",
        "coo_gate": "Paired USMCA factory assembly — COO & backlash spec OPEN",
    },
    "turret.j2_brake": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "Ogura / Thomson SWB-01 24 V spring-set rear holding brake (Ø37.0×27.5 mm, 12 V PWM hold)",
        "coo_gate": "SKU / COO & 24 V battery-backed manual release (ISO 10218-1) OPEN",
    },
    "turret.j3_motor": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "AMETEK Pittman 14203 brushed DC motor (24 V, Ø54.0×94.1 mm, custom >=32 mm rear shaft)",
        "coo_gate": "USMCA PA/MX — custom rear-shaft drawing & COO OPEN",
    },
    "turret.j3_gb": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "PLG52 planetary gearbox mated to Pittman 14203 (Ø52.0×65.5 mm)",
        "coo_gate": "Paired USMCA factory assembly — COO & backlash spec OPEN",
    },
    "turret.j3_brake": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "Ogura / Thomson SWB-01 24 V spring-set rear holding brake (Ø37.0×27.5 mm, 12 V PWM hold)",
        "coo_gate": "SKU / COO & 24 V battery-backed manual release (ISO 10218-1) OPEN",
    },
    "fore.j4_motor": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "24 V compact DC planetary gearmotor (Ø28.0×64.0 mm, >=1.13 N·m hot cont. output)",
        "coo_gate": "SKU / COO & unbraked power-loss droop bench check OPEN",
    },
    "wrist.j5_motor": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "24 V compact DC planetary gearmotor (Ø22.0×44.0 mm, >=0.45 N·m hot cont. output)",
        "coo_gate": "SKU / COO verification OPEN",
    },
    "wrist.j6_motor": {
        "bucket": "A. Motors, Gearboxes & Brakes",
        "spec": "24 V compact DC planetary gearmotor (Ø20.0×36 mm body / 43.1 mm OAL, 1.2 W foldback = 10.7 N grip)",
        "coo_gate": "Lock exact winding R & gear ratio proving 1.2 W sustains 10.7 N (G10 soak OPEN)",
    },
    # --- B. Encoders, Thermal Fan & Tactile Pads (7 B-Rep solids) ---
    "turret.j2_enc": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "Same Sky AMT212D-V capacitive modular encoder (motor rear shaft, RS-485)",
        "coo_gate": "SKU / COO verification OPEN",
    },
    "turret.j3_enc": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "Same Sky AMT212D-V capacitive modular encoder (motor rear shaft, RS-485)",
        "coo_gate": "SKU / COO verification OPEN",
    },
    "turret.j2_out_enc": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "Same Sky AMT212D-V output-side encoder on J2 axle (coaxial 2.5 deg slip observer)",
        "coo_gate": "Dual-channel SLS/STO slip-observer bench check (G4/G9 OPEN)",
    },
    "fore.j3_out_enc": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "Same Sky AMT212D-V output-side encoder on J3 elbow axle (coaxial 2.5 deg slip observer)",
        "coo_gate": "Dual-channel SLS/STO slip-observer bench check (G4/G9 OPEN)",
    },
    "turret.cooling_fan": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "40×40×10 mm 24 V DC axial dome cooling fan (40×20 mm high-SP fallback if G5 >30 C amb hot spot)",
        "coo_gate": "G5 dome thermal soak at 34.3 W I^2R screening load OPEN",
    },
    "wrist.pad_r": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "Custom G11-FTO strain-gauge tactile finger pad (40.0×13.0×2.35 mm, FR4/G11 + silicone)",
        "coo_gate": "G11-FTO strain-gauge production default (LPS28DFW strictly lab-only)",
    },
    "wrist.pad_l": {
        "bucket": "B. Encoders, Thermal Fan & Tactile Pads",
        "spec": "Custom G11-FTO strain-gauge tactile finger pad (40.0×13.0×2.35 mm, FR4/G11 + silicone)",
        "coo_gate": "G11-FTO strain-gauge production default (LPS28DFW strictly lab-only)",
    },
    # --- C. Gates GT3 Belts, Timing Pulleys, Gears, Axles & Idlers (26 B-Rep solids) ---
    "turret.j2_base_belt": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Gates PowerGrip GT3 414-3MGT-09 (138T, 9 mm wide, +3.12 mm take-up over 410.88 mm open pitch)",
        "coo_gate": "G2/G3 dynamic tooth-jump & E-stop slam test OPEN",
    },
    "turret.j3_base_belt": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Gates PowerGrip GT3 360-3MGT-09 (120T, 9 mm wide, +1.05 mm take-up over 358.95 mm open pitch)",
        "coo_gate": "G2/G3 dynamic tooth-jump & E-stop slam test OPEN",
    },
    "upper.j3_upper_belt": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Gates PowerGrip GT3 426-3MGT-15 (142T, 15 mm wide, +0.834 mm take-up over 425.17 mm open pitch)",
        "coo_gate": "G2/G3 tooth-jump, E-stop slam & Ø18 mm backside flex fatigue OPEN",
    },
    "turret.j2_pinion": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel GT3-3M 20T flanged motor pinion (for 9 mm belt, Ø19.10 mm pitch)",
        "coo_gate": "Keyed / D-shaft fit to PLG52 output shaft (G6 detail)",
    },
    "turret.j3_pinion": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel GT3-3M 20T flanged motor pinion (for 9 mm belt, Ø19.10 mm pitch)",
        "coo_gate": "Keyed / D-shaft fit to PLG52 output shaft (G6 detail)",
    },
    "upper.j2_pulley_72t": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "6061-T6 GT3-3M 72T flanged timing pulley (for 9 mm belt, Ø68.76 mm pitch)",
        "coo_gate": "Pinned/bolted to u_spine_pos hub (G6 detail)",
    },
    "upper.j3_in_40t": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "6061-T6 GT3-3M 40T flanged timing pulley (for 9 mm belt, Ø38.20 mm pitch)",
        "coo_gate": "Coaxial input on j3_coax_sleeve (G6 detail)",
    },
    "upper.j3_coax_24t": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "6061-T6 GT3-3M 24T flanged timing pulley (for 15 mm belt, Ø22.92 mm pitch)",
        "coo_gate": "Coaxial output on j3_coax_sleeve (G6 detail)",
    },
    "fore.j3_pulley_44t": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "6061-T6 GT3-3M 44T flanged timing pulley (for 15 mm belt, Ø42.02 mm pitch)",
        "coo_gate": "Pinned/keyed to j3_axle & f_spine (G6 detail)",
    },
    "turret.j2_idler": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Turret-deck eccentric backside belt idler assembly (Ø13.0×9.0 mm roller + stanchion)",
        "coo_gate": "±3.0 mm eccentric tensioner slot on turret_deck (G6 detail)",
    },
    "turret.j3_base_idler": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Turret-deck eccentric backside belt idler assembly (Ø13.0×9.0 mm roller + stanchion)",
        "coo_gate": "±3.0 mm eccentric tensioner slot on turret_deck (G6 detail)",
    },
    "upper.j3_elbow_idler": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "C-Rev2.11 Gates-compliant Ø18.0 mm smooth flat backside roller + hardened slotted bracket (5.80 mm G6 M5 slot travel z_i=18.60..24.40 mm under exact b_bot=-pi/2-phi_bot)",
        "coo_gate": "Class 10.9 M5 shoulder bolt / straddle pin; TIR <= 0.05 mm (G2/G6 OPEN)",
    },
    "base.j1_bevel_in": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel 45-deg conjugate miter bevel gear (Ø19.6 mm heel, J1 input)",
        "coo_gate": "COTS stock steel miter pair (G6 shaft keying)",
    },
    "base.j1_bevel_out": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel 45-deg conjugate miter bevel gear (Ø19.6 mm heel, J1 vertical pinion shaft)",
        "coo_gate": "COTS stock steel miter pair (G6 shaft keying)",
    },
    "base.j1_spur_18t": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel m=1.5 18T spur pinion (Ø27.0 mm pitch, 7.0 mm face)",
        "coo_gate": "COTS stock m=1.5 steel spur (C=63.0 mm w/ 66T)",
    },
    "turret.j1_spur_66t": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel m=1.5 66T spur bull gear (Ø99.0 mm pitch, 7.0 mm face, 3.67:1 J1 stage)",
        "coo_gate": "COTS stock m=1.5 steel spur bored/bolted to spindle",
    },
    "fore.j4_bevel_pinion": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel m=1.0 16T conjugate bevel pinion (33.69 deg pitch half-angle)",
        "coo_gate": "COTS stock m=1.0 16T/24T bevel set (1.5:1)",
    },
    "wrist.j4_bevel_crown": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel m=1.0 24T conjugate bevel crown (R_heel=12.00 mm, 1.5:1 J4 stage)",
        "coo_gate": "COTS stock m=1.0 16T/24T bevel set (G6 drum clearance >=0.8 mm)",
    },
    "wrist.j6_bevel_in": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel AGMA m=0.6 16T miter bevel input w/ Ø7.6×3.4 mm COTS hub (b/R_e=30.0%)",
        "coo_gate": "COTS stock m=0.6 16T/16T miter set (3.57 mm MD room verified)",
    },
    "wrist.j6_input_pinion": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel multi-piece keyed Ø4 mm shaft w/ m=0.6 16T bevel_out + m=0.8 16T spur pinion",
        "coo_gate": "Keyed/pinned stock gears + 0.30 mm inner-race thrust washers + 2× F684ZZ (gear_base & +X-flanged Z=28.0 grip_body_rear, 2.77× static FoS @ 10.7 N/jaw)",
    },
    "wrist.j6_transfer_gear": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel m=0.8 20T transfer spur gear on Ø4 mm shaft (pre-G6 extend X=63.00..75.70 mm)",
        "coo_gate": "Keyed/pinned stock gear + 0.30 mm inner-race thrust washers + F684ZZ (gear_base) & pre-G6 S4B-2 MR74ZZ (grip_body_rear)",
    },
    "wrist.j6_rack_pinion": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Steel m=0.8 14T rack-drive spur pinion (x=+0.18 profile shift) on Ø4 mm shaft",
        "coo_gate": "Keyed/pinned stock gear + 0.30 mm inner-race thrust washers + F684ZZ (gear_base) & pre-G6 S4B-2 MR74ZZ (grip_body_rear)",
    },
    "base.j1_vert_shaft": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Precision ground Ø9 mm alloy steel vertical intermediate shaft (8.5 mm exposed + tower journal)",
        "coo_gate": "G6 bushing/bearing journal fit in j1_vert_brg_tower",
    },
    "turret.j2_axle": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Precision ground Ø12×242 mm hardened alloy steel main shoulder axle",
        "coo_gate": "js6 bearing/cheek fit + AMT212D-V output-encoder stub",
    },
    "fore.j3_axle": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Precision ground Ø10×56 mm hardened alloy steel elbow axle",
        "coo_gate": "js6 fit + AMT212D-V output-encoder stub",
    },
    "wrist.j4_axle": {
        "bucket": "C. Belts, Timing Pulleys, Gears, Axles & Idlers",
        "spec": "Precision ground Ø8×56 mm hardened alloy steel wrist pitch axle",
        "coo_gate": "js6 fit + keyed j4_bevel_crown seat",
    },
    # --- D. Modeled Structural Bearings (3 B-Rep solids) ---
    "base.brg_lower": {
        "bucket": "D. Modeled Structural Bearings",
        "spec": "6810-2RS thin-section deep-groove ball bearing (Ø50×Ø65×7.0 mm, lower turret spindle)",
        "coo_gate": "Housing Ø65 H7 / spindle Ø50 js6 (24 mm axial spacing)",
    },
    "base.brg_upper": {
        "bucket": "D. Modeled Structural Bearings",
        "spec": "6810-2RS thin-section deep-groove ball bearing (Ø50×Ø65×7.0 mm, upper turret spindle)",
        "coo_gate": "Housing Ø65 H7 / spindle Ø50 js6 (24 mm axial spacing)",
    },
    "upper.j3_coax_brg_6804": {
        "bucket": "D. Modeled Structural Bearings",
        "spec": "6804-2RS deep-groove ball bearing (Ø20×Ø32×7.0 mm, coaxial J3 elbow hub)",
        "coo_gate": "Centered in 7.2 mm u_spine_neg boss (Ø32 H7 / Ø20 js6)",
    },
}

# Unmodeled G6 Assembly Hardware Kit — directly consolidated from docs/concept_c_rev26_g6_detail_pack.md §1 & §3.
UNMODELED_G6_HARDWARE: list[dict[str, Any]] = [
    # --- Fasteners ---
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M6×20 Class 10.9 SHCS + hardened washer",
        "subassembly": "base",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "4× base_plate clamp ears to rigid bench (mandatory for powered ops)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M5 Class 10.9 precision shoulder bolt (w/ locknut or straddle pin option)",
        "subassembly": "upper",
        "qty_per_arm": 1,
        "recommended_bench_spares": 1,
        "joint_location": "C-Rev2.11 Ø18.0 mm smooth flat elbow backside idler axle (32.7 N steady / 121.6 N E-stop nominal 13.34 deg wrap; conservative 20.7 deg upper bounds 50.4 / 187.9 N)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §3",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M4×25 Class 12.9 SHCS",
        "subassembly": "turret",
        "qty_per_arm": 8,
        "recommended_bench_spares": 4,
        "joint_location": "4× per Pittman 14203 split-clamp cradle/strap (cradle_j2/strap_j2 & cradle_j3/strap_j3)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M4×16 Class 12.9 SHCS + nylon-insert locknut",
        "subassembly": "turret",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "2× eccentric tensioner slot bolts per turret-deck base idler (j2_idler, j3_base_idler)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M4×12 Class 12.9 SHCS",
        "subassembly": "base",
        "qty_per_arm": 6,
        "recommended_bench_spares": 2,
        "joint_location": "brg_housing bolted to base_plate",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M4×12 Class 12.9 SHCS",
        "subassembly": "turret",
        "qty_per_arm": 8,
        "recommended_bench_spares": 2,
        "joint_location": "4× per motor cradle (cradle_j2, cradle_j3) bolted to turret_deck",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M4×12 Class 12.9 SHCS",
        "subassembly": "upper",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "u_cross_tie bolted to u_spine_pos/neg (2× per side)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×20 Class 12.9 SHCS",
        "subassembly": "wrist",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "grip_body_front bolted to grip_body_rear (Delrin/POM split palm)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×16 Stainless SHCS",
        "subassembly": "turret",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "40×40×10 mm dome cooling fan + fan_shroud mounting",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×10 Class 12.9 SHCS",
        "subassembly": "fore",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "C-Rev2.11 proximal f_cross_tie bolted to f_spine_pos/neg (2× per side)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §3",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×10 Class 12.9 SHCS",
        "subassembly": "fore",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "j4_thermal_saddle bolted to f_spine_pos/neg",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×10 Class 12.9 SHCS",
        "subassembly": "wrist",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "j6_gear_base bolted to wrist_flange",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×8 Stainless SHCS (captive / clamshell / pinch)",
        "subassembly": "turret",
        "qty_per_arm": 16,
        "recommended_bench_spares": 4,
        "joint_location": "8× dome-to-deck captive screws + 4× j2_belt_guard clamshell + 4× j3_belt_guard clamshell",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×8 Stainless SHCS (captive / clamshell / pinch)",
        "subassembly": "upper",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "4× split j3_elbow_belt_guard clamshell screws",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×8 Stainless SHCS (captive / clamshell / pinch)",
        "subassembly": "fore",
        "qty_per_arm": 6,
        "recommended_bench_spares": 2,
        "joint_location": "4× split j4_bevel_guard clamshell + 2× j4_thermal_saddle pinch-clamp screws",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M3×6 Stainless captive screw",
        "subassembly": "turret",
        "qty_per_arm": 8,
        "recommended_bench_spares": 2,
        "joint_location": "4× captive screws per radial SWB-01 brake service cover (port_cover_j2, port_cover_j3)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M2.5×8 Class 12.9 SHCS",
        "subassembly": "wrist",
        "qty_per_arm": 4,
        "recommended_bench_spares": 2,
        "joint_location": "4× removable j6_bevel_cap retention screws",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Fastener (SHCS / Shoulder)",
        "item": "M2×8 Class 12.9 SHCS",
        "subassembly": "wrist",
        "qty_per_arm": 6,
        "recommended_bench_spares": 4,
        "joint_location": "4× interlocking 9.5×4.0 mm Z-lap blade-to-rack screws (2× per jaw) + 2× symmetric ±X j6_motor_endcap ear screws",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    # --- Dowels, Miniature Bearings & Retention ---
    {
        "category": "Dowel, Miniature Bearing & Retention",
        "item": "Ø3×12 mm hardened alloy steel dowel pin (ISO 2338 m6)",
        "subassembly": "upper/fore/wrist",
        "qty_per_arm": 6,
        "recommended_bench_spares": 4,
        "joint_location": "2× u_cross_tie + 2× C-Rev2.11 f_cross_tie + 2× grip_body_rear/front split palm alignment",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1 & §3",
    },
    {
        "category": "Dowel, Miniature Bearing & Retention",
        "item": "F684ZZ flanged miniature ball bearing (Ø4×Ø9×4 mm, Ø9 H7 pocket)",
        "subassembly": "wrist",
        "qty_per_arm": 6,
        "recommended_bench_spares": 2,
        "joint_location": "2× dual-end support on each of 3 keyed Ø4 mm J6 gear shafts (frozen CAD 6× F684ZZ; pre-G6 S4B-1 adds 2× Ø11.50×1.25 mm wrist_flange counterbores for 3× j6_gear_base F684ZZ, & S4B-2 uses hybrid 1× +X-flanged F684ZZ at cantilevered Z=28.0 mm [2.77× static FoS] + 2× catalog shielded MR74ZZ [Ø4×Ø7×2.50 mm, 8.04×/4.28× FoS] in grip_body_rear blind stepped Ø6.985 ±0.010×2.50 mm POM press-fit pockets at Z=0.0, 13.6 mm before cutting)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Dowel, Miniature Bearing & Retention",
        "item": "625-2RS miniature bearing (Ø5×Ø16×5 mm) (for Ø18.0 mm elbow idler sleeve)",
        "subassembly": "upper",
        "qty_per_arm": 2,
        "recommended_bench_spares": 2,
        "joint_location": "Dual shielded bearings pressed inside modeled Ø18.0 mm smooth flat elbow backside idler sleeve (upper.j3_elbow_idler, TIR <= 0.05 mm)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §3",
    },
    {
        "category": "Dowel, Miniature Bearing & Retention",
        "item": "Ø4 mm retaining E-clip (DIN 6799, carbon spring steel)",
        "subassembly": "wrist",
        "qty_per_arm": 6,
        "recommended_bench_spares": 6,
        "joint_location": "Frozen CAD 2× axial retention grooves per Ø4 mm J6 gear shaft (pre-G6 S4B-1/S4B-2 supersedes -X counterbore E-clips with 0.30 mm Ø4×Ø5.5 mm inner-race thrust washers between spur gears & bearings; optional E-clip retained on open-air Z=28.0 mm -X stub)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    # --- Thermal, Sealing & Cable Protection ---
    {
        "category": "Thermal, Sealing & Cable Protection",
        "item": "0.5 mm silicone TIM pad (>= 3.0 W/m·K) + high-k thermal grease",
        "subassembly": "fore/wrist",
        "qty_per_arm": 2,
        "recommended_bench_spares": 2,
        "joint_location": "1× 0.5 mm pad in j4_thermal_saddle pinch bore + 1× 0.5 mm pad at j6_motor_sleeve 0.40 mm bridge lap (plus thermal grease in 0.15 mm radial j6_motor bore)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Thermal, Sealing & Cable Protection",
        "item": "Closed-cell silicone foam sealing strip (0.8–1.0 mm thick, adhesive-backed)",
        "subassembly": "turret",
        "qty_per_arm": 1,
        "recommended_bench_spares": 1,
        "joint_location": "X=0 dome_pos/neg_x & dome_lid_pos/neg overlapping lap seams + fan_shroud 0.30 mm gasket seat (1 m kit)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
    {
        "category": "Thermal, Sealing & Cable Protection",
        "item": "Elastomeric split umbilical grommet (Ø20 mm panel bore, Shore 60A EPDM/silicone)",
        "subassembly": "turret",
        "qty_per_arm": 1,
        "recommended_bench_spares": 1,
        "joint_location": "dome_lid Ø20 mm top umbilical collar (zero thermal bypass / cable chafe)",
        "source_ref": "docs/concept_c_rev26_g6_detail_pack.md §1",
    },
]


def build_hardware_kit() -> dict[str, Any]:
    sched = json.loads(SCHEDULE_JSON.read_text(encoding="utf-8"))
    cots_parts = [
        p for p in sched["parts"]
        if "COTS" in p["process"] or "G11" in p["process"]
    ]
    cots_fqs = {f"{p['subassembly']}.{p['part']}" for p in cots_parts}
    spec_fqs = set(MODELED_COTS_SPECS.keys())
    if cots_fqs != spec_fqs:
        missing = sorted(cots_fqs - spec_fqs)
        extra = sorted(spec_fqs - cots_fqs)
        raise RuntimeError(f"COTS parity mismatch: missing={missing}, extra={extra}")

    # Live CAD belt-length and ISO 13050 +-0.50 mm short-belt mountability verification
    c_base = math.hypot(CAD.J23_X_OFF, CAD.J2_Z_MM - CAD.J23_Z_MM)
    belt_checks = []
    for belt_name, c_mm, t1, t2, width_mm, stock_len_mm, catalog_sku, note in (
        (
            "turret.j2_base_belt", c_base, 20, 72, 9, 414, "414-3MGT-09",
            "Preferred over 411-3MGT-09 (+0.12 mm < 0.50 mm ISO 13050 tol); +3.12 mm take-up absorbed by +-3.0 mm turret-deck eccentric idler",
        ),
        (
            "turret.j3_base_belt", c_base, 20, 40, 9, 360, "360-3MGT-09",
            "Clears ISO 13050 -0.50 mm short-belt extreme (+0.55 mm min slack); 363-3MGT-09 (+4.05 mm) optional alternate",
        ),
        (
            "upper.j3_upper_belt", 161.3, 24, 44, 15, 426, "426-3MGT-15",
            "Primary stock Gates GT3; exact b_bot=-pi/2-phi_bot Ø18.0 mm backside roller absorbs ISO 13050 +-0.50 mm belt (4.569 mm) + +-0.05 mm CD (5.641 mm combined WC) -> 5.80 mm G6 M5 slot travel (z_i=18.60..24.40 mm) + mandatory z_stad=18.60..24.80 mm guard",
        ),
    ):
        open_mm = _open_belt_pitch_mm(c_mm, t1, t2, 3.0)
        nom_slack = stock_len_mm - open_mm
        short_slack = (stock_len_mm - ISO_13050_TOL_MM) - open_mm
        belt_checks.append({
            "part_fq": belt_name,
            "center_dist_mm": round(c_mm, 3),
            "pulley_teeth": f"{t1}T -> {t2}T",
            "width_mm": width_mm,
            "open_pitch_mm": round(open_mm, 3),
            "recommended_gates_gt3": catalog_sku,
            "nominal_pitch_mm": stock_len_mm,
            "nominal_takeup_mm": round(nom_slack, 3),
            "iso13050_short_min_slack_mm": round(short_slack, 3),
            "iso13050_short_mountable": bool(short_slack > 0.0),
            "engineering_note": note,
        })

    # Modeled COTS table with exact mass and rev211 delta from OCCT schedule
    modeled_rows: list[dict[str, Any]] = []
    bucket_counts: dict[str, dict[str, Any]] = defaultdict(lambda: {"count": 0, "mass_g": 0.0})
    for p in cots_parts:
        fq = f"{p['subassembly']}.{p['part']}"
        sp = MODELED_COTS_SPECS[fq]
        bucket_counts[sp["bucket"]]["count"] += 1
        bucket_counts[sp["bucket"]]["mass_g"] += float(p["mass_g"])
        modeled_rows.append({
            "part_fq": fq,
            "bucket": sp["bucket"],
            "process": p["process"],
            "mass_g": p["mass_g"],
            "bbox_mm": p["bbox_mm"],
            "delta_vs_c_rev210": p["delta_vs_c_rev210"],
            "spec": sp["spec"],
            "coo_or_bench_gate": sp["coo_gate"],
        })

    # Consolidated shopping-bin rollup for unmodeled G6 hardware (combining identical fasteners across subassemblies)
    bin_rollup: dict[str, dict[str, Any]] = {}
    for row in UNMODELED_G6_HARDWARE:
        key = row["item"]
        if key not in bin_rollup:
            bin_rollup[key] = {
                "category": row["category"],
                "item": key,
                "qty_per_arm": 0,
                "recommended_bench_spares": 0,
                "total_bench_kit_qty": 0,
                "locations": [],
            }
        bin_rollup[key]["qty_per_arm"] += int(row["qty_per_arm"])
        bin_rollup[key]["recommended_bench_spares"] += int(row["recommended_bench_spares"])
        bin_rollup[key]["total_bench_kit_qty"] = (
            bin_rollup[key]["qty_per_arm"] + bin_rollup[key]["recommended_bench_spares"]
        )
        bin_rollup[key]["locations"].append(f"{row['subassembly']}: {row['qty_per_arm']}× ({row['joint_location']})")

    total_fasteners_per_arm = sum(
        r["qty_per_arm"] for r in UNMODELED_G6_HARDWARE if r["category"].startswith("Fastener")
    )
    total_unmodeled_pcs_per_arm = sum(r["qty_per_arm"] for r in UNMODELED_G6_HARDWARE)
    total_unmodeled_with_spares = sum(
        r["qty_per_arm"] + r["recommended_bench_spares"] for r in UNMODELED_G6_HARDWARE
    )

    return {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "variant": "c_rev211",
        "zero_fabricated_pricing": True,
        "modeled_cots_part_count": len(modeled_rows),
        "modeled_cots_total_mass_g": round(sum(r["mass_g"] for r in modeled_rows), 2),
        "modeled_cots_buckets": {
            k: {"count": v["count"], "mass_g": round(v["mass_g"], 2)}
            for k, v in sorted(bucket_counts.items())
        },
        "belt_iso13050_verification": belt_checks,
        "all_belts_iso13050_short_mountable": all(b["iso13050_short_mountable"] for b in belt_checks),
        "modeled_cots_parts": modeled_rows,
        "unmodeled_g6_line_item_count": len(UNMODELED_G6_HARDWARE),
        "unmodeled_g6_fastener_count_per_arm": total_fasteners_per_arm,
        "unmodeled_g6_total_pcs_per_arm": total_unmodeled_pcs_per_arm,
        "unmodeled_g6_total_pcs_with_spares": total_unmodeled_with_spares,
        "unmodeled_g6_consolidated_bins": list(bin_rollup.values()),
        "unmodeled_g6_by_subassembly": UNMODELED_G6_HARDWARE,
    }


def write_outputs(kit: dict[str, Any]) -> None:
    OUT_JSON.write_text(json.dumps(kit, indent=2) + "\n", encoding="utf-8")

    lines = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` Complete COTS, Belt & G6 Assembly Hardware Kitting Schedule",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · **Zero purchases, zero supplier outreach, and zero fabricated distributor quotes.**",
        f"> **Auto-Generated & Cross-Checked Against:** [`docs/concept_c_rev211_part_schedule.json`](concept_c_rev211_part_schedule.json) (`{kit['modeled_cots_part_count']}/{kit['modeled_cots_part_count']}` modeled COTS/tactile B-Rep solids = **`{kit['modeled_cots_total_mass_g']:.2f} g`**, zero silent omissions), live [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py) belt geometry, and [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md) §1 & §3 (`{kit['unmodeled_g6_fastener_count_per_arm']}` fasteners + `{kit['unmodeled_g6_total_pcs_per_arm'] - kit['unmodeled_g6_fastener_count_per_arm']}` dowels/miniature bearings/E-clips/seals = **`{kit['unmodeled_g6_total_pcs_per_arm']}` unmodeled hardware pcs per arm**, `{kit['unmodeled_g6_total_pcs_with_spares']}` pcs with bench spares).",
        "",
        "---",
        "",
        "## 1. Live-CAD Gates PowerGrip GT3 Belt Verification (ISO 13050 `±0.50 mm` Mountability)",
        "",
        "| Belt Solid | Pulleys | Center Dist (`mm`) | Open Pitch (`mm`) | Recommended Stock GT3 | Nominal Take-Up (`mm`) | ISO 13050 `-0.50 mm` Min Slack | Short-Belt Mountable | Engineering Note |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |",
    ]
    for b in kit["belt_iso13050_verification"]:
        lines.append(
            f"| `{b['part_fq']}` | `{b['pulley_teeth']}` | `{b['center_dist_mm']:.3f}` | `{b['open_pitch_mm']:.3f}` | **`{b['recommended_gates_gt3']}`** | `+{b['nominal_takeup_mm']:.3f}` | `+{b['iso13050_short_min_slack_mm']:.3f} mm` | **{'PASS' if b['iso13050_short_mountable'] else 'FAIL'}** | {b['engineering_note']} |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 2. Modeled COTS & Tactile-Pad B-Rep Rollup (`46/46` Solids — Zero Silent Omissions)",
        "",
        "| Procurement Bucket | Modeled Solids | Exact OCCT Mass (`g`) |",
        "| :--- | :---: | :---: |",
    ])
    for bname, info in kit["modeled_cots_buckets"].items():
        lines.append(f"| **{bname}** | `{info['count']}` | `{info['mass_g']:.2f}` |")
    lines.append(
        f"| **TOTAL MODELED COTS + TACTILE SOLIDS** | **`{kit['modeled_cots_part_count']}`** | **`{kit['modeled_cots_total_mass_g']:.2f}`** |"
    )

    lines.extend([
        "",
        "### Complete `46/46` Modeled COTS Part-by-Part Specification",
        "",
        "| Part (`subassembly.part`) | Bucket | Exact Mass (`g`) | `C-Rev2.11` Delta | Mechanical / Electrical Specification | COO / Physical Bench Gate (`G2–G15 OPEN`) |",
        "| :--- | :--- | :---: | :---: | :--- | :--- |",
    ])
    for r in kit["modeled_cots_parts"]:
        short_b = r["bucket"].split(".")[0]
        lines.append(
            f"| `{r['part_fq']}` | `{short_b}` | `{r['mass_g']:.2f}` | `{r['delta_vs_c_rev210']}` | {r['spec']} | {r['coo_or_bench_gate']} |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 3. Unmodeled `G6` Assembly Hardware Kit — Consolidated Kitting Bins",
        "",
        f"Total unmodeled assembly hardware per arm: **`{kit['unmodeled_g6_fastener_count_per_arm']}` metric fasteners** + **`{kit['unmodeled_g6_total_pcs_per_arm'] - kit['unmodeled_g6_fastener_count_per_arm']}` dowels, miniature bearings, E-clips, TIM pads & seals** = **`{kit['unmodeled_g6_total_pcs_per_arm']}` pcs/arm** (`{kit['unmodeled_g6_total_pcs_with_spares']}` pcs including recommended prototype bench spares).",
        "",
        "| Category | Hardware Item | Qty / Arm | Bench Spares | Total Kit Qty | Subassembly Joint Assignments |",
        "| :--- | :--- | :---: | :---: | :---: | :--- |",
    ])
    for b in kit["unmodeled_g6_consolidated_bins"]:
        locs = "; ".join(b["locations"])
        lines.append(
            f"| {b['category']} | **{b['item']}** | `{b['qty_per_arm']}` | `+{b['recommended_bench_spares']}` | **`{b['total_bench_kit_qty']}`** | {locs} |"
        )
    lines.append("")
    OUT_MD.write_text("\n".join(lines), encoding="utf-8")


def main() -> None:
    kit = build_hardware_kit()
    write_outputs(kit)
    print(
        f"OK: Concept C-Rev2.11 Hardware Kit generated -> "
        f"{kit['modeled_cots_part_count']}/46 COTS ({kit['modeled_cots_total_mass_g']:.2f} g), "
        f"3/3 belts ISO 13050 short-mountable={kit['all_belts_iso13050_short_mountable']}, "
        f"{kit['unmodeled_g6_fastener_count_per_arm']} fasteners + "
        f"{kit['unmodeled_g6_total_pcs_per_arm'] - kit['unmodeled_g6_fastener_count_per_arm']} bearings/dowels/seals "
        f"= {kit['unmodeled_g6_total_pcs_per_arm']} unmodeled pcs/arm ({kit['unmodeled_g6_total_pcs_with_spares']} w/ spares)."
    )


if __name__ == "__main__":
    main()
