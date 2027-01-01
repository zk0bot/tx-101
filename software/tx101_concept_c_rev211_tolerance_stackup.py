#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Stage-2 Concept C-Rev2.11 First-Article Subassembly Tolerance Stack-Up & Fit-Sensitivity Audit.

Computes exact Worst-Case (WC) and Root-Sum-Square (RSS) radial and axial tolerance
stack-ups across all 5 precision mechanical chains of Concept C-Rev2.11, anchored
directly to ISO 286-2 (H7 / js6), ISO 492 (normal-class bearing tolerances), ISO 13050
(±0.50 mm Gates GT3 belt length), and exact nominal coordinates from
cad/tx101_concept_c_rev2_dome_study.py:
  1. J1 6810-2RS Dual-Bearing Spindle & Housing (radial fits + axial 37.0 mm housing stack)
  2. J3 6804-2RS Coaxial Elbow Bearing & Boss (radial fits + axial clearance to j3_coax_24t)
  3. C-Rev2.11 426-3MGT-15 Elbow Belt + C=161.30 ±0.05 mm CD + Ø18.0 mm Backside Idler Travel
  4. J6 3x+3x F684ZZ Dual-End Bearing Seats, Split-Palm Rack Guidance & ISO 13857 Front Slot
  5. Wrist Z-Lap 2x M2 Rack-to-Blade Fastener Alignment Stack

Emits:
  - docs/concept_c_rev211_tolerance_stackup.json
  - docs/concept_c_rev211_tolerance_stackup.md

Honesty Fence: SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN ·
stage2_full_metal_ready = false · Stage-1 Founder HOLD (zero spend) · zero quotes.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

SOFT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFT_DIR.parent
KIT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_hardware_kit.json"
RFQ_JSON = REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.json"
OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_tolerance_stackup.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_tolerance_stackup.md"


def _open_belt_pitch_mm(c_mm: float, r1_mm: float, r2_mm: float) -> float:
    """Exact analytical open-belt pitch length for center distance c_mm and pitch radii r1, r2."""
    dr = r2_mm - r1_mm
    alpha = math.asin(dr / c_mm)
    return 2.0 * math.sqrt(c_mm * c_mm - dr * dr) + math.pi * (r1_mm + r2_mm) + 2.0 * dr * alpha


def _deflected_belt_length_mm(
    c_mm: float,
    r1_mm: float,
    r2_mm: float,
    xi_mm: float,
    zi_mm: float,
    ri_mm: float,
    belt_back_to_pitch_mm: float = 0.89,
) -> float:
    """Exact analytical pitch length of top-span belt deflected inward by smooth backside roller (xi, zi, ri).

    Matches cad/tx101_concept_c_rev2_dome_study.py (_deflected_belt_loop_xz) and Gates 3MGT
    back-to-pitch-cord offset (2.41 mm total - 1.14 mm tooth - 0.38 mm PLD = 0.89 mm).
    """
    ri_eff = ri_mm + belt_back_to_pitch_mm
    d1 = math.hypot(xi_mm, zi_mm)
    d2 = math.hypot(c_mm - xi_mm, zi_mm)
    a1 = math.atan2(zi_mm, xi_mm)
    b1 = a1 + math.acos((r1_mm + ri_eff) / d1)
    a2 = math.atan2(zi_mm, xi_mm - c_mm)
    b2 = a2 - math.acos((r2_mm + ri_eff) / d2)
    phi_bot = math.asin((r2_mm - r1_mm) / c_mm)
    b_bot = -0.5 * math.pi + phi_bot

    end1 = b1 - 2.0 * math.pi
    while end1 > b_bot:
        end1 -= 2.0 * math.pi
    arc1 = (b_bot - end1) * r1_mm

    i0 = b1 + math.pi
    i1 = b2 + math.pi
    while i1 < i0:
        i1 += 2.0 * math.pi
    arc_i = (i1 - i0) * ri_eff

    p2_end = b_bot
    while p2_end > b2:
        p2_end -= 2.0 * math.pi
    arc2 = (b2 - p2_end) * r2_mm

    t1 = math.sqrt(max(0.0, d1 * d1 - (r1_mm + ri_eff) ** 2))
    t2 = math.sqrt(max(0.0, d2 * d2 - (r2_mm + ri_eff) ** 2))
    t_bot = math.sqrt(max(0.0, c_mm * c_mm - (r2_mm - r1_mm) ** 2))
    return arc1 + arc_i + arc2 + t1 + t2 + t_bot


def _solve_idler_z_mm(target_len_mm: float, c_mm: float, r1_mm: float, r2_mm: float, xi_mm: float, ri_mm: float) -> float:
    """Bisection solve for roller center z_i (mm) yielding exact target belt pitch length."""
    lo, hi = 12.0, 21.0
    # Lower z_i deflects belt deeper -> LONGER belt length
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        l_mid = _deflected_belt_length_mm(c_mm, r1_mm, r2_mm, xi_mm, mid, ri_mm)
        if l_mid > target_len_mm:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _linear_stack(
    name: str,
    subsystem: str,
    terms: list[tuple[str, float, float, float]],
    req_min_mm: float | None,
    req_max_mm: float | None,
    units_note: str,
    g6_note: str,
) -> dict[str, Any]:
    """Compute exact bilateral mean, WC min/max, and 3-sigma RSS min/max for linear stack.

    Each term is (label, sign_plus_or_minus_1, low_mm, high_mm).
    """
    mean = 0.0
    wc_half = 0.0
    rss_sq = 0.0
    contributors: list[dict[str, Any]] = []
    for label, sign, lo, hi in terms:
        mid = 0.5 * (lo + hi)
        half = 0.5 * (hi - lo)
        mean += sign * mid
        wc_half += half
        rss_sq += half * half
        contributors.append(
            {
                "feature": label,
                "sign": "+1" if sign > 0 else "-1",
                "min_mm": round(lo, 4),
                "max_mm": round(hi, 4),
                "half_tol_mm": round(half, 4),
            }
        )
    rss_half = math.sqrt(rss_sq)
    wc_min = mean - wc_half
    wc_max = mean + wc_half
    rss_min = mean - rss_half
    rss_max = mean + rss_half

    wc_pass = True
    if req_min_mm is not None and wc_min < req_min_mm - 1e-9:
        wc_pass = False
    if req_max_mm is not None and wc_max > req_max_mm + 1e-9:
        wc_pass = False

    rss_pass = True
    if req_min_mm is not None and rss_min < req_min_mm - 1e-9:
        rss_pass = False
    if req_max_mm is not None and rss_max > req_max_mm + 1e-9:
        rss_pass = False

    return {
        "stack_id": name,
        "subsystem": subsystem,
        "units_note": units_note,
        "mean_mm": round(mean, 4),
        "wc_min_mm": round(wc_min, 4),
        "wc_max_mm": round(wc_max, 4),
        "rss_min_mm": round(rss_min, 4),
        "rss_max_mm": round(rss_max, 4),
        "req_min_mm": req_min_mm,
        "req_max_mm": req_max_mm,
        "wc_pass": wc_pass,
        "rss_pass": rss_pass,
        "g6_action_note": g6_note,
        "contributors": contributors,
    }


def build_tolerance_stackup() -> dict[str, Any]:
    kit = json.loads(KIT_JSON.read_text(encoding="utf-8"))
    rfq = json.loads(RFQ_JSON.read_text(encoding="utf-8"))

    # 1. Linear radial & axial fit stacks (ISO 286-2 & ISO 492 Normal class)
    stacks: list[dict[str, Any]] = [
        _linear_stack(
            "S1A_J1_6810_OUTER_RADIAL_FIT",
            "J1 Base Spindle (6810-2RS)",
            [
                ("base.brg_housing Ø65 H7 bore", +1.0, 65.000, 65.030),
                ("6810-2RS ISO 492 OD (0/-0.013)", -1.0, 64.987, 65.000),
            ],
            req_min_mm=0.000,
            req_max_mm=0.050,
            units_note="Diametral clearance (bore - OD); >=0 prevents outer-ring pinch",
            g6_note="PASS (WC 0.000..+0.043 mm): textbook stationary-outer-ring H7 slip fit; zero bore distortion.",
        ),
        _linear_stack(
            "S1B_J1_6810_INNER_RADIAL_FIT",
            "J1 Base Spindle (6810-2RS)",
            [
                ("6810-2RS ISO 492 bore (0/-0.012)", +1.0, 49.988, 50.000),
                ("turret.spindle Ø50 js6 journal", -1.0, 49.992, 50.008),
            ],
            req_min_mm=-0.025,
            req_max_mm=0.015,
            units_note="Diametral fit (bore - shaft); negative = light press interference",
            g6_note="PASS (WC -0.020..+0.008 mm): textbook rotating-inner-ring js6 light transition fit.",
        ),
        _linear_stack(
            "S1C_J1_SPINDLE_BASEPLATE_AXIAL_GAP",
            "J1 Base Spindle (6810-2RS)",
            [
                ("turret.spindle bottom Z (8.00 +/-0.10 mm)", +1.0, 7.90, 8.10),
                ("base.base_plate top Z (6.00 +/-0.05 mm)", -1.0, 5.95, 6.05),
            ],
            req_min_mm=1.00,
            req_max_mm=3.00,
            units_note="Axial running clearance between rotating spindle bottom and stationary base_plate",
            g6_note="PASS (WC +1.85..+2.15 mm): ample clearance; brg_housing 17.00 mm inner shoulder + 2x 7.0 mm seats fit cleanly inside 37.0 mm housing.",
        ),
        _linear_stack(
            "S2A_J3_6804_OUTER_RADIAL_FIT",
            "J3 Elbow Coaxial (6804-2RS)",
            [
                ("upper.u_spine_neg Ø32 H7 bore", +1.0, 32.000, 32.025),
                ("6804-2RS ISO 492 OD (0/-0.011)", -1.0, 31.989, 32.000),
            ],
            req_min_mm=0.000,
            req_max_mm=0.045,
            units_note="Diametral clearance (bore - OD) in 7.20 mm u_spine_neg boss",
            g6_note="PASS (WC 0.000..+0.036 mm): zero outer-ring crush in 7.20 mm 6061 boss.",
        ),
        _linear_stack(
            "S2B_J3_6804_INNER_RADIAL_FIT",
            "J3 Elbow Coaxial (6804-2RS)",
            [
                ("6804-2RS ISO 492 bore (0/-0.010)", +1.0, 19.990, 20.000),
                ("upper.j3_coax_sleeve Ø20 js6 journal", -1.0, 19.9935, 20.0065),
            ],
            req_min_mm=-0.020,
            req_max_mm=0.012,
            units_note="Diametral fit (bore - shaft); negative = light press interference",
            g6_note="PASS (WC -0.0165..+0.0065 mm): textbook js6 light transition fit on hollow coaxial sleeve.",
        ),
        _linear_stack(
            "S2C_J3_6804_TO_24T_PULLEY_AXIAL_GAP",
            "J3 Elbow Coaxial (6804-2RS)",
            [
                ("j3_coax_24t -Y face (Y = -16.50 +/-0.05 mm)", +1.0, -16.55, -16.45),
                ("6804-2RS +Y face (Y = -16.80 +0.05/-0.12 mm)", -1.0, -16.92, -16.75),
            ],
            req_min_mm=0.10,
            req_max_mm=0.60,
            units_note="Axial running clearance between 6804-2RS outer ring and 24T pulley flange",
            g6_note="PASS (WC +0.20..+0.47 mm): zero pulley-to-outer-ring rub; optional 0.20 mm inner-race shim washer at G6.",
        ),
        _linear_stack(
            "S4A_J6_F684ZZ_RADIAL_POCKET_FIT",
            "J6 Gearbox & Split Palm (F684ZZ)",
            [
                ("j6_gear_base / grip_body_rear Ø9 H7 pockets", +1.0, 9.000, 9.015),
                ("F684ZZ ISO 492 OD (0/-0.008)", -1.0, 8.992, 9.000),
            ],
            req_min_mm=0.000,
            req_max_mm=0.030,
            units_note="Diametral clearance across all 6x F684ZZ pockets (3x gear_base + 3x grip_body_rear)",
            g6_note="PASS (WC 0.000..+0.023 mm): slip-in flanged bearing fit with DIN 6799 E-clip axial retention.",
        ),
        _linear_stack(
            "S4B_J6_F684ZZ_REAR_WALL_CLEARANCE",
            "J6 Gearbox & Split Palm (F684ZZ)",
            [
                ("j6_gear_base rear wall thickness (3.60 +/-0.05 mm)", +1.0, 3.55, 3.65),
                ("F684ZZ non-flanged barrel length (4.00 - 1.00 = 3.00 +0.00/-0.12 mm)", -1.0, 2.88, 3.00),
            ],
            req_min_mm=0.40,
            req_max_mm=0.90,
            units_note="Recess of F684ZZ inner barrel end inside 3.60 mm rear wall when 1.00 mm flange seats on -X face (X=63.9)",
            g6_note="PASS (WC +0.55..+0.77 mm): proves 4.00 mm F684ZZ with 1.00 mm outer flange NEVER protrudes into X=68.0..72.5 gear cavity (+1.05..+1.27 mm to gears).",
        ),
        _linear_stack(
            "S4C_J6_RACK_AXIAL_GUIDANCE_CLEARANCE",
            "J6 Gearbox & Split Palm (F684ZZ)",
            [
                ("grip_body_rear T-slot pocket depth (6.25 +/-0.03 mm)", +1.0, 6.22, 6.28),
                ("rack_r/l axial width (6.00 +/-0.03 mm)", -1.0, 5.97, 6.03),
            ],
            req_min_mm=0.15,
            req_max_mm=0.35,
            units_note="Axial guidance clearance when grip_body_front bolts flush POM-to-POM at X=83.55 mm",
            g6_note="PASS (WC +0.19..+0.31 mm): guaranteed zero rack bind (>0.15 mm) and tight axial guidance (<0.35 mm).",
        ),
        _linear_stack(
            "S4D_J6_ISO13857_SLOT_PINION_DEPTH",
            "J6 Gearbox & Split Palm (F684ZZ)",
            [
                ("grip_body_front standalone plate thickness (14.25 +/-0.05 mm)", +1.0, 14.20, 14.30),
                ("assembled front-face-to-14T-pinion axial gap (0.25 +/-0.05 mm)", +1.0, 0.20, 0.30),
            ],
            req_min_mm=14.00,
            req_max_mm=15.00,
            units_note="Assembled ISO 13857 Table 4 safety distance from X=98.00 front face to 14T pinion (req >= 2.0 mm)",
            g6_note="PASS (WC 14.40..14.60 mm): 7.2x ISO 13857 Table 4 minimum even at worst-case minus corner.",
        ),
        _linear_stack(
            "S5A_WRIST_ZLAP_M2_BOLT_RADIAL_CLEARANCE",
            "Wrist Z-Lap Rack-to-Blade Joint",
            [
                ("rack_r/l Ø2.20 +/-0.05 mm clearance hole radius", +1.0, 1.075, 1.125),
                ("M2x0.4 bolt max major radius (1.000 mm)", -1.0, 1.000, 1.000),
                ("combined CNC true-position offset (+/-0.025 mm rack + +/-0.025 mm blade)", -1.0, 0.000, 0.050),
            ],
            req_min_mm=0.020,
            req_max_mm=0.150,
            units_note="Worst-case radial bolt drop-in clearance across 2x M2 bolts at X=101.5, 106.0 mm",
            g6_note="PASS (WC +0.025..+0.125 mm): guaranteed drop-in assembly without hand reaming.",
        ),
    ]

    # 2. Nonlinear Stack 3: C-Rev2.11 426-3MGT-15 Elbow Belt + C = 161.30 +/-0.05 mm + Ø18.0 mm Backside Idler
    r1_mm = 24.0 * 3.0 / (2.0 * math.pi)  # 11.45916 mm
    r2_mm = 44.0 * 3.0 / (2.0 * math.pi)  # 21.00845 mm
    xi_mm = 115.0
    ri_mm = 9.0  # Ø18.0 mm smooth flat backside roller
    c_nom, c_tol = 161.30, 0.05
    b_nom, b_tol = 426.00, 0.50

    belt_corners: dict[str, dict[str, float]] = {}
    for label, c_val, b_val in (
        ("nominal", c_nom, b_nom),
        ("belt_short_cd_nominal", c_nom, b_nom - b_tol),
        ("belt_long_cd_nominal", c_nom, b_nom + b_tol),
        ("wc_tight_short_belt_long_cd", c_nom + c_tol, b_nom - b_tol),
        ("wc_loose_long_belt_short_cd", c_nom - c_tol, b_nom + b_tol),
    ):
        open_p = _open_belt_pitch_mm(c_val, r1_mm, r2_mm)
        slack = b_val - open_p
        zi = _solve_idler_z_mm(b_val, c_val, r1_mm, r2_mm, xi_mm, ri_mm)
        belt_corners[label] = {
            "center_distance_mm": round(c_val, 3),
            "belt_pitch_mm": round(b_val, 3),
            "open_pitch_mm": round(open_p, 3),
            "positive_takeup_slack_mm": round(slack, 3),
            "solved_idler_z_mm": round(zi, 3),
        }

    nom_belt_travel = round(
        belt_corners["belt_short_cd_nominal"]["solved_idler_z_mm"]
        - belt_corners["belt_long_cd_nominal"]["solved_idler_z_mm"],
        3,
    )
    wc_combined_travel = round(
        belt_corners["wc_tight_short_belt_long_cd"]["solved_idler_z_mm"]
        - belt_corners["wc_loose_long_belt_short_cd"]["solved_idler_z_mm"],
        3,
    )
    # Verify physical guard clearance at wc_tight_short_belt_long_cd:
    # Stadium center z_stad_hi = 18.70 mm; blister R_in = 9.6 mm vs R_idler = 9.0 mm (+0.60 mm -> z_wall_limit = 19.30 mm);
    # -Y axle_slot R = 2.8 mm vs u_axle_r = 2.5 mm (+0.30 mm -> z_axle_limit = 19.00 mm).
    blister_z_stad_hi = 18.70
    blister_wall_z_limit = round(blister_z_stad_hi + (9.6 - ri_mm), 3)  # 19.300 mm
    axle_slot_z_limit = round(blister_z_stad_hi + (2.8 - 2.5), 3)       # 19.000 mm
    wc_tight_z = belt_corners["wc_tight_short_belt_long_cd"]["solved_idler_z_mm"]
    wc_loose_z = belt_corners["wc_loose_long_belt_short_cd"]["solved_idler_z_mm"]
    recommended_bracket_slot_travel_mm = 3.60

    belt_stack = {
        "stack_id": "S3_C211_426_3MGT15_BELT_AND_IDLER_TRAVEL",
        "subsystem": "J3 Elbow Drive (426-3MGT-15 + Ø18.0 mm Backside Roller)",
        "pulley_teeth": "24T -> 44T",
        "center_distance_spec_mm": f"{c_nom:.2f} +/-{c_tol:.2f}",
        "iso13050_belt_spec_mm": f"{b_nom:.2f} +/-{b_tol:.2f}",
        "corners": belt_corners,
        "belt_only_idler_travel_mm": nom_belt_travel,
        "wc_combined_belt_plus_cd_travel_mm": wc_combined_travel,
        "blister_z_stad_hi_mm": blister_z_stad_hi,
        "blister_inner_wall_z_limit_mm": blister_wall_z_limit,
        "axle_slot_z_limit_mm": axle_slot_z_limit,
        "wc_tight_wall_clearance_mm": round(blister_wall_z_limit - wc_tight_z, 3),
        "wc_tight_axle_clearance_mm": round(axle_slot_z_limit - wc_tight_z, 3),
        "wc_tight_clears_guard_and_slot": (wc_tight_z < blister_wall_z_limit and wc_tight_z < axle_slot_z_limit),
        "wc_tight_still_short_mountable": belt_corners["wc_tight_short_belt_long_cd"]["positive_takeup_slack_mm"] > 0.0,
        "recommended_g6_bracket_slot_travel_mm": recommended_bracket_slot_travel_mm,
        "recommended_g6_bracket_z_range_mm": [15.40, 19.00],
        "g6_action_note": (
            f"PASS (short-mountable even at WC short belt + long CD: +{belt_corners['wc_tight_short_belt_long_cd']['positive_takeup_slack_mm']:.3f} mm slack; "
            f"z_i={wc_tight_z:.3f} mm clears inner blister wall {blister_wall_z_limit:.2f} mm by +{blister_wall_z_limit - wc_tight_z:.3f} mm and axle slot "
            f"{axle_slot_z_limit:.2f} mm by +{axle_slot_z_limit - wc_tight_z:.3f} mm). Actionable G6 detail: cut {recommended_bracket_slot_travel_mm:.2f} mm vertical M5 slot travel "
            f"(z_i=15.40..19.00 mm vs {nom_belt_travel:.2f} mm belt-only) on hardened steel j3_elbow_idler bracket to absorb combined ±0.50 mm belt + ±0.05 mm CD worst-case ({wc_combined_travel:.3f} mm), "
            f"and optionally extend guard stadium elongation +1.6 -> +2.0 mm (z_stad_hi=19.10 mm) at G6 mold/print release for full +0.60 mm nominal wall clearance."
        ),
    }

    return {
        "schema": "tx101_stage2_tolerance_stackup_v1",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "stage1_founder_hold_zero_spend": True,
        "zero_fabricated_quotes": True,
        "anchored_ssots": {
            "cad_source": "cad/tx101_concept_c_rev2_dome_study.py",
            "rfq_pack": "docs/concept_c_rev211_rfq_pack.json",
            "hardware_kit": "docs/concept_c_rev211_hardware_kit.json",
            "kit_belt_count_verified": len(kit["belt_iso13050_verification"]),
            "rfq_cmm_checkpoint_count": len(rfq["cmm_first_article_checkpoints"]),
        },
        "linear_stack_count": len(stacks),
        "all_linear_wc_pass": all(s["wc_pass"] for s in stacks),
        "all_linear_rss_pass": all(s["rss_pass"] for s in stacks),
        "linear_stacks": stacks,
        "belt_and_idler_nonlinear_stack": belt_stack,
    }


def verify_stackup_invariants(audit: dict[str, Any]) -> dict[str, Any]:
    stacks = {s["stack_id"]: s for s in audit["linear_stacks"]}
    bs = audit["belt_and_idler_nonlinear_stack"]
    json_str = json.dumps(audit)

    checks = {
        "exact_11_linear_stacks_all_wc_and_rss_pass": (
            len(stacks) == 11 and audit["all_linear_wc_pass"] is True and audit["all_linear_rss_pass"] is True
        ),
        "iso286_h7_bearing_housings_nonnegative_wc": (
            stacks["S1A_J1_6810_OUTER_RADIAL_FIT"]["wc_min_mm"] >= 0.0
            and stacks["S2A_J3_6804_OUTER_RADIAL_FIT"]["wc_min_mm"] >= 0.0
            and stacks["S4A_J6_F684ZZ_RADIAL_POCKET_FIT"]["wc_min_mm"] >= 0.0
        ),
        "f684zz_flanged_barrel_recessed_in_3p60mm_wall": (
            stacks["S4B_J6_F684ZZ_REAR_WALL_CLEARANCE"]["wc_min_mm"] >= 0.50
        ),
        "split_palm_rack_zero_bind_and_tight_guidance": (
            stacks["S4C_J6_RACK_AXIAL_GUIDANCE_CLEARANCE"]["wc_min_mm"] >= 0.15
            and stacks["S4C_J6_RACK_AXIAL_GUIDANCE_CLEARANCE"]["wc_max_mm"] <= 0.35
        ),
        "iso13857_assembled_slot_depth_exceeds_7x_min": (
            stacks["S4D_J6_ISO13857_SLOT_PINION_DEPTH"]["wc_min_mm"] >= 14.40
        ),
        "wrist_zlap_m2_wc_positive_dropin": (
            stacks["S5A_WRIST_ZLAP_M2_BOLT_RADIAL_CLEARANCE"]["wc_min_mm"] >= 0.020
        ),
        "c211_belt_short_mountable_and_clears_blister_at_wc": (
            bs["wc_tight_still_short_mountable"] is True
            and bs["wc_tight_clears_guard_and_slot"] is True
            and bs["recommended_g6_bracket_slot_travel_mm"] >= bs["wc_combined_belt_plus_cd_travel_mm"]
        ),
        "honesty_and_zero_quote_fences": (
            audit["status"] == "SIM_SCREENING_ONLY"
            and audit["open_gates"] == "G2-G15 OPEN"
            and audit["stage2_full_metal_ready"] is False
            and audit["stage1_founder_hold_zero_spend"] is True
            and audit["zero_fabricated_quotes"] is True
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


def render_markdown(audit: dict[str, Any], inv: dict[str, Any]) -> str:
    bs = audit["belt_and_idler_nonlinear_stack"]
    lines = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` — First-Article Subassembly Tolerance Stack-Up & Fit-Sensitivity Audit",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · **Physical Bench Gates:** `G2–G15 OPEN` · **`stage2_full_metal_ready = false`** · **Stage-1 Bench Order:** `GO_STAGE1_BENCH_ONLY` *(Founder `HOLD`, zero spend)* · **Zero Fabricated Quotes**",
        f"> **Deterministic Verification:** `{audit['linear_stack_count']}/{audit['linear_stack_count']}` linear radial/axial stack-ups **PASS** (both Worst-Case & 3-sigma RSS) + nonlinear `426-3MGT-15` belt/CD/idler sensitivity **PASS** · `{inv['checks_passed']}/{inv['checks_total']}` automated invariants PASS.",
        "> **Primary Anchors:** [`cad/tx101_concept_c_rev2_dome_study.py`](../cad/tx101_concept_c_rev2_dome_study.py), [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json), [`docs/concept_c_rev211_hardware_kit.json`](concept_c_rev211_hardware_kit.json), ISO 286-2 (`H7`/`js6`), ISO 492 (Normal bearing class), ISO 13050 (`±0.50 mm` belt length).",
        "",
        "---",
        "",
        "## 1. Linear Radial & Axial Stack-Up Summary (`11/11` WC & RSS PASS)",
        "",
        "| Stack ID | Subsystem | Mean (mm) | RSS Range (mm) | Worst-Case Range (mm) | Required Bound (mm) | Verdict | Key G6 Finding |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |",
    ]
    for s in audit["linear_stacks"]:
        req_str = f"`{s['req_min_mm']} .. {s['req_max_mm']}`"
        verdict = "**PASS**" if (s["wc_pass"] and s["rss_pass"]) else "**FAIL**"
        lines.append(
            f"| `{s['stack_id']}` | {s['subsystem']} | `{s['mean_mm']:+.4f}` | "
            f"`{s['rss_min_mm']:+.4f} .. {s['rss_max_mm']:+.4f}` | "
            f"`{s['wc_min_mm']:+.4f} .. {s['wc_max_mm']:+.4f}` | {req_str} | {verdict} | {s['g6_action_note']} |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 2. Nonlinear Stack 3 — `426-3MGT-15` Belt (`±0.50 mm`) + `C = 161.30 ±0.05 mm` Center Distance + `Ø18.0 mm` Backside Idler",
        "",
        "| Corner Case | Center Distance (mm) | Belt Pitch (mm) | Open Pitch (mm) | Positive Slack (mm) | Solved Idler `z_i` (mm) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: |",
    ])
    for cname, cdata in bs["corners"].items():
        lines.append(
            f"| `{cname}` | `{cdata['center_distance_mm']:.3f}` | `{cdata['belt_pitch_mm']:.3f}` | "
            f"`{cdata['open_pitch_mm']:.3f}` | `+{cdata['positive_takeup_slack_mm']:.3f}` | `{cdata['solved_idler_z_mm']:.3f}` |"
        )
    lines.extend([
        "",
        f"- **Belt-Only `±0.50 mm` Travel:** `{bs['belt_only_idler_travel_mm']:.3f} mm` (`z_i = {bs['corners']['belt_long_cd_nominal']['solved_idler_z_mm']:.3f} .. {bs['corners']['belt_short_cd_nominal']['solved_idler_z_mm']:.3f} mm`).",
        f"- **Combined Belt `±0.50 mm` + Center-Distance `±0.05 mm` Worst-Case Travel:** **`{bs['wc_combined_belt_plus_cd_travel_mm']:.3f} mm`** (`z_i = {bs['corners']['wc_loose_long_belt_short_cd']['solved_idler_z_mm']:.3f} .. {bs['corners']['wc_tight_short_belt_long_cd']['solved_idler_z_mm']:.3f} mm`).",
        f"- **Guard & Slot Clearance at Combined Worst-Case (`z_i = {bs['corners']['wc_tight_short_belt_long_cd']['solved_idler_z_mm']:.3f} mm`):** **`{'PASS' if bs['wc_tight_clears_guard_and_slot'] else 'FAIL'}`** (clears `R_in = 9.6 mm` inner blister wall at `{bs['blister_inner_wall_z_limit_mm']:.2f} mm` by **`+{bs['wc_tight_wall_clearance_mm']:.3f} mm`** and `-Y` `r = 2.8 mm` axle slot at `{bs['axle_slot_z_limit_mm']:.2f} mm` by **`+{bs['wc_tight_axle_clearance_mm']:.3f} mm`**; positive take-up slack `+{bs['corners']['wc_tight_short_belt_long_cd']['positive_takeup_slack_mm']:.3f} mm > 0`).",
        f"- **Actionable `G6` Drawing Callout:** Specify **`{bs['recommended_g6_bracket_slot_travel_mm']:.2f} mm`** vertical `M5` slot travel (`z_i = {bs['recommended_g6_bracket_z_range_mm'][0]:.2f} .. {bs['recommended_g6_bracket_z_range_mm'][1]:.2f} mm`) on the hardened steel `j3_elbow_idler` bracket to absorb the combined worst-case belt + center-distance stack-up (`{bs['wc_combined_belt_plus_cd_travel_mm']:.3f} mm`), and optionally extend `j3_elbow_belt_guard` stadium elongation `+1.6 → +2.0 mm` (`z_stad_hi = 19.10 mm`) at `G6` tooling release to retain full `+0.60 mm` nominal wall clearance.",
        "",
        "---",
        "",
        "## 3. Related Stage-2 Artifacts",
        "",
        "- Single-hub release index: [`docs/concept_c_rev211_release_index.md`](concept_c_rev211_release_index.md)",
        "- `55`-part First-Article Machining & RFQ Tolerance Pack: [`docs/concept_c_rev211_rfq_pack.md`](concept_c_rev211_rfq_pack.md) & [`docs/concept_c_rev211_rfq_pack.json`](concept_c_rev211_rfq_pack.json)",
        "- `G6` detail-drawing & bench-protocol pack: [`docs/concept_c_rev26_g6_detail_pack.md`](concept_c_rev26_g6_detail_pack.md)",
        "- Physical bench acceptance test cards (`G2–G15`): [`docs/concept_c_rev211_bench_test_cards.md`](concept_c_rev211_bench_test_cards.md)",
        "",
    ])
    return "\n".join(lines)


def main() -> int:
    audit = build_tolerance_stackup()
    inv = verify_stackup_invariants(audit)
    if not inv["passed"]:
        print(f"FAIL: Tolerance stack-up invariants failed: {inv}", file=sys.stderr)
        return 1
    OUT_JSON.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
    md = render_markdown(audit, inv)
    OUT_MD.write_text(md, encoding="utf-8")
    bs = audit["belt_and_idler_nonlinear_stack"]
    print(
        f"OK: Wrote Concept C-Rev2.11 tolerance stack-up ({audit['linear_stack_count']}/11 linear WC+RSS PASS, "
        f"belt WC travel={bs['wc_combined_belt_plus_cd_travel_mm']:.3f} mm <= {bs['recommended_g6_bracket_slot_travel_mm']:.2f} mm, "
        f"{inv['checks_passed']}/{inv['checks_total']} invariants PASS) -> "
        f"{OUT_JSON.relative_to(REPO_ROOT)} & {OUT_MD.relative_to(REPO_ROOT)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
