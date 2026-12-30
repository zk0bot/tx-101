# SPDX-License-Identifier: Apache-2.0
"""G6/G10 zero-CNC tolerance stack-up & HTD-3M-324 center-distance sensitivity audit.

Pure Python stdlib (zero third-party runtime deps). Quantifies worst-case (WC)
and root-sum-square (RSS) mechanical fits across SendCutSend-class sheet metal,
laser cutting, press-brake bending, and FDM parts before cutting Gate G6 metal:
  1. turret_tab_mortise_width & turret_tab_mortise_thickness (base <-> side cheek)
  2. j4_bridge_in_clevis_width (inverted-U dorsal bridge inside +120 deg clevis)
  3. f2_cover_m3_clamp_stack (2.54 + 1.60 TPU + 2.54 + washer + DIN 985 nyloc)
  4. htd3m_324_center_distance_sensitivity (dL/dC, slack vs 8.0 mm slot, >= 6T mesh)
  5. witness_pin_m3_angular_error (exact G6 witness radii vs 1.0 deg HomingConfig)
  6. bearing_laser_bore_fit_advisory (6808-2RS 52 mm & F688-2RS 16 mm vs ±0.13 mm)

SIM_SCREENING_ONLY: Actual laser kerf, bend K-factor, and sheet gauge tolerances
must be confirmed on the selected fab shop's published spec before freezing G6.
Zero invented SKUs or prices.

Usage:
    python software/tx101_tolerance_stackup.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Sequence

# --- Nominal TX-101 G6 Dimensions (cad/tx101_rc2_g6_proto.py, cad/tx101_belt_access_cover.py) ---
LASER_TOL_MM = 0.13             # Typical ±0.005" (±0.127 mm) laser edge tolerance
BEND_FLANGE_TOL_MM = 0.25       # Typical press-brake ±0.010" flange position tolerance
SHEET_6061_GAUGE_TOL_MM = 0.13  # 0.187" (4.75 mm) rolled plate thickness band
SHEET_5052_GAUGE_TOL_MM = 0.08  # 0.100" (2.54 mm) aluminum sheet thickness band
FDM_Z_TOL_MM = 0.15             # FDM TPU gasket thickness variation

BELT_PITCH_MM = 3.0
BELT_NOMINAL_MM = 324.0
Z_LARGE = 36
Z_SMALL = 24
CENTER_NOMINAL_MM = 116.0
TENSIONER_STROKE_MM = 8.0
HTD_MIN_TEETH = 6.0

WITNESS_RADII_MM: dict[str, float] = {
    "j1_base": 42.0,
    "j2_cheek": 23.0,  # Updated from 20.0 -> 23.0 mm in G6 CAD (0.947° WC < 1.0°)
    "upper_channel": math.hypot(116.0 * 0.22, 32.0 * (0.34 - 0.56)),
    "forearm_channel": math.hypot(135.0 * 0.22, 28.0 * (0.34 - 0.56)),
}
HOMING_MAX_WITNESS_DEG = 1.0


@dataclass(frozen=True)
class StackTerm:
    name: str
    nominal_mm: float
    tol_mm: float
    sign: float = 1.0  # +1 adds to gap/length, -1 subtracts


@dataclass(frozen=True)
class StackResult:
    name: str
    nominal_mm: float
    wc_tol_mm: float
    rss_tol_mm: float
    wc_min_mm: float
    wc_max_mm: float
    rss_min_mm: float
    rss_max_mm: float
    wc_passes: bool
    rss_passes: bool
    note: str


def evaluate_stack(
    name: str,
    terms: Sequence[StackTerm],
    *,
    min_required_mm: float = 0.0,
    max_required_mm: float | None = None,
    note: str = "",
) -> StackResult:
    nom = sum(t.sign * t.nominal_mm for t in terms)
    wc = sum(abs(t.tol_mm) for t in terms)
    rss = math.sqrt(sum(t.tol_mm * t.tol_mm for t in terms))
    wc_lo, wc_hi = nom - wc, nom + wc
    rss_lo, rss_hi = nom - rss, nom + rss
    wc_ok = wc_lo >= min_required_mm and (max_required_mm is None or wc_hi <= max_required_mm)
    rss_ok = rss_lo >= min_required_mm and (max_required_mm is None or rss_hi <= max_required_mm)
    return StackResult(
        name=name,
        nominal_mm=round(nom, 4),
        wc_tol_mm=round(wc, 4),
        rss_tol_mm=round(rss, 4),
        wc_min_mm=round(wc_lo, 4),
        wc_max_mm=round(wc_hi, 4),
        rss_min_mm=round(rss_lo, 4),
        rss_max_mm=round(rss_hi, 4),
        wc_passes=wc_ok,
        rss_passes=rss_ok,
        note=note,
    )


def belt_length_mm(center_mm: float, z_large: int = Z_LARGE, z_small: int = Z_SMALL, pitch_mm: float = BELT_PITCH_MM) -> float:
    d_l = z_large * pitch_mm / math.pi
    d_s = z_small * pitch_mm / math.pi
    r_diff = 0.5 * (d_l - d_s)
    if center_mm <= r_diff:
        raise ValueError("center_mm must exceed pulley radius difference")
    return (
        2.0 * math.sqrt(center_mm * center_mm - r_diff * r_diff)
        + 0.5 * math.pi * (d_l + d_s)
        + (d_l - d_s) * math.asin(r_diff / center_mm)
    )


def teeth_in_mesh_small(center_mm: float, z_large: int = Z_LARGE, z_small: int = Z_SMALL, pitch_mm: float = BELT_PITCH_MM) -> float:
    d_l = z_large * pitch_mm / math.pi
    d_s = z_small * pitch_mm / math.pi
    wrap_rad = math.pi - 2.0 * math.asin((d_l - d_s) / (2.0 * center_mm))
    return z_small * (wrap_rad / (2.0 * math.pi))


def audit_belt_center_sensitivity(delta_c_mm: float = 0.50) -> dict:
    """Evaluate HTD-3M-324 loop length, slack, and small-pulley mesh vs. ΔC."""
    l_nom = belt_length_mm(CENTER_NOMINAL_MM)
    l_lo = belt_length_mm(CENTER_NOMINAL_MM - delta_c_mm)
    l_hi = belt_length_mm(CENTER_NOMINAL_MM + delta_c_mm)
    dl_dc = (l_hi - l_lo) / (2.0 * delta_c_mm)
    # Center distance where nominal 324.0 mm belt sits taut (bisection)
    lo, hi = CENTER_NOMINAL_MM, CENTER_NOMINAL_MM + 6.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if belt_length_mm(mid) < BELT_NOMINAL_MM:
            lo = mid
        else:
            hi = mid
    c_taut = 0.5 * (lo + hi)
    takeup_needed = c_taut - CENTER_NOMINAL_MM
    teeth_min = teeth_in_mesh_small(CENTER_NOMINAL_MM + delta_c_mm)
    return {
        "center_nominal_mm": CENTER_NOMINAL_MM,
        "delta_c_mm": delta_c_mm,
        "loop_at_nominal_mm": round(l_nom, 3),
        "nominal_slack_mm": round(BELT_NOMINAL_MM - l_nom, 3),
        "dl_per_dc": round(dl_dc, 4),
        "loop_span_mm": [round(l_lo, 3), round(l_hi, 3)],
        "taut_center_for_324_mm": round(c_taut, 3),
        "takeup_required_mm": round(takeup_needed, 3),
        "tensioner_stroke_mm": TENSIONER_STROKE_MM,
        "fits_tensioner_stroke": (takeup_needed + delta_c_mm) <= TENSIONER_STROKE_MM,
        "min_teeth_in_mesh_small": round(teeth_min, 2),
        "meets_htd_6t_min": teeth_min >= HTD_MIN_TEETH,
    }


def audit_witness_pin_angular_error(
    key_af_min_mm: float = 2.95,
    hole_nom_mm: float = 3.20,
    hole_tol_mm: float = LASER_TOL_MM,
    max_witness_deg: float = HOMING_MAX_WITNESS_DEG,
) -> dict[str, dict]:
    """Worst-case radial slop -> angular homing error (deg) at each G6 witness radius."""
    max_gap_mm = (hole_nom_mm + hole_tol_mm) - key_af_min_mm
    # Two mating plates can shift by full diametral gap -> conservative angular bound
    out: dict[str, dict] = {}
    for joint, r_mm in WITNESS_RADII_MM.items():
        err_deg = math.degrees(math.atan2(max_gap_mm, r_mm))
        out[joint] = {
            "radius_mm": round(r_mm, 3),
            "max_diametral_gap_mm": round(max_gap_mm, 3),
            "wc_angular_error_deg": round(err_deg, 3),
            "within_1deg_limit": err_deg <= max_witness_deg,
        }
    return out


def build_tolerance_audit() -> dict:
    """Run all 6 zero-CNC TX-101 tolerance stack-up & fit checks."""
    stacks = [
        evaluate_stack(
            "turret_tab_mortise_width_clearance",
            [
                StackTerm("mortise_width", 14.30, LASER_TOL_MM, +1.0),
                StackTerm("tab_width", 14.00, LASER_TOL_MM, -1.0),
            ],
            min_required_mm=0.0,
            note="Clear even at worst-case (+0.04 mm min); ready for self-jigging dry-fit.",
        ),
        evaluate_stack(
            "turret_tab_mortise_thickness_clearance",
            [
                StackTerm("mortise_slot_w", 5.05, LASER_TOL_MM, +1.0),
                StackTerm("plate_0p187_t", 4.75, SHEET_6061_GAUGE_TOL_MM, -1.0),
            ],
            min_required_mm=0.0,
            note="Clear even at worst-case (+0.04 mm min); confirm shop 0.187 in plate tolerance.",
        ),
        evaluate_stack(
            "j4_bridge_in_clevis_total_clearance",
            [
                StackTerm("clevis_inner_web", 48.0 - 2.0 * 2.54, math.hypot(LASER_TOL_MM, 2.0 * BEND_FLANGE_TOL_MM), +1.0),
                StackTerm("bridge_outer_web", 41.82, math.hypot(LASER_TOL_MM, 2.0 * BEND_FLANGE_TOL_MM), -1.0),
            ],
            min_required_mm=0.0,
            note="Updated +0.55 mm/side clearance clears press-brake drift even at worst-case (+0.067 mm min); shim M3 side bolts if loose.",
        ),
        evaluate_stack(
            "f2_cover_m3x10_thread_protrusion",
            [
                StackTerm("m3x10_length", 10.0, 0.15, +1.0),
                StackTerm("forearm_wall", 2.54, SHEET_5052_GAUGE_TOL_MM, -1.0),
                StackTerm("tpu_gasket", 1.60, FDM_Z_TOL_MM, -1.0),
                StackTerm("cover_wall", 2.54, SHEET_5052_GAUGE_TOL_MM, -1.0),
                StackTerm("din125_washer", 0.50, 0.05, -1.0),
                StackTerm("din985_nyloc", 4.00, 0.15, -1.0),
            ],
            min_required_mm=0.0,
            note="M3x10 is TOO SHORT (fails nyloc engagement) — banned for F2 gasketed cover.",
        ),
        evaluate_stack(
            "f2_cover_m3x12_thread_protrusion",
            [
                StackTerm("m3x12_length", 12.0, 0.15, +1.0),
                StackTerm("forearm_wall", 2.54, SHEET_5052_GAUGE_TOL_MM, -1.0),
                StackTerm("tpu_gasket", 1.60, FDM_Z_TOL_MM, -1.0),
                StackTerm("cover_wall", 2.54, SHEET_5052_GAUGE_TOL_MM, -1.0),
                StackTerm("din125_washer", 0.50, 0.05, -1.0),
                StackTerm("din985_nyloc", 4.00, 0.15, -1.0),
            ],
            min_required_mm=0.2,
            note="M3x12 passes RSS (+0.53 mm min) and stays positive WC (+0.16 mm), just shy of 0.20 mm extra thread — use M3x14 if adding a second washer.",
        ),
    ]

    bearings = {
        "6808_2rs_52mm_laser_bore": {
            "nominal_od_mm": 52.0,
            "laser_tol_mm": LASER_TOL_MM,
            "iso_h7_tol_mm": [0.0, 0.030],
            "laser_meets_h7_press_fit": False,
            "remedy": "Specify slight undersize laser bore (-0.3 mm) + ream/bore, or slip-fit + retaining compound / printed locator sleeve.",
        },
        "f688_2rs_16mm_laser_bore": {
            "nominal_od_mm": 16.0,
            "laser_tol_mm": LASER_TOL_MM,
            "iso_h7_tol_mm": [0.0, 0.018],
            "laser_meets_h7_press_fit": False,
            "remedy": "Use flanged F688-2RS axial retention + shim/retaining compound; never assume raw laser cut gives H7 press fit.",
        },
    }

    return {
        "status": "SIM_SCREENING_ONLY",
        "gate": "OPEN_GATES_G6_G10",
        "stacks": [asdict(s) for s in stacks],
        "htd3m_324_sensitivity": audit_belt_center_sensitivity(delta_c_mm=0.50),
        "witness_pin_angular_error": audit_witness_pin_angular_error(),
        "bearing_bore_advisory": bearings,
    }


def main() -> int:
    print(json.dumps(build_tolerance_audit(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
