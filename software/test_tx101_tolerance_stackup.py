# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G6/G10 zero-CNC tolerance stack-up & belt sensitivity audit."""
from __future__ import annotations

import math

from tx101_tolerance_stackup import (
    audit_belt_center_sensitivity,
    audit_witness_pin_angular_error,
    build_tolerance_audit,
)


def test_turret_and_f2_clamp_stackups():
    rep = build_tolerance_audit()
    by_name = {s["name"]: s for s in rep["stacks"]}

    # Turret mortise width & thickness clear even at worst-case (+0.04 mm min)
    mw = by_name["turret_tab_mortise_width_clearance"]
    mt = by_name["turret_tab_mortise_thickness_clearance"]
    assert mw["wc_passes"] is True and mw["wc_min_mm"] == 0.04
    assert mt["wc_passes"] is True and mt["wc_min_mm"] == 0.04

    # Press-brake bend drift exceeds +/-0.15 mm/side nominal on J4 bridge cap!
    j4 = by_name["j4_bridge_in_clevis_total_clearance"]
    assert j4["wc_passes"] is False
    assert j4["rss_passes"] is False

    # F2 gasketed cover: M3x10 fails outright; M3x12 passes RSS (+0.53 mm) and stays positive WC (+0.16 mm)
    m10 = by_name["f2_cover_m3x10_thread_protrusion"]
    m12 = by_name["f2_cover_m3x12_thread_protrusion"]
    assert m10["wc_passes"] is False and m10["nominal_mm"] < 0.0
    assert m12["rss_passes"] is True and m12["wc_min_mm"] == 0.16 and m12["wc_passes"] is False


def test_htd3m_324_center_distance_sensitivity_and_tooth_mesh():
    b = audit_belt_center_sensitivity(delta_c_mm=0.50)
    assert math.isclose(b["loop_at_nominal_mm"], 322.283, abs_tol=0.01)
    assert math.isclose(b["dl_per_dc"], 2.0, abs_tol=0.02)
    assert b["fits_tensioner_stroke"] is True
    assert b["meets_htd_6t_min"] is True
    assert b["min_teeth_in_mesh_small"] >= 11.0


def test_witness_pin_angular_error_and_bearing_advisory():
    wit = audit_witness_pin_angular_error()
    assert wit["j1_base"]["within_1deg_limit"] is True
    # Conservative full diametral gap at shortest radius J2 (20 mm) flags >1.0 deg!
    assert wit["j2_cheek"]["radius_mm"] == 20.0
    assert wit["j2_cheek"]["wc_angular_error_deg"] > 1.0

    rep = build_tolerance_audit()
    assert rep["bearing_bore_advisory"]["6808_2rs_52mm_laser_bore"]["laser_meets_h7_press_fit"] is False
    assert rep["bearing_bore_advisory"]["f688_2rs_16mm_laser_bore"]["laser_meets_h7_press_fit"] is False
