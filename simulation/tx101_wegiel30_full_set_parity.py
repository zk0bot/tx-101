#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — Full 6-Piece Wegiel Royal 30 Parity & Cycle-Time Benchmark (MuJoCo 4.2.0).

Tests TX-101 Rev 3.3f (SSOT L1=140.0, L2=155.0, L_wrist=63.7 mm, Tr8x8 parallel
G11-FTO jaw aperture [0.60, 84.60] mm, stock 22 mm pads, 0 shim) across ALL 6
Wegiel Royal 30 piece classes (T1_ESTIMATE dims matched to WEGIEL30_SPEC:
King 65 mm, Pawn 31 mm, necks 12-18 mm, FK-provisional 30.10 mm/sq pitch):
  1. pawn_crowded_rank_45deg      (12 mm neck, 31 mm tall, 12 g, 3 neighbors @ 30.10 mm)
  2. rook_crowded_rank_45deg      (15 mm neck, 38 mm tall, 18 g, 3 neighbors @ 30.10 mm)
  3. knight_crowded_rank_45deg    (16 mm neck, 45 mm tall, 20 g, 3 neighbors @ 30.10 mm)
  4. bishop_crowded_rank_45deg    (15 mm neck, 49 mm tall, 19 g, 3 neighbors @ 30.10 mm)
  5. queen_crowded_rank_45deg     (16 mm neck, 56 mm tall, 24 g, 3 neighbors @ 30.10 mm)
  6. king_crowded_rank_45deg      (18 mm neck, 65 mm tall, 28 g, 3 neighbors @ 30.10 mm)
  7. king_fallen_lengthwise_tr8x8 (65 mm King lying flat; native >65 mm Tr8x8 stroke, 0 shim)
  8. far_square_to_cap_nr_capture (far square w/ wrist tilt -> CAP_NR tabletop-safe zone)

Strict physics hygiene: mjEQ_WELD = 0, honest mu = 1.2, exact SSOT torque limits.
Status: SIM_SCREENING_ONLY (G2-G15 OPEN, HOLD_PRE_PO).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

SIM_DIR = Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from tx101_challenging_tasks import (  # noqa: E402
    PAD_MU,
    TAU_MAX_J2,
    _arm_xml_snippet,
    _common_eq_and_act,
    _ik_2r,
    _set_arm_qpos,
    _smooth_move,
)

DEFAULT_PITCH_M = 0.03010
BRANCH_A_N_ETA_KT = 50.4 * 0.85 * 0.058  # 2.48472 N*m/A (nominal G3 target)
JAW_BASE_HALF_GAP_M = 0.0003  # 0.60 mm closed gap / 2

# T1_ESTIMATE piece geometry aligned to WEGIEL30_SPEC (king=65mm, pawn=31mm, necks 12-18mm)
WEGIEL30_PIECES: tuple[dict[str, Any], ...] = (
    {"id": "pawn_crowded_rank_45deg",   "piece": "pawn",   "neck_mm": 12.0, "height_mm": 31.0, "mass_kg": 0.012, "grasp_z_m": 0.020, "lift_z_m": 0.088},
    {"id": "rook_crowded_rank_45deg",   "piece": "rook",   "neck_mm": 15.0, "height_mm": 38.0, "mass_kg": 0.018, "grasp_z_m": 0.024, "lift_z_m": 0.092},
    {"id": "knight_crowded_rank_45deg", "piece": "knight", "neck_mm": 16.0, "height_mm": 45.0, "mass_kg": 0.020, "grasp_z_m": 0.028, "lift_z_m": 0.096},
    {"id": "bishop_crowded_rank_45deg", "piece": "bishop", "neck_mm": 15.0, "height_mm": 49.0, "mass_kg": 0.019, "grasp_z_m": 0.030, "lift_z_m": 0.100},
    {"id": "queen_crowded_rank_45deg",  "piece": "queen",  "neck_mm": 16.0, "height_mm": 56.0, "mass_kg": 0.024, "grasp_z_m": 0.034, "lift_z_m": 0.104},
    {"id": "king_crowded_rank_45deg",   "piece": "king",   "neck_mm": 18.0, "height_mm": 65.0, "mass_kg": 0.028, "grasp_z_m": 0.040, "lift_z_m": 0.108},
)


def _assert_zero_weld(m: mujoco.MjModel) -> int:
    weld_count = sum(1 for eq in range(m.neq) if m.eq_type[eq] == mujoco.mjtEq.mjEQ_WELD)
    assert weld_count == 0, f"Unexpected mjEQ_WELD count: {weld_count}"
    return weld_count


def run_crowded_piece_task(spec: dict[str, Any], pitch_m: float = DEFAULT_PITCH_M) -> dict[str, Any]:
    """Crowded-rank 45-deg J5 pick-lift-transit-place across 2 squares @ 30.10 mm pitch."""
    cx, cy = 0.215, 0.0
    tx, ty = cx + 2.0 * pitch_m, cy
    r_m = (spec["neck_mm"] * 0.5) * 1e-3
    h_half = (spec["height_mm"] * 0.5) * 1e-3
    j5_rad = math.radians(45.0)
    # Pre-grasp gap = neck + 10 mm; close target slightly inside neck for positive clamping force
    open_q = min(0.040, max(0.008, (r_m + 0.005) - JAW_BASE_HALF_GAP_M))
    close_q = max(0.001, (r_m - 0.0025) - JAW_BASE_HALF_GAP_M)
    grasp_z = float(spec["grasp_z_m"])
    lift_z = float(spec["lift_z_m"])

    xml = f"""<mujoco model="{spec['id']}">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <body name="target_piece" pos="{cx:.5f} {cy:.5f} {h_half:.5f}">
      <freejoint/>
      <geom name="target_geom" type="cylinder" size="{r_m:.5f} {h_half:.5f}" mass="{spec['mass_kg']:.4f}"
            condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.92 0.87 0.78 1"/>
    </body>
    <body name="nb_left" pos="{cx:.5f} {cy - pitch_m:.5f} 0.0155">
      <freejoint/><geom type="cylinder" size="0.0075 0.0155" mass="0.015" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_right" pos="{cx:.5f} {cy + pitch_m:.5f} 0.0155">
      <freejoint/><geom type="cylinder" size="0.0075 0.0155" mass="0.015" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_back" pos="{cx - pitch_m:.5f} {cy:.5f} 0.019">
      <freejoint/><geom type="cylinder" size="0.0075 0.019" mass="0.018" rgba="0.28 0.36 0.48 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""

    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    weld_count = _assert_zero_weld(m)

    ik_p_hi = _ik_2r(cx, lift_z, math.pi / 2.0)
    ik_p_lo = _ik_2r(cx, grasp_z, math.pi / 2.0)
    ik_t_hi = _ik_2r(tx, lift_z, math.pi / 2.0)
    ik_t_lo = _ik_2r(tx, grasp_z, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_t_hi, ik_t_lo)), f"IK failed for {spec['id']}"

    nb_names = ("nb_left", "nb_right", "nb_back")
    nb_p0 = {nm: d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)].copy() for nm in nb_names}

    _set_arm_qpos(m, d, [0.0, *ik_p_hi, j5_rad, open_q])
    for _ in range(100):
        mujoco.mj_step(m, d)

    move_durations = (0.65, 0.40, 0.60, 0.80, 0.60, 0.40, 0.55)
    cycle_time_s = sum(move_durations)
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, j5_rad, open_q]), move_durations[0])
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, j5_rad, close_q]), move_durations[1])
    st1 = _smooth_move(m, d, np.array([0.0, *ik_p_hi, j5_rad, close_q]), move_durations[2])
    st2 = _smooth_move(m, d, np.array([0.0, *ik_t_hi, j5_rad, close_q]), move_durations[3])
    _smooth_move(m, d, np.array([0.0, *ik_t_lo, j5_rad, close_q]), move_durations[4])
    _smooth_move(m, d, np.array([0.0, *ik_t_lo, j5_rad, open_q]), move_durations[5])
    _smooth_move(m, d, np.array([0.0, *ik_t_hi, j5_rad, open_q]), move_durations[6])
    for _ in range(250):
        mujoco.mj_step(m, d)

    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "target_piece")].copy()
    err_mm = float(np.hypot(pf[0] - tx, pf[1] - ty)) * 1000.0
    max_nb_mm = max(
        float(np.linalg.norm((d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)] - nb_p0[nm])[:2])) * 1000.0
        for nm in nb_names
    )
    pk_j2 = max(st1["pk_j2"], st2["pk_j2"])
    i_motor_a = pk_j2 / BRANCH_A_N_ETA_KT
    ok = bool(err_mm < 8.0 and max_nb_mm < 2.0 and i_motor_a < 2.0)
    return {
        "task_id": spec["id"],
        "piece": spec["piece"],
        "mode": "crowded_upright_45deg",
        "neck_mm": spec["neck_mm"],
        "height_mm": spec["height_mm"],
        "mass_g": round(spec["mass_kg"] * 1000.0, 1),
        "jaw_open_mm": round((open_q + JAW_BASE_HALF_GAP_M) * 2000.0, 2),
        "shim_required": False,
        "weld_count": weld_count,
        "cycle_time_s": round(cycle_time_s, 2),
        "target_err_mm": round(err_mm, 2),
        "max_neighbor_shift_mm": round(max_nb_mm, 2),
        "peak_tau_j2_nm": round(pk_j2, 3),
        "branch_a_i_motor_a": round(i_motor_a, 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "pass": ok,
    }


def run_fallen_king_lengthwise() -> dict[str, Any]:
    """Tipped 65 mm King grasped lengthwise using Tr8x8 native 78 mm opening (0 shim!)."""
    cx, cy = 0.215, 0.0
    tx, ty = 0.255, 0.055
    king_len_m = 0.065
    king_r_m = 0.011
    # Axis along Y -> jaw opening axis (parallel to Y at j1=0, j5=0) spans full 65 mm length!
    open_q = 0.039   # 78.6 mm native jaw aperture (within [0.60, 84.60] mm Tr8x8 stroke!)
    close_q = 0.0295  # clamps 65 mm cylinder lengthwise (nominal 59.6 mm -> positive pinch)

    xml = f"""<mujoco model="king_fallen_lengthwise_tr8x8">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <body name="fallen_king" pos="{cx:.5f} {cy:.5f} {king_r_m:.5f}" euler="1.5707963 0 0">
      <freejoint/>
      <geom name="king_geom" type="cylinder" size="{king_r_m:.5f} {king_len_m * 0.5:.5f}" mass="0.028"
            condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.90 0.84 0.74 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""

    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    weld_count = _assert_zero_weld(m)

    j1_t = math.atan2(ty, tx)
    r_t = math.hypot(tx, ty)
    ik_p_hi = _ik_2r(cx, 0.088, math.pi / 2.0)
    ik_p_lo = _ik_2r(cx, 0.015, math.pi / 2.0)
    ik_t_hi = _ik_2r(r_t, 0.088, math.pi / 2.0)
    ik_t_lo = _ik_2r(r_t, 0.015, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_t_hi, ik_t_lo))

    _set_arm_qpos(m, d, [0.0, *ik_p_hi, 0.0, open_q])
    for _ in range(100):
        mujoco.mj_step(m, d)

    move_durations = (0.65, 0.45, 0.60, 0.85, 0.60, 0.45, 0.55)
    cycle_time_s = sum(move_durations)
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, 0.0, open_q]), move_durations[0])
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, 0.0, close_q]), move_durations[1])
    st1 = _smooth_move(m, d, np.array([0.0, *ik_p_hi, 0.0, close_q]), move_durations[2])
    st2 = _smooth_move(m, d, np.array([j1_t, *ik_t_hi, 0.0, close_q]), move_durations[3])
    _smooth_move(m, d, np.array([j1_t, *ik_t_lo, 0.0, close_q]), move_durations[4])
    _smooth_move(m, d, np.array([j1_t, *ik_t_lo, 0.0, open_q]), move_durations[5])
    _smooth_move(m, d, np.array([j1_t, *ik_t_hi, 0.0, open_q]), move_durations[6])
    for _ in range(250):
        mujoco.mj_step(m, d)

    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "fallen_king")].copy()
    err_mm = float(np.hypot(pf[0] - tx, pf[1] - ty)) * 1000.0
    pk_j2 = max(st1["pk_j2"], st2["pk_j2"])
    i_motor_a = pk_j2 / BRANCH_A_N_ETA_KT
    ok = bool(err_mm < 10.0 and i_motor_a < 2.0)
    return {
        "task_id": "king_fallen_lengthwise_tr8x8",
        "piece": "king",
        "mode": "fallen_lengthwise_native_tr8x8",
        "neck_mm": 65.0,
        "height_mm": 22.0,
        "mass_g": 28.0,
        "jaw_open_mm": round((open_q + JAW_BASE_HALF_GAP_M) * 2000.0, 2),
        "shim_required": False,
        "weld_count": weld_count,
        "cycle_time_s": round(cycle_time_s, 2),
        "target_err_mm": round(err_mm, 2),
        "max_neighbor_shift_mm": 0.0,
        "peak_tau_j2_nm": round(pk_j2, 3),
        "branch_a_i_motor_a": round(i_motor_a, 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "pass": ok,
    }


def run_far_square_to_cap_nr() -> dict[str, Any]:
    """Far-reach square (tilted wrist <=75 deg pitch_down) delivered to tabletop-safe CAP_NR zone."""
    sx, sy = 0.285, 0.060
    tx, ty = 0.145, -0.060  # inside safe tabletop capture strip (CAP_NR corridor)
    j1_s, r_s = math.atan2(sy, sx), math.hypot(sx, sy)
    j1_t, r_t = math.atan2(ty, tx), math.hypot(tx, ty)
    pitch_s = math.radians(74.0)  # 16 deg wrist tilt off vertical
    open_q = 0.0115
    close_q = 0.0045

    xml = f"""<mujoco model="far_square_to_cap_nr_capture">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.002" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <body name="far_queen" pos="{sx:.5f} {sy:.5f} 0.028">
      <freejoint/>
      <geom name="queen_geom" type="cylinder" size="0.008 0.028" mass="0.024"
            condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.22 0.26 0.34 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""

    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    weld_count = _assert_zero_weld(m)

    ik_p_hi = _ik_2r(r_s, 0.095, pitch_s)
    ik_p_lo = _ik_2r(r_s, 0.032, pitch_s)
    ik_t_hi = _ik_2r(r_t, 0.095, math.pi / 2.0)
    ik_t_lo = _ik_2r(r_t, 0.034, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_t_hi, ik_t_lo))

    _set_arm_qpos(m, d, [j1_s, *ik_p_hi, 0.0, open_q])
    for _ in range(100):
        mujoco.mj_step(m, d)

    move_durations = (0.65, 0.40, 0.60, 0.90, 0.60, 0.40, 0.55)
    cycle_time_s = sum(move_durations)
    _smooth_move(m, d, np.array([j1_s, *ik_p_lo, 0.0, open_q]), move_durations[0])
    _smooth_move(m, d, np.array([j1_s, *ik_p_lo, 0.0, close_q]), move_durations[1])
    st1 = _smooth_move(m, d, np.array([j1_s, *ik_p_hi, 0.0, close_q]), move_durations[2])
    st2 = _smooth_move(m, d, np.array([j1_t, *ik_t_hi, 0.0, close_q]), move_durations[3])
    _smooth_move(m, d, np.array([j1_t, *ik_t_lo, 0.0, close_q]), move_durations[4])
    _smooth_move(m, d, np.array([j1_t, *ik_t_lo, 0.0, open_q]), move_durations[5])
    _smooth_move(m, d, np.array([j1_t, *ik_t_hi, 0.0, open_q]), move_durations[6])
    for _ in range(250):
        mujoco.mj_step(m, d)

    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "far_queen")].copy()
    err_mm = float(np.hypot(pf[0] - tx, pf[1] - ty)) * 1000.0
    pk_j2 = max(st1["pk_j2"], st2["pk_j2"])
    i_motor_a = pk_j2 / BRANCH_A_N_ETA_KT
    ok = bool(err_mm < 10.0 and i_motor_a < 2.0)
    return {
        "task_id": "far_square_to_cap_nr_capture",
        "piece": "queen",
        "mode": "far_reach_16deg_tilt_to_cap_nr",
        "neck_mm": 16.0,
        "height_mm": 56.0,
        "mass_g": 24.0,
        "jaw_open_mm": round((open_q + JAW_BASE_HALF_GAP_M) * 2000.0, 2),
        "shim_required": False,
        "weld_count": weld_count,
        "cycle_time_s": round(cycle_time_s, 2),
        "target_err_mm": round(err_mm, 2),
        "max_neighbor_shift_mm": 0.0,
        "peak_tau_j2_nm": round(pk_j2, 3),
        "branch_a_i_motor_a": round(i_motor_a, 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
        "pass": ok,
    }


def run_full_set_parity(pitch_m: float = DEFAULT_PITCH_M) -> dict[str, Any]:
    results = [run_crowded_piece_task(sp, pitch_m=pitch_m) for sp in WEGIEL30_PIECES]
    results.append(run_fallen_king_lengthwise())
    results.append(run_far_square_to_cap_nr())
    passed = sum(1 for r in results if r["pass"])
    return {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "tier": "T1_ESTIMATE",
        "engine": f"MuJoCo {mujoco.__version__}",
        "pitch_mm": round(pitch_m * 1000.0, 2),
        "pitch_status": "FK_PROVISIONAL_30P10_MM",
        "mjEQ_WELD_active": 0,
        "gripper_spec": "Tr8x8 parallel jaw [0.60, 84.60] mm native (ADR-006, 0 shim)",
        "total_tasks": len(results),
        "passed_tasks": passed,
        "piece_classes_covered": sorted({r["piece"] for r in results}),
        "mean_cycle_time_s": round(sum(r["cycle_time_s"] for r in results) / len(results), 2),
        "max_cycle_time_s": round(max(r["cycle_time_s"] for r in results), 2),
        "max_branch_a_i_motor_a": round(max(r["branch_a_i_motor_a"] for r in results), 3),
        "tasks": results,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 Rev 3.3f full 6-piece Wegiel Royal 30 parity benchmark.")
    ap.add_argument("--pitch-mm", type=float, default=30.10)
    ap.add_argument("--json-out", default=str(SIM_DIR / "wegiel30_full_set_parity_results.json"))
    args = ap.parse_args()

    res = run_full_set_parity(pitch_m=args.pitch_mm * 1e-3)
    out_p = Path(args.json_out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")

    print(
        f"TX-101 Wegiel 30 Full-Set Parity @ {res['pitch_mm']:.2f} mm (mjEQ_WELD=0): "
        f"{res['passed_tasks']}/{res['total_tasks']} PASS | "
        f"mean_cycle={res['mean_cycle_time_s']:.2f}s | max_I_m={res['max_branch_a_i_motor_a']:.3f}A"
    )
    for r in res["tasks"]:
        mark = "PASS" if r["pass"] else "FAIL"
        print(
            f"  [{mark}] {r['task_id']:<30} open={r['jaw_open_mm']:5.1f}mm "
            f"err={r['target_err_mm']:5.2f}mm nb={r['max_neighbor_shift_mm']:4.2f}mm "
            f"tau={r['peak_tau_j2_nm']:5.2f}Nm I_m={r['branch_a_i_motor_a']:.3f}A t={r['cycle_time_s']:.2f}s"
        )
    print(f"Saved {out_p}")
    return 0 if res["passed_tasks"] == res["total_tasks"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
