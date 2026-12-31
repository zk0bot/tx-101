#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — Wegiel Royal 30 Gate 3b Pocket-Offset Sensitivity Sweep (MuJoCo 4.2.0).

Directly inspired by physical SO-101 Sim Twin v2.1 Gate 3b (FAIL 0/15 on +1.5 mm
tape/pocket offset sensitivity). Tests TX-101's symmetric Tr8x8 parallel G11-FTO
jaws across lateral (dy) and radial (dx) centering offsets at the FK-verified
30.10 mm/sq Wegiel Royal 30 pitch (still tagged PROVISIONAL_ESTIMATE pending
2-corner a1->a8 fingertip check & optional scale weigh).

Strict physics hygiene: mjEQ_WELD = 0, exact SSOT limits, honest mu = 1.2.
Status: SIM_SCREENING_ONLY (G2-G15 OPEN, HOLD_PRE_PO).

Usage:
    python simulation/tx101_wegiel30_pocket_offset_sweep.py --json-out simulation/wegiel30_pocket_offset_results.json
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

from tx101_challenging_tasks import (
    PAD_MU,
    TAU_MAX_J2,
    _arm_xml_snippet,
    _common_eq_and_act,
    _ik_2r,
    _set_arm_qpos,
    _smooth_move,
)

DEFAULT_PITCH_M = 0.03010  # Encoder-FK verified 30.10 mm/sq (HF a796acc9, provisional)
DEFAULT_DY_OFFSETS_MM = (-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0)
DEFAULT_DX_OFFSETS_MM = (-1.5, 1.5)


def run_single_offset_trial(
    *,
    dx_mm: float = 0.0,
    dy_mm: float = 0.0,
    j5_deg: float = 0.0,
    pitch_m: float = DEFAULT_PITCH_M,
) -> dict[str, Any]:
    """Run one zero-weld crowded-rank Wegiel 30 pick-and-place with (dx, dy) target offset."""
    cx, cy = 0.220, 0.0
    tx, ty = cx + 2.0 * pitch_m, cy
    px, py = cx + dx_mm * 1e-3, cy + dy_mm * 1e-3
    j5_ang = math.radians(j5_deg)
    open_q = 0.0115  # 25.6 mm pre-grasp gap around 16 mm collar (stock G11-FTO)

    xml = f"""<mujoco model="wegiel30_pocket_offset">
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
    <body name="target_piece" pos="{px:.5f} {py:.5f} 0.019">
      <freejoint/>
      <geom name="target_geom" type="cylinder" size="0.008 0.019" mass="0.025"
            condim="3" friction="{PAD_MU} 0.02 0.01" rgba="0.92 0.87 0.78 1"/>
    </body>
    <body name="nb_left" pos="{cx:.5f} {cy - pitch_m:.5f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_right" pos="{cx:.5f} {cy + pitch_m:.5f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_back" pos="{cx - pitch_m:.5f} {cy:.5f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    {_arm_xml_snippet()}
  </worldbody>
  {_common_eq_and_act()}
</mujoco>"""

    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # Strict zero-weld check (only mjEQ_JOINT jaw coupler allowed)
    weld_count = sum(
        1 for eq in range(m.neq)
        if m.eq_type[eq] == mujoco.mjtEq.mjEQ_WELD
    )
    assert weld_count == 0, f"Unexpected mjEQ_WELD count: {weld_count}"

    ik_p_hi = _ik_2r(cx, 0.085, math.pi / 2.0)
    ik_p_lo = _ik_2r(cx, 0.032, math.pi / 2.0)
    ik_t_hi = _ik_2r(tx, 0.085, math.pi / 2.0)
    ik_t_lo = _ik_2r(tx, 0.032, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_t_hi, ik_t_lo))

    nb_names = ("nb_left", "nb_right", "nb_back")
    nb_p0 = {nm: d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)].copy() for nm in nb_names}

    _set_arm_qpos(m, d, [0.0, *ik_p_hi, j5_ang, open_q])
    for _ in range(120):
        mujoco.mj_step(m, d)
    move_durations_s = (0.7, 0.45, 0.65, 0.85, 0.65, 0.45, 0.55)
    cycle_time_s = sum(move_durations_s)
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, j5_ang, open_q]), move_durations_s[0])
    _smooth_move(m, d, np.array([0.0, *ik_p_lo, j5_ang, 0.004]), move_durations_s[1])
    st1 = _smooth_move(m, d, np.array([0.0, *ik_p_hi, j5_ang, 0.004]), move_durations_s[2])
    st2 = _smooth_move(m, d, np.array([0.0, *ik_t_hi, j5_ang, 0.004]), move_durations_s[3])
    _smooth_move(m, d, np.array([0.0, *ik_t_lo, j5_ang, 0.004]), move_durations_s[4])
    _smooth_move(m, d, np.array([0.0, *ik_t_lo, j5_ang, open_q]), move_durations_s[5])
    _smooth_move(m, d, np.array([0.0, *ik_t_hi, j5_ang, open_q]), move_durations_s[6])
    for _ in range(300):
        mujoco.mj_step(m, d)

    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "target_piece")].copy()
    err_mm = float(np.hypot(pf[0] - tx, pf[1] - ty)) * 1000.0
    max_nb_shift_mm = max(
        float(np.linalg.norm((d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)] - nb_p0[nm])[:2])) * 1000.0
        for nm in nb_names
    )
    pk_j2 = max(st1["pk_j2"], st2["pk_j2"])
    ok = bool(err_mm < 8.0 and max_nb_shift_mm < 2.0)
    return {
        "dx_mm": round(dx_mm, 2),
        "dy_mm": round(dy_mm, 2),
        "j5_deg": round(j5_deg, 1),
        "pass": ok,
        "weld_count": weld_count,
        "cycle_time_s": round(cycle_time_s, 2),
        "target_err_mm": round(err_mm, 2),
        "max_neighbor_shift_mm": round(max_nb_shift_mm, 2),
        "peak_tau_j2_nm": round(pk_j2, 3),
        "fos_j2": round(TAU_MAX_J2 / max(1e-3, pk_j2), 2),
    }


def run_pocket_offset_sweep(pitch_m: float = DEFAULT_PITCH_M) -> dict[str, Any]:
    """Run full lateral (dy) + radial (dx) offset sweep at 0 deg and 45 deg J5."""
    trials: list[dict[str, Any]] = []
    for j5_deg in (0.0, 45.0):
        for dy_mm in DEFAULT_DY_OFFSETS_MM:
            trials.append(run_single_offset_trial(dx_mm=0.0, dy_mm=dy_mm, j5_deg=j5_deg, pitch_m=pitch_m))
        for dx_mm in DEFAULT_DX_OFFSETS_MM:
            trials.append(run_single_offset_trial(dx_mm=dx_mm, dy_mm=0.0, j5_deg=j5_deg, pitch_m=pitch_m))

    pass_n = sum(1 for t in trials if t["pass"])
    band_15 = [t for t in trials if abs(t["dy_mm"]) <= 1.5 and abs(t["dx_mm"]) <= 1.5]
    band_15_pass = sum(1 for t in band_15 if t["pass"])
    j5_0 = [t for t in trials if t["j5_deg"] == 0.0 and abs(t["dy_mm"]) <= 1.5 and abs(t["dx_mm"]) <= 1.5]
    j5_45 = [t for t in trials if t["j5_deg"] == 45.0 and abs(t["dy_mm"]) <= 1.5 and abs(t["dx_mm"]) <= 1.5]
    return {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "engine": f"MuJoCo {mujoco.__version__}",
        "pitch_mm": round(pitch_m * 1000.0, 2),
        "pitch_status": "FK_PROVISIONAL_30P10_MM",
        "mjEQ_WELD_active": 0,
        "total_trials": len(trials),
        "passed_trials": pass_n,
        "band_pm1p5mm_total": len(band_15),
        "band_pm1p5mm_passed": band_15_pass,
        "j5_0deg_pm1p5mm_passed": sum(1 for t in j5_0 if t["pass"]),
        "j5_0deg_pm1p5mm_total": len(j5_0),
        "j5_45deg_pm1p5mm_passed": sum(1 for t in j5_45 if t["pass"]),
        "j5_45deg_pm1p5mm_total": len(j5_45),
        "mean_cycle_time_s": round(sum(t["cycle_time_s"] for t in trials) / len(trials), 2),
        "max_cycle_time_s": round(max(t["cycle_time_s"] for t in trials), 2),
        "speed_parity_note": "Founder 14:32 CT extended rule: equal-or-better success AND cycle time vs SO-101 solid sim twin & real bench.",
        "so101_gate3b_ref": "FAIL 0/15 (+1.5 mm tape/pocket offset sensitivity, HF a796acc9)",
        "trials": trials,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 Wegiel 30 Gate 3b pocket-offset sweep.")
    ap.add_argument("--pitch-mm", type=float, default=30.10)
    ap.add_argument("--json-out", default=str(SIM_DIR / "wegiel30_pocket_offset_results.json"))
    args = ap.parse_args()

    res = run_pocket_offset_sweep(pitch_m=args.pitch_mm * 1e-3)
    out_p = Path(args.json_out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")

    print(
        f"TX-101 Wegiel 30 Gate 3b Sweep @ {res['pitch_mm']:.2f} mm (mjEQ_WELD=0): "
        f"{res['passed_trials']}/{res['total_trials']} total | "
        f"±1.5mm={res['band_pm1p5mm_passed']}/{res['band_pm1p5mm_total']} "
        f"(0°={res['j5_0deg_pm1p5mm_passed']}/{res['j5_0deg_pm1p5mm_total']}, "
        f"45°={res['j5_45deg_pm1p5mm_passed']}/{res['j5_45deg_pm1p5mm_total']})"
    )
    for t in res["trials"]:
        mark = "PASS" if t["pass"] else "FAIL"
        print(
            f"  [{mark}] j5={t['j5_deg']:4.0f}°  dx={t['dx_mm']:+4.1f}  dy={t['dy_mm']:+4.1f}  "
            f"err={t['target_err_mm']:5.2f}mm  nb_shift={t['max_neighbor_shift_mm']:5.2f}mm  "
            f"tau_j2={t['peak_tau_j2_nm']:5.2f}Nm"
        )
    print(f"Saved {out_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
