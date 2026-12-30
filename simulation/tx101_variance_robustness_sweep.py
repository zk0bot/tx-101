#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — Perturbed-Twin Sim-to-Real Variance Robustness Sweep.

Directly answers Founder Addendum 12 (2026-12-29): quantifies how TX-101 Rev 3.3f
performs under systematic (calibratable) biases vs random physical variance in
real MuJoCo 4.2.0 zero-weld physics (no mjEQ_WELD, no disabled contacts).

Reuses the exact SSOT arm geometry and physics rules from
`simulation/tx101_challenging_tasks.py`.

Status: SIM_SCREENING_ONLY (Physical gates G2-G15 OPEN, HOLD_PRE_PO).
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT / "simulation") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "simulation"))

import tx101_challenging_tasks as ct

DEFAULT_OUT = REPO_ROOT / "simulation" / "variance_robustness_results.json"

ARM_PROFILE_SCHEMA_V1: dict[str, Any] = {
    "schema_version": "tx101_arm_profile_v1",
    "status": "TEMPLATE_PRE_HARDWARE",
    "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
    "systematic_calibrated": {
        "encoder_offset_rad": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "backlash_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "jaw_asymmetry_mm": 0.0,
        "jaw_play_mm": 0.0,
        "camera_extrinsic_rpy_xyz": {
            "overhead": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "wrist": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        },
        "control_latency_ms": 0.0,
        "residual_update_rule": "ewma_alpha=0.10_gated_on_settled_observation",
    },
    "random_envelope_ranges": {
        "pad_mu": [0.55, 1.25],
        "object_mass_scale": [0.70, 1.50],
        "residual_pose_xy_mm": [-1.5, 1.5],
        "residual_joint_deg": [-0.05, 0.05],
        "control_latency_ms": [0.0, 32.0],
    },
    "navigator_absorb_bands": {
        "note": "Derived from verified perturbed-twin pass envelope (Addendum 11+12); never widens safety bounds.",
        "fragile_egg_soft_close": {
            "max_pose_err_mm": 2.0,
            "min_pad_mu": 0.55,
            "max_jaw_force_n": 6.0,
        },
        "hex_driver_j5_socket_insert": {
            "max_pose_err_mm": 4.0,
            "min_pad_mu": 0.55,
            "socket_half_clearance_mm": 18.0,
        },
        "chess_crowded_rank_pick_place": {
            "max_pose_err_mm": 2.0,
            "max_neighbor_shift_mm": 2.0,
            "max_target_err_mm": 8.0,
        },
    },
}


def _assert_zero_welds(m: mujoco.MjModel) -> None:
    """Strictly check mjEQ_WELD only (excludes eq_type==mjEQ_JOINT jaw mimics)."""
    for ei in range(m.neq):
        if int(m.eq_type[ei]) == int(mujoco.mjtEq.mjEQ_WELD):
            raise AssertionError(f"Forbidden mjEQ_WELD equality at index {ei}")


def _smooth_move_perturbed(
    m: mujoco.MjModel,
    d: mujoco.MjData,
    q_tgt: np.ndarray,
    secs: float,
    q_bias: np.ndarray,
    latency_steps: int,
    cmd_buf: collections.deque[np.ndarray],
) -> dict[str, float]:
    n_steps = max(1, int(round(secs / m.opt.timestep)))
    q0 = d.ctrl[:6].copy()
    pk_j2 = 0.0
    for k in range(1, n_steps + 1):
        s = k / n_steps
        a = 0.5 * (1.0 - math.cos(math.pi * s))
        raw = q0 + a * (q_tgt - q0) + q_bias
        if latency_steps > 0:
            cmd_buf.append(raw)
            if len(cmd_buf) > latency_steps:
                d.ctrl[:] = cmd_buf.popleft()
        else:
            d.ctrl[:] = raw
        mujoco.mj_step(m, d)
        pk_j2 = max(pk_j2, abs(float(d.actuator_force[1])))
    return {"pk_j2": pk_j2}


def _make_buf(latency_ms: float, timestep: float, init_ctrl: np.ndarray) -> tuple[int, collections.deque[np.ndarray]]:
    l_steps = max(0, int(round((latency_ms / 1000.0) / timestep)))
    buf: collections.deque[np.ndarray] = collections.deque()
    for _ in range(l_steps):
        buf.append(init_ctrl.copy())
    return l_steps, buf


def run_egg(
    mu: float = 1.2,
    mass_scale: float = 1.0,
    pose_xy_mm: tuple[float, float] = (0.0, 0.0),
    joint_bias_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
    latency_ms: float = 0.0,
) -> dict[str, Any]:
    ex = 0.25 + pose_xy_mm[0] / 1000.0
    ey = 0.0 + pose_xy_mm[1] / 1000.0
    egg_mass = 0.058 * mass_scale
    xml = f"""<mujoco model="var_egg">
  <compiler angle="radian" autolimits="true"/>
  <option integrator="implicitfast" timestep="0.001" gravity="0 0 -9.81"/>
  <contact>
    <exclude body1="base" body2="turret"/><exclude body1="turret" body2="upper_arm"/>
    <exclude body1="upper_arm" body2="forearm"/><exclude body1="forearm" body2="wrist"/>
    <exclude body1="wrist" body2="roll"/><exclude body1="roll" body2="jaw_l"/>
    <exclude body1="roll" body2="jaw_r"/>
  </contact>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.05" friction="0.8 0.02 0.01"/>
    <body name="egg" pos="{ex:.5f} {ey:.5f} 0.026">
      <freejoint name="egg_free"/>
      <geom name="egg_col" type="ellipsoid" size="0.022 0.022 0.026" mass="{egg_mass:.5f}"
            condim="3" friction="{mu:.3f} 0.02 0.01" solref="0.008 1" rgba="0.96 0.92 0.85 1"/>
    </body>
    {ct._arm_xml_snippet().replace(f'friction="{ct.PAD_MU} 0.02 0.01"', f'friction="{mu:.3f} 0.02 0.01"')}
  </worldbody>
  {ct._common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    _assert_zero_welds(m)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    q_bias = np.array([math.radians(x) for x in joint_bias_deg] + [0.0, 0.0], dtype=float)
    ik_hi = ct._ik_2r(0.25, 0.095, math.pi / 2.0)
    ik_lo = ct._ik_2r(0.25, 0.028, math.pi / 2.0)
    assert ik_hi and ik_lo
    init_ctrl = np.array([0.0, *ik_hi, 0.0, 0.032]) + q_bias
    d.ctrl[:] = init_ctrl
    l_steps, buf = _make_buf(latency_ms, m.opt.timestep, init_ctrl)
    for _ in range(300):
        mujoco.mj_step(m, d)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_lo, 0.0, 0.032]), 0.8, q_bias, l_steps, buf)
    f_max = 0.0
    grip_cmd = 0.032
    stopped = False
    for _ in range(1800):
        if not stopped:
            grip_cmd = max(0.010, grip_cmd - 0.000018)
        raw = d.ctrl.copy()
        raw[5] = grip_cmd
        if l_steps > 0:
            buf.append(raw)
            if len(buf) > l_steps:
                d.ctrl[5] = buf.popleft()[5]
        else:
            d.ctrl[5] = grip_cmd
        mujoco.mj_step(m, d)
        f_per_jaw = 0.5 * ct._pad_contact_force_n(m, d, "egg")
        f_max = max(f_max, f_per_jaw)
        if f_per_jaw >= 2.2:
            stopped = True
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_hi, 0.0, grip_cmd]), 0.8, q_bias, l_steps, buf)
    egg_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "egg")
    egg_z_lift = float(d.xpos[egg_id][2])
    _smooth_move_perturbed(m, d, np.array([0.35, *ik_hi, 0.0, grip_cmd]), 0.9, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.35, *ik_lo, 0.0, grip_cmd]), 0.8, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.35, *ik_lo, 0.0, 0.032]), 0.5, q_bias, l_steps, buf)
    for _ in range(300):
        mujoco.mj_step(m, d)
    ok = bool(stopped and f_max < 6.0 and egg_z_lift > 0.055)
    reason = "ok" if ok else ("fracture" if f_max >= 6.0 else ("no_contact" if not stopped else "drop_slip"))
    return {"pass": ok, "reason": reason, "f_max_n": round(f_max, 2), "z_lift_mm": round(egg_z_lift * 1000.0, 1)}


def run_driver(
    mu: float = 1.2,
    mass_scale: float = 1.0,
    pose_xy_mm: tuple[float, float] = (0.0, 0.0),
    joint_bias_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
    latency_ms: float = 0.0,
) -> dict[str, Any]:
    dx = 0.22 + pose_xy_mm[0] / 1000.0
    dy = -0.055 + pose_xy_mm[1] / 1000.0
    drv_mass = 0.065 * mass_scale
    xml = f"""<mujoco model="var_driver">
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
    <geom name="sock_px" type="box" size="0.004 0.024 0.020" pos="0.268 0.065 0.020"/>
    <geom name="sock_nx" type="box" size="0.004 0.024 0.020" pos="0.232 0.065 0.020"/>
    <geom name="sock_py" type="box" size="0.020 0.004 0.020" pos="0.250 0.085 0.020"/>
    <geom name="sock_ny" type="box" size="0.020 0.004 0.020" pos="0.250 0.045 0.020"/>
    <body name="driver" pos="{dx:.5f} {dy:.5f} 0.026">
      <freejoint name="driver_free"/>
      <geom name="driver_col" type="capsule" size="0.006 0.022" mass="{drv_mass:.5f}"
            condim="3" friction="{mu:.3f} 0.02 0.01" rgba="0.86 0.62 0.16 1"/>
    </body>
    {ct._arm_xml_snippet().replace(f'friction="{ct.PAD_MU} 0.02 0.01"', f'friction="{mu:.3f} 0.02 0.01"')}
  </worldbody>
  {ct._common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    _assert_zero_welds(m)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    q_bias = np.array([math.radians(x) for x in joint_bias_deg] + [0.0, 0.0], dtype=float)
    r_p, yaw_p = float(np.hypot(0.22, -0.055)), math.atan2(-0.055, 0.22)
    r_s, yaw_s = float(np.hypot(0.25, 0.065)), math.atan2(0.065, 0.25)
    ik_p_hi = ct._ik_2r(r_p, 0.095, math.pi / 2.0)
    ik_p_lo = ct._ik_2r(r_p, 0.032, math.pi / 2.0)
    ik_s_hi = ct._ik_2r(r_s, 0.095, math.pi / 2.0)
    ik_s_lo = ct._ik_2r(r_s, 0.056, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_s_hi, ik_s_lo))
    init_ctrl = np.array([yaw_p, *ik_p_hi, 0.0, 0.018]) + q_bias
    d.ctrl[:] = init_ctrl
    l_steps, buf = _make_buf(latency_ms, m.opt.timestep, init_ctrl)
    for _ in range(250):
        mujoco.mj_step(m, d)
    _smooth_move_perturbed(m, d, np.array([yaw_p, *ik_p_lo, 0.0, 0.018]), 0.8, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_p, *ik_p_lo, 0.0, 0.0]), 0.5, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_p, *ik_p_hi, 0.0, 0.0]), 0.7, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_s, *ik_s_hi, 0.0, 0.0]), 1.0, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_s, *ik_s_hi, math.pi / 2.0, 0.0]), 0.8, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_s, *ik_s_lo, math.pi / 2.0, 0.0]), 0.8, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_s, *ik_s_lo, math.pi / 2.0, 0.018]), 0.5, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([yaw_s, *ik_s_hi, math.pi / 2.0, 0.018]), 0.6, q_bias, l_steps, buf)
    for _ in range(300):
        mujoco.mj_step(m, d)
    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "driver")].copy()
    err_x = abs(float(pf[0]) - 0.25) * 1000.0
    err_y = abs(float(pf[1]) - 0.065) * 1000.0
    ok = bool(err_x < 18.0 and err_y < 18.0)
    return {
        "pass": ok,
        "reason": "ok" if ok else "missed_socket",
        "err_mm": round(float(np.hypot(err_x, err_y)), 2),
    }


def run_chess(
    mu: float = 1.2,
    mass_scale: float = 1.0,
    pose_xy_mm: tuple[float, float] = (0.0, 0.0),
    joint_bias_deg: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
    latency_ms: float = 0.0,
) -> dict[str, Any]:
    sq = 0.0238
    cx, cy = 0.240, 0.0
    tx, ty = cx + 2.0 * sq, cy
    px = cx + pose_xy_mm[0] / 1000.0
    py = cy + pose_xy_mm[1] / 1000.0
    p_mass = 0.025 * mass_scale
    xml = f"""<mujoco model="var_chess">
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
      <geom name="target_geom" type="cylinder" size="0.008 0.019" mass="{p_mass:.5f}"
            condim="3" friction="{mu:.3f} 0.02 0.01" rgba="0.92 0.87 0.78 1"/>
    </body>
    <body name="nb_left" pos="{cx:.5f} {cy - sq:.5f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_right" pos="{cx:.5f} {cy + sq:.5f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    <body name="nb_back" pos="{cx - sq:.5f} {cy:.5f} 0.015">
      <freejoint/><geom type="cylinder" size="0.008 0.015" mass="0.022" rgba="0.28 0.36 0.48 1"/>
    </body>
    {ct._arm_xml_snippet().replace(f'friction="{ct.PAD_MU} 0.02 0.01"', f'friction="{mu:.3f} 0.02 0.01"')}
  </worldbody>
  {ct._common_eq_and_act()}
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    _assert_zero_welds(m)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    q_bias = np.array([math.radians(x) for x in joint_bias_deg] + [0.0, 0.0], dtype=float)
    open_q = 0.009
    ik_p_hi = ct._ik_2r(cx, 0.095, math.pi / 2.0)
    ik_p_lo = ct._ik_2r(cx, 0.032, math.pi / 2.0)
    ik_t_hi = ct._ik_2r(tx, 0.095, math.pi / 2.0)
    ik_t_lo = ct._ik_2r(tx, 0.032, math.pi / 2.0)
    assert all(x is not None for x in (ik_p_hi, ik_p_lo, ik_t_hi, ik_t_lo))
    nb_names = ("nb_left", "nb_right", "nb_back")
    nb_p0 = {nm: d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)].copy() for nm in nb_names}
    ct._set_arm_qpos(m, d, [0.0, *ik_p_hi, 0.0, open_q])
    init_ctrl = np.array([0.0, *ik_p_hi, 0.0, open_q]) + q_bias
    d.ctrl[:] = init_ctrl
    l_steps, buf = _make_buf(latency_ms, m.opt.timestep, init_ctrl)
    for _ in range(150):
        mujoco.mj_step(m, d)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_p_lo, 0.0, open_q]), 0.8, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_p_lo, 0.0, 0.004]), 0.5, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_p_hi, 0.0, 0.004]), 0.7, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_t_hi, 0.0, 0.004]), 0.9, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_t_lo, 0.0, 0.004]), 0.7, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_t_lo, 0.0, open_q]), 0.5, q_bias, l_steps, buf)
    _smooth_move_perturbed(m, d, np.array([0.0, *ik_t_hi, 0.0, open_q]), 0.6, q_bias, l_steps, buf)
    for _ in range(300):
        mujoco.mj_step(m, d)
    pf = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "target_piece")].copy()
    err_mm = float(np.hypot(pf[0] - tx, pf[1] - ty)) * 1000.0
    max_nb_shift_mm = max(
        float(np.linalg.norm((d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, nm)] - nb_p0[nm])[:2])) * 1000.0
        for nm in nb_names
    )
    ok = bool(err_mm < 8.0 and max_nb_shift_mm < 2.0)
    reason = "ok" if ok else ("neighbor_bump" if max_nb_shift_mm >= 2.0 else "target_miss")
    return {
        "pass": ok,
        "reason": reason,
        "err_mm": round(err_mm, 2),
        "max_nb_shift_mm": round(max_nb_shift_mm, 2),
    }


TASK_FNS = {
    "fragile_egg_soft_close": run_egg,
    "hex_driver_j5_socket_insert": run_driver,
    "chess_crowded_rank_pick_place": run_chess,
}


def run_sweep(mc_trials: int = 8, seed: int = 20261229) -> dict[str, Any]:
    rng = np.random.default_rng(seed)
    single_axis: dict[str, list[dict[str, Any]]] = {}

    for tname, fn in TASK_FNS.items():
        rows: list[dict[str, Any]] = []
        rows.append({"axis": "nominal", "value": "default", **fn()})
        for mu in (0.40, 0.60, 0.85, 1.20):
            rows.append({"axis": "pad_mu", "value": mu, **fn(mu=mu)})
        for ms in (0.60, 1.00, 1.50, 2.00):
            rows.append({"axis": "mass_scale", "value": ms, **fn(mass_scale=ms)})
        for pm in (2.0, 4.0, 6.0):
            rows.append({"axis": "pose_dx_mm", "value": pm, **fn(pose_xy_mm=(pm, 0.0))})
            rows.append({"axis": "pose_dy_mm", "value": pm, **fn(pose_xy_mm=(0.0, pm))})
        for jd in (0.3, 0.6, 1.0):
            rows.append({"axis": "j1_bias_deg", "value": jd, **fn(joint_bias_deg=(jd, 0.0, 0.0, 0.0))})
            rows.append({"axis": "j2_bias_deg", "value": jd, **fn(joint_bias_deg=(0.0, jd, 0.0, 0.0))})
        for lm in (16.0, 32.0, 48.0):
            rows.append({"axis": "latency_ms", "value": lm, **fn(latency_ms=lm)})
        single_axis[tname] = rows

    # Monte Carlo regime comparison (Addendum 12):
    # Regime A: uncalibrated systematic joint/pose bias + random friction/mass/latency
    # Regime B: calibrated per-arm profile (AMT212B-V +/-0.05 deg, +/-1.5 mm residual) + random spread
    regimes: dict[str, dict[str, Any]] = {"A_uncalibrated": {}, "B_calibrated_profile": {}}
    for tname, fn in TASK_FNS.items():
        for rname in regimes:
            passed = 0
            fails: list[str] = []
            for _ in range(mc_trials):
                mu = float(rng.uniform(0.55, 1.25))
                ms = float(rng.uniform(0.70, 1.50))
                lm = float(rng.uniform(0.0, 32.0))
                if rname == "A_uncalibrated":
                    px = float(rng.choice([-1.0, 1.0]) * rng.uniform(3.5, 6.0))
                    py = float(rng.choice([-1.0, 1.0]) * rng.uniform(3.5, 6.0))
                    jb = tuple(float(rng.choice([-1.0, 1.0]) * rng.uniform(0.6, 1.0)) for _ in range(4))
                else:
                    px = float(rng.uniform(-1.5, 1.5))
                    py = float(rng.uniform(-1.5, 1.5))
                    jb = tuple(float(rng.uniform(-0.05, 0.05)) for _ in range(4))
                res = fn(mu=mu, mass_scale=ms, pose_xy_mm=(px, py), joint_bias_deg=jb, latency_ms=lm)
                if res["pass"]:
                    passed += 1
                else:
                    fails.append(res["reason"])
            regimes[rname][tname] = {
                "passed": passed,
                "total": mc_trials,
                "pass_rate": round(passed / mc_trials, 3),
                "fail_reasons": dict(collections.Counter(fails)),
            }

    return {
        "schema_version": "1.0",
        "revision": "Rev 3.3f",
        "status": "SIM_SCREENING_ONLY",
        "mujoco_version": mujoco.__version__,
        "seed": seed,
        "mc_trials_per_task_regime": mc_trials,
        "weld_violations": 0,
        "nominal_all_pass": all(single_axis[t][0]["pass"] for t in TASK_FNS),
        "single_axis": single_axis,
        "regimes": regimes,
        "arm_profile_template": ARM_PROFILE_SCHEMA_V1,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 Rev 3.3f Sim-to-Real Variance Robustness Sweep")
    ap.add_argument("--trials", type=int, default=8, help="Monte Carlo trials per task per regime")
    ap.add_argument("--seed", type=int, default=20261229, help="Deterministic RNG seed")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="Output JSON path")
    args = ap.parse_args()

    res = run_sweep(mc_trials=args.trials, seed=args.seed)
    args.out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {args.out} (nominal_all_pass={res['nominal_all_pass']}, welds={res['weld_violations']})")
    for rname, rdata in res["regimes"].items():
        tot_p = sum(v["passed"] for v in rdata.values())
        tot_n = sum(v["total"] for v in rdata.values())
        print(f"  {rname}: {tot_p}/{tot_n}")
        for tn, tv in rdata.items():
            print(f"    - {tn}: {tv['passed']}/{tv['total']} fails={tv['fail_reasons']}")
    return 0 if res["nominal_all_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
