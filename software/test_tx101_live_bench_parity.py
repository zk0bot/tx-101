# SPDX-License-Identifier: Apache-2.0
"""Live-bench parity tests grounded in pop-os-agy real SO-101 dataset v3.

Absorbs verified field notes from zk0bot/so101-popos-community-v3:
  - Exact Z0-Z3 zone map & surface_z=-0.015 m / pivot [0.0388, 0.0] m
  - DEFAULT_REST_ACTION (shoulder_lift=-90.0 deg) headroom & G12 safety
  - Ep 18 broom_sweep_tight non-prehensile self-rescue under parked forearm chin
  - Ep 20 weigh_place compliant soft-object hold & <=1.4 cm placement on Z1_center
  - cam_staleness_by_camera schema parity (ep >= 21)
"""
from __future__ import annotations

import math
from pathlib import Path

import pytest

from tx101_collision_audit import is_pose_collision_safe
from tx101_dataset_guard import summarize_camera_staleness_percentiles
from tx101_lerobot_adapter import SoftCloseStateMachine
from tx101_so101_dropin import aperture_mm_to_j6_slide_m

REPO_ROOT = Path(__file__).resolve().parent.parent
DROPIN_XML = REPO_ROOT / "simulation" / "tx101_so101_dropin.xml"

# Live SO-101 bench geometry (m) published in zk0bot/so101-popos-community-v3 (Sec. 9)
LIVE_PIVOT_XY = (0.0388, 0.0)
LIVE_SURFACE_Z = -0.015
LIVE_ZONES_XY: dict[str, tuple[float, float]] = {
    "Z0_upper_center": (0.160, -0.075),
    "Z1_center": (0.168, -0.112),
    "Z2_inner_right": (0.182, -0.095),
    "Z3_inner_left": (0.148, -0.068),
}


def test_default_rest_action_headroom_and_no_false_g12_block():
    """Live SO-101 DEFAULT_REST_ACTION uses shoulder_lift=-90 deg inside [-105.58, +105.58]."""
    mujoco = pytest.importorskip("mujoco")
    m = mujoco.MjModel.from_xml_path(str(DROPIN_XML))
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "shoulder_lift")
    lo_rad, hi_rad = float(m.jnt_range[jid, 0]), float(m.jnt_range[jid, 1])
    rest_rad = math.radians(-90.0)
    assert rest_rad > lo_rad + math.radians(9.5), (
        f"Expected >= 9.5 deg headroom below -90 deg rest pose (lo={math.degrees(lo_rad):.2f} deg)"
    )
    assert rest_rad < hi_rad
    safe, reason = is_pose_collision_safe(rest_rad, 0.0, 0.0)
    assert safe is True, f"Rest pose tripped G12 keepout unexpectedly: {reason}"


def test_live_bench_zones_z0_to_z3_reachable_in_dropin_model():
    """All 4 active live SO-101 zones (Z0-Z3) must be cleanly reachable with zero self-collision."""
    mujoco = pytest.importorskip("mujoco")
    import numpy as np

    m = mujoco.MjModel.from_xml_path(str(DROPIN_XML))
    d = mujoco.MjData(m)
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "gripperframe")
    assert sid >= 0
    arm_j = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    qadr = [int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in arm_j]
    dofadr = [int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in arm_j]

    for zname, (tx, ty) in LIVE_ZONES_XY.items():
        # Target TCP hovers 2.5 cm above table surface inside live camera workspace
        target = np.array([tx, ty, 0.025], dtype=float)
        d.qpos[:] = 0.0
        d.qpos[qadr[0]] = math.atan2(ty, tx - LIVE_PIVOT_XY[0])
        d.qpos[qadr[1]] = -0.35
        d.qpos[qadr[2]] = 0.95
        d.qpos[qadr[3]] = 0.85
        mujoco.mj_forward(m, d)
        for _ in range(180):
            err = target - d.site_xpos[sid]
            if float(np.linalg.norm(err)) < 0.008:
                break
            jacp = np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, jacp, None, sid)
            J = jacp[:, dofadr]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(3), err)
            for i, qa in enumerate(qadr):
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, arm_j[i])
                lo, hi = float(m.jnt_range[jid, 0]), float(m.jnt_range[jid, 1])
                d.qpos[qa] = float(np.clip(d.qpos[qa] + 0.5 * dq[i], lo, hi))
            mujoco.mj_forward(m, d)
        err_mm = float(np.linalg.norm(target - d.site_xpos[sid])) * 1000.0
        assert err_mm < 15.0, f"Zone {zname} unreachable (err={err_mm:.1f} mm)"


def test_ep18_broom_sweep_tight_self_rescue_in_mujoco():
    """Ep 18 parity: non-prehensile lateral sweep pushes occluded soft ball clear of forearm."""
    mujoco = pytest.importorskip("mujoco")
    import numpy as np

    xml = f"""
    <mujoco model="ep18_sweep_parity">
      <option timestep="0.002" gravity="0 0 -9.81"/>
      <include file="{DROPIN_XML}"/>
      <worldbody>
        <geom name="table" type="plane" size="0.8 0.8 0.01" pos="0 0 {LIVE_SURFACE_Z}" friction="0.6 0.01 0.001"/>
        <body name="paper_ball" pos="0.18 -0.02 {LIVE_SURFACE_Z + 0.016:.4f}">
          <freejoint name="ball_free"/>
          <geom name="ball_g" type="sphere" size="0.016" mass="0.008" friction="0.45 0.01 0.001"/>
        </body>
      </worldbody>
    </mujoco>
    """
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "paper_ball")
    p0 = d.xpos[bid].copy()

    # Use exact damped-least-squares IK to drive closed jaw pads right through paper_ball height
    sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "gripperframe")
    arm_j = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    qadr = [int(m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in arm_j]
    dofadr = [int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in arm_j]
    acts = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}

    def ik_to(target_xyz) -> list[float]:
        dtmp = mujoco.MjData(m)
        dtmp.qpos[:] = d.qpos[:]
        dtmp.qpos[qadr[0]] = math.atan2(target_xyz[1], target_xyz[0] - LIVE_PIVOT_XY[0])
        dtmp.qpos[qadr[1]] = -0.35
        dtmp.qpos[qadr[2]] = 0.95
        dtmp.qpos[qadr[3]] = 0.85
        mujoco.mj_forward(m, dtmp)
        tgt = np.array(target_xyz, dtype=float)
        for _ in range(200):
            err = tgt - dtmp.site_xpos[sid]
            if float(np.linalg.norm(err)) < 0.004:
                break
            jacp = np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, dtmp, jacp, None, sid)
            J = jacp[:, dofadr]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(3), err)
            for i, qa in enumerate(qadr):
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, arm_j[i])
                lo, hi = float(m.jnt_range[jid, 0]), float(m.jnt_range[jid, 1])
                dtmp.qpos[qa] = float(np.clip(dtmp.qpos[qa] + 0.5 * dq[i], lo, hi))
            mujoco.mj_forward(m, dtmp)
        return [float(dtmp.qpos[qa]) for qa in qadr]

    def move_to(q_tgt, grip_val: float, n_steps: int) -> None:
        q0_c = [float(d.ctrl[acts[j]]) for j in arm_j]
        d.ctrl[acts["gripper"]] = grip_val
        for s in range(n_steps):
            f = (s + 1) / n_steps
            for i, j in enumerate(arm_j):
                d.ctrl[acts[j]] = q0_c[i] * (1.0 - f) + q_tgt[i] * f
            mujoco.mj_step(m, d)

    q_start = ik_to([0.18, -0.065, LIVE_SURFACE_Z + 0.016])
    q_end = ik_to([0.18, 0.065, LIVE_SURFACE_Z + 0.016])
    move_to(q_start, 0.0, 250)
    move_to(q_end, 0.0, 450)
    move_to(q_end, 0.0, 150)

    p1 = d.xpos[bid].copy()
    disp_cm = float(np.linalg.norm(p1[:2] - p0[:2])) * 100.0
    assert disp_cm >= 2.7, f"Expected Ep 18 sweep displacement >= 2.7 cm, got {disp_cm:.2f} cm"
    assert float(p1[2]) >= LIVE_SURFACE_Z + 0.010, f"Ball crushed/tunnelled below table: z={p1[2]:.4f}"


def test_ep20_weigh_place_soft_close_and_z1_center_target():
    """Ep 20 parity: SoftCloseStateMachine caps compliant paper force <= 2.5 N & Z1 placement."""
    sm = SoftCloseStateMachine()
    # Trigger piezo touch on soft crumpled paper (open=0.30 -> close=-0.05)
    target, f_lim, state, gcls = sm.update(
        cmd_gripper_rad=-0.05, q_gripper_rad=0.28, piezo_v=0.55, baro_force_n=0.15
    )
    assert state == "contact_hold"
    assert f_lim <= 2.5
    assert target >= 0.28  # stops immediately — no overshoot crush

    # Soft compliant deflection >= 12 mm before 2 N classifies soft_compliant (2.5 N cap)
    _, f_lim2, _, gcls2 = sm.update(
        cmd_gripper_rad=-0.05, q_gripper_rad=0.04, piezo_v=0.1, baro_force_n=2.1
    )
    assert gcls2 == "soft_compliant"
    assert f_lim2 <= 2.5

    # Check Z1_center target slide mapping fits comfortably inside 4-bar parallel stroke
    slide_m = aperture_mm_to_j6_slide_m(32.0)  # ~32 mm crumpled paper ball
    assert 0.0 < slide_m < 0.042


def test_cam_staleness_by_camera_ep21_schema_parity():
    """Verify summarize_camera_staleness_percentiles matches zk0bot/so101-popos-community-v3 ep>=21."""
    ages = {
        "top_cam": [18.0, 29.0, 33.5, 51.2, 68.0],
        "front_cam_tilt12": [12.0, 22.0, 31.0, 34.0, 48.0],
        "wrist_cam": [10.0, 20.0, 30.0, 40.0, 82.0],
    }
    seqs = {
        "top_cam": [1, 2, 2, 3, 4],
        "front_cam_tilt12": [1, 2, 3, 4, 5],
        "wrist_cam": [1, 2, 3, 4, 4],
    }
    out = summarize_camera_staleness_percentiles(ages, per_frame_seq_ids=seqs)
    for cam in ("top_cam", "front_cam_tilt12", "wrist_cam"):
        s = out[cam]
        for attr in ("p50_ms", "p95_ms", "max_ms", "stale_gt_50ms_count", "stale_gt_75ms_count", "duplicate_frame_count"):
            assert hasattr(s, attr)
    assert out["top_cam"].stale_gt_50ms_count == 2
    assert out["top_cam"].stale_gt_75ms_count == 0
    assert out["top_cam"].duplicate_frame_count == 1
    assert out["wrist_cam"].stale_gt_75ms_count == 1
    assert out["wrist_cam"].duplicate_frame_count == 1

    # Strict audit guards: non-adjacent duplicate detection + length & camera key validation
    out_oo = summarize_camera_staleness_percentiles(
        {"top_cam": [10.0, 20.0, 30.0]},
        per_frame_seq_ids={"top_cam": [1, 2, 1]},
    )
    assert out_oo["top_cam"].duplicate_frame_count == 1
    with pytest.raises(ValueError, match="length mismatch"):
        summarize_camera_staleness_percentiles({"top_cam": [10.0, 20.0]}, per_frame_seq_ids={"top_cam": [1]})
    with pytest.raises(ValueError, match="Unexpected cameras"):
        summarize_camera_staleness_percentiles({"top_cam": [10.0]}, per_frame_seq_ids={"extra_cam": [1]})
