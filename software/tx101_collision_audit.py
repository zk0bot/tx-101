# SPDX-License-Identifier: Apache-2.0
"""G12 harness-flex routing, wrist-camera & self-collision envelope audit.

Provides:
  1. Pure-Python software keep-out guard `is_pose_collision_safe(q2, q3, q4)`
     protecting `cab_*` harness loops, `wrist_cam_col`, `grip_col`, and fingers
     from colliding with `base_col` / `turret_col` — essential when unlocking
     the G6 `j4 <= +120 deg` inner-rescue clevis!
  2. Lazy MuJoCo 4.2.0 `run_collision_audit()` that enables collisions on ALL
     `cab_*` harness capsules and `wrist_cam_col` in `model_A_mu1p2_tilt12.xml`
     and measures A/B collision reduction with vs without the keep-out guard.

All results are SIM_SCREENING_ONLY (physical G12 harness-flex gate remains OPEN).

Usage:
    python software/tx101_collision_audit.py
"""
from __future__ import annotations

import json
import math
import random
import re
from collections import defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

try:
    from tx101_kinematics import (
        L1_UPPER_M,
        L2_FOREARM_M,
        L3_WRIST_TO_TCP_M,
        X_SHOULDER_M,
        Z_SHOULDER_M,
    )
except ImportError:  # pragma: no cover
    from software.tx101_kinematics import (
        L1_UPPER_M,
        L2_FOREARM_M,
        L3_WRIST_TO_TCP_M,
        X_SHOULDER_M,
        Z_SHOULDER_M,
    )

# Keep-out envelope around base plate (r=0.065 m, top z=0.016 m) + harness loop clearance
BASE_KEEPOUT_R_M = 0.088
BASE_KEEPOUT_Z_M = 0.068
# Harness loop pinch protection on J2 dipping into base plate (measured > +70 deg hits cab_fore_loop)
J2_HARNESS_MAX_RAD = math.radians(62.0)
# Minimum height above tabletop deck for elbow / wrist / TCP centers
DECK_CLEAR_Z_M = 0.025


def _xz_chain(q2: float, q3: float, q4: float) -> list[tuple[float, float]]:
    """Return XZ points: [shoulder, elbow, wrist, mid_grip, tcp]."""
    x0, z0 = X_SHOULDER_M, Z_SHOULDER_M
    x1 = x0 + L1_UPPER_M * math.cos(q2)
    z1 = z0 - L1_UPPER_M * math.sin(q2)
    x2 = x1 + L2_FOREARM_M * math.cos(q2 + q3)
    z2 = z1 - L2_FOREARM_M * math.sin(q2 + q3)
    xm = x2 + 0.5 * L3_WRIST_TO_TCP_M * math.cos(q2 + q3 + q4)
    zm = z2 - 0.5 * L3_WRIST_TO_TCP_M * math.sin(q2 + q3 + q4)
    x3 = x2 + L3_WRIST_TO_TCP_M * math.cos(q2 + q3 + q4)
    z3 = z2 - L3_WRIST_TO_TCP_M * math.sin(q2 + q3 + q4)
    return [(x0, z0), (x1, z1), (x2, z2), (xm, zm), (x3, z3)]


def _segment_hits_keepout(
    p0: tuple[float, float],
    p1: tuple[float, float],
    r_lim: float,
    z_lim: float,
    n_samples: int = 5,
) -> bool:
    for i in range(n_samples + 1):
        t = i / n_samples
        x = p0[0] + t * (p1[0] - p0[0])
        z = p0[1] + t * (p1[1] - p0[1])
        if abs(x) <= r_lim and z <= z_lim:
            return True
    return False


def is_pose_collision_safe(
    q2: float,
    q3: float,
    q4: float,
    *,
    base_r_m: float = BASE_KEEPOUT_R_M,
    base_z_m: float = BASE_KEEPOUT_Z_M,
    j2_max_rad: float = J2_HARNESS_MAX_RAD,
    deck_clear_z_m: float = DECK_CLEAR_Z_M,
) -> tuple[bool, str]:
    """Fast pure-Python G12 keep-out check for (j2, j3, j4) in radians."""
    if q2 > j2_max_rad:
        return False, "j2_harness_base_pinch"
    pts = _xz_chain(q2, q3, q4)
    # Check wrist, mid-gripper, and TCP against deck and base keep-out cylinder
    for name, (x, z) in zip(("elbow", "wrist", "mid_grip", "tcp"), pts[1:]):
        if z < deck_clear_z_m and name in ("mid_grip", "tcp"):
            return False, f"{name}_deck_clearance"
        if abs(x) <= base_r_m and z <= base_z_m:
            return False, f"{name}_base_keepout"
    # Check distal forearm & gripper segments against base keep-out cylinder (covers j4 > +95 deg fold-in)
    if _segment_hits_keepout(pts[1], pts[2], base_r_m, base_z_m):
        return False, "forearm_base_keepout"
    if _segment_hits_keepout(pts[2], pts[4], base_r_m, base_z_m):
        return False, "gripper_base_keepout"
    return True, "ok"


SAFE_TRANSIT_POSES: tuple[tuple[float, float, float], ...] = (
    (-0.35, -0.45, 0.20),
    (-0.20, -0.60, 0.0),
    (-0.50, -0.20, 0.0),
    (0.0, -0.90, 0.0),
)


@dataclass(frozen=True)
class SafeRetractPlan:
    ok: bool
    strategy: str
    reason: str
    waypoints: tuple[tuple[float, float, float], ...]


def is_segment_collision_safe(
    q_start: tuple[float, float, float],
    q_goal: tuple[float, float, float],
    *,
    max_step_rad: float = 0.05,
    skip_start: bool = False,
) -> tuple[bool, str]:
    """Check densely sampled joint-space segment against is_pose_collision_safe."""
    dist = max(abs(q_goal[i] - q_start[i]) for i in range(3))
    steps = max(1, math.ceil(dist / max_step_rad))
    i0 = 1 if skip_start else 0
    for i in range(i0, steps + 1):
        t = i / steps
        q = (
            q_start[0] + t * (q_goal[0] - q_start[0]),
            q_start[1] + t * (q_goal[1] - q_start[1]),
            q_start[2] + t * (q_goal[2] - q_start[2]),
        )
        ok, reason = is_pose_collision_safe(*q)
        if not ok:
            return False, reason
    return True, "ok"


def _pose_min_clear_z(q: tuple[float, float, float]) -> float:
    """Minimum height (m) of elbow, wrist, mid_grip, and TCP above deck."""
    pts = _xz_chain(*q)
    return min(z for _, z in pts[1:])


def plan_safe_retract(
    q_start: tuple[float, float, float],
    q_goal: tuple[float, float, float],
    *,
    max_step_rad: float = 0.05,
    transit_poses: tuple[tuple[float, float, float], ...] = SAFE_TRANSIT_POSES,
) -> SafeRetractPlan:
    """Plan a G12-safe (j2, j3, j4) path from q_start to q_goal.

    Strategies (in order):
      1. `direct`: straight-line joint interpolation stays collision-safe.
      2. `retract_via_transit`: 2-leg safe detour via an elbow-tucked high-clearance pose.
      3. `escape_lift_then_transit`: when `q_start` begins inside a keep-out / below-deck
         violation, tuck `j3`/`j4` upward monotonically toward a safe lift pose (never
         decreasing clearance on the exit leg), then route via a safe transit pose.
    """
    ok_goal, goal_reason = is_pose_collision_safe(*q_goal)
    if not ok_goal:
        return SafeRetractPlan(False, "invalid_goal", goal_reason, ())

    ok_direct, direct_reason = is_segment_collision_safe(q_start, q_goal, max_step_rad=max_step_rad)
    if ok_direct:
        return SafeRetractPlan(True, "direct", "ok", (q_start, q_goal))

    # Strategy 2: safe-start -> high-clearance transit -> goal
    for transit in transit_poses:
        ok1, _ = is_segment_collision_safe(q_start, transit, max_step_rad=max_step_rad)
        if not ok1:
            continue
        ok2, _ = is_segment_collision_safe(transit, q_goal, max_step_rad=max_step_rad)
        if ok2:
            return SafeRetractPlan(True, "retract_via_transit", "ok", (q_start, transit, q_goal))

    # Strategy 3: start is already inside keep-out/deck violation -> monotonic tuck escape
    ok_start, start_reason = is_pose_collision_safe(*q_start)
    if not ok_start:
        lift_candidates = [
            (min(q_start[0], J2_HARNESS_MAX_RAD), -1.30, 0.0),
            (min(q_start[0], J2_HARNESS_MAX_RAD), -1.50, -0.30),
            (min(q_start[0], J2_HARNESS_MAX_RAD), -1.10, -0.60),
            (0.0, -1.20, 0.0),
        ]
        z0 = _pose_min_clear_z(q_start)
        for q_lift in lift_candidates:
            ok_lift, _ = is_pose_collision_safe(*q_lift)
            if not ok_lift:
                continue
            # Verify monotonic non-decreasing clearance on the escape leg
            dist = max(abs(q_lift[i] - q_start[i]) for i in range(3))
            steps = max(1, math.ceil(dist / max_step_rad))
            prev_z = z0
            mono_ok = True
            for i in range(1, steps + 1):
                t = i / steps
                qi = tuple(q_start[k] + t * (q_lift[k] - q_start[k]) for k in range(3))
                zi = _pose_min_clear_z(qi)
                if zi < prev_z - 1e-4:
                    mono_ok = False
                    break
                prev_z = zi
            if not mono_ok:
                continue
            if is_segment_collision_safe(q_lift, q_goal, max_step_rad=max_step_rad)[0]:
                return SafeRetractPlan(True, "escape_lift_then_direct", start_reason, (q_start, q_lift, q_goal))
            for transit in transit_poses:
                if (
                    is_segment_collision_safe(q_lift, transit, max_step_rad=max_step_rad)[0]
                    and is_segment_collision_safe(transit, q_goal, max_step_rad=max_step_rad)[0]
                ):
                    return SafeRetractPlan(
                        True,
                        "escape_lift_then_transit",
                        start_reason,
                        (q_start, q_lift, transit, q_goal),
                    )

    return SafeRetractPlan(False, "blocked", direct_reason, ())


@dataclass(frozen=True)
class CollisionAuditSummary:
    n_sampled: int
    n_evaluated: int
    enforce_keepout: bool
    j4_max_deg: float
    poses_with_collision: int
    collision_rate: float
    worst_pen_mm: float
    top_pairs: list[tuple[str, str, int, float]]
    note: str = "SIM_SCREENING_ONLY (physical G12 harness-flex gate remains OPEN)"


def _link_of(gname: str) -> str:
    if gname.startswith("cab_turret") or gname == "turret_col":
        return "turret"
    if gname.startswith("cab_upper") or gname == "upper_col":
        return "upper"
    if gname.startswith("cab_fore") or gname == "fore_col":
        return "fore"
    if gname.startswith("cab_wrist") or gname == "wrist_col":
        return "wrist"
    if gname.startswith("cab_grip") or gname in ("grip_col", "wrist_cam_col"):
        return "grip"
    if gname.startswith("finger_r") or gname == "pad_r":
        return "finger_r"
    if gname.startswith("finger_l") or gname == "pad_l":
        return "finger_l"
    return gname


_ADJACENT = {
    frozenset(("base_col", "deck")),
    frozenset(("base_col", "turret")),
    frozenset(("turret", "upper")),
    frozenset(("upper", "fore")),
    frozenset(("fore", "wrist")),
    frozenset(("wrist", "grip")),
    frozenset(("grip", "finger_r")),
    frozenset(("grip", "finger_l")),
    frozenset(("finger_r", "finger_l")),
}


def run_collision_audit(
    n_poses: int = 1500,
    seed: int = 101,
    enforce_keepout: bool = False,
    j4_max_deg: float = 120.0,
    xml_path: str | Path | None = None,
) -> CollisionAuditSummary:
    """Enable ALL `cab_*` harness capsules & `wrist_cam_col` in MuJoCo 4.2.0 and count collisions."""
    import mujoco

    if xml_path is None:
        xml_path = Path(__file__).resolve().parent.parent / "simulation" / "model_A_mu1p2_tilt12.xml"
    xml = Path(xml_path).read_text(encoding="utf-8")
    xml = re.sub(r'contype="0" conaffinity="0"', "", xml)
    xml = xml.replace(
        'name="target_zone" type="box" pos="0.075245 0.206727 0.0012" size="0.045 0.045 0.0012"',
        'name="target_zone" type="box" pos="0.075245 0.206727 0.0012" size="0.045 0.045 0.0012" contype="0" conaffinity="0"',
    )
    xml = xml.replace(
        'name="j4" type="hinge" axis="0 1 0" range="-1.658 1.658"',
        f'name="j4" type="hinge" axis="0 1 0" range="-1.658 {math.radians(j4_max_deg):.4f}"',
    )

    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    jids = {
        n: int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
        for n in ("j1", "j2", "j3", "j4", "j5", "j6a", "j6b")
    }
    ranges = {
        n: tuple(float(x) for x in model.jnt_range[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
        for n in ("j1", "j2", "j3", "j4", "j5")
    }

    rng = random.Random(seed)
    evaluated = 0
    colliding_poses = 0
    worst_pen_mm = 0.0
    pair_stats: dict[tuple[str, str], list[float]] = defaultdict(lambda: [0, 0.0])

    for _ in range(n_poses):
        pose = {n: rng.uniform(*ranges[n]) for n in ("j1", "j2", "j3", "j4", "j5")}
        if enforce_keepout:
            ok, _ = is_pose_collision_safe(pose["j2"], pose["j3"], pose["j4"])
            if not ok:
                continue
        evaluated += 1
        for n, val in pose.items():
            data.qpos[jids[n]] = val
        data.qpos[jids["j6a"]] = 0.20
        data.qpos[jids["j6b"]] = -0.20
        mujoco.mj_forward(model, data)

        pose_hit = False
        seen: set[tuple[str, str]] = set()
        for ci in range(data.ncon):
            c = data.contact[ci]
            if c.dist >= -0.0005:
                continue
            ga = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)
            gb = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)
            la, lb = _link_of(ga), _link_of(gb)
            if la == lb or la == "deck" or lb == "deck" or "crate_col" in (la, lb):
                continue
            if frozenset((la, lb)) in _ADJACENT:
                continue
            pen_mm = -float(c.dist) * 1000.0
            worst_pen_mm = max(worst_pen_mm, pen_mm)
            pair = (ga, gb) if ga < gb else (gb, ga)
            if pair not in seen:
                pair_stats[pair][0] += 1
                seen.add(pair)
            pair_stats[pair][1] = max(pair_stats[pair][1], pen_mm)
            pose_hit = True
        if pose_hit:
            colliding_poses += 1

    top = [
        (p[0], p[1], int(st[0]), round(st[1], 2))
        for p, st in sorted(pair_stats.items(), key=lambda kv: -kv[1][0])[:6]
    ]
    return CollisionAuditSummary(
        n_sampled=n_poses,
        n_evaluated=evaluated,
        enforce_keepout=enforce_keepout,
        j4_max_deg=j4_max_deg,
        poses_with_collision=colliding_poses,
        collision_rate=round(colliding_poses / max(1, evaluated), 4),
        worst_pen_mm=round(worst_pen_mm, 2),
        top_pairs=top,
    )


if __name__ == "__main__":
    raw = run_collision_audit(enforce_keepout=False)
    guarded = run_collision_audit(enforce_keepout=True)
    print(json.dumps({"unguarded": asdict(raw), "guarded": asdict(guarded)}, indent=2))
