# SPDX-License-Identifier: Apache-2.0
"""TX-101 hardened mechanical evaluation predicates (MuJoCo 4.2.0 + pure stdlib).

Implements the 5 mechanical eval-harness invariants preventing physical-vs-mechanical
drift in tabletop manipulation benchmarks:
  1. Bilateral opposing-jaw contact + minimum grip opening floor (rejects
     closed-empty tip-to-tip pinches brushing an object's top face).
  2. Post-`s0` `mj_forward` equilibrium reference frame before recording drift baselines
     (never compares against pre-reset / XML default poses).
  3. Dynamic geom-vertex bounds against actual receptacle geometry read from
     `model.geom_size` (zero hardcoded slab constants).
  4. Active retention for soft/deformable targets touching the table
     (`env_contacts > 0` requires bilateral capture + object within `<= 25 mm` of TCP).
  5. Post-settle enforcement (`>= 0.30 s`) plus confusion-matrix calibration check
     (`false_pass_rate <= 0.02`, `false_fail_rate <= 0.05`).

SIM_SCREENING_ONLY: Physical benchmark & real-robot gates remain OPEN.

Usage:
    python software/tx101_eval_predicates.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Sequence

DEFAULT_RIGHT_JAW_GEOMS: frozenset[str] = frozenset({"pad_r", "finger_r_col"})
DEFAULT_LEFT_JAW_GEOMS: frozenset[str] = frozenset({"pad_l", "finger_l_col"})
DEFAULT_ENV_GEOMS: frozenset[str] = frozenset({"deck"})
DEFAULT_MIN_SETTLE_S = 0.30
DEFAULT_SOFT_MAX_TCP_DIST_M = 0.025
DEFAULT_MAX_FALSE_PASS_RATE = 0.02
DEFAULT_MAX_FALSE_FAIL_RATE = 0.05


@dataclass(frozen=True)
class ContactSummary:
    right_jaw_contacts: int
    left_jaw_contacts: int
    env_contacts: int
    total_jaw_contacts: int


@dataclass(frozen=True)
class BilateralGraspResult:
    passed: bool
    reason: str
    right_jaw_contacts: int
    left_jaw_contacts: int
    grip_opening_rad: float
    min_opening_rad: float


@dataclass(frozen=True)
class SegmentBaseline:
    tcp_pos_m: tuple[float, float, float]
    obj_pos_m: tuple[float, float, float]
    qpos_snapshot: tuple[float, ...]


@dataclass(frozen=True)
class ReceptacleSeatingResult:
    fully_seated: bool
    margin_x_m: float
    margin_y_m: float
    min_margin_m: float
    required_margin_m: float
    max_abs_local_x_m: float
    max_abs_local_y_m: float
    receptacle_half_x_m: float
    receptacle_half_y_m: float


@dataclass(frozen=True)
class RetentionResult:
    passed: bool
    reason: str
    tcp_distance_m: float
    env_contacts: int
    bilateral_ok: bool


@dataclass(frozen=True)
class PostSettleVerdict:
    passed: bool
    status: str
    settle_elapsed_s: float
    min_settle_s: float
    reasons: tuple[str, ...]


@dataclass(frozen=True)
class CalibrationMetrics:
    n_total: int
    tp: int
    tn: int
    fp: int
    fn: int
    false_pass_rate: float
    false_fail_rate: float
    passed: bool


def evaluate_bilateral_grasp(
    contacts: ContactSummary,
    grip_opening_rad: float,
    *,
    min_opening_rad: float = 0.02,
) -> BilateralGraspResult:
    """Require opposing-jaw contact AND physical opening above closed-empty pinch."""
    if not math.isfinite(grip_opening_rad):
        raise ValueError("grip_opening_rad must be finite")
    if contacts.right_jaw_contacts <= 0 or contacts.left_jaw_contacts <= 0:
        reason = (
            "no_jaw_contact"
            if contacts.total_jaw_contacts == 0
            else "unilateral_jaw_brush"
        )
        return BilateralGraspResult(
            passed=False,
            reason=reason,
            right_jaw_contacts=contacts.right_jaw_contacts,
            left_jaw_contacts=contacts.left_jaw_contacts,
            grip_opening_rad=round(grip_opening_rad, 6),
            min_opening_rad=min_opening_rad,
        )
    if grip_opening_rad < min_opening_rad:
        return BilateralGraspResult(
            passed=False,
            reason="below_min_grip_opening",
            right_jaw_contacts=contacts.right_jaw_contacts,
            left_jaw_contacts=contacts.left_jaw_contacts,
            grip_opening_rad=round(grip_opening_rad, 6),
            min_opening_rad=min_opening_rad,
        )
    return BilateralGraspResult(
        passed=True,
        reason="ok",
        right_jaw_contacts=contacts.right_jaw_contacts,
        left_jaw_contacts=contacts.left_jaw_contacts,
        grip_opening_rad=round(grip_opening_rad, 6),
        min_opening_rad=min_opening_rad,
    )


def evaluate_active_retention(
    contacts: ContactSummary,
    grip_opening_rad: float,
    obj_pos_m: Sequence[float],
    tcp_pos_m: Sequence[float],
    *,
    min_opening_rad: float = 0.02,
    max_tcp_dist_m: float = DEFAULT_SOFT_MAX_TCP_DIST_M,
) -> RetentionResult:
    """Guard soft/deformable holds where trailing parts still touch the table."""
    dist = math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(obj_pos_m, tcp_pos_m)))
    grasp = evaluate_bilateral_grasp(contacts, grip_opening_rad, min_opening_rad=min_opening_rad)
    if not grasp.passed:
        return RetentionResult(
            passed=False,
            reason=f"not_actively_grasped:{grasp.reason}",
            tcp_distance_m=round(dist, 6),
            env_contacts=contacts.env_contacts,
            bilateral_ok=False,
        )
    if contacts.env_contacts > 0 and dist > max_tcp_dist_m:
        return RetentionResult(
            passed=False,
            reason="soft_target_exceeded_tcp_radius",
            tcp_distance_m=round(dist, 6),
            env_contacts=contacts.env_contacts,
            bilateral_ok=True,
        )
    if dist > max_tcp_dist_m:
        return RetentionResult(
            passed=False,
            reason="object_too_far_from_tcp",
            tcp_distance_m=round(dist, 6),
            env_contacts=contacts.env_contacts,
            bilateral_ok=True,
        )
    return RetentionResult(
        passed=True,
        reason="ok",
        tcp_distance_m=round(dist, 6),
        env_contacts=contacts.env_contacts,
        bilateral_ok=True,
    )


def evaluate_post_settle_outcome(
    settle_elapsed_s: float,
    checks: dict[str, bool],
    *,
    min_settle_s: float = DEFAULT_MIN_SETTLE_S,
) -> PostSettleVerdict:
    """Enforce >= 0.30 s post-settle window before issuing any PASS verdict."""
    if settle_elapsed_s < min_settle_s:
        return PostSettleVerdict(
            passed=False,
            status="pending_settle",
            settle_elapsed_s=round(settle_elapsed_s, 4),
            min_settle_s=min_settle_s,
            reasons=("settle_window_incomplete",),
        )
    failed = tuple(k for k, ok in checks.items() if not ok)
    return PostSettleVerdict(
        passed=(len(failed) == 0),
        status="pass" if not failed else "fail",
        settle_elapsed_s=round(settle_elapsed_s, 4),
        min_settle_s=min_settle_s,
        reasons=failed,
    )


def check_predicate_calibration(
    pred_labels: Sequence[bool],
    human_labels: Sequence[bool],
    *,
    max_false_pass_rate: float = DEFAULT_MAX_FALSE_PASS_RATE,
    max_false_fail_rate: float = DEFAULT_MAX_FALSE_FAIL_RATE,
) -> CalibrationMetrics:
    """Score mechanical predicate vs. blind human/video labels (<=2% FP, <=5% FF)."""
    if len(pred_labels) != len(human_labels) or not pred_labels:
        raise ValueError("pred_labels and human_labels must be non-empty and equal length")
    tp = tn = fp = fn = 0
    for p, h in zip(pred_labels, human_labels):
        pb, hb = bool(p), bool(h)
        if pb and hb:
            tp += 1
        elif not pb and not hb:
            tn += 1
        elif pb and not hb:
            fp += 1
        else:
            fn += 1
    actual_neg = tn + fp
    actual_pos = tp + fn
    fp_rate = (fp / actual_neg) if actual_neg > 0 else 0.0
    ff_rate = (fn / actual_pos) if actual_pos > 0 else 0.0
    return CalibrationMetrics(
        n_total=len(pred_labels),
        tp=tp,
        tn=tn,
        fp=fp,
        fn=fn,
        false_pass_rate=round(fp_rate, 6),
        false_fail_rate=round(ff_rate, 6),
        passed=(fp_rate <= max_false_pass_rate and ff_rate <= max_false_fail_rate),
    )


def _mat3_mul_vec3(mat9: Sequence[float], vec3: Sequence[float]) -> tuple[float, float, float]:
    return (
        mat9[0] * vec3[0] + mat9[1] * vec3[1] + mat9[2] * vec3[2],
        mat9[3] * vec3[0] + mat9[4] * vec3[1] + mat9[5] * vec3[2],
        mat9[6] * vec3[0] + mat9[7] * vec3[1] + mat9[8] * vec3[2],
    )


def _mat3t_mul_vec3(mat9: Sequence[float], vec3: Sequence[float]) -> tuple[float, float, float]:
    return (
        mat9[0] * vec3[0] + mat9[3] * vec3[1] + mat9[6] * vec3[2],
        mat9[1] * vec3[0] + mat9[4] * vec3[1] + mat9[7] * vec3[2],
        mat9[2] * vec3[0] + mat9[5] * vec3[1] + mat9[8] * vec3[2],
    )


# --- MuJoCo 4.2.0 live-state helpers (optional import) ---


def summarize_mujoco_contacts(
    model,
    data,
    target_geom: str,
    *,
    right_jaw_geoms: frozenset[str] = DEFAULT_RIGHT_JAW_GEOMS,
    left_jaw_geoms: frozenset[str] = DEFAULT_LEFT_JAW_GEOMS,
    env_geoms: frozenset[str] = DEFAULT_ENV_GEOMS,
) -> ContactSummary:
    """Count opposing jaw & environment contacts against `target_geom` separately."""
    import mujoco

    target_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, target_geom)
    if target_id < 0:
        raise ValueError(f"Unknown geom: {target_geom}")
    r_cnt = l_cnt = e_cnt = 0
    for i in range(int(data.ncon)):
        c = data.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if g1 != target_id and g2 != target_id:
            continue
        other_id = g2 if g1 == target_id else g1
        other_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, other_id) or ""
        if other_name in right_jaw_geoms:
            r_cnt += 1
        elif other_name in left_jaw_geoms:
            l_cnt += 1
        elif other_name in env_geoms:
            e_cnt += 1
    return ContactSummary(
        right_jaw_contacts=r_cnt,
        left_jaw_contacts=l_cnt,
        env_contacts=e_cnt,
        total_jaw_contacts=r_cnt + l_cnt,
    )


def capture_post_s0_baseline(
    model,
    data,
    obj_geom: str,
    tcp_site: str = "tcp",
) -> SegmentBaseline:
    """Call `mj_forward` on loaded segment-start state (`f=0`) before baseline capture."""
    import mujoco

    mujoco.mj_forward(model, data)
    obj_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, obj_geom)
    tcp_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, tcp_site)
    if obj_id < 0:
        raise ValueError(f"Unknown obj_geom: {obj_geom}")
    if tcp_id < 0:
        raise ValueError(f"Unknown tcp_site: {tcp_site}")
    return SegmentBaseline(
        tcp_pos_m=tuple(float(x) for x in data.site_xpos[tcp_id]),
        obj_pos_m=tuple(float(x) for x in data.geom_xpos[obj_id]),
        qpos_snapshot=tuple(float(x) for x in data.qpos),
    )


def check_dynamic_receptacle_seating(
    model,
    data,
    obj_geom: str,
    receptacle_geom: str,
    *,
    required_margin_m: float = 0.0,
) -> ReceptacleSeatingResult:
    """Transform target surface vertices into live `model.geom_size` receptacle frame."""
    import mujoco

    obj_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, obj_geom)
    rec_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, receptacle_geom)
    if obj_id < 0 or rec_id < 0:
        raise ValueError(f"Unknown geom(s): {obj_geom}, {receptacle_geom}")

    obj_pos = data.geom_xpos[obj_id]
    obj_mat = [float(x) for x in data.geom_xmat[obj_id]]
    obj_size = [float(x) for x in model.geom_size[obj_id]]
    obj_type = int(model.geom_type[obj_id])

    rec_pos = data.geom_xpos[rec_id]
    rec_mat = [float(x) for x in data.geom_xmat[rec_id]]
    rec_size = [float(x) for x in model.geom_size[rec_id]]

    if obj_type == int(mujoco.mjtGeom.mjGEOM_BOX):
        hx, hy, hz = obj_size[0], obj_size[1], obj_size[2]
        local_pts = [
            (sx * hx, sy * hy, sz * hz)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
            for sz in (-1.0, 1.0)
        ]
    elif obj_type == int(mujoco.mjtGeom.mjGEOM_SPHERE):
        r = obj_size[0]
        local_pts = [(r, 0, 0), (-r, 0, 0), (0, r, 0), (0, -r, 0), (0, 0, r), (0, 0, -r)]
    else:
        r = obj_size[0]
        hz = obj_size[1]
        local_pts = [
            (sx * r, sy * r, sz * hz)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
            for sz in (-1.0, 1.0)
        ]

    max_x = max_y = 0.0
    for pt in local_pts:
        w_off = _mat3_mul_vec3(obj_mat, pt)
        rel = (
            float(obj_pos[0]) + w_off[0] - float(rec_pos[0]),
            float(obj_pos[1]) + w_off[1] - float(rec_pos[1]),
            float(obj_pos[2]) + w_off[2] - float(rec_pos[2]),
        )
        loc = _mat3t_mul_vec3(rec_mat, rel)
        max_x = max(max_x, abs(loc[0]))
        max_y = max(max_y, abs(loc[1]))

    rec_hx, rec_hy = rec_size[0], rec_size[1]
    margin_x = rec_hx - max_x
    margin_y = rec_hy - max_y
    min_margin = min(margin_x, margin_y)
    return ReceptacleSeatingResult(
        fully_seated=(min_margin >= required_margin_m),
        margin_x_m=round(margin_x, 6),
        margin_y_m=round(margin_y, 6),
        min_margin_m=round(min_margin, 6),
        required_margin_m=required_margin_m,
        max_abs_local_x_m=round(max_x, 6),
        max_abs_local_y_m=round(max_y, 6),
        receptacle_half_x_m=round(rec_hx, 6),
        receptacle_half_y_m=round(rec_hy, 6),
    )


def main() -> int:
    demo = {
        "status": "SIM_SCREENING_ONLY",
        "tip_brush_rejected": asdict(
            evaluate_bilateral_grasp(ContactSummary(1, 0, 1, 1), 0.12)
        ),
        "empty_pinch_rejected": asdict(
            evaluate_bilateral_grasp(ContactSummary(1, 1, 0, 2), 0.005)
        ),
        "calibration_ok": asdict(
            check_predicate_calibration([True] * 49 + [False] + [False] * 49 + [True], [True] * 50 + [False] * 50)
        ),
    }
    print(json.dumps(demo, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
