#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Bidirectional Cross-Embodiment Task-Space FK/IK Retargeting Benchmark.

Evaluates Zeeko/Muse 20261227-1843 Option 1 (keep TX-101 Rev 3.3f 140/155/63.7/-60 mm
+ task-space FK/IK retargeting) vs Rev 2.1 parity (116/135/61/-80 mm) against the
SO-101 kinematic class across:
  1. Shared `chess-set v1` bench envelope (190 mm active grid, R in [105, 290] mm, tilt <= 15 deg)
  2. Full SO-101 tabletop envelope (R in [105, 322] mm, tilt <= 20 deg)
  3. Full TX-101 Rev 3.3f tabletop envelope (R in [105, 418] mm, tilt <= 20 deg)

Pure Python stdlib (zero external paths, deterministic seed, < 0.2 s runtime).
Status: SIM_SCREENING_ONLY (Physical bench gates G2-G15 OPEN).
"""
from __future__ import annotations

import argparse
import json
import math
import random
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class PlanarArmSpec:
    name: str
    j2_r_m: float
    j2_z_m: float
    l1_m: float
    l2_m: float
    l_wrist_m: float
    z_pad_m: float
    j4_offset_m: float       # distal X offset (inline TCP -> wrist roll)
    jaw_min_mm: float
    jaw_max_mm: float
    j5_range_deg: tuple[float, float]
    max_reach_m: float


# SO-101 real-bench envelope grounded in 20261227-1609 / 20261223-2258 specs
SO101_SPEC = PlanarArmSpec(
    name="SO-101",
    j2_r_m=0.0692,
    j2_z_m=0.1166,
    l1_m=0.1160,
    l2_m=0.1350,
    l_wrist_m=0.0610,
    z_pad_m=0.0800,
    j4_offset_m=0.0,
    jaw_min_mm=0.0,
    jaw_max_mm=40.0,
    j5_range_deg=(-157.0, 163.0),
    max_reach_m=0.322,
)

# TX-101 Rev 3.3f SSOT (cad/tx101_rev33f_ssot.json)
TX101_REV33F_SPEC = PlanarArmSpec(
    name="TX-101_Rev3.3f",
    j2_r_m=0.0692,
    j2_z_m=0.1166,
    l1_m=0.1400,
    l2_m=0.1550,
    l_wrist_m=0.0637,
    z_pad_m=0.0600,
    j4_offset_m=0.0,
    jaw_min_mm=0.6,
    jaw_max_mm=84.6,
    j5_range_deg=(-157.2, 162.8),
    max_reach_m=0.4187,
)

# Legacy Rev 2.1 parity baseline
TX101_REV21_SPEC = PlanarArmSpec(
    name="TX-101_Rev2.1",
    j2_r_m=0.0692,
    j2_z_m=0.1166,
    l1_m=0.1160,
    l2_m=0.1350,
    l_wrist_m=0.0610,
    z_pad_m=0.0800,
    j4_offset_m=0.0,
    jaw_min_mm=0.6,
    jaw_max_mm=84.6,
    j5_range_deg=(-157.2, 162.8),
    max_reach_m=0.360,
)


def solve_task_pose(
    arm: PlanarArmSpec,
    r_m: float,
    z_m: float,
    tilt_deg: float,
    jaw_mm: float,
    j5_deg: float,
) -> tuple[bool, str]:
    """Check whether (r, z, tilt, jaw, j5) is feasible for `arm`.

    Returns (feasible, failure_class) with failure_class in:
      {"ok", "jaw_grasp", "j5_roll", "reach", "ik_no_solution"}
    """
    if not (arm.jaw_min_mm <= jaw_mm <= arm.jaw_max_mm):
        return False, "jaw_grasp"
    if not (arm.j5_range_deg[0] <= j5_deg <= arm.j5_range_deg[1]):
        return False, "j5_roll"

    # Effective tool tip distance below wrist center along approach vector
    l_eff = arm.l_wrist_m + arm.z_pad_m
    th = math.radians(tilt_deg)
    # Approach points downward tilted outward by th from vertical
    rw = r_m - l_eff * math.sin(th)
    zw = z_m + l_eff * math.cos(th)
    dx = rw - arm.j2_r_m
    dz = zw - arm.j2_z_m
    d = math.hypot(dx, dz)

    if d > arm.l1_m + arm.l2_m - 1e-4:
        return False, "reach"
    if d < abs(arm.l1_m - arm.l2_m) + 1e-4:
        return False, "ik_no_solution"
    return True, "ok"


def sample_envelope_poses(
    n: int,
    r_range_m: tuple[float, float],
    z_range_m: tuple[float, float],
    tilt_max_deg: float,
    jaw_range_mm: tuple[float, float],
    seed: int = 20261228,
) -> list[dict[str, float]]:
    rng = random.Random(seed)
    return [
        {
            "r_m": rng.uniform(*r_range_m),
            "z_m": rng.uniform(*z_range_m),
            "tilt_deg": rng.uniform(0.0, tilt_max_deg),
            "jaw_mm": rng.uniform(*jaw_range_mm),
            "j5_deg": rng.uniform(-135.0, 135.0),
        }
        for _ in range(n)
    ]


def eval_direction(
    src: PlanarArmSpec,
    dst: PlanarArmSpec,
    candidates: list[dict[str, float]],
) -> dict[str, Any]:
    src_ok = [p for p in candidates if solve_task_pose(src, **p)[0]]
    passed = 0
    fails: dict[str, int] = {"reach": 0, "j5_roll": 0, "jaw_grasp": 0, "ik_no_solution": 0}
    for p in src_ok:
        ok, cls = solve_task_pose(dst, **p)
        if ok:
            passed += 1
        else:
            fails[cls] = fails.get(cls, 0) + 1
    total = len(src_ok)
    rate = (100.0 * passed / total) if total else 0.0
    return {
        "src": src.name,
        "dst": dst.name,
        "src_feasible_count": total,
        "dst_retargeted_pass": passed,
        "retarget_rate_pct": round(rate, 2),
        "failure_classes": fails,
    }


def run_study(n_samples: int = 1200) -> dict[str, Any]:
    chess_env = sample_envelope_poses(
        n_samples, (0.105, 0.290), (0.015, 0.065), 15.0, (12.0, 26.0), seed=101
    )
    so101_full = sample_envelope_poses(
        n_samples, (0.105, 0.322), (0.005, 0.120), 20.0, (2.0, 40.0), seed=202
    )
    tx101_full = sample_envelope_poses(
        n_samples, (0.105, 0.418), (0.005, 0.120), 20.0, (0.6, 84.6), seed=303
    )

    return {
        "status": "SIM_SCREENING_ONLY",
        "open_physical_gates": "G2-G15",
        "decision": "OPTION_1_KEEP_REV33F_RETARGETING_FIRST",
        "chess_v1_shared_envelope": {
            "so101_to_tx101_rev33f": eval_direction(SO101_SPEC, TX101_REV33F_SPEC, chess_env),
            "tx101_rev33f_to_so101": eval_direction(TX101_REV33F_SPEC, SO101_SPEC, chess_env),
            "so101_to_tx101_rev21": eval_direction(SO101_SPEC, TX101_REV21_SPEC, chess_env),
        },
        "so101_full_envelope": {
            "so101_to_tx101_rev33f": eval_direction(SO101_SPEC, TX101_REV33F_SPEC, so101_full),
            "so101_to_tx101_rev21": eval_direction(SO101_SPEC, TX101_REV21_SPEC, so101_full),
        },
        "tx101_full_envelope": {
            "tx101_rev33f_to_so101": eval_direction(TX101_REV33F_SPEC, SO101_SPEC, tx101_full),
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json-out", default="")
    args = ap.parse_args()
    rep = run_study()
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(rep, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
