# SPDX-License-Identifier: Apache-2.0
"""SO-101 <-> TX-101 Rev 2.1 Drop-In Joint, Aperture & Scene Adapter.

Pure-stdlib + optional XML helper for reusing SO-101 LeRobot datasets, MuJoCo
scenes, and controllers directly on TX-101 hardware/simulation with zero edits
to certified SO-101 task environments.

Status: SIM_SCREENING_ONLY (Physical gates G2-G15 OPEN).
"""
from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Sequence

SO101_JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

# TX-101 Rev 2.1 4-bar parallel-jaw linear coupling:
#   jaw_slide_m  = J6_SLIDE_M_PER_RAD * gripper_rad
#   inner_gap_mm = JAW_BASE_GAP_MM + 2.0 * (J6_SLIDE_M_PER_RAD * 1000.0) * gripper_rad
# Strictly parallel (0.0 deg wedge angle) across 0.60 .. 84.60 mm!
J6_SLIDE_M_PER_RAD: float = 0.028
JAW_BASE_GAP_MM: float = 0.60
JAW_MAX_SLIDE_M: float = 0.042

# Joint-axis sign mapping from SO-101 drop-in model -> native TX-101 model_A_mu1p2_tilt12.xml
# (shoulder_pan has axis -Z in SO-101 vs +Z in native TX-101; wrist_roll is -X vs +X)
_DROPIN_TO_NATIVE_SIGN: tuple[float, ...] = (-1.0, 1.0, 1.0, 1.0, -1.0)

# TX-101 Rev 2.1 peak torque ceilings (N*m) matching simulation/tx101_so101_dropin.xml
TX101_TORQUE_LIMITS_NM: dict[str, float] = {
    "shoulder_pan": 10.0,
    "shoulder_lift": 17.0,
    "elbow_flex": 17.0,
    "wrist_flex": 2.4,
    "wrist_roll": 2.0,
    "gripper": 2.2,
}


def gripper_rad_to_aperture_mm(grip_rad: float) -> float:
    """Return inner silicone-pad gap (mm) for a given SO-101-compatible gripper angle (rad)."""
    slide_m = max(0.0, min(JAW_MAX_SLIDE_M, J6_SLIDE_M_PER_RAD * float(grip_rad)))
    return JAW_BASE_GAP_MM + 2.0 * slide_m * 1000.0


def aperture_mm_to_j6_slide_m(aperture_mm: float) -> float:
    """Return per-jaw parallel slide displacement (m) for a target inner pad gap (mm)."""
    clamped = max(JAW_BASE_GAP_MM, float(aperture_mm))
    return min(JAW_MAX_SLIDE_M, (clamped - JAW_BASE_GAP_MM) / 2000.0)


def aperture_mm_to_gripper_rad(aperture_mm: float) -> float:
    """Return SO-101-compatible virtual gripper command (rad) for a target inner pad gap (mm)."""
    return aperture_mm_to_j6_slide_m(aperture_mm) / J6_SLIDE_M_PER_RAD


def so101_q_to_tx101_q(q_so101: Sequence[float]) -> list[float]:
    """Map SO-101 6-DOF joint vector [pan, lift, elbow, wrist_flex, wrist_roll, gripper] (rad)
    to native TX-101 [j1, j2, j3, j4, j5, j6_slide_m] (rad, ..., m)."""
    if len(q_so101) != 6:
        raise ValueError(f"Expected 6 joint values, got {len(q_so101)}")
    out = [float(q_so101[i]) * _DROPIN_TO_NATIVE_SIGN[i] for i in range(5)]
    out.append(J6_SLIDE_M_PER_RAD * float(q_so101[5]))
    return out


def tx101_q_to_so101_q(q_tx101: Sequence[float]) -> list[float]:
    """Exact inverse of so101_q_to_tx101_q()."""
    if len(q_tx101) != 6:
        raise ValueError(f"Expected 6 joint values, got {len(q_tx101)}")
    out = [float(q_tx101[i]) * _DROPIN_TO_NATIVE_SIGN[i] for i in range(5)]
    out.append(float(q_tx101[5]) / J6_SLIDE_M_PER_RAD)
    return out


def swap_so101_arm_include(scene_xml_text: str, tx101_arm_xml_path: str | Path) -> tuple[str, int]:
    """Replace an SO-101 <include file="..."/> line with TX-101 drop-in MJCF path.

    Returns (rewritten_xml_text, replacement_count). Never modifies input files on disk.
    """
    return re.subn(
        r'<include\s+file="[^"]*so101[^"]*\.xml"\s*/>',
        f'<include file="{tx101_arm_xml_path}"/>',
        scene_xml_text,
    )


def _mat3_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _rot_z(rad: float) -> list[list[float]]:
    c, s = math.cos(rad), math.sin(rad)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _rot_y_out(rad: float) -> list[list[float]]:
    """Tilt local -Z outward toward +X by `rad` (-R[:, 2] = [+sin(rad), 0, -cos(rad)])."""
    c, s = math.cos(rad), math.sin(rad)
    return [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]]


def radial_min_tilt_candidates(
    target_xy: Sequence[float],
    j2_xy: Sequence[float] = (0.0692, 0.0),
    tilts_deg: Sequence[float] = (15.0, 20.0, 24.0, 28.0, 32.0, 36.0),
    yaws_deg: Sequence[float] = (0.0, 90.0, -90.0, 180.0),
) -> list[list[list[float]]]:
    """Generate outward radial minimal-tilt 3x3 rotation matrices for far-reach placement.

    Replaces coarse cardinal tilts (which left block_stack__spec09 at 38.3 deg edge-tip)
    with minimal tilts aligned along phi = atan2(target_y - j2_y, target_x - j2_x),
    lifting TX-101 Rev 3.3f block_stack from 7/13 -> 10/13 PASS (25/35 zero-weld).

    Pure stdlib: returns a list of 3x3 row-major lists matching SO-101 gripper frame
    convention (local -Z points down/outward along approach vector).
    """
    phi = math.atan2(float(target_xy[1]) - float(j2_xy[1]), float(target_xy[0]) - float(j2_xy[0]))
    rz_phi = _rot_z(phi)
    candidates: list[list[list[float]]] = []
    for tilt_d in tilts_deg:
        r_ax = _mat3_mul(rz_phi, _rot_y_out(math.radians(float(tilt_d))))
        for yaw_d in yaws_deg:
            candidates.append(_mat3_mul(r_ax, _rot_z(math.radians(float(yaw_d)) - phi)))
    return candidates
