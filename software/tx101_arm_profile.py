# SPDX-License-Identifier: Apache-2.0
"""Pure-stdlib runtime per-arm calibration profile & Navigator/Driver classifier.

Implements the `tx101_arm_profile_v1` contract derived from Founder Addenda 11 & 12
and TX-101 Rev 3.3f's MuJoCo 4.2.0 perturbed-twin sweep:
  - Separates systematic (calibratable) biases from random variance envelopes.
  - Provides bounded EWMA residual updates gated on settled, fault-free states.
  - Sits Safety Guard outside Navigator/Driver: stop-only, never relaxed by EWMA.

SIM_SCREENING_ONLY: physical gates G2-G15 remain OPEN (HOLD_PRE_PO).
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, replace
from typing import Any

SCHEMA_VERSION = "tx101_arm_profile_v1"
MAX_ENCODER_OFFSET_RAD = 0.15
MAX_BACKLASH_DEG = 3.0
MAX_LATENCY_MS = 100.0
MAX_JAW_ASYMMETRY_MM = 3.0
MAX_JAW_PLAY_MM = 2.0

# Panel #176 reconciled OODA operating contract constants
OBSERVATION_SOURCE_LABEL = "live sensed observations (REAL_COMPATIBLE)"
MAX_INCREMENTAL_TWIN_PATCHES = 2
NO_SIM_SOLUTION_STATUS = "NO_SIM_SOLUTION_FOUND_IN_ESTIMATED_TWIN"
SIM_FAILURE_TRIAGE_CLASSES = ("INFEASIBLE", "TWIN_ERROR", "SOLVER_BUDGET")

# Immutable baseline hardware safety ceilings (never widened at runtime).
HARD_MAX_JAW_FORCE_N = 6.0
HARD_MAX_SLIP_TRIP_DEG = 2.5
HARD_MAX_J2_TORQUE_NM = 17.0


@dataclass(frozen=True)
class SafetyCeilings:
    max_jaw_force_n: float = HARD_MAX_JAW_FORCE_N
    max_slip_trip_deg: float = HARD_MAX_SLIP_TRIP_DEG
    max_j2_torque_nm: float = HARD_MAX_J2_TORQUE_NM


@dataclass(frozen=True)
class TaskAbsorbBand:
    max_pose_err_mm: float
    max_neighbor_shift_mm: float | None = None
    min_pad_mu: float = 0.55
    course_correct_factor: float = 2.0


@dataclass(frozen=True)
class ArmProfile:
    schema_version: str = SCHEMA_VERSION
    node_id: str = "tx101-sim-default"
    encoder_offset_rad: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    backlash_deg: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    jaw_asymmetry_mm: float = 0.0
    jaw_play_mm: float = 0.0
    control_latency_ms: float = 0.0
    absorb_bands: dict[str, TaskAbsorbBand] | None = None
    safety_ceilings: SafetyCeilings = SafetyCeilings()


def default_arm_profile(node_id: str = "tx101-sim-default") -> ArmProfile:
    """Return the verified Rev 3.3f default arm profile template."""
    return ArmProfile(
        schema_version=SCHEMA_VERSION,
        node_id=node_id,
        encoder_offset_rad=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        backlash_deg=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        jaw_asymmetry_mm=0.0,
        jaw_play_mm=0.0,
        control_latency_ms=0.0,
        absorb_bands={
            "fragile_egg_soft_close": TaskAbsorbBand(
                max_pose_err_mm=2.0,
                max_neighbor_shift_mm=None,
                min_pad_mu=0.55,
            ),
            "hex_driver_j5_socket_insert": TaskAbsorbBand(
                max_pose_err_mm=4.0,
                max_neighbor_shift_mm=None,
                min_pad_mu=0.55,
            ),
            "chess_crowded_rank_pick_place": TaskAbsorbBand(
                max_pose_err_mm=2.0,
                max_neighbor_shift_mm=2.0,
                min_pad_mu=0.55,
            ),
        },
        safety_ceilings=SafetyCeilings(),
    )


def _is_finite(val: float) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def validate_profile(profile: ArmProfile) -> list[str]:
    """Validate schema, bounds, and immutable safety ceilings; empty list = valid."""
    errs: list[str] = []
    if profile.schema_version != SCHEMA_VERSION:
        errs.append(f"schema_version must be {SCHEMA_VERSION!r}, got {profile.schema_version!r}")

    if len(profile.encoder_offset_rad) != 6:
        errs.append(f"encoder_offset_rad length must be 6, got {len(profile.encoder_offset_rad)}")
    else:
        for i, v in enumerate(profile.encoder_offset_rad):
            if not _is_finite(v) or abs(float(v)) > MAX_ENCODER_OFFSET_RAD:
                errs.append(f"encoder_offset_rad[{i}]={v} out of [-{MAX_ENCODER_OFFSET_RAD}, {MAX_ENCODER_OFFSET_RAD}]")

    if len(profile.backlash_deg) != 6:
        errs.append(f"backlash_deg length must be 6, got {len(profile.backlash_deg)}")
    else:
        for i, v in enumerate(profile.backlash_deg):
            if not _is_finite(v) or not (0.0 <= float(v) <= MAX_BACKLASH_DEG):
                errs.append(f"backlash_deg[{i}]={v} out of [0.0, {MAX_BACKLASH_DEG}]")

    if not _is_finite(profile.control_latency_ms) or not (0.0 <= float(profile.control_latency_ms) <= MAX_LATENCY_MS):
        errs.append(f"control_latency_ms={profile.control_latency_ms} out of [0.0, {MAX_LATENCY_MS}]")

    if not _is_finite(profile.jaw_asymmetry_mm) or abs(float(profile.jaw_asymmetry_mm)) > MAX_JAW_ASYMMETRY_MM:
        errs.append(f"jaw_asymmetry_mm={profile.jaw_asymmetry_mm} out of [-{MAX_JAW_ASYMMETRY_MM}, {MAX_JAW_ASYMMETRY_MM}]")

    if not _is_finite(profile.jaw_play_mm) or not (0.0 <= float(profile.jaw_play_mm) <= MAX_JAW_PLAY_MM):
        errs.append(f"jaw_play_mm={profile.jaw_play_mm} out of [0.0, {MAX_JAW_PLAY_MM}]")

    sc = profile.safety_ceilings
    if not _is_finite(sc.max_jaw_force_n) or sc.max_jaw_force_n <= 0.0 or sc.max_jaw_force_n > HARD_MAX_JAW_FORCE_N:
        errs.append(f"safety_ceilings.max_jaw_force_n={sc.max_jaw_force_n} exceeds hard cap {HARD_MAX_JAW_FORCE_N}")
    if not _is_finite(sc.max_slip_trip_deg) or sc.max_slip_trip_deg <= 0.0 or sc.max_slip_trip_deg > HARD_MAX_SLIP_TRIP_DEG:
        errs.append(f"safety_ceilings.max_slip_trip_deg={sc.max_slip_trip_deg} exceeds hard cap {HARD_MAX_SLIP_TRIP_DEG}")
    if not _is_finite(sc.max_j2_torque_nm) or sc.max_j2_torque_nm <= 0.0 or sc.max_j2_torque_nm > HARD_MAX_J2_TORQUE_NM:
        errs.append(f"safety_ceilings.max_j2_torque_nm={sc.max_j2_torque_nm} exceeds hard cap {HARD_MAX_J2_TORQUE_NM}")

    if not profile.absorb_bands:
        errs.append("absorb_bands must be non-empty")
    else:
        for name, band in profile.absorb_bands.items():
            if not _is_finite(band.max_pose_err_mm) or band.max_pose_err_mm <= 0.0:
                errs.append(f"absorb_bands[{name}].max_pose_err_mm must be > 0")
            if band.max_neighbor_shift_mm is not None and (
                not _is_finite(band.max_neighbor_shift_mm) or band.max_neighbor_shift_mm <= 0.0
            ):
                errs.append(f"absorb_bands[{name}].max_neighbor_shift_mm must be > 0 when set")
            if not _is_finite(band.min_pad_mu) or band.min_pad_mu <= 0.0:
                errs.append(f"absorb_bands[{name}].min_pad_mu must be > 0")
            if not _is_finite(band.course_correct_factor) or band.course_correct_factor < 1.0:
                errs.append(f"absorb_bands[{name}].course_correct_factor must be >= 1.0")

    return errs


def compensate_command(
    q_nom_rad: tuple[float, ...] | list[float],
    direction_sign: tuple[int, ...] | list[int],
    profile: ArmProfile,
) -> tuple[float, ...]:
    """Remove systematic encoder offset and half-backlash deadband from joint targets."""
    if len(q_nom_rad) != 6 or len(direction_sign) != 6:
        raise ValueError("q_nom_rad and direction_sign must each have length 6")
    out: list[float] = []
    for i in range(6):
        s = 0 if direction_sign[i] == 0 else (1 if direction_sign[i] > 0 else -1)
        half_bl_rad = 0.5 * math.radians(profile.backlash_deg[i]) * s
        out.append(float(q_nom_rad[i]) - float(profile.encoder_offset_rad[i]) - half_bl_rad)
    return tuple(out)


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def update_residual_ewma(
    profile: ArmProfile,
    observed_residual_rad: tuple[float, ...] | list[float],
    *,
    settled: bool,
    safety_fault_active: bool,
    alpha: float = 0.10,
    max_step_rad: float = 0.01,
) -> ArmProfile:
    """Update systematic encoder offsets by clamped EWMA only when settled & fault-free."""
    if not settled or safety_fault_active:
        return profile
    if len(observed_residual_rad) != 6:
        raise ValueError("observed_residual_rad must have length 6")
    if not (0.0 < alpha <= 1.0):
        raise ValueError("alpha must be in (0, 1]")
    if max_step_rad <= 0.0:
        raise ValueError("max_step_rad must be > 0")

    new_offsets: list[float] = []
    for i in range(6):
        r = float(observed_residual_rad[i])
        if not math.isfinite(r):
            new_offsets.append(float(profile.encoder_offset_rad[i]))
            continue
        step = _clamp(alpha * r, -max_step_rad, max_step_rad)
        new_offsets.append(_clamp(float(profile.encoder_offset_rad[i]) + step, -MAX_ENCODER_OFFSET_RAD, MAX_ENCODER_OFFSET_RAD))
    return replace(profile, encoder_offset_rad=tuple(new_offsets), safety_ceilings=profile.safety_ceilings)


def classify_deviation(
    task_name: str,
    *,
    pose_err_mm: float,
    jaw_force_n: float = 0.0,
    neighbor_shift_mm: float = 0.0,
    belt_slip_deg: float = 0.0,
    j2_torque_nm: float = 0.0,
    profile: ArmProfile | None = None,
) -> tuple[str, str]:
    """Classify runtime deviation for Safety Guard / Navigator / Driver (Addendum 11+12)."""
    prof = profile if profile is not None else default_arm_profile()
    sc = prof.safety_ceilings

    # Safety Guard runs strictly outside Navigator/Driver (stop-only).
    if jaw_force_n > sc.max_jaw_force_n:
        return ("SAFETY_STOP", f"jaw_force_n={jaw_force_n:.2f} > {sc.max_jaw_force_n:.2f}")
    if belt_slip_deg >= sc.max_slip_trip_deg:
        return ("SAFETY_STOP", f"belt_slip_deg={belt_slip_deg:.2f} >= {sc.max_slip_trip_deg:.2f}")
    if j2_torque_nm > sc.max_j2_torque_nm:
        return ("SAFETY_STOP", f"j2_torque_nm={j2_torque_nm:.2f} > {sc.max_j2_torque_nm:.2f}")

    if not prof.absorb_bands or task_name not in prof.absorb_bands:
        raise KeyError(f"Unknown task_name for absorb band lookup: {task_name!r}")
    band = prof.absorb_bands[task_name]

    pose_ok_absorb = pose_err_mm <= band.max_pose_err_mm
    nb_ok_absorb = band.max_neighbor_shift_mm is None or neighbor_shift_mm <= band.max_neighbor_shift_mm
    if pose_ok_absorb and nb_ok_absorb:
        return ("ABSORB", f"pose_err_mm={pose_err_mm:.2f} <= {band.max_pose_err_mm:.2f}")

    cc_pose = band.max_pose_err_mm * band.course_correct_factor
    cc_nb = None if band.max_neighbor_shift_mm is None else band.max_neighbor_shift_mm * band.course_correct_factor
    pose_ok_cc = pose_err_mm <= cc_pose
    nb_ok_cc = cc_nb is None or neighbor_shift_mm <= cc_nb
    if pose_ok_cc and nb_ok_cc:
        return ("COURSE_CORRECT", f"pose_err_mm={pose_err_mm:.2f} within {cc_pose:.2f}mm band")

    return (
        "RESTART_OODA",
        f"pose_err_mm={pose_err_mm:.2f} (limit {cc_pose:.2f}mm), neighbor_shift_mm={neighbor_shift_mm:.2f}",
    )


def profile_to_json(profile: ArmProfile) -> str:
    """Serialize ArmProfile deterministically for local node persistence."""
    payload = asdict(profile)
    payload["encoder_offset_rad"] = list(profile.encoder_offset_rad)
    payload["backlash_deg"] = list(profile.backlash_deg)
    return json.dumps(payload, indent=2, sort_keys=True) + "\n"


def profile_from_json(text: str) -> ArmProfile:
    """Deserialize ArmProfile from local node JSON."""
    raw = json.loads(text)
    bands_raw = raw.get("absorb_bands") or {}
    bands = {k: TaskAbsorbBand(**v) for k, v in bands_raw.items()} if bands_raw else None
    sc_raw = raw.get("safety_ceilings") or {}
    return ArmProfile(
        schema_version=str(raw["schema_version"]),
        node_id=str(raw["node_id"]),
        encoder_offset_rad=tuple(float(x) for x in raw["encoder_offset_rad"]),
        backlash_deg=tuple(float(x) for x in raw["backlash_deg"]),
        jaw_asymmetry_mm=float(raw["jaw_asymmetry_mm"]),
        jaw_play_mm=float(raw["jaw_play_mm"]),
        control_latency_ms=float(raw["control_latency_ms"]),
        absorb_bands=bands,
        safety_ceilings=SafetyCeilings(**sc_raw),
    )


def verify_zero_slam_prelock(
    q_present_rad: tuple[float, ...] | list[float],
    q_cmd_rad: tuple[float, ...] | list[float],
    *,
    brake_energized: bool,
    torque_enabled: bool,
    max_prelock_err_rad: float = 0.005,
) -> tuple[bool, str]:
    """Fail-closed pop-os Stage-0 zero-slam rule adapted for TX-101 AMT212B-V + G2 brake + DRV8873H.

    Requires commanded joint targets to match live AMT212B-V positions within
    `max_prelock_err_rad` before either the 24 V passive brake releases (`brake_energized=True`)
    or the DRV8873H H-bridge exits Hi-Z (`torque_enabled=True`).
    """
    if len(q_present_rad) != 6 or len(q_cmd_rad) != 6:
        return (False, f"expected 6 joints, got present={len(q_present_rad)} cmd={len(q_cmd_rad)}")
    if not _is_finite(max_prelock_err_rad) or float(max_prelock_err_rad) < 0.0:
        return (False, f"invalid max_prelock_err_rad={max_prelock_err_rad}")

    max_err = 0.0
    worst_j = 0
    for i, (qp, qc) in enumerate(zip(q_present_rad, q_cmd_rad)):
        if not (_is_finite(qp) and _is_finite(qc)):
            return (False, f"non-finite joint value at j{i+1}: present={qp} cmd={qc}")
        err = abs(float(qc) - float(qp))
        if err > max_err:
            max_err = err
            worst_j = i + 1

    if (brake_energized or torque_enabled) and max_err > float(max_prelock_err_rad):
        return (
            False,
            f"zero_slam_block: j{worst_j} err={max_err:.4f} rad > {float(max_prelock_err_rad):.4f} rad "
            f"(brake_energized={brake_energized}, torque_enabled={torque_enabled})",
        )
    if not (brake_energized or torque_enabled):
        return (True, f"safe_unenergized (max_err={max_err:.4f} rad)")
    return (True, f"prelocked_ok (max_err={max_err:.4f} rad <= {float(max_prelock_err_rad):.4f} rad)")


def triage_sim_failure(
    cause: str,
    *,
    patch_count: int = 0,
    calibrated_unsat: bool = False,
) -> dict[str, Any]:
    """Panel #176 3-way sim-failure triage & K_patch <= 2 bounded twin-patch guard."""
    if cause not in SIM_FAILURE_TRIAGE_CLASSES:
        raise ValueError(f"cause must be one of {SIM_FAILURE_TRIAGE_CLASSES}, got {cause!r}")
    if isinstance(patch_count, bool) or not isinstance(patch_count, int) or patch_count < 0:
        raise ValueError(f"patch_count must be a non-negative int, got {patch_count!r}")
    return {
        "status": NO_SIM_SOLUTION_STATUS,
        "observation_source": OBSERVATION_SOURCE_LABEL,
        "cause": cause,
        "patch_count": patch_count,
        "max_incremental_twin_patches": MAX_INCREMENTAL_TWIN_PATCHES,
        "requires_cold_rebuild": patch_count >= MAX_INCREMENTAL_TWIN_PATCHES,
        "allow_reobserve": (not calibrated_unsat) and (cause != "INFEASIBLE"),
    }


def verify_safe_park_transition(
    q_present_rad: tuple[float, ...] | list[float],
    q_park_rad: tuple[float, ...] | list[float],
    *,
    pan_tol_rad: float = 0.15,
    z_retract_ok: bool,
) -> tuple[bool, str]:
    """Fail-closed trial06 park guard: block low park sweeps when pan is off-home without vertical retract."""
    if len(q_present_rad) != 6 or len(q_park_rad) != 6:
        return (False, f"expected 6 joints, got present={len(q_present_rad)} park={len(q_park_rad)}")
    if not _is_finite(pan_tol_rad) or float(pan_tol_rad) < 0.0:
        return (False, f"invalid pan_tol_rad={pan_tol_rad}")
    if not all(_is_finite(v) for v in (*q_present_rad, *q_park_rad)):
        return (False, "non-finite joint angle in park transition check")

    pan_err = abs(float(q_present_rad[0]) - float(q_park_rad[0]))
    if pan_err > float(pan_tol_rad) and not z_retract_ok:
        return (
            False,
            f"park_sweep_block: pan_err={pan_err:.3f} rad > {float(pan_tol_rad):.3f} rad without z_retract_ok",
        )
    return (
        True,
        f"park_safe_ok: pan_err={pan_err:.3f} rad z_retract_ok={z_retract_ok}",
    )


def tare_pad_self_friction(
    raw_signal: float,
    empty_close_baseline: float,
    *,
    contact_margin: float = 0.05,
) -> tuple[float, bool]:
    """Subtract unloaded tape/pad self-friction before declaring contact (avoids trial06 16.4% false trigger)."""
    for name, val in (
        ("raw_signal", raw_signal),
        ("empty_close_baseline", empty_close_baseline),
        ("contact_margin", contact_margin),
    ):
        if not _is_finite(val) or float(val) < 0.0:
            raise ValueError(f"{name} must be finite and >= 0, got {val!r}")
    net = max(0.0, float(raw_signal) - float(empty_close_baseline))
    return (round(net, 6), net >= float(contact_margin))


TACTILE_SCHEMA_VERSION = "zk0_interactive_probe_v1"
TX101_DEFAULT_TACTILE_STACK = (
    "G11-FTO foil strain gauge (350 ohm + INA333/HX711)",
    "2x LDT0-028K piezo contact trigger",
    "DRV8873H/DRV8243H-Q1 IPROPI current sense",
    "S3/S4 touch-off Z datum",
)
TX101_LAB_BAROMETRIC_NOTE = "LPS28DFW: EXPERIMENTAL_RESEARCH_ONLY_PENDING_FTO_COUNSEL"


def build_interactive_probe_record(
    *,
    object_class: str,
    jaw_width_at_current_knee_mm: float,
    touchdown_z_mm: float,
    cam_slip_tilt_deg: float,
    lift_onset_i_delta_a: float,
    is_physical_bench: bool = False,
    g11_alpha_k_calibrated: bool = False,
    include_lab_barometric: bool = False,
) -> dict[str, Any]:
    """Map TX-101 sensing into SO-101's exact interactive_probe / zk0-asset-index-v1 schema.

    Promotes `T1_ESTIMATE -> T2_BENCH_VERIFIED` ONLY on real physical bench runs
    with calibrated G11 alpha/k constants (fail-closed against sim-only overclaims).
    """
    if not isinstance(object_class, str) or not object_class.strip():
        raise ValueError("object_class must be a non-empty string")
    for nm, val in (
        ("jaw_width_at_current_knee_mm", jaw_width_at_current_knee_mm),
        ("touchdown_z_mm", touchdown_z_mm),
        ("cam_slip_tilt_deg", cam_slip_tilt_deg),
        ("lift_onset_i_delta_a", lift_onset_i_delta_a),
    ):
        if not _is_finite(val):
            raise ValueError(f"{nm} must be finite, got {val!r}")
    if float(jaw_width_at_current_knee_mm) < 0.0 or float(cam_slip_tilt_deg) < 0.0 or float(lift_onset_i_delta_a) < 0.0:
        raise ValueError("jaw_width_at_current_knee_mm, cam_slip_tilt_deg, and lift_onset_i_delta_a must be >= 0")

    promoted = bool(is_physical_bench and g11_alpha_k_calibrated)
    tier = "T2_BENCH_VERIFIED" if promoted else "T1_ESTIMATE"
    sensors = list(TX101_DEFAULT_TACTILE_STACK)
    if include_lab_barometric:
        sensors.append(TX101_LAB_BAROMETRIC_NOTE)

    return {
        "schema_version": TACTILE_SCHEMA_VERSION,
        "embodiment": "tx101_rev33f",
        "object_class": object_class.strip(),
        "trust_tier": tier,
        "evidence_class": "PHYSICAL_BENCH" if is_physical_bench else "SIM_SCREENING_ONLY",
        "g11_alpha_k_calibrated": bool(g11_alpha_k_calibrated),
        "sensors": sensors,
        # Exact SO-101 interactive_probe field parity:
        "jaw_width_at_current_knee_mm": round(float(jaw_width_at_current_knee_mm), 3),
        "touchdown_z_mm": round(float(touchdown_z_mm), 3),
        "cam_slip_tilt_deg": round(float(cam_slip_tilt_deg), 3),
        "lift_onset_i_delta_a": round(float(lift_onset_i_delta_a), 4),
    }
