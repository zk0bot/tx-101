# SPDX-License-Identifier: Apache-2.0
"""G7 LeRobotDataset v3.0 telemetry validator, quarantine filter & modality.json draft.

Pure Python stdlib (zero third-party runtime deps). Reuses canonical joint
names, additive `tx101.*` telemetry keys, and joint limits directly from
`tx101_lerobot_adapter.py`.

SIM_SCREENING_ONLY: physical G7 dataset recording & GR00T conversion gates remain OPEN.

Usage:
    python software/tx101_dataset_guard.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Mapping, Sequence

try:
    from tx101_lerobot_adapter import LEROBOT_JOINTS, LEROBOT_TO_TX101_JOINT, TX101Config, TX101Robot
except ImportError:  # pragma: no cover
    from software.tx101_lerobot_adapter import LEROBOT_JOINTS, LEROBOT_TO_TX101_JOINT, TX101Config, TX101Robot

DEFAULT_CAMERA_KEYS: tuple[str, ...] = ("top_cam", "front_cam_tilt12", "wrist_cam")
REQUIRED_OBS_KEYS: tuple[str, ...] = tuple(TX101Robot().observation_features.keys())
BOOL_OBS_KEYS: frozenset[str] = frozenset(
    k for k, t in TX101Robot().observation_features.items() if t is bool
)
STR_OBS_KEYS: frozenset[str] = frozenset(
    k for k, t in TX101Robot().observation_features.items() if t is str
)


@dataclass(frozen=True)
class EpisodeAuditResult:
    episode_id: str
    n_frames: int
    accepted: bool
    reject_reasons: tuple[str, ...]
    keepout_blocked_count: int
    max_dt_jitter_frac: float
    first_fault_frame: int | None


@dataclass(frozen=True)
class BoundaryAuditResult:
    """Audit result checking V5 1C segment-boundary action_is_pad leakage."""

    total_samples: int
    total_slots: int
    leaked_samples: int
    leaked_slots: int
    leaked_by_primitive: dict[str, int]
    passed: bool


def clamp_segment_chunk_pad_mask(
    t: int,
    chunk_size: int,
    segment_end_s1: int,
    episode_len: int | None = None,
) -> tuple[list[int], list[bool]]:
    """Build segment-safe action chunk indices and `action_is_pad` mask.

    Clamps future indices to `segment_end_s1 - 1` (never full parent `episode_len`)
    and marks every slot with `t + k >= segment_end_s1` as `action_is_pad=True`.
    Prevents next-primitive action leakage (approach/lift overrun bug).
    """
    if chunk_size <= 0:
        raise ValueError("chunk_size must be positive")
    if segment_end_s1 <= 0:
        raise ValueError("segment_end_s1 must be positive")
    bound = segment_end_s1 if episode_len is None else min(segment_end_s1, episode_len)
    if bound <= 0 or t < 0:
        raise ValueError("Invalid segment bound or frame index")
    last_valid = bound - 1
    indices: list[int] = []
    pad_mask: list[bool] = []
    for k in range(chunk_size):
        raw = t + k
        is_pad = raw >= bound
        indices.append(last_valid if is_pad else raw)
        pad_mask.append(is_pad)
    return indices, pad_mask


def validate_segment_chunk_boundaries(
    samples: Sequence[Mapping[str, object]],
) -> BoundaryAuditResult:
    """Detect unmasked next-primitive leakage past segment end `s1`.

    Each sample mapping expects:
      - `t`: int start frame index
      - `segment_end_s1`: int exclusive segment end index
      - `action_is_pad`: Sequence[bool] of length `chunk_size`
      - `primitive` (optional): str label for per-primitive breakdown
      - `chunk_indices` (optional): Sequence[int] raw parent-episode indices
    """
    leaked_samples = 0
    leaked_slots = 0
    total_slots = 0
    by_prim: dict[str, int] = {}

    for sample in samples:
        t = int(sample["t"])  # type: ignore[arg-type]
        s1 = int(sample["segment_end_s1"])  # type: ignore[arg-type]
        pad_seq = sample["action_is_pad"]
        if not isinstance(pad_seq, Sequence) or isinstance(pad_seq, (str, bytes)):
            raise ValueError("action_is_pad must be a sequence of booleans")
        raw_idx = sample.get("chunk_indices")
        prim = str(sample.get("primitive") or "unknown")
        sample_leaked = 0
        for k, is_pad in enumerate(pad_seq):
            total_slots += 1
            eff_idx = (
                int(raw_idx[k])  # type: ignore[index]
                if isinstance(raw_idx, Sequence) and not isinstance(raw_idx, (str, bytes))
                else t + k
            )
            if eff_idx >= s1 and not bool(is_pad):
                sample_leaked += 1
        if sample_leaked > 0:
            leaked_samples += 1
            leaked_slots += sample_leaked
            by_prim[prim] = by_prim.get(prim, 0) + 1

    return BoundaryAuditResult(
        total_samples=len(samples),
        total_slots=total_slots,
        leaked_samples=leaked_samples,
        leaked_slots=leaked_slots,
        leaked_by_primitive=by_prim,
        passed=(leaked_samples == 0 and leaked_slots == 0),
    )


@dataclass(frozen=True)
class LowLightParkConfig:
    """Hysteresis parameters for dusk 0 W spring-brake parking & sunrise resume."""

    pause_below_gray: float = 8.0
    resume_above_gray: float = 14.0
    pause_confirm_frames: int = 3
    resume_confirm_frames: int = 5
    max_resume_sag_deg: float = 5.0


@dataclass(frozen=True)
class LowLightParkStatus:
    state: str
    motor_enable: bool
    brake_coil_energized: bool
    cameras_released: bool
    estimated_hold_power_w: float
    reason: str


class LowLightBrakeParkStateMachine:
    """Zero-watt spring-brake dark-park controller with zero-drift AMT21 resume.

    Combines live-bench low-light auto-pause (`mean_gray < 8.0`) with TX-101's
    non-PM spring-applied brakes (G2) and absolute AMT21 encoders (G10) so dark
    hours consume 0 W of motor/brake holding power and sunrise resume verifies
    zero drift before re-energizing.
    """

    def __init__(self, config: LowLightParkConfig | None = None) -> None:
        self.config = config or LowLightParkConfig()
        if self.config.resume_above_gray <= self.config.pause_below_gray:
            raise ValueError("resume_above_gray must exceed pause_below_gray for hysteresis")
        self.state = "active"
        self._dark_count = 0
        self._bright_count = 0
        self._park_reason = ""

    def confirm_witness_home(self) -> None:
        """Clear latched witness-home lockout after manual 3.2 mm M3 pin check."""
        if self.state == "fault_requires_witness_home":
            self.state = "active"
            self._dark_count = 0
            self._bright_count = 0
            self._park_reason = ""

    def update(
        self,
        mean_gray: float,
        *,
        amt21_valid: bool = True,
        measured_sag_deg: float = 0.0,
        active_brake_power_w: float = 6.0,
    ) -> LowLightParkStatus:
        if not math.isfinite(mean_gray):
            raise ValueError("mean_gray must be finite")
        if self.state == "fault_requires_witness_home":
            return LowLightParkStatus(
                state=self.state,
                motor_enable=False,
                brake_coil_energized=False,
                cameras_released=True,
                estimated_hold_power_w=0.0,
                reason=self._park_reason or "witness_home_required",
            )

        if self.state == "active":
            if mean_gray < self.config.pause_below_gray:
                self._dark_count += 1
                self._bright_count = 0
                if self._dark_count >= self.config.pause_confirm_frames:
                    self.state = "paused_low_light"
                    self._dark_count = 0
                    self._park_reason = "low_light_park"
                    return LowLightParkStatus(
                        state=self.state,
                        motor_enable=False,
                        brake_coil_energized=False,
                        cameras_released=True,
                        estimated_hold_power_w=0.0,
                        reason=self._park_reason,
                    )
            else:
                self._dark_count = 0
            return LowLightParkStatus(
                state=self.state,
                motor_enable=True,
                brake_coil_energized=True,
                cameras_released=False,
                estimated_hold_power_w=active_brake_power_w,
                reason="ok",
            )

        # state == "paused_low_light"
        if mean_gray >= self.config.resume_above_gray:
            self._bright_count += 1
            if self._bright_count >= self.config.resume_confirm_frames:
                self._bright_count = 0
                if not amt21_valid:
                    self.state = "fault_requires_witness_home"
                    self._park_reason = "amt21_invalid_on_sunrise"
                elif abs(measured_sag_deg) > self.config.max_resume_sag_deg:
                    self.state = "fault_requires_witness_home"
                    self._park_reason = "excessive_park_sag"
                else:
                    self.state = "active"
                    self._park_reason = ""
                    return LowLightParkStatus(
                        state=self.state,
                        motor_enable=True,
                        brake_coil_energized=True,
                        cameras_released=False,
                        estimated_hold_power_w=active_brake_power_w,
                        reason="sunrise_resumed_zero_drift",
                    )
        else:
            self._bright_count = 0

        return LowLightParkStatus(
            state=self.state,
            motor_enable=False,
            brake_coil_energized=False,
            cameras_released=True,
            estimated_hold_power_w=0.0,
            reason=self._park_reason or "low_light_park",
        )


def validate_episode_frames(
    frames: Sequence[Mapping[str, float | bool | str]],
    *,
    episode_id: str = "ep_000",
    expected_dt_s: float = 0.02,
    max_dt_jitter_frac: float = 0.25,
    joint_limit_eps_rad: float = 1e-3,
    config: TX101Config | None = None,
) -> EpisodeAuditResult:
    """Validate recorded TX-101 observation frames against the LeRobot v3 contract.

    `tx101.keepout_blocked` is counted as a non-quarantining warning (consistent
    with TX101Robot's recovery contract), whereas slip/bus/stall/quarantine,
    non-finite values, missing schema keys, joint-limit breaches, and timing
    violations reject the episode from training export.
    """
    cfg = config or TX101Config(control_dt_s=expected_dt_s)
    if expected_dt_s <= 0.0:
        raise ValueError("expected_dt_s must be positive")
    if not frames:
        return EpisodeAuditResult(episode_id, 0, False, ("empty_episode",), 0, 0.0, 0)

    reasons: list[str] = []
    seen_reasons: set[str] = set()
    first_fault: int | None = None
    keepout_hits = 0
    max_jitter = 0.0
    prev_ts: float | None = None

    def _flag(reason: str, idx: int) -> None:
        nonlocal first_fault
        if reason not in seen_reasons:
            seen_reasons.add(reason)
            reasons.append(reason)
        if first_fault is None:
            first_fault = idx

    for idx, frame in enumerate(frames):
        missing = [k for k in REQUIRED_OBS_KEYS if k not in frame]
        if missing:
            _flag(f"missing_keys:{','.join(sorted(missing)[:3])}", idx)
            continue

        for k in REQUIRED_OBS_KEYS:
            val = frame[k]
            if k in BOOL_OBS_KEYS:
                if not isinstance(val, bool):
                    _flag(f"bad_bool_type:{k}", idx)
            elif k in STR_OBS_KEYS:
                if not isinstance(val, str):
                    _flag(f"bad_str_type:{k}", idx)
            else:
                if not isinstance(val, (int, float)) or isinstance(val, bool) or not math.isfinite(float(val)):
                    _flag(f"non_finite_value:{k}", idx)

        for lr_j, tx_j in LEROBOT_TO_TX101_JOINT.items():
            key = f"{lr_j}.pos"
            val = frame.get(key)
            if isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val)):
                lo, hi = cfg.joint_limits(tx_j)
                if float(val) < lo - joint_limit_eps_rad or float(val) > hi + joint_limit_eps_rad:
                    _flag(f"joint_limit_exceeded:{lr_j}", idx)

        if bool(frame.get("tx101.episode_quarantined")):
            q_reason = str(frame.get("tx101.quarantine_reason") or "episode_quarantined")
            _flag(q_reason, idx)
        if bool(frame.get("tx101.slip_fault")):
            _flag("belt_slip", idx)
        if bool(frame.get("tx101.bus_fault")):
            _flag("bus_overvoltage", idx)
        if bool(frame.get("tx101.stall_fault")):
            _flag("stall_timeout", idx)
        if bool(frame.get("tx101.keepout_blocked")):
            keepout_hits += 1

        if "timestamp_s" in frame:
            ts_raw = frame["timestamp_s"]
            if not isinstance(ts_raw, (int, float)) or isinstance(ts_raw, bool) or not math.isfinite(float(ts_raw)):
                _flag("non_finite_value:timestamp_s", idx)
            else:
                ts = float(ts_raw)
                if prev_ts is not None:
                    dt = ts - prev_ts
                    if dt <= 0.0:
                        _flag("timestamp_non_monotonic", idx)
                    else:
                        jitter = abs(dt - expected_dt_s) / expected_dt_s
                        max_jitter = max(max_jitter, jitter)
                        if jitter > max_dt_jitter_frac:
                            _flag("timestamp_jitter", idx)
                prev_ts = ts

    return EpisodeAuditResult(
        episode_id=episode_id,
        n_frames=len(frames),
        accepted=len(reasons) == 0,
        reject_reasons=tuple(reasons),
        keepout_blocked_count=keepout_hits,
        max_dt_jitter_frac=round(max_jitter, 4),
        first_fault_frame=first_fault,
    )


def filter_dataset_episodes(
    episodes: Mapping[str, Sequence[Mapping[str, float | bool | str]]],
    *,
    expected_dt_s: float = 0.02,
    max_dt_jitter_frac: float = 0.25,
    config: TX101Config | None = None,
) -> dict:
    audits = [
        validate_episode_frames(
            frames,
            episode_id=ep_id,
            expected_dt_s=expected_dt_s,
            max_dt_jitter_frac=max_dt_jitter_frac,
            config=config,
        )
        for ep_id, frames in episodes.items()
    ]
    accepted = [a.episode_id for a in audits if a.accepted]
    quarantined = {a.episode_id: list(a.reject_reasons) for a in audits if not a.accepted}
    return {
        "note": "SIM_SCREENING_ONLY — physical G7 recording/GR00T gate remains OPEN.",
        "total_episodes": len(audits),
        "accepted_count": len(accepted),
        "quarantined_count": len(quarantined),
        "accept_rate": round(len(accepted) / max(1, len(audits)), 4),
        "accepted_ids": accepted,
        "quarantined": quarantined,
        "audits": [asdict(a) for a in audits],
    }


def build_groot_modality_draft(
    *,
    camera_keys: Sequence[str] = DEFAULT_CAMERA_KEYS,
    fps: int = 50,
) -> dict:
    """Emit a GR00T-compatible v3->v2 modality.json draft matching TX101Robot's 6-DOF order."""
    arm_end = len(LEROBOT_JOINTS) - 1  # 5 arm joints [0..4]
    grip_idx = len(LEROBOT_JOINTS) - 1 # gripper [5]
    return {
        "_status": "PRE_G7_DRAFT_SIM_SCREENING_ONLY",
        "_fps": fps,
        "_joint_order": list(LEROBOT_JOINTS),
        "state": {
            "single_arm": {"start": 0, "end": arm_end},
            "gripper": {"start": grip_idx, "end": grip_idx + 1},
        },
        "action": {
            "single_arm": {"start": 0, "end": arm_end},
            "gripper": {"start": grip_idx, "end": grip_idx + 1},
        },
        "video": {cam: {"original_key": f"observation.images.{cam}"} for cam in camera_keys},
        "annotation": {
            "human.task_description": {"original_key": "task_index"},
        },
    }


def validate_modality_draft(modality: Mapping[str, object]) -> list[str]:
    """Return list of structural schema errors (empty list = PASS)."""
    errors: list[str] = []
    expected_len = len(LEROBOT_JOINTS)
    for section in ("state", "action"):
        sec = modality.get(section)
        if not isinstance(sec, Mapping):
            errors.append(f"missing_section:{section}")
            continue
        covered: list[int] = []
        for name, spec in sec.items():
            if not isinstance(spec, Mapping) or "start" not in spec or "end" not in spec:
                errors.append(f"bad_span:{section}.{name}")
                continue
            s, e = int(spec["start"]), int(spec["end"])
            if e <= s:
                errors.append(f"empty_span:{section}.{name}")
                continue
            covered.extend(range(s, e))
        if sorted(covered) != list(range(expected_len)):
            errors.append(f"bad_coverage:{section}:{sorted(covered)}")
    vid = modality.get("video")
    if not isinstance(vid, Mapping) or not vid:
        errors.append("missing_video_keys")
    if "annotation" not in modality:
        errors.append("missing_annotation")
    return errors


def main() -> int:
    mod = build_groot_modality_draft()
    errs = validate_modality_draft(mod)
    print(json.dumps({"modality": mod, "errors": errs, "valid": len(errs) == 0}, indent=2))
    return 0 if not errs else 1


if __name__ == "__main__":
    raise SystemExit(main())
