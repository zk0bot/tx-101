# SPDX-License-Identifier: Apache-2.0
"""G10 power-loss, brownout & AMT21 absolute-homing recovery state machine.

Encodes TX-101 RC2 rules from DESIGN.md §6, ADR-006, and BOM.md (DO-NOT-BUY):
  - Position truth of record (S1/S5): joint-side RS-485 absolute encoders
    (AMT21 class) on J1-J3 minimum.
  - Incremental-only joint sensing (e.g., AMT102-V) is REJECTED on boot or
    brownout recovery because power loss invalidates absolute joint state.
  - Clean brownout/power-cycle recovery re-seeds retained motor-shaft
    incremental counters directly from AMT21 absolute readings with zero drift
    and zero blind homing sweep — provided:
      1. Bus voltage has recovered >= v_recover_v (default 20.0 V; supports
         optional B6 18-20 V UPS hold-up and 24 V wall DC).
      2. AMT21 frames pass CRC and freshness (age_ms <= max_frame_age_ms).
      3. Outage joint sag stays <= max_outage_sag_rad (G2 brake hold check).
      4. When motor counters survived (keep-alive), coaxial belt-slip
         residuals r2/r3 stay <= slip_threshold_rad.
  - Otherwise, locks motion off (motion_allowed=False) and requires manual
    3.2 mm M3 hex-key witness-pin zeroing at q = 0 (confirm_witness_zero).

SIM_SCREENING_ONLY: physical G10 power-loss/homing test & AMT21 SKU freeze
remain OPEN GATE G10.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

try:
    from tx101_kinematics import BRANCH_A, joint_to_motor_rad, slip_residuals_rad
except ImportError:  # pragma: no cover
    from software.tx101_kinematics import BRANCH_A, joint_to_motor_rad, slip_residuals_rad

REQUIRED_ABS_JOINTS: tuple[str, ...] = ("j1", "j2", "j3")


@dataclass(frozen=True)
class HomingConfig:
    n_total: float = BRANCH_A.n_total
    v_brownout_v: float = 16.5       # Below 18-20 V B6 UPS floor -> outage detected
    v_recover_v: float = 19.0        # Safe logic/driver recovery threshold (supports B6 18-20 V pack)
    max_frame_age_ms: float = 50.0   # Stale RS-485 frame lockout
    max_outage_sag_rad: float = math.radians(5.0)    # G2 brake hold check across outage
    slip_threshold_rad: float = math.radians(2.5)    # S3 coaxial belt-slip check
    witness_tol_rad: float = math.radians(1.0)       # M3 3.2 mm hex-key pin fit tolerance


@dataclass(frozen=True)
class EncoderSnapshot:
    bus_v: float
    q_abs_rad: dict[str, float]
    abs_encoder_present: dict[str, bool] = field(
        default_factory=lambda: {"j1": True, "j2": True, "j3": True}
    )
    crc_ok: dict[str, bool] = field(
        default_factory=lambda: {"j1": True, "j2": True, "j3": True}
    )
    frame_age_ms: dict[str, float] = field(
        default_factory=lambda: {"j1": 2.0, "j2": 2.0, "j3": 2.0}
    )
    motor_counters_retained: bool = False
    theta_m2_rad: float = 0.0
    theta_m3_rad: float = 0.0
    brake_engaged: bool = True


@dataclass(frozen=True)
class RecoveryStatus:
    state: str
    motion_allowed: bool
    reason: str
    seeded_theta_m2_rad: float | None = None
    seeded_theta_m3_rad: float | None = None
    drift_rad: float = 0.0
    requires_witness_home: bool = False


class AMT21HomingRecovery:
    """Deterministic state machine governing boot, brownout, and witness homing."""

    def __init__(self, config: HomingConfig = HomingConfig()) -> None:
        self.config = config
        self.state: str = "boot_unverified"
        self.motion_allowed: bool = False
        self.reason: str = "awaiting_boot_check"
        self._last_safe_q: dict[str, float] | None = None
        self.seeded_theta_m2_rad: float | None = None
        self.seeded_theta_m3_rad: float | None = None

    def _status(self, *, drift_rad: float = 0.0, req_witness: bool = False) -> RecoveryStatus:
        return RecoveryStatus(
            state=self.state,
            motion_allowed=self.motion_allowed,
            reason=self.reason,
            seeded_theta_m2_rad=self.seeded_theta_m2_rad,
            seeded_theta_m3_rad=self.seeded_theta_m3_rad,
            drift_rad=drift_rad,
            requires_witness_home=req_witness,
        )

    def _validate_abs_encoders(self, snap: EncoderSnapshot) -> tuple[bool, str, str]:
        for j in REQUIRED_ABS_JOINTS:
            if not snap.abs_encoder_present.get(j, False) or j not in snap.q_abs_rad:
                return False, "fault_incremental_rejected", f"missing_abs_encoder_{j}"
            if not snap.crc_ok.get(j, False):
                return False, "fault_encoder_crc", f"crc_error_{j}"
            if snap.frame_age_ms.get(j, float("inf")) > self.config.max_frame_age_ms:
                return False, "fault_encoder_stale", f"stale_frame_{j}"
            if not math.isfinite(snap.q_abs_rad[j]):
                return False, "fault_encoder_crc", f"non_finite_{j}"
        return True, "ok", "ok"

    def update(self, snap: EncoderSnapshot) -> RecoveryStatus:
        """Advance state machine on boot, brownout, or normal runtime snapshot."""
        # Check mandatory J1-J3 absolute encoder contract first (rejects AMT102-V-only setups).
        enc_ok, err_state, err_reason = self._validate_abs_encoders(snap)
        if not enc_ok:
            self.state = err_state
            self.motion_allowed = False
            self.reason = err_reason
            return self._status(req_witness=False)

        # Active brownout / supply dropout -> engage lockout and preserve last safe pose.
        if snap.bus_v < self.config.v_brownout_v:
            self.state = "brownout_hold"
            self.motion_allowed = False
            self.reason = "bus_undervoltage"
            return self._status(req_witness=False)

        # If currently latched in witness-home fault, ignore normal updates until pin-zeroed.
        if self.state == "fault_requires_witness_home":
            return self._status(req_witness=True)

        # Recovery transition from boot or brownout once bus >= v_recover_v.
        if self.state in ("boot_unverified", "brownout_hold"):
            if snap.bus_v < self.config.v_recover_v:
                self.motion_allowed = False
                self.reason = "awaiting_bus_recovery"
                return self._status(req_witness=False)

            # Check outage sag if coming out of brownout with a prior safe pose.
            max_sag = 0.0
            if self.state == "brownout_hold" and self._last_safe_q is not None:
                if not snap.brake_engaged:
                    self.state = "fault_requires_witness_home"
                    self.motion_allowed = False
                    self.reason = "brake_not_engaged_during_outage"
                    return self._status(req_witness=True)
                max_sag = max(
                    abs(snap.q_abs_rad[j] - self._last_safe_q[j]) for j in REQUIRED_ABS_JOINTS
                )
                if max_sag > self.config.max_outage_sag_rad:
                    self.state = "fault_requires_witness_home"
                    self.motion_allowed = False
                    self.reason = "excessive_outage_sag"
                    return self._status(drift_rad=max_sag, req_witness=True)

            # If motor-side counters survived via keep-alive, verify coaxial belt did not slip.
            if snap.motor_counters_retained:
                r2, r3 = slip_residuals_rad(
                    snap.q_abs_rad["j2"],
                    snap.q_abs_rad["j3"],
                    snap.theta_m2_rad,
                    snap.theta_m3_rad,
                    self.config.n_total,
                )
                max_slip = max(abs(r2), abs(r3))
                if max_slip > self.config.slip_threshold_rad:
                    self.state = "fault_requires_witness_home"
                    self.motion_allowed = False
                    self.reason = "belt_slip_detected_on_recovery"
                    return self._status(drift_rad=max_slip, req_witness=True)

            # Zero-drift re-seed of motor-shaft incremental counters from AMT21 joint truth.
            tm2, tm3 = joint_to_motor_rad(
                snap.q_abs_rad["j2"], snap.q_abs_rad["j3"], self.config.n_total
            )
            self.seeded_theta_m2_rad = tm2
            self.seeded_theta_m3_rad = tm3
            self._last_safe_q = {j: float(snap.q_abs_rad[j]) for j in REQUIRED_ABS_JOINTS}
            self.state = "ready"
            self.motion_allowed = True
            self.reason = "amt21_zero_drift_recovered"
            return self._status(drift_rad=0.0, req_witness=False)

        # Steady-state healthy tracking.
        self._last_safe_q = {j: float(snap.q_abs_rad[j]) for j in REQUIRED_ABS_JOINTS}
        self.motion_allowed = True
        self.reason = "nominal"
        return self._status(drift_rad=0.0, req_witness=False)

    def confirm_witness_zero(self, snap: EncoderSnapshot) -> RecoveryStatus:
        """Clear witness-home fault after builder inserts 3.2 mm M3 hex-key pin at q = 0."""
        enc_ok, err_state, err_reason = self._validate_abs_encoders(snap)
        if not enc_ok:
            self.state = err_state
            self.motion_allowed = False
            self.reason = err_reason
            return self._status(req_witness=True)
        if snap.bus_v < self.config.v_recover_v:
            self.motion_allowed = False
            self.reason = "awaiting_bus_recovery"
            return self._status(req_witness=True)
        max_zero_err = max(abs(snap.q_abs_rad[j]) for j in REQUIRED_ABS_JOINTS)
        if max_zero_err > self.config.witness_tol_rad:
            self.state = "fault_requires_witness_home"
            self.motion_allowed = False
            self.reason = "witness_pin_offset_exceeded"
            return self._status(drift_rad=max_zero_err, req_witness=True)

        tm2, tm3 = joint_to_motor_rad(0.0, 0.0, self.config.n_total)
        self.seeded_theta_m2_rad = tm2
        self.seeded_theta_m3_rad = tm3
        self._last_safe_q = {j: 0.0 for j in REQUIRED_ABS_JOINTS}
        self.state = "ready"
        self.motion_allowed = True
        self.reason = "witness_pin_zero_confirmed"
        return self._status(drift_rad=max_zero_err, req_witness=False)
