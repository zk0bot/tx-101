# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G10 power-loss, brownout & AMT21 absolute-homing recovery."""
from __future__ import annotations

import math

from tx101_homing_recovery import AMT21HomingRecovery, EncoderSnapshot, HomingConfig
from tx101_kinematics import BRANCH_A, joint_to_motor_rad


def _snap(
    *,
    bus_v: float = 24.0,
    q1: float = 0.2,
    q2: float = -0.35,
    q3: float = 0.55,
    abs_present: dict[str, bool] | None = None,
    crc_ok: dict[str, bool] | None = None,
    age_ms: dict[str, float] | None = None,
    motor_retained: bool = False,
    tm2_offset: float = 0.0,
    tm3_offset: float = 0.0,
    brake_engaged: bool = True,
) -> EncoderSnapshot:
    tm2, tm3 = joint_to_motor_rad(q2, q3, BRANCH_A.n_total)
    return EncoderSnapshot(
        bus_v=bus_v,
        q_abs_rad={"j1": q1, "j2": q2, "j3": q3},
        abs_encoder_present=abs_present if abs_present is not None else {"j1": True, "j2": True, "j3": True},
        crc_ok=crc_ok if crc_ok is not None else {"j1": True, "j2": True, "j3": True},
        frame_age_ms=age_ms if age_ms is not None else {"j1": 2.0, "j2": 2.0, "j3": 2.0},
        motor_counters_retained=motor_retained,
        theta_m2_rad=tm2 + tm2_offset,
        theta_m3_rad=tm3 + tm3_offset,
        brake_engaged=brake_engaged,
    )


def test_clean_boot_and_brownout_zero_drift_recovery():
    sm = AMT21HomingRecovery()
    st_boot = sm.update(_snap(bus_v=24.0, q1=0.2, q2=-0.35, q3=0.55))
    assert st_boot.state == "ready"
    assert st_boot.motion_allowed is True
    assert math.isclose(st_boot.drift_rad, 0.0, abs_tol=1e-12)
    exp_m2, exp_m3 = joint_to_motor_rad(-0.35, 0.55, BRANCH_A.n_total)
    assert math.isclose(st_boot.seeded_theta_m2_rad or 0.0, exp_m2, abs_tol=1e-9)
    assert math.isclose(st_boot.seeded_theta_m3_rad or 0.0, exp_m3, abs_tol=1e-9)

    # Simulate power dropout (<16.5 V), slight 0.5 deg brake backlash, then B6 19.5 V recovery.
    st_drop = sm.update(_snap(bus_v=12.0, q1=0.2, q2=-0.35, q3=0.55))
    assert st_drop.state == "brownout_hold"
    assert st_drop.motion_allowed is False

    # Hysteresis band (17.5 V between 16.5 V and 19.0 V) keeps motion locked.
    st_wait = sm.update(_snap(bus_v=17.5, q1=0.2, q2=-0.35, q3=0.55))
    assert st_wait.motion_allowed is False

    q2_rec = -0.35 + math.radians(0.5)
    st_rec = sm.update(_snap(bus_v=19.5, q1=0.2, q2=q2_rec, q3=0.55, brake_engaged=True))
    assert st_rec.state == "ready"
    assert st_rec.motion_allowed is True
    assert st_rec.reason == "amt21_zero_drift_recovered"
    exp_m2_rec, _ = joint_to_motor_rad(q2_rec, 0.55, BRANCH_A.n_total)
    assert math.isclose(st_rec.seeded_theta_m2_rad or 0.0, exp_m2_rec, abs_tol=1e-9)


def test_incremental_only_encoder_is_rejected():
    sm = AMT21HomingRecovery()
    st = sm.update(_snap(abs_present={"j1": True, "j2": False, "j3": True}))
    assert st.state == "fault_incremental_rejected"
    assert st.motion_allowed is False
    assert st.reason == "missing_abs_encoder_j2"


def test_crc_and_stale_frame_fail_safe():
    sm = AMT21HomingRecovery(HomingConfig(max_frame_age_ms=25.0))
    st_crc = sm.update(_snap(crc_ok={"j1": True, "j2": True, "j3": False}))
    assert st_crc.state == "fault_encoder_crc"
    assert st_crc.motion_allowed is False

    st_stale = sm.update(_snap(age_ms={"j1": 2.0, "j2": 40.0, "j3": 2.0}))
    assert st_stale.state == "fault_encoder_stale"
    assert st_stale.motion_allowed is False


def test_excessive_sag_and_belt_slip_latch_witness_home_until_pin_zeroed():
    sm = AMT21HomingRecovery()
    sm.update(_snap(bus_v=24.0, q2=0.0, q3=0.0))
    sm.update(_snap(bus_v=10.0, q2=0.0, q3=0.0))

    # 8 deg sag during power loss exceeds 5 deg G2 brake limit -> requires M3 witness pin.
    st_sag = sm.update(_snap(bus_v=24.0, q2=math.radians(8.0), q3=0.0, brake_engaged=True))
    assert st_sag.state == "fault_requires_witness_home"
    assert st_sag.motion_allowed is False
    assert st_sag.requires_witness_home is True
    assert st_sag.reason == "excessive_outage_sag"

    # Normal update does NOT clear witness-home latch.
    st_still = sm.update(_snap(bus_v=24.0, q2=0.0, q3=0.0))
    assert st_still.motion_allowed is False

    # Off-zero witness attempt rejected; true q = 0 pin confirmation clears latch.
    st_bad_pin = sm.confirm_witness_zero(_snap(bus_v=24.0, q1=0.0, q2=math.radians(3.0), q3=0.0))
    assert st_bad_pin.motion_allowed is False
    assert st_bad_pin.reason == "witness_pin_offset_exceeded"

    st_ok = sm.confirm_witness_zero(_snap(bus_v=24.0, q1=0.0, q2=0.0, q3=0.0))
    assert st_ok.state == "ready"
    assert st_ok.motion_allowed is True
    assert st_ok.reason == "witness_pin_zero_confirmed"

    # Also test belt slip detected on keep-alive boot (1 tooth on J2 = 5.0 deg).
    sm2 = AMT21HomingRecovery()
    st_slip = sm2.update(
        _snap(
            bus_v=24.0,
            q2=0.0,
            q3=0.0,
            motor_retained=True,
            tm2_offset=math.radians(5.0) * BRANCH_A.n_total,
        )
    )
    assert st_slip.state == "fault_requires_witness_home"
    assert st_slip.motion_allowed is False
    assert st_slip.reason == "belt_slip_detected_on_recovery"
