# SPDX-License-Identifier: Apache-2.0
"""LeRobot v3 Robot-compatible adapter & safety supervisor for TX-101 RC2.

Zero hard dependencies at import time (pure Python stdlib + tx101_kinematics).
Includes:
  - Canonical 6-DOF LeRobot v3 joint mapping matching simulation/model_A_mu1p2_tilt12.xml
  - Two-tier G9 speed envelope: COLLABORATIVE (<= 1.4 rad/s default) and
    SUPERVISED_FAST (<= 5.4 rad/s, locked behind explicit G9 acknowledgment)
  - Contact-gated piezo (LDT0-028K) / barometric (LPS28DFW) SoftCloseStateMachine
    preventing barometric-lag overshoot and classifying soft vs rigid objects
  - Additive v3 telemetry: S3 coaxial belt-slip residuals (r2/r3), G15 bus
    overvoltage monitoring, E2 motor current clamp, and auto episode quarantine
  - MockTX101Transport (unit tests) and lazy MuJoCoTX101Transport (4.2.0 sim)
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Protocol

try:
    from tx101_kinematics import (
        BRANCH_A,
        BranchParams,
        j1_slip_residual_rad,
        joint_to_motor_rad,
        motor_currents_a,
        parallelogram_clamp,
        slip_residuals_rad,
    )
    from tx101_collision_audit import SafeRetractPlan, is_pose_collision_safe, plan_safe_retract
    from tx101_thermal_guard import StallAndThermalGuard
except ImportError:  # pragma: no cover - package-qualified import fallback
    from software.tx101_collision_audit import SafeRetractPlan, is_pose_collision_safe, plan_safe_retract
    from software.tx101_kinematics import (
        BRANCH_A,
        BranchParams,
        j1_slip_residual_rad,
        joint_to_motor_rad,
        motor_currents_a,
        parallelogram_clamp,
        slip_residuals_rad,
    )
    from software.tx101_thermal_guard import StallAndThermalGuard

LEROBOT_JOINTS: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

LEROBOT_TO_TX101_JOINT: dict[str, str] = {
    "shoulder_pan": "j1",
    "shoulder_lift": "j2",
    "elbow_flex": "j3",
    "wrist_flex": "j4",
    "wrist_roll": "j5",
    "gripper": "j6a",
}

TX101_TO_LEROBOT_JOINT: dict[str, str] = {v: k for k, v in LEROBOT_TO_TX101_JOINT.items()}

# Matches simulation/model_A_mu1p2_tilt12.xml exactly (j6a: +0.30 open, -0.10 closed)
JOINT_LIMITS_RAD: dict[str, tuple[float, float]] = {
    "j1": (-1.919, 1.919),
    "j2": (-1.745, 1.745),
    "j3": (-1.693, 1.693),
    "j4": (-1.658, 1.658),
    "j5": (-2.74, 2.845),
    "j6a": (-0.10, 0.30),
}

G6_J4_MAX_RAD: float = math.radians(120.0)


class SafetyMode(str, Enum):
    COLLABORATIVE = "collaborative"
    SUPERVISED_FAST = "supervised_fast"

    @property
    def max_vel_rad_s(self) -> float:
        return 1.4 if self is SafetyMode.COLLABORATIVE else 5.4


@dataclass(frozen=True)
class TX101Config:
    branch: BranchParams = BRANCH_A
    safety_mode: SafetyMode = SafetyMode.COLLABORATIVE
    acknowledge_g9_bench_passed: bool = False
    allow_g6_j4_120deg: bool = False
    control_dt_s: float = 0.02
    slip_threshold_rad: float = math.radians(2.5)
    backdrive_torque_nm: float = 1.5
    backdrive_lag_rad: float = 0.12
    bus_overvoltage_v: float = 33.0
    piezo_contact_v: float = 0.35
    baro_contact_n: float = 0.5
    soft_travel_threshold_mm: float = 12.0
    jaw_lever_mm: float = 55.0
    soft_hold_force_n: float = 2.5
    rigid_hold_force_n: float = 6.0
    max_grasp_force_n: float = 15.0
    ambient_c: float = 45.0
    pcb_r_theta_ja_c_w: float = 27.8
    stall_timeout_s: float = 3.0
    enforce_g12_keepout: bool = True

    def __post_init__(self) -> None:
        if self.safety_mode is SafetyMode.SUPERVISED_FAST and not self.acknowledge_g9_bench_passed:
            raise ValueError(
                "SafetyMode.SUPERVISED_FAST (<= 5.4 rad/s) requires "
                "acknowledge_g9_bench_passed=True after physical G9 validation."
            )
        if self.control_dt_s <= 0.0:
            raise ValueError("control_dt_s must be positive")

    def joint_limits(self, tx_joint: str) -> tuple[float, float]:
        lo, hi = JOINT_LIMITS_RAD[tx_joint]
        if tx_joint == "j4" and self.allow_g6_j4_120deg:
            hi = max(hi, G6_J4_MAX_RAD)
        return lo, hi


@dataclass
class SoftCloseStateMachine:
    """Contact-gated piezo/barometric soft-close controller (j6a: +0.30 open -> -0.10 close)."""

    piezo_contact_v: float = 0.35
    baro_contact_n: float = 0.5
    soft_travel_threshold_mm: float = 12.0
    jaw_lever_mm: float = 55.0
    soft_hold_force_n: float = 2.5
    rigid_hold_force_n: float = 6.0
    max_grasp_force_n: float = 15.0
    ambient_c: float = 45.0
    pcb_r_theta_ja_c_w: float = 27.8
    stall_timeout_s: float = 3.0
    enforce_g12_keepout: bool = True

    state: str = "open"
    grasp_class: str = "none"
    q_contact_rad: float | None = None
    travel_to_2n_mm: float = 0.0

    def reset(self) -> None:
        self.state = "open"
        self.grasp_class = "none"
        self.q_contact_rad = None
        self.travel_to_2n_mm = 0.0

    def update(
        self,
        cmd_gripper_rad: float,
        q_gripper_rad: float,
        piezo_v: float,
        baro_force_n: float,
    ) -> tuple[float, float, str, str]:
        """Return (safe_gripper_target_rad, force_limit_n, state, grasp_class)."""
        # Larger j6a opens the right finger (+Z right-hand rule around pivot).
        if cmd_gripper_rad > q_gripper_rad + 0.02:
            self.reset()
            return cmd_gripper_rad, self.max_grasp_force_n, self.state, self.grasp_class

        contact_hit = (piezo_v >= self.piezo_contact_v) or (baro_force_n >= self.baro_contact_n)
        if self.state == "open" and cmd_gripper_rad < q_gripper_rad - 0.005:
            self.state = "closing"

        if contact_hit and self.state != "contact_hold":
            self.state = "contact_hold"
            self.q_contact_rad = q_gripper_rad

        if self.state == "contact_hold":
            if self.q_contact_rad is not None and self.grasp_class == "none":
                travel_mm = abs(q_gripper_rad - self.q_contact_rad) * self.jaw_lever_mm
                if travel_mm >= self.soft_travel_threshold_mm:
                    # Ultra-soft koozie/foam cup: stop immediately at deflection threshold before crushing.
                    self.travel_to_2n_mm = travel_mm
                    self.grasp_class = "soft_compliant"
                elif baro_force_n >= 2.0:
                    self.travel_to_2n_mm = travel_mm
                    self.grasp_class = "rigid"
            # Freeze closing target at contact pose so barometric lag cannot overshoot to 24-35 N.
            safe_target = max(cmd_gripper_rad, q_gripper_rad)
            if self.grasp_class == "soft_compliant":
                force_limit = min(self.soft_hold_force_n, self.max_grasp_force_n)
            elif self.grasp_class == "rigid":
                force_limit = min(self.rigid_hold_force_n, self.max_grasp_force_n)
            else:
                force_limit = min(self.soft_hold_force_n, self.max_grasp_force_n)
            return safe_target, force_limit, self.state, self.grasp_class

        return cmd_gripper_rad, self.max_grasp_force_n, self.state, self.grasp_class


@dataclass
class TX101HardwareState:
    q_rad: dict[str, float]
    dq_rad_s: dict[str, float]
    theta_m2_rad: float
    theta_m3_rad: float
    bus_v: float = 24.0
    piezo_v: float = 0.0
    baro_force_n: float = 0.0
    i_m2_a: float = 0.0
    i_m3_a: float = 0.0
    theta_m1_rad: float | None = None
    external_disturbance_nm: float = 0.0


class TX101Transport(Protocol):
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def read_state(self) -> TX101HardwareState: ...
    def write_command(
        self,
        q_target_rad: dict[str, float],
        torque_limits_nm: dict[str, float],
        gripper_force_limit_n: float,
    ) -> None: ...


def _zero_joints() -> dict[str, float]:
    return {j: 0.0 for j in LEROBOT_TO_TX101_JOINT.values()}


class MockTX101Transport:
    """Pure-Python deterministic transport for offline adapter & policy testing."""

    def __init__(self, branch: BranchParams = BRANCH_A) -> None:
        self.branch = branch
        self.connected = False
        self._q = _zero_joints()
        self._q["j6a"] = 0.25
        self._dq = _zero_joints()
        self._slip_m1 = 0.0
        self._slip_m2 = 0.0
        self._slip_m3 = 0.0
        self._external_disturbance_nm = 0.0
        self._bus_v = 24.0
        self._piezo_v = 0.0
        self._baro_force_n = 0.0
        self._i_m2_a = 0.0
        self._i_m3_a = 0.0
        self.last_command: dict[str, float] | None = None
        self.last_gripper_force_limit_n: float = 0.0

    def connect(self) -> None:
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def inject_j1_slip(self, d_m1_rad: float) -> None:
        self._slip_m1 += d_m1_rad

    def inject_slip(self, d_m2_rad: float, d_m3_rad: float) -> None:
        self._slip_m2 += d_m2_rad
        self._slip_m3 += d_m3_rad

    def set_external_disturbance(self, torque_nm: float) -> None:
        self._external_disturbance_nm = float(torque_nm)

    def set_bus_voltage(self, v: float) -> None:
        self._bus_v = v

    def set_tactile(self, piezo_v: float, baro_force_n: float) -> None:
        self._piezo_v = piezo_v
        self._baro_force_n = baro_force_n

    def set_joint_position(self, tx_joint: str, q_rad: float) -> None:
        self._q[tx_joint] = q_rad

    def read_state(self) -> TX101HardwareState:
        tm2, tm3 = joint_to_motor_rad(self._q["j2"], self._q["j3"], self.branch.n_total)
        return TX101HardwareState(
            q_rad=dict(self._q),
            dq_rad_s=dict(self._dq),
            theta_m2_rad=tm2 + self._slip_m2,
            theta_m3_rad=tm3 + self._slip_m3,
            bus_v=self._bus_v,
            piezo_v=self._piezo_v,
            baro_force_n=self._baro_force_n,
            i_m2_a=self._i_m2_a,
            i_m3_a=self._i_m3_a,
            theta_m1_rad=self._q["j1"] * self.branch.n_j1 + self._slip_m1,
            external_disturbance_nm=self._external_disturbance_nm,
        )

    def write_command(
        self,
        q_target_rad: dict[str, float],
        torque_limits_nm: dict[str, float],
        gripper_force_limit_n: float,
    ) -> None:
        self.last_command = dict(q_target_rad)
        self.last_gripper_force_limit_n = gripper_force_limit_n
        self._q.update(q_target_rad)
        t2, t3, _ = parallelogram_clamp(
            torque_limits_nm.get("j2", 0.0),
            torque_limits_nm.get("j3", 0.0),
            self.branch,
        )
        self._i_m2_a, self._i_m3_a = motor_currents_a(t2, t3, self.branch)


class MuJoCoTX101Transport:
    """Lazy MuJoCo 4.2.0 transport backed by simulation/model_A_mu1p2_tilt12.xml."""

    def __init__(
        self,
        xml_path: str | Path | None = None,
        branch: BranchParams = BRANCH_A,
        n_substeps: int = 20,  # 20 x 0.001 s XML timestep = 0.02 s control_dt_s
        xml_string: str | None = None,
    ) -> None:
        self.branch = branch
        self.n_substeps = n_substeps
        self.xml_string = xml_string
        if xml_path is None:
            xml_path = Path(__file__).resolve().parent.parent / "simulation" / "model_A_mu1p2_tilt12.xml"
        self.xml_path = Path(xml_path)
        self._mj = None
        self._model = None
        self._data = None
        self._qadr: dict[str, int] = {}
        self._vadr: dict[str, int] = {}
        self._aidx: dict[str, int] = {}
        self._slip_m1 = 0.0
        self._slip_m2 = 0.0
        self._slip_m3 = 0.0
        self._bus_v = 24.0
        self._i_m2_a = 0.0
        self._i_m3_a = 0.0
        self.connected = False

    def connect(self) -> None:
        import mujoco  # lazy import keeps module pure-Python by default

        self._mj = mujoco
        if self.xml_string is not None:
            self._model = mujoco.MjModel.from_xml_string(self.xml_string)
        else:
            self._model = mujoco.MjModel.from_xml_path(str(self.xml_path))
        self._data = mujoco.MjData(self._model)
        for j in LEROBOT_TO_TX101_JOINT.values():
            jid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, j)
            self._qadr[j] = int(self._model.jnt_qposadr[jid])
            self._vadr[j] = int(self._model.jnt_dofadr[jid])
        act_map = {"j1": "a_j1", "j2": "a_j2", "j3": "a_j3", "j4": "a_j4", "j5": "a_j5", "j6a": "a_j6"}
        for j, aname in act_map.items():
            self._aidx[j] = int(mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, aname))
        mujoco.mj_forward(self._model, self._data)
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def read_state(self) -> TX101HardwareState:
        assert self._data is not None, "MuJoCoTX101Transport is not connected"
        q = {j: float(self._data.qpos[self._qadr[j]]) for j in LEROBOT_TO_TX101_JOINT.values()}
        dq = {j: float(self._data.qvel[self._vadr[j]]) for j in LEROBOT_TO_TX101_JOINT.values()}
        tm2, tm3 = joint_to_motor_rad(q["j2"], q["j3"], self.branch.n_total)
        # Disturbance torque from external applied forces only (excludes internal frictionloss/normal contacts in qfrc_constraint).
        ext_dist_nm = max(abs(float(self._data.qfrc_applied[self._vadr[j]])) for j in ("j1", "j2", "j3"))
        return TX101HardwareState(
            q_rad=q,
            dq_rad_s=dq,
            theta_m2_rad=tm2 + self._slip_m2,
            theta_m3_rad=tm3 + self._slip_m3,
            bus_v=self._bus_v,
            piezo_v=0.0,
            baro_force_n=0.0,
            i_m2_a=self._i_m2_a,
            i_m3_a=self._i_m3_a,
            theta_m1_rad=q["j1"] * self.branch.n_j1 + self._slip_m1,
            external_disturbance_nm=ext_dist_nm,
        )

    def write_command(
        self,
        q_target_rad: dict[str, float],
        torque_limits_nm: dict[str, float],
        gripper_force_limit_n: float,
    ) -> None:
        assert self._mj is not None and self._model is not None and self._data is not None
        kp = {"j1": 35.0, "j2": 60.0, "j3": 50.0, "j4": 30.0, "j5": 8.0, "j6a": 20.0}
        kd = {"j1": 3.5, "j2": 6.0, "j3": 5.0, "j4": 3.0, "j5": 0.8, "j6a": 1.5}
        for _ in range(self.n_substeps):
            taus: dict[str, float] = {}
            for j in LEROBOT_TO_TX101_JOINT.values():
                vidx = self._vadr[j]
                err = q_target_rad[j] - float(self._data.qpos[self._qadr[j]])
                vel = float(self._data.qvel[vidx])
                bias = float(self._data.qfrc_bias[vidx])
                raw = kp[j] * err - kd[j] * vel + bias
                lim = float(torque_limits_nm.get(j, 10.0))
                if j == "j6a":
                    lim = min(lim, gripper_force_limit_n)
                taus[j] = max(-lim, min(lim, raw))
            t2, t3, _ = parallelogram_clamp(taus["j2"], taus["j3"], self.branch)
            taus["j2"], taus["j3"] = t2, t3
            self._i_m2_a, self._i_m3_a = motor_currents_a(t2, t3, self.branch)
            for j, tau in taus.items():
                ai = self._aidx[j]
                lo, hi = self._model.actuator_ctrlrange[ai]
                self._data.ctrl[ai] = max(float(lo), min(float(hi), tau))
            self._mj.mj_step(self._model, self._data)


@dataclass(frozen=True)
class SafeRetractExecution:
    plan: SafeRetractPlan
    completed: bool
    ticks: int
    aborted_reason: str
    final_pose: tuple[float, float, float]


@dataclass
class TX101Robot:
    """LeRobot v3 compatible TX-101 Robot interface with additive safety telemetry."""

    config: TX101Config = field(default_factory=TX101Config)
    transport: TX101Transport = field(default_factory=MockTX101Transport)
    _connected: bool = False
    _episode_quarantined: bool = False
    _quarantine_reason: str = ""
    _keepout_blocked: bool = False
    _keepout_reason: str = ""
    _q_ref: dict[str, float] = field(default_factory=dict)
    _soft_close: SoftCloseStateMachine = field(init=False)
    _thermal_guard: StallAndThermalGuard = field(init=False)

    def __post_init__(self) -> None:
        self._soft_close = SoftCloseStateMachine(
            piezo_contact_v=self.config.piezo_contact_v,
            baro_contact_n=self.config.baro_contact_n,
            soft_travel_threshold_mm=self.config.soft_travel_threshold_mm,
            jaw_lever_mm=self.config.jaw_lever_mm,
            soft_hold_force_n=self.config.soft_hold_force_n,
            rigid_hold_force_n=self.config.rigid_hold_force_n,
            max_grasp_force_n=self.config.max_grasp_force_n,
        )
        self._thermal_guard = StallAndThermalGuard(
            ambient_c=self.config.ambient_c,
            r_theta_ja_c_w=self.config.pcb_r_theta_ja_c_w,
            stall_timeout_s=self.config.stall_timeout_s,
        )

    @property
    def observation_features(self) -> dict[str, type]:
        feats: dict[str, type] = {f"{name}.pos": float for name in LEROBOT_JOINTS}
        feats.update(
            {
                "tx101.r1_slip_rad": float,
                "tx101.r2_slip_rad": float,
                "tx101.r3_slip_rad": float,
                "tx101.slip_fault": bool,
                "tx101.external_disturbance_nm": float,
                "tx101.backdrive_detected": bool,
                "tx101.bus_v": float,
                "tx101.bus_fault": bool,
                "tx101.stall_fault": bool,
                "tx101.i_limit_derated_a": float,
                "tx101.i_m2_a": float,
                "tx101.i_m3_a": float,
                "tx101.piezo_v": float,
                "tx101.baro_force_n": float,
                "tx101.gripper_state": str,
                "tx101.grasp_class": str,
                "tx101.keepout_blocked": bool,
                "tx101.keepout_reason": str,
                "tx101.episode_quarantined": bool,
                "tx101.quarantine_reason": str,
            }
        )
        return feats

    @property
    def action_features(self) -> dict[str, type]:
        return {f"{name}.pos": float for name in LEROBOT_JOINTS}

    @property
    def is_connected(self) -> bool:
        return self._connected

    def connect(self) -> None:
        self.transport.connect()
        self._connected = True
        self._q_ref = dict(self.transport.read_state().q_rad)

    def disconnect(self) -> None:
        self.transport.disconnect()
        self._connected = False

    def reset_episode(self) -> None:
        self._soft_close.reset()
        self._thermal_guard.reset()
        self._episode_quarantined = False
        self._quarantine_reason = ""
        self._keepout_blocked = False
        self._keepout_reason = ""
        if self._connected:
            self._q_ref = dict(self.transport.read_state().q_rad)

    def _evaluate_faults(self, st: TX101HardwareState) -> tuple[float, float, float, bool, bool, bool]:
        if st.theta_m1_rad is None:
            r1 = 0.0
        else:
            r1 = j1_slip_residual_rad(st.q_rad["j1"], st.theta_m1_rad, self.config.branch.n_j1)
        r2, r3 = slip_residuals_rad(
            st.q_rad["j2"],
            st.q_rad["j3"],
            st.theta_m2_rad,
            st.theta_m3_rad,
            self.config.branch.n_total,
        )
        slip_fault = (
            (abs(r1) > self.config.slip_threshold_rad)
            or (abs(r2) > self.config.slip_threshold_rad)
            or (abs(r3) > self.config.slip_threshold_rad)
        )
        lag_max = max(
            (abs(self._q_ref.get(j, float(st.q_rad[j])) - float(st.q_rad[j])) for j in ("j1", "j2", "j3")),
            default=0.0,
        )
        backdrive_detected = (not slip_fault) and (not self._thermal_guard.stall_fault) and (
            (abs(st.external_disturbance_nm) > self.config.backdrive_torque_nm)
            or (lag_max > self.config.backdrive_lag_rad)
        )
        bus_fault = st.bus_v > self.config.bus_overvoltage_v
        if slip_fault and not self._episode_quarantined:
            self._episode_quarantined = True
            self._quarantine_reason = "belt_slip"
        elif bus_fault and not self._episode_quarantined:
            self._episode_quarantined = True
            self._quarantine_reason = "bus_overvoltage"
        elif self._thermal_guard.stall_fault and not self._episode_quarantined:
            self._episode_quarantined = True
            self._quarantine_reason = "stall_timeout"
        return r1, r2, r3, slip_fault, backdrive_detected, bus_fault

    def get_observation(self) -> dict[str, float | bool | str]:
        if not self._connected:
            raise RuntimeError("TX101Robot is not connected")
        st = self.transport.read_state()
        r1, r2, r3, slip_fault, backdrive_detected, bus_fault = self._evaluate_faults(st)
        obs: dict[str, float | bool | str] = {
            f"{name}.pos": float(st.q_rad[tx_j]) for name, tx_j in LEROBOT_TO_TX101_JOINT.items()
        }
        obs.update(
            {
                "tx101.r1_slip_rad": r1,
                "tx101.r2_slip_rad": r2,
                "tx101.r3_slip_rad": r3,
                "tx101.slip_fault": slip_fault,
                "tx101.external_disturbance_nm": float(st.external_disturbance_nm),
                "tx101.backdrive_detected": backdrive_detected,
                "tx101.bus_v": st.bus_v,
                "tx101.bus_fault": bus_fault,
                "tx101.stall_fault": self._thermal_guard.stall_fault,
                "tx101.i_limit_derated_a": (
                    0.0 if self._thermal_guard.stall_fault else self._thermal_guard.i_limit_a
                ),
                "tx101.i_m2_a": st.i_m2_a,
                "tx101.i_m3_a": st.i_m3_a,
                "tx101.piezo_v": st.piezo_v,
                "tx101.baro_force_n": st.baro_force_n,
                "tx101.gripper_state": self._soft_close.state,
                "tx101.grasp_class": self._soft_close.grasp_class,
                "tx101.keepout_blocked": self._keepout_blocked,
                "tx101.keepout_reason": self._keepout_reason,
                "tx101.episode_quarantined": self._episode_quarantined,
                "tx101.quarantine_reason": self._quarantine_reason,
            }
        )
        return obs

    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        return self._send_action_impl(action, bypass_keepout_for_escape=False)

    def _send_action_impl(
        self,
        action: dict[str, float],
        *,
        bypass_keepout_for_escape: bool = False,
    ) -> dict[str, float]:
        if not self._connected:
            raise RuntimeError("TX101Robot is not connected")
        st = self.transport.read_state()
        stall_fault, _ = self._thermal_guard.update(
            dt_s=self.config.control_dt_s,
            i_m2_a=st.i_m2_a,
            i_m3_a=st.i_m3_a,
            dq2_rad_s=st.dq_rad_s.get("j2", 0.0),
            dq3_rad_s=st.dq_rad_s.get("j3", 0.0),
        )
        self._evaluate_faults(st)
        max_step = self.config.safety_mode.max_vel_rad_s * self.config.control_dt_s

        q_cmd: dict[str, float] = {}
        for name, tx_j in LEROBOT_TO_TX101_JOINT.items():
            key = f"{name}.pos"
            cur = float(st.q_rad[tx_j])
            raw = float(action.get(key, cur))
            lo, hi = self.config.joint_limits(tx_j)
            clamped = max(lo, min(hi, raw))
            if tx_j == "j6a":
                # Tactile gripper tracks measured jaw directly so external/compliant motion never triggers false open.
                q_cmd[tx_j] = cur + max(-max_step, min(max_step, clamped - cur))
                self._q_ref[tx_j] = q_cmd[tx_j]
            else:
                # Ramped setpoint with +/-0.25 rad following-error safety leash prevents gravity-sag lockup.
                ref = self._q_ref.get(tx_j, cur)
                ref = max(cur - 0.25, min(cur + 0.25, ref))
                next_ref = ref + max(-max_step, min(max_step, clamped - ref))
                self._q_ref[tx_j] = next_ref
                q_cmd[tx_j] = next_ref

        if self.config.enforce_g12_keepout and not bypass_keepout_for_escape:
            safe_pose, reason = is_pose_collision_safe(q_cmd["j2"], q_cmd["j3"], q_cmd["j4"])
            if not safe_pose:
                # Hold last safe (j2, j3, j4) without permanently quarantining the episode so policy can recover.
                for j_keep in ("j2", "j3", "j4"):
                    q_cmd[j_keep] = float(st.q_rad[j_keep])
                    self._q_ref[j_keep] = q_cmd[j_keep]
                self._keepout_blocked = True
                self._keepout_reason = reason
            else:
                self._keepout_blocked = False
                self._keepout_reason = ""
        elif not self.config.enforce_g12_keepout:
            self._keepout_blocked = False
            self._keepout_reason = ""

        safe_grip, grip_force_limit, _, _ = self._soft_close.update(
            cmd_gripper_rad=q_cmd["j6a"],
            q_gripper_rad=float(st.q_rad["j6a"]),
            piezo_v=st.piezo_v,
            baro_force_n=st.baro_force_n,
        )
        lo_g, hi_g = self.config.joint_limits("j6a")
        q_cmd["j6a"] = max(lo_g, min(hi_g, safe_grip))

        t_j23 = self._thermal_guard.max_joint_torque_nm(
            self.config.branch.n_total,
            self.config.branch.eta,
            self.config.branch.kt_nm_per_a,
        )
        torque_limits = {
            "j1": 10.0,
            "j2": t_j23,
            "j3": t_j23,
            "j4": 2.4,
            "j5": 2.0,
            "j6a": 6.0,
        }
        if stall_fault:
            torque_limits = {k: 0.0 for k in torque_limits}
        self.transport.write_command(q_cmd, torque_limits, grip_force_limit)
        return {f"{name}.pos": q_cmd[tx_j] for name, tx_j in LEROBOT_TO_TX101_JOINT.items()}

    def retract_safely(
        self,
        q_goal_j234: tuple[float, float, float],
        *,
        max_step_rad: float = 0.05,
        max_ticks: int = 200,
        tol_rad: float = 0.05,
    ) -> SafeRetractExecution:
        """Execute a G12-planned safe retract/escape for (j2, j3, j4) under active safety guards."""
        if not self._connected:
            raise RuntimeError("TX101Robot is not connected")
        st = self.transport.read_state()
        self._evaluate_faults(st)
        q_start = (float(st.q_rad["j2"]), float(st.q_rad["j3"]), float(st.q_rad["j4"]))
        if self._episode_quarantined:
            return SafeRetractExecution(
                plan=SafeRetractPlan(False, "quarantined", self._quarantine_reason, ()),
                completed=False,
                ticks=0,
                aborted_reason=self._quarantine_reason,
                final_pose=q_start,
            )

        plan = plan_safe_retract(q_start, q_goal_j234, max_step_rad=max_step_rad)
        if not plan.ok:
            return SafeRetractExecution(
                plan=plan,
                completed=False,
                ticks=0,
                aborted_reason=plan.reason,
                final_pose=q_start,
            )

        slew_step = max(
            1e-6,
            min(max_step_rad, self.config.safety_mode.max_vel_rad_s * self.config.control_dt_s),
        )
        hold_j1 = float(st.q_rad["j1"])
        hold_j5 = float(st.q_rad["j5"])
        hold_j6 = float(st.q_rad["j6a"])
        ticks = 0

        for leg_idx, (qa, qb) in enumerate(zip(plan.waypoints[:-1], plan.waypoints[1:])):
            is_escape_leg = (leg_idx == 0) and plan.strategy.startswith("escape_lift_")
            dist = max(abs(qb[k] - qa[k]) for k in range(3))
            n_steps = max(1, math.ceil(dist / slew_step))
            for step in range(1, n_steps + 1):
                if ticks >= max_ticks:
                    st_now = self.transport.read_state()
                    fp = (float(st_now.q_rad["j2"]), float(st_now.q_rad["j3"]), float(st_now.q_rad["j4"]))
                    return SafeRetractExecution(plan, False, ticks, "max_ticks_exceeded", fp)
                if self._episode_quarantined:
                    st_now = self.transport.read_state()
                    fp = (float(st_now.q_rad["j2"]), float(st_now.q_rad["j3"]), float(st_now.q_rad["j4"]))
                    return SafeRetractExecution(plan, False, ticks, self._quarantine_reason, fp)
                frac = step / n_steps
                qt = (
                    qa[0] + frac * (qb[0] - qa[0]),
                    qa[1] + frac * (qb[1] - qa[1]),
                    qa[2] + frac * (qb[2] - qa[2]),
                )
                act = {
                    "shoulder_pan.pos": hold_j1,
                    "shoulder_lift.pos": qt[0],
                    "elbow_flex.pos": qt[1],
                    "wrist_flex.pos": qt[2],
                    "wrist_roll.pos": hold_j5,
                    "gripper.pos": hold_j6,
                }
                self._send_action_impl(act, bypass_keepout_for_escape=is_escape_leg)
                ticks += 1
                st_now = self.transport.read_state()
                self._evaluate_faults(st_now)
                fp = (float(st_now.q_rad["j2"]), float(st_now.q_rad["j3"]), float(st_now.q_rad["j4"]))
                if self._episode_quarantined:
                    return SafeRetractExecution(plan, False, ticks, self._quarantine_reason, fp)
                if (not is_escape_leg) and self._keepout_blocked:
                    return SafeRetractExecution(
                        plan,
                        False,
                        ticks,
                        f"keepout_blocked:{self._keepout_reason}",
                        fp,
                    )

        st_end = self.transport.read_state()
        final_pose = (float(st_end.q_rad["j2"]), float(st_end.q_rad["j3"]), float(st_end.q_rad["j4"]))
        safe_end, _ = is_pose_collision_safe(*final_pose)
        reached = max(abs(final_pose[k] - q_goal_j234[k]) for k in range(3)) <= tol_rad
        completed = bool(safe_end and reached)
        if completed:
            self._keepout_blocked = False
            self._keepout_reason = ""
        return SafeRetractExecution(
            plan=plan,
            completed=completed,
            ticks=ticks,
            aborted_reason="" if completed else "goal_not_reached",
            final_pose=final_pose,
        )
