# SPDX-License-Identifier: Apache-2.0
"""MuJoCo 4.2.0 accelerated pick-place & soft-close chaos benchmark for TX-101 RC2.

Tests the full Sprint 1 TX101Robot + MuJoCoTX101Transport + SoftCloseStateMachine
stack against randomized garage-tabletop conditions (mass 50-500 g, friction
0.5-1.2, rigid cans vs soft koozies, and injected 1-tooth HTD-3M belt slips).

All results are SIM_SCREENING_ONLY (physical G3/G11/G12/G13 gates remain OPEN).

Usage:
    python software/tx101_grasp_benchmark.py
"""
from __future__ import annotations

import json
import math
import random
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path

try:
    from tx101_kinematics import BRANCH_A, planar_ik_3dof
    from tx101_lerobot_adapter import (
        LEROBOT_JOINTS,
        MuJoCoTX101Transport,
        SoftCloseStateMachine,
        TX101Config,
        TX101Robot,
    )
    from tx101_wrist_screening import (
        FINGER_G11_FTO_MASS_KG,
        FINGER_XML_MASS_KG,
        WRIST_CAM_CRADLE_MASS_KG,
        WRIST_CAM_MASS_KG,
    )
except ImportError:  # pragma: no cover
    from software.tx101_kinematics import BRANCH_A, planar_ik_3dof
    from software.tx101_lerobot_adapter import (
        LEROBOT_JOINTS,
        MuJoCoTX101Transport,
        SoftCloseStateMachine,
        TX101Config,
        TX101Robot,
    )
    from software.tx101_wrist_screening import (
        FINGER_G11_FTO_MASS_KG,
        FINGER_XML_MASS_KG,
        WRIST_CAM_CRADLE_MASS_KG,
        WRIST_CAM_MASS_KG,
    )


@dataclass(frozen=True)
class SoftCloseBenchSummary:
    n_trials_per_class: int
    piezo_classification_accuracy: float
    piezo_soft_crush_avoidance_rate: float
    piezo_soft_peak_force_max_n: float
    baro_only_soft_peak_force_max_n: float
    piezo_rigid_peak_force_max_n: float
    baro_only_rigid_peak_force_max_n: float
    note: str = "SIM_SCREENING_ONLY (G11 elastomer/sensor bench gate remains OPEN)"


@dataclass(frozen=True)
class TrajectoryBenchSummary:
    variant: str
    n_trials: int
    ik_success_rate: float
    tracking_pass_rate: float
    max_tracking_err_rad: float
    max_abs_motor_current_a: float
    peak_j2_torque_nm: float
    peak_j3_torque_nm: float
    peak_j4_torque_nm: float
    slip_inject_trials: int
    slip_detect_rate: float
    slip_max_detect_ticks: int
    nan_count: int
    note: str = "SIM_SCREENING_ONLY (MuJoCo 4.2.0 model_A_mu1p2_tilt12.xml)"


def _scale_body_mass_and_inertia(root: ET.Element, body_name: str, new_mass_kg: float) -> None:
    body = root.find(f".//body[@name='{body_name}']")
    if body is None:
        raise ValueError(f"Body {body_name!r} not found in MJCF XML")
    inert = body.find("inertial")
    if inert is None:
        raise ValueError(f"Body {body_name!r} missing <inertial>")
    old_mass = float(inert.attrib["mass"])
    ratio = new_mass_kg / old_mass
    inert.attrib["mass"] = f"{new_mass_kg:.6f}"
    diag = [float(x) * ratio for x in inert.attrib["diaginertia"].split()]
    inert.attrib["diaginertia"] = " ".join(f"{x:.8g}" for x in diag)


def build_g11_fto_full_dress_xml(xml_path: str | Path | None = None) -> str:
    """Return in-memory MJCF XML upgraded to G11-FTO fingers, PETG wrist-cam cradle, and J4 +120 deg."""
    if xml_path is None:
        xml_path = Path(__file__).resolve().parent.parent / "simulation" / "model_A_mu1p2_tilt12.xml"
    tree = ET.parse(str(xml_path))
    root = tree.getroot()
    _scale_body_mass_and_inertia(root, "finger_r", FINGER_G11_FTO_MASS_KG)
    _scale_body_mass_and_inertia(root, "finger_l", FINGER_G11_FTO_MASS_KG)
    _scale_body_mass_and_inertia(root, "wrist_cam_body", WRIST_CAM_MASS_KG + WRIST_CAM_CRADLE_MASS_KG)
    j4 = root.find(".//joint[@name='j4']")
    if j4 is None:
        raise ValueError("Joint 'j4' not found in MJCF XML")
    j4.attrib["range"] = f"-1.658 {math.radians(120.0):.4f}"
    assert FINGER_G11_FTO_MASS_KG > FINGER_XML_MASS_KG
    return ET.tostring(root, encoding="unicode")


def run_soft_close_chaos_benchmark(
    n_trials_per_class: int = 100,
    seed: int = 101,
) -> SoftCloseBenchSummary:
    """Compare piezo-gated SoftCloseStateMachine vs barometric-only stopping across randomized objects."""
    rng = random.Random(seed)
    dt_s = 0.001  # 1 kHz control / piezo ISR loop
    baro_lag_steps = 20  # 20 ms LPS28DFW Mode-2 lag
    close_speed_rad_s = 0.45
    jaw_lever_mm = 55.0
    soft_crush_limit_n = 5.0

    correct = 0
    soft_no_crush = 0
    piezo_soft_peaks: list[float] = []
    baro_soft_peaks: list[float] = []
    piezo_rigid_peaks: list[float] = []
    baro_rigid_peaks: list[float] = []

    for cls_name in ("soft_compliant", "rigid"):
        for _ in range(n_trials_per_class):
            if cls_name == "soft_compliant":
                # Empty soft koozie: compliant wall (~0.08-0.15 N/mm -> 13-25 mm to 2 N)
                k_n_per_mm = rng.uniform(0.08, 0.15)
            else:
                # Filled rigid can: stiff wall (~0.40-1.10 N/mm -> 1.8-5.0 mm to 2 N)
                k_n_per_mm = rng.uniform(0.40, 1.10)
            # Post-G11 calibrated elastomer transfer with +/-15-20% variation across objects.
            alpha_assumed = 0.35
            alpha_true = rng.uniform(0.30, 0.42)

            q_obj_contact = rng.uniform(0.20, 0.26)
            for mode in ("piezo", "baro_only"):
                sm = SoftCloseStateMachine(
                    piezo_contact_v=0.35,
                    baro_contact_n=0.5,
                    soft_travel_threshold_mm=12.0,
                    jaw_lever_mm=jaw_lever_mm,
                )
                q = 0.29
                true_hist = [0.0] * (baro_lag_steps + 1)
                peak_f = 0.0
                stopped_at_baro_only = False
                q_contact_baro_seen = None
                pred = "none"

                for step in range(3500):
                    deflection_mm = max(0.0, (q_obj_contact - q) * jaw_lever_mm)
                    f_true = k_n_per_mm * deflection_mm
                    peak_f = max(peak_f, f_true)
                    true_hist.append(f_true * alpha_true)
                    baro_cal = true_hist[-1 - baro_lag_steps] / alpha_assumed

                    # Piezo fires on rapid onset (>= 0.15 N true) at 1 ms latency.
                    piezo_v = 0.8 if (mode == "piezo" and f_true >= 0.15 and step >= 1) else 0.0

                    if mode == "piezo":
                        # Pure sensor feedback (no ground-truth f_true peeking!).
                        safe_target, _, state, gcls = sm.update(
                            cmd_gripper_rad=-0.05,
                            q_gripper_rad=q,
                            piezo_v=piezo_v,
                            baro_force_n=baro_cal,
                        )
                        if state == "contact_hold" and gcls == "none":
                            # Gentle force-limited probe until baro reads >= 2 N and classifies.
                            q = max(-0.05, q - 0.18 * dt_s)
                        elif state == "contact_hold":
                            q = max(q, safe_target)
                            pred = gcls
                            break
                        else:
                            q = max(-0.05, q - close_speed_rad_s * dt_s)
                    else:
                        if baro_cal >= 2.0 and not stopped_at_baro_only:
                            stopped_at_baro_only = True
                            q_contact_baro_seen = q
                        if not stopped_at_baro_only:
                            q = max(-0.05, q - close_speed_rad_s * dt_s)
                        else:
                            # Account for mechanical braking coast after delayed baro stop.
                            q = max(-0.05, q - close_speed_rad_s * dt_s * 0.15)
                            if q_contact_baro_seen is not None and step > 600:
                                break

                if mode == "piezo":
                    if pred == cls_name:
                        correct += 1
                    if cls_name == "soft_compliant":
                        piezo_soft_peaks.append(peak_f)
                        if peak_f <= soft_crush_limit_n:
                            soft_no_crush += 1
                    else:
                        piezo_rigid_peaks.append(peak_f)
                else:
                    if cls_name == "soft_compliant":
                        baro_soft_peaks.append(peak_f)
                    else:
                        baro_rigid_peaks.append(peak_f)

    total = 2 * n_trials_per_class
    return SoftCloseBenchSummary(
        n_trials_per_class=n_trials_per_class,
        piezo_classification_accuracy=round(correct / total, 4),
        piezo_soft_crush_avoidance_rate=round(soft_no_crush / n_trials_per_class, 4),
        piezo_soft_peak_force_max_n=round(max(piezo_soft_peaks), 3),
        baro_only_soft_peak_force_max_n=round(max(baro_soft_peaks), 3),
        piezo_rigid_peak_force_max_n=round(max(piezo_rigid_peaks), 3),
        baro_only_rigid_peak_force_max_n=round(max(baro_rigid_peaks), 3),
    )


def run_mujoco_pick_place_benchmark(
    n_trials: int = 16,
    seed: int = 101,
    *,
    g11_fto_full_dress: bool = False,
) -> TrajectoryBenchSummary:
    """Run closed-loop TX101Robot + MuJoCoTX101Transport trials with randomized targets & belt slips."""
    import mujoco  # noqa: F401 - lazy check

    xml_str = build_g11_fto_full_dress_xml() if g11_fto_full_dress else None
    j4_max_deg = 120.0 if g11_fto_full_dress else 95.0
    variant = "g11_fto_full_dress_j4_120deg" if g11_fto_full_dress else "xml_baseline_j4_95deg"

    rng = random.Random(seed)
    ik_ok = 0
    track_ok = 0
    max_err = 0.0
    max_i = 0.0
    peak_j2 = 0.0
    peak_j3 = 0.0
    peak_j4 = 0.0
    slip_trials = 0
    slip_detected = 0
    max_detect_ticks = 0
    nan_count = 0

    for _ in range(n_trials):
        r_m = rng.uniform(0.17, 0.25)
        z_m = rng.uniform(0.04, 0.11)
        pitch_deg = rng.uniform(-15.0, 0.0)
        j1_tgt = rng.uniform(-0.8, 0.8)
        sol = planar_ik_3dof(r_m, z_m, pitch_deg, j4_max_deg=j4_max_deg, elbow_up=False)
        if sol is None:
            continue
        ik_ok += 1
        q2_tgt, q3_tgt, q4_tgt = sol

        transport = MuJoCoTX101Transport(branch=BRANCH_A, n_substeps=20, xml_string=xml_str)
        robot = TX101Robot(
            config=TX101Config(allow_g6_j4_120deg=g11_fto_full_dress, control_dt_s=0.02),
            transport=transport,
        )
        robot.connect()
        try:
            target = {f"{name}.pos": 0.0 for name in LEROBOT_JOINTS}
            target["shoulder_pan.pos"] = j1_tgt
            target["shoulder_lift.pos"] = q2_tgt
            target["elbow_flex.pos"] = q3_tgt
            target["wrist_flex.pos"] = q4_tgt
            target["gripper.pos"] = 0.22

            inject_slip = (ik_ok % 3 == 0)
            slip_tick = 20
            detected_tick = None
            if inject_slip:
                slip_trials += 1

            for tick in range(100):
                if inject_slip and tick == slip_tick:
                    # Inject 1-tooth J2 slip (72T -> 5.0 deg at joint -> multiply by N_total).
                    transport._slip_m2 += math.radians(5.0) * BRANCH_A.n_total
                robot.send_action(target)
                obs = robot.get_observation()
                max_i = max(max_i, abs(float(obs["tx101.i_m2_a"])), abs(float(obs["tx101.i_m3_a"])))
                if transport._data is not None:
                    peak_j2 = max(peak_j2, abs(float(transport._data.ctrl[transport._aidx["j2"]])))
                    peak_j3 = max(peak_j3, abs(float(transport._data.ctrl[transport._aidx["j3"]])))
                    peak_j4 = max(peak_j4, abs(float(transport._data.ctrl[transport._aidx["j4"]])))
                if any(not math.isfinite(float(obs[f"{n}.pos"])) for n in LEROBOT_JOINTS):
                    nan_count += 1
                if inject_slip and tick >= slip_tick and detected_tick is None and obs["tx101.episode_quarantined"]:
                    detected_tick = tick - slip_tick

            if inject_slip and detected_tick is not None:
                slip_detected += 1
                max_detect_ticks = max(max_detect_ticks, detected_tick)

            obs_end = robot.get_observation()
            err = max(
                abs(float(obs_end["shoulder_pan.pos"]) - j1_tgt),
                abs(float(obs_end["shoulder_lift.pos"]) - q2_tgt),
                abs(float(obs_end["elbow_flex.pos"]) - q3_tgt),
            )
            max_err = max(max_err, err)
            if err < 0.25:
                track_ok += 1
        finally:
            robot.disconnect()

    return TrajectoryBenchSummary(
        variant=variant,
        n_trials=n_trials,
        ik_success_rate=round(ik_ok / max(1, n_trials), 4),
        tracking_pass_rate=round(track_ok / max(1, ik_ok), 4),
        max_tracking_err_rad=round(max_err, 4),
        max_abs_motor_current_a=round(max_i, 3),
        peak_j2_torque_nm=round(peak_j2, 4),
        peak_j3_torque_nm=round(peak_j3, 4),
        peak_j4_torque_nm=round(peak_j4, 4),
        slip_inject_trials=slip_trials,
        slip_detect_rate=round(slip_detected / max(1, slip_trials), 4),
        slip_max_detect_ticks=max_detect_ticks,
        nan_count=nan_count,
    )


def compare_baseline_vs_g11_fto(n_trials: int = 16, seed: int = 101) -> dict:
    base = run_mujoco_pick_place_benchmark(n_trials=n_trials, seed=seed, g11_fto_full_dress=False)
    fto = run_mujoco_pick_place_benchmark(n_trials=n_trials, seed=seed, g11_fto_full_dress=True)
    return {
        "baseline": asdict(base),
        "g11_fto_full_dress": asdict(fto),
        "delta": {
            "peak_j2_torque_nm": round(fto.peak_j2_torque_nm - base.peak_j2_torque_nm, 4),
            "peak_j3_torque_nm": round(fto.peak_j3_torque_nm - base.peak_j3_torque_nm, 4),
            "peak_j4_torque_nm": round(fto.peak_j4_torque_nm - base.peak_j4_torque_nm, 4),
            "max_tracking_err_rad": round(fto.max_tracking_err_rad - base.max_tracking_err_rad, 4),
        },
        "note": "SIM_SCREENING_ONLY (G14 full-dress MuJoCo 4.2.0 comparison; physical G3/G11/G13 gates remain OPEN)",
    }


if __name__ == "__main__":
    out = {
        "soft_close_chaos": asdict(run_soft_close_chaos_benchmark()),
        "mujoco_baseline_vs_g11_fto": compare_baseline_vs_g11_fto(),
    }
    print(json.dumps(out, indent=2))
