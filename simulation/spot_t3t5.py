#!/usr/bin/env python3
"""TX-101 RC2 — Step 5: T3/T5 spot re-runs per branch.

Adapts ../baseline exam reference's T3 (trajA / trajB / trajC envelope +
opposing-torque case) and T5 (coast 6.2, coast 1.4, driven 6.2) to the
RC2 branch parameter sets. Trajectories, poses and crash setup are
IDENTICAL to run_exam.py (its WaypointTraj / trapezoid_traj / trajectory
tables are imported, not re-typed). Disclosed adaptations:

  * Armature: the v3 exam model applies armature 0.018 via <default> to
    ALL joints. Here the branch armature (A 0.018 / B 0.0529 /
    C 0.2205 kg m^2) is applied to j1/j2/j3 ONLY, as an explicit joint
    attribute overriding the default; j4/j5 stay at the default 0.018.
  * Currents via the branch coax matrix G = [[N,0],[(2/3)N,N]], eta 0.78,
    branch Kt (run_rc2_task.BRANCHES).
  * The driven cases (run_pd and the T5 driven crash) apply the legacy
    joint CAPS first (as run_exam.py does), then the RC2 E2
    parallelogram clamp at I_lim = 3.00 A on (tau2, tau3), then the
    branch back-EMF rate taper (same implementation as run_rc2_task).
    Clamp and taper activity are counted and reported.
  * The opposing-torque verdict compares against the DRV8873H 10 A peak
    (replacing run_exam.py's I_DRV_PEAK = 3.5 A DRV8876 figure).
  * Belt bookkeeping (addition A1): per-stage differential span tension
    dT = |tau|/r (J2 stage r = 0.03438 m; J3 inner stage r = 0.01719 m)
    recorded per run; for the T5 driven crash the per-stage dT peaks are
    reported explicitly (the crash is where tension peaks occur). J1 is
    reported as stage torque only (pulley radius not in the record).

Outputs: spot_t3t5_results.json. Engine: MuJoCo 4.2.0.
"""
import json
import math
import os
import re
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "osmesa")
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "mujoco_v3"))
import run_exam as ex            # trajectory tables + trajectory builders
import run_rc2_task as R         # branch parameter sets + clamp/taper

BRANCH_ARMATURE = {"A": 0.018, "B": 0.0529, "C": 0.2205}
KP, KD, CAPS = ex.KP, ex.KD, ex.CAPS
R_J2, R_J3 = R.R_J2_PULLEY, R.R_J3_PULLEY
CEILING_N = 280.0                # ISO/TS 15066 blunt transient screening


def build_branch(payload, armature):
    """run_exam.make_xml with the branch armature on j1/j2/j3 only."""
    xml = ex.make_xml(payload)
    for jn in ("j1", "j2", "j3"):
        xml = re.sub(rf'(<joint name="{jn}" type="hinge")',
                     rf'\1 armature="{armature}"', xml)
    return mujoco.MjModel.from_xml_string(xml)


def currents(br, tau23):
    G = np.array([[br["N"], 0.0], [(2.0 / 3.0) * br["N"], br["N"]]])
    tau_m = np.linalg.solve(G.T, np.asarray(tau23, float)) / R.ETA
    return tau_m, np.abs(tau_m) / br["Kt"]


def run_pd_branch(model, br, traj_eval, T, q0):
    d = mujoco.MjData(model)
    d.qpos[:] = q0
    mujoco.mj_forward(model, d)
    dt = model.opt.timestep
    n = int(T / dt)
    peak_tau = np.zeros(5)
    peak_i = np.zeros(2)
    peak_i_dem = np.zeros(2)
    err_max = np.zeros(5)
    err_sq = np.zeros(5)
    sat_steps = clamp_steps = taper_steps = 0
    peak_vel = np.zeros(5)
    dT_pk = np.zeros(2)
    for k in range(n):
        t = k * dt
        q_des, qd_des = traj_eval(t)
        tau = KP * (q_des - d.qpos) + KD * (qd_des - d.qvel) + d.qfrc_bias[:5]
        tau_c = np.clip(tau, -CAPS, CAPS)
        if np.any(np.abs(tau - tau_c) > 1e-9):
            sat_steps += 1
        _, cur_dem = currents(br, tau_c[1:3])
        t2, t3, s = R.parallelogram_clamp(br, tau_c[1], tau_c[2])
        if s < 1.0 - 1e-12:
            clamp_steps += 1
        tau_c[1], tau_c[2] = t2, t3
        tau3t, tapered = R.rate_taper(br, tau_c[:3], d.qvel[:3])
        if tapered:
            taper_steps += 1
        tau_c[:3] = tau3t
        d.ctrl[:] = tau_c
        mujoco.mj_step(model, d)
        mujoco.mj_forward(model, d)
        peak_tau = np.maximum(peak_tau, np.abs(tau_c))
        _, cur = currents(br, tau_c[1:3])
        peak_i = np.maximum(peak_i, cur)
        peak_i_dem = np.maximum(peak_i_dem, cur_dem)
        err = q_des - d.qpos
        err_max = np.maximum(err_max, np.abs(err))
        err_sq += err ** 2
        peak_vel = np.maximum(peak_vel, np.abs(d.qvel))
        dT_pk[0] = max(dT_pk[0], abs(float(tau_c[1])) / R_J2)
        dT_pk[1] = max(dT_pk[1], abs(float(tau_c[2])) / R_J3)
    return {"peak_joint_torque_nm": peak_tau.tolist(),
            "peak_motor_current_a": peak_i.tolist(),
            "peak_demand_current_a_pre_clamp": peak_i_dem.tolist(),
            "err_max_deg": np.degrees(err_max).tolist(),
            "err_rms_deg": np.degrees(np.sqrt(err_sq / n)).tolist(),
            "caps_saturation_steps": int(sat_steps),
            "parallelogram_clamp_steps": int(clamp_steps),
            "rate_taper_steps": int(taper_steps),
            "steps": int(n),
            "peak_joint_vel_rad_s": peak_vel.tolist(),
            "belt_dT_peak_N_J2_J3": [round(float(v), 2) for v in dT_pk]}


def crash_branch(model, br, slew, driven):
    """run_exam.crash_run with branch clamp+taper in the driven case and
    per-stage belt dT recording."""
    d = mujoco.MjData(model)
    d.qpos[:] = [0, 0.162, 0, 0, 0]
    d.qvel[1] = slew
    mujoco.mj_forward(model, d)
    deck_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "deck")
    dt = model.opt.timestep
    peak_f, peak_t, first_t, first_qv = 0.0, None, None, None
    clamp_trip_t = None
    dT_pk = np.zeros(2)
    buf = np.zeros(6)
    for k in range(int(1.5 / dt)):
        t = k * dt
        if driven:
            q_des = np.array([0.0, 1.35, 0.30, 0.0, 0.0])
            tau = KP * (q_des - d.qpos) + KD * (0.0 - d.qvel) + d.qfrc_bias[:5]
            tau_c = np.clip(tau, -CAPS, CAPS)
            t2, t3, s = R.parallelogram_clamp(br, tau_c[1], tau_c[2])
            tau_c[1], tau_c[2] = t2, t3
            tau3t, _ = R.rate_taper(br, tau_c[:3], d.qvel[:3])
            tau_c[:3] = tau3t
            if clamp_trip_t is None and s < 1.0 - 1e-12:
                clamp_trip_t = t
        else:
            tau_c = d.qfrc_bias[:5].copy() + ex.JOINT_DAMPING * d.qvel[:5]
        d.ctrl[:] = tau_c
        mujoco.mj_step(model, d)
        mujoco.mj_forward(model, d)
        dT_pk[0] = max(dT_pk[0], abs(float(tau_c[1])) / R_J2)
        dT_pk[1] = max(dT_pk[1], abs(float(tau_c[2])) / R_J3)
        f_now = 0.0
        for c in range(d.ncon):
            con = d.contact[c]
            if con.geom1 == deck_id or con.geom2 == deck_id:
                mujoco.mj_contactForce(model, d, c, buf)
                f_now += abs(buf[0])
        if f_now > 0 and first_t is None:
            first_t = t
            first_qv = float(d.qvel[1])
        if f_now > peak_f:
            peak_f, peak_t = f_now, t
    return {"stated_slew_rad_s": slew,
            "j2_rate_at_first_contact_rad_s": first_qv,
            "peak_contact_force_n": float(peak_f),
            "peak_force_time_s": peak_t,
            "first_contact_time_s": first_t,
            "parallelogram_clamp_first_trip_s": clamp_trip_t,
            "belt_dT_peak_N_J2_J3": [round(float(v), 2) for v in dT_pk],
            "vs_280N_screening_ceiling": bool(peak_f <= CEILING_N)}


def main():
    out = {"engine": f"MuJoCo {mujoco.__version__}",
           "adaptations": "see module docstring (armature j1-j3 only; branch "
                          "coax/Kt; CAPS then RC2 parallelogram clamp then "
                          "rate taper in driven cases; 10 A DRV8873H peak)",
           "branches": {}}
    for br_name, arm in BRANCH_ARMATURE.items():
        br = R.BRANCHES[br_name]
        model = build_branch(0.50, arm)
        res = {}
        traj_a = ex.WaypointTraj(ex.TRAJ_A_WPTS)
        res["trajA_pick_place_full_elbow"] = run_pd_branch(
            model, br, traj_a.eval, traj_a.T, np.zeros(5))
        traj_b = ex.WaypointTraj(ex.TRAJ_B_WPTS)
        res["trajB_horizontal_lift_500g"] = run_pd_branch(
            model, br, traj_b.eval, traj_b.T, ex.TRAJ_B_Q0)
        trap_fn, trap_T, trap_info = ex.trapezoid_traj([
            (1, 0.0, ex.ACC_ENV, ex.SLEW_ENV), (1, -1.745, ex.ACC_ENV, ex.SLEW_ENV),
            (0, 1.919, ex.ACC_ENV, ex.SLEW_ENV), (0, -1.919, ex.ACC_ENV, ex.SLEW_ENV),
            (0, 0.0, ex.ACC_ENV, ex.SLEW_ENV),
        ], q_start=np.array([0, -1.745, -1.0, 1.0, 0.0]))
        rc = run_pd_branch(model, br, trap_fn, trap_T,
                           np.array([0, -1.745, -1.0, 1.0, 0.0]))
        rc["profile"] = trap_info
        res["trajC_envelope_trapezoid"] = rc
        opp_m, opp_i = currents(br, [ex.TAU_CLAMP, -ex.TAU_CLAMP])
        one_m, one_i = currents(br, [ex.TAU_CLAMP, 0.0])
        res["opposing_torque_case"] = {
            "joint_torques_nm": [ex.TAU_CLAMP, -ex.TAU_CLAMP],
            "motor_torques_nm": opp_m.tolist(),
            "motor_currents_a": [round(float(v), 4) for v in opp_i],
            "drv8873h_peak_a": 10.0,
            "exceeds_driver_peak": bool(np.max(opp_i) > 10.0),
            "single_joint_clamp_motor_currents_a": [round(float(v), 4) for v in one_i]}
        res["T5"] = {
            "coast_6p2": crash_branch(model, br, ex.SLEW_ENV, driven=False),
            "coast_1p4": crash_branch(model, br, 1.4, driven=False),
            "driven_6p2": crash_branch(model, br, ex.SLEW_ENV, driven=True),
            "screening_ceiling_N": CEILING_N,
            "contact_model": "MuJoCo default plane contact, as run_exam.py T5 "
                             "(rigid-deck screening, not an Annex A measurement)"}
        out["branches"][br_name] = res
        print(f"[{br_name}] trajA err_max={np.round(res['trajA_pick_place_full_elbow']['err_max_deg'],2)} "
              f"Ipk={np.round(res['trajA_pick_place_full_elbow']['peak_motor_current_a'],3)} | "
              f"trajC peakvel={np.round(res['trajC_envelope_trapezoid']['peak_joint_vel_rad_s'],2)} "
              f"clamp_steps A/B/C={res['trajA_pick_place_full_elbow']['parallelogram_clamp_steps']}/"
              f"{res['trajB_horizontal_lift_500g']['parallelogram_clamp_steps']}/"
              f"{res['trajC_envelope_trapezoid']['parallelogram_clamp_steps']} | "
              f"opp I={np.round(opp_i,3)} exceeds10A={np.max(opp_i) > 10.0} | "
              f"T5 coast6.2={res['T5']['coast_6p2']['peak_contact_force_n']:.0f}N "
              f"coast1.4={res['T5']['coast_1p4']['peak_contact_force_n']:.0f}N "
              f"driven6.2={res['T5']['driven_6p2']['peak_contact_force_n']:.0f}N "
              f"driven dT={res['T5']['driven_6p2']['belt_dT_peak_N_J2_J3']}", flush=True)
    with open(os.path.join(HERE, "spot_t3t5_results.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    print("wrote spot_t3t5_results.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
