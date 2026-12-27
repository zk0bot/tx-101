#!/usr/bin/env python3
"""TX-101 RC2 — Step 3: RC2 task runner.

Fork of ../mujoco_assembly/run_assembly.py (same reference trajectory,
phases, cable-drag disturbance, harness, recording) with the RC2 changes:

  * Revolute jaw (gen_rc2_xml.py) under the RC2 Gp1/Gp6 grip law:
    jaw intent from the reference grip channel (g_des >= midpoint of
    [GRIP_CLOSED_Q, GRIP_OPEN_Q] = open intent). Open intent: position
    servo to theta_open = asin(0.016/0.0658) = 0.2455 rad. Closed intent:
    ramp theta closed at 0.15 rad/s until min(pad_r, pad_l) true contact
    force >= F_target(mu) (4.60 N at mu = 1.2; 11.04 N at mu = 0.5), then
    hold with a PI force trim on theta (velocity form, disclosed gains:
    dtheta/dt = clip(-(0.050 * e + 0.020 * int_e), -0.15, +0.05) rad/s,
    e = F_target - F_min, int_e clamped to +/-200 N s; before first
    contact (F_min < 0.05 N) the ramp runs open-loop at -0.15 rad/s).
    Jaw torque law: tau = KP_th (theta_des - theta) - KD_th theta_dot,
    KP_th = 2500 * 0.0658^2 = 10.82 N m/rad, KD_th = 100 * 0.0658^2
    = 0.433 N m s/rad, cap +/-80 * 0.0658 = +/-5.26 N m. Feedback is the
    TRUE pad contact force (disclosed simplification per OBJECTIVE.md;
    the sensor-in-loop law is the tactile battery's subject).
  * Controller clamp REPLACED by the RC2 E2 motor-space parallelogram
    clamp at I_lim = 3.00 A: |tau3| <= T1 AND |tau2 - (2/3) tau3| <= T1,
    implemented as radial scaling of (tau2, tau3) toward the origin by
    s = min(1, T1/|tau3|, T1/|tau2 - (2/3) tau3|) (both constraints are
    homogeneous, so radial scaling satisfies both exactly). The legacy
    joint caps CAPS remain as outer limits, applied before the clamp.
    BOTH the clamped currents and the unclamped demand currents (after
    CAPS, before the parallelogram clamp) are logged; demand peaks are
    reported against the DRV8873H 10 A hardware peak.
  * Branch motor model: currents via the branch coax matrix
    G = [[N, 0], [(2/3) N, N]], eta = 0.78, branch Kt. J1 current via
    tau1 / (N_J1 * eta * Kt). Back-EMF rate law: commanded motor torque
    in the direction of motion is tapered to zero as |joint rate|
    approaches the branch rate cap, with a linear taper over the top
    10% of the cap (torque component opposing motion is untouched).
    J1 cap = branch cap * N_total / N_J1 (= 1.2x for all branches).
  * Belt stage bookkeeping (founder addition A1): per-step differential
    span tension dT = |tau_stage| / r_pulley for the J2 stage
    (r = 0.03438 m, 72T) and the J3 inner stage (r = 0.01719 m, 36T),
    from the APPLIED joint torques; J1 stage reported as torque only
    (its pulley radius is not in the record — G6 CAD item). dT is the
    tight-minus-slack differential; absolute tight-side tension needs
    the assembly pretension T0, which RC2 does not numerically specify
    (S4 acoustic target) — not reported.
  * Analysis: the five verified criteria IDENTICAL to run_assembly.py's
    analyse(), jaw opening computed geometrically (pad-centre
    y-separation in the gripper frame - 0.003 m, cross-checked by
    mj_geomDistance between the pads at the final pose), PLUS the
    stricter variants from ASSEMBLY_VERIFICATION.md: whole-rotated-crate
    corner margin vs the 45 mm half-width; disengagement with ZERO grace
    window; no-undo from the open-START anchor; tail total contact force
    = crate weight only (4.905 N, tolerance 0.05 N disclosed).
  * Thermal: per-motor current series -> RMS, peak, I^2 t per task, and
    the steady-state-equivalent driver Tj trace
    Tj = 55 + I^2 * (1.5 * 0.150 ohm) * 27.8 degC (peak from per-step
    currents, end value from the final frame; a steady-state-equivalent
    bound, not a transient thermal sim). Motor I_rms vs branch I_cont.

Usage: run_rc2_task.py A mu1p2   (one run -> results_A_mu1p2.json +
traj_A_mu1p2.json);  run_rc2_task.py --merge  (combine into
branch_results.json). Physics DT 1/1200. Run under xvfb-run, MUJOCO_GL=glfw.
"""
import json
import math
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "glfw")
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))

# --- branch parameter sets (OBJECTIVE.md table; provenance in notes) -----
BRANCHES = {
    "A": dict(N=50.4, N_J1=42.0, Kt=0.065, T1=7.67, rate_cap=5.41,
              rated_slew=4.69, I_cont=1.85),
    "B": dict(N=86.4, N_J1=72.0, Kt=0.03494, T1=7.06, rate_cap=8.48,
              rated_slew=6.98, I_cont=1.34),
    "C": dict(N=176.4, N_J1=147.0, Kt=0.03494, T1=14.42, rate_cap=4.16,
              rated_slew=3.55, I_cont=1.04),
}
ETA = 0.78
I_DRV_PEAK = 10.0                    # DRV8873H peak, TI SLVSET1
MU_TARGET = {"mu1p2": 1.2, "mu0p5": 0.5}
F_TARGET = {"mu1p2": 4.60, "mu0p5": 11.04}   # N/pad, RC2 C-8 formula

# --- controller / task constants: IDENTICAL to run_assembly.py ------------
KP = np.array([50.0, 90.0, 80.0, 30.0, 20.0])
KD = np.array([5.0, 9.0, 8.0, 3.0, 2.0])
CAPS = np.array([6.5, 6.5, 6.5, 2.4, 2.0])
GRIP_OPEN_Q, GRIP_CLOSED_Q = 0.016, -0.0045
G_MID = 0.5 * (GRIP_OPEN_Q + GRIP_CLOSED_Q)
DT = 1.0 / 1200.0
REC_EVERY = 10
# Load kinematics from Rev 3.3f SSOT JSON (fallback = 140/155/63.7 mm)
_SSOT_PATH = os.path.join(HERE, "..", "cad", "tx101_rev33f_ssot.json")
if os.path.exists(_SSOT_PATH):
    with open(_SSOT_PATH, encoding="utf-8") as _fh:
        _k = json.load(_fh)["kinematics_mm"]
    L1, L2, LWR = _k["L1_upper_arm"] / 1000.0, _k["L2_forearm"] / 1000.0, _k["L_wrist"] / 1000.0
else:
    L1, L2, LWR = 0.140, 0.155, 0.0637
J2_R, J2_Z = 0.028, 0.1166
PHI_DOWN = -math.pi / 2.0
PICK_R = 0.22
TARGET_AZ = math.radians(70.0)
TARGET_XY = np.array([PICK_R * math.cos(TARGET_AZ), PICK_R * math.sin(TARGET_AZ)])
ZONE_HALF = 0.045
GRASP_Z, HOVER_Z, CARRY_Z = 0.145, 0.200, 0.200
PHI_TRANSIT = math.radians(-70.0)
HOME_Q = np.array([0.0, -0.75, 0.55, 1.05, 0.0])
MID_Z = 0.152
ACC_CAP, VEL_CAP = 6.0, 4.8
JOINTS5 = ("j1", "j2", "j3", "j4", "j5")

# --- cable drag (identical labelled model to run_assembly.py) -------------
EI_EFF = 0.0031
LOOP_LEN = {"j1": 0.12, "j2": 0.07, "j3": 0.07, "j4": 0.05, "j5": 0.04}
DRAG_K = {j: EI_EFF / L for j, L in LOOP_LEN.items()}
DRAG_FRIC = 0.02
JOINT_RANGE = {"j1": (-1.919, 1.919), "j2": (-1.745, 1.745),
               "j3": (-1.693, 1.693), "j4": (-1.658, 1.658),
               "j5": (-2.74, 2.845)}

# --- jaw law constants -----------------------------------------------------
R_PAD = 0.0658
THETA_OPEN = math.asin(0.016 / R_PAD)          # 0.2455 rad
KP_TH = 2500.0 * R_PAD ** 2                    # 10.82 N m/rad
KD_TH = 100.0 * R_PAD ** 2                     # 0.433 N m s/rad
TAU_JAW_CAP = 80.0 * R_PAD                     # 5.26 N m
RAMP_RATE = 0.15                               # rad/s closing ramp
PI_KP, PI_KI = 0.050, 0.020                    # (rad/s)/N, (rad/s)/(N s)
PI_INT_CLAMP = 200.0

# belt stage pitch radii (mechanical verification record D1: 72T/36T HTD-3M)
R_J2_PULLEY, R_J3_PULLEY = 0.03438, 0.01719


def drag_torques(q, qd, k_scale=1.0):
    out = {}
    for i, jn in enumerate(JOINTS5):
        lo, hi = JOINT_RANGE[jn]
        neutral = 0.5 * (lo + hi)
        out[jn] = -(k_scale * DRAG_K[jn] * (q[i] - neutral)
                    + DRAG_FRIC * math.tanh(qd[i] / 0.05))
    return out


def ik(r, z, phi):
    wr = r - LWR * math.cos(phi) - J2_R
    wz = z - LWR * math.sin(phi) - J2_Z
    d = math.hypot(wr, wz)
    assert abs(L1 - L2) + 1e-4 < d < L1 + L2 - 1e-4
    a = math.acos(np.clip((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d), -1, 1))
    base = math.atan2(wz, wr)
    best = None
    for sgn in (+1.0, -1.0):
        a2 = base + sgn * a
        ex, ez = L1 * math.cos(a2), L1 * math.sin(a2)
        a3 = math.atan2(wz - ez, wr - ex)
        if best is None or ez > best[3]:
            best = (a2, a3, ex, ez)
    a2, a3 = best[0], best[1]
    return np.array([-a2, -(a3 - a2), -(phi - a3)])


def pose_q(r, z, j1, phi):
    q = np.zeros(5)
    q[0] = j1
    q[1:4] = ik(r, z, phi)
    return q


def minjerk(u):
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def minjerk_d(u):
    return 30.0 * u * u * (1.0 - u) * (1.0 - u)


class Reference:
    def __init__(self):
        self.segs = []

    def add(self, phase, q1, g1, min_dur=0.0, fixed=None):
        if self.segs:
            _, t0p, Tp, _, q0, _, g0 = self.segs[-1]
            t0 = t0p + Tp
        else:
            t0, q0, g0 = 0.0, HOME_Q.copy(), GRIP_OPEN_Q
        q1 = np.asarray(q1, float)
        if fixed is not None:
            T = fixed
        else:
            dq = np.max(np.abs(q1 - q0))
            dg = abs(g1 - g0)
            T = 1.15 * max(1.875 * dq / VEL_CAP,
                           math.sqrt(5.7735 * dq / ACC_CAP) if dq > 0 else 0.0,
                           1.875 * dg / 0.05)
            T = max(T, min_dur, 0.35)
        self.segs.append((phase, t0, T, q0, q1, g0, g1))
        return self

    @property
    def T(self):
        _, t0, T, *_ = self.segs[-1]
        return t0 + T

    def eval(self, t):
        for (phase, t0, T, q0, q1, g0, g1) in self.segs:
            if t <= t0 + T or phase == self.segs[-1][0]:
                u = min(max((t - t0) / T, 0.0), 1.0)
                s, sd = minjerk(u), minjerk_d(u) / T
                return (q0 + (q1 - q0) * s, (q1 - q0) * sd,
                        g0 + (g1 - g0) * s, phase)
        raise RuntimeError("unreachable")


def build_reference():
    ref = Reference()
    hover_pick = pose_q(PICK_R, HOVER_Z, 0.0, PHI_TRANSIT)
    grasp_pick = pose_q(PICK_R, GRASP_Z, 0.0, PHI_DOWN)
    mid_pick = pose_q(PICK_R, MID_Z, 0.0, PHI_DOWN)
    carry_place = pose_q(PICK_R, CARRY_Z, TARGET_AZ, PHI_TRANSIT)
    grasp_place = pose_q(PICK_R, GRASP_Z, TARGET_AZ, PHI_DOWN)
    mid_place = pose_q(PICK_R, MID_Z, TARGET_AZ, PHI_DOWN)
    hover_place = pose_q(PICK_R, HOVER_Z, TARGET_AZ, PHI_TRANSIT)
    ref.add("home_hold", HOME_Q, GRIP_OPEN_Q, fixed=0.6)
    ref.add("approach", hover_pick, GRIP_OPEN_Q)
    ref.add("descend", grasp_pick, GRIP_OPEN_Q, min_dur=1.4)
    ref.add("close", grasp_pick, GRIP_CLOSED_Q, fixed=1.1)
    ref.add("lift", mid_pick, GRIP_CLOSED_Q, min_dur=1.0)
    ref.add("carry", hover_pick, GRIP_CLOSED_Q, min_dur=1.4)
    ref.add("carry", carry_place, GRIP_CLOSED_Q)
    ref.add("place_descend", mid_place, GRIP_CLOSED_Q, min_dur=1.4)
    ref.add("place_descend", grasp_place, GRIP_CLOSED_Q, min_dur=0.7)
    ref.add("open", grasp_place, GRIP_OPEN_Q, fixed=1.0)
    ref.add("retreat", mid_place, GRIP_OPEN_Q, min_dur=0.7)
    ref.add("retreat", hover_place, GRIP_OPEN_Q, min_dur=1.2)
    ref.add("retreat", HOME_Q, GRIP_OPEN_Q, min_dur=1.6)
    ref.add("tail", HOME_Q, GRIP_OPEN_Q, fixed=1.6)
    return ref


# ==========================================================================
# Branch motor model
# ==========================================================================
def branch_currents(br, tau3j):
    """Joint torques (j1, j2, j3) -> motor currents (M1, M2, M3)."""
    G = np.array([[br["N"], 0.0], [(2.0 / 3.0) * br["N"], br["N"]]])
    tau_m23 = np.linalg.solve(G.T, np.asarray(tau3j[1:3], float)) / ETA
    tau_m1 = tau3j[0] / (br["N_J1"] * ETA)
    tau_m = np.array([tau_m1, tau_m23[0], tau_m23[1]])
    return tau_m, np.abs(tau_m) / br["Kt"]


def parallelogram_clamp(br, tau2, tau3):
    """RC2 E2 clamp: radial scaling of (tau2, tau3). Returns (t2, t3, s)."""
    T1 = br["T1"]
    s = 1.0
    if abs(tau3) > 0:
        s = min(s, T1 / abs(tau3))
    coupled = tau2 - (2.0 / 3.0) * tau3
    if abs(coupled) > 0:
        s = min(s, T1 / abs(coupled))
    return tau2 * s, tau3 * s, s


def rate_taper(br, tau, qd):
    """Back-EMF rate taper on j1/j2/j3: torque in the direction of motion
    is scaled linearly to zero over the top 10% of the branch rate cap."""
    caps = np.array([br["rate_cap"] * br["N"] / br["N_J1"],
                     br["rate_cap"], br["rate_cap"]])
    out = np.array(tau, float)
    active = False
    for j in range(3):
        if out[j] * qd[j] > 0:
            excess = abs(qd[j]) - 0.9 * caps[j]
            if excess > 0:
                f = max(0.0, 1.0 - excess / (0.1 * caps[j]))
                out[j] *= f
                active = True
    return out, active


def tj_of(I):
    """Steady-state-equivalent driver junction temperature (degC)."""
    return 55.0 + I ** 2 * (1.5 * 0.150) * 27.8


# ==========================================================================
# Task run
# ==========================================================================
def run_task(model, br, mu_tag):
    d = mujoco.MjData(model)
    jid = {n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
           for n in JOINTS5 + ("j6a", "j6b")}
    qa = {n: model.jnt_qposadr[j] for n, j in jid.items()}
    va = {n: model.jnt_dofadr[j] for n, j in jid.items()}
    crate_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "crate")
    tcp_sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
    crate_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "crate_col")
    deck_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "deck")
    pad_gids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_r"): "pad_r",
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_l"): "pad_l"}
    arm_gids = {i for i in range(model.ngeom)
                if model.geom(i).name not in ("deck", "crate_col", "target_zone")
                and not model.geom(i).name.startswith("cab_")}
    ref = build_reference()
    T = ref.T
    for i, n in enumerate(JOINTS5):
        d.qpos[qa[n]] = HOME_Q[i]
    d.qpos[qa["j6a"]] = THETA_OPEN
    d.qpos[qa["j6b"]] = -THETA_OPEN
    mujoco.mj_forward(model, d)

    geom_names = [model.geom(i).name for i in range(model.ngeom)]
    frames = []
    phase_stats = {}
    n_steps = int(T / DT) + 1
    tau_applied = np.zeros(6)
    f6 = np.zeros(6)
    F_tgt = F_TARGET[mu_tag]

    def contact_info():
        total, crate_f, arm_any, arm_crate = 0.0, 0.0, False, False
        pad_n = {"pad_r": 0.0, "pad_l": 0.0}
        deck_n = 0.0
        for ci in range(d.ncon):
            c = d.contact[ci]
            mujoco.mj_contactForce(model, d, ci, f6)
            mag = float(np.linalg.norm(f6[:3]))
            total += mag
            g = (c.geom1, c.geom2)
            if crate_gid in g:
                crate_f += mag
                other = g[0] if g[1] == crate_gid else g[1]
                if other in pad_gids:
                    pad_n[pad_gids[other]] += abs(float(f6[0]))
                if other == deck_gid:
                    deck_n += abs(float(f6[0]))
                if other in arm_gids:
                    arm_crate = True
            if (g[0] in arm_gids or g[1] in arm_gids) and deck_gid not in g \
                    and crate_gid not in g:
                arm_any = True
        return total, crate_f, arm_any, arm_crate, pad_n, deck_n

    qadr = [qa[n] for n in JOINTS5]
    vadr = [va[n] for n in JOINTS5]

    # jaw law state
    theta_des = THETA_OPEN
    pi_int = 0.0
    jaw_mode = "open"
    # accumulators (per-step)
    acc = dict(Isq=np.zeros(3), Ipk=np.zeros(3), Ipk_dem=np.zeros(3),
               tau_pk=np.zeros(6), dT_pk=np.zeros(2), tau1_pk=0.0,
               clamp_steps=0, taper_steps=0, time_above_rated=np.zeros(3))
    rated = np.array([br["rated_slew"] * br["N"] / br["N_J1"],
                      br["rated_slew"], br["rated_slew"]])
    tj_frame = []

    for k in range(n_steps):
        t = k * DT
        q_des, qd_des, g_des, phase = ref.eval(t)
        q_now = d.qpos[qadr]
        qd_now = d.qvel[vadr]
        tau = KP * (q_des - q_now) + KD * (qd_des - qd_now) + d.qfrc_bias[vadr]
        tau = np.clip(tau, -CAPS, CAPS)
        # unclamped demand currents (after CAPS, before E2 clamp / taper)
        _, cur_dem = branch_currents(br, tau[:3])
        # RC2 E2 parallelogram clamp on (tau2, tau3)
        t2, t3, s = parallelogram_clamp(br, tau[1], tau[2])
        if s < 1.0 - 1e-12:
            acc["clamp_steps"] += 1
        tau[1], tau[2] = t2, t3
        # back-EMF rate taper on j1..j3
        tau3t, tapered = rate_taper(br, tau[:3], qd_now[:3])
        if tapered:
            acc["taper_steps"] += 1
        tau[:3] = tau3t
        _, cur = branch_currents(br, tau[:3])

        # ---- jaw law ------------------------------------------------------
        _, _, _, _, pad_n_now, _ = contact_info()
        F_min = min(pad_n_now.values())
        if g_des >= G_MID:
            jaw_mode = "open"
            theta_des = THETA_OPEN
            pi_int = 0.0
        else:
            if jaw_mode != "closed":
                jaw_mode = "closed"
                theta_des = float(d.qpos[qa["j6a"]])
                pi_int = 0.0
            e = F_tgt - F_min
            if F_min < 0.05:
                theta_des -= RAMP_RATE * DT          # open-loop approach ramp
            elif e > 0.5:
                theta_des -= RAMP_RATE * DT          # still ramping to target
            else:
                pi_int = float(np.clip(pi_int + e * DT, -PI_INT_CLAMP, PI_INT_CLAMP))
                v = float(np.clip(-(PI_KP * e + PI_KI * pi_int), -RAMP_RATE, 0.05))
                theta_des += v * DT
            theta_des = float(np.clip(theta_des, -0.35, 0.30))  # command reference only:
            # the JOINT range [-0.10, 0.30] limits theta itself; clipping
            # theta_des to the joint range would starve the servo of the
            # torque headroom the +/-5.26 N m cap otherwise allows (the
            # mu = 0.5 target needs ~1.45 N m of reaction torque). Floor
            # -0.35 rad is a disclosed anti-windup bound.
        theta = float(d.qpos[qa["j6a"]])
        theta_d = float(d.qvel[va["j6a"]])
        tau_jaw = float(np.clip(KP_TH * (theta_des - theta) - KD_TH * theta_d,
                                -TAU_JAW_CAP, TAU_JAW_CAP))
        tau_applied[:5] = tau
        tau_applied[5] = tau_jaw
        d.ctrl[:] = tau_applied
        d.qfrc_applied[:] = 0.0
        dt_ = drag_torques(q_now, qd_now)
        for i, jn in enumerate(JOINTS5):
            d.qfrc_applied[vadr[i]] = dt_[jn]
        mujoco.mj_step(model, d)
        mujoco.mj_forward(model, d)

        # per-step accumulators
        acc["Isq"] += cur ** 2
        acc["Ipk"] = np.maximum(acc["Ipk"], cur)
        acc["Ipk_dem"] = np.maximum(acc["Ipk_dem"], cur_dem)
        acc["tau_pk"] = np.maximum(acc["tau_pk"], np.abs(tau_applied))
        acc["dT_pk"][0] = max(acc["dT_pk"][0], abs(float(tau_applied[1])) / R_J2_PULLEY)
        acc["dT_pk"][1] = max(acc["dT_pk"][1], abs(float(tau_applied[2])) / R_J3_PULLEY)
        acc["tau1_pk"] = max(acc["tau1_pk"], abs(float(tau_applied[0])))
        acc["time_above_rated"] += (np.abs(d.qvel[vadr][:3]) > rated) * DT

        st = phase_stats.setdefault(phase, {
            "peak_tau": np.zeros(6), "peak_cur": np.zeros(3),
            "peak_cur_demand": np.zeros(3), "peak_rate": np.zeros(5),
            "peak_dT": np.zeros(2), "peak_pad_N": 0.0, "t0": t, "t1": t})
        st["peak_tau"] = np.maximum(st["peak_tau"], np.abs(tau_applied))
        st["peak_cur"] = np.maximum(st["peak_cur"], cur)
        st["peak_cur_demand"] = np.maximum(st["peak_cur_demand"], cur_dem)
        st["peak_rate"] = np.maximum(st["peak_rate"], np.abs(d.qvel[vadr]))
        st["peak_dT"] = np.maximum(st["peak_dT"],
                                    [abs(float(tau_applied[1])) / R_J2_PULLEY,
                                     abs(float(tau_applied[2])) / R_J3_PULLEY])
        st["t1"] = t
        if k % REC_EVERY == 0:
            total_f, crate_f, arm_any, arm_crate, pad_n, deck_n = contact_info()
            st["peak_pad_N"] = max(st["peak_pad_N"], min(pad_n.values()))
            geoms = {}
            for gi, gn in enumerate(geom_names):
                quat = np.zeros(4)
                mujoco.mju_mat2Quat(quat, d.geom_xmat[gi])
                geoms[gn] = [round(float(v), 5) for v in (*d.geom_xpos[gi], *quat)]
            tj_frame.append([round(float(tj_of(c)), 3) for c in cur])
            frames.append({
                "t": round(t, 5), "phase": phase,
                "qpos": [round(float(v), 5) for v in d.qpos],
                "qvel": [round(float(v), 5) for v in d.qvel],
                "tau": [round(float(v), 5) for v in tau_applied],
                "currents_A": [round(float(v), 5) for v in cur],
                "currents_demand_A": [round(float(v), 5) for v in cur_dem],
                "tcp": [round(float(v), 5) for v in d.site_xpos[tcp_sid]],
                "contact_force_N": round(total_f, 4),
                "crate_contact_force_N": round(crate_f, 4),
                "pad_r_normal_N": round(pad_n["pad_r"], 4),
                "pad_l_normal_N": round(pad_n["pad_l"], 4),
                "deck_normal_on_crate_N": round(deck_n, 4),
                "arm_contact": bool(arm_any),
                "arm_crate_contact": bool(arm_crate),
                "theta_des_rad": round(theta_des, 5),
                "jaw_mode": jaw_mode,
                "object_pos": [round(float(v), 5) for v in d.body(crate_bid).xpos],
                "object_quat": [round(float(v), 5) for v in d.body(crate_bid).xquat],
                "geoms": geoms,
            })
    acc["tj_frame"] = tj_frame
    return frames, phase_stats, T, acc


# ==========================================================================
# Analysis
# ==========================================================================
def pad_separation(model, frames):
    """Geometric jaw opening at the final pose: pad-centre y-separation in
    the gripper frame - 0.003 m, cross-checked by mj_geomDistance."""
    d = mujoco.MjData(model)
    d.qpos[:] = frames[-1]["qpos"]
    mujoco.mj_forward(model, d)
    grip_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper")
    Rg = d.body(grip_bid).xmat.reshape(3, 3)
    gp = d.body(grip_bid).xpos
    loc = {}
    for gn in ("pad_r", "pad_l"):
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, gn)
        loc[gn] = Rg.T @ (d.geom_xpos[gid] - gp)
    sep = abs(float(loc["pad_r"][1] - loc["pad_l"][1])) - 0.003
    gr = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_r")
    gl = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_l")
    fromto = np.zeros(6)
    dist = float(mujoco.mj_geomDistance(model, d, gr, gl, 0.5, fromto))
    return sep, dist, {k: [round(float(x), 5) for x in v] for k, v in loc.items()}


def analyse(model, frames, phase_stats, T, acc, br, mu_tag):
    def phase_window(name):
        return [i for i, f in enumerate(frames) if f["phase"] == name]

    final = frames[-1]
    obj_final = np.array(final["object_pos"])
    zone_err = obj_final[:2] - TARGET_XY
    in_zone = bool(abs(zone_err[0]) <= ZONE_HALF and abs(zone_err[1]) <= ZONE_HALF)
    open_idx = phase_window("open")
    open_start_t = frames[open_idx[0]]["t"] if open_idx else 0.0
    open_end_t = frames[open_idx[-1]]["t"] if open_idx else 0.0
    after_open = [f for f in frames if f["t"] > open_end_t + 0.2]
    after_open_zero = [f for f in frames if f["t"] > open_end_t]
    disengaged = all(not f["arm_crate_contact"] for f in after_open)
    disengaged_zero = all(not f["arm_crate_contact"] for f in after_open_zero)
    tail_idx = phase_window("tail")
    tail_clean = all(not frames[i]["arm_contact"] and not frames[i]["arm_crate_contact"]
                     for i in tail_idx)
    tail_forces = [frames[i]["contact_force_N"] for i in tail_idx]
    tail_weight_only = bool(tail_forces and
                            max(abs(f - 4.905) for f in tail_forces) <= 0.05)
    obj_at_open_end = np.array(after_open[0]["object_pos"]) if after_open else obj_final
    obj_at_open_start = np.array(frames[open_idx[0]]["object_pos"]) if open_idx else obj_final
    undo_disp = float(np.linalg.norm(obj_final - obj_at_open_end))
    undo_disp_start = float(np.linalg.norm(obj_final - obj_at_open_start))
    jaw_sep, jaw_dist, pad_loc = pad_separation(model, frames)
    # whole-rotated-crate corner margin (verifier's stricter C1)
    qc = np.array(final["object_quat"])
    Rc = np.zeros(9)
    mujoco.mju_quat2Mat(Rc, qc)
    Rc = Rc.reshape(3, 3)
    worst = 0.0
    for sx in (-0.025, 0.025):
        for sy in (-0.025, 0.025):
            corner = obj_final + Rc @ np.array([sx, sy, 0.0])
            worst = max(worst, abs(corner[0] - TARGET_XY[0]),
                        abs(corner[1] - TARGET_XY[1]))
    corner_margin_mm = float(1000 * (ZONE_HALF - worst))
    criteria = {
        "object_ends_in_target_zone": {
            "pass": in_zone,
            "measured": {"offset_mm": (1000 * zone_err).tolist(),
                         "centre_distance_mm": float(1000 * np.linalg.norm(zone_err)),
                         "object_final_z_mm": float(1000 * obj_final[2])}},
        "gripper_open_at_end": {
            "pass": bool(jaw_sep >= 0.070),
            "measured": {"jaw_opening_mm_geometric": float(1000 * jaw_sep),
                         "pad_geomDistance_mm": float(1000 * jaw_dist),
                         "pad_centres_gripper_frame": pad_loc}},
        "clean_disengagement": {
            "pass": bool(disengaged),
            "measured": {"arm_crate_contacts_after_open": int(sum(
                f["arm_crate_contact"] for f in after_open))}},
        "contact_free_tail": {
            "pass": bool(tail_clean),
            "measured": {"tail_duration_s": float(frames[tail_idx[-1]]["t"] - frames[tail_idx[0]]["t"]) if tail_idx else 0.0,
                         "arm_contact_samples_in_tail": int(sum(
                             frames[i]["arm_contact"] or frames[i]["arm_crate_contact"] for i in tail_idx))}},
        "no_undo": {
            "pass": bool(undo_disp <= 0.002),
            "measured": {"object_displacement_after_release_mm": float(1000 * undo_disp)}},
    }
    strict = {
        "whole_crate_corner_margin": {
            "pass": bool(corner_margin_mm >= 0.0),
            "measured": {"corner_margin_mm": corner_margin_mm}},
        "disengagement_zero_grace": {
            "pass": bool(disengaged_zero),
            "measured": {"arm_crate_contacts_after_open_end_no_grace": int(sum(
                f["arm_crate_contact"] for f in after_open_zero))}},
        "no_undo_from_open_start": {
            "pass": bool(undo_disp_start <= 0.002),
            "measured": {"object_displacement_from_open_start_mm": float(1000 * undo_disp_start)}},
        "tail_contact_force_is_crate_weight_only": {
            "pass": tail_weight_only,
            "measured": {"tail_total_force_min_N": float(min(tail_forces)) if tail_forces else None,
                         "tail_total_force_max_N": float(max(tail_forces)) if tail_forces else None,
                         "crate_weight_N": 4.905, "tolerance_N": 0.05}},
    }
    peak_cur_all = np.max([s["peak_cur"] for s in phase_stats.values()], axis=0)
    peak_dem_all = np.max([s["peak_cur_demand"] for s in phase_stats.values()], axis=0)
    peak_tau_all = np.max([s["peak_tau"] for s in phase_stats.values()], axis=0)
    peak_rate_all = np.max([s["peak_rate"] for s in phase_stats.values()], axis=0)
    dur = float(T)
    I_rms = np.sqrt(acc["Isq"] * DT / dur)
    I2t = acc["Isq"] * DT
    tj_arr = np.array(acc["tj_frame"]) if acc["tj_frame"] else np.zeros((1, 3))
    thermal = {
        "I_rms_A_per_motor_M1_M2_M3": [round(float(v), 4) for v in I_rms],
        "I_cont_A_branch": br["I_cont"],
        "I_rms_over_I_cont": [round(float(v / br["I_cont"]), 3) for v in I_rms],
        "I_peak_A_per_motor": [round(float(v), 4) for v in acc["Ipk"]],
        "I2t_Asq_per_motor": [round(float(v), 4) for v in I2t],
        "Tj_peak_degC_per_motor_step": [round(float(tj_of(v)), 2) for v in acc["Ipk"]],
        "Tj_end_degC_per_motor_frame": [round(float(v), 2) for v in tj_arr[-1]],
        "Tj_note": "steady-state-equivalent bound Tj = 55 + I^2*(1.5*0.150)*27.8, "
                   "not a transient thermal sim",
        "demand_peak_A_per_motor_unclamped": [round(float(v), 4) for v in acc["Ipk_dem"]],
        "demand_peak_vs_DRV8873H_10A": bool(np.max(acc["Ipk_dem"]) <= I_DRV_PEAK),
    }
    rates = {
        "peak_joint_rates_rad_s_j1_j2_j3": [round(float(v), 4) for v in peak_rate_all[:3]],
        "branch_rate_cap_rad_s_j2j3": br["rate_cap"],
        "j1_rate_cap_rad_s": br["rate_cap"] * br["N"] / br["N_J1"],
        "time_above_rated_slew_s_j1_j2_j3": [round(float(v), 3) for v in acc["time_above_rated"]],
        "branch_rated_slew_rad_s": br["rated_slew"],
    }
    belts = {
        "convention": "dT = |tau_stage|/r_pulley from APPLIED joint torques; "
                      "tight-minus-slack differential; absolute tight-side "
                      "needs assembly pretension T0 (not in record, S4/G12)",
        "J2_stage_peak_dT_N": round(float(acc["dT_pk"][0]), 2),
        "J3_inner_stage_peak_dT_N": round(float(acc["dT_pk"][1]), 2),
        "J1_stage_peak_torque_Nm": round(float(acc["tau1_pk"]), 4),
        "J1_note": "stage torque only; J1 pulley radius not in the record (G6)",
        "cap_band_J2_N_at_tau_6p5_7p67": [round(6.5 / R_J2_PULLEY, 1), round(7.67 / R_J2_PULLEY, 1)],
        "cap_band_J3_N_at_tau_6p5_7p67": [round(6.5 / R_J3_PULLEY, 1), round(7.67 / R_J3_PULLEY, 1)],
    }
    return {"overall_pass": bool(all(c["pass"] for c in criteria.values())),
            "strict_variants_pass": bool(all(c["pass"] for c in strict.values())),
            "criteria": criteria, "strict_variants": strict,
            "peak_motor_currents_A_M1_M2_M3": [round(float(v), 4) for v in peak_cur_all],
            "peak_demand_currents_A_M1_M2_M3": [round(float(v), 4) for v in peak_dem_all],
            "peak_joint_torques_Nm": [round(float(v), 4) for v in peak_tau_all],
            "peak_joint_rates_rad_s": [round(float(v), 4) for v in peak_rate_all],
            "rates_vs_caps": rates, "thermal": thermal, "belt_stages": belts,
            "clamp_activity": {"parallelogram_clamp_steps": int(acc["clamp_steps"]),
                               "rate_taper_steps": int(acc["taper_steps"]),
                               "total_steps": int(T / DT) + 1},
            "phase_stats": {p: {"duration_s": float(s["t1"] - s["t0"]),
                                "peak_tau": [round(float(v), 4) for v in s["peak_tau"]],
                                "peak_cur_A": [round(float(v), 4) for v in s["peak_cur"]],
                                "peak_cur_demand_A": [round(float(v), 4) for v in s["peak_cur_demand"]],
                                "peak_rate_rad_s": [round(float(v), 4) for v in s["peak_rate"]],
                                "peak_dT_N_J2_J3": [round(float(v), 2) for v in s["peak_dT"]],
                                "peak_min_pad_force_N": round(float(s["peak_pad_N"]), 3)}
                            for p, s in phase_stats.items()},
            "duration_s": dur, "n_frames": len(frames)}


def slip_series(frames):
    """Verbatim method from run_assembly.py (verifier's gripper-frame method)."""
    def grip_frame(f):
        g = f["geoms"]["grip_col"]
        pos = np.array(g[:3])
        quat = np.array(g[3:7])
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, quat)
        R = R.reshape(3, 3)
        origin = pos - R @ np.array([0.0492, 0.0, 0.0])
        return origin, R

    def crate_in_grip(f):
        origin, R = grip_frame(f)
        return R.T @ (np.array(f["object_pos"]) - origin)

    close_idx = [i for i, f in enumerate(frames) if f["phase"] == "close"]
    open_idx = [i for i, f in enumerate(frames) if f["phase"] == "open"]
    if not close_idx or not open_idx:
        return None
    anchor = frames[close_idx[-1]]
    p0 = crate_in_grip(anchor)
    _, R0 = grip_frame(anchor)
    qc0 = np.array(anchor["object_quat"])
    Rc0 = np.zeros(9)
    mujoco.mju_quat2Mat(Rc0, qc0)
    rel0 = R0.T @ Rc0.reshape(3, 3)
    endpoint = float(1000 * np.linalg.norm(crate_in_grip(frames[open_idx[0]]) - p0))
    peak, peak_rot = 0.0, 0.0
    for f in frames[close_idx[-1]:open_idx[0] + 1]:
        peak = max(peak, float(1000 * np.linalg.norm(crate_in_grip(f) - p0)))
        _, R = grip_frame(f)
        qc = np.array(f["object_quat"])
        Rc = np.zeros(9)
        mujoco.mju_quat2Mat(Rc, qc)
        rel = rel0.T @ (R.T @ Rc.reshape(3, 3))
        ang = math.degrees(math.acos(min(1.0, max(-1.0, (np.trace(rel) - 1) / 2))))
        peak_rot = max(peak_rot, ang)
    return {"endpoint_mm": round(endpoint, 3), "peak_excursion_mm": round(peak, 3),
            "peak_rotation_deg": round(peak_rot, 3)}


def run_one(branch, mu_tag):
    xml = os.path.join(HERE, f"model_{branch}_{mu_tag}_level.xml")
    model = mujoco.MjModel.from_xml_path(xml)
    model.opt.timestep = DT
    br = BRANCHES[branch]
    frames, phase_stats, T, acc = run_task(model, br, mu_tag)
    res = analyse(model, frames, phase_stats, T, acc, br, mu_tag)
    res["slip"] = slip_series(frames)
    carry = [f for f in frames if f["phase"] == "carry"]
    mid = carry[len(carry) // 4: 3 * len(carry) // 4] or carry
    res["squeeze_steady_carry_N"] = {
        "pad_r_median": round(float(np.median([f["pad_r_normal_N"] for f in mid])), 3),
        "pad_l_median": round(float(np.median([f["pad_l_normal_N"] for f in mid])), 3),
        "F_target_N": F_TARGET[mu_tag]}
    pd_frames = [f for f in frames if f["phase"] == "place_descend"]
    dn = sorted(f["deck_normal_on_crate_N"] for f in pd_frames)
    res["deck_press_place_descend_N"] = {
        "median": round(float(np.median(dn)), 3), "peak": round(float(max(dn)), 3)}
    res["branch"] = branch
    res["mu_variant"] = mu_tag
    res["mu_target"] = MU_TARGET[mu_tag]
    with open(os.path.join(HERE, f"results_{branch}_{mu_tag}.json"), "w") as fh:
        json.dump(res, fh, indent=1)
    geom_static = {}
    for gi in range(model.ngeom):
        gn = model.geom(gi).name
        geom_static[gn] = {
            "type": mujoco.mjtGeom(model.geom_type[gi]).name.replace("mjGEOM_", "").lower(),
            "size": [round(float(v), 5) for v in model.geom_size[gi]],
            "rgba": [round(float(v), 3) for v in model.geom_rgba[gi]],
            "body": model.body(model.geom_bodyid[gi]).name}
    traj = {"meta": {"model": f"tx101_rc2_{branch}_{mu_tag}_level",
                     "engine": "MuJoCo " + mujoco.__version__,
                     "record_hz": 120, "physics_dt_s": DT,
                     "branch_params": br, "F_target_N": F_TARGET[mu_tag],
                     "joint_order_qpos": ["j1", "j2", "j3", "j4", "j5", "j6a", "j6b",
                                          "crate_free (7: pos + quat)"]},
            "scene": {"geoms": geom_static}, "frames": frames}
    with open(os.path.join(HERE, f"traj_{branch}_{mu_tag}.json"), "w") as fh:
        json.dump(traj, fh, separators=(",", ":"))
    print(f"[{branch} {mu_tag}] pass={res['overall_pass']} strict={res['strict_variants_pass']} "
          f"slip={res['slip']} squeeze={res['squeeze_steady_carry_N']} "
          f"Ipk={res['peak_motor_currents_A_M1_M2_M3']} Idem={res['peak_demand_currents_A_M1_M2_M3']}")
    for name, c in res["criteria"].items():
        print(("  PASS " if c["pass"] else "  FAIL ") + name, c["measured"])
    for name, c in res["strict_variants"].items():
        print(("  PASS(strict) " if c["pass"] else "  FAIL(strict) ") + name, c["measured"])
    return res


def merge():
    out = {"runs": {}, "grip_law": {
        "theta_open_rad": THETA_OPEN, "KP_theta": KP_TH, "KD_theta": KD_TH,
        "tau_cap_Nm": TAU_JAW_CAP, "ramp_rate_rad_s": RAMP_RATE,
        "PI_gains": {"Kp_rad_s_per_N": PI_KP, "Ki_rad_s_per_Ns": PI_KI,
                     "int_clamp_Ns": PI_INT_CLAMP},
        "F_target_N": F_TARGET}}
    for br in BRANCHES:
        for mu_tag in MU_TARGET:
            p = os.path.join(HERE, f"results_{br}_{mu_tag}.json")
            if os.path.exists(p):
                with open(p) as fh:
                    out["runs"][f"{br}_{mu_tag}"] = json.load(fh)
    with open(os.path.join(HERE, "branch_results.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    print("merged", list(out["runs"]), "-> branch_results.json")


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--merge":
        merge()
    elif len(sys.argv) == 3:
        run_one(sys.argv[1], sys.argv[2])
    else:
        for br in BRANCHES:
            for mu_tag in MU_TARGET:
                run_one(br, mu_tag)
        merge()
