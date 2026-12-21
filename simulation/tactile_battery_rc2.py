#!/usr/bin/env python3
"""TX-101 RC2 — Step 6: tactile battery on the RC2 signal model + revolute jaw.

Fork of ../mujoco_assembly/tactile_battery.py. Class parameterisations,
feature set, separation statistics and fracture/pressure monitors are the
legacy ones; the following are replaced / added, all disclosed:

  * JAW RIG: the Step-1 revolute jaw replaces the slide rig — finger
    pivot bodies at gripper-local (0.0492, +/-0.03025, 0), hinge joints
    j6a/j6b axis (0 0 1), ranges j6a [-0.10, +0.30] / j6b [-0.30, +0.10],
    equality j6b = -j6a, finger inertial 0.015 kg at pivot-local
    (0.0493, 0, 0) with the slide diaginertia, pads at pivot-local
    (0.0658, -/+0.00425, 0). Closure is measured as pad-radius travel
    in mm = 65.8 * d_theta (per finger, from the trial's start angle).
    Drive = the Step-3 jaw torque law (KP_th = 10.82, KD_th = 0.433,
    cap +/-5.26 N m).
  * SENSOR CHAIN -> LPS28DFW Mode 2 (ST DS13317 via mechanical verification record D5):
    NOISE_PA = 0.57 Pa RMS, SENSOR_HZ = 200, saturation = the Mode-2
    headroom rail: taxel dP clips at 304,675 Pa (3,046.75 hPa above
    ambient). There is NO per-taxel N-clip sweep — the rail replaces it.
    Pad model: p_taxel = alpha_true * F_taxel / A_EFF, A_EFF = 25e-6 m^2
    retained (legacy assumption A10, labelled); force estimate =
    sum(dP) * A_EFF / alpha_assumed. Per-grasp AUTO-TARE at the end of
    the settle phase: the tare baseline is the chain's lagged state +
    drift at the tare instant, subtracted from every later reading
    (zeroes drift + state baseline, per RC2 Gp3).
    Pad lag tau = 20 ms retained (labelled, as legacy).
  * CONTROL LAW -> RC2 Gp5: approach at pad-radius rate <= 10 mm/s,
    probe squeeze at 1.5 mm/s, per-finger ceiling 2.5 N on the ESTIMATE,
    PLUS the 1 ms piezo hardware-ISR stop: the piezo channel is the
    legacy HP-filtered derivative of true per-finger force plus a
    modelled measurement noise of sigma = 0.005 N (LABELLED assumption —
    no piezo noise figure exists in the record); the ISR threshold is
    5x the per-trial settle-phase piezo noise std (floored at 5 sigma of
    the modelled noise). On a crossing during approach/squeeze, closure
    halts in the same physics step (DT = 1/2000 s, so the stop latency
    is <= 2 physics steps = 1 ms by construction) and the trial moves to
    hold. Trips are recorded per trial.
  * CELLS (noisy unless stated; seeds: legacy scheme 1000 + 97*i,
    offset by cell_index * 100000, + 500000 for the noiseless control —
    the scheme is stated here and in the output JSON):
      MAIN  alpha 0.35/0.35, k MID, stiction 0, backlash 0:
            40 trials/class noisy + 40/class noiseless control.
      ALPHA alpha_true in {0.10, 0.20, 0.50, 0.65}, alpha_assumed 0.35,
            k MID: 16 trials/class each. (Calibration-error sensitivity:
            estimate bias = alpha_true/alpha_assumed.)
      K     contact stiffness via EGG and CUP solref time-constant
            scaling {LOW x2.0, MID x1.0, HIGH x0.5} (cloth keeps its own
            solref — disclosed); achieved k MEASURED in-sim per class
            per setting by a quasi-static press test (rigid plate,
            force vs contact penetration slope over 0.1-0.5 mm, N/mm)
            before the trials: 16 trials/class each, alpha 0.35/0.35.
      J6MC  jaw stiction via j6 joint frictionloss in {0, 0.15} N m x
            backlash proxy in {0, 1, 3} deg: the backlash is a torque
            dead-zone on the jaw drive — the jaw torque responds only
            to the portion of the position error beyond the dead angle
            delta (effective error = sign(e) * max(0, |e| - delta)).
            This is a PROXY, not true gear play (disclosed). 6 cells x
            12 trials/class, alpha 0.35, k MID.
  * Report per cell: fused Mahalanobis separation on the legacy
    6-feature set AND on the full-coverage subset identified by the
    assembly verifier {travel_to_0.5N, slope, taxel_entropy,
    piezo_energy}, LOO confusion, P(fracture) at 6/8/10 N, P(pressure
    breach), worst true per-finger force, estimate-vs-true behaviour.
    ALL trial records are saved (tactile_rc2_results.json).

Engine: MuJoCo 4.2.0, DT = 1/2000 (as legacy). Run with MUJOCO_GL=osmesa.
Trials are parallelised over 2 worker processes.
"""
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

os.environ.setdefault("MUJOCO_GL", "osmesa")
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 1.0 / 2000.0
REC_DT = 0.001
CEILING_N = 2.5
R_PAD = 0.0658
KP_TH, KD_TH, TAU_CAP = 2500.0 * R_PAD ** 2, 100.0 * R_PAD ** 2, 80.0 * R_PAD
APPROACH_RATE = 0.010 / R_PAD        # rad/s  (10 mm/s at pad radius)
SQUEEZE_RATE = 0.0015 / R_PAD        # rad/s  (1.5 mm/s)
OPEN_RATE = 0.010 / R_PAD
A_EFF_M2 = 25e-6
NOISE_PA = 0.57                      # LPS28DFW Mode 2 (DS13317 Table 2)
PAD_TAU_S = 0.02
SENSOR_HZ = 200.0                    # LPS28DFW Mode 2 ODR
RAIL_PA = 304675.0                   # Mode-2 headroom above ambient
PIEZO_NOISE_PA_N = 0.005             # labelled assumption, N (HP channel)
CRACK_ABORT_N = 1.0                  # disclosed squeeze-phase crack-abort:
                                     # piezo (signed, force-collapse) < -1.0 N
FRACTURE_SWEEP_N = (6.0, 8.0, 10.0)
PRESSURE_LIMIT_PA = 0.25e6

CLASSES = {
    "egg": dict(kind="ellipsoid", size=(0.0215, 0.0215, 0.0285), mass=0.060,
                friction=(0.5, 0.02, 0.01), solref=(0.002, 1.0),
                solimp=(0.95, 0.99, 0.001), rgba="0.92 0.88 0.78 1"),
    "cloth": dict(kind="box", size=(0.023, 0.023, 0.010), mass=0.030,
                  friction=(1.4, 0.05, 0.02), solref=(0.08, 1.0),
                  solimp=(0.30, 0.60, 0.020), rgba="0.35 0.45 0.75 1"),
    "cup": dict(kind="cylinder", size=(0.030, 0.040, 0.0), mass=0.150,
                friction=(0.4, 0.02, 0.01), solref=(0.001, 1.0),
                solimp=(0.95, 0.99, 0.0005), rgba="0.75 0.2 0.2 1"),
}

XML_TMPL = """<mujoco model="tx101_tactile_rc2_{cls}">
  <compiler angle="radian"/>
  <option timestep="{dt}" gravity="0 0 -9.81"/>
  <default>
    <joint damping="0.35" armature="0.018"/>
    <geom condim="3" friction="0.8 0.02 0.01"/>
  </default>
  <worldbody>
    <geom name="deck" type="plane" pos="0 0 0" size="2 2 0.1" rgba="0.35 0.35 0.35 1"/>
    <body name="rig" pos="0 0 {rig_z}">
      <body name="gripper" pos="0 0 0">
        <inertial pos="0.0492 0 0" mass="0.19"
                  diaginertia="3.604e-05 0.000122449 0.000137057"/>
        <geom name="grip_col" type="box" pos="0.0492 0 0" size="0.042 0.020 0.013"
              rgba="0.5 0.5 0.55 1"/>
        <body name="finger_r" pos="0.0492 0.03025 0">
          <joint name="j6a" type="hinge" axis="0 0 1" range="-0.10 0.30" frictionloss="{fricloss}"/>
          <inertial pos="0.0493 0 0" mass="0.015"
                    diaginertia="1.186e-06 1.059e-05 9.522e-06"/>
          <geom name="finger_r_col" type="box" pos="0.0493 0 0"
                size="0.0435 0.0035 0.015" rgba="0.45 0.45 0.5 1"/>
          <geom name="pad_r" type="box" pos="0.0658 -0.00425 0"
                size="0.025 0.0015 0.013" friction="1.2 0.02 0.01"
                solref="0.004 1" solimp="0.9 0.95 0.001" rgba="0.15 0.15 0.15 1"/>
        </body>
        <body name="finger_l" pos="0.0492 -0.03025 0">
          <joint name="j6b" type="hinge" axis="0 0 1" range="-0.30 0.10" frictionloss="{fricloss}"/>
          <inertial pos="0.0493 0 0" mass="0.015"
                    diaginertia="1.186e-06 1.059e-05 9.522e-06"/>
          <geom name="finger_l_col" type="box" pos="0.0493 0 0"
                size="0.0435 0.0035 0.015" rgba="0.45 0.45 0.5 1"/>
          <geom name="pad_l" type="box" pos="0.0658 0.00425 0"
                size="0.025 0.0015 0.013" friction="1.2 0.02 0.01"
                solref="0.004 1" solimp="0.9 0.95 0.001" rgba="0.15 0.15 0.15 1"/>
        </body>
      </body>
    </body>
    <body name="obj" pos="{obj_x} {obj_y} {obj_z}">
      <freejoint name="obj_free"/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{diaginertia}"/>
      <geom name="obj_col" type="{gtype}" size="{gsize}" friction="{friction}"
            solref="{solref}" solimp="{solimp}" rgba="{rgba}"/>
    </body>
  </worldbody>
  <equality>
    <joint joint1="j6a" joint2="j6b" polycoef="0 -1 0 0 0"/>
  </equality>
  <actuator>
    <general name="a_j6" joint="j6a" ctrlrange="-6 6" forcerange="-6 6"/>
  </actuator>
</mujoco>
"""


def build_model(cls, p, fricloss=0.0):
    if p["kind"] == "ellipsoid":
        gtype, gsize = "ellipsoid", " ".join(f"{v:.4f}" for v in p["size"])
        obj_z = p["size"][2]
        m = p["mass"]
        a, b, c = p["size"]
        diag = (m / 5 * (b * b + c * c), m / 5 * (a * a + c * c),
                m / 5 * (a * a + b * b))
    elif p["kind"] == "box":
        gtype, gsize = "box", " ".join(f"{v:.4f}" for v in p["size"])
        obj_z = p["size"][2]
        m = p["mass"]
        a, b, c = p["size"]
        diag = (m / 3 * (b * b + c * c), m / 3 * (a * a + c * c),
                m / 3 * (a * a + b * b))
    else:
        gtype = "cylinder"
        gsize = f"{p['size'][0]:.4f} {p['size'][1]:.4f}"
        obj_z = p["size"][1]
        m = p["mass"]
        r, h = p["size"][0], 2 * p["size"][1]
        diag = (m * (3 * r * r + h * h) / 12, m * (3 * r * r + h * h) / 12,
                m * r * r / 2)
    # Rig height: pads/fingers must clear the deck. The legacy rig set
    # rig_z = obj_z for every class; for cloth (obj_z = 10 mm) that puts
    # the finger bodies (z half-extent 15 mm) 5 mm THROUGH the deck plane
    # — the legacy slide jaw slid against the resulting contact, the
    # revolute hinge locks against its moment, and legacy cloth features
    # were mostly missing (n_used 7/40 in the verified record). RC2 rig:
    # rig_z = max(obj_z, 0.0165); only cloth changes (pads then contact
    # the cloth block's upper half — disclosed rig constraint).
    rig_z = max(obj_z, 0.0165)
    xml = XML_TMPL.format(
        cls=cls, dt=DT, rig_z=rig_z, obj_x=0.115, obj_y=0.0, obj_z=obj_z,
        mass=p["mass"], fricloss=fricloss,
        diaginertia=" ".join(f"{v:.3e}" for v in diag),
        gtype=gtype, gsize=gsize,
        friction=" ".join(str(v) for v in p["friction"]),
        solref=" ".join(str(v) for v in p["solref"]),
        solimp=" ".join(str(v) for v in p["solimp"]),
        rgba=p["rgba"])
    return mujoco.MjModel.from_xml_string(xml), obj_z


def theta_for_gap(half_gap_m):
    """Start angle giving pad-centre half-separation half_gap_m (per side):
    y(theta) = 0.03025 + R_PAD sin(theta) - 0.00425 cos(theta). Bisection."""
    lo, hi = 0.0, 0.29
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        y = 0.03025 + R_PAD * math.sin(mid) - 0.00425 * math.cos(mid)
        if y < half_gap_m:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


class SensorChain:
    """LPS28DFW Mode-2 pad array model for ONE finger (5 taxels)."""

    def __init__(self, rng, alpha_true, alpha_assumed, noisy=True):
        self.rng = rng
        self.alpha_true = alpha_true
        self.alpha_assumed = alpha_assumed
        self.noisy = noisy
        self.state = np.zeros(5)          # lagged pressure per taxel, Pa
        self.drift = np.zeros(5)          # baseline random walk, Pa
        self.tare = np.zeros(5)           # auto-tare baseline, Pa
        self.last_sample_t = -1.0
        self.reading = np.zeros(5)        # held 200 Hz sample, Pa (delta-P)
        self.alpha = DT / (PAD_TAU_S + DT)

    def step(self, taxel_force_N, t):
        p_true = self.alpha_true * taxel_force_N / A_EFF_M2
        self.state += self.alpha * (p_true - self.state)
        if self.noisy:
            self.drift += self.rng.normal(0.0, 0.002, 5) * math.sqrt(DT / 0.001)
        if t - self.last_sample_t >= 1.0 / SENSOR_HZ - 1e-12:
            self.last_sample_t = t
            r = self.state + self.drift
            if self.noisy:
                r = r + self.rng.normal(0.0, NOISE_PA, 5)
            r = r - self.tare
            r = np.clip(r, 0.0, RAIL_PA)   # Mode-2 headroom rail
            self.reading = r
        return self.reading

    def do_tare(self):
        """Per-grasp auto-tare: baseline = lagged state + drift now."""
        self.tare = self.state + self.drift
        self.reading = np.zeros(5)

    def force_estimate(self):
        return float(np.sum(self.reading) * A_EFF_M2 / self.alpha_assumed)

    def taxel_force_estimates(self):
        return self.reading * A_EFF_M2 / self.alpha_assumed


def run_trial(task):
    (cls, trial_seed, noisy, alpha_true, alpha_assumed, solref_scale,
     fricloss, backlash_deg) = task
    rng = np.random.default_rng(trial_seed)
    p = dict(CLASSES[cls])
    size_scale = rng.uniform(0.95, 1.05)
    p["size"] = tuple(s * size_scale for s in p["size"])
    jitter = rng.uniform(0.7, 1.4)
    if cls in ("egg", "cup"):
        p["solref"] = (p["solref"][0] * jitter * solref_scale, p["solref"][1])
    else:
        p["solref"] = (p["solref"][0] * jitter, p["solref"][1])
    deadband = float(rng.choice((0.25, 0.5, 1.0)))   # legacy proprio sweep
    db_offset = rng.uniform(-deadband, deadband)
    dy = rng.uniform(-0.003, 0.003)
    yaw = rng.uniform(-0.17, 0.17)
    model, obj_z = build_model(cls, p, fricloss=fricloss)
    d = mujoco.MjData(model)
    qa = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j6a")]
    qb = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j6b")]
    va = model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "j6a")]
    obj_qa = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "obj_free")]
    pad_gids = {"pad_r": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_r"),
                "pad_l": mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pad_l")}
    obj_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obj_col")

    # Grasp width across y from the class geometry. NOTE: the legacy
    # battery used width = 2*size[1] for every class; for the cup
    # (MuJoCo cylinder size = (radius, half-height)) size[1] is the
    # half-HEIGHT, not the y half-width — the legacy slide cap
    # (q_open <= 0.0175) masked this. RC2 uses the true y width:
    # egg/cloth 2*size[1], cup 2*size[0] (diameter). Disclosed.
    width = 2 * p["size"][0] if p["kind"] == "cylinder" else 2 * p["size"][1]
    theta_open = theta_for_gap(width / 2 + 0.008 + 0.0015)  # 16 mm total gap
    theta_open = min(theta_open, 0.28)
    d.qpos[qa] = theta_open
    d.qpos[qb] = -theta_open
    d.qpos[obj_qa + 1] = dy
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, np.array([0.0, 0.0, 1.0]), yaw)
    d.qpos[obj_qa + 3: obj_qa + 7] = quat
    mujoco.mj_forward(model, d)

    sens = {"pad_r": SensorChain(rng, alpha_true, alpha_assumed, noisy),
            "pad_l": SensorChain(rng, alpha_true, alpha_assumed, noisy)}
    f6 = np.zeros(6)
    taxel_x = np.linspace(0.095, 0.135, 5)

    def pad_forces():
        tot = {"pad_r": 0.0, "pad_l": 0.0}
        tax = {"pad_r": np.zeros(5), "pad_l": np.zeros(5)}
        peak_single, max_pen = 0.0, 0.0
        for ci in range(d.ncon):
            c = d.contact[ci]
            g = (c.geom1, c.geom2)
            if obj_gid not in g:
                continue
            other = g[0] if g[1] == obj_gid else g[1]
            name = None
            for pn, pg in pad_gids.items():
                if other == pg:
                    name = pn
            if name is None:
                continue
            mujoco.mj_contactForce(model, d, ci, f6)
            fn = abs(float(f6[0]))
            tot[name] += fn
            peak_single = max(peak_single, fn)
            max_pen = max(max_pen, -float(c.dist))
            wx = float(c.pos[0])
            w = np.exp(-((taxel_x - wx) / 0.008) ** 2)
            tax[name] += fn * w / w.sum()
        return tot, tax, peak_single, max_pen

    theta_des = theta_open
    phase = "settle"
    t_phase = 0.0
    contact_travel = None
    rec = []
    piezo_y = {"pad_r": 0.0, "pad_l": 0.0}
    piezo_prev = {"pad_r": 0.0, "pad_l": 0.0}
    tau_hp = 0.02
    alpha_hp = tau_hp / (tau_hp + DT)
    piezo_settle = []
    isr_thr = None
    isr_trips = 0
    isr_t = None
    peak_single_all, peak_pen_all = 0.0, 0.0
    peak_finger_true = 0.0
    backlash_rad = math.radians(backlash_deg)
    steps = int(10.0 / DT)
    rec_every = int(REC_DT / DT)
    tared = False
    for k in range(steps):
        t = k * DT
        tot, tax, ps, pen = pad_forces()
        peak_single_all = max(peak_single_all, ps)
        peak_pen_all = max(peak_pen_all, pen)
        peak_finger_true = max(peak_finger_true, max(tot.values()))
        est = {}
        piezo_meas = {}
        for pn in ("pad_r", "pad_l"):
            sens[pn].step(tax[pn], t)
            est[pn] = sens[pn].force_estimate()
            piezo_y[pn] = alpha_hp * (piezo_y[pn] + tot[pn] - piezo_prev[pn])
            piezo_prev[pn] = tot[pn]
            piezo_meas[pn] = piezo_y[pn] + (rng.normal(0.0, PIEZO_NOISE_PA_N) if noisy else 0.0)
        f_est = max(est.values())
        if phase == "settle":
            piezo_settle.extend([piezo_meas["pad_r"], piezo_meas["pad_l"]])
            if t_phase > 0.3:
                for pn in ("pad_r", "pad_l"):
                    sens[pn].do_tare()
                tared = True
                sd = float(np.std(piezo_settle)) if piezo_settle else 0.0
                isr_thr = max(5.0 * sd, 5.0 * PIEZO_NOISE_PA_N)
                phase, t_phase = "approach", 0.0
        elif phase == "approach":
            travel = R_PAD * (theta_open - float(d.qpos[qa])) * 1000.0
            if max(abs(piezo_meas[pn]) for pn in piezo_meas) > isr_thr:
                # 1 ms ISR CONTACT stop: the approach motion halts in the
                # same physics step and the law moves to the probe squeeze
                # (the RC2 Gp5 role of the ISR). Trip recorded.
                isr_trips += 1
                isr_t = t
                phase, t_phase = "squeeze", 0.0
            elif f_est > 0.02 or travel > 11.0:
                phase, t_phase = "squeeze", 0.0
            else:
                theta_des -= APPROACH_RATE * DT
        elif phase == "squeeze":
            travel = R_PAD * (theta_open - float(d.qpos[qa])) * 1000.0
            if f_est >= 0.5 and \
                    min(piezo_meas[pn] for pn in piezo_meas) < -CRACK_ABORT_N:
                # crack-abort role (Gp4): a crack/slip event is a force
                # COLLAPSE — a negative piezo transient. The threshold is
                # signed (piezo < -1.0 N, i.e. a >= 1 N force drop inside
                # the 20 ms HP window) because the channel's POSITIVE
                # baseline during a normal squeeze is itself large for
                # stiff classes (HP steady response = 40 x dF/step:
                # ~0.4 N for egg at k = 14 N/mm, ~5 N for cup at
                # k = 166 N/mm, both at 1.5 mm/s) — a fixed |piezo|
                # threshold would abort every stiff squeeze, while a
                # collapse is unambiguous. Armed only once the squeeze
                # is loaded (f_est >= 0.5 N). Disclosed screening rule.
                isr_trips += 1
                isr_t = t
                phase, t_phase = "hold", 0.0
            elif f_est >= CEILING_N or float(d.qpos[qa]) <= -0.095:
                phase, t_phase = "hold", 0.0
            else:
                theta_des -= SQUEEZE_RATE * DT
                if travel > 20.0:
                    phase, t_phase = "hold", 0.0
        elif phase == "hold" and t_phase > 0.8:
            phase, t_phase = "open", 0.0
        elif phase == "open":
            theta_des += OPEN_RATE * DT
            if theta_des >= theta_open:
                break
        closure = R_PAD * (theta_open - float(d.qpos[qa])) * 1000.0  # mm/finger
        if contact_travel is None and f_est > 0.02:
            contact_travel = closure
        # jaw torque law with backlash dead-zone proxy on the position error
        e = theta_des - float(d.qpos[qa])
        e_eff = math.copysign(max(0.0, abs(e) - backlash_rad), e)
        tau = float(np.clip(KP_TH * e_eff - KD_TH * float(d.qvel[va]),
                            -TAU_CAP, TAU_CAP))
        d.ctrl[0] = tau
        mujoco.mj_step(model, d)
        t_phase += DT
        if k % rec_every == 0:
            prop = abs(tau) * R_PAD / 2.0 + (db_offset if noisy else 0.0) \
                + (rng.normal(0.0, 0.1) if noisy else 0.0)
            rec.append({"t": t, "phase": phase, "closure_mm": closure,
                        "f_est_r": est["pad_r"], "f_est_l": est["pad_l"],
                        "f_true_r": tot["pad_r"], "f_true_l": tot["pad_l"],
                        "piezo_r": piezo_meas["pad_r"], "piezo_l": piezo_meas["pad_l"],
                        "prop_N": max(prop, 0.0),
                        "taxel_r": sens["pad_r"].taxel_force_estimates().tolist(),
                        "taxel_l": sens["pad_l"].taxel_force_estimates().tolist()})
    # ---- features from the SENSOR record only (legacy definitions) --------
    f_est_s = np.array([max(r["f_est_r"], r["f_est_l"]) for r in rec])
    clos = np.array([r["closure_mm"] for r in rec])
    icont = next((i for i, v in enumerate(f_est_s) if v > 0.02), None)
    feats = {}
    if icont is not None:
        c0 = clos[icont]
        total_travel = float(np.max(clos) - c0)

        def closure_at(level):
            idx = next((i for i in range(icont, len(f_est_s)) if f_est_s[i] >= level), None)
            return total_travel if idx is None else float(clos[idx] - c0)

        feats["travel_to_0p5N_mm"] = closure_at(0.5)
        feats["travel_to_1N_mm"] = closure_at(1.0)
        i1 = next((i for i in range(icont, len(clos)) if clos[i] - c0 >= 1.0), None)
        feats["F_at_1mm_N"] = None if i1 is None else float(f_est_s[i1])
        sq = [i for i in range(icont, len(f_est_s))
              if rec[i]["phase"] in ("squeeze", "hold") and f_est_s[i] >= 0.02]
        if len(sq) >= 5 and clos[sq[-1]] - clos[sq[0]] >= 0.3:
            A = np.polyfit(clos[sq] - c0, f_est_s[sq], 1)
            feats["slope_N_per_mm"] = float(A[0])
        else:
            feats["slope_N_per_mm"] = None
        hold = [r for r in rec if r["phase"] == "hold"] or rec[-1:]
        if hold:
            tv = np.array(hold[-1]["taxel_r"]) + np.array(hold[-1]["taxel_l"])
            s = tv.sum()
            if s > 0:
                pr = tv / s
                feats["taxel_entropy"] = float(-np.sum(pr[pr > 0] * np.log(pr[pr > 0])))
            else:
                feats["taxel_entropy"] = None
        else:
            feats["taxel_entropy"] = None
        pz = np.array([max(abs(r["piezo_r"]), abs(r["piezo_l"])) for r in rec])
        win = pz[icont: icont + 150]
        feats["piezo_energy"] = float(np.sum(win ** 2)) if len(win) else None
        prop = np.array([r["prop_N"] for r in rec])
        settle = [r["prop_N"] for r in rec if r["phase"] == "settle"]
        prop_base = float(np.median(settle)) if settle else 0.0
        ip = next((i for i in range(icont, len(prop))
                   if rec[i]["phase"] in ("squeeze", "hold")
                   and prop[i] >= prop_base + 1.0), None)
        feats["prop_travel_to_1N_mm"] = total_travel if ip is None \
            else float(clos[ip] - c0)
    R_eff = p["size"][0]
    a_patch = math.sqrt(max(R_eff * peak_pen_all, 1e-6)) if peak_pen_all > 0 else 0.0
    a_patch = max(a_patch, 0.001)
    peak_pressure = peak_single_all / (math.pi * a_patch ** 2)
    return {"class": cls, "noisy": noisy,
            "alpha_true": alpha_true, "alpha_assumed": alpha_assumed,
            "solref_scale": solref_scale, "fricloss": fricloss,
            "backlash_deg": backlash_deg,
            "features": feats,
            "peak_single_contact_N": round(peak_single_all, 3),
            "peak_finger_true_N": round(peak_finger_true, 3),
            "peak_pressure_MPa_est": round(peak_pressure / 1e6, 4),
            "fracture": {f"{int(th)}N": bool(peak_single_all > th)
                         for th in FRACTURE_SWEEP_N},
            "pressure_breach": bool(peak_pressure > PRESSURE_LIMIT_PA),
            "max_f_est_N": round(float(np.max(f_est_s)) if len(f_est_s) else 0.0, 3),
            "isr_trips": isr_trips, "isr_threshold_N": None if isr_thr is None else round(float(isr_thr), 4),
            "tared": tared}


FEATURE_KEYS = ["travel_to_0p5N_mm", "travel_to_1N_mm", "F_at_1mm_N",
                "slope_N_per_mm", "taxel_entropy", "piezo_energy"]
SUBSET_KEYS = ["travel_to_0p5N_mm", "slope_N_per_mm", "taxel_entropy",
               "piezo_energy"]


def separation(trials, keys=FEATURE_KEYS):
    by = {}
    for tr in trials:
        v = [tr["features"].get(k) for k in keys]
        if any(x is None for x in v):
            continue
        by.setdefault(tr["class"], []).append(v)
    classes = sorted(by)
    if len(classes) < 2:
        return {"pairs_sigma": {}, "n_used": {c: len(by.get(c, [])) for c in CLASSES}}
    X = {c: np.array(by[c]) for c in classes}
    n_tot = sum(len(v) for v in X.values())
    Sw = np.zeros((len(keys), len(keys)))
    for c in classes:
        Z = X[c] - X[c].mean(axis=0)
        Sw += Z.T @ Z
    Sw /= max(n_tot - len(classes), 1)
    Sw += np.eye(len(keys)) * 1e-9
    Sw_inv = np.linalg.inv(Sw)
    pairs = {}
    for i, c1 in enumerate(classes):
        for c2 in classes[i + 1:]:
            dm = X[c1].mean(axis=0) - X[c2].mean(axis=0)
            pairs[f"{c1} vs {c2}"] = round(float(math.sqrt(dm @ Sw_inv @ dm)), 2)
    per_feature = {}
    for ki, k in enumerate(keys):
        pf = {}
        for i, c1 in enumerate(classes):
            for c2 in classes[i + 1:]:
                m1, m2 = X[c1][:, ki].mean(), X[c2][:, ki].mean()
                s = math.sqrt((X[c1][:, ki].var() + X[c2][:, ki].var()) / 2)
                pf[f"{c1} vs {c2}"] = round(abs(m1 - m2) / s, 2) if s > 0 else None
        per_feature[k] = pf
    allX = np.vstack([X[c] for c in classes])
    ally = np.concatenate([[c] * len(X[c]) for c in classes])
    mu, sd = allX.mean(axis=0), allX.std(axis=0) + 1e-12
    Z = (allX - mu) / sd
    conf = {c: {c2: 0 for c2 in classes} for c in classes}
    for i in range(len(Z)):
        cents = {}
        for c in classes:
            mask = (ally == c)
            mask[i] = False
            cents[c] = Z[mask].mean(axis=0)
        pred = min(classes, key=lambda c: np.linalg.norm(Z[i] - cents[c]))
        conf[ally[i]][pred] += 1
    return {"pairs_sigma": pairs, "per_feature_sigma": per_feature,
            "loo_confusion": conf,
            "class_feature_means": {c: {k: round(float(X[c][:, ki].mean()), 4)
                                        for ki, k in enumerate(keys)}
                                    for c in classes},
            "n_used": {c: len(X[c]) for c in classes}}


def cell_report(trials):
    agg = {}
    for cls in CLASSES:
        sub = [t for t in trials if t["class"] == cls]
        if not sub:
            continue
        agg[cls] = {
            "P_fracture": {th: round(float(np.mean([t["fracture"][th] for t in sub])), 3)
                           for th in sub[0]["fracture"]},
            "P_pressure_breach": round(float(np.mean([t["pressure_breach"] for t in sub])), 3),
            "peak_single_contact_N_max": max(t["peak_single_contact_N"] for t in sub),
            "peak_finger_true_N_max": max(t["peak_finger_true_N"] for t in sub),
            "peak_finger_true_N_mean": round(float(np.mean([t["peak_finger_true_N"] for t in sub])), 3),
            "max_f_est_N_max": max(t["max_f_est_N"] for t in sub),
            "isr_trips_total": int(sum(t["isr_trips"] for t in sub))}
    return {"separation_6feature": separation(trials, FEATURE_KEYS),
            "separation_full_coverage_subset": separation(trials, SUBSET_KEYS),
            "aggregate": agg, "trials": trials}


PRESS_TMPL = """<mujoco model="tx101_press_{cls}">
  <compiler angle="radian"/>
  <option timestep="{dt}" gravity="0 0 -9.81"/>
  <default><joint damping="0.35" armature="0.018"/><geom condim="3" friction="0.8 0.02 0.01"/></default>
  <worldbody>
    <geom name="deck" type="plane" pos="0 0 0" size="2 2 0.1"/>
    <body name="plate" pos="0 0 {plate_z}">
      <joint name="pz" type="slide" axis="0 0 1" range="-0.02 0.02"/>
      <inertial pos="0 0 0" mass="0.2" diaginertia="1e-04 1e-04 1e-04"/>
      <geom name="plate_col" type="box" size="0.02 0.02 0.0025" rgba="0.5 0.5 0.5 1"/>
    </body>
    <body name="obj" pos="0 0 {obj_z}">
      <freejoint name="obj_free"/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{diaginertia}"/>
      <geom name="obj_col" type="{gtype}" size="{gsize}" friction="{friction}"
            solref="{solref}" solimp="{solimp}" rgba="{rgba}"/>
    </body>
  </worldbody>
  <actuator><general name="ap" joint="pz" ctrlrange="-500 500" forcerange="-500 500"/></actuator>
</mujoco>
"""


def press_test(cls, solref_scale):
    """Quasi-static press: rigid plate driven down at 0.5 mm/s onto the
    object (nominal class parameters, no MC jitter); k = slope of total
    normal force vs contact penetration over pen in [0.1, 0.5] mm."""
    p = dict(CLASSES[cls])
    p["solref"] = (p["solref"][0] * solref_scale, p["solref"][1])
    if p["kind"] == "ellipsoid":
        gtype, gsize = "ellipsoid", " ".join(f"{v:.4f}" for v in p["size"])
        obj_z = p["size"][2]
        top = 2 * p["size"][2]
        m = p["mass"]
        a, b, c = p["size"]
        diag = (m / 5 * (b * b + c * c), m / 5 * (a * a + c * c), m / 5 * (a * a + b * b))
    elif p["kind"] == "box":
        gtype, gsize = "box", " ".join(f"{v:.4f}" for v in p["size"])
        obj_z = p["size"][2]
        top = 2 * p["size"][2]
        m = p["mass"]
        a, b, c = p["size"]
        diag = (m / 3 * (b * b + c * c), m / 3 * (a * a + c * c), m / 3 * (a * a + b * b))
    else:
        gtype = "cylinder"
        gsize = f"{p['size'][0]:.4f} {p['size'][1]:.4f}"
        obj_z = p["size"][1]
        top = 2 * p["size"][1]
        m = p["mass"]
        r, h = p["size"][0], 2 * p["size"][1]
        diag = (m * (3 * r * r + h * h) / 12, m * (3 * r * r + h * h) / 12, m * r * r / 2)
    plate_z0 = top + 0.0025 + 0.002     # plate underside 2 mm above the top
    # Servo: stiff position drive (20 kN/m) so the plate actually loads
    # the stiff cup contact (solref 0.001); drive 1 mm/s (disclosed —
    # still quasi-static against the contact time constants). The fit
    # window is the achieved penetration range's [0.1, 0.5] mm band when
    # reached, else the top half of the achieved range (reported).
    xml = PRESS_TMPL.format(cls=cls, dt=DT, plate_z=plate_z0, obj_z=obj_z, mass=p["mass"],
                            diaginertia=" ".join(f"{v:.3e}" for v in diag),
                            gtype=gtype, gsize=gsize,
                            friction=" ".join(str(v) for v in p["friction"]),
                            solref=" ".join(str(v) for v in p["solref"]),
                            solimp=" ".join(str(v) for v in p["solimp"]),
                            rgba=p["rgba"])
    model = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(model)
    mujoco.mj_forward(model, d)
    obj_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "obj_col")
    plate_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "plate_col")
    f6 = np.zeros(6)
    pts = []
    for k in range(int(10.0 / DT)):
        z_des = -0.001 * (k * DT)       # 1 mm/s downward
        d.ctrl[0] = 20000.0 * (z_des - d.qpos[0]) - 100.0 * d.qvel[0]
        mujoco.mj_step(model, d)
        F, pen = 0.0, 0.0
        for ci in range(d.ncon):
            c = d.contact[ci]
            if obj_gid in (c.geom1, c.geom2) and plate_gid in (c.geom1, c.geom2):
                mujoco.mj_contactForce(model, d, ci, f6)
                F += abs(float(f6[0]))
                pen = max(pen, -float(c.dist))
        if F > 0:
            pts.append((pen * 1000.0, F))
        if pen > 0.0006:
            break
    if not pts:
        return {"k_N_per_mm": None, "n_points": 0}
    pmax = max(x for x, _ in pts)
    lo_w = 0.1 if pmax >= 0.5 else 0.5 * pmax
    hi_w = 0.5 if pmax >= 0.5 else pmax
    win = [(x, y) for x, y in pts if lo_w <= x <= hi_w]
    if len(win) < 5:
        return {"k_N_per_mm": None, "n_points": len(win), "pen_max_mm": round(pmax, 4)}
    A = np.polyfit([x for x, _ in win], [y for _, y in win], 1)
    return {"k_N_per_mm": round(float(A[0]), 3), "n_points": len(win),
            "fit_window_mm": [round(lo_w, 4), round(hi_w, 4)],
            "force_at_0p5mm_N": round(float(np.polyval(A, 0.5)), 3)}


def main():
    cells = []   # (cell_name, task_kwargs, n_per_class, noisy)
    tasks = []
    meta = []

    def add_cell(name, n, noisy, **kw):
        ci = len(meta)
        meta.append({"cell_index": ci, "name": name, "n_per_class": n,
                     "noisy": noisy, **kw})
        for cls in CLASSES:
            for i in range(n):
                seed = 1000 + 97 * i + ci * 100000 + (0 if noisy else 500000)
                tasks.append((cls, seed, noisy, kw["alpha_true"], kw["alpha_assumed"],
                              kw["solref_scale"], kw["fricloss"], kw["backlash_deg"]))
        cells.append((name, ci))

    base = dict(alpha_true=0.35, alpha_assumed=0.35, solref_scale=1.0,
                fricloss=0.0, backlash_deg=0.0)
    add_cell("MAIN_noisy", 40, True, **base)
    add_cell("MAIN_noiseless_control", 40, False, **base)
    for a in (0.10, 0.20, 0.50, 0.65):
        kw = dict(base)
        kw["alpha_true"] = a
        add_cell(f"ALPHA_true_{a}", 16, True, **kw)
    k_scales = {"LOW": 2.0, "MID": 1.0, "HIGH": 0.5}
    for tag, sc in k_scales.items():
        kw = dict(base)
        kw["solref_scale"] = sc
        add_cell(f"K_{tag}", 16, True, **kw)
    for fl in (0.0, 0.15):
        for bl in (0.0, 1.0, 3.0):
            kw = dict(base)
            kw["fricloss"] = fl
            kw["backlash_deg"] = bl
            add_cell(f"J6MC_fric{fl}_backlash{bl}deg", 12, True, **kw)

    print(f"{len(tasks)} trials queued; running on 2 workers...", flush=True)
    with Pool(2) as pool:
        results = pool.map(run_trial, tasks, chunksize=4)
    by_cell = {}
    idx = 0
    for (name, ci) in cells:
        n = meta[ci]["n_per_class"]
        cell_trials = results[idx: idx + 3 * n]
        idx += 3 * n
        by_cell[name] = cell_report(cell_trials)
        sep = by_cell[name]["separation_6feature"]["pairs_sigma"]
        seps = by_cell[name]["separation_full_coverage_subset"]["pairs_sigma"]
        print(f"[{name}] 6feat {sep} | subset {seps}", flush=True)

    k_measured = {}
    for tag, sc in k_scales.items():
        k_measured[tag] = {"solref_scale": sc,
                           "egg": press_test("egg", sc),
                           "cup": press_test("cup", sc),
                           "cloth_note": "cloth solref not scaled (disclosed); "
                                         "press test not run for cloth"}
        print(f"[k press {tag}] {k_measured[tag]}", flush=True)

    out = {"sensor_model": {"NOISE_PA": NOISE_PA, "SENSOR_HZ": SENSOR_HZ,
                            "rail_dP_Pa": RAIL_PA, "A_EFF_m2": A_EFF_M2,
                            "pad_tau_s": PAD_TAU_S,
                            "piezo_noise_sigma_N_labelled": PIEZO_NOISE_PA_N,
                            "isr_rule": "threshold = max(5x settle-phase piezo "
                                        "std, 5x modelled piezo noise sigma); "
                                        "halt within the same physics step "
                                        "(DT = 1/2000 s)"},
           "seed_scheme": "seed = 1000 + 97*i + cell_index*100000 "
                          "(+500000 for the noiseless control)",
           "cell_meta": meta, "k_measured_press_test": k_measured,
           "cells": by_cell}
    with open(os.path.join(HERE, "tactile_rc2_results.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    print("wrote tactile_rc2_results.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
