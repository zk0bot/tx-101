#!/usr/bin/env python3
"""TX-101 RC2 — Step 1: RC2 model generator.

Programmatically transforms ../mujoco_assembly/assembly_model.xml into the
RC2-parameterized variants. Switchable changes (../DESIGN.md / brief):

  (a) REVOLUTE JAW (Option 1, RC2 Gp1) replacing the slide fingers:
      finger pivot bodies at gripper-local (0.0492, +/-0.03025, 0); hinge
      joints j6a/j6b, axis (0 0 1), range [-0.10, +0.30] rad; finger
      inertial mass 0.015 at pivot-local (0.0493, 0, 0) with the slide
      model's diaginertia; finger_r_col box at pivot-local (0.0493, 0, 0)
      size (0.0435, 0.0035, 0.015); pads at pivot-local (0.0658, -/+0.00425,
      0) size (0.025, 0.0015, 0.013) with the slide pads' friction (as
      calibrated in Step 2) / solref / solimp. Equality j6b = -j6a kept.
      j6a actuator ctrlrange/forcerange set to +/-6 N m.
      Pad geometry identity at theta = 0 (verified numerically on load):
      pivot (0.0492, +/-0.03025) + pad local (0.0658, -/+0.00425)
      = (0.115, +/-0.026) = the slide model's pad centres at q = 0
      (finger body at (0, +/-0.03025) + pad local (0.115, -/+0.00425)).
      r_pad = 0.0658 m for control conversions.
  (b) ARMATURE per branch on j1/j2/j3: A 0.018, B 0.0529, C 0.2205 kg m^2
      (= 0.018 x (N/50.4)^2; j1 scales identically since N_J1 = 3.0*N_plan
      scales with the same N_plan). j4/j5 keep the default 0.018.
  (c) FRICTION: pad/crate/deck sliding coefficients set to the Step-2
      calibrated shared value v (mu_calibration.json); torsional/rolling
      components stay at the model's 0.02/0.01.
  (d) FRONT CAMERA variants: level (as modelled) and 12 deg down-tilt.
      The tilt rotates the camera frame about its local x-axis in the
      pitch-down sense: level xyaxes "0 1 0  0 0 1" (x-axis = world +y,
      z-axis = world +z, looking down -z of the camera frame = world -x).
      Rotating the frame by -12 deg about its local x-axis (right-hand
      rule about +y world) pitches the view direction from world -x
      toward -z... verified empirically in Step 4: the tilted variant
      must move the front crate-centre vertical angle from -30.6 deg
      toward -18.6 deg (= -30.6 + 12). The generator computes the rotated
      xyaxes directly with a rotation matrix and the Step-4 check is the
      authority on the sign.

Emits one XML per (branch x mu x camera) combination:
  model_{A|B|C}_mu{1p2|0p5}_{level|tilt12}.xml
plus a pad-geometry verification report (pad_verification.json).
Everything else in the XML is carried over unchanged from the source.
"""
import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "mujoco_assembly", "assembly_model.xml")
MU_JSON = os.path.join(HERE, "mu_calibration.json")

BRANCHES = {"A": 0.018, "B": 0.0529, "C": 0.2205}   # armature j1/j2/j3
R_PAD = 0.0658
SLIDE_DIAG = "1.186e-06 1.059e-05 9.522e-06"        # slide finger diaginertia


def fmt(v):
    return f"{v:.6g}"


def transform(mu_v, armature, tilt_deg, model_name):
    tree = ET.parse(SRC)
    root = tree.getroot()
    root.set("model", model_name)
    wb = root.find("worldbody")

    def body(name):
        for b in wb.iter("body"):
            if b.get("name") == name:
                return b
        raise KeyError(name)

    # (b) armature on j1/j2/j3 (overrides the <default> 0.018 for those
    # joints only; j4/j5 and j6 keep the default)
    for jn in ("j1", "j2", "j3"):
        for j in wb.iter("joint"):
            if j.get("name") == jn:
                j.set("armature", fmt(armature))

    # (a) revolute fingers
    for side, sgn in (("finger_r", +1.0), ("finger_l", -1.0)):
        fb = body(side)
        fb.set("pos", f"0.0492 {fmt(sgn * 0.03025)} 0")
        jn = "j6a" if side == "finger_r" else "j6b"
        for j in fb.iter("joint"):
            if j.get("name") == jn:
                j.set("type", "hinge")
                j.set("axis", "0 0 1")
                # j6a range per brief [-0.10, +0.30]; j6b is slaved by
                # j6b = -j6a, so its range is the mirror [-0.30, +0.10]
                j.set("range", "-0.10 0.30" if jn == "j6a" else "-0.30 0.10")
        for iner in fb.iter("inertial"):
            iner.set("pos", "0.0493 0 0")
            iner.set("mass", "0.015")
            iner.set("diaginertia", SLIDE_DIAG)
        for g in fb.iter("geom"):
            if g.get("name") in ("finger_r_col", "finger_l_col"):
                g.set("pos", "0.0493 0 0")
                g.set("size", "0.0435 0.0035 0.015")
            if g.get("name") in ("pad_r", "pad_l"):
                g.set("pos", f"0.0658 {fmt(-sgn * 0.00425)} 0")
                g.set("size", "0.025 0.0015 0.013")
                g.set("friction", f"{fmt(mu_v)} 0.02 0.01")
                # solref/solimp unchanged from the slide pads

    # (c) crate + deck friction
    for g in wb.iter("geom"):
        if g.get("name") == "crate_col":
            g.set("friction", f"{fmt(mu_v)} 0.02 0.01")
        if g.get("name") == "deck":
            g.set("friction", f"{fmt(mu_v)} 0.02 0.01")

    # j6a actuator -> torque range +/-6 N m
    for a in root.iter("general"):
        if a.get("name") == "a_j6":
            a.set("ctrlrange", "-6 6")
            a.set("forcerange", "-6 6")

    # (d) front camera tilt: rotate the camera frame about its local
    # x-axis. Level frame: x_cam = (0,1,0), y_cam = (0,0,1) (xyaxes),
    # z_cam = x cross y = (1,0,0); view dir = -z_cam = (-1,0,0).
    # Pitch DOWN by tilt_deg means the view dir rotates from (-1,0,0)
    # toward (0,0,-1)... a rotation about x_cam=(0,1,0) by angle a maps
    # z_cam -> (cos a, 0, -sin a)?? Using R_y(a) on world vectors:
    # R_y(a) @ (1,0,0) = (cos a, 0, -sin a). With a = +12 deg the view
    # dir -z_cam becomes (-cos a, 0, +sin a) — that pitches UP. With
    # a = -12 deg: z_cam -> (cos a, 0, +sin|a|)... let the Step-4
    # empirical check decide; we implement rotation about the local
    # x-axis by -tilt (right-hand rule) applied to both xyaxes vectors
    # in the world frame, which is a rotation about the world axis
    # parallel to x_cam. Concretely rotate y_cam and z_cam in the
    # world y-z... x_cam is world +y, so the rotation is about world y:
    # R_y(a): (x,y,z) -> (x cos a + z sin a, y, -x sin a + z cos a).
    # y_cam=(0,0,1) -> (sin a, 0, cos a); z_cam=(1,0,0) -> (cos a, 0, -sin a)
    # view = -z_cam = (-cos a, 0, sin a): a>0 pitches the view UP.
    # So pitch DOWN by 12 deg uses a = -12 deg:
    # y_cam -> (-sin12, 0, cos12), z_cam -> (cos12, 0, sin12),
    # view -> (-cos12, 0, -sin12): pitched down by 12 deg. xyaxes only
    # needs x_cam (unchanged (0,1,0)) and y_cam.
    if tilt_deg:
        a = math.radians(-tilt_deg)
        y_cam = (math.sin(a), 0.0, math.cos(a))
        for cam in wb.iter("camera"):
            if cam.get("name") == "front_cam":
                cam.set("xyaxes", "0 1 0 " + " ".join(fmt(v) for v in y_cam))
    return tree


def main():
    with open(MU_JSON) as fh:
        mu = json.load(fh)
    vmap = {"mu1p2": mu["variants"]["design_mu1p2"]["geom_sliding_coeff_v"],
            "mu0p5": mu["variants"]["dusty_mu0p5"]["geom_sliding_coeff_v"]}
    written = []
    for br, arm in BRANCHES.items():
        for mu_tag, v in vmap.items():
            for cam_tag, tilt in (("level", 0.0), ("tilt12", 12.0)):
                name = f"model_{br}_{mu_tag}_{cam_tag}"
                tree = transform(v, arm, tilt, f"tx101_rc2_{name}")
                out = os.path.join(HERE, name + ".xml")
                tree.write(out, xml_declaration=False)
                written.append(out)
    print("wrote", len(written), "model XMLs")

    # --- pad-geometry verification at theta = 0 (numeric, from the XML) --
    import mujoco
    rep = {}
    for tag, src in (("slide_reference", SRC),
                     ("rc2_A_mu1p2_level", os.path.join(HERE, "model_A_mu1p2_level.xml"))):
        m = mujoco.MjModel.from_xml_path(src)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        pads = {}
        for gn in ("pad_r", "pad_l"):
            gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, gn)
            bid = m.geom_bodyid[gid]
            # pad centre in the gripper body frame
            grip_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "gripper")
            Rg = d.body(grip_bid).xmat.reshape(3, 3)
            local = Rg.T @ (d.geom_xpos[gid] - d.body(grip_bid).xpos)
            pads[gn] = [round(float(x), 6) for x in local]
        rep[tag] = pads
    a, b = rep["slide_reference"], rep["rc2_A_mu1p2_level"]
    rep["max_abs_diff_m"] = max(abs(a[g][i] - b[g][i]) for g in a for i in range(3))
    rep["criterion"] = "RC2 pad centres at theta=0 equal slide pad centres at q=0"
    rep["pass"] = bool(rep["max_abs_diff_m"] < 1e-9)
    with open(os.path.join(HERE, "pad_verification.json"), "w") as fh:
        json.dump(rep, fh, indent=1)
    print(json.dumps(rep, indent=1))
    return 0 if rep["pass"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
