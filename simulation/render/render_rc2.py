#!/usr/bin/env python3
"""TX-101 RC2 — Step 8: corrected x-ray render, REWORKED per founder
feedback 2026-12-20 15:14 CT ("Cannot tell if the purple pink lines are
electric motor wires or belts. Please use more distinctive coloring and
overall render attributes.").

The first version drew belts as thin capsule tubes while the harness was
thick red/blue tubes — visually inverted, belts confusable with wiring.
This version gives every part class a DISTINCT colour AND geometry
treatment so the classes are unmistakable at a glance:

  * BELTS — wide flat ribbon bands (box-segment loops: flat straights +
    segmented arc bands wrapping the pulleys), width ~6x the thickness,
    matte dark rubber with a distinct tint per belt: J1 turret belt =
    burgundy, J2 belt 72T = burnt orange, J3 inner belt 36T = dark teal.
    Never lines/tubes.
  * WIRING HARNESS — the model's cab_* capsules recoloured to a reserved
    YELLOW family (used by nothing else) and thinned x0.55: thin bundled
    tubes, visibly cables, thinner than every belt band.
  * PULLEYS — light metallic discs with drawn teeth (72 teeth on the
    72T disc, 36 on the 36T; ~3 mm pitch count on schematic pulleys).
  * MOTORS — graphite finned cylinders (barrel + fin boxes), schematic
    placement.
  * STRUCTURE — semi-transparent steel-blue shells (x-ray).
  * DRIVER BOARD — green PCB slab with chip blocks, labelled
    DRV8873HPWPR.
  * IDLER — small white-metal pulley + near-black jackscrew/eccentric,
    labelled locked; NO spring idler anywhere (RC2 C-1).
  * LEGEND — a persistent on-frame legend (colour swatch -> part class)
    is composited onto EVERY video frame and both stills; the stills
    also keep leader-line labels.

Record-derived vs schematic: pulley pitch radii (34.38 / 17.19 mm) and
belt count/identity are record-derived (mechanical verification record D1); pulley
placement along the arm, belt widths, far/near pulley radii, tooth
detail, motor placement and the J1 pulley radius are SCHEMATIC pending
G6 CAD (see RENDER_NOTES.md).

Dynamics isolation: a separate render-only XML is generated from
model_A_mu1p2_level.xml; added geoms are visual-only (contype 0 /
conaffinity 0) and the file is used only to replay recorded frames
through mj_forward for rendering — never stepped.

Rework 2 (independent verifier FAIL, SIM_VERIFICATION.md §7, 2026-12-20):
  * target_zone sits directly under <worldbody>, NOT under a <body>, so
    the body-loop recolour never reached it and it stayed physics-model
    green. The recolour now also iterates worldbody-direct geoms.
  * The PCB slab was centred in the base, hidden under the turret at iso
    framing; it is now offset toward the camera quadrant so its green
    top face and chips read as a slab at the base (schematic placement,
    pending G6 CAD — see RENDER_NOTES.md), and the iso camera looks
    down at the arm from that quadrant.
  * A supplementary visual-only yellow wire bundle (same reserved
    yellow family, same thin-tube treatment as the cab_* harness) is
    routed on top of turret / upper arm / forearm / wrist / gripper so
    the harness reads along the arm's full length at iso framing.

Run under xvfb-run with MUJOCO_GL=glfw.
"""
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

os.environ.setdefault("MUJOCO_GL", "glfw")
import mujoco
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
RC2 = os.path.dirname(HERE)
SRC = os.path.join(RC2, "model_A_mu1p2_level.xml")
TRAJ = os.path.join(RC2, "traj_A_mu1p2.json")
RENDER_XML = os.path.join(HERE, "tx101_rc2_render.xml")

R72 = 0.03438          # J2 pulley pitch radius (72T HTD-3M)
R36 = 0.01719          # J3 pulley pitch radius (36T HTD-3M)
L1 = 0.116             # J2->J3 axis distance (model geometry)

# ---- per-class colours ------------------------------------------------------
BELT_J1 = "0.45 0.10 0.12 1"     # burgundy rubber
BELT_J2 = "0.52 0.26 0.06 1"     # burnt-orange rubber
BELT_J3 = "0.05 0.36 0.36 1"     # dark-teal rubber
WIRE = [(1.0, 0.85, 0.15), (0.93, 0.72, 0.08), (1.0, 0.78, 0.20)]  # yellow family
METAL = "0.78 0.80 0.83 1"
METAL_DARK = "0.45 0.47 0.50 1"
MOTOR = "0.25 0.27 0.30 1"       # graphite
STRUCT = "0.55 0.62 0.70 0.45"   # semi-transparent shells
PCB = "0.10 0.60 0.25 1"
CHIP = "0.08 0.08 0.09 1"
IDLER = "0.96 0.96 0.97 1"       # white-metal idler pulley
SCREW = "0.07 0.07 0.08 1"

LEGEND = [  # (swatch RGB, label) — drawn on every frame and still
    ((115, 26, 31), "J1 turret belt"),
    ((133, 66, 15), "J2 belt — 72T"),
    ((13, 92, 92), "J3 inner belt — 36T"),
    ((255, 217, 38), "wiring harness"),
    ((199, 204, 212), "pulleys"),
    ((64, 69, 77), "motors"),
    ((140, 158, 179), "structure (x-ray)"),
    ((26, 153, 64), "DRV8873HPWPR driver board"),
    ((245, 245, 245), "locked jackscrew idler"),
]


def sub(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def quat_from_mat(R):
    """Rotation matrix (columns = local axes) -> MuJoCo quat (w,x,y,z)."""
    t = float(np.trace(R))
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                (R[1, 0] - R[0, 1]) / s)
    i = int(np.argmax(np.diag(R)))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s,
                (R[0, 2] + R[2, 0]) / s)
    if i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s,
                (R[1, 2] + R[2, 1]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s,
            (R[1, 2] + R[2, 1]) / s, 0.25 * s)


def vis_body(parent, name):
    b = sub(parent, "body", name=name, pos="0 0 0")
    sub(b, "inertial", pos="0 0 0", mass="1e-06",
        diaginertia="1e-09 1e-09 1e-09")
    return b


def box_seg(parent, name, p0, p1, width_dir, width, thick, rgba, mat):
    """Flat box segment p0->p1; cross-section = width along width_dir,
    thick along the remaining axis. The ribbon primitive: width >>
    thickness, so belts read as bands, never as lines."""
    p0, p1 = np.array(p0, float), np.array(p1, float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    if L < 1e-9:
        return
    x = d / L
    y = np.array(width_dir, float)
    y = y / np.linalg.norm(y)
    z = np.cross(x, y)
    z = z / np.linalg.norm(z)
    y = np.cross(z, x)
    q = quat_from_mat(np.column_stack([x, y, z]))
    mid = (p0 + p1) / 2
    sub(parent, "geom", name=name, type="box",
        pos=" ".join(f"{v:.5f}" for v in mid),
        quat=" ".join(f"{v:.5f}" for v in q),
        size=f"{L / 2 + 0.0004:.5f} {width / 2:.5f} {thick / 2:.5f}",
        contype="0", conaffinity="0", rgba=rgba, material=mat)


def belt_loop(parent, prefix, centre_a, r_a, centre_b, r_b, width, thick,
              rgba, mat, plane, woff):
    """Closed flat-band belt loop around two pulleys. Centres are 2D in
    the loop plane; plane='xz' -> body (x, w, z) with width axis y;
    plane='xy' -> body (x, y, w) with width axis z. woff = width-axis
    coordinate of the band centre. Band centreline radius = r + thick/2
    (inner face on the pitch circle). Returns (lower-run midpoint 3D,
    outward normal 3D) for idler placement."""
    A = np.array(centre_a, float)
    B = np.array(centre_b, float)
    d = float(np.linalg.norm(B - A))
    uu = (B - A) / d
    vv = np.array([-uu[1], uu[0]])
    ra, rb = r_a + thick / 2, r_b + thick / 2
    nx = (ra - rb) / d
    nz = math.sqrt(max(0.0, 1.0 - nx * nx))
    aT = math.atan2(nz, nx)

    def pt(r, ang):
        return r * np.array([math.cos(ang), math.sin(ang)])

    pts = []
    n = max(8, int((2 * math.pi - 2 * aT) / math.radians(5)))
    for i in range(n + 1):
        pts.append(pt(ra, aT + (2 * math.pi - 2 * aT) * i / n))
    a_bot = pt(ra, -aT)
    b_bot = np.array([d, 0.0]) + pt(rb, -aT)
    for i in range(1, 4):
        pts.append(a_bot + (b_bot - a_bot) * i / 4)
    pts.append(b_bot)
    n = max(8, int(2 * aT / math.radians(5)))
    for i in range(1, n + 1):
        pts.append(np.array([d, 0.0]) + pt(rb, -aT + 2 * aT * i / n))
    b_top = np.array([d, 0.0]) + pt(rb, aT)
    a_top = pt(ra, aT)
    for i in range(1, 4):
        pts.append(b_top + (a_top - b_top) * i / 4)

    def to3(p2):
        xy = A + uu * p2[0] + vv * p2[1]
        if plane == "xz":
            return np.array([xy[0], woff, xy[1]])
        return np.array([xy[0], xy[1], woff])

    wdir = (0, 1, 0) if plane == "xz" else (0, 0, 1)
    pts3 = [to3(p) for p in pts]
    for i in range(len(pts3)):
        box_seg(parent, f"{prefix}_seg{i}", pts3[i],
                pts3[(i + 1) % len(pts3)], wdir, width, thick, rgba, mat)
    mid3 = to3((a_bot + b_bot) / 2)
    n2 = uu * nx + vv * (-nz)
    if plane == "xz":
        n3 = np.array([n2[0], 0.0, n2[1]])
    else:
        n3 = np.array([n2[0], n2[1], 0.0])
    return mid3, n3


def pulley(parent, name, centre3, r, width, axis, teeth_n, mat):
    """Metallic pulley disc + drawn teeth + hub. axis: 'y' or 'z'."""
    euler = "1.5707963 0 0" if axis == "y" else "0 0 0"
    c = " ".join(f"{v:.5f}" for v in centre3)
    sub(parent, "geom", name=name, type="cylinder", pos=c, euler=euler,
        size=f"{r - 0.0002:.5f} {width / 2 + 0.001:.5f}",
        contype="0", conaffinity="0", rgba=METAL, material=mat)
    sub(parent, "geom", name=name + "_hub", type="cylinder", pos=c,
        euler=euler, size=f"{r * 0.34:.5f} {width / 2 + 0.0022:.5f}",
        contype="0", conaffinity="0", rgba=METAL_DARK, material=mat)
    for i in range(teeth_n):
        a = 2 * math.pi * i / teeth_n
        if axis == "y":
            pos = centre3 + np.array([math.cos(a) * (r + 0.0007), 0.0,
                                      math.sin(a) * (r + 0.0007)])
            x = np.array([math.cos(a), 0.0, math.sin(a)])
            y = np.array([0.0, 1.0, 0.0])
        else:
            pos = centre3 + np.array([math.cos(a) * (r + 0.0007),
                                      math.sin(a) * (r + 0.0007), 0.0])
            x = np.array([math.cos(a), math.sin(a), 0.0])
            y = np.array([0.0, 0.0, 1.0])
        z = np.cross(x, y)
        q = quat_from_mat(np.column_stack([x, y, z]))
        sub(parent, "geom", name=f"{name}_tooth{i}", type="box",
            pos=" ".join(f"{v:.5f}" for v in pos),
            quat=" ".join(f"{v:.5f}" for v in q),
            size=f"0.0008 {width * 0.36:.5f} 0.0007",
            contype="0", conaffinity="0", rgba=METAL, material=mat)


def motor(parent, name, centre3, r, length, axis, mat):
    """Graphite finned motor cylinder (schematic placement)."""
    euler = {"y": "1.5707963 0 0", "z": "0 0 0", "x": "0 1.5707963 0"}[axis]
    sub(parent, "geom", name=name, type="cylinder",
        pos=" ".join(f"{v:.5f}" for v in centre3), euler=euler,
        size=f"{r:.5f} {length / 2:.5f}", contype="0", conaffinity="0",
        rgba=MOTOR, material=mat)
    for i in range(10):
        a = 2 * math.pi * i / 10
        if axis == "y":
            off = np.array([math.cos(a) * (r + 0.0012), 0.0,
                            math.sin(a) * (r + 0.0012)])
            x = np.array([math.cos(a), 0.0, math.sin(a)])
            y = np.array([0.0, 1.0, 0.0])
        else:
            off = np.array([math.cos(a) * (r + 0.0012),
                            math.sin(a) * (r + 0.0012), 0.0])
            x = np.array([math.cos(a), math.sin(a), 0.0])
            y = np.array([0.0, 0.0, 1.0])
        z = np.cross(x, y)
        q = quat_from_mat(np.column_stack([x, y, z]))
        sub(parent, "geom", name=f"{name}_fin{i}", type="box",
            pos=" ".join(f"{v:.5f}" for v in (centre3 + off)),
            quat=" ".join(f"{v:.5f}" for v in q),
            size=f"0.0016 {length * 0.42:.5f} 0.0012",
            contype="0", conaffinity="0", rgba=MOTOR, material=mat)


def build_render_xml():
    tree = ET.parse(SRC)
    root = tree.getroot()
    root.set("model", "tx101_rc2_render")
    asset = root.find("asset")
    if asset is None:
        asset = ET.Element("asset")
        root.insert(1, asset)
    for name, rgba, spec, shin in (
            ("mat_belt1", BELT_J1, "0.05", "0.05"),
            ("mat_belt2", BELT_J2, "0.05", "0.05"),
            ("mat_belt3", BELT_J3, "0.05", "0.05"),
            ("mat_metal", METAL, "0.9", "0.7"),
            ("mat_motor", MOTOR, "0.35", "0.3"),
            ("mat_pcb", PCB, "0.2", "0.2")):
        sub(asset, "material", name=name, rgba=rgba, specular=spec,
            shininess=shin, reflectance="0.0")
    wb = root.find("worldbody")

    def body(name):
        for b in wb.iter("body"):
            if b.get("name") == name:
                return b
        raise KeyError(name)

    # structure -> semi-transparent shells; wiring -> yellow family, thinned
    wire_i = 0
    for b in wb.iter("body"):
        is_harness = (b.get("name") or "").startswith("harness")
        for g in b.iter("geom"):
            nm = g.get("name") or ""
            if is_harness or nm.startswith("cab_"):
                c = WIRE[wire_i % len(WIRE)]
                wire_i += 1
                g.set("rgba", f"{c[0]} {c[1]} {c[2]} 1")
                if g.get("type") == "capsule" and g.get("size"):
                    sz = g.get("size").split()
                    sz[0] = f"{float(sz[0]) * 0.55:.5f}"
                    g.set("size", " ".join(sz))
            elif nm == "target_zone":
                g.set("rgba", "0.90 0.90 0.90 0.35")   # neutral: green is the PCB class colour
            elif nm in ("base_col", "turret_col", "upper_col", "fore_col",
                        "wrist_col", "grip_col", "finger_r_col",
                        "finger_l_col", "wrist_cam_col", "pad_r", "pad_l"):
                g.set("rgba", STRUCT)

    # Worldbody-direct geoms (deck, target_zone) are NOT descendants of
    # any <body>, so the loop above never reaches them — that is why the
    # target zone stayed bright green in the first rework. Recolour them
    # explicitly here: target zone -> neutral translucent grey, so green
    # appears ONLY on the driver board.
    for g in wb.findall("geom"):
        if (g.get("name") or "") == "target_zone":
            g.set("rgba", "0.90 0.90 0.90 0.35")

    base = body("base")
    tur = body("turret")
    up = body("upper_arm")
    fore = body("forearm")
    wrist = body("wrist")
    grip = body("gripper")

    # ---- supplementary top-routed wire bundle (visual-only) -----------------
    # The model's cab_* harness runs on the far (-y) side of each link and
    # is barely visible at iso framing. This bundle follows the same
    # links on their top face, in the same reserved yellow family and the
    # same thin-tube treatment (capsule radius 0.0024 m -> 4.8 mm tube,
    # thinner than the narrowest belt band, the 6 mm J3 ribbon; round
    # tubes, never a flat band). Routing/placement is schematic.
    wire_i2 = [0]

    def wire_bundle(parent, prefix, p0, p1, offsets):
        vbw = vis_body(parent, "vis_" + prefix)
        for j, off in enumerate(offsets):
            a = np.array(p0, float) + np.array(off, float)
            b = np.array(p1, float) + np.array(off, float)
            c = WIRE[wire_i2[0] % len(WIRE)]
            wire_i2[0] += 1
            sub(vbw, "geom", name=f"{prefix}_{j}", type="capsule",
                fromto=" ".join(f"{v:.5f}" for v in (*a, *b)),
                size="0.0024", contype="0", conaffinity="0",
                rgba=f"{c[0]} {c[1]} {c[2]} 1")
        return vbw

    yoffs = [(-0.006, 0, 0), (0, 0, 0), (0.006, 0, 0)]
    # turret: vertical drop behind the turret block + top bridge to the
    # upper-arm run (turret frame; upper_arm sits at x=+0.028)
    wire_bundle(tur, "wire_turret_drop", (-0.040, 0.0, -0.048),
                (-0.040, 0.0, 0.0195), [(0, o[0], 0) for o in yoffs])
    wire_bundle(tur, "wire_turret_top", (-0.040, 0.0, 0.0195),
                (0.030, 0.0, 0.0195), yoffs)
    # upper arm / forearm / wrist / gripper: straight top runs, full length
    wire_bundle(up, "wire_upper", (0.004, 0.0, 0.0195),
                (0.112, 0.0, 0.0195), yoffs)
    wire_bundle(fore, "wire_fore", (0.004, 0.0, 0.0175),
                (0.131, 0.0, 0.0175), yoffs)
    wire_bundle(wrist, "wire_wrist", (0.004, 0.0, 0.019),
                (0.060, 0.0, 0.019), yoffs)
    wire_bundle(grip, "wire_grip", (0.002, 0.0, 0.018),
                (0.046, 0.0, 0.018), yoffs)

    # ---- PCB in the base ---------------------------------------------------
    # Schematic placement (pending G6 CAD): offset toward the +x/+y
    # (camera) quadrant and sitting on the base disc (bottom flush with
    # the disc top), so the green top face + chips protrude beyond the
    # disc silhouette and read as a PCB slab at iso framing. The whole
    # vis body is offset, so board and chips move together.
    vb = vis_body(base, "vis_pcb")
    vb.set("pos", "0.035 0.038 -0.003")
    sub(vb, "geom", name="pcb_board", type="box", pos="0 0 0.014",
        size="0.048 0.036 0.003", contype="0", conaffinity="0",
        rgba=PCB, material="mat_pcb")
    for i, (cx, cy, sx, sy) in enumerate(((0.018, 0.012, 0.010, 0.008),
                                          (-0.016, -0.008, 0.014, 0.010),
                                          (0.002, -0.018, 0.008, 0.006))):
        sub(vb, "geom", name=f"pcb_chip{i}", type="box",
            pos=f"{cx} {cy} 0.0185", size=f"{sx} {sy} 0.0018",
            contype="0", conaffinity="0", rgba=CHIP)

    # ---- J1 turret belt (turret frame; loop in the x-y plane at z_belt) ----
    z_belt = -0.045
    vb = vis_body(tur, "vis_j1belt")
    pulley(vb, "j1_pulley", np.array([0.0, 0.0, z_belt]), 0.030, 0.009, "z",
           round(2 * math.pi * 0.030 / 0.003), "mat_metal")
    pulley(vb, "j1_motor_pulley", np.array([0.052, 0.034, z_belt]), 0.010,
           0.009, "z", round(2 * math.pi * 0.010 / 0.003), "mat_metal")
    belt_loop(vb, "belt_j1", (0.0, 0.0), 0.030, (0.052, 0.034), 0.010,
              0.009, 0.0014, BELT_J1, "mat_belt1", "xy", z_belt)
    vm = vis_body(tur, "vis_j1motor")
    motor(vm, "j1_motor", np.array([0.0, 0.0, 0.012]), 0.018, 0.046, "z",
          "mat_motor")

    # ---- coaxial motors (schematic, behind the J2 axis) ---------------------
    vm = vis_body(up, "vis_motors")
    motor(vm, "j2_motor", np.array([-0.036, 0.013, 0.0]), 0.0165, 0.034, "y",
          "mat_motor")
    motor(vm, "j3_motor", np.array([-0.036, -0.015, 0.0]), 0.0135, 0.030, "y",
          "mat_motor")

    # ---- J2 + J3 coaxial belt runs (upper_arm frame) -------------------------
    vb = vis_body(up, "vis_coax")
    y2, y3 = 0.030, 0.0205
    pulley(vb, "j2_pulley_72t", np.array([0.0, y2, 0.0]), R72, 0.009, "y",
           72, "mat_metal")
    pulley(vb, "j2_far_pulley", np.array([L1, y2, 0.0]), 0.014, 0.009, "y",
           round(2 * math.pi * 0.014 / 0.003), "mat_metal")
    mid_low, n_low = belt_loop(vb, "belt_j2", (0.0, 0.0), R72, (L1, 0.0),
                               0.014, 0.009, 0.0014, BELT_J2, "mat_belt2",
                               "xz", y2)
    pulley(vb, "j3_pulley_36t", np.array([L1, y3, 0.0]), R36, 0.006, "y",
           36, "mat_metal")
    pulley(vb, "j3_near_pulley", np.array([0.0, y3, 0.0]), 0.012, 0.006, "y",
           round(2 * math.pi * 0.012 / 0.003), "mat_metal")
    belt_loop(vb, "belt_j3", (0.0, 0.0), 0.012, (L1, 0.0), R36,
              0.006, 0.0012, BELT_J3, "mat_belt3", "xz", y3)

    # ---- locked jackscrew idler on the J2 belt's lower run -------------------
    vi = vis_body(up, "vis_idler")
    idler_r = 0.008
    icentre = mid_low + n_low * (idler_r + 0.0014 / 2 - 0.0006)
    icentre[1] = y2
    sub(vi, "geom", name="idler_pulley", type="cylinder",
        pos=" ".join(f"{v:.5f}" for v in icentre), euler="1.5707963 0 0",
        size=f"{idler_r:.5f} 0.0028", contype="0", conaffinity="0",
        rgba=IDLER, material="mat_metal")
    # eccentric mount pin (offset from the pulley centre) + jackscrew
    ecc = icentre + np.array([0.004, 0.0, -0.007])
    sub(vi, "geom", name="idler_eccentric", type="cylinder",
        pos=" ".join(f"{v:.5f}" for v in ecc), euler="1.5707963 0 0",
        size="0.0038 0.004", contype="0", conaffinity="0", rgba=SCREW)
    screw_c = icentre + np.array([0.017, 0.0, -0.003])
    sub(vi, "geom", name="idler_jackscrew", type="cylinder",
        pos=" ".join(f"{v:.5f}" for v in screw_c), euler="0 0 1.5707963",
        size="0.0022 0.012", contype="0", conaffinity="0", rgba=SCREW)
    head_c = icentre + np.array([0.030, 0.0, -0.003])
    sub(vi, "geom", name="idler_jackscrew_head", type="box",
        pos=" ".join(f"{v:.5f}" for v in head_c), size="0.0035 0.0035 0.0035",
        contype="0", conaffinity="0", rgba=SCREW)

    # ---- fixed ISO camera for the stills and the video -----------------------
    def cam(name, lookat, dist, az_deg, el_deg):
        az, el = math.radians(az_deg), math.radians(el_deg)
        pos = np.array(lookat) + dist * np.array([
            math.cos(el) * math.cos(az), math.cos(el) * math.sin(az),
            -math.sin(el)])
        z_cam = pos - np.array(lookat)
        z_cam = z_cam / np.linalg.norm(z_cam)
        x_cam = np.cross(np.array([0.0, 0.0, 1.0]), z_cam)
        if np.linalg.norm(x_cam) < 1e-6:
            x_cam = np.array([1.0, 0.0, 0.0])
        x_cam = x_cam / np.linalg.norm(x_cam)
        y_cam = np.cross(z_cam, x_cam)
        sub(wb, "camera", name=name, pos=" ".join(f"{v:.5f}" for v in pos),
            xyaxes=" ".join(f"{v:.5f}" for v in (*x_cam, *y_cam)), fovy="50")

    # Iso camera: closer than the first rework (0.72 m made the arm, the
    # PCB and the wires too small to identify), from the +x/+y quadrant
    # (the belt/PCB side) and ABOVE the deck (negative el in this helper
    # puts the camera at +z), so the horizontal PCB top face, the grey
    # target-zone plane and the top-routed harness are all in view.
    cam("iso_cam", (0.08, 0.02, 0.05), 0.50, 58.0, -30.0)
    tree.write(RENDER_XML, xml_declaration=False)
    print("wrote", RENDER_XML)


# ---------------------------------------------------------------------------
def font(size):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def legend_overlay(w=1280, h=720):
    """Persistent legend as an RGBA overlay (drawn once, composited onto
    every video frame and both stills)."""
    ov = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    dr = ImageDraw.Draw(ov)
    x0, y0 = 12, 12
    row = 27
    x1 = x0 + 352
    y1 = y0 + 30 + row * len(LEGEND) + 8
    dr.rectangle([x0, y0, x1, y1], fill=(8, 8, 10, 205))
    dr.text((x0 + 12, y0 + 6), "LEGEND — TX-101 RC2", fill=(240, 240, 240, 255),
            font=font(19))
    for i, (rgb, label) in enumerate(LEGEND):
        yy = y0 + 34 + row * i
        dr.rectangle([x0 + 12, yy + 2, x0 + 40, yy + 20],
                     fill=rgb + (255,), outline=(230, 230, 230, 255))
        dr.text((x0 + 50, yy), label, fill=(238, 238, 238, 255), font=font(19))
    return ov


def with_legend(img_arr, overlay):
    im = Image.fromarray(img_arr).convert("RGBA")
    im.alpha_composite(overlay)
    return im.convert("RGB")


def project(model, d, cam_name, point, w=1280, h=720):
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
    cpos = d.cam_xpos[cid]
    Rm = d.cam_xmat[cid].reshape(3, 3)
    fovy = math.radians(model.cam_fovy[cid])
    pc = Rm.T @ (np.array(point) - cpos)
    if pc[2] >= -1e-9:
        return None
    f = 0.5 * h / math.tan(fovy / 2)
    px = w / 2 + (0.5 * w / (math.tan(fovy / 2) * (w / h))) * pc[0] / (-pc[2])
    py = h / 2 - f * pc[1] / (-pc[2])
    return px, py


def annotate(img, labels):
    dr = ImageDraw.Draw(img)
    f = font(21)
    for (px, py), text, colour, (lx, ly) in labels:
        dr.line([(px, py), (lx, ly)], fill=colour, width=2)
        dr.ellipse([px - 4, py - 4, px + 4, py + 4], outline=colour, width=2)
        tw = dr.textlength(text, font=f)
        dr.rectangle([lx - 4, ly - 4, lx + tw + 4, ly + 28], fill=(10, 10, 12))
        dr.text((lx, ly), text, fill=colour, font=f)
    return img


def main():
    build_render_xml()
    model = mujoco.MjModel.from_xml_path(RENDER_XML)
    model.vis.global_.offwidth = 1280
    model.vis.global_.offheight = 720
    model.vis.headlight.ambient[:] = (0.4, 0.4, 0.4)
    model.vis.headlight.diffuse[:] = (0.9, 0.9, 0.9)
    model.vis.headlight.specular[:] = (0.4, 0.4, 0.4)
    with open(TRAJ) as fh:
        frames = json.load(fh)["frames"]
    d = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=720, width=1280)
    overlay = legend_overlay()

    # ---------- video: replay at 30 fps, legend on EVERY frame -------------
    out_mp4 = os.path.join(HERE, "tx101_rc2_xray.mp4")
    proc = subprocess.Popen(
        ["ffmpeg", "-y", "-f", "rawvideo", "-vcodec", "rawvideo",
         "-pix_fmt", "rgb24", "-s", "1280x720", "-r", "30", "-i", "-",
         "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out_mp4],
        stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL)
    for i in range(0, len(frames), 4):
        d.qpos[:] = frames[i]["qpos"]
        mujoco.mj_forward(model, d)
        renderer.update_scene(d, camera="iso_cam")
        img = with_legend(renderer.render(), overlay)
        proc.stdin.write(np.array(img).tobytes())
    proc.stdin.close()
    proc.wait()
    print("video written:", out_mp4)

    # ---------- watermarked copy --------------------------------------------
    wm = Image.new("RGBA", (900, 300), (0, 0, 0, 0))
    dr = ImageDraw.Draw(wm)
    dr.text((10, 120), "zk0.bot — TX-101 RC2 physics render",
            fill=(255, 255, 255, 110), font=font(44))
    wm = wm.rotate(24, expand=True)
    wm_path = os.path.join(HERE, "_wm.png")
    wm.save(wm_path)
    out_wm = os.path.join(HERE, "tx101_rc2_xray.watermarked.mp4")
    subprocess.run(["ffmpeg", "-y", "-i", out_mp4, "-i", wm_path,
                    "-filter_complex",
                    "[0:v][1:v]overlay=(W-w)/2:(H-h)/2:format=auto,format=yuv420p",
                    "-c:v", "libx264", "-crf", "20", "-an", out_wm],
                   check=True, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL)
    os.remove(wm_path)
    print("watermarked video written:", out_wm)

    # ---------- stills ---------------------------------------------------------
    fi = min(range(len(frames)), key=lambda i: abs(frames[i]["t"] - 5.4))
    d.qpos[:] = frames[fi]["qpos"]
    mujoco.mj_forward(model, d)

    def gpos(name):
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        return d.geom_xpos[gid], d.xmat[model.geom_bodyid[gid]].reshape(3, 3)

    c_j2, R_up = gpos("j2_pulley_72t")
    c_j3, _ = gpos("j3_pulley_36t")
    c_j1, R_tur = gpos("j1_pulley")
    c_id, _ = gpos("idler_pulley")
    c_pcb, _ = gpos("pcb_board")
    # Anchor the wiring label on the turret-drop bundle: those bright
    # yellow vertical tubes are unmistakable at iso framing, whereas the
    # upper-arm bundle's midpoint projects onto the belt run at this pose.
    c_wire, _ = gpos("wire_turret_drop_1")
    anchors = {
        "j1": c_j1 + R_tur @ np.array([0.032, 0.0, 0.0]),
        "j2": c_j2 + R_up @ np.array([0.0, 0.0, R72 + 0.002]),
        "j3": c_j3 + R_up @ np.array([0.0, 0.0, R36 + 0.002]),
        "idler": c_id,
        "pcb": c_pcb,
        "wire": c_wire,
    }
    # ISO still (legend + leader labels)
    renderer.update_scene(d, camera="iso_cam")
    img = with_legend(renderer.render(), overlay)
    specs = [("j1", "J1 turret belt", (255, 120, 120), (860, 350)),
             ("j2", "J2 belt — 72T (r 34.38 mm)", (255, 180, 80), (840, 225)),
             ("j3", "J3 inner belt — 36T (r 17.19 mm)", (110, 230, 230), (690, 18)),
             ("idler", "locked jackscrew idler (no spring idler)", (230, 230, 240), (395, 150)),
             ("wire", "wiring harness", (255, 230, 60), (920, 140)),
             ("pcb", "DRV8873HPWPR driver board", (120, 255, 150), (380, 500))]
    lab = []
    for key, text, colour, lxy in specs:
        p = project(model, d, "iso_cam", anchors[key])
        if p:
            lab.append((p, text, colour, lxy))
    annotate(img, lab).save(os.path.join(HERE, "still_iso_labelled.png"))
    print("wrote still_iso_labelled.png")

    # close-up still: dedicated camera aimed at the upper arm
    mid = d.geom_xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                        "upper_col")]
    tree = ET.parse(RENDER_XML)
    wb = tree.getroot().find("worldbody")
    az, el, dist = math.radians(65.0), math.radians(18.0), 0.34
    pos = mid + dist * np.array([math.cos(el) * math.cos(az),
                                 math.cos(el) * math.sin(az), math.sin(el)])
    z_cam = pos - mid
    z_cam = z_cam / np.linalg.norm(z_cam)
    x_cam = np.cross(np.array([0.0, 0.0, 1.0]), z_cam)
    x_cam = x_cam / np.linalg.norm(x_cam)
    y_cam = np.cross(z_cam, x_cam)
    sub(wb, "camera", name="close_cam", pos=" ".join(f"{v:.5f}" for v in pos),
        xyaxes=" ".join(f"{v:.5f}" for v in (*x_cam, *y_cam)), fovy="45")
    tree.write(RENDER_XML, xml_declaration=False)
    model2 = mujoco.MjModel.from_xml_path(RENDER_XML)
    model2.vis.global_.offwidth = 1280
    model2.vis.global_.offheight = 720
    d2 = mujoco.MjData(model2)
    d2.qpos[:] = frames[fi]["qpos"]
    mujoco.mj_forward(model2, d2)
    r2 = mujoco.Renderer(model2, height=720, width=1280)
    r2.update_scene(d2, camera="close_cam")
    img2 = with_legend(r2.render(), overlay)
    r2.close()

    def gpos2(name):
        gid = mujoco.mj_name2id(model2, mujoco.mjtObj.mjOBJ_GEOM, name)
        return (d2.geom_xpos[gid],
                d2.xmat[model2.geom_bodyid[gid]].reshape(3, 3))

    c2_j2, R2 = gpos2("j2_pulley_72t")
    c2_j3, _ = gpos2("j3_pulley_36t")
    c2_id, _ = gpos2("idler_pulley")
    anchors2 = {"j2": c2_j2 + R2 @ np.array([0.0, 0.0, R72 + 0.002]),
                "j3": c2_j3 + R2 @ np.array([0.0, 0.0, R36 + 0.002]),
                "idler": c2_id}
    specs2 = [("j2", "J2 belt — 72T, pitch r = 34.38 mm", (255, 180, 80), (430, 36)),
              ("j3", "J3 inner belt — 36T, pitch r = 17.19 mm", (110, 230, 230), (806, 118)),
              ("idler", "locked jackscrew idler (no spring idler)", (230, 230, 240), (700, 640))]
    lab2 = []
    for key, text, colour, lxy in specs2:
        p = project(model2, d2, "close_cam", anchors2[key])
        if p:
            lab2.append((p, text, colour, lxy))
    annotate(img2, lab2).save(os.path.join(HERE, "still_belt_closeup.png"))
    print("wrote still_belt_closeup.png")
    renderer.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
