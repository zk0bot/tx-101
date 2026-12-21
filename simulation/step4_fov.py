#!/usr/bin/env python3
"""TX-101 RC2 — Step 4: front-camera variants (level vs 12 deg down-tilt).

Reuses the Step-3 branch-A mu=1.2 recorded frames (traj_A_mu1p2.json) and
runs the run_assembly.py fov_check geometry on BOTH front-camera variants
(model_A_mu1p2_level.xml / model_A_mu1p2_tilt12.xml). The qpos in the
frames is joint-identical for both variants (only the camera frame
differs), so the same frames drive both.

Checks:
  * level variant reproduces the verified table (ASSEMBLY_VERIFICATION.md
    rows 18-19): front crate-centre vertical angle ~= -30.6 deg at the
    grasp poses; centre out of frame at 4 of 7 key poses.
  * tilted variant: crate centre + 8/8 corners + TCP + zone in frame at
    all 7 poses; crate-centre vertical angle ~= -18.6 deg at grasp poses.
  * renders: front_cam at grasp_pick / grasp_place rendered from BOTH
    variants, every file labelled with its variant (the verified exam
    found the filed legacy renders were of the tilted variant while
    labelled as the modelled mount — that defect is not repeated here).

Vertical angle convention (as in the verified record): angle of the
crate centre in the camera frame, atan2(y_cam, -z_cam), negative = below
the optical axis; half-FOV = fovy/2 = 27.5 deg.

Outputs: fov_variants.json, renders in fov_renders/. MUJOCO_GL=glfw under
xvfb-run.
"""
import json
import math
import os

import numpy as np

os.environ.setdefault("MUJOCO_GL", "glfw")
import mujoco

import run_rc2_task as R

HERE = os.path.dirname(os.path.abspath(__file__))
ZONE_HALF = R.ZONE_HALF
TARGET_XY = R.TARGET_XY


def fov_table(model, frames):
    d = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=480, width=640)
    aspect = 640 / 480
    zone_corners = []
    for dx in (-ZONE_HALF, ZONE_HALF):
        for dy in (-ZONE_HALF, ZONE_HALF):
            zone_corners.append(np.array([TARGET_XY[0] + dx, TARGET_XY[1] + dy, 0.0024]))

    def first(phase):
        return next(i for i, f in enumerate(frames) if f["phase"] == phase)

    def last(phase):
        return max(i for i, f in enumerate(frames) if f["phase"] == phase)

    key = [("home", 0), ("hover_pick", last("approach")),
           ("grasp_pick", last("descend")), ("carry_mid", first("carry") + 60),
           ("grasp_place", last("place_descend")), ("after_open", last("open")),
           ("tail", len(frames) - 1)]
    cams = ("top_cam", "front_cam", "wrist_cam")
    out = {}
    renders = {}
    for label, fi in key:
        f = frames[fi]
        d.qpos[:] = f["qpos"]
        mujoco.mj_forward(model, d)
        crate_c = np.array(f["object_pos"])
        corners = [crate_c + np.array([sx * 0.025, sy * 0.025, sz * 0.025])
                   for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        targets = {"crate": (crate_c, corners),
                   "gripper_tcp": (np.array(f["tcp"]), None),
                   "target_zone": (np.array([TARGET_XY[0], TARGET_XY[1], 0.0024]),
                                   zone_corners)}
        out[label] = {}
        for cam in cams:
            cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam)
            cpos = d.cam_xpos[cid]
            Rm = d.cam_xmat[cid].reshape(3, 3)
            fovy = math.radians(model.cam_fovy[cid])
            fovx = 2 * math.atan(math.tan(fovy / 2) * aspect)

            def in_frame(p):
                pc = Rm.T @ (p - cpos)
                if pc[2] >= -1e-9:
                    return False
                ax = math.atan2(pc[0], -pc[2])
                ay = math.atan2(pc[1], -pc[2])
                return abs(ax) <= fovx / 2 and abs(ay) <= fovy / 2

            def vert_angle_deg(p):
                pc = Rm.T @ (p - cpos)
                return math.degrees(math.atan2(pc[1], -pc[2]))

            res = {}
            for tn, (centre, pts) in targets.items():
                res[tn] = {"centre_in": bool(in_frame(centre)),
                           "points_in": None if pts is None else int(sum(in_frame(p) for p in pts)),
                           "points_total": None if pts is None else len(pts)}
            res["crate_centre_vertical_angle_deg"] = round(vert_angle_deg(crate_c), 2)
            out[label][cam] = res
        if label in ("grasp_pick", "grasp_place"):
            renderer.update_scene(d, camera="front_cam")
            renders[label] = renderer.render()
    renderer.close()
    return out, renders


def write_png(path, img):
    import struct
    import zlib
    h, w, _ = img.shape
    raw = b"".join(b"\x00" + img[i].tobytes() for i in range(h))

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw))
           + chunk(b"IEND", b""))
    with open(path, "wb") as fh:
        fh.write(png)


def main():
    with open(os.path.join(HERE, "traj_A_mu1p2.json")) as fh:
        frames = json.load(fh)["frames"]
    os.makedirs(os.path.join(HERE, "fov_renders"), exist_ok=True)
    out = {"source_frames": "traj_A_mu1p2.json (branch A, mu=1.2, level model run)",
           "variants": {}}
    for variant, xml in (("level", "model_A_mu1p2_level.xml"),
                         ("tilt12", "model_A_mu1p2_tilt12.xml")):
        model = mujoco.MjModel.from_xml_path(os.path.join(HERE, xml))
        table, renders = fov_table(model, frames)
        out["variants"][variant] = table
        for label, img in renders.items():
            p = os.path.join(HERE, "fov_renders", f"front_cam_{label}_{variant}.png")
            write_png(p, img)
        fc = {k: v["front_cam"] for k, v in table.items()}
        out["variants"][variant + "_front_summary"] = {
            "crate_centre_out_poses": [k for k, v in fc.items()
                                       if not v["crate"]["centre_in"]],
            "grasp_pick_centre_angle_deg": fc["grasp_pick"]["crate_centre_vertical_angle_deg"],
            "grasp_place_centre_angle_deg": fc["grasp_place"]["crate_centre_vertical_angle_deg"],
            "all_poses_centre_corners_tcp_zone_in": bool(all(
                v["crate"]["centre_in"] and v["crate"]["points_in"] == 8
                and v["gripper_tcp"]["centre_in"] and v["target_zone"]["centre_in"]
                for v in fc.values()))}
        print(variant, json.dumps(out["variants"][variant + "_front_summary"], indent=1))
    lvl = out["variants"]["level_front_summary"]
    tlt = out["variants"]["tilt12_front_summary"]
    out["checks"] = {
        "level_reproduces_verified_table": bool(
            len(lvl["crate_centre_out_poses"]) == 4
            and abs(lvl["grasp_pick_centre_angle_deg"] - (-30.6)) <= 0.6),
        "tilt12_fixes_all_poses": bool(tlt["all_poses_centre_corners_tcp_zone_in"]),
        "tilt12_grasp_angle_near_minus18p6": bool(
            abs(tlt["grasp_pick_centre_angle_deg"] - (-18.6)) <= 0.6),
        "tilt_sign_note": "tilt implemented as rotation about the camera local "
                          "x-axis by -12 deg (see gen_rc2_xml.py); the angle "
                          "moving from -30.6 to -18.6 deg confirms the "
                          "pitch-down sense empirically",
    }
    print(json.dumps(out["checks"], indent=1))
    with open(os.path.join(HERE, "fov_variants.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    print("wrote fov_variants.json + labelled renders in fov_renders/")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
