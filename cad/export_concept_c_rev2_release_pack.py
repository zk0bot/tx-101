#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One-command Open-Source Release Pack Exporter for TX-101 Stage-2 Concept C-Rev2.10 / C-Rev2.11.

Generates a self-contained, zero-binary-in-git CAD + simulation bundle into --out:
  1. Standard ROS2 / Pinocchio / Isaac / MuJoCo URDF (tx101_concept_c_rev211.urdf or rev210)
     carrying exact live OpenCASCADE per-link masses, COMs, diagonal inertias, hot 65 C
     continuous effort limits, symmetric mimic dual-slide jaws (0.6..69.6 mm clear stroke),
     exact collision primitives (incl. TRUE Ø272/Ø268 mm circular saucer & dynamic stretched
     arm capsules), and optional merged link visual STLs (scale="0.001 0.001 0.001").
  2. Coupled MuJoCo 4.2.0 MJCF (tx101_concept_c_rev211.xml) with <tendon><fixed> coaxial
     coupling (c = 24/44 = 0.5455) and exact hot 65 C continuous actuator torque caps.
  3. Optional 8 merged link visual STLs (meshes/*.stl), 98/99 per-part single-manifold STLs
     (--with-parts), and labeled 98/99-solid AP214/AP242 STEP assembly (--with-step).
  4. release_manifest.json with exact kinematics, OCCT mass/inertia audit, honesty fences
     (SIM_SCREENING_ONLY, G2-G15 OPEN), and SHA-256 checksums for every exported file.

Do NOT commit exported STLs/STEPs to git; always target a scratch or external release directory.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any

import build123d as bd

CAD_DIR = Path(__file__).resolve().parent
SIM_DIR = CAD_DIR.parent / "simulation"
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import tx101_concept_c_rev2_dome_study as CAD  # noqa: E402
import tx101_concept_c_rev2_physics_audit as PHYS  # noqa: E402


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def build_urdf_string(cad_report: dict[str, Any], use_mesh_visuals: bool = False) -> str:
    """Generate a standards-compliant URDF (also natively loadable in MuJoCo 4.2.0)."""
    ip = cad_report["link_inertial_properties"]
    ws = cad_report["wrist_subassembly_inertial_properties"]
    l1 = float(cad_report["kinematics_mm"]["L1_mm"]) * 1e-3
    l2 = float(cad_report["kinematics_mm"]["L2_mm"]) * 1e-3
    jz = float(cad_report["kinematics_mm"]["J2_z_mm"]) * 1e-3
    lw = float(cad_report["kinematics_mm"]["L_wrist_mm"]) * 1e-3
    pad_x = float(cad_report["kinematics_mm"]["pad_center_offset_x_mm"]) * 1e-3
    is_c211 = abs(l1 - 0.1613) < 1e-6 and abs(l2 - 0.1820) < 1e-6
    robot_name = "tx101_concept_c_rev211" if is_c211 else "tx101_concept_c_rev210"

    mb, cb, ib = ip["base"]["mass_kg"], [v * 1e-3 for v in ip["base"]["com_mm"]], ip["base"]["diaginertia_kgm2"]
    mt, ct, it = ip["turret"]["mass_kg"], [v * 1e-3 for v in ip["turret"]["com_mm"]], ip["turret"]["diaginertia_kgm2"]
    mu, cu, iu = ip["upper"]["mass_kg"], [v * 1e-3 for v in ip["upper"]["com_mm"]], ip["upper"]["diaginertia_kgm2"]
    mf, cf, if_ = ip["fore"]["mass_kg"], [v * 1e-3 for v in ip["fore"]["com_mm"]], ip["fore"]["diaginertia_kgm2"]
    mwl, cwl, iwl = ws["wrist_link"]["mass_kg"], [v * 1e-3 for v in ws["wrist_link"]["com_mm"]], ws["wrist_link"]["diaginertia_kgm2"]
    mrl, crl, irl = ws["roll_link"]["mass_kg"], [v * 1e-3 for v in ws["roll_link"]["com_rel_roll_mm"]], ws["roll_link"]["diaginertia_kgm2"]
    mjr, cjr, ijr = ws["jaw_r"]["mass_kg"], [v * 1e-3 for v in ws["jaw_r"]["com_rel_roll_closed_mm"]], ws["jaw_r"]["diaginertia_kgm2"]
    mjl, cjl, ijl = ws["jaw_l"]["mass_kg"], [v * 1e-3 for v in ws["jaw_l"]["com_rel_roll_closed_mm"]], ws["jaw_l"]["diaginertia_kgm2"]

    u_col_len = max(0.020, (l1 - 0.052) - 0.026)
    u_col_mid = 0.026 + 0.5 * u_col_len
    f_col_x0 = 0.0505 if l1 > 0.145 else 0.048
    f_col_len = max(0.020, (l2 - 0.033) - f_col_x0)
    f_col_mid = f_col_x0 + 0.5 * f_col_len

    def _vis(mesh_file: str, fallback_xml: str, rgba: str) -> str:
        if use_mesh_visuals:
            return (
                f'    <visual>\n'
                f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
                f'      <geometry><mesh filename="meshes/{mesh_file}" scale="0.001 0.001 0.001"/></geometry>\n'
                f'      <material name="mat_{mesh_file[:-4]}"><color rgba="{rgba}"/></material>\n'
                f'    </visual>'
            )
        return fallback_xml

    mj_block = '  <mujoco><compiler meshdir="." balanceinertia="true" discardvisual="false"/></mujoco>\n' if use_mesh_visuals else '  <mujoco><compiler balanceinertia="true" discardvisual="false"/></mujoco>\n'

    return f"""<?xml version="1.0" encoding="utf-8"?>
<!-- SPDX-License-Identifier: Apache-2.0 -->
<!-- TX-101 Stage-2 {robot_name} URDF (SIM_SCREENING_ONLY; G2-G15 OPEN; stage2_full_metal_ready=false) -->
<!-- Kinematics: J2_Z={jz*1e3:.1f} mm, L1={l1*1e3:.1f} mm, L2={l2*1e3:.1f} mm, L_wrist={lw*1e3:.1f} mm, pad_x={pad_x*1e3:.1f} mm -> R={(l1+l2+lw+pad_x)*1e3:.1f} mm -->
<!-- Note: J2/J3 coaxial belt coupling (c = 24/44 = 0.5455) is captured natively in the companion MuJoCo MJCF <tendon><fixed>. -->
<robot name="{robot_name}">
{mj_block}  <link name="base_link">
    <inertial>
      <origin xyz="{cb[0]:.5f} {cb[1]:.5f} {cb[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mb:.4f}"/>
      <inertia ixx="{ib[0]:.6f}" ixy="0" ixz="0" iyy="{ib[1]:.6f}" iyz="0" izz="{ib[2]:.6f}"/>
    </inertial>
{_vis("base_link.stl", '    <visual><origin xyz="0 0 0.026" rpy="0 0 0"/><geometry><cylinder radius="0.136" length="0.052"/></geometry><material name="al_base"><color rgba="0.72 0.75 0.80 1"/></material></visual>', "0.72 0.75 0.80 1")}
    <collision>
      <origin xyz="0 0 0.026" rpy="0 0 0"/>
      <geometry><cylinder radius="0.136" length="0.052"/></geometry>
    </collision>
  </link>

  <link name="turret_link">
    <inertial>
      <origin xyz="{ct[0]:.5f} {ct[1]:.5f} {ct[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mt:.4f}"/>
      <inertia ixx="{it[0]:.6f}" ixy="0" ixz="0" iyy="{it[1]:.6f}" iyz="0" izz="{it[2]:.6f}"/>
    </inertial>
{_vis("turret_link.stl", '    <visual><origin xyz="0 0 0.091" rpy="0 0 0"/><geometry><cylinder radius="0.134" length="0.064"/></geometry><material name="al_dome"><color rgba="0.80 0.82 0.86 1"/></material></visual>', "0.80 0.82 0.86 1")}
    <collision>
      <origin xyz="0 0 0.091" rpy="0 0 0"/>
      <geometry><cylinder radius="0.134" length="0.064"/></geometry>
    </collision>
  </link>

  <joint name="j1" type="revolute">
    <parent link="base_link"/>
    <child link="turret_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="2.57" velocity="1.57"/>
    <dynamics damping="1.0" friction="0.18"/>
  </joint>

  <link name="upper_link">
    <inertial>
      <origin xyz="{cu[0]:.5f} {cu[1]:.5f} {cu[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mu:.4f}"/>
      <inertia ixx="{iu[0]:.6f}" ixy="0" ixz="0" iyy="{iu[1]:.6f}" iyz="0" izz="{iu[2]:.6f}"/>
    </inertial>
{_vis("upper_link.stl", f'    <visual><origin xyz="{u_col_mid:.5f} 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.030" length="{u_col_len:.5f}"/></geometry><material name="shell_u"><color rgba="0.90 0.91 0.93 1"/></material></visual>', "0.90 0.91 0.93 1")}
    <collision>
      <origin xyz="{u_col_mid:.5f} 0 0" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="0.030" length="{u_col_len:.5f}"/></geometry>
    </collision>
  </link>

  <joint name="j2" type="revolute">
    <parent link="turret_link"/>
    <child link="upper_link"/>
    <origin xyz="0 0 {jz:.5f}" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.92" upper="0.44" effort="4.62" velocity="1.80"/>
    <dynamics damping="1.4" friction="0.16"/>
  </joint>

  <link name="fore_link">
    <inertial>
      <origin xyz="{cf[0]:.5f} {cf[1]:.5f} {cf[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mf:.4f}"/>
      <inertia ixx="{if_[0]:.6f}" ixy="0" ixz="0" iyy="{if_[1]:.6f}" iyz="0" izz="{if_[2]:.6f}"/>
    </inertial>
{_vis("fore_link.stl", f'    <visual><origin xyz="{f_col_mid:.5f} 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.030" length="{f_col_len:.5f}"/></geometry><material name="shell_f"><color rgba="0.90 0.91 0.93 1"/></material></visual>', "0.90 0.91 0.93 1")}
    <collision>
      <origin xyz="{f_col_mid:.5f} 0 0" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="0.030" length="{f_col_len:.5f}"/></geometry>
    </collision>
  </link>

  <joint name="j3" type="revolute">
    <parent link="upper_link"/>
    <child link="fore_link"/>
    <origin xyz="{l1:.5f} 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.01" upper="2.01" effort="4.47" velocity="2.10"/>
    <dynamics damping="1.2" friction="0.14"/>
  </joint>

  <link name="wrist_link">
    <inertial>
      <origin xyz="{cwl[0]:.5f} {cwl[1]:.5f} {cwl[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mwl:.4f}"/>
      <inertia ixx="{iwl[0]:.6f}" ixy="0" ixz="0" iyy="{iwl[1]:.6f}" iyz="0" izz="{iwl[2]:.6f}"/>
    </inertial>
{_vis("wrist_link.stl", '    <visual><origin xyz="0.0345 0 0" rpy="0 1.5707963 0"/><geometry><cylinder radius="0.019" length="0.045"/></geometry><material name="shell_w"><color rgba="0.88 0.90 0.92 1"/></material></visual>', "0.88 0.90 0.92 1")}
    <collision>
      <origin xyz="0.0345 0 0" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="0.019" length="0.045"/></geometry>
    </collision>
  </link>

  <joint name="j4" type="revolute">
    <parent link="fore_link"/>
    <child link="wrist_link"/>
    <origin xyz="{l2:.5f} 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.75" upper="1.75" effort="1.13" velocity="2.60"/>
    <dynamics damping="0.6" friction="0.06"/>
  </joint>

  <link name="roll_link">
    <inertial>
      <origin xyz="{crl[0]:.5f} {crl[1]:.5f} {crl[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mrl:.4f}"/>
      <inertia ixx="{irl[0]:.6f}" ixy="0" ixz="0" iyy="{irl[1]:.6f}" iyz="0" izz="{irl[2]:.6f}"/>
    </inertial>
{_vis("roll_link.stl", '    <visual><origin xyz="0.0218 0 0" rpy="0 0 0"/><geometry><box size="0.025 0.090 0.032"/></geometry><material name="pom_palm"><color rgba="0.22 0.24 0.28 1"/></material></visual>', "0.22 0.24 0.28 1")}
    <collision>
      <origin xyz="0.0218 0 0" rpy="0 0 0"/>
      <geometry><box size="0.025 0.090 0.032"/></geometry>
    </collision>
    <collision>
      <origin xyz="0.0047 0 0.0142" rpy="0 0 0"/>
      <geometry><box size="0.009 0.0268 0.0504"/></geometry>
    </collision>
    <collision>
      <origin xyz="0.0249 -0.0191 0.028" rpy="0 0 0"/>
      <geometry><box size="0.034 0.0586 0.024"/></geometry>
    </collision>
  </link>

  <joint name="j5" type="revolute">
    <parent link="wrist_link"/>
    <child link="roll_link"/>
    <origin xyz="{lw:.5f} 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-3.14" upper="3.14" effort="0.45" velocity="3.14"/>
    <dynamics damping="0.4" friction="0.01"/>
  </joint>

  <link name="pad_tcp"/>
  <joint name="pad_tcp_fixed" type="fixed">
    <parent link="roll_link"/>
    <child link="pad_tcp"/>
    <origin xyz="{pad_x:.5f} 0 0" rpy="0 0 0"/>
  </joint>

  <link name="jaw_r">
    <inertial>
      <origin xyz="{cjr[0]:.5f} {cjr[1]:.5f} {cjr[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mjr:.4f}"/>
      <inertia ixx="{ijr[0]:.6f}" ixy="0" ixz="0" iyy="{ijr[1]:.6f}" iyz="0" izz="{ijr[2]:.6f}"/>
    </inertial>
{_vis("jaw_r.stl", '    <visual><origin xyz="0.0616 0.0047 0" rpy="0 0 0"/><geometry><box size="0.054 0.004 0.014"/></geometry><material name="jaw_al"><color rgba="0.78 0.80 0.83 1"/></material></visual>', "0.78 0.80 0.83 1")}
    <collision>
      <origin xyz="0.0616 0.0047 0" rpy="0 0 0"/>
      <geometry><box size="0.054 0.004 0.014"/></geometry>
    </collision>
    <collision>
      <origin xyz="0.0668 0.001475 0" rpy="0 0 0"/>
      <geometry><box size="0.040 0.00235 0.013"/></geometry>
    </collision>
  </link>

  <joint name="j6_r" type="prismatic">
    <parent link="roll_link"/>
    <child link="jaw_r"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.0" upper="0.0345" effort="10.7" velocity="0.12"/>
    <dynamics damping="1.2" friction="0.05"/>
  </joint>

  <link name="jaw_l">
    <inertial>
      <origin xyz="{cjl[0]:.5f} {cjl[1]:.5f} {cjl[2]:.5f}" rpy="0 0 0"/>
      <mass value="{mjl:.4f}"/>
      <inertia ixx="{ijl[0]:.6f}" ixy="0" ixz="0" iyy="{ijl[1]:.6f}" iyz="0" izz="{ijl[2]:.6f}"/>
    </inertial>
{_vis("jaw_l.stl", '    <visual><origin xyz="0.0616 -0.0047 0" rpy="0 0 0"/><geometry><box size="0.054 0.004 0.014"/></geometry><material name="jaw_al2"><color rgba="0.78 0.80 0.83 1"/></material></visual>', "0.78 0.80 0.83 1")}
    <collision>
      <origin xyz="0.0616 -0.0047 0" rpy="0 0 0"/>
      <geometry><box size="0.054 0.004 0.014"/></geometry>
    </collision>
    <collision>
      <origin xyz="0.0668 -0.001475 0" rpy="0 0 0"/>
      <geometry><box size="0.040 0.00235 0.013"/></geometry>
    </collision>
  </link>

  <joint name="j6_l" type="prismatic">
    <parent link="roll_link"/>
    <child link="jaw_l"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0.0" upper="0.0345" effort="10.7" velocity="0.12"/>
    <dynamics damping="1.2" friction="0.05"/>
    <mimic joint="j6_r" multiplier="1.0" offset="0.0"/>
  </joint>
</robot>
"""


def _export_merged_link_stls(out_meshes: Path, l1_mm: float, l2_mm: float) -> list[Path]:
    """Export 8 link-local merged visual STLs aligned 1:1 with the URDF joint frames."""
    out_meshes.mkdir(parents=True, exist_ok=True)
    prev_l1, prev_l2 = CAD.L1_MM, CAD.L2_MM
    exported: list[Path] = []
    try:
        CAD.L1_MM, CAD.L2_MM = float(l1_mm), float(l2_mm)
        base = CAD._build_base_stationary()
        turret = CAD._build_turret_dome()
        upper = CAD._build_upper_arm_local()
        fore = CAD._build_forearm_local()
        wrist_closed = CAD._build_wrist_gripper_local(jaw_half_open_mm=0.0)
        wrist_keys = ("j4_axle", "j4_bevel_crown", "j4_yoke_pos", "j4_yoke_neg", "wrist_collar", "j5_motor")
        roll_keys = (
            "wrist_flange", "j6_gear_base", "grip_body_rear", "grip_body_front",
            "j6_motor_sleeve", "j6_motor_endcap", "j6_bevel_cap", "j6_motor",
            "j6_bevel_in", "j6_input_pinion", "j6_transfer_gear", "j6_rack_pinion",
        )
        jaw_r_keys = ("rack_r", "blade_r", "pad_r")
        jaw_l_keys = ("rack_l", "blade_l", "pad_l")
        shift_roll = bd.Location((-CAD.L_WRIST_MM, 0.0, 0.0))

        link_groups = {
            "base_link": list(base.values()),
            "turret_link": list(turret.values()),
            "upper_link": list(upper.values()),
            "fore_link": list(fore.values()),
            "wrist_link": [wrist_closed[k] for k in wrist_keys],
            "roll_link": [shift_roll * wrist_closed[k] for k in roll_keys],
            "jaw_r": [shift_roll * wrist_closed[k] for k in jaw_r_keys],
            "jaw_l": [shift_roll * wrist_closed[k] for k in jaw_l_keys],
        }
        for lname, solids in link_groups.items():
            comp = bd.Compound(children=solids)
            p = out_meshes / f"{lname}.stl"
            bd.export_stl(comp, str(p))
            exported.append(p)
    finally:
        CAD.L1_MM, CAD.L2_MM = prev_l1, prev_l2
    return exported


def export_release_pack(
    out_dir: Path,
    variant: str = "c_rev211",
    export_link_meshes: bool = False,
    export_part_stls: bool = False,
    export_step: bool = False,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    l1, l2 = (161.3, 182.0) if variant == "c_rev211" else (140.0, 155.0)
    tag = "tx101_concept_c_rev211" if variant == "c_rev211" else "tx101_concept_c_rev210"

    cad_report = CAD.run_study(
        out_dir=out_dir if (export_part_stls or export_step) else None,
        export_meshes=export_part_stls,
        export_step=export_step,
        l1_mm=l1,
        l2_mm=l2,
    )

    exported_files: list[Path] = []
    if export_part_stls or export_step:
        exported_files.append(out_dir / "concept_c_rev2_cad_report.json")
    if export_part_stls:
        for gname in ("base", "turret", "upper", "fore", "wrist"):
            gdir = out_dir / gname
            if gdir.exists():
                exported_files.extend(sorted(gdir.glob("*.stl")))
    if export_step:
        asm_name = "tx101_concept_c_rev2_11_assembly.step" if variant == "c_rev211" else "tx101_concept_c_rev2_10_assembly.step"
        exported_files.append(out_dir / asm_name)

    if export_link_meshes:
        exported_files.extend(_export_merged_link_stls(out_dir / "meshes", l1, l2))

    urdf_path = out_dir / f"{tag}.urdf"
    urdf_path.write_text(build_urdf_string(cad_report, use_mesh_visuals=export_link_meshes), encoding="utf-8")
    exported_files.append(urdf_path)

    mjcf_path = out_dir / f"{tag}.xml"
    mjcf_path.write_text(PHYS._build_xml(cad_report, with_tasks=False, with_static_payload=False), encoding="utf-8")
    exported_files.append(mjcf_path)

    files_sha: dict[str, str] = {}
    for f in sorted(set(exported_files)):
        if f.is_file():
            files_sha[str(f.relative_to(out_dir))] = _sha256_file(f)

    manifest = {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "variant": variant,
        "concept": cad_report["concept"],
        "solid_count": cad_report["solid_count"],
        "interference_free_all_poses": cad_report["interference_free_all_poses"],
        "total_robot_kg": cad_report["link_inertial_properties"]["total_robot_kg"],
        "kinematics_mm": cad_report["kinematics_mm"],
        "urdf_file": urdf_path.name,
        "mjcf_file": mjcf_path.name,
        "exported_file_count": len(files_sha),
        "files_sha256": files_sha,
    }
    (out_dir / "release_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> int:
    ap = argparse.ArgumentParser(description="Export TX-101 Concept C-Rev2.10/C-Rev2.11 URDF + MJCF + optional STL/STEP pack.")
    ap.add_argument("--variant", choices=("c_rev210", "c_rev211"), default="c_rev211")
    ap.add_argument("--out", type=Path, required=True, help="Output directory (MUST be outside git repo)")
    ap.add_argument("--with-link-meshes", action="store_true", help="Export 8 merged link visual STLs referenced by URDF")
    ap.add_argument("--with-parts", action="store_true", help="Export all 98/99 per-part single-manifold STLs")
    ap.add_argument("--with-step", action="store_true", help="Export labeled 98/99-solid AP214/AP242 STEP assembly")
    args = ap.parse_args()
    manifest = export_release_pack(
        out_dir=args.out,
        variant=args.variant,
        export_link_meshes=args.with_link_meshes,
        export_part_stls=args.with_parts,
        export_step=args.with_step,
    )
    print(json.dumps({k: v for k, v in manifest.items() if k != "files_sha256"}, indent=2))
    print(f"Exported {manifest['exported_file_count']} files -> {args.out}")
    return 0 if manifest["interference_free_all_poses"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
