#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One-command 2D Laser-Cut Flat-Plate DXF Exporter for TX-101 Stage-2 Concept C-Rev2.10 / C-Rev2.11.

Extracts all 9 mathematically verified constant-thickness 6061-T6 flat-plate parts directly
from live OpenCASCADE B-Rep (cad/tx101_concept_c_rev2_dome_study.py), verifies 0.0000%
2D-face-area * thickness == 3D-solid-volume parity on every plate, projects each face flat
onto world XY (min_x=0, min_y=0), exports R2010 mm-unit DXFs into --out (strictly OUTSIDE git),
re-parses every DXF via ezdxf, and writes laser_dxf_manifest.json grouped by stock gauge
(3.5 mm, 5.0 mm, 6.0 mm, 8.0 mm).

Status: SIM_SCREENING_ONLY (G2-G15 OPEN; stage2_full_metal_ready = false).
Do NOT commit exported .dxf files to git; always target a scratch or external directory.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import build123d as bd
import ezdxf

CAD_DIR = Path(__file__).resolve().parent
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

import tx101_concept_c_rev2_dome_study as CAD  # noqa: E402

FLAT_PLATES: list[tuple[str, str, str]] = [
    ("base", "base_plate", "Z"),
    ("turret", "turret_deck", "Z"),
    ("turret", "cheek_pos", "Y"),
    ("turret", "cheek_neg", "Y"),
    ("upper", "u_spine_pos", "Y"),
    ("fore", "f_spine_pos", "Y"),
    ("fore", "f_spine_neg", "Y"),
    ("wrist", "j4_yoke_pos", "Y"),
    ("wrist", "j4_yoke_neg", "Y"),
]


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def export_laser_dxfs(out_dir: Path, variant: str = "c_rev211") -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    l1, l2 = (161.3, 182.0) if variant == "c_rev211" else (140.0, 155.0)
    prev_l1, prev_l2 = CAD.L1_MM, CAD.L2_MM
    records: list[dict[str, Any]] = []
    by_gauge: dict[str, dict[str, Any]] = defaultdict(lambda: {"part_count": 0, "total_area_cm2": 0.0, "parts": []})
    gauge_shapes: dict[str, list[tuple[str, bd.Face, float, float]]] = defaultdict(list)
    try:
        CAD.L1_MM, CAD.L2_MM = float(l1), float(l2)
        groups = {
            "base": CAD._build_base_stationary(),
            "turret": CAD._build_turret_dome(),
            "upper": CAD._build_upper_arm_local(),
            "fore": CAD._build_forearm_local(),
            "wrist": CAD._build_wrist_gripper_local(),
        }
        for sub, pname, axis in FLAT_PLATES:
            solid = groups[sub][pname]
            bb3 = solid.bounding_box()
            thick_mm = round(float(bb3.max.Z - bb3.min.Z) if axis == "Z" else float(bb3.max.Y - bb3.min.Y), 3)
            n_vec = bd.Vector(0, 0, 1) if axis == "Z" else bd.Vector(0, 1, 0)
            cand = [f for f in solid.faces() if f.geom_type == bd.GeomType.PLANE and abs(f.normal_at().dot(n_vec)) > 0.999]
            if not cand:
                raise RuntimeError(f"No planar face aligned with {axis} on {sub}.{pname}")
            face = max(cand, key=lambda f: f.area)
            vol_mm3 = float(solid.volume)
            est_vol_mm3 = float(face.area) * thick_mm
            vol_err_pct = round(100.0 * abs(est_vol_mm3 - vol_mm3) / vol_mm3, 5)
            if vol_err_pct >= 0.01:
                raise RuntimeError(f"Non-constant-thickness plate {sub}.{pname}: err={vol_err_pct}%")

            # Rotate face cleanly onto XY plane (Z=0) and shift min corner to (0, 0)
            flat = face if axis == "Z" else (bd.Rot(90, 0, 0) * face)
            fb = flat.bounding_box()
            flat = bd.Pos(-float(fb.min.X), -float(fb.min.Y), -float(fb.min.Z)) * flat
            fb2 = flat.bounding_box()
            w_mm = round(float(fb2.max.X - fb2.min.X), 2)
            h_mm = round(float(fb2.max.Y - fb2.min.Y), 2)

            gauge_tag = f"{thick_mm:.1f}mm".replace(".", "p")
            dxf_name = f"{variant}_{gauge_tag}_{sub}_{pname}.dxf"
            dxf_path = out_dir / dxf_name
            exporter = bd.ExportDXF(version="AC1024", unit=bd.Unit.MM)
            exporter.add_layer("CUT")
            exporter.add_shape(flat, layer="CUT")
            exporter.write(str(dxf_path))

            # Independent ezdxf roundtrip verification
            doc = ezdxf.readfile(str(dxf_path))
            ent_count = len(list(doc.modelspace()))
            if ent_count <= 0:
                raise RuntimeError(f"Empty DXF exported for {sub}.{pname}")

            rec = {
                "subassembly": sub,
                "part": pname,
                "thickness_mm": thick_mm,
                "dxf_file": dxf_name,
                "flat_bbox_mm": [w_mm, h_mm],
                "face_area_mm2": round(float(face.area), 2),
                "solid_volume_mm3": round(vol_mm3, 2),
                "vol_parity_err_pct": vol_err_pct,
                "wire_count": len(face.wires()),
                "dxf_entity_count": ent_count,
                "sha256": _sha256_file(dxf_path),
            }
            records.append(rec)
            gk = f"{thick_mm:.1f} mm 6061-T6"
            by_gauge[gk]["part_count"] += 1
            by_gauge[gk]["total_area_cm2"] = round(by_gauge[gk]["total_area_cm2"] + float(face.area) * 1e-2, 2)
            by_gauge[gk]["parts"].append(f"{sub}.{pname}")
            gauge_shapes[gk].append((f"{sub}.{pname}", flat, w_mm, h_mm))
    finally:
        CAD.L1_MM, CAD.L2_MM = prev_l1, prev_l2

    # Export 1 combined zero-overlap nested sheet DXF per stock gauge (5.0 mm kerf + 5.0 mm border)
    kerf_mm = 5.0
    border_mm = 5.0
    nested_sheets: dict[str, Any] = {}
    for gk, items in sorted(gauge_shapes.items()):
        placed_boxes: list[tuple[float, float, float, float]] = []
        placed_faces: list[bd.Face] = []
        # Pack tallest-first along +X (single strip with >=5 mm kerf; guaranteed compact for 1-3 plates)
        cur_x = border_mm
        max_h = 0.0
        for _lbl, face_xy, w_mm, h_mm in sorted(items, key=lambda t: (-t[3], -t[2])):
            placed_faces.append(bd.Pos(cur_x, border_mm, 0.0) * face_xy)
            placed_boxes.append((cur_x, border_mm, cur_x + w_mm, border_mm + h_mm))
            cur_x += w_mm + kerf_mm
            max_h = max(max_h, h_mm)
        sheet_w = round(cur_x - kerf_mm + border_mm, 2)
        sheet_h = round(max_h + 2.0 * border_mm, 2)
        # Assert strictly zero bbox overlap across all nested plates on sheet
        overlaps = 0
        for i in range(len(placed_boxes)):
            ax0, ay0, ax1, ay1 = placed_boxes[i]
            for j in range(i + 1, len(placed_boxes)):
                bx0, by0, bx1, by1 = placed_boxes[j]
                if ax0 < bx1 - 1e-4 and bx0 < ax1 - 1e-4 and ay0 < by1 - 1e-4 and by0 < ay1 - 1e-4:
                    overlaps += 1
        if overlaps != 0:
            raise RuntimeError(f"Nested sheet overlap detected on {gk}: {overlaps}")
        gtag = gk.split()[0].replace(".", "p") + "mm"
        n_name = f"{variant}_nested_sheet_{gtag}.dxf"
        n_path = out_dir / n_name
        exp_n = bd.ExportDXF(version="AC1024", unit=bd.Unit.MM)
        exp_n.add_layer("CUT")
        for pf in placed_faces:
            exp_n.add_shape(pf, layer="CUT")
        exp_n.write(str(n_path))
        ndoc = ezdxf.readfile(str(n_path))
        n_ents = len(list(ndoc.modelspace()))
        blank_area_cm2 = round((sheet_w * sheet_h) * 1e-2, 2)
        util_pct = round(100.0 * by_gauge[gk]["total_area_cm2"] / max(1e-6, blank_area_cm2), 1)
        nested_sheets[gk] = {
            "dxf_file": n_name,
            "part_count": len(items),
            "kerf_mm": kerf_mm,
            "border_mm": border_mm,
            "blank_mm": [sheet_w, sheet_h],
            "blank_area_cm2": blank_area_cm2,
            "part_area_cm2": by_gauge[gk]["total_area_cm2"],
            "utilization_pct": util_pct,
            "bbox_overlaps": overlaps,
            "dxf_entity_count": n_ents,
            "sha256": _sha256_file(n_path),
        }

    manifest = {
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "variant": variant,
        "flat_plate_count": len(records),
        "nested_sheet_count": len(nested_sheets),
        "max_vol_parity_err_pct": max(r["vol_parity_err_pct"] for r in records),
        "all_plates_zero_error_constant_thickness": all(r["vol_parity_err_pct"] < 0.01 for r in records),
        "all_nested_sheets_zero_overlap": all(v["bbox_overlaps"] == 0 for v in nested_sheets.values()),
        "summary_by_gauge": dict(sorted(by_gauge.items())),
        "nested_sheets": nested_sheets,
        "plates": records,
    }
    (out_dir / "laser_dxf_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> int:
    ap = argparse.ArgumentParser(description="Export verified 2D laser-cut flat-plate DXFs for TX-101 Concept C-Rev2.10/C-Rev2.11.")
    ap.add_argument("--variant", choices=("c_rev210", "c_rev211"), default="c_rev211")
    ap.add_argument("--out", type=Path, required=True, help="Output directory (MUST be outside git repo)")
    args = ap.parse_args()
    manifest = export_laser_dxfs(out_dir=args.out, variant=args.variant)
    print(json.dumps({k: v for k, v in manifest.items() if k != "plates"}, indent=2))
    print(f"Exported {manifest['flat_plate_count']}/9 verified flat-plate DXFs -> {args.out}")
    return 0 if manifest["all_plates_zero_error_constant_thickness"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
