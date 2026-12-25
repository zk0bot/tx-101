# SPDX-License-Identifier: Apache-2.0
"""TX-101 Pre-G3 Single-Sheet Laser-Cut Nesting & Stock Utilization Estimator.

Generates all 9 flat laser-cut DXF outlines directly from the 6 parametric
Build123d scripts (`G6`, `B6`, `G3` bench rig, `G11-FTO` strain-gauge flexure
finger, `G6/D2` locked-jackscrew belt tensioner, and `F2/G12` belt-access cover) into a temporary directory, parses real `ezdxf` bounds and
closed contours (`$INSUNITS == 4`, mm), packs parts deterministically onto
standard garage/supplier sheet blanks using MaxRects (0/90 deg rotation), and
verifies strict boundary + kerf-spacing invariants with zero overlap.

No binary CAD/DXF/SVG artifacts are committed to git. Run locally:
    python cad/tx101_sheet_nesting.py --out /tmp/tx101_nesting_out

Status: PRE_G3_NESTING_ESTIMATE — DO NOT send DXFs for production cutting
until motor/encoder/bearing datums close Gates G2, G3, G10, G11-FTO, and G13.
"""
from __future__ import annotations

import argparse
import html
import json
import math
import sys
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import ezdxf
from ezdxf import bbox as ezdxf_bbox
from ezdxf import path as ezdxf_path

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

import tx101_b6_battery_dock as b6_dock
import tx101_belt_access_cover as belt_cover
import tx101_belt_tensioner_audit as belt_tens
import tx101_g11_fto_strain_finger as g11_fto
import tx101_g3_bench_rig as g3_rig
import tx101_rc2_g6_proto as g6_proto

# Standard US garage/laser-shop blank sizes (mm) in ascending area order
STANDARD_SHEETS_MM: tuple[tuple[str, float, float], ...] = (
    ("12x12_in", 304.8, 304.8),
    ("12x24_in", 304.8, 609.6),
    ("18x24_in", 457.2, 609.6),
    ("24x24_in", 609.6, 609.6),
    ("24x36_in", 609.6, 914.4),
)

# Typical densities for mass estimation (kg/m^3 -> g/mm^3 = rho * 1e-6)
DENSITY_G_PER_MM3: dict[str, float] = {
    "6061-T6": 2700.0 * 1e-6,
    "5052-H32": 2680.0 * 1e-6,
}

# Reference OpenCASCADE B-Rep volumes (mm^3) from cad/README.md for cross-check
REF_OCCT_VOLUMES_MM3: dict[str, float] = {
    "flat_6061_base_turret_plate.dxf": 50063.1,
    "flat_6061_turret_side_plate.dxf": 46673.5,
    "flat_6061_b6_base_plate.dxf": 68089.2,
    "flat_6061_g3_bench_base_plate.dxf": 136013.0,
    "flat_6061_g3_bench_cheek.dxf": 104633.8,
    "flat_5052_g3_inertia_arm.dxf": 13866.5,
    "flat_6061_g11_fto_flexure_beam.dxf": 4962.2,
    "flat_6061_tensioner_base_plate.dxf": 12403.2,
    "flat_5052_f2_belt_access_cover.dxf": 4247.6,
}


@dataclass(frozen=True)
class FlatPartSpec:
    dxf_name: str
    part_label: str
    source_script: str
    alloy: str
    gauge_in: str
    gauge_mm: float
    qty: int


FLAT_PARTS_MANIFEST: tuple[FlatPartSpec, ...] = (
    FlatPartSpec(
        "flat_6061_base_turret_plate.dxf",
        "base_turret_plate_6061",
        "tx101_rc2_g6_proto.py",
        "6061-T6",
        '0.187"',
        4.75,
        1,
    ),
    FlatPartSpec(
        "flat_6061_turret_side_plate.dxf",
        "turret_side_plate_6061",
        "tx101_rc2_g6_proto.py",
        "6061-T6",
        '0.187"',
        4.75,
        2,
    ),
    FlatPartSpec(
        "flat_6061_b6_base_plate.dxf",
        "b6_base_plate_6061",
        "tx101_b6_battery_dock.py",
        "6061-T6",
        '0.187"',
        4.75,
        1,
    ),
    FlatPartSpec(
        "flat_6061_g3_bench_base_plate.dxf",
        "g3_bench_base_plate_6061",
        "tx101_g3_bench_rig.py",
        "6061-T6",
        '0.187"',
        4.75,
        1,
    ),
    FlatPartSpec(
        "flat_6061_g3_bench_cheek.dxf",
        "g3_bench_cheek_6061",
        "tx101_g3_bench_rig.py",
        "6061-T6",
        '0.187"',
        4.75,
        1,
    ),
    FlatPartSpec(
        "flat_6061_tensioner_base_plate.dxf",
        "tensioner_base_plate_6061",
        "tx101_belt_tensioner_audit.py",
        "6061-T6",
        '0.187"',
        4.75,
        2,
    ),
    FlatPartSpec(
        "flat_6061_g11_fto_flexure_beam.dxf",
        "g11_fto_flexure_beam_6061",
        "tx101_g11_fto_strain_finger.py",
        "6061-T6",
        '0.100"',
        2.54,
        2,
    ),
    FlatPartSpec(
        "flat_5052_g3_inertia_arm.dxf",
        "g3_bench_inertia_arm_5052",
        "tx101_g3_bench_rig.py",
        "5052-H32",
        '0.100"',
        2.54,
        1,
    ),
    FlatPartSpec(
        "flat_5052_f2_belt_access_cover.dxf",
        "f2_belt_access_cover_5052",
        "tx101_belt_access_cover.py",
        "5052-H32",
        '0.100"',
        2.54,
        1,
    ),
)


@dataclass
class ParsedPart:
    spec: FlatPartSpec
    insunits: int
    entity_count: int
    min_x: float
    min_y: float
    width_mm: float
    height_mm: float
    bbox_area_mm2: float
    net_area_mm2: float
    hole_count: int
    est_volume_mm3: float
    est_mass_g: float
    occt_ref_vol_mm3: float
    occt_vol_diff_pct: float
    # Normalized closed loops in local coords starting at (0, 0)
    loops: list[list[tuple[float, float]]]


@dataclass(frozen=True)
class PlacedPart:
    instance_id: str
    dxf_name: str
    part_label: str
    x_mm: float
    y_mm: float
    w_mm: float
    h_mm: float
    rotated_90: bool
    net_area_mm2: float
    bbox_area_mm2: float
    est_mass_g: float


@dataclass
class Rect:
    x: float
    y: float
    w: float
    h: float


def _signed_area(pts: list[tuple[float, float]]) -> float:
    if len(pts) < 3:
        return 0.0
    s = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def _dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _extract_closed_loops(msp, flatten_tol: float = 0.05, stitch_tol: float = 0.05) -> list[list[tuple[float, float]]]:
    """Convert DXF entities into stitched closed polyline loops."""
    open_chains: list[list[tuple[float, float]]] = []
    closed_loops: list[list[tuple[float, float]]] = []

    for entity in msp:
        try:
            p = ezdxf_path.make_path(entity)
        except Exception:
            continue
        pts = [(v.x, v.y) for v in p.flattening(distance=flatten_tol)]
        if len(pts) < 2:
            continue
        if _dist(pts[0], pts[-1]) <= stitch_tol and len(pts) >= 4:
            closed_loops.append(pts[:-1])
        else:
            open_chains.append(pts)

    # Greedy endpoint stitching for LINE + ARC contours emitted by ExportDXF
    remaining = list(open_chains)
    while remaining:
        chain = remaining.pop(0)
        changed = True
        while changed and _dist(chain[0], chain[-1]) > stitch_tol:
            changed = False
            tail = chain[-1]
            head = chain[0]
            best_idx = -1
            best_mode = ""
            best_d = stitch_tol
            for i, cand in enumerate(remaining):
                d_ts = _dist(tail, cand[0])
                if d_ts <= best_d:
                    best_d, best_idx, best_mode = d_ts, i, "ts"
                d_te = _dist(tail, cand[-1])
                if d_te <= best_d:
                    best_d, best_idx, best_mode = d_te, i, "te"
                d_he = _dist(head, cand[-1])
                if d_he <= best_d:
                    best_d, best_idx, best_mode = d_he, i, "he"
                d_hs = _dist(head, cand[0])
                if d_hs <= best_d:
                    best_d, best_idx, best_mode = d_hs, i, "hs"
            if best_idx >= 0:
                seg = remaining.pop(best_idx)
                if best_mode == "ts":
                    chain = chain + seg[1:]
                elif best_mode == "te":
                    chain = chain + list(reversed(seg[:-1]))
                elif best_mode == "he":
                    chain = seg[:-1] + chain
                else:  # hs
                    chain = list(reversed(seg[1:])) + chain
                changed = True
        if _dist(chain[0], chain[-1]) <= stitch_tol and len(chain) >= 4:
            closed_loops.append(chain[:-1])

    return closed_loops


def parse_dxf_part(dxf_path: Path, spec: FlatPartSpec) -> ParsedPart:
    doc = ezdxf.readfile(str(dxf_path))
    insunits = int(doc.header.get("$INSUNITS", 0))
    if insunits != 4:
        raise ValueError(f"{spec.dxf_name}: expected $INSUNITS=4 (mm), got {insunits}")
    msp = doc.modelspace()
    entity_count = sum(1 for _ in msp)
    if entity_count == 0:
        raise ValueError(f"{spec.dxf_name}: DXF contains zero entities")

    ext = ezdxf_bbox.extents(msp)
    min_x, min_y = float(ext.extmin.x), float(ext.extmin.y)
    w, h = float(ext.size.x), float(ext.size.y)
    loops_raw = _extract_closed_loops(msp)
    if not loops_raw:
        raise ValueError(f"{spec.dxf_name}: failed to reconstruct any closed loop")

    areas = [abs(_signed_area(loop)) for loop in loops_raw]
    outer_idx = max(range(len(areas)), key=lambda i: areas[i])
    outer_area = areas[outer_idx]
    hole_area = sum(a for i, a in enumerate(areas) if i != outer_idx)
    net_area = max(0.0, outer_area - hole_area)
    if net_area <= 0.0:
        raise ValueError(f"{spec.dxf_name}: non-positive net area {net_area}")

    # Shift loops so local origin is (0, 0)
    loops_norm = [[(x - min_x, y - min_y) for (x, y) in loop] for loop in loops_raw]
    est_vol = net_area * spec.gauge_mm
    est_mass = est_vol * DENSITY_G_PER_MM3[spec.alloy]
    ref_vol = REF_OCCT_VOLUMES_MM3[spec.dxf_name]
    diff_pct = 100.0 * (est_vol - ref_vol) / ref_vol

    return ParsedPart(
        spec=spec,
        insunits=insunits,
        entity_count=entity_count,
        min_x=min_x,
        min_y=min_y,
        width_mm=w,
        height_mm=h,
        bbox_area_mm2=w * h,
        net_area_mm2=net_area,
        hole_count=len(loops_raw) - 1,
        est_volume_mm3=est_vol,
        est_mass_g=est_mass,
        occt_ref_vol_mm3=ref_vol,
        occt_vol_diff_pct=diff_pct,
        loops=loops_norm,
    )


def _split_free_rects(free: list[Rect], placed: Rect, eps: float = 1e-9) -> list[Rect]:
    """MaxRects split step: carve placed rect out of intersecting free rects."""
    out: list[Rect] = []
    px1, py1, px2, py2 = placed.x, placed.y, placed.x + placed.w, placed.y + placed.h
    for r in free:
        rx1, ry1, rx2, ry2 = r.x, r.y, r.x + r.w, r.y + r.h
        if px2 <= rx1 + eps or px1 >= rx2 - eps or py2 <= ry1 + eps or py1 >= ry2 - eps:
            out.append(r)
            continue
        if py1 > ry1 + eps:
            out.append(Rect(rx1, ry1, r.w, py1 - ry1))
        if py2 < ry2 - eps:
            out.append(Rect(rx1, py2, r.w, ry2 - py2))
        if px1 > rx1 + eps:
            out.append(Rect(rx1, ry1, px1 - rx1, r.h))
        if px2 < rx2 - eps:
            out.append(Rect(px2, ry1, rx2 - px2, r.h))
    # Prune rects fully contained inside another free rect
    pruned: list[Rect] = []
    for i, a in enumerate(out):
        contained = False
        for j, b in enumerate(out):
            if i == j:
                continue
            if (
                a.x >= b.x - eps
                and a.y >= b.y - eps
                and a.x + a.w <= b.x + b.w + eps
                and a.y + a.h <= b.y + b.h + eps
            ):
                if a.w * a.h < b.w * b.h - eps or i > j:
                    contained = True
                    break
        if not contained:
            pruned.append(a)
    return pruned


def _pack_maxrects(
    instances: list[tuple[str, ParsedPart]],
    sheet_w: float,
    sheet_h: float,
    margin_mm: float,
    spacing_mm: float,
    heuristic: str = "bssf",
) -> list[PlacedPart] | None:
    """Deterministic MaxRects packer (0/90 deg) supporting BSSF and min-envelope BL."""
    usable_w = sheet_w - 2.0 * margin_mm
    usable_h = sheet_h - 2.0 * margin_mm
    if usable_w <= 0 or usable_h <= 0:
        return None
    # Expand usable area by +spacing on far edges because each placed item reserves +spacing
    free: list[Rect] = [Rect(margin_mm, margin_mm, usable_w + spacing_mm, usable_h + spacing_mm)]
    placed_list: list[PlacedPart] = []
    cur_max_x = margin_mm
    cur_max_y = margin_mm

    for inst_id, part in instances:
        best_score: tuple[float, float, float] | None = None
        best_choice: tuple[float, float, float, float, bool] | None = None
        orientations = [(part.width_mm, part.height_mm, False)]
        if abs(part.width_mm - part.height_mm) > 1e-6:
            orientations.append((part.height_mm, part.width_mm, True))
        for ow, oh, rot in orientations:
            pw, ph = ow + spacing_mm, oh + spacing_mm
            for fr in free:
                if pw <= fr.w + 1e-9 and ph <= fr.h + 1e-9:
                    if heuristic == "bssf":
                        short_left = min(fr.w - pw, fr.h - ph)
                        long_left = max(fr.w - pw, fr.h - ph)
                        score = (short_left, long_left, fr.y)
                    else:  # min_blank: minimize resulting bounding blank envelope
                        nx = max(cur_max_x, fr.x + ow)
                        ny = max(cur_max_y, fr.y + oh)
                        env = (nx + margin_mm) * (ny + margin_mm)
                        score = (env, ny, fr.x)
                    if best_score is None or score < best_score:
                        best_score = score
                        best_choice = (fr.x, fr.y, ow, oh, rot)
        if best_choice is None:
            return None
        px, py, ow, oh, rot = best_choice
        cur_max_x = max(cur_max_x, px + ow)
        cur_max_y = max(cur_max_y, py + oh)
        placed_list.append(
            PlacedPart(
                instance_id=inst_id,
                dxf_name=part.spec.dxf_name,
                part_label=part.spec.part_label,
                x_mm=px,
                y_mm=py,
                w_mm=ow,
                h_mm=oh,
                rotated_90=rot,
                net_area_mm2=part.net_area_mm2,
                bbox_area_mm2=part.bbox_area_mm2,
                est_mass_g=part.est_mass_g,
            )
        )
        free = _split_free_rects(free, Rect(px, py, ow + spacing_mm, oh + spacing_mm))
    return placed_list


def verify_placement(
    placed: list[PlacedPart],
    sheet_w: float,
    sheet_h: float,
    margin_mm: float,
    spacing_mm: float,
    tol: float = 1e-6,
) -> None:
    """Assert strict perimeter margin and pairwise kerf-gap invariants."""
    for p in placed:
        assert p.x_mm >= margin_mm - tol, f"{p.instance_id} violates left margin"
        assert p.y_mm >= margin_mm - tol, f"{p.instance_id} violates bottom margin"
        assert p.x_mm + p.w_mm <= sheet_w - margin_mm + tol, f"{p.instance_id} violates right margin"
        assert p.y_mm + p.h_mm <= sheet_h - margin_mm + tol, f"{p.instance_id} violates top margin"

    for i in range(len(placed)):
        a = placed[i]
        for j in range(i + 1, len(placed)):
            b = placed[j]
            dx = max(b.x_mm - (a.x_mm + a.w_mm), a.x_mm - (b.x_mm + b.w_mm))
            dy = max(b.y_mm - (a.y_mm + a.h_mm), a.y_mm - (b.y_mm + b.h_mm))
            sep = max(dx, dy)
            assert sep >= spacing_mm - tol, (
                f"Overlap/kerf violation between {a.instance_id} and {b.instance_id}: "
                f"sep={sep:.4f} mm < required {spacing_mm:.4f} mm"
            )


def nest_group(
    group_name: str,
    parts: list[ParsedPart],
    margin_mm: float = 6.35,
    spacing_mm: float = 3.175,
    sheets: Iterable[tuple[str, float, float]] = STANDARD_SHEETS_MM,
) -> dict:
    instances: list[tuple[str, ParsedPart]] = []
    for p in parts:
        for idx in range(p.spec.qty):
            suffix = f"_{idx + 1}" if p.spec.qty > 1 else ""
            instances.append((f"{p.spec.part_label}{suffix}", p))

    sorts = [
        ("area_desc", sorted(instances, key=lambda it: (-it[1].bbox_area_mm2, -max(it[1].width_mm, it[1].height_mm)))),
        ("max_side_desc", sorted(instances, key=lambda it: (-max(it[1].width_mm, it[1].height_mm), -it[1].bbox_area_mm2))),
    ]

    for sheet_name, sw, sh in sheets:
        best_layout: list[PlacedPart] | None = None
        best_sort = ""
        best_used_area = float("inf")
        for sort_name, ordered in sorts:
            for heuristic in ("bssf", "min_blank"):
                res = _pack_maxrects(ordered, sw, sh, margin_mm, spacing_mm, heuristic=heuristic)
                if res is None:
                    continue
                verify_placement(res, sw, sh, margin_mm, spacing_mm)
                max_x = max(p.x_mm + p.w_mm for p in res)
                max_y = max(p.y_mm + p.h_mm for p in res)
                used_area = (max_x + margin_mm) * (max_y + margin_mm)
                if used_area < best_used_area:
                    best_used_area = used_area
                    best_layout = res
                    best_sort = f"{sort_name}+{heuristic}"
        if best_layout is not None:
            sheet_area = sw * sh
            total_bbox = sum(p.bbox_area_mm2 for p in best_layout)
            total_net = sum(p.net_area_mm2 for p in best_layout)
            total_mass = sum(p.est_mass_g for p in best_layout)
            min_w = max(p.x_mm + p.w_mm for p in best_layout) + margin_mm
            min_h = max(p.y_mm + p.h_mm for p in best_layout) + margin_mm
            return {
                "group": group_name,
                "recommended_sheet": sheet_name,
                "sheet_w_mm": sw,
                "sheet_h_mm": sh,
                "sheet_area_mm2": round(sheet_area, 1),
                "min_bounding_blank_mm": [round(min_w, 2), round(min_h, 2)],
                "margin_mm": margin_mm,
                "spacing_mm": spacing_mm,
                "packer_sort": best_sort,
                "instance_count": len(best_layout),
                "total_bbox_area_mm2": round(total_bbox, 1),
                "total_net_part_area_mm2": round(total_net, 1),
                "utilization_bbox_pct": round(100.0 * total_bbox / sheet_area, 2),
                "utilization_net_pct": round(100.0 * total_net / sheet_area, 2),
                "utilization_in_min_blank_net_pct": round(100.0 * total_net / (min_w * min_h), 2),
                "total_part_mass_g": round(total_mass, 1),
                "zero_overlap_verified": True,
                "placements": [asdict(p) for p in best_layout],
            }

    raise RuntimeError(f"Group {group_name}: parts do not fit on any standard sheet size")


def write_nesting_svg(out_path: Path, nest_result: dict, parts_by_dxf: dict[str, ParsedPart]) -> None:
    """Write a self-contained SVG preview using real DXF contours (zero external deps)."""
    sw = float(nest_result["sheet_w_mm"])
    sh = float(nest_result["sheet_h_mm"])
    margin = float(nest_result["margin_mm"])
    pad = 24.0
    scale = 2.0
    vw = (sw + 2 * pad) * scale
    vh = (sh + 2 * pad + 26.0) * scale

    def tx(x: float) -> float:
        return (pad + x) * scale

    def ty(y: float) -> float:
        return (pad + (sh - y)) * scale

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{vw:.0f}" height="{vh:.0f}" viewBox="0 0 {vw:.0f} {vh:.0f}">',
        '<rect width="100%" height="100%" fill="#0f172a"/>',
        f'<text x="{tx(0):.1f}" y="26" fill="#e2e8f0" font-family="monospace" font-size="14" font-weight="bold">'
        f'{html.escape(nest_result["group"])} — {nest_result["recommended_sheet"]} '
        f'({sw:.1f}×{sh:.1f} mm) | net util {nest_result["utilization_net_pct"]:.1f}% '
        f'(min blank {nest_result["min_bounding_blank_mm"][0]:.1f}×{nest_result["min_bounding_blank_mm"][1]:.1f} mm)</text>',
        f'<rect x="{tx(0):.2f}" y="{ty(sh):.2f}" width="{sw * scale:.2f}" height="{sh * scale:.2f}" '
        f'fill="#1e293b" stroke="#94a3b8" stroke-width="1.5"/>',
        f'<rect x="{tx(margin):.2f}" y="{ty(sh - margin):.2f}" width="{(sw - 2 * margin) * scale:.2f}" '
        f'height="{(sh - 2 * margin) * scale:.2f}" fill="none" stroke="#475569" stroke-dasharray="6,4" stroke-width="1"/>',
    ]

    palette = ["#38bdf8", "#34d399", "#fbbf24", "#a78bfa", "#f472b6", "#fb923c"]
    for idx, pl in enumerate(nest_result["placements"]):
        part = parts_by_dxf[pl["dxf_name"]]
        px, py = float(pl["x_mm"]), float(pl["y_mm"])
        rot = bool(pl["rotated_90"])
        color = palette[idx % len(palette)]
        d_parts: list[str] = []
        for loop in part.loops:
            pts_svg: list[str] = []
            for lx, ly in loop:
                if rot:
                    rx, ry = ly, part.width_mm - lx
                else:
                    rx, ry = lx, ly
                pts_svg.append(f"{tx(px + rx):.2f},{ty(py + ry):.2f}")
            d_parts.append("M " + " L ".join(pts_svg) + " Z")
        path_d = " ".join(d_parts)
        lines.append(
            f'<path d="{path_d}" fill="{color}" fill-opacity="0.28" fill-rule="evenodd" '
            f'stroke="{color}" stroke-width="1.4"/>'
        )
        cx = tx(px + pl["w_mm"] * 0.5)
        cy = ty(py + pl["h_mm"] * 0.5)
        lbl = html.escape(pl["instance_id"])
        lines.append(
            f'<text x="{cx:.1f}" y="{cy:.1f}" text-anchor="middle" dominant-baseline="middle" '
            f'fill="#f8fafc" font-family="monospace" font-size="9.5">{lbl}</text>'
        )

    lines.append(
        f'<text x="{tx(0):.1f}" y="{vh - 12:.1f}" fill="#94a3b8" font-family="monospace" font-size="11">'
        f'zk0.bot | PRE_G3_NESTING_ESTIMATE (DO NOT CUT) | margin={margin:.3f}mm spacing={nest_result["spacing_mm"]:.3f}mm | '
        f'{nest_result["total_part_mass_g"]:.1f}g net parts</text>'
    )
    lines.append("</svg>")
    out_path.write_text("\n".join(lines), encoding="utf-8")


def generate_all_dxfs(dxf_dir: Path) -> None:
    g6_proto.build_flat_dxf_profiles(dxf_dir)
    b6_dock.export_base_dxf(dxf_dir)
    g3_rig.build_dxfs(dxf_dir)
    g11_fto.build_beam_dxf(dxf_dir)
    belt_tens.export_base_plate_dxf(dxf_dir / "flat_6061_tensioner_base_plate.dxf")
    from build123d import ExportDXF

    dxf_exp = ExportDXF(version="R2010", unit="mm")
    dxf_exp.add_shape(belt_cover.build_cover_dxf_sketch())
    dxf_exp.write(str(dxf_dir / "flat_5052_f2_belt_access_cover.dxf"))


def run_nesting(out_dir: Path, margin_mm: float = 6.35, spacing_mm: float = 3.175) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="tx101_dxf_src_") as td:
        dxf_dir = Path(td)
        generate_all_dxfs(dxf_dir)
        parsed: list[ParsedPart] = []
        parts_by_dxf: dict[str, ParsedPart] = {}
        for spec in FLAT_PARTS_MANIFEST:
            p = parse_dxf_part(dxf_dir / spec.dxf_name, spec)
            parsed.append(p)
            parts_by_dxf[spec.dxf_name] = p

    # Cross-check DXF 2D net area * gauge vs OpenCASCADE 3D B-Rep volume (tolerance 2.0%)
    for p in parsed:
        assert abs(p.occt_vol_diff_pct) <= 2.0, (
            f"{p.spec.dxf_name}: DXF net volume {p.est_volume_mm3:.1f} diverges "
            f"{p.occt_vol_diff_pct:+.2f}% from OCCT ref {p.occt_ref_vol_mm3:.1f}"
        )

    # Strict alloy + gauge separation
    groups_strict: dict[str, list[ParsedPart]] = {}
    for p in parsed:
        key = f"{p.spec.gauge_in}_{p.spec.alloy}".replace('"', "in")
        groups_strict.setdefault(key, []).append(p)

    strict_results = []
    for gname in sorted(groups_strict.keys()):
        res = nest_group(gname, groups_strict[gname], margin_mm=margin_mm, spacing_mm=spacing_mm)
        strict_results.append(res)
        write_nesting_svg(out_dir / f"tx101_nesting_{gname}.svg", res, parts_by_dxf)

    # Optional consolidation check: flat 0.100" inertia arm moved onto 0.100" 6061-T6 sheet
    # (never downgrade G11-FTO flexure beam from 6061-T6 to 5052-H32!)
    parts_0100_consolidated = [p for p in parsed if p.spec.gauge_in == '0.100"']
    consolidated_0100 = nest_group(
        "0.100in_6061-T6_consolidated_optional",
        parts_0100_consolidated,
        margin_mm=margin_mm,
        spacing_mm=spacing_mm,
    )
    write_nesting_svg(out_dir / "tx101_nesting_0.100in_consolidated_optional.svg", consolidated_0100, parts_by_dxf)

    report = {
        "status": "PRE_G3_NESTING_ESTIMATE — DO NOT CUT PRODUCTION METAL",
        "margin_mm": margin_mm,
        "spacing_mm": spacing_mm,
        "total_unique_dxfs": len(parsed),
        "total_flat_instances": sum(p.spec.qty for p in parsed),
        "parts": [
            {
                "dxf_name": p.spec.dxf_name,
                "part_label": p.spec.part_label,
                "source_script": p.spec.source_script,
                "alloy": p.spec.alloy,
                "gauge_in": p.spec.gauge_in,
                "gauge_mm": p.spec.gauge_mm,
                "qty": p.spec.qty,
                "insunits": p.insunits,
                "entity_count": p.entity_count,
                "width_mm": round(p.width_mm, 2),
                "height_mm": round(p.height_mm, 2),
                "bbox_area_mm2": round(p.bbox_area_mm2, 1),
                "net_area_mm2": round(p.net_area_mm2, 1),
                "hole_count": p.hole_count,
                "est_volume_mm3": round(p.est_volume_mm3, 1),
                "occt_ref_vol_mm3": p.occt_ref_vol_mm3,
                "occt_vol_diff_pct": round(p.occt_vol_diff_pct, 2),
                "est_mass_g": round(p.est_mass_g, 1),
            }
            for p in parsed
        ],
        "strict_alloy_sheets": strict_results,
        "optional_0100in_6061_consolidation": consolidated_0100,
        "metallurgy_note": (
            "g3_bench_inertia_arm_5052 is flat/unbent and may optionally move to 0.100in 6061-T6 "
            "to eliminate one sheet SKU (mass delta ~+0.24 g from 2700 vs 2680 kg/m^3). "
            "DO NOT downgrade g11_fto_flexure_beam_6061 to 5052-H32 without recalculating "
            "Euler-Bernoulli yield and fatigue margins."
        ),
    }
    (out_dir / "tx101_sheet_nesting_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="TX-101 single-sheet laser-cut nesting estimator")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for JSON + SVG previews")
    parser.add_argument("--margin-mm", type=float, default=6.35, help="Perimeter sheet margin (default 0.25 in)")
    parser.add_argument("--spacing-mm", type=float, default=3.175, help="Min part-to-part gap/kerf (default 0.125 in)")
    args = parser.parse_args()
    report = run_nesting(args.out, margin_mm=args.margin_mm, spacing_mm=args.spacing_mm)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
