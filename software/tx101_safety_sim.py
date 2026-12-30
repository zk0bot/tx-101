#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 RC2 — Pre-Bench Safety Screening Suite: Gate G15 (24 V Regen Bus) & Gate G9 (EPDM Bumper Impact).

WARNING: Screening simulation only. Physical oscilloscope proof (G15) and
compliant biofidelic impact testing >= 1 kHz (G9) remain MANDATORY OPEN GATES
before powered motion above 1.4 rad/s.

Usage:
    python software/tx101_safety_sim.py
"""
from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "osmesa")
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_MODEL = REPO_ROOT / "simulation" / "model_A_mu1p2_level.xml"

# Certified RC2 constants (DESIGN.md §§4, 7; ADR-003)
V_NOM = 24.0
V_DRIVER_ABS_MAX = 40.0
V_BUS_G15_CEILING = 33.0
TVS_VBR_MIN = 28.9       # SMCJ26A breakdown voltage @ 1 mA
TVS_VC_MAX = 42.1        # SMCJ26A clamp @ 35.7 A
TVS_I_MAX_CREDITED = 15.0
ISO_FORCE_CEILING_N = 280.0
ISO_CHEST_PRESSURE_N_CM2 = 240.0


def simulate_regen_bus(
    *,
    c_uf: float,
    e_regen_j: float,
    pulse_ms: float = 15.0,
    v0: float = V_NOM,
    chopper_on_v: float | None = 28.2,
    chopper_off_v: float = 27.7,
    r_dump_ohm: float = 3.3,
    enable_tvs: bool = True,
    i_load_a: float = 0.0,
    dt_s: float = 1e-5,
    total_s: float = 0.080,
) -> dict[str, Any]:
    """Time-domain ODE of C_bus * dV/dt = I_regen(t) - I_chopper(V) - I_tvs(V) - I_load.

    The regenerative energy pulse follows a half-sine power profile scaled so
    integral(P_regen(t) dt) == e_regen_j exactly over pulse_ms.
    """
    c_f = c_uf * 1e-6
    t_pulse = pulse_ms * 1e-3
    p_peak = (e_regen_j * math.pi) / (2.0 * t_pulse)  # integral_0^T sin(pi t/T) dt = 2T/pi
    r_tvs_dyn = (TVS_VC_MAX - TVS_VBR_MIN) / 35.7

    v = v0
    v_peak = v0
    i_tvs_peak = 0.0
    i_chop_peak = 0.0
    p_chop_peak = 0.0
    e_chop_j = 0.0
    e_tvs_j = 0.0
    chop_on = False
    n_steps = int(total_s / dt_s)

    for k in range(n_steps):
        t = k * dt_s
        p_reg = p_peak * math.sin(math.pi * t / t_pulse) if t <= t_pulse else 0.0
        i_reg = p_reg / max(v, 1.0)

        if chopper_on_v is not None:
            if not chop_on and v >= chopper_on_v:
                chop_on = True
            elif chop_on and v <= chopper_off_v:
                chop_on = False
        i_chop = (v / r_dump_ohm) if (chopper_on_v is not None and chop_on) else 0.0

        i_tvs = 0.0
        if enable_tvs and v > TVS_VBR_MIN:
            i_tvs = (v - TVS_VBR_MIN) / r_tvs_dyn

        dv = (i_reg - i_chop - i_tvs - i_load_a) / c_f * dt_s
        v = max(0.0, v + dv)

        if v > v_peak:
            v_peak = v
        if i_tvs > i_tvs_peak:
            i_tvs_peak = i_tvs
        if i_chop > i_chop_peak:
            i_chop_peak = i_chop
        p_chop = i_chop * v
        if p_chop > p_chop_peak:
            p_chop_peak = p_chop
        e_chop_j += p_chop * dt_s
        e_tvs_j += i_tvs * v * dt_s

    return {
        "c_uf": c_uf,
        "e_regen_j": e_regen_j,
        "pulse_ms": pulse_ms,
        "chopper_on_v": chopper_on_v,
        "r_dump_ohm": r_dump_ohm if chopper_on_v is not None else None,
        "v_peak_v": round(v_peak, 2),
        "v_final_v": round(v, 2),
        "i_tvs_peak_a": round(i_tvs_peak, 3),
        "i_chop_peak_a": round(i_chop_peak, 2),
        "p_chop_peak_w": round(p_chop_peak, 1),
        "e_chop_j": round(e_chop_j, 3),
        "e_tvs_j": round(e_tvs_j, 4),
        "p_avg_1stop_per_min_w": round(e_chop_j / 60.0, 4),
        "p_avg_1stop_per_5s_w": round(e_chop_j / 5.0, 3),
        "below_33v_g15_target": bool(v_peak < V_BUS_G15_CEILING),
        "below_40v_abs_max": bool(v_peak < V_DRIVER_ABS_MAX),
    }


def simulate_hotswap_droop(
    *,
    c_uf: float = 4700.0,
    v0: float = V_NOM,
    p_load_w: float = 23.0,
    t_gap_ms: float = 1.0,
) -> dict[str, Any]:
    """Constant-power bulk-cap hold-up droop during ideal-diode battery hot-swap gap."""
    c_f = c_uf * 1e-6
    t_gap_s = t_gap_ms * 1e-3
    e_needed = p_load_w * t_gap_s
    v_sq = max(0.0, v0 * v0 - 2.0 * e_needed / c_f)
    v_end = math.sqrt(v_sq)
    droop_pct = (v0 - v_end) / v0 * 100.0
    return {
        "c_uf": c_uf,
        "p_load_w": p_load_w,
        "t_gap_ms": t_gap_ms,
        "v_end_v": round(v_end, 3),
        "droop_pct": round(droop_pct, 2),
        "pass_lt_5pct": bool(droop_pct < 5.0),
    }


def run_g15_suite() -> dict[str, Any]:
    regen_cases = {
        "rc1_unsafe_1000uF_0p86J": simulate_regen_bus(
            c_uf=1000.0, e_regen_j=0.86, chopper_on_v=None, enable_tvs=False
        ),
        "rc2_passive_only_4700uF_1p45J": simulate_regen_bus(
            c_uf=4700.0, e_regen_j=1.45, chopper_on_v=None, enable_tvs=False
        ),
        "rc2_chopper_2p0ohm_4700uF_1p45J": simulate_regen_bus(
            c_uf=4700.0, e_regen_j=1.45, chopper_on_v=28.2, r_dump_ohm=2.0
        ),
        "rc2_chopper_3p3ohm_4700uF_1p45J": simulate_regen_bus(
            c_uf=4700.0, e_regen_j=1.45, chopper_on_v=28.2, r_dump_ohm=3.3
        ),
        "rc2_chopper_4p7ohm_4700uF_1p45J": simulate_regen_bus(
            c_uf=4700.0, e_regen_j=1.45, chopper_on_v=28.2, r_dump_ohm=4.7
        ),
    }
    hotswap_cases = [
        simulate_hotswap_droop(c_uf=4700.0, p_load_w=p_w, t_gap_ms=gap)
        for p_w in (23.0, 35.0)
        for gap in (0.5, 1.0, 2.0, 5.0)
    ]
    return {"regen_bus_cases": regen_cases, "hotswap_droop_cases": hotswap_cases}


def run_g9_bumper_sweep(model_path: Path = DEFAULT_MODEL) -> dict[str, Any]:
    """MuJoCo 4.2.0 compliant EPDM bumper impact screening across slews & solref."""
    import mujoco

    base_xml = model_path.read_text(encoding="utf-8")
    # Remove free crate so only arm->deck impact is measured cleanly
    base_xml = re.sub(r'<body name="crate".*?</body>', "", base_xml, flags=re.S)

    configs = [
        ("rigid_deck_0p002", "0.002 1"),
        ("epdm_thin_0p008", "0.008 1"),
        ("epdm_mid_0p014", "0.014 1"),
        ("epdm_thick_0p020", "0.020 1"),
    ]
    slews = (1.4, 2.0, 3.0, 4.0, 5.41, 6.2)
    buf = np.zeros(6)
    results: dict[str, list[dict[str, Any]]] = {}

    for cname, solref in configs:
        xml = re.sub(
            r'(<geom name="deck"[^>]*?)(/>)',
            rf'\1 solref="{solref}" solimp="0.9 0.95 0.001"\2',
            base_xml,
            count=1,
        )
        # Ensure arm geoms use matched compliance on contact
        xml = xml.replace('<geom condim="3" friction="0.8 0.02 0.01" />',
                          f'<geom condim="3" friction="0.8 0.02 0.01" solref="{solref}" solimp="0.9 0.95 0.001" />')
        model = mujoco.MjModel.from_xml_string(xml)
        deck_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "deck")
        rows = []
        for slew in slews:
            d = mujoco.MjData(model)
            d.qpos[1] = 0.162
            d.qvel[1] = slew
            mujoco.mj_forward(model, d)
            peak_f = 0.0
            dt = model.opt.timestep
            for _ in range(int(0.60 / dt)):
                # Coast with gravity + joint damping compensation (matches T5 coast)
                d.ctrl[:5] = d.qfrc_bias[:5] + 0.35 * d.qvel[:5]
                mujoco.mj_step(model, d)
                f_now = 0.0
                for c in range(d.ncon):
                    con = d.contact[c]
                    if con.geom1 == deck_id or con.geom2 == deck_id:
                        mujoco.mj_contactForce(model, d, c, buf)
                        f_now += abs(buf[0])
                if f_now > peak_f:
                    peak_f = f_now
            rows.append({
                "slew_rad_s": slew,
                "peak_force_n": round(peak_f, 2),
                "pressure_at_1p2cm2_n_cm2": round(peak_f / 1.20, 1),
                "pressure_at_2p0cm2_n_cm2": round(peak_f / 2.00, 1),
                "pass_280n_force": bool(peak_f <= ISO_FORCE_CEILING_N),
                "pass_240ncm2_at_1p2cm2": bool((peak_f / 1.20) <= ISO_CHEST_PRESSURE_N_CM2),
            })
        results[cname] = rows

    return {"note": "sim-validated coast screening only; G9 compliant biofidelic test stays OPEN", "configs": results}


def main() -> int:
    report = {
        "g15_power_bus": run_g15_suite(),
        "g9_epdm_bumper_sweep": run_g9_bumper_sweep(),
    }
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
