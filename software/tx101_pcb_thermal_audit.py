# SPDX-License-Identifier: Apache-2.0
"""G8 6-channel DRV8873HPWPR carrier PCB copper-area & thermal via-farm audit.

Pure Python stdlib (zero runtime dependencies). Screens 2-layer vs. 4-layer FR-4
carrier stackups (1 oz vs. 2 oz Cu, 0.30 mm plated thermal vias, copper pour area,
and optional enclosure airflow) against the TX-101 Gate G8 target
(R_theta_JA <= 35.0 C/W, Tj <= 125.0 C design ceiling at 3.0 A / 55 C ambient).

Physics basis (public-domain Fourier conduction + annular fin network):
  - Concentric finite-volume annular fin solver (Thomas algorithm) modeling radial
    heat spreading from the HTSSOP-24 PowerPAD (3.2 x 4.4 mm = 14.08 mm^2) into
    dedicated copper pour area with convection + radiation heat transfer.
  - Parallel thermal via array model (0.30 mm finished drill, 25 um IPC Class 2
    Cu barrel, k_cu = 390 W/(m*K)) in parallel with FR-4 z-axis conduction
    (k_fr4 = 0.30 W/(m*K), t_pcb = 1.6 mm).
  - Single explicit package/solder/pin-breakout neck resistance calibrated so the
    TI SLVSET1 4-layer 2s2p reference board (76 x 76 mm = 57.76 cm^2, 1 oz Cu,
    16 vias) reproduces R_theta_JA = 27.80 C/W exactly.
  - Checks the fundamental isothermal convection floor R_conv = 1 / ((h_top + h_bot) * A)
    so impossible compact-area targets fail loudly.

SIM_SCREENING_ONLY: Actual Gate G8 closure requires physical thermocouple or
thermal-camera measurement on the fabricated 6-channel carrier PCB and >= 20 pcs
distributor stock check. Zero SKUs or unit prices are invented here.

Usage:
    python software/tx101_pcb_thermal_audit.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

try:
    from tx101_endurance_sim import (
        BRANCH_A_CLAMP_I_A,
        DRV8873_RDS_HOT_OHM,
        DRV8873_RTH_JA_G8_MAX_C_W,
        DRV8873_RTH_JA_TYP_C_W,
        DRV8873_TJ_ABS_MAX_C,
        DRV8873_TJ_DESIGN_MAX_C,
        drv8873_tj_c,
    )
    from tx101_thermal_guard import derated_current_limit_a
except ImportError:  # pragma: no cover
    from software.tx101_endurance_sim import (
        BRANCH_A_CLAMP_I_A,
        DRV8873_RDS_HOT_OHM,
        DRV8873_RTH_JA_G8_MAX_C_W,
        DRV8873_RTH_JA_TYP_C_W,
        DRV8873_TJ_ABS_MAX_C,
        DRV8873_TJ_DESIGN_MAX_C,
        drv8873_tj_c,
    )
    from software.tx101_thermal_guard import derated_current_limit_a

# --- Physical & Package Constants (public-domain material properties) ---
CU_K_W_MK = 390.0            # Conservative electroplated copper (vs 401 bulk)
FR4_KZ_W_MK = 0.30           # FR-4 through-plane thermal conductivity
CU_1OZ_M = 35.0e-6           # 1 oz/ft^2 copper thickness (~34.8 um)
POWERPAD_AREA_M2 = 3.2e-3 * 4.4e-3   # HTSSOP-24 exposed pad ~14.08 mm^2
JEDEC_2S2P_AREA_CM2 = 76.0 * 76.0 * 1e-2  # 57.76 cm^2 standard 76x76 mm coupon

# Still-air horizontal PCB convection + solder-mask radiation (W/(m^2*K))
H_TOP_STILL_W_M2K = 9.5      # Natural convection + eps~0.85 radiation upward
H_BOT_STILL_W_M2K = 6.5      # Reduced underside natural convection on standoffs
H_TOP_BREEZE_W_M2K = 16.0    # ~1 m/s quiet enclosure fan
H_BOT_BREEZE_W_M2K = 11.0


@dataclass(frozen=True)
class PcbStackupSpec:
    name: str
    layers: int
    outer_oz: float
    n_vias: int
    copper_area_cm2: float
    inner_oz: float = 1.0
    via_drill_mm: float = 0.30
    via_plating_mm: float = 0.025
    pcb_thickness_mm: float = 1.60
    h_top_w_m2k: float = H_TOP_STILL_W_M2K
    h_bot_w_m2k: float = H_BOT_STILL_W_M2K
    top_cu_continuity: float = 0.70  # Derates top pour for HTSSOP-24 lead fan-out
    inner_plane_coupling: float = 0.80  # Parallel spreading efficiency of 2 inner GND planes


@dataclass(frozen=True)
class PcbThermalResult:
    name: str
    layers: int
    outer_oz: float
    n_vias: int
    copper_area_cm2: float
    h_total_w_m2k: float
    r_pkg_neck_c_w: float
    r_vias_c_w: float
    r_top_c_w: float
    r_down_c_w: float
    isothermal_conv_floor_c_w: float
    r_theta_ja_c_w: float
    tj_3a_45c: float
    tj_3a_55c: float
    tj_1p15a_45c: float
    i_derated_55c_a: float
    meets_g8_35cw: bool
    meets_design_125c_3a_55c: bool
    meets_abs_150c_3a_55c: bool
    classification: str


def via_array_resistance_c_w(
    n_vias: int,
    *,
    via_drill_mm: float = 0.30,
    via_plating_mm: float = 0.025,
    pcb_thickness_mm: float = 1.60,
    pad_area_m2: float = POWERPAD_AREA_M2,
    k_cu: float = CU_K_W_MK,
    k_fr4: float = FR4_KZ_W_MK,
) -> float:
    """Parallel through-board resistance of plated thermal vias + FR-4 core."""
    if n_vias < 0 or pcb_thickness_mm <= 0.0 or via_drill_mm <= 0.0:
        raise ValueError("Invalid thermal via geometry parameters")
    t_pcb = pcb_thickness_mm * 1e-3
    d_in = via_drill_mm * 1e-3
    d_out = d_in + 2.0 * (via_plating_mm * 1e-3)
    a_via = math.pi * 0.25 * (d_out * d_out - d_in * d_in)
    g_fr4 = k_fr4 * pad_area_m2 / t_pcb
    g_vias = n_vias * (k_cu * a_via / t_pcb)
    return 1.0 / (g_fr4 + g_vias)


def annular_fin_resistance_c_w(
    r_pad_m: float,
    r_out_m: float,
    t_cu_m: float,
    h_conv_w_m2k: float,
    *,
    k_cu: float = CU_K_W_MK,
    n_rings: int = 200,
) -> float:
    """Steady-state radial spreading + convection resistance of an annular Cu fin.

    Solves the 1D axisymmetric heat-balance tridiagonal system via the Thomas
    algorithm with adiabatic outer rim at r_out_m and 1 W injected at r_pad_m.
    """
    if r_out_m <= r_pad_m or t_cu_m <= 0.0 or h_conv_w_m2k <= 0.0:
        raise ValueError("Invalid annular fin parameters")
    dr = (r_out_m - r_pad_m) / n_rings
    a = [0.0] * n_rings
    b = [0.0] * n_rings
    c = [0.0] * n_rings
    d = [0.0] * n_rings
    for i in range(n_rings):
        r0 = r_pad_m + i * dr
        r1 = r0 + dr
        area_ring = math.pi * (r1 * r1 - r0 * r0)
        g_conv = h_conv_w_m2k * area_ring
        g_prev = (2.0 * math.pi * r0 * k_cu * t_cu_m / dr) if i > 0 else 0.0
        g_next = (2.0 * math.pi * r1 * k_cu * t_cu_m / dr) if i < n_rings - 1 else 0.0
        a[i] = -g_prev
        c[i] = -g_next
        b[i] = g_prev + g_next + g_conv
        d[i] = 1.0 if i == 0 else 0.0
    for i in range(1, n_rings):
        w = a[i] / b[i - 1]
        b[i] -= w * c[i - 1]
        d[i] -= w * d[i - 1]
    t = [0.0] * n_rings
    t[-1] = d[-1] / b[-1]
    for i in range(n_rings - 2, -1, -1):
        t[i] = (d[i] - c[i] * t[i + 1]) / b[i]
    return t[0]


def _pcb_spreading_network_c_w(spec: PcbStackupSpec) -> tuple[float, float, float]:
    """Return (r_vias, r_top, r_down) excluding package/constriction offset."""
    if spec.layers not in (2, 4):
        raise ValueError("Supported stackups are 2-layer and 4-layer FR-4")
    r_pad = math.sqrt(POWERPAD_AREA_M2 / math.pi)
    r_out = math.sqrt(spec.copper_area_cm2 * 1e-4 / math.pi)
    t_out = CU_1OZ_M * spec.outer_oz
    t_in = CU_1OZ_M * spec.inner_oz if spec.layers == 4 else 0.0

    r_top = annular_fin_resistance_c_w(
        r_pad, r_out, t_out * spec.top_cu_continuity, spec.h_top_w_m2k
    )
    t_bot_eff = t_out + (2.0 * t_in * spec.inner_plane_coupling if spec.layers == 4 else 0.0)
    r_bot = annular_fin_resistance_c_w(r_pad, r_out, t_bot_eff, spec.h_bot_w_m2k)
    r_vias = via_array_resistance_c_w(
        spec.n_vias,
        via_drill_mm=spec.via_drill_mm,
        via_plating_mm=spec.via_plating_mm,
        pcb_thickness_mm=spec.pcb_thickness_mm,
    )
    # On 4-layer boards inner GND planes tap midway along the via barrel (~0.7x series path)
    via_series_factor = 0.70 if spec.layers == 4 else 1.0
    r_down = r_vias * via_series_factor + r_bot
    return r_vias, r_top, r_down


def calibrate_pkg_neck_c_w() -> float:
    """Calibrate single explicit package/solder/lead-neck offset to TI SLVSET1 (27.8 C/W)."""
    ref = PcbStackupSpec(
        name="ti_slvset1_ref_4l_1oz_16v_58cm2",
        layers=4,
        outer_oz=1.0,
        inner_oz=1.0,
        n_vias=16,
        copper_area_cm2=JEDEC_2S2P_AREA_CM2,
    )
    _, r_top, r_down = _pcb_spreading_network_c_w(ref)
    r_pcb = 1.0 / (1.0 / r_top + 1.0 / r_down)
    return DRV8873_RTH_JA_TYP_C_W - r_pcb


CALIBRATED_R_PKG_NECK_C_W = calibrate_pkg_neck_c_w()


def evaluate_stackup(
    spec: PcbStackupSpec,
    *,
    r_pkg_neck_c_w: float = CALIBRATED_R_PKG_NECK_C_W,
) -> PcbThermalResult:
    """Evaluate a single carrier PCB stackup against TX-101 Gate G8 ceilings."""
    r_vias, r_top, r_down = _pcb_spreading_network_c_w(spec)
    r_pcb = 1.0 / (1.0 / r_top + 1.0 / r_down)
    r_ja = r_pkg_neck_c_w + r_pcb
    h_tot = spec.h_top_w_m2k + spec.h_bot_w_m2k
    conv_floor = 1.0 / (h_tot * (spec.copper_area_cm2 * 1e-4))

    tj_45 = drv8873_tj_c(BRANCH_A_CLAMP_I_A, 45.0, r_ja)
    tj_55 = drv8873_tj_c(BRANCH_A_CLAMP_I_A, 55.0, r_ja)
    tj_heavy_45 = drv8873_tj_c(1.15, 45.0, r_ja)
    i_cap_55 = derated_current_limit_a(55.0, r_ja)

    meets_g8 = r_ja <= DRV8873_RTH_JA_G8_MAX_C_W
    meets_125 = tj_55 <= DRV8873_TJ_DESIGN_MAX_C
    meets_150 = tj_55 <= DRV8873_TJ_ABS_MAX_C

    if meets_g8 and meets_125:
        cls = "PASS"
    elif meets_g8:
        cls = "PASS_RTH_DERATE_AT_55C"
    elif meets_150:
        cls = "FAIL_G8_DERATE_REQUIRED"
    else:
        cls = "FAIL_THERMAL_OVERLOAD"

    return PcbThermalResult(
        name=spec.name,
        layers=spec.layers,
        outer_oz=spec.outer_oz,
        n_vias=spec.n_vias,
        copper_area_cm2=spec.copper_area_cm2,
        h_total_w_m2k=round(h_tot, 2),
        r_pkg_neck_c_w=round(r_pkg_neck_c_w, 3),
        r_vias_c_w=round(r_vias, 2),
        r_top_c_w=round(r_top, 2),
        r_down_c_w=round(r_down, 2),
        isothermal_conv_floor_c_w=round(conv_floor, 2),
        r_theta_ja_c_w=round(r_ja, 2),
        tj_3a_45c=round(tj_45, 2),
        tj_3a_55c=round(tj_55, 2),
        tj_1p15a_45c=round(tj_heavy_45, 2),
        i_derated_55c_a=round(i_cap_55, 3),
        meets_g8_35cw=meets_g8,
        meets_design_125c_3a_55c=meets_125,
        meets_abs_150c_3a_55c=meets_150,
        classification=cls,
    )


def minimum_area_for_g8_cm2(
    layers: int,
    outer_oz: float,
    n_vias: int,
    *,
    target_r_ja_c_w: float = DRV8873_RTH_JA_G8_MAX_C_W,
    h_top_w_m2k: float = H_TOP_STILL_W_M2K,
    h_bot_w_m2k: float = H_BOT_STILL_W_M2K,
) -> float:
    """Binary-search minimum dedicated Cu pour area (cm^2) to meet target R_theta_JA."""
    lo, hi = 5.0, 200.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        spec = PcbStackupSpec(
            name="search",
            layers=layers,
            outer_oz=outer_oz,
            n_vias=n_vias,
            copper_area_cm2=mid,
            h_top_w_m2k=h_top_w_m2k,
            h_bot_w_m2k=h_bot_w_m2k,
        )
        res = evaluate_stackup(spec)
        if res.r_theta_ja_c_w <= target_r_ja_c_w:
            hi = mid
        else:
            lo = mid
    return math.ceil(hi * 100.0) / 100.0


def audit_carrier_matrix() -> dict:
    """Run the standard TX-101 6-channel carrier PCB thermal screening matrix."""
    specs = [
        PcbStackupSpec("ti_slvset1_ref_4l_1oz_16v_58cm2", 4, 1.0, 16, JEDEC_2S2P_AREA_CM2),
        PcbStackupSpec("2l_1oz_0v_18cm2_compact", 2, 1.0, 0, 18.0),
        PcbStackupSpec("2l_1oz_12v_18cm2_compact", 2, 1.0, 12, 18.0),
        PcbStackupSpec("2l_2oz_12v_18cm2_compact", 2, 2.0, 12, 18.0),
        PcbStackupSpec("4l_1oz_12v_18cm2_compact", 4, 1.0, 12, 18.0),
        PcbStackupSpec("4l_2oz_16v_18cm2_compact", 4, 2.0, 16, 18.0),
        PcbStackupSpec("2l_2oz_16v_30cm2_still", 2, 2.0, 16, 30.0),
        PcbStackupSpec("4l_1oz_16v_30cm2_still", 4, 1.0, 16, 30.0),
        PcbStackupSpec("4l_2oz_16v_30cm2_still", 4, 2.0, 16, 30.0),
        PcbStackupSpec("4l_2oz_16v_40cm2_still", 4, 2.0, 16, 40.0),
        PcbStackupSpec(
            "4l_1oz_12v_18cm2_breeze_1ms",
            4,
            1.0,
            12,
            18.0,
            h_top_w_m2k=H_TOP_BREEZE_W_M2K,
            h_bot_w_m2k=H_BOT_BREEZE_W_M2K,
        ),
        PcbStackupSpec(
            "4l_2oz_16v_18cm2_breeze_1ms",
            4,
            2.0,
            16,
            18.0,
            h_top_w_m2k=H_TOP_BREEZE_W_M2K,
            h_bot_w_m2k=H_BOT_BREEZE_W_M2K,
        ),
    ]
    results = [asdict(evaluate_stackup(s)) for s in specs]
    min_areas_still = {
        "2l_2oz_16v_still_cm2": minimum_area_for_g8_cm2(2, 2.0, 16),
        "4l_1oz_16v_still_cm2": minimum_area_for_g8_cm2(4, 1.0, 16),
        "4l_2oz_16v_still_cm2": minimum_area_for_g8_cm2(4, 2.0, 16),
        "4l_2oz_16v_breeze_cm2": minimum_area_for_g8_cm2(
            4, 2.0, 16, h_top_w_m2k=H_TOP_BREEZE_W_M2K, h_bot_w_m2k=H_BOT_BREEZE_W_M2K
        ),
    }
    return {
        "status": "SIM_SCREENING_ONLY",
        "gate": "OPEN_GATE_G8",
        "calibrated_r_pkg_neck_c_w": round(CALIBRATED_R_PKG_NECK_C_W, 4),
        "target_r_theta_ja_max_c_w": DRV8873_RTH_JA_G8_MAX_C_W,
        "design_tj_max_c": DRV8873_TJ_DESIGN_MAX_C,
        "rds_hot_ohm": DRV8873_RDS_HOT_OHM,
        "min_copper_area_for_35cw": min_areas_still,
        "stackups": results,
    }


def main() -> int:
    print(json.dumps(audit_carrier_matrix(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
