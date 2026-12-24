# SPDX-License-Identifier: Apache-2.0
"""G11-FTO strain-gauge Wheatstone bridge & LDT0-028K piezo ISR signal-chain model.

Pure Python stdlib (zero runtime dependencies). Executable analytical parity for
docs/g11_fto_signal_chain_notes.md and cad/tx101_g11_fto_strain_finger.py:
  1. 6061-T6 binocular parallel-guide flexure (2.54 x 2.54 mm web, L_flex = 30 mm)
     -> hinge moment, stress, strain, full-bridge mV/V, tip deflection & yield FoS.
  2. Gauge resistance self-heating budget (350 vs. 1,000 ohm @ 3.3 / 5.0 V) and
     front-end comparison (Option A ratiometric 24-bit Sigma-Delta PGA G=128 vs.
     Option B external INA G=100/200/250 -> 12-bit 3.3 V MCU ADC).
  3. LDT0-028K piezo high-Z input corner frequency (370/480/620 pF), CMOS/JFET
     (10 pA) vs. BJT (50 nA) bias-current offset error, and unbuffered J5 cable
     capacitive attenuation (50 / 100 pF).
  4. High-pass contact transient + threshold comparator ISR_N trip latency check
     against the <= 1.0 ms hardware-interrupt budget (SoftCloseStateMachine).

IP / FTO (G0-IP): 1938 Simmons/Ruge public-domain bonded foil strain-gauge prior
art + passive unpotted silicone waffle pad + LDT0-028K piezo film. Zero invented
SKUs or prices. SIM_SCREENING_ONLY (physical gate G11 remains OPEN).

Usage:
    python software/tx101_fto_signal_chain.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

# --- Flexure & Material Constants (cad/tx101_g11_fto_strain_finger.py) ---
AL6061_E_MPA = 68_900.0
AL6061_YIELD_MPA = 276.0
FLEX_B_MM = 2.54
FLEX_H_MM = 2.54
FLEX_L_MM = 30.0
GAUGE_FACTOR = 2.0
BRIDGE_NOISE_UV_RMS = 1.0

# --- LDT0-028K Piezo Film Constants (DESIGN.md §6, P-4) ---
PIEZO_C_MIN_PF = 370.0
PIEZO_C_TYP_PF = 480.0
PIEZO_C_MAX_PF = 620.0
CMOS_IB_A = 10.0e-12
BJT_IB_A = 50.0e-9
PIEZO_CONTACT_THRESH_V = 0.35


@dataclass(frozen=True)
class FlexureLoadPoint:
    force_n: float
    hinge_moment_nmm: float
    stress_mpa: float
    strain_ue: float
    bridge_mv_per_v: float
    output_mv: float
    snr_db: float
    tip_deflection_mm: float
    yield_fos: float


@dataclass(frozen=True)
class SelfHeatingPoint:
    gauge_ohm: float
    v_exc_v: float
    bridge_current_ma: float
    total_power_mw: float
    power_per_gauge_mw: float
    output_15n_mv: float


@dataclass(frozen=True)
class PiezoFilterPoint:
    r_in_mohm: float
    fc_620pf_hz: float
    fc_480pf_hz: float
    fc_370pf_hz: float
    suitable: bool


def flexure_section_modulus_mm3(b_mm: float = FLEX_B_MM, h_mm: float = FLEX_H_MM) -> float:
    return b_mm * h_mm * h_mm / 6.0


def flexure_load_point(
    force_n: float,
    *,
    v_exc_v: float = 5.0,
    noise_uv_rms: float = BRIDGE_NOISE_UV_RMS,
    b_mm: float = FLEX_B_MM,
    h_mm: float = FLEX_H_MM,
    l_flex_mm: float = FLEX_L_MM,
    gf: float = GAUGE_FACTOR,
    e_mpa: float = AL6061_E_MPA,
    yield_mpa: float = AL6061_YIELD_MPA,
) -> FlexureLoadPoint:
    """Compute binocular parallel-guide flexure stress, strain, bridge mV & tip δ."""
    if force_n <= 0.0:
        raise ValueError("force_n must be positive")
    # Parallel-guide frame splits load equally across 2 webs and 2 hinge ends -> M = F*L/4
    m_nmm = force_n * l_flex_mm / 4.0
    z_mm3 = flexure_section_modulus_mm3(b_mm, h_mm)
    i_mm4 = b_mm * (h_mm ** 3) / 12.0
    stress_mpa = m_nmm / z_mm3
    strain_ue = (stress_mpa / e_mpa) * 1.0e6
    # 4 active gauges in full Wheatstone bridge: dV/V = GF * strain
    bridge_mv_v = gf * strain_ue * 1.0e-3
    output_mv = bridge_mv_v * v_exc_v
    snr_db = 20.0 * math.log10((output_mv * 1.0e3) / noise_uv_rms)
    # Two parallel guided beams in bending (fixed-guided): δ = F*L^3 / (24*E*I)
    tip_delta_mm = force_n * (l_flex_mm ** 3) / (24.0 * e_mpa * i_mm4)
    yield_fos = yield_mpa / stress_mpa
    return FlexureLoadPoint(
        force_n=round(force_n, 2),
        hinge_moment_nmm=round(m_nmm, 2),
        stress_mpa=round(stress_mpa, 2),
        strain_ue=round(strain_ue, 1),
        bridge_mv_per_v=round(bridge_mv_v, 4),
        output_mv=round(output_mv, 3),
        snr_db=round(snr_db, 1),
        tip_deflection_mm=round(tip_delta_mm, 4),
        yield_fos=round(yield_fos, 1),
    )


def bridge_self_heating(gauge_ohm: float, v_exc_v: float) -> SelfHeatingPoint:
    """Power dissipation of a 4-equal-arm Wheatstone bridge (R_eq = R_gauge)."""
    if gauge_ohm <= 0.0 or v_exc_v <= 0.0:
        raise ValueError("gauge_ohm and v_exc_v must be positive")
    i_ma = (v_exc_v / gauge_ohm) * 1.0e3
    p_tot_mw = (v_exc_v * v_exc_v / gauge_ohm) * 1.0e3
    p_each_mw = p_tot_mw / 4.0
    out_15n_mv = flexure_load_point(15.0, v_exc_v=v_exc_v).output_mv
    return SelfHeatingPoint(
        gauge_ohm=gauge_ohm,
        v_exc_v=v_exc_v,
        bridge_current_ma=round(i_ma, 2),
        total_power_mw=round(p_tot_mw, 1),
        power_per_gauge_mw=round(p_each_mw, 2),
        output_15n_mv=out_15n_mv,
    )


def adc_option_a_sigma_delta(v_ref_v: float = 5.0, pga_gain: float = 128.0) -> dict:
    """Option A: ratiometric 24-bit Sigma-Delta bridge ADC (V_ref = V_exc)."""
    fs_mv = (v_ref_v / pga_gain) * 1.0e3
    out_15n_mv = flexure_load_point(15.0, v_exc_v=v_ref_v).output_mv
    step_005n_uv = flexure_load_point(0.05, v_exc_v=v_ref_v).output_mv * 1.0e3
    return {
        "v_ref_v": v_ref_v,
        "pga_gain": pga_gain,
        "full_scale_plus_minus_mv": round(fs_mv, 2),
        "util_15n_pct": round((out_15n_mv / fs_mv) * 100.0, 1),
        "step_0p05n_uv": round(step_005n_uv, 2),
        "snr_vs_1uv_rms_ratio": round(step_005n_uv / BRIDGE_NOISE_UV_RMS, 1),
    }


def adc_option_b_ext_ina(ina_gain: float, v_adc_v: float = 3.3, adc_bits: int = 12) -> dict:
    """Option B: external instrumentation amplifier feeding MCU SAR ADC."""
    out_15n_v = flexure_load_point(15.0, v_exc_v=5.0).output_mv * 1.0e-3 * ina_gain
    step_005n_v = flexure_load_point(0.05, v_exc_v=5.0).output_mv * 1.0e-3 * ina_gain
    lsb_v = v_adc_v / float((1 << adc_bits) - 1)
    return {
        "ina_gain": ina_gain,
        "output_15n_v": round(out_15n_v, 3),
        "lsb_mv": round(lsb_v * 1.0e3, 3),
        "lsbs_per_0p05n": round(step_005n_v / lsb_v, 1),
    }


def piezo_corner_hz(r_in_ohm: float, c_pf: float) -> float:
    return 1.0 / (2.0 * math.pi * r_in_ohm * (c_pf * 1.0e-12))


def piezo_filter_table() -> list[PiezoFilterPoint]:
    rows: list[PiezoFilterPoint] = []
    for r_mohm in (1.0, 10.0, 22.0, 100.0):
        r_ohm = r_mohm * 1.0e6
        rows.append(
            PiezoFilterPoint(
                r_in_mohm=r_mohm,
                fc_620pf_hz=round(piezo_corner_hz(r_ohm, PIEZO_C_MAX_PF), 1),
                fc_480pf_hz=round(piezo_corner_hz(r_ohm, PIEZO_C_TYP_PF), 1),
                fc_370pf_hz=round(piezo_corner_hz(r_ohm, PIEZO_C_MIN_PF), 1),
                suitable=(10.0 <= r_mohm <= 22.0),
            )
        )
    return rows


def bias_offset_mv(i_bias_a: float, r_in_ohm: float = 10.0e6) -> float:
    return i_bias_a * r_in_ohm * 1.0e3


def cable_capacitive_loss_pct(c_cable_pf: float, c_piezo_pf: float = PIEZO_C_TYP_PF) -> float:
    """Voltage-divider fractional signal loss when piezo drives unbuffered cable."""
    return (c_cable_pf / (c_piezo_pf + c_cable_pf)) * 100.0


def simulate_piezo_isr_trip_ms(
    *,
    peak_open_circuit_v: float = 1.20,
    rise_tau_ms: float = 0.25,
    r_in_ohm: float = 10.0e6,
    c_piezo_pf: float = PIEZO_C_TYP_PF,
    threshold_v: float = PIEZO_CONTACT_THRESH_V,
    comp_prop_delay_ms: float = 0.01,
    dt_ms: float = 0.005,
    t_end_ms: float = 5.0,
) -> float | None:
    """Simulate 1st-order high-pass RC response to an exponential contact tap.

    Input source: v_s(t) = peak * (1 - exp(-t / rise_tau)). Returns first
    comparator trip timestamp (ms) including propagation delay, or None.
    """
    tau_rc_ms = r_in_ohm * (c_piezo_pf * 1.0e-12) * 1.0e3
    v_out = 0.0
    v_prev = 0.0
    steps = int(round(t_end_ms / dt_ms))
    for k in range(1, steps + 1):
        t = k * dt_ms
        v_s = peak_open_circuit_v * (1.0 - math.exp(-t / rise_tau_ms))
        dv_s = v_s - v_prev
        # Backward-Euler high-pass RC update: v_out[k] = (tau_rc / (tau_rc + dt)) * (v_out[k-1] + dv_s)
        v_out = (tau_rc_ms / (tau_rc_ms + dt_ms)) * (v_out + dv_s)
        v_prev = v_s
        if v_out >= threshold_v:
            return round(t + comp_prop_delay_ms, 3)
    return None


def build_signal_chain_report() -> dict:
    load_cases = [asdict(flexure_load_point(f)) for f in (0.50, 2.00, 11.04, 15.00)]
    heating = [
        asdict(bridge_self_heating(r, v))
        for r, v in ((350.0, 5.0), (350.0, 3.3), (1000.0, 5.0), (1000.0, 3.3))
    ]
    return {
        "status": "SIM_SCREENING_ONLY",
        "gate": "OPEN_GATE_G11_FTO",
        "ip_status": "FTO_CLEAN_1938_PUBLIC_DOMAIN_STRAIN_GAUGE",
        "flexure_sensitivity_mv_per_n": round(flexure_load_point(1.0).output_mv, 4),
        "load_cases": load_cases,
        "self_heating": heating,
        "heating_reduction_1k_vs_350_x": round(1000.0 / 350.0, 2),
        "option_a_sigma_delta": [
            adc_option_a_sigma_delta(5.0, 128.0),
            adc_option_a_sigma_delta(2.5, 128.0),
        ],
        "option_b_ext_ina": [adc_option_b_ext_ina(g) for g in (100.0, 200.0, 250.0)],
        "piezo_filter": [asdict(r) for r in piezo_filter_table()],
        "bias_offset_10mohm_mv": {
            "cmos_10pa": round(bias_offset_mv(CMOS_IB_A), 3),
            "bjt_50na": round(bias_offset_mv(BJT_IB_A), 1),
        },
        "unbuffered_cable_loss_pct": {
            "50pf_480pf_typ": round(cable_capacitive_loss_pct(50.0, PIEZO_C_TYP_PF), 1),
            "50pf_370pf_min": round(cable_capacitive_loss_pct(50.0, PIEZO_C_MIN_PF), 1),
            "100pf_480pf_typ": round(cable_capacitive_loss_pct(100.0, PIEZO_C_TYP_PF), 1),
            "100pf_370pf_min": round(cable_capacitive_loss_pct(100.0, PIEZO_C_MIN_PF), 1),
        },
        "piezo_isr_trip_ms": {
            "10mohm_480pf_1p2v_tap": simulate_piezo_isr_trip_ms(),
            "22mohm_480pf_0p6v_gentle": simulate_piezo_isr_trip_ms(
                peak_open_circuit_v=0.60, r_in_ohm=22.0e6
            ),
            "1mohm_370pf_0p45v_weak_tap": simulate_piezo_isr_trip_ms(
                peak_open_circuit_v=0.45, rise_tau_ms=0.6, r_in_ohm=1.0e6, c_piezo_pf=370.0
            ),
        },
    }


def main() -> int:
    print(json.dumps(build_signal_chain_report(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
