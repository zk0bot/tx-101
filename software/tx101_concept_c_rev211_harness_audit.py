#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Stage-2 Concept C-Rev2.11 Cable Harness, Pinout & Ø36 / Ø20 mm Umbilical Fill Audit.

Pure Python stdlib (zero third-party runtime deps). Computes exact conductor cross-sectional
fill percentages, circular-packing bundle diameters, 65 C copper voltage drop across 24 V
motor trunks, minimum dynamic bend radii, and live half-duplex RS-485 2 Mbaud / 1 kHz
polling headroom (via software/tx101_rs485_budget.py) for both Concept C-Rev2.11 corridors:
  1. Corridor A: Ø36.0 mm hollow turret spindle (stationary base -> rotating saucer dome)
  2. Corridor B: Ø20.0 mm dome lid collar w/ 2.0 mm wall EPDM split grommet (Ø16.0 mm clear ID)

Zero fabricated connector SKUs or vendor quotes.
Honesty Fence: SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN ·
stage2_full_metal_ready = false · physical EMI / oscilloscope bench test required at G8/G10.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

SOFT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SOFT_DIR.parent
if str(SOFT_DIR) not in sys.path:
    sys.path.insert(0, str(SOFT_DIR))

from tx101_rs485_budget import evaluate_rs485_poll  # noqa: E402

OUT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_harness_and_umbilical_spec.json"
OUT_MD = REPO_ROOT / "docs" / "concept_c_rev211_harness_and_umbilical_spec.md"

# Copper resistance at 20 C (ohm/m) scaled to 65 C internal dome ambient (alpha = 0.00393/K)
R_20C_OHM_PER_M: dict[int, float] = {
    16: 0.01318,
    18: 0.02095,
    20: 0.03331,
    22: 0.05296,
    24: 0.08422,
    26: 0.13390,
}
TEMP_FACTOR_65C = 1.0 + 0.00393 * (65.0 - 20.0)
MAX_CONDUIT_FILL_PCT = 40.0  # NEC / dynamic robotics flex conduit fill ceiling
MAX_VOLTAGE_DROP_PCT = 3.0   # 24 V bus steady drop limit

# Complete Concept C-Rev2.11 harness bundle manifest (11 circuits incl. stationary-base J1)
HARNESS_LINES: list[dict[str, Any]] = [
    {
        "circuit": "J1 Pittman GM8724 Motor Power (Stationary Base)",
        "conductors": 2,
        "awg": 18,
        "jacket_od_mm": 2.4,
        "is_jacketed_cable": False,
        "corridor_a_spindle": False,
        "corridor_b_lid_grommet": False,
        "run_len_m": 0.35,
        "cont_current_a": 2.0,
        "shielded": False,
        "emi_class": "PWM Power (stationary base; excluded from rotating corridors)",
        "pinout_note": "M1+, M1- (DRV8873H ch1; terminates inside stationary base_shell)",
    },
    {
        "circuit": "J2 Pittman 14203 Motor Power",
        "conductors": 2,
        "awg": 16,
        "jacket_od_mm": 3.0,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": False,
        "run_len_m": 0.45,
        "cont_current_a": 4.5,
        "shielded": False,
        "emi_class": "PWM Power (twisted pair)",
        "pinout_note": "M2+, M2- (DRV8873H ch2; 24 V PWM)",
    },
    {
        "circuit": "J3 Pittman 14203 Motor Power",
        "conductors": 2,
        "awg": 16,
        "jacket_od_mm": 3.0,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": False,
        "run_len_m": 0.45,
        "cont_current_a": 4.5,
        "shielded": False,
        "emi_class": "PWM Power (twisted pair)",
        "pinout_note": "M3+, M3- (DRV8873H ch3; 24 V PWM)",
    },
    {
        "circuit": "J2 & J3 SWB-01 Rear Holding Brakes",
        "conductors": 4,
        "awg": 22,
        "jacket_od_mm": 1.6,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": False,
        "run_len_m": 0.50,
        "cont_current_a": 0.50,
        "shielded": False,
        "emi_class": "DC Brake / 12 V PWM Economizer",
        "pinout_note": "BRK2+, BRK2-, BRK3+, BRK3- (24 V pull-in / 12 V hold; battery manual-release bus)",
    },
    {
        "circuit": "Dome 40×10 mm 24 V Cooling Fan",
        "conductors": 2,
        "awg": 24,
        "jacket_od_mm": 1.4,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": False,
        "run_len_m": 0.45,
        "cont_current_a": 0.15,
        "shielded": False,
        "emi_class": "24 V Aux DC",
        "pinout_note": "FAN_24V, FAN_GND (optional tach sense on 3-wire fan)",
    },
    {
        "circuit": "J4 Wrist Pitch Gearmotor Power",
        "conductors": 2,
        "awg": 20,
        "jacket_od_mm": 2.0,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": True,
        "run_len_m": 0.90,
        "cont_current_a": 1.5,
        "shielded": False,
        "emi_class": "PWM Power (twisted pair)",
        "pinout_note": "M4+, M4- (routed through Ø20 mm grommet & 19 mm f_cross_tie clearance)",
    },
    {
        "circuit": "J5 Wrist Roll Gearmotor Power",
        "conductors": 2,
        "awg": 22,
        "jacket_od_mm": 1.6,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": True,
        "run_len_m": 1.05,
        "cont_current_a": 0.80,
        "shielded": False,
        "emi_class": "PWM Power (twisted pair)",
        "pinout_note": "M5+, M5- (wrist_collar pass-through)",
    },
    {
        "circuit": "J6 Gripper Gearmotor Power (1.2 W Foldback)",
        "conductors": 2,
        "awg": 22,
        "jacket_od_mm": 1.6,
        "is_jacketed_cable": False,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": True,
        "run_len_m": 1.15,
        "cont_current_a": 0.35,
        "shielded": False,
        "emi_class": "PWM Power (current-limited <=10.7 N)",
        "pinout_note": "M6+, M6- (hardware peak & continuous current limit mandatory)",
    },
    {
        "circuit": "AMT212D-V RS-485 Daisy-Chain Trunk (4 Encoders)",
        "conductors": 4,
        "awg": 24,
        "jacket_od_mm": 5.2,
        "is_jacketed_cable": True,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": True,
        "run_len_m": 1.20,
        "cont_current_a": 0.12,
        "shielded": True,
        "emi_class": "Shielded Diff. Data (120 ohm term)",
        "pinout_note": "5V, GND, RS485_A, RS485_B + braid shield (single-point controller star GND); j2_enc, j3_enc, j2_out_enc, j3_out_enc",
    },
    {
        "circuit": "G11-FTO Dual Strain-Gauge Tactile Bridge Cable",
        "conductors": 6,
        "awg": 26,
        "jacket_od_mm": 4.8,
        "is_jacketed_cable": True,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": True,
        "run_len_m": 1.20,
        "cont_current_a": 0.05,
        "shielded": True,
        "emi_class": "Shielded Low-Level Analog Bridge",
        "pinout_note": "EXC+, EXC-, SG_R+, SG_R-, SG_L+, SG_L- + foil/braid shield (G11-FTO default; LPS28DFW strictly lab-only)",
    },
    {
        "circuit": "J6 Sleeve NTC Thermistor / Spare Shielded Pair",
        "conductors": 2,
        "awg": 26,
        "jacket_od_mm": 3.6,
        "is_jacketed_cable": True,
        "corridor_a_spindle": True,
        "corridor_b_lid_grommet": True,
        "run_len_m": 1.15,
        "cont_current_a": 0.01,
        "shielded": True,
        "emi_class": "Shielded Thermal Telemetry (G10)",
        "pinout_note": "NTC_J6, AGND + shield (validates <=51 C ISO 13732-1 sleeve soak)",
    },
]


def _corridor_metrics(name: str, bore_id_mm: float, flag_key: str) -> dict[str, Any]:
    area_bore = math.pi * (bore_id_mm * 0.5) ** 2
    area_wires = 0.0
    sum_d2 = 0.0
    max_od = 0.0
    circ_count = 0
    elem_count = 0
    for h in HARNESS_LINES:
        if not h[flag_key]:
            continue
        circ_count += 1
        d = float(h["jacket_od_mm"])
        max_od = max(max_od, d)
        n_elem = 1 if h["is_jacketed_cable"] else int(h["conductors"])
        elem_count += n_elem
        area_wires += n_elem * math.pi * (d * 0.5) ** 2
        sum_d2 += n_elem * (d ** 2)
    fill_pct = 100.0 * area_wires / area_bore
    packed_od_mm = 1.25 * math.sqrt(sum_d2)
    return {
        "corridor": name,
        "clear_bore_id_mm": bore_id_mm,
        "bore_area_mm2": round(area_bore, 2),
        "circuit_count": circ_count,
        "discrete_wire_or_cable_count": elem_count,
        "wire_area_mm2": round(area_wires, 2),
        "conduit_fill_pct": round(fill_pct, 2),
        "max_allowed_fill_pct": MAX_CONDUIT_FILL_PCT,
        "est_packed_bundle_od_mm": round(packed_od_mm, 2),
        "radial_clearance_mm": round(0.5 * (bore_id_mm - packed_od_mm), 2),
        "min_dynamic_bend_radius_mm": round(8.0 * max_od, 1),
        "passes_40pct_fill_and_clearance": bool(fill_pct <= MAX_CONDUIT_FILL_PCT and packed_od_mm < 0.80 * bore_id_mm),
    }


def build_harness_audit() -> dict[str, Any]:
    corridors = {
        "corridor_a_hollow_spindle": _corridor_metrics("Hollow Turret Spindle (Ø36.0 mm ID)", 36.0, "corridor_a_spindle"),
        "corridor_b_lid_umbilical_grommet": _corridor_metrics(
            "Dome Lid Ø20.0 mm Collar w/ 2.0 mm EPDM Grommet (Ø16.0 mm clear ID)", 16.0, "corridor_b_lid_grommet"
        ),
    }

    vdrop_rows: list[dict[str, Any]] = []
    for h in HARNESS_LINES:
        if h["shielded"]:
            continue
        r_rt = 2.0 * float(h["run_len_m"]) * R_20C_OHM_PER_M[int(h["awg"])] * TEMP_FACTOR_65C
        v_drop = float(h["cont_current_a"]) * r_rt
        v_drop_pct = 100.0 * v_drop / 24.0
        row = {
            "circuit": h["circuit"],
            "awg": h["awg"],
            "run_len_m": h["run_len_m"],
            "cont_current_a": h["cont_current_a"],
            "roundtrip_r_65c_ohm": round(r_rt, 4),
            "v_drop_65c_v": round(v_drop, 3),
            "v_drop_24v_pct": round(v_drop_pct, 2),
            "passes_3pct_drop": bool(v_drop_pct <= MAX_VOLTAGE_DROP_PCT),
        }
        if "SWB-01" in h["circuit"]:
            row["v_drop_12v_hold_pct"] = round(100.0 * v_drop / 12.0, 2)
        vdrop_rows.append(row)

    rs4 = evaluate_rs485_poll(
        n_encoders=4, baud=2_000_000, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0, harness_len_m=1.2
    )
    rs6 = evaluate_rs485_poll(
        n_encoders=6, baud=2_000_000, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0, harness_len_m=1.5
    )

    return {
        "schema": "tx101_stage2_harness_umbilical_audit_v1",
        "variant": "c_rev211",
        "status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "stage2_full_metal_ready": False,
        "zero_fabricated_skus_or_quotes": True,
        "corridors": corridors,
        "power_voltage_drop_65c_24v": vdrop_rows,
        "rs485_2mbaud_1khz_audit": {
            "active_4_encoder_bus": {
                "n_encoders": rs4.n_encoders,
                "poll_total_us": rs4.poll_total_us,
                "bus_util_pct": rs4.bus_util_pct,
                "max_retries_within_80pct": rs4.max_retries_within_80pct,
                "passes_80pct_budget": rs4.passes_80pct_budget,
            },
            "expansion_6_encoder_bus": {
                "n_encoders": rs6.n_encoders,
                "poll_total_us": rs6.poll_total_us,
                "bus_util_pct": rs6.bus_util_pct,
                "max_retries_within_80pct": rs6.max_retries_within_80pct,
                "passes_80pct_budget": rs6.passes_80pct_budget,
            },
        },
        "harness_circuits": HARNESS_LINES,
        "emi_and_routing_rules": [
            "Keep PWM motor pairs (J2-J6) twisted (>=1 twist per 25 mm) and routed opposite shielded RS-485 & G11-FTO cables inside the Ø36 mm spindle and Ø16 mm lid grommet.",
            "Terminate RS-485 and G11-FTO shields single-point at the controller star ground (float distal ends to prevent ground loops through 6061-T6 chassis).",
            "Maintain >=42 mm bend radius on the Ø5.2 mm RS-485 trunk and verify 19.0 mm axial harness clearance behind C-Rev2.11 proximal f_cross_tie (X=62.0 mm).",
            "Validate RS-485 eye diagram, G11-FTO PWM noise floor, and 28-30 V G15 brake-chopper clamping on live oscilloscope at G8/G10/G15 bench gates.",
        ],
    }


def verify_harness_invariants(audit: dict[str, Any]) -> dict[str, Any]:
    ca = audit["corridors"]["corridor_a_hollow_spindle"]
    cb = audit["corridors"]["corridor_b_lid_umbilical_grommet"]
    vd = audit["power_voltage_drop_65c_24v"]
    rs = audit["rs485_2mbaud_1khz_audit"]
    circuits = audit["harness_circuits"]
    sig_circuits = [
        h for h in circuits if "RS-485" in h["circuit"] or "G11-FTO" in h["circuit"] or "NTC" in h["circuit"]
    ]
    j1_circuits = [h for h in circuits if h["circuit"].startswith("J1 ")]
    checks = {
        "honesty_fences_intact": (
            audit["status"] == "SIM_SCREENING_ONLY"
            and audit["open_gates"] == "G2-G15 OPEN"
            and audit["stage2_full_metal_ready"] is False
            and audit["zero_fabricated_skus_or_quotes"] is True
        ),
        "spindle_corridor_under_40pct_fill": (
            ca["circuit_count"] == 10
            and ca["discrete_wire_or_cable_count"] == 19
            and ca["passes_40pct_fill_and_clearance"] is True
        ),
        "lid_grommet_corridor_under_40pct_fill": (
            cb["circuit_count"] == 6
            and cb["discrete_wire_or_cable_count"] == 9
            and cb["passes_40pct_fill_and_clearance"] is True
        ),
        "j1_excluded_from_rotating_corridors": (
            len(j1_circuits) == 1
            and j1_circuits[0]["corridor_a_spindle"] is False
            and j1_circuits[0]["corridor_b_lid_grommet"] is False
        ),
        "all_power_trunks_under_3pct_drop_65c": len(vd) == 8 and all(r["passes_3pct_drop"] for r in vd),
        "rs485_4enc_and_6enc_under_80pct_budget": (
            rs["active_4_encoder_bus"]["passes_80pct_budget"] is True
            and rs["expansion_6_encoder_bus"]["passes_80pct_budget"] is True
        ),
        "all_signal_cables_shielded": len(sig_circuits) >= 3 and all(h["shielded"] is True for h in sig_circuits),
    }
    return {
        "passed": all(checks.values()),
        "checks_passed": sum(1 for v in checks.values() if v),
        "checks_total": len(checks),
        "checks": checks,
    }


def render_markdown(audit: dict[str, Any], inv: dict[str, Any]) -> str:
    ca = audit["corridors"]["corridor_a_hollow_spindle"]
    cb = audit["corridors"]["corridor_b_lid_umbilical_grommet"]
    rs4 = audit["rs485_2mbaud_1khz_audit"]["active_4_encoder_bus"]
    rs6 = audit["rs485_2mbaud_1khz_audit"]["expansion_6_encoder_bus"]

    lines = [
        "# TX-101 Stage-2 `Concept C-Rev2.11` Cable Harness, Pinout & `Ø36 / Ø20 mm` Umbilical Fill Audit",
        "",
        "> **Status:** `SIM_SCREENING_ONLY` · Physical Bench Gates **`G2–G15 OPEN`** · `stage2_full_metal_ready = false` · **Zero fabricated connector SKUs or vendor quotes.**",
        f"> **Auto-Generated From:** [`software/tx101_concept_c_rev211_harness_audit.py`](../software/tx101_concept_c_rev211_harness_audit.py) (`{inv['checks_passed']}/{inv['checks_total']}` deterministic conduit-fill, voltage-drop, shielding & RS-485 invariants PASS; JSON at [`docs/concept_c_rev211_harness_and_umbilical_spec.json`](concept_c_rev211_harness_and_umbilical_spec.json)).",
        "",
        "---",
        "",
        "## 1. Umbilical Corridor Fill & Bundle Clearance (`<= 40.0%` Dynamic-Flex Limit)",
        "",
        "| Routing Corridor | Clear ID (`mm`) | Bore Area (`mm²`) | Circuits | Wire/Cable Elements | Wire Area (`mm²`) | Conduit Fill (`%`) | Packed OD (`mm`) | Radial Clearance (`mm`) | Min Bend R (`mm`) | Verdict |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for c in (ca, cb):
        lines.append(
            f"| **{c['corridor']}** | `{c['clear_bore_id_mm']:.1f}` | `{c['bore_area_mm2']:.2f}` | `{c['circuit_count']}` | `{c['discrete_wire_or_cable_count']}` | `{c['wire_area_mm2']:.2f}` | **`{c['conduit_fill_pct']:.2f}%`** | `{c['est_packed_bundle_od_mm']:.2f}` | `+{c['radial_clearance_mm']:.2f}` | `{c['min_dynamic_bend_radius_mm']:.1f}` | **{'PASS' if c['passes_40pct_fill_and_clearance'] else 'FAIL'}** |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 2. `24 V` Power Trunk Voltage-Drop Audit (`65 °C` Copper, `<= 3.0%` Limit)",
        "",
        "| Circuit | Gauge | One-Way Run (`m`) | Cont. Current (`A`) | Round-Trip `R @ 65 °C` (`Ω`) | Voltage Drop (`V`) | Drop (`% of 24 V`) | Verdict |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ])
    for r in audit["power_voltage_drop_65c_24v"]:
        pct_txt = f"**`{r['v_drop_24v_pct']:.2f}%`**"
        if "v_drop_12v_hold_pct" in r:
            pct_txt += f" (`{r['v_drop_12v_hold_pct']:.2f}%` @ `12 V` hold)"
        lines.append(
            f"| **{r['circuit']}** | `{r['awg']} AWG` | `{r['run_len_m']:.2f}` | `{r['cont_current_a']:.2f}` | `{r['roundtrip_r_65c_ohm']:.4f}` | `{r['v_drop_65c_v']:.3f}` | {pct_txt} | **{'PASS' if r['passes_3pct_drop'] else 'FAIL'}** |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 3. Half-Duplex RS-485 `AMT212D-V` Bus Headroom (`2 Mbaud / 1 kHz`, `50 µs` Turnaround)",
        "",
        f"- **Active 4-Encoder Bus (`j2_enc`, `j3_enc`, `j2_out_enc`, `j3_out_enc`, `1.2 m`):** total poll **`{rs4['poll_total_us']} µs`** = **`{rs4['bus_util_pct']}%`** bus utilization (`<= 80%` budget, **`{rs4['max_retries_within_80pct']}`** retries available within `80%` ceiling) — **PASS**.",
        f"- **Future 6-Encoder Expansion Bus (`1.5 m`):** total poll **`{rs6['poll_total_us']} µs`** = **`{rs6['bus_util_pct']}%`** bus utilization (`<= 80%` budget, **`{rs6['max_retries_within_80pct']}`** retries available) — **PASS**.",
        "",
        "---",
        "",
        f"## 4. Complete Harness Circuit & Pinout Table (`{len(audit['harness_circuits'])}` Circuits)",
        "",
        "| Circuit | Cond × AWG | OD (`mm`) | Spindle (`Ø36`) | Lid Grommet (`Ø16`) | Shielded | EMI Class & Pinout |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :--- |",
    ])
    for h in audit["harness_circuits"]:
        lines.append(
            f"| **{h['circuit']}** | `{h['conductors']}× {h['awg']} AWG` | `{h['jacket_od_mm']:.1f}` | `{'YES' if h['corridor_a_spindle'] else 'NO'}` | `{'YES' if h['corridor_b_lid_grommet'] else 'NO'}` | `{'YES' if h['shielded'] else 'NO'}` | {h['emi_class']} — {h['pinout_note']} |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 5. EMI & Bench Routing Controls (`G8 / G10 / G15 OPEN`)",
        "",
    ])
    for rule in audit["emi_and_routing_rules"]:
        lines.append(f"- {rule}")
    lines.append("")
    return "\n".join(lines)


def write_outputs(audit: dict[str, Any], inv: dict[str, Any]) -> None:
    OUT_JSON.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
    OUT_MD.write_text(render_markdown(audit, inv), encoding="utf-8")


def main() -> None:
    audit = build_harness_audit()
    inv = verify_harness_invariants(audit)
    if not inv["passed"]:
        raise RuntimeError(f"Harness audit invariants failed: {inv}")
    write_outputs(audit, inv)
    ca = audit["corridors"]["corridor_a_hollow_spindle"]
    cb = audit["corridors"]["corridor_b_lid_umbilical_grommet"]
    print(
        f"OK: Concept C-Rev2.11 Harness & Umbilical Audit generated ({inv['checks_passed']}/{inv['checks_total']} PASS): "
        f"spindle Ø36={ca['conduit_fill_pct']}% fill (OD {ca['est_packed_bundle_od_mm']} mm), "
        f"lid grommet Ø16={cb['conduit_fill_pct']}% fill (OD {cb['est_packed_bundle_od_mm']} mm)."
    )


if __name__ == "__main__":
    main()
