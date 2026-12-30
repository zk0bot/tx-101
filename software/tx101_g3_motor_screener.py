#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""TX-101 Rev 3.3f — Physics-Based G3 Motor & G2 Brake Pre-PO Screener (Pure Stdlib).

Screens real published 24 V DC planetary gearmotors and non-PM spring-applied
holding brakes against TX-101 Branch A (50.4:1 nominal, 3.6:1 external belt @
eta=0.85) hard physics gates and watch flags. Enforces 2026-12-29 ferrite ruling:
  - J1-J3 motors: ferrite is a recorded preference, NOT a hard rejection gate.
  - G2 brakes: strictly non-PM / rare-earth-free IS BINDING (protects 0 W hold).

Zero invented quotes, lead times, or SKUs. Status: HOLD_PRE_PO / SIM_SCREENING_ONLY.

Usage:
    python software/tx101_g3_motor_screener.py --json-out docs/g3_g2_screening_matrix.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

BELT_RATIO = 3.6
BELT_ETA = 0.85
V_BUS = 24.0
OZIN_TO_NM = 0.0070615518
KGCM_TO_NM = 0.0980665

# Observed published catalog specs (2026-12-29..2026-12-30; NOT formal quotes)
G3_CANDIDATES: tuple[dict[str, Any], ...] = (
    {
        "id": "anaheim_bdpg60_110_r15",
        "model": "Anaheim BDPG-60-110-24V-3000-R15",
        "vendor": "Anaheim Automation (US)",
        "n_plan": 15.0,
        "rpm_nl_gb": 200.0,
        "rpm_nl_bare": 3000.0,
        "kt_nm_per_a": None,  # derived via 24 V / (3000 RPM) = 0.0764 N*m/A
        "tau_gb_cont_nm": round(222.0 * OZIN_TO_NM, 3),   # 1.568 N*m
        "tau_gb_peak_nm": round(1389.0 * OZIN_TO_NM, 3),  # 9.808 N*m
        "i_rated_a": 2.2,
        "i_no_load_a": 0.40,  # conservative est (no-load current unpublished)
        "i_stall_a": None,
        "power_w": 30.0,
        "mass_kg": 1.52,  # 3.36 lbs published
        "rear_shaft": "custom_oem",
        "unit_price_usd": 210.0,
        "source_note": "2026-12-30 anaheimautomation.com ($210 qty 1 / ~$163-$196 vol; 60 mm OD, 12 mm shaft)",
    },
    {
        "id": "anaheim_bdpg60_110_r13",
        "model": "Anaheim BDPG-60-110-24V-3000-R13",
        "vendor": "Anaheim Automation (US)",
        "n_plan": 13.0,
        "rpm_nl_gb": 230.0,
        "rpm_nl_bare": 3000.0,
        "kt_nm_per_a": None,  # derived = 0.0764 N*m/A
        "tau_gb_cont_nm": round(194.0 * OZIN_TO_NM, 3),   # 1.370 N*m
        "tau_gb_peak_nm": round(1326.0 * OZIN_TO_NM, 3),  # 9.364 N*m
        "i_rated_a": 2.2,
        "i_no_load_a": 0.40,
        "i_stall_a": None,
        "power_w": 30.0,
        "mass_kg": 1.52,  # 3.36 lbs published
        "rear_shaft": "custom_oem",
        "unit_price_usd": 210.0,
        "source_note": "2026-12-30 anaheimautomation.com ($210 qty 1; 60 mm OD, 12 mm shaft)",
    },
    {
        "id": "pittman_14201_03_rfq",
        "model": "AMETEK Pittman LO-COG 14201-03 (RFQ ~14:1)",
        "vendor": "AMETEK Pittman (US)",
        "n_plan": 14.0,
        "rpm_nl_gb": None,
        "rpm_nl_bare": None,
        "kt_nm_per_a": 0.058,  # RFQ target minimum pending exact datasheet
        "tau_gb_cont_nm": 1.60,  # RFQ target minimum
        "tau_gb_peak_nm": 2.50,  # RFQ target minimum
        "i_rated_a": 2.0,
        "i_no_load_a": 0.35,
        "i_stall_a": None,
        "power_w": None,
        "mass_kg": 0.85,  # bare motor published (~30 oz)
        "rear_shaft": "custom_oem",
        "unit_price_usd": None,  # awaiting RFQ quote
        "source_note": "Ceramic ferrite, 54 mm OD; confirm exact 14201-03 Kt & rear shaft (14201S002=0.0525)",
    },
    {
        "id": "bodine_24a4_60p_7403",
        "model": "Bodine 24A4-60P #7403",
        "vendor": "Bodine Electric (US)",
        "n_plan": 13.0,
        "rpm_nl_gb": None,
        "rpm_nl_bare": None,
        "kt_nm_per_a": 0.0586,  # base 24A0BEPM published 8.3 oz-in/A
        "tau_gb_cont_nm": 2.30,
        "tau_gb_peak_nm": 15.0,
        "i_rated_a": 1.2,
        "i_no_load_a": 0.25,
        "i_stall_a": None,
        "power_w": None,
        "mass_kg": 1.50,  # est 60 mm TENV
        "rear_shaft": "custom_oem",
        "unit_price_usd": 865.25,
        "source_note": "2026-12-29 Motion/Industrial Motors retail ~$865.25 ea (~4 wk lead); OEM quote only",
    },
    {
        "id": "groschopp_pm6013_pl52",
        "model": "Groschopp PM6013/PM6015 + PL52 (~14:1)",
        "vendor": "Groschopp (US)",
        "n_plan": 14.0,
        "rpm_nl_gb": None,
        "rpm_nl_bare": 2650.0,
        "kt_nm_per_a": None,  # derived = 0.0865 N*m/A
        "tau_gb_cont_nm": 1.90,  # 0.16 N*m bare x 14 x 0.85
        "tau_gb_peak_nm": 5.00,  # conservative multi-stage est pending RFQ
        "i_rated_a": 2.5,
        "i_no_load_a": 0.40,
        "i_stall_a": None,
        "power_w": 45.0,
        "mass_kg": 2.20,  # 1.4-2.0 kg motor + ~0.5-0.9 kg PL52 est
        "rear_shaft": "custom_oem",
        "unit_price_usd": None,
        "source_note": "2026-12-30 groschopp.com PM6013 #1012 (0.16 N*m @ 2650 RPM) / PM6015 #1001 (0.23 N*m)",
    },
    {
        "id": "anaheim_bdpg45_68_r14",
        "model": "Anaheim BDPG-45-68-24V-3000-R14",
        "vendor": "Anaheim Automation (US)",
        "n_plan": 14.0,
        "rpm_nl_gb": 214.0,
        "rpm_nl_bare": 3000.0,
        "kt_nm_per_a": None,
        "tau_gb_cont_nm": round(75.0 * OZIN_TO_NM, 3),   # 0.530 N*m
        "tau_gb_peak_nm": round(342.0 * OZIN_TO_NM, 3),  # 2.415 N*m
        "i_rated_a": 0.80,
        "i_no_load_a": 0.25,
        "i_stall_a": None,
        "power_w": 12.0,
        "mass_kg": 0.70,
        "rear_shaft": "custom_oem",
        "unit_price_usd": 155.0,
        "source_note": "2026-12-30 anaheimautomation.com (12 W, 45 mm OD, ~75 oz-in rated)",
    },
    {
        "id": "anaheim_bdpg36_57_r14",
        "model": "Anaheim BDPG-36-57-24V-4200-R14",
        "vendor": "Anaheim Automation (US)",
        "n_plan": 14.0,
        "rpm_nl_gb": 300.0,
        "rpm_nl_bare": 4200.0,
        "kt_nm_per_a": None,
        "tau_gb_cont_nm": round(33.33 * OZIN_TO_NM, 3),  # 0.235 N*m
        "tau_gb_peak_nm": round(132.0 * OZIN_TO_NM, 3),  # 0.932 N*m
        "i_rated_a": 0.52,
        "i_no_load_a": 0.20,
        "i_stall_a": None,
        "power_w": 7.0,
        "mass_kg": 0.45,
        "rear_shaft": "none",
        "unit_price_usd": 59.0,
        "source_note": "2026-12-30 anaheimautomation.com (7 W, 36 mm OD, plain end-cap)",
    },
    {
        "id": "robotshop_42pg_775_13_24v",
        "model": "RobotShop 42PG-775-13 (24V)",
        "vendor": "RobotShop / E-S Motor",
        "n_plan": 13.0,
        "rpm_nl_gb": 630.0,
        "rpm_nl_bare": 8190.0,
        "kt_nm_per_a": None,  # derived = 0.0280 N*m/A
        "tau_gb_cont_nm": round(30.0 * KGCM_TO_NM, 3),  # 2.942 N*m rated
        "tau_gb_peak_nm": round(55.0 * KGCM_TO_NM, 3),  # est peak > rated
        "i_rated_a": 13.0,
        "i_no_load_a": 0.70,
        "i_stall_a": 24.5,
        "power_w": None,
        "mass_kg": 0.65,
        "rear_shaft": "encoder_only",
        "unit_price_usd": 43.95,
        "source_note": "2026-12-30 robotshop.com (2,983 stock; 630 RPM nl, <13 A rated, 24.5 A stall!)",
    },
    {
        "id": "superdroid_ig52_02_24v",
        "model": "SuperDroid IG52-02 (24V, 1:19)",
        "vendor": "SuperDroid Robots (US)",
        "n_plan": 19.0,
        "rpm_nl_gb": 290.0,
        "rpm_nl_bare": 5510.0,
        "kt_nm_per_a": 0.037,
        "tau_gb_cont_nm": 2.40,
        "tau_gb_peak_nm": 6.00,
        "i_rated_a": 2.75,
        "i_no_load_a": 0.50,
        "i_stall_a": 20.0,
        "power_w": None,
        "mass_kg": 1.35,
        "rear_shaft": "encoder_only",
        "unit_price_usd": 140.0,
        "source_note": "2026-12-29 SuperDroid (1.1-1.6 kg ea, Ke~0.037, >2.0 A)",
    },
    {
        "id": "superdroid_ig42_24v",
        "model": "SuperDroid IG42 (24V, 1:24)",
        "vendor": "SuperDroid Robots (US)",
        "n_plan": 24.0,
        "rpm_nl_gb": 290.0,
        "rpm_nl_bare": 6960.0,
        "kt_nm_per_a": 0.0327,
        "tau_gb_cont_nm": 1.60,
        "tau_gb_peak_nm": 4.00,
        "i_rated_a": 2.20,
        "i_no_load_a": 0.40,
        "i_stall_a": None,
        "power_w": None,
        "mass_kg": 0.55,
        "rear_shaft": "encoder_only",
        "unit_price_usd": 58.0,
        "source_note": "2026-12-29 SuperDroid (Branches B/C 1:24/1:49 only)",
    },
    {
        "id": "pittman_14203s009",
        "model": "AMETEK Pittman 14203S009",
        "vendor": "AMETEK Pittman (US)",
        "n_plan": 14.0,
        "rpm_nl_gb": None,
        "rpm_nl_bare": None,
        "kt_nm_per_a": 0.0327,  # 4.63 oz-in/A
        "tau_gb_cont_nm": 1.60,
        "tau_gb_peak_nm": 2.50,
        "i_rated_a": 2.50,
        "i_no_load_a": 0.40,
        "i_stall_a": None,
        "power_w": None,
        "mass_kg": 1.28,
        "rear_shaft": "custom_oem",
        "unit_price_usd": None,
        "source_note": "Published Kt=4.63 oz-in/A=0.0327 N*m/A (too low for Branch A)",
    },
)

G2_BRAKE_CANDIDATES: tuple[dict[str, Any], ...] = (
    {
        "id": "stepperonline_swb01",
        "model": "STEPPERONLINE SWB-01",
        "non_pm": True,
        "static_torque_nm": 0.25,
        "power_w": 5.0,
        "bore_mm": "5H8",
        "t_eng_ms": None,
        "unit_price_usd": 31.53,
    },
    {
        "id": "miki_bxw_02_10l",
        "model": "Miki Pulley BXW-02-10L",
        "non_pm": True,
        "static_torque_nm": 0.25,
        "power_w": 6.6,
        "bore_mm": "5.5-7 H7",
        "t_eng_ms": 8.0,
        "unit_price_usd": 220.0,
    },
    {
        "id": "miki_bxw_03_10",
        "model": "Miki Pulley BXW-03-10",
        "non_pm": True,
        "static_torque_nm": 0.50,
        "power_w": 9.0,
        "bore_mm": "6-8 H7",
        "t_eng_ms": 25.0,
        "unit_price_usd": 325.0,
    },
    {
        "id": "ogura_mcnb_5g",
        "model": "Ogura MCNB-5G/5GR",
        "non_pm": True,
        "static_torque_nm": 0.50,
        "power_w": 6.8,
        "bore_mm": "8 D-cut",
        "t_eng_ms": None,
        "unit_price_usd": 185.0,
    },
    {
        "id": "keb_combistop_08_0b",
        "model": "KEB Combistop 08 Size 0B",
        "non_pm": True,
        "static_torque_nm": 0.30,
        "power_w": 6.0,
        "bore_mm": "<=8",
        "t_eng_ms": None,
        "unit_price_usd": None,
    },
    {
        "id": "stepperonline_swb03",
        "model": "STEPPERONLINE SWB-03 (front 3.6:1 belt stage)",
        "non_pm": True,
        "static_torque_nm": 2.0,
        "power_w": 11.5,
        "bore_mm": "8",
        "t_eng_ms": None,
        "unit_price_usd": 32.67,
        "mount_location": "front_belt_3p6_stage",
        "joint_hold_nm": round(2.0 * BELT_RATIO * BELT_ETA, 2),
    },
    {
        "id": "teknic_mpc023",
        "model": "Teknic MPC023",
        "non_pm": True,
        "static_torque_nm": 0.50,
        "power_w": 6.5,
        "bore_mm": "6.35/8",
        "t_eng_ms": None,
        "unit_price_usd": 219.0,
    },
)


def screen_g3_motor(c: dict[str, Any]) -> dict[str, Any]:
    """Screen one G3 Branch A motor candidate purely from physics."""
    n_plan = float(c["n_plan"])
    n_total = n_plan * BELT_RATIO
    kt_source = "published"
    if c.get("kt_nm_per_a") is not None:
        kt_eff = float(c["kt_nm_per_a"])
    elif c.get("rpm_nl_bare") is not None:
        omega_nl = float(c["rpm_nl_bare"]) * (2.0 * math.pi / 60.0)
        kt_eff = V_BUS / omega_nl
        kt_source = "derived_from_24v_noload"
    else:
        raise ValueError(f"Candidate {c['id']} lacks kt_nm_per_a and rpm_nl_bare")

    i_nl = float(c.get("i_no_load_a", 0.35))
    t1_3a_nm = n_total * BELT_ETA * kt_eff * max(0.0, 3.0 - i_nl)
    joint_cont_nm = float(c["tau_gb_cont_nm"]) * BELT_RATIO * BELT_ETA
    joint_peak_nm = float(c["tau_gb_peak_nm"]) * BELT_RATIO * BELT_ETA

    hard_fails: list[str] = []
    watches: list[str] = []

    if n_plan > 20.0:
        hard_fails.append("BRANCH_BC_ONLY")
    if float(c["tau_gb_cont_nm"]) < 1.20 or float(c["tau_gb_peak_nm"]) < 2.50:
        hard_fails.append("ELIMINATED_UNDERTORQUE")
    if (
        t1_3a_nm < 6.0
        or float(c["i_rated_a"]) > 3.5
        or (c.get("i_stall_a") is not None and float(c["i_stall_a"]) > 18.0)
    ):
        hard_fails.append("ELIMINATED_LOW_KT_HIGH_CURRENT")

    if float(c["mass_kg"]) > 1.0:
        watches.append("TURRET_MASS_WATCH")
    if c.get("rear_shaft") != "stock":
        watches.append("REAR_SHAFT_RFQ_REQUIRED")
    if c.get("unit_price_usd") is not None and float(c["unit_price_usd"]) > 300.0:
        watches.append("OEM_PRICE_WATCH")
    elif c.get("unit_price_usd") is None:
        watches.append("PENDING_KT_AND_PRICE_RFQ")
    if 2.0 < float(c["i_rated_a"]) <= 3.5:
        watches.append("CURRENT_WATCH")

    if "BRANCH_BC_ONLY" in hard_fails:
        verdict = "BRANCH_BC_ONLY"
    elif "ELIMINATED_UNDERTORQUE" in hard_fails:
        verdict = "ELIMINATED_UNDERTORQUE"
    elif "ELIMINATED_LOW_KT_HIGH_CURRENT" in hard_fails:
        verdict = "ELIMINATED_LOW_KT_HIGH_CURRENT"
    elif c.get("unit_price_usd") is not None and float(c["unit_price_usd"]) > 300.0:
        verdict = "OEM_VOLUME_ONLY"
    elif float(c["mass_kg"]) > 1.65:
        verdict = "MASS_WATCH_RFQ"
    else:
        verdict = "TOP_RFQ_CANDIDATE"

    return {
        "id": c["id"],
        "model": c["model"],
        "vendor": c["vendor"],
        "n_plan": n_plan,
        "n_total": round(n_total, 2),
        "kt_eff_nm_per_a": round(kt_eff, 4),
        "kt_source": kt_source,
        "t1_3a_nm": round(t1_3a_nm, 2),
        "tau_gb_cont_nm": round(float(c["tau_gb_cont_nm"]), 3),
        "tau_gb_peak_nm": round(float(c["tau_gb_peak_nm"]), 3),
        "joint_cont_nm": round(joint_cont_nm, 2),
        "joint_peak_nm": round(joint_peak_nm, 2),
        "i_rated_a": c["i_rated_a"],
        "i_stall_a": c.get("i_stall_a"),
        "mass_kg": c["mass_kg"],
        "rear_shaft": c["rear_shaft"],
        "unit_price_usd": c.get("unit_price_usd"),
        "hard_fails": hard_fails,
        "watches": watches,
        "verdict": verdict,
        "source_note": c.get("source_note", ""),
    }


def screen_g2_brake(b: dict[str, Any]) -> dict[str, Any]:
    """Screen one G2 power-off holding brake (strictly non-PM BINDING)."""
    hard_fails: list[str] = []
    watches: list[str] = []
    if not b.get("non_pm", False):
        hard_fails.append("REJECTED_PM_BRAKE_NON_PM_BINDING")
    mount_loc = str(b.get("mount_location", "motor_rear_shaft"))
    tau = float(b["static_torque_nm"])
    max_tau = 2.50 if mount_loc == "front_belt_3p6_stage" else 0.80
    if tau < 0.20 or tau > max_tau:
        hard_fails.append("TORQUE_OUT_OF_RANGE")
    if float(b["power_w"]) > 8.0:
        watches.append("ECONOMIZER_WATCH")
    if b.get("t_eng_ms") is None:
        watches.append("BENCH_LCR_SCOPE_REQUIRED")
    if tau < 0.25:
        watches.append("MARGIN_WATCH")
    out = {
        "id": b["id"],
        "model": b["model"],
        "non_pm": bool(b.get("non_pm", False)),
        "mount_location": mount_loc,
        "static_torque_nm": tau,
        "power_w": float(b["power_w"]),
        "bore_mm": b["bore_mm"],
        "t_eng_ms": b.get("t_eng_ms"),
        "unit_price_usd": b.get("unit_price_usd"),
        "hard_fails": hard_fails,
        "watches": watches,
        "verdict": "REJECTED" if hard_fails else "PASS_SCREENING",
    }
    if mount_loc == "front_belt_3p6_stage":
        out["joint_hold_nm"] = round(tau * BELT_RATIO * BELT_ETA, 2)
    return out


def build_screening_matrix() -> dict[str, Any]:
    g3_rows = [screen_g3_motor(c) for c in G3_CANDIDATES]
    g2_rows = [screen_g2_brake(b) for b in G2_BRAKE_CANDIDATES]
    return {
        "status": "HOLD_PRE_PO",
        "simulation_status": "SIM_SCREENING_ONLY",
        "open_gates": "G2-G15 OPEN",
        "ferrite_ruling": "J1-J3 motors: ferrite recorded preference (NOT binding gate); G2 brakes: strictly non-PM BINDING (2026-12-29 engineering ruling)",
        "belt_ratio": BELT_RATIO,
        "belt_eta": BELT_ETA,
        "stage1_off_the_shelf_bundle": {
            "policy": "100% off-the-shelf Add-to-Cart for Stage-1 single-axis prototype; OEM RFQs deferred to Stage-2 batch production (Qty 100+)",
            "g3_motor": "Anaheim BDPG-60-110-24V-3000-R15 ($210.00, 12 in stock Anaheim CA, 12 mm shaft; download STEP before final A1 plate print; do NOT cut existing DXFs; parameterize n_plan=15.0 / n_total=54.0 in firmware & clamp ITRIP<=3.0 A)",
            "g2_brake": "STEPPERONLINE SWB-03 ($32.67 official StepperOnline / ~$61.62 reseller, 2.0 N*m, 24 V, Ø8 mm bore, front 3.6:1 belt stage -> 6.12 N*m joint hold >= 4.52 N*m full-dress 500 g, 1.35x margin; 11.5 W cont -> test 12 V PWM hold economizer ~2.88 W w/ recirc diode switched to fast-decay TVS on K1 open + LCR/scope t_eng)",
            "front_stage_coupler_kit": "Steel 12->8 mm rigid clamping coupler + Ø8 mm x 150 mm hardened D-cut shaft + 2x F688-2RS (straddle-mount) + 20T HTD-3M Ø8 mm extended-hub pulley + 1x 72T HTD-3M (6 mm belt) driven pulley + 423/426-3M-6 Gates GT3/Kevlar belt (@ C=140 mm; or C=105.1 mm for 354-3M-06) + 2x 354-3M-06 upper coaxial ($1.33 ea VBeltSupply)",
            "g10_encoder": "AMT212D-V ($75.14, 155 DigiKey, recommended 14-bit; alt AMT212A-V $66.67, 579 DigiKey) @ VDD=5.0 V + AMT-06C-1-036 ($33.64 Mouser 253 / $36.63 DigiKey 385) + 2x THVD1450DR (~$2.31 ea DigiKey, VCC=3.3 V NEVER 5 V!) + SOIC-8->DIP breakout/0.1uF/120ohm term",
            "g8_driver": "DRV8873H-Q1EVM ($106.73 Mouser / $113.26 DigiKey in stock) or DRV8873HEVM ($82.50 TI Store / $106.85 DigiKey)",
            "g8_mcu": "LAUNCHXL-F280049C ($61.35 TI Store / Mouser 595-LAUNCHXLF280049C)",
            "g15_chopper_parts": "HS25 3R3 J, SMCJ26A, 63MXG4700MEFCSN25X35, LM4040B25, TLV3201, PSMN4R8-100BSE (100 V D2PAK), 90-125 C thermal cutout bonded to HS25 chassis (replaces ineffective 10 A fuse!), 10-12 V gate-drive rail/driver, 5.0 V aux reg + LM4040 bias R, 10-100k G-S pulldown, 10-22 ohm Rg, 0.1% divider resistors (IRLZ44N 55 V excluded)",
            "g4_safety_interlock": "IDEC XW1E-BV412MR NC latching E-stop + Pilz PNOZ s4 or Omron G7SA-3A1B-DC24 + fast-decay Zener/TVS brake clamp (required before A5 Shot 3 / >1.4 rad/s)",
            "psu_note": "24 V DC >= 10 A regulated bench supply w/ verified current limit/foldback",
            "belts_and_fixtures": "423/426-3M-6 base belt + 2x 354-3M-06 upper coaxial ($1.33 ea VBeltSupply) + 3D-printed A1-A4 fixtures (zero SendCutSend metal until A1-A5 pass)",
            "est_core_verified_usd_range": [526.81, 536.33],
            "est_subtotal_usd": 536.33,
        },
        "g3_summary": {
            "total": len(g3_rows),
            "top_rfq_candidates": [r["id"] for r in g3_rows if r["verdict"] == "TOP_RFQ_CANDIDATE"],
            "eliminated": [
                r["id"]
                for r in g3_rows
                if r["verdict"].startswith("ELIMINATED") or r["verdict"] == "BRANCH_BC_ONLY"
            ],
        },
        "g3_motors": g3_rows,
        "g2_brakes": g2_rows,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="TX-101 physics-based G3 motor & G2 brake screener.")
    ap.add_argument(
        "--json-out",
        default=str(Path(__file__).resolve().parents[1] / "docs" / "g3_g2_screening_matrix.json"),
    )
    args = ap.parse_args()
    matrix = build_screening_matrix()
    out_p = Path(args.json_out)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(matrix, indent=2) + "\n", encoding="utf-8")

    print(
        f"TX-101 G3/G2 Screener: {len(matrix['g3_motors'])} motors "
        f"({len(matrix['g3_summary']['top_rfq_candidates'])} TOP_RFQ, "
        f"{len(matrix['g3_summary']['eliminated'])} ELIMINATED/BC), "
        f"{len(matrix['g2_brakes'])} brakes"
    )
    for r in matrix["g3_motors"]:
        print(
            f"  [{r['verdict']:<30}] {r['model']:<42} "
            f"Kt={r['kt_eff_nm_per_a']:.4f} T1={r['t1_3a_nm']:5.2f}Nm "
            f"gb={r['tau_gb_cont_nm']:4.2f}/{r['tau_gb_peak_nm']:5.2f}Nm "
            f"I={r['i_rated_a']:4.1f}A m={r['mass_kg']:4.2f}kg"
        )
    print(f"Saved {out_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
