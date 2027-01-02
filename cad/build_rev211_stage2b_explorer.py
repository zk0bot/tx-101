#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate the 11th offline zero-CDN HTML workbook: Stage-2B Tech-Radar & A01-20T/22T Explorer.

Reads all 5 primary Stage-2B JSON SSOTs directly from docs/ and simulation/:
  - docs/concept_c_rev211_stage2b_a01_plg52_variants.json (A01-20T & A01-22T live 99-solid OCCT + MuJoCo)
  - docs/concept_c_rev211_stage2b_a01_feasibility_audit.json (C-Rev2.11 anchor, PLG52 18T blocker, churn)
  - docs/concept_c_rev211_zvd_belt_flex_study.json (ZVD + dual 14-bit AMT212D-V belt-flex control)
  - docs/concept_c_rev211_j6_guide_and_wear_sock_study.json (J6 guide fallback & <30 s wear-sock shunt)
  - simulation/concept_c_rev211_stage2b_tactile_recovery_results.json (zero-weld Tasks 9 & 10)

Emits:
  - tools/rev211-stage2b-explorer/index.html (100% self-contained single-file HTML5, zero external URLs/CDNs,
    zero innerHTML, Object.create(null) storage, CSV formula neutralization, live Node.js-verified JS physics)

Honesty & Spend Fences:
  - SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN · stage2_full_metal_ready = false
  - Stage-1 bench order on Founder HOLD (zero spend) · Zero fabricated quotes · Zero binary blobs
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent

PLG52_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_plg52_variants.json"
A01_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_feasibility_audit.json"
ZVD_JSON = REPO_ROOT / "docs" / "concept_c_rev211_zvd_belt_flex_study.json"
J6_JSON = REPO_ROOT / "docs" / "concept_c_rev211_j6_guide_and_wear_sock_study.json"
TACTILE_JSON = REPO_ROOT / "simulation" / "concept_c_rev211_stage2b_tactile_recovery_results.json"
OUT_HTML = REPO_ROOT / "tools" / "rev211-stage2b-explorer" / "index.html"

STAGE2B_GATE_CHECKLIST: list[dict[str, str]] = [
    {"id": "S2B-01", "area": "A01-20T / PLG52", "item": "Confirm PLG52 J2 & J3 output shaft policy: stepped Ø10 mm keyed (+1.55 mm wall) or Ø12 mm D-flat (+1.95 mm) for A01-20T (20T/54T, 384-3MGT-09), OR step both J2 & J3 to >=22T (A01-22T 22T/58T) if unmodified Ø12 mm DIN 6885 4x1.8 keyway is mandated."},
    {"id": "S2B-02", "area": "A01-20T / Belts", "item": "Verify stock Gates GT3 384-3MGT-09 (+2.165 mm short+CD) & 390-3MGT-15 (+1.170 mm short+CD) availability and confirm Ø18.0 mm smooth flat backside rollers fit 2.93 / 3.57 mm ISO 13050 WC slots."},
    {"id": "S2B-03", "area": "A01-20T / Guards", "item": "Inspect post-clip j3_belt_guard (R_in=29.9 / R_out=31.7, max R=129.80 mm, 1.59 mm rim-corner wall, 0.0000 mm^3 exposed slot_belt_n) and confirm stock fore.f_shell_hi (f_sh_x0=50.5 mm) clears elbow guard by +2.22 mm at q3=-115 deg."},
    {"id": "S2B-04", "area": "G2/G3 / ZVD", "item": "Measure empirical elbow torsional stiffness K_theta,J3 and damping zeta on real hardware; confirm K_theta,J3 >= 94.1 N*m/rad (C-Rev2.11) or >= 102.4 N*m/rad (A01-20T) for >=0.70 deg static margin below 2.50 deg STO."},
    {"id": "S2B-05", "area": "G4/G12 / STO", "item": "Update coaxial slip observer firmware constants (c=0.70, N_J3=57.8571 for A01-20T; c=0.5455, N_J3=55.0 for C-Rev2.11) and verify 3.0 deg reg slip trips <=2 ms and 1-tooth dynamic jump trips <=20 ms."},
    {"id": "S2B-06", "area": "G13 / J6 Guide", "item": "Bench-measure PTFE-filled Delrin AF split-palm hysteresis at 10.7 N/jaw with S4B-2 <=0.16 N*m hardware cap on Z=28.0 mm 16T input shaft; escalate to Option R1 HIWIN MGN5H (+22 g, internal bridge redesign) or R2 MGN7H (+5 mm palm X) only if hysteresis >20%."},
    {"id": "S2B-07", "area": "G11 / Wear Sock", "item": "Validate W1 Shore-50A silicone wear sock (0.40/0.50 mm + 13 mm toe, <=10% load shunt, ~15 s tool-free swap) on live G11-FTO foil strain-gauge pad; apply +0.20 mm retrofit closed-stop SW offset until Stage-2B recesses pad 2.35->1.95 mm."},
    {"id": "S2B-08", "area": "G11/G13 / Tactile", "item": "Re-verify perturbed miss-recovery & multi-turn hex-bolt corner abrasion on physical G11-FTO pads + W1 silicone sock; log empirical cross-threading & wrench-flat slip margins (currently SIM_SCREENING_ONLY / BENCH_TBD)."},
]


def _safe_json_embed(obj: object) -> str:
    return json.dumps(obj, separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")


def _compact_payload() -> dict[str, object]:
    plg = json.loads(PLG52_JSON.read_text(encoding="utf-8"))
    a01 = json.loads(A01_JSON.read_text(encoding="utf-8"))
    zvd = json.loads(ZVD_JSON.read_text(encoding="utf-8"))
    j6 = json.loads(J6_JSON.read_text(encoding="utf-8"))
    tac = json.loads(TACTILE_JSON.read_text(encoding="utf-8"))

    # Compact cleanly while preserving 100% of verified primary-SSOT fields needed by UI & tests
    return {
        "meta": {
            "status": "SIM_SCREENING_ONLY",
            "open_gates": "G2-G15 OPEN",
            "stage2_full_metal_ready": False,
            "frozen_cad_churn_lines": 0,
            "schemas": {
                "plg52": plg["schema"],
                "a01": a01["schema"],
                "zvd": zvd["schema"],
                "j6": j6["schema"],
                "tactile": tac["schema"],
            },
        },
        "rev211_anchor": a01["baseline_rev211_anchor"],
        "a01_raw": {
            "plg52_audit": a01["plg52_pinion_bore_audit"],
            "belts": a01["belt_and_idler_audit"],
            "cad": a01["live_occt_brep_audit"],
            "phys": a01["live_mujoco_physics_audit"],
            "zvd_transfer": a01["zvd_and_sto_transfer"],
            "churn": a01["part_churn_99_inventory"],
        },
        "plg52_variants": {
            "recommendation": plg["recommendation"],
            "j2_j3_shaft_symmetry_note": plg["j2_j3_shaft_symmetry_note"],
            "A01_20T": plg["variants"]["A01_20T"],
            "A01_22T": plg["variants"]["A01_22T"],
        },
        "zvd": {
            "physics_anchors": zvd["physics_anchors"],
            "zvd_shapers": {
                "J3_500g_nominal": zvd["zvd_shapers"]["J3_500g_nominal"],
                "J2_500g_nominal": zvd["zvd_shapers"]["J2_500g_nominal"],
            },
            "core_benchmarks": zvd["core_benchmarks"],
            "j3_stiffness_sweep": zvd["j3_stiffness_uncertainty_sweep"],
            "fault_injection": zvd["fault_injection_coaxial_slip"],
            "j1_sls": zvd["j1_sls_zvd_compatibility"],
        },
        "j6": {
            "cad_anchors": j6["cad_anchors"],
            "guide_mechanics": j6["study1_j6_guide_mechanics"],
            "rail_packaging": j6["study1_rail_3d_packaging_and_mass"],
            "study1_recommendation": j6["study1_recommendation"],
            "wear_sock_options": j6["study2_wear_sock_options"],
            "study2_recommendation": j6["study2_recommendation"],
        },
        "tactile": {
            "engine": tac["engine"],
            "passed": tac["passed"],
            "total": tac["total"],
            "all_zero_weld": tac["all_zero_weld"],
            "all_zero_saucer_hits": tac["all_zero_saucer_hits"],
            "tasks": tac["tasks"],
        },
        "checklist": STAGE2B_GATE_CHECKLIST,
    }


def build_stage2b_explorer_html() -> str:
    data_js = _safe_json_embed(_compact_payload())
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>TX-101 Stage-2B Tech-Radar &amp; A01-20T/22T Engineering Explorer</title>
<style>
:root {{
  --bg: #0f141c; --panel: #171f2b; --panel2: #1d2736; --border: #2c394d;
  --text: #e6edf5; --muted: #93a4ba; --accent: #38bdf8; --ok: #34d399;
  --warn: #fbbf24; --bad: #f87171; --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
}}
* {{ box-sizing: border-box; }}
body {{ margin: 0; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; background: var(--bg); color: var(--text); line-height: 1.45; }}
header {{ background: linear-gradient(180deg, #162031, #111823); border-bottom: 1px solid var(--border); padding: 14px 20px; }}
header h1 {{ margin: 0 0 6px; font-size: 1.2rem; letter-spacing: 0.01em; }}
.badges {{ display: flex; flex-wrap: wrap; gap: 8px; font-size: 0.78rem; }}
.badge {{ padding: 3px 9px; border-radius: 999px; border: 1px solid var(--border); background: var(--panel2); color: var(--text); font-family: var(--mono); }}
.badge.ok {{ border-color: #1f6b53; color: var(--ok); background: rgba(52,211,153,0.09); }}
.badge.warn {{ border-color: #785a1c; color: var(--warn); background: rgba(251,191,36,0.09); }}
.badge.bad {{ border-color: #7f2d2d; color: var(--bad); background: rgba(248,113,113,0.09); }}
nav.tabs {{ display: flex; flex-wrap: wrap; gap: 6px; padding: 10px 20px; background: var(--panel); border-bottom: 1px solid var(--border); }}
nav.tabs button {{ background: var(--panel2); color: var(--muted); border: 1px solid var(--border); border-radius: 6px; padding: 8px 13px; cursor: pointer; font-weight: 600; font-size: 0.85rem; }}
nav.tabs button.active {{ background: rgba(56,189,248,0.14); color: var(--accent); border-color: var(--accent); }}
main {{ max-width: 1320px; margin: 0 auto; padding: 16px 20px 36px; }}
section.tab {{ display: none; }}
section.tab.active {{ display: block; }}
.grid2 {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(360px, 1fr)); gap: 14px; margin-bottom: 14px; }}
.card {{ background: var(--panel); border: 1px solid var(--border); border-radius: 8px; padding: 14px; margin-bottom: 14px; }}
.card h2 {{ margin: 0 0 8px; font-size: 1.02rem; color: var(--accent); }}
.card h3 {{ margin: 10px 0 6px; font-size: 0.92rem; color: #c7d6ea; }}
.note {{ font-size: 0.83rem; color: var(--muted); margin: 4px 0 10px; }}
table {{ width: 100%; border-collapse: collapse; font-size: 0.82rem; margin-top: 6px; }}
th, td {{ border: 1px solid var(--border); padding: 6px 8px; text-align: left; vertical-align: top; }}
th {{ background: var(--panel2); color: #cbd8e8; font-weight: 600; }}
td.num, th.num {{ text-align: right; font-family: var(--mono); }}
.ctrl {{ display: grid; grid-template-columns: 1fr auto; gap: 6px 10px; align-items: center; margin-bottom: 8px; font-size: 0.84rem; }}
.ctrl input[type="range"], .ctrl select {{ grid-column: 1 / -1; width: 100%; }}
select, button.act {{ background: var(--panel2); color: var(--text); border: 1px solid var(--border); border-radius: 5px; padding: 6px 10px; font-size: 0.83rem; }}
button.act {{ cursor: pointer; font-weight: 600; }}
button.act:hover {{ border-color: var(--accent); color: var(--accent); }}
.kpi-row {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 8px; margin-top: 8px; }}
.kpi {{ background: var(--panel2); border: 1px solid var(--border); border-radius: 6px; padding: 8px 10px; }}
.kpi .lbl {{ font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }}
.kpi .val {{ font-family: var(--mono); font-size: 1.02rem; font-weight: 700; margin-top: 2px; }}
.ok-txt {{ color: var(--ok); }} .warn-txt {{ color: var(--warn); }} .bad-txt {{ color: var(--bad); }}
canvas {{ width: 100%; height: auto; background: #0b1017; border: 1px solid var(--border); border-radius: 6px; display: block; }}
.toolbar {{ display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin: 8px 0; }}
.chk-row {{ display: grid; grid-template-columns: 24px 72px 130px 1fr; gap: 8px; padding: 7px 6px; border-bottom: 1px solid var(--border); font-size: 0.83rem; align-items: start; }}
footer {{ max-width: 1320px; margin: 0 auto; padding: 0 20px 24px; font-size: 0.78rem; color: var(--muted); }}
</style>
</head>
<body>
<header>
  <h1>TX-101 Stage-2B Tech-Radar &amp; PLG52-Compliant A01-20T / A01-22T Explorer</h1>
  <div class="badges" id="hdrBadges"></div>
</header>
<nav class="tabs" id="tabNav" role="tablist">
  <button type="button" class="active" data-tab="t1">1. A01-20T / 22T &amp; PLG52 Shaft</button>
  <button type="button" data-tab="t2">2. ZVD &amp; AMT212D-V Belt-Flex</button>
  <button type="button" data-tab="t3">3. J6 Guide &amp; Wear-Sock Shunt</button>
  <button type="button" data-tab="t4">4. Zero-Weld Tasks 9-10 &amp; Checklist</button>
</nav>
<main>
  <!-- TAB 1: A01-20T/22T vs C-Rev2.11 + PLG52 Pinion Canvas -->
  <section id="t1" class="tab active">
    <div class="card">
      <h2>Stage-2B Candidate Comparison (Live 99-Solid OCCT + MuJoCo 4.2.0)</h2>
      <p class="note" id="a01RecNote"></p>
      <div style="overflow-x:auto;"><table id="tblCandidates"></table></div>
    </div>
    <div class="grid2">
      <div class="card">
        <h2>Interactive PLG52 3MGT Pinion Tooth-Root &amp; Keyway Inspector</h2>
        <p class="note">R_root = R_pitch - 0.38 (PLD) - 1.22 (groove) = R_pitch - 1.60 mm. Catches the raw 18T tooth-root breakthrough (-0.81 mm) on standard Ø12 mm DIN 6885 4x1.8 mm keyed PLG52 shafts.</p>
        <div class="ctrl"><label for="slPinZ">Pinion Tooth Count (3MGT)</label><span id="valPinZ" style="font-family:var(--mono)"></span><input id="slPinZ" type="range" min="16" max="28" step="1" value="20" /></div>
        <div class="ctrl"><label for="selShaft">PLG52 Output Shaft Interface</label><span id="valShaft" style="font-family:var(--mono)"></span>
          <select id="selShaft">
            <option value="d12_key">Standard Ø12.0 mm DIN 6885 4x1.8 Keyway (R_key=7.80 mm)</option>
            <option value="d10_key" selected>Stepped Ø10.0 mm DIN 6885 3x1.4 Keyway (R_key=6.40 mm, stanchion match)</option>
            <option value="d12_dflat">Ø12.0 mm D-Flat / Keyless Clamp Hub (R_bore=6.00 mm)</option>
          </select>
        </div>
        <div class="kpi-row" id="kpiPinion"></div>
        <p class="note" id="shaftSymNote" style="margin-top:10px;"></p>
      </div>
      <div class="card">
        <h2>Scaled Pinion Root vs Shaft / Keyway Cross-Section</h2>
        <canvas id="cvPinion" width="480" height="320"></canvas>
      </div>
    </div>
  </section>

  <!-- TAB 2: ZVD & AMT212D-V Belt-Flex -->
  <section id="t2" class="tab">
    <div class="grid2">
      <div class="card">
        <h2>Interactive K_theta Torsional Stiffness &amp; 2.5 deg STO Floor Explorer</h2>
        <p class="note">Empirical K_theta and damping zeta remain BENCH_TBD until G2/G3 hardware testing. Evaluates static twist theta_s = tau / K_theta, 2.50 deg STO margin, natural frequency fn, and ZVD duration Td.</p>
        <div class="ctrl"><label for="selZvdVar">Variant Anchor</label><span id="valZvdVar" style="font-family:var(--mono)"></span>
          <select id="selZvdVar">
            <option value="rev211">C-Rev2.11 (J3 500 g = 2.954 N*m, c = 24/44, N_J3 = 55.0)</option>
            <option value="a01_20t" selected>A01-20T (J3 500 g = 3.216 N*m, c = 28/40, N_J3 = 57.857)</option>
          </select>
        </div>
        <div class="ctrl"><label for="slKth">Elbow Belt Stiffness K_theta (N*m/rad)</label><span id="valKth" style="font-family:var(--mono)"></span><input id="slKth" type="range" min="60" max="320" step="2" value="160" /></div>
        <div class="ctrl"><label for="slTau3">Static J3 Elbow Torque (N*m)</label><span id="valTau3" style="font-family:var(--mono)"></span><input id="slTau3" type="range" min="1.5" max="4.5" step="0.001" value="3.216" /></div>
        <div class="ctrl"><label for="slZeta">Modal Damping Ratio zeta (BENCH_TBD)</label><span id="valZeta" style="font-family:var(--mono)"></span><input id="slZeta" type="range" min="0.02" max="0.20" step="0.01" value="0.06" /></div>
        <div class="kpi-row" id="kpiZvd"></div>
      </div>
      <div class="card">
        <h2>C-Rev2.11 K_theta Sweep: Peak Twist vs 2.5 deg STO &amp; Droop Cut</h2>
        <canvas id="cvZvd" width="520" height="320"></canvas>
      </div>
    </div>
    <div class="card">
      <h2>1 kHz RK4 Core Benchmarks (Causal Delayed 14-bit AMT212D-V, Zero Plant Peeking)</h2>
      <div style="overflow-x:auto;"><table id="tblZvdBench"></table></div>
    </div>
  </section>

  <!-- TAB 3: J6 Guide & Wear-Sock Shunt -->
  <section id="t3" class="tab">
    <div class="grid2">
      <div class="card">
        <h2>Interactive J6 Guide Mechanics &amp; S4B-2 16T-Input Torque Solver</h2>
        <p class="note">Maps 14T pinion torque back through the 16:14 speed-up stage onto the Z=28.0 mm 16T/bevel INPUT shaft (S4B-2 hardware ceiling <= 0.16 N*m).</p>
        <div class="ctrl"><label for="selGuidePreset">Preset Regime</label><span id="valGuidePreset" style="font-family:var(--mono)"></span>
          <select id="selGuidePreset">
            <option value="delrin_ctr" selected>PTFE Delrin AF — Pad Center (mu=0.08, L_brg=49, L_arm=50)</option>
            <option value="pom_worn_tip">Worn/Dusty POM — Fingertip (mu=0.25, L_brg=49, L_arm=70)</option>
            <option value="mgn5h_tip">Option R1 HIWIN MGN5H — Tip + 0.50 N Seal (mu=0.004, L_brg=13.5, L_arm=70)</option>
            <option value="mgn7h_tip">Option R2 HIWIN MGN7H — Tip + 0.50 N Seal (mu=0.004, L_brg=21.8, L_arm=70)</option>
          </select>
        </div>
        <div class="ctrl"><label for="slMu">Guide Friction mu</label><span id="valMu" style="font-family:var(--mono)"></span><input id="slMu" type="range" min="0.004" max="0.35" step="0.002" value="0.08" /></div>
        <div class="ctrl"><label for="slLbrg">Bearing / Rail Ball-Track Span L_brg (mm)</label><span id="valLbrg" style="font-family:var(--mono)"></span><input id="slLbrg" type="range" min="13.5" max="49.0" step="0.1" value="49.0" /></div>
        <div class="ctrl"><label for="slLarm">Cantilever Lever Arm L_arm (mm)</label><span id="valLarm" style="font-family:var(--mono)"></span><input id="slLarm" type="range" min="45.0" max="75.0" step="1.0" value="50.0" /></div>
        <div class="ctrl"><label for="slSeal">Seal Preload Drag per Carriage (N, BENCH_TBD)</label><span id="valSeal" style="font-family:var(--mono)"></span><input id="slSeal" type="range" min="0.0" max="1.0" step="0.05" value="0.0" /></div>
        <div class="ctrl"><label for="slEta">Gear-Train Efficiency eta (BENCH_TBD)</label><span id="valEta" style="font-family:var(--mono)"></span><input id="slEta" type="range" min="0.75" max="0.95" step="0.01" value="0.88" /></div>
        <div class="kpi-row" id="kpiGuide"></div>
      </div>
      <div class="card">
        <h2>Interactive &lt;30 s Tactile Wear-Sock Parallel Load-Shunt Solver</h2>
        <p class="note">Models exact 2.35 mm pad shear span + 13.0 mm closed distal toe web on 40x13x2.35 mm G11-FTO pads. Shunt floor <= 10.0%.</p>
        <div class="ctrl"><label for="selSockPreset">Wear-Skin Preset</label><span id="valSockPreset" style="font-family:var(--mono)"></span>
          <select id="selSockPreset">
            <option value="w1" selected>W1 Shore-50A Silicone Sock (E=2.2 MPa, t_f=0.40, t_s=0.50 mm)</option>
            <option value="w2">W2 Die-Cut PSA Friction Strip (E=3.0 MPa, t_f=0.35, t_s=0.00 mm — zero side shunt)</option>
            <option value="w3">W3 Rigid TPU-95A Snap Cartridge (E=60.0 MPa, t_f=1.00, t_s=1.20 mm — FALSIFIED)</option>
          </select>
        </div>
        <div class="ctrl"><label for="slE">Elastomer Young's Modulus E (MPa)</label><span id="valE" style="font-family:var(--mono)"></span><input id="slE" type="range" min="0.0" max="65.0" step="0.2" value="2.2" /></div>
        <div class="ctrl"><label for="slTf">Front Pad Wall Thickness t_f (mm)</label><span id="valTf" style="font-family:var(--mono)"></span><input id="slTf" type="range" min="0.20" max="1.00" step="0.05" value="0.40" /></div>
        <div class="ctrl"><label for="slTs">Side Web Thickness t_s (mm; 0 = open PSA strip)</label><span id="valTs" style="font-family:var(--mono)"></span><input id="slTs" type="range" min="0.0" max="1.20" step="0.05" value="0.50" /></div>
        <div class="ctrl"><label for="slKpad">G11-FTO Pad Flexure Stiffness k_pad (N/mm, BENCH_TBD)</label><span id="valKpad" style="font-family:var(--mono)"></span><input id="slKpad" type="range" min="50" max="300" step="5" value="150" /></div>
        <div class="kpi-row" id="kpiSock"></div>
      </div>
    </div>
    <div class="card">
      <h2>Committed J6 Guide &amp; Wear-Sock SSOT Comparison</h2>
      <div style="overflow-x:auto;"><table id="tblJ6Summary"></table></div>
      <h3>Committed &lt;30 s Tactile Wear-Sock SSOT Comparison (2.35 mm Pad Span + 13 mm Toe)</h3>
      <div style="overflow-x:auto;"><table id="tblSockSummary"></table></div>
    </div>
  </section>

  <!-- TAB 4: Zero-Weld Tasks 9 & 10 + Persistent Checklist -->
  <section id="t4" class="tab">
    <div class="card">
      <h2>Study #4 — Zero-Weld MuJoCo 4.2.0 Tactile Recovery &amp; Multi-Turn Hex-Bolt Driving</h2>
      <p class="note" id="tacNote"></p>
      <div style="overflow-x:auto;"><table id="tblTactile"></table></div>
      <h3>Task 10 Cycle-by-Cycle Ratchet Telemetry (Post-Settle Gravity-Sag Baselined, 0.0584 mm)</h3>
      <div style="overflow-x:auto;"><table id="tblBoltCycles"></table></div>
    </div>
    <div class="card">
      <h2>Stage-2B Pre-Fork Engineering Gate Checklist (Offline localStorage)</h2>
      <div class="toolbar">
        <span id="chkCount" class="badge"></span>
        <button type="button" class="act" id="btnExpCsv">Export CSV</button>
        <button type="button" class="act" id="btnExpJson">Export JSON</button>
        <button type="button" class="act" id="btnResetChk">Reset Checklist</button>
      </div>
      <div id="chkList"></div>
    </div>
  </section>
</main>
<footer>
  TX-101 Open-Source Hardware (Apache-2.0) · Offline Zero-CDN Engineering Workbook · Status: SIM_SCREENING_ONLY · Physical Bench Gates G2-G15 OPEN · stage2_full_metal_ready = false · Stage-1 Founder HOLD (zero spend) · Zero fabricated distributor quotes.
</footer>
<script>
"use strict";
const DATA = {data_js};
const STORAGE_KEY = "tx101_stage2b_explorer_v1";

function el(tag, attrs, children) {{
  const node = document.createElement(tag);
  if (attrs) {{
    for (const [k, v] of Object.entries(attrs)) {{
      if (k === "className") node.className = v;
      else if (k === "text") node.textContent = String(v);
      else node.setAttribute(k, String(v));
    }}
  }}
  if (children) {{
    for (const ch of children) {{
      if (typeof ch === "string") node.appendChild(document.createTextNode(ch));
      else if (ch) node.appendChild(ch);
    }}
  }}
  return node;
}}

function clearNode(node) {{
  while (node.firstChild) node.removeChild(node.firstChild);
}}

function safeLoadStorageObj(raw) {{
  const out = Object.create(null);
  if (typeof raw !== "string" || !raw.trim()) return out;
  try {{
    const parsed = JSON.parse(raw);
    if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) return out;
    for (const k of Object.keys(parsed)) {{
      if (k === "__proto__" || k === "constructor" || k === "prototype") continue;
      if (typeof parsed[k] === "boolean") out[k] = parsed[k];
    }}
  }} catch (_e) {{
    return Object.create(null);
  }}
  return out;
}}

function csvCell(val) {{
  let s = String(val == null ? "" : val).replace(/\\r?\\n/g, " ");
  if (/^[\\ufeff\\s]*[=+\\-@\\t\\r|]/.test(s)) s = "'" + s;
  return '"' + s.replace(/"/g, '""') + '"';
}}

// === PURE ENGINEERING MATH SOLVERS (Verified < 1e-6 in Node.js vs Python SSOTs) ===
function computePlg52PinionWalls(zTeeth, shaftMode) {{
  if (!Number.isFinite(zTeeth) || zTeeth < 12 || zTeeth > 60) throw new RangeError("zTeeth out of range");
  const rPitch = (zTeeth * 3.0) / (2.0 * Math.PI);
  const rRoot = rPitch - 1.60;
  let rCut = 6.40;
  let minWallReq = 1.50;
  if (shaftMode === "d12_key") {{ rCut = 7.80; minWallReq = 1.00; }}
  else if (shaftMode === "d12_dflat") {{ rCut = 6.00; minWallReq = 1.50; }}
  else if (shaftMode === "d10_key") {{ rCut = 6.40; minWallReq = 1.50; }}
  else throw new RangeError("Unknown shaftMode");
  const wallMm = rRoot - rCut;
  return {{
    zTeeth,
    rPitchMm: rPitch,
    rRootMm: rRoot,
    rCutMm: rCut,
    wallMm,
    viable: wallMm >= minWallReq,
    breakthrough: wallMm < 0.0,
  }};
}}

function computeZvdStoMetrics(kThetaNmRad, tauJ3Nm, jLinkKgm2, zeta) {{
  if (!Number.isFinite(kThetaNmRad) || kThetaNmRad <= 0) throw new RangeError("kTheta must be > 0");
  if (!Number.isFinite(tauJ3Nm) || tauJ3Nm < 0) throw new RangeError("tauJ3 must be >= 0");
  if (!Number.isFinite(jLinkKgm2) || jLinkKgm2 <= 0) throw new RangeError("jLink must be > 0");
  if (!Number.isFinite(zeta) || zeta < 0 || zeta >= 0.99) throw new RangeError("zeta out of range");
  const wn = Math.sqrt(kThetaNmRad / jLinkKgm2);
  const wd = wn * Math.sqrt(1.0 - zeta * zeta);
  const fnHz = wn / (2.0 * Math.PI);
  const tdSec = Math.PI / wd; // ZVD total duration = 2 * (pi / wd) = T_d_cycle
  const zvdDurSec = 2.0 * tdSec;
  const staticTwistDeg = (tauJ3Nm / kThetaNmRad) * (180.0 / Math.PI);
  const stoMarginDeg = 2.50 - staticTwistDeg;
  const maxWindupRad = (1.80 * Math.PI) / 180.0; // >=0.70 deg below 2.50 deg STO
  const kFloorNmRad = Math.ceil((tauJ3Nm / maxWindupRad) * 10.0) / 10.0;
  return {{
    fnHz,
    zvdDurMs: zvdDurSec * 1000.0,
    staticTwistDeg,
    stoMarginDeg,
    kFloorNmRad,
    passesStoFloor: stoMarginDeg >= 0.70,
  }};
}}

function computeJ6GuideMechanics(mu, lBrgMm, lArmMm, sealDragN, eta, isRolling) {{
  if (!Number.isFinite(mu) || mu < 0 || mu > 1.0) throw new RangeError("mu out of range");
  if (!Number.isFinite(lBrgMm) || lBrgMm <= 1.0) throw new RangeError("lBrg out of range");
  if (!Number.isFinite(lArmMm) || lArmMm <= 1.0) throw new RangeError("lArm out of range");
  if (!Number.isFinite(sealDragN) || sealDragN < 0) throw new RangeError("sealDrag out of range");
  if (!Number.isFinite(eta) || eta <= 0.1 || eta > 1.0) throw new RangeError("eta out of range");
  const fPinch = 10.7;
  const fPayloadPerJaw = (0.500 * 9.81) / 2.0; // 2.4525 N/jaw vertical shear at 500 g
  const rPinionM = 0.0056; // m=0.8 14T pitch radius = 5.6 mm
  const tanAlpha = Math.tan((20.0 * Math.PI) / 180.0);
  const s4b2Cap = 0.16;
  const ratio16to14 = 16.0 / 14.0;
  const momentRatio = (2.0 * lArmMm) / lBrgMm;
  const denom = 1.0 - mu * tanAlpha;
  if (denom <= 0.05) throw new RangeError("Self-locking tooth friction regime");
  const fDrive = (fPinch * (1.0 + mu * momentRatio) + mu * fPayloadPerJaw + sealDragN) / denom;
  const fDrag = fDrive - fPinch;
  const hystPct = (100.0 * fDrag) / fDrive;
  const tau14t = 2.0 * fDrive * rPinionM;
  const tau16tIdeal = tau14t * ratio16to14;
  const tau16tEta = tau16tIdeal / eta;
  const tau14tCapEta = (s4b2Cap / ratio16to14) * eta;
  const fDriveMax = tau14tCapEta / (2.0 * rPinionM);
  const fPinchMax = Math.max(0.0, (fDriveMax * denom - mu * fPayloadPerJaw - sealDragN) / (1.0 + mu * momentRatio));
  return {{
    fDriveN: fDrive,
    fDragN: fDrag,
    hystPct,
    tau14tNm: tau14t,
    tau16tIdealNm: tau16tIdeal,
    tau16tEtaNm: tau16tEta,
    fPinchMaxAt0p16Nm: fPinchMax,
    exceeds20PctHyst: hystPct > 20.0,
    withinCapEta: tau16tEta <= s4b2Cap,
    isRolling: Boolean(isRolling),
  }};
}}

function computeWearSockShunt(eMpa, frontWallMm, sideWallMm, kPadNmm) {{
  if (!Number.isFinite(eMpa) || eMpa < 0) throw new RangeError("eMpa must be >= 0");
  if (!Number.isFinite(frontWallMm) || frontWallMm < 0) throw new RangeError("frontWallMm must be >= 0");
  if (!Number.isFinite(sideWallMm) || sideWallMm < 0) throw new RangeError("sideWallMm must be >= 0");
  if (!Number.isFinite(kPadNmm) || kPadNmm <= 1.0) throw new RangeError("kPadNmm must be > 1");
  const padLen = 40.0;
  const padHeight = 13.0;
  const padSpan = 2.35; // exact C-Rev2.11 G11-FTO pad Y thickness
  const gMpa = eMpa / 2.96; // incompressible elastomer nu=0.48 -> G = E / (2*(1+0.48)) = E / 2.96
  let kShunt = 0.0;
  if (sideWallMm > 0.0 && eMpa > 0.0) {{
    // Two long side webs (2 * 40 mm * t_s) + closed distal toe web (13 mm * t_s) in shear across exact 2.35 mm pad span
    const areaShearMm2 = (2.0 * padLen + padHeight) * sideWallMm;
    kShunt = (gMpa * areaShearMm2) / padSpan;
  }}
  const shuntPct = (100.0 * kShunt) / (kPadNmm + kShunt);
  const eggErrN = 2.23 * (shuntPct / 100.0);
  const retrofitClosedGapMm = 0.60 - 2.0 * frontWallMm;
  return {{
    kShuntNmm: kShunt,
    shuntPct,
    transmissionPct: 100.0 - shuntPct,
    eggErrN,
    retrofitClosedGapMm,
    requiresSwStopOffset: retrofitClosedGapMm < 0.0,
    passes10PctFloor: shuntPct <= 10.0,
  }};
}}

// === DOM RENDERING (browser only) ===
function renderTable(tbl, headers, rows) {{
  clearNode(tbl);
  const thead = el("thead", null, [
    el("tr", null, headers.map((h) => el("th", {{ className: h.num ? "num" : "", text: h.label }})))
  ]);
  const tbody = el("tbody");
  for (const r of rows) {{
    tbody.appendChild(el("tr", null, r.map((cell, idx) => {{
      const isObj = cell && typeof cell === "object";
      const txt = isObj ? cell.text : cell;
      const cls = (headers[idx].num ? "num " : "") + (isObj && cell.cls ? cell.cls : "");
      return el("td", {{ className: cls.trim(), text: txt }});
    }})));
  }}
  tbl.appendChild(thead);
  tbl.appendChild(tbody);
}}

function renderKpis(container, items) {{
  clearNode(container);
  for (const it of items) {{
    container.appendChild(el("div", {{ className: "kpi" }}, [
      el("div", {{ className: "lbl", text: it.lbl }}),
      el("div", {{ className: "val " + (it.cls || ""), text: it.val }}),
    ]));
  }}
}}

function drawPinionCanvas(res) {{
  const cv = document.getElementById("cvPinion");
  if (!cv || !cv.getContext) return;
  const ctx = cv.getContext("2d");
  const W = cv.width, H = cv.height;
  ctx.clearRect(0, 0, W, H);
  const cx = W * 0.65, cy = H * 0.52;
  const scale = 10.0; // 10 px / mm

  // Outer pitch circle
  ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 1.5; ctx.setLineDash([5, 4]);
  ctx.beginPath(); ctx.arc(cx, cy, res.rPitchMm * scale, 0, Math.PI * 2); ctx.stroke();
  ctx.setLineDash([]);

  // Tooth root solid ring
  ctx.fillStyle = res.breakthrough ? "rgba(248,113,113,0.22)" : (res.viable ? "rgba(52,211,153,0.18)" : "rgba(251,191,36,0.20)");
  ctx.strokeStyle = res.breakthrough ? "#f87171" : (res.viable ? "#34d399" : "#fbbf24");
  ctx.lineWidth = 2.2;
  ctx.beginPath(); ctx.arc(cx, cy, res.rRootMm * scale, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

  // Shaft bore
  const sel = document.getElementById("selShaft").value;
  const rShaft = sel === "d10_key" ? 5.0 : 6.0;
  ctx.fillStyle = "#0b1017"; ctx.strokeStyle = "#94a3b8"; ctx.lineWidth = 1.8;
  ctx.beginPath(); ctx.arc(cx, cy, rShaft * scale, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

  // Keyway notch if keyed
  if (sel === "d12_key" || sel === "d10_key") {{
    const kwW = (sel === "d12_key" ? 4.0 : 3.0) * scale;
    const topY = cy - res.rCutMm * scale;
    const kwH = (res.rCutMm - rShaft + 1.0) * scale;
    ctx.fillStyle = res.breakthrough ? "rgba(248,113,113,0.8)" : "rgba(251,191,36,0.65)";
    ctx.fillRect(cx - kwW / 2, topY, kwW, kwH);
    ctx.strokeStyle = "#f8fafc"; ctx.lineWidth = 1.2;
    ctx.strokeRect(cx - kwW / 2, topY, kwW, kwH);
  }}

  // Legend text
  ctx.fillStyle = "#e6edf5"; ctx.font = "12px monospace";
  ctx.fillText(res.zTeeth + "T 3MGT", 14, 22);
  ctx.fillStyle = "#38bdf8"; ctx.fillText("R_pitch = " + res.rPitchMm.toFixed(2) + " mm", 14, 40);
  ctx.fillStyle = res.viable ? "#34d399" : (res.breakthrough ? "#f87171" : "#fbbf24");
  ctx.fillText("R_root  = " + res.rRootMm.toFixed(2) + " mm", 14, 58);
  ctx.fillText("R_cut   = " + res.rCutMm.toFixed(2) + " mm", 14, 76);
  ctx.fillText("Wall    = " + (res.wallMm >= 0 ? "+" : "") + res.wallMm.toFixed(2) + " mm", 14, 94);
  ctx.fillText(res.breakthrough ? "FAIL: CUTS TOOTH ROOTS" : (res.viable ? "PASS: VIABLE WALL" : "WARN: THIN LIGAMENT"), 14, 114);
}}

function drawZvdCanvas(curK, curTwistDeg) {{
  const cv = document.getElementById("cvZvd");
  if (!cv || !cv.getContext) return;
  const ctx = cv.getContext("2d");
  const W = cv.width, H = cv.height;
  ctx.clearRect(0, 0, W, H);
  const padL = 52, padR = 18, padT = 24, padB = 38;
  const pw = W - padL - padR, ph = H - padT - padB;
  const sweep = DATA.zvd.j3_stiffness_sweep;
  const kMin = 60, kMax = 320, yMax = 3.2;

  const tx = (k) => padL + ((k - kMin) / (kMax - kMin)) * pw;
  const ty = (y) => padT + ph - (Math.min(yMax, Math.max(0, y)) / yMax) * ph;

  // Grid & axes
  ctx.strokeStyle = "#243044"; ctx.lineWidth = 1;
  for (let y = 0; y <= 3.0; y += 0.5) {{
    ctx.beginPath(); ctx.moveTo(padL, ty(y)); ctx.lineTo(W - padR, ty(y)); ctx.stroke();
    ctx.fillStyle = "#93a4ba"; ctx.font = "11px monospace";
    ctx.fillText(y.toFixed(1) + "°", 8, ty(y) + 4);
  }}
  for (let k = 80; k <= 320; k += 40) {{
    ctx.beginPath(); ctx.moveTo(tx(k), padT); ctx.lineTo(tx(k), padT + ph); ctx.stroke();
    ctx.fillStyle = "#93a4ba"; ctx.font = "11px monospace";
    ctx.fillText(String(k), tx(k) - 10, H - 14);
  }}

  // 2.5 deg STO threshold line & 1.80 deg static floor line
  ctx.strokeStyle = "#f87171"; ctx.lineWidth = 1.6; ctx.setLineDash([6, 4]);
  ctx.beginPath(); ctx.moveTo(padL, ty(2.5)); ctx.lineTo(W - padR, ty(2.5)); ctx.stroke();
  ctx.fillStyle = "#f87171"; ctx.fillText("2.50° Non-Bypassable STO Trip", padL + 8, ty(2.5) - 6);

  ctx.strokeStyle = "#fbbf24"; ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.moveTo(padL, ty(1.8)); ctx.lineTo(W - padR, ty(1.8)); ctx.stroke();
  ctx.fillStyle = "#fbbf24"; ctx.fillText("1.80° Static Max (0.70° Margin)", padL + 8, ty(1.8) - 6);
  ctx.setLineDash([]);

  // Embedded sweep peak twist curve
  ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 2.4;
  ctx.beginPath();
  sweep.forEach((pt, idx) => {{
    const x = tx(pt.k_theta_actual_nm_rad);
    const y = ty(pt.zvd_amt21_peak_twist_deg);
    if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }});
  ctx.stroke();

  // Live operating dot
  const dx = tx(curK), dy = ty(curTwistDeg);
  ctx.fillStyle = curTwistDeg <= 1.8 ? "#34d399" : (curTwistDeg < 2.5 ? "#fbbf24" : "#f87171");
  ctx.beginPath(); ctx.arc(dx, dy, 6, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = "#e6edf5"; ctx.font = "11px monospace";
  ctx.fillText("Live (" + curK + " N*m/rad, " + curTwistDeg.toFixed(2) + "°)", Math.min(dx + 10, W - 185), Math.max(dy - 8, 20));
  ctx.fillStyle = "#93a4ba"; ctx.fillText("Elbow Stiffness K_theta (N*m/rad)", padL + pw * 0.30, H - 2);
}}

function initApp() {{
  // Header badges
  const hb = document.getElementById("hdrBadges");
  [
    ["SIM_SCREENING_ONLY", "warn"],
    ["G2-G15 OPEN", "warn"],
    ["stage2_full_metal_ready = false", "warn"],
    ["mjEQ_WELD = 0", "ok"],
    ["Frozen CAD Churn: 0 lines", "ok"],
    ["Primary Stage-2B: A01-20T (20T/54T, 384-3MGT-09)", "ok"],
  ].forEach(([txt, cls]) => hb.appendChild(el("span", {{ className: "badge " + cls, text: txt }})));

  // Tabs
  const btns = Array.from(document.querySelectorAll("#tabNav button"));
  const secs = Array.from(document.querySelectorAll("main section.tab"));
  btns.forEach((b) => b.addEventListener("click", () => {{
    btns.forEach((x) => x.classList.remove("active"));
    secs.forEach((s) => s.classList.remove("active"));
    b.classList.add("active");
    document.getElementById(b.getAttribute("data-tab")).classList.add("active");
  }}));

  // Tab 1 table
  document.getElementById("a01RecNote").textContent = DATA.plg52_variants.recommendation;
  document.getElementById("shaftSymNote").textContent = DATA.plg52_variants.j2_j3_shaft_symmetry_note;
  const r211 = DATA.rev211_anchor;
  const rawP = DATA.a01_raw.phys;
  const v20 = DATA.plg52_variants.A01_20T;
  const v22 = DATA.plg52_variants.A01_22T;
  renderTable(document.getElementById("tblCandidates"), [
    {{ label: "Candidate" }}, {{ label: "L1/L2 & c" }}, {{ label: "J3 Base Belt" }},
    {{ label: "J2 / J3 Hot %", num: true }}, {{ label: "SWB-01 J2/J3", num: true }},
    {{ label: "Min / J3b FoS", num: true }}, {{ label: "Dome I^2R", num: true }},
    {{ label: "H3 Unred", num: true }}, {{ label: "Unchanged", num: true }}, {{ label: "PLG52 Shaft Status" }}
  ], [
    ["C-Rev2.11 (Frozen PR #7)", "161.3/182, 24/44", "360-3MGT-09 (20/40)", r211.j2_hot_pct + "% / " + r211.j3_hot_pct + "%", r211.swb01_j2_j3_fos[0] + "x / " + r211.swb01_j2_j3_fos[1] + "x", r211.min_belt_fos + "x / 2.13x", r211.dome_heat_w + " W", r211.h3_unred_n + " N", "99/99 baseline", {{ text: "20T (Ø10 key / Ø12 D-flat)", cls: "ok-txt" }}],
    ["A01 Raw (18T/48T)", "143/198, 28/40", "372-3MGT-09 (18/48)", rawP.j2_hot_utilization_pct + "% / " + rawP.j3_hot_utilization_pct + "%", rawP.swb01_j2_fos + "x / " + rawP.swb01_j3_fos + "x", rawP.belt_working_fos.min_belt_fos + "x / " + rawP.belt_working_fos.j3_base_9mm_fos + "x", rawP.dome_heat_i2r_screening_w + " W", rawP.h3_nonsingular_unreduced_0p40mps_n + " N", "75/99 (75.8%)", {{ text: "BLOCKED (-0.81 mm Ø12 key cut)", cls: "bad-txt" }}],
    ["A01-20T (PROMOTED)", "143/198, 28/40", v20.stock_base_belt + " (20/54)", v20.live_mujoco_physics.j2_hot_utilization_pct + "% / " + v20.live_mujoco_physics.j3_hot_utilization_pct + "%", v20.live_mujoco_physics.swb01_j2_fos + "x / " + v20.live_mujoco_physics.swb01_j3_fos + "x", v20.live_mujoco_physics.belt_working_fos.min_belt_fos + "x / " + v20.live_mujoco_physics.belt_working_fos.j3_base_9mm_fos + "x", v20.live_mujoco_physics.dome_heat_i2r_screening_w + " W", v20.live_mujoco_physics.h3_nonsingular_unreduced_0p40mps_n + " N", "76/99 (76.8%)", {{ text: "PASS (reuses J2 20T SKU; +1.55/+1.95 mm)", cls: "ok-txt" }}],
    ["A01-22T (Ø12 Key Backup)", "143/198, 28/40", v22.stock_base_belt + " (22/58)", v22.live_mujoco_physics.j2_hot_utilization_pct + "% / " + v22.live_mujoco_physics.j3_hot_utilization_pct + "%", v22.live_mujoco_physics.swb01_j2_fos + "x / " + v22.live_mujoco_physics.swb01_j3_fos + "x", v22.live_mujoco_physics.belt_working_fos.min_belt_fos + "x / " + v22.live_mujoco_physics.belt_working_fos.j3_base_9mm_fos + "x", v22.live_mujoco_physics.dome_heat_i2r_screening_w + " W", v22.live_mujoco_physics.h3_nonsingular_unreduced_0p40mps_n + " N", "75/99 (75.8%)", {{ text: "PASS (+1.10 mm over Ø12 DIN 6885 key)", cls: "ok-txt" }}],
  ]);

  function updatePinion() {{
    const z = Number(document.getElementById("slPinZ").value);
    const mode = document.getElementById("selShaft").value;
    document.getElementById("valPinZ").textContent = z + "T";
    document.getElementById("valShaft").textContent = mode;
    const r = computePlg52PinionWalls(z, mode);
    renderKpis(document.getElementById("kpiPinion"), [
      {{ lbl: "Pitch / Root Dia", val: (2 * r.rPitchMm).toFixed(2) + " / " + (2 * r.rRootMm).toFixed(2) + " mm" }},
      {{ lbl: "Radial Ligament", val: (r.wallMm >= 0 ? "+" : "") + r.wallMm.toFixed(2) + " mm", cls: r.viable ? "ok-txt" : (r.breakthrough ? "bad-txt" : "warn-txt") }},
      {{ lbl: "Shaft Gate", val: r.breakthrough ? "BLOCKED" : (r.viable ? "PASS" : "MARGINAL"), cls: r.viable ? "ok-txt" : (r.breakthrough ? "bad-txt" : "warn-txt") }},
    ]);
    drawPinionCanvas(r);
  }}
  document.getElementById("slPinZ").addEventListener("input", updatePinion);
  document.getElementById("selShaft").addEventListener("change", updatePinion);
  updatePinion();

  // Tab 2 ZVD
  const j3LinkI = DATA.zvd.physics_anchors.mujoco_link_inertias_kgm2.J3_elbow.outstretched_500g;
  function updateZvd() {{
    const v = document.getElementById("selZvdVar").value;
    const k = Number(document.getElementById("slKth").value);
    const tau = Number(document.getElementById("slTau3").value);
    const zeta = Number(document.getElementById("slZeta").value);
    document.getElementById("valZvdVar").textContent = v;
    document.getElementById("valKth").textContent = k + " N*m/rad";
    document.getElementById("valTau3").textContent = tau.toFixed(3) + " N*m";
    document.getElementById("valZeta").textContent = zeta.toFixed(2);
    const r = computeZvdStoMetrics(k, tau, j3LinkI, zeta);
    renderKpis(document.getElementById("kpiZvd"), [
      {{ lbl: v === "a01_20t" ? "fn / ZVD (C-Rev2.11 I_L)" : "fn / ZVD Dur", val: r.fnHz.toFixed(2) + " Hz / " + r.zvdDurMs.toFixed(0) + " ms" }},
      {{ lbl: "Static Twist", val: r.staticTwistDeg.toFixed(2) + "°", cls: r.passesStoFloor ? "ok-txt" : (r.staticTwistDeg < 2.5 ? "warn-txt" : "bad-txt") }},
      {{ lbl: "Margin < 2.5° STO", val: (r.stoMarginDeg >= 0 ? "+" : "") + r.stoMarginDeg.toFixed(2) + "°", cls: r.passesStoFloor ? "ok-txt" : "bad-txt" }},
      {{ lbl: "G2/G3 K_theta Floor", val: ">= " + r.kFloorNmRad.toFixed(1) + " N*m/rad" }},
    ]);
    drawZvdCanvas(k, r.staticTwistDeg);
  }}
  document.getElementById("selZvdVar").addEventListener("change", () => {{
    const v = document.getElementById("selZvdVar").value;
    document.getElementById("slTau3").value = v === "rev211" ? "2.954" : "3.216";
    updateZvd();
  }});
  ["slKth", "slTau3", "slZeta"].forEach((id) => document.getElementById(id).addEventListener("input", updateZvd));
  updateZvd();

  const bRows = Object.entries(DATA.zvd.core_benchmarks).map(([k, b]) => [
    k, b.axis + " / " + b.payload_g + " g", b.mode,
    b.steady_state_tcp_err_mm.toFixed(3) + " mm",
    b.residual_vib_tcp_pk2pk_mm.toFixed(3) + " mm",
    b.peak_torque_nm.toFixed(3) + " / " + b.torque_cap_nm + " N*m",
    {{ text: b.torque_saturated ? "SAT" : "OK", cls: b.torque_saturated ? "bad-txt" : "ok-txt" }}
  ]);
  renderTable(document.getElementById("tblZvdBench"), [
    {{ label: "Benchmark" }}, {{ label: "Axis / Load" }}, {{ label: "Controller" }},
    {{ label: "SS Droop", num: true }}, {{ label: "Resid Vib", num: true }},
    {{ label: "Peak Torque", num: true }}, {{ label: "Cap" }}
  ], bRows);

  // Tab 3 J6 Guide & Wear-Sock
  const guidePresets = {{
    delrin_ctr: [0.08, 49.0, 50.0, 0.0, 0.88, false],
    pom_worn_tip: [0.25, 49.0, 70.0, 0.0, 0.88, false],
    mgn5h_tip: [0.004, 13.5, 70.0, 0.50, 0.88, true],
    mgn7h_tip: [0.004, 21.8, 70.0, 0.50, 0.88, true],
  }};
  function updateGuide() {{
    const p = document.getElementById("selGuidePreset").value;
    const isRoll = p === "mgn5h_tip" || p === "mgn7h_tip";
    const mu = Number(document.getElementById("slMu").value);
    const lBrg = Number(document.getElementById("slLbrg").value);
    const lArm = Number(document.getElementById("slLarm").value);
    const seal = Number(document.getElementById("slSeal").value);
    const eta = Number(document.getElementById("slEta").value);
    document.getElementById("valGuidePreset").textContent = isRoll ? "rolling" : "sliding";
    document.getElementById("valMu").textContent = mu.toFixed(3);
    document.getElementById("valLbrg").textContent = lBrg.toFixed(1) + " mm";
    document.getElementById("valLarm").textContent = lArm.toFixed(1) + " mm";
    document.getElementById("valSeal").textContent = seal.toFixed(2) + " N";
    document.getElementById("valEta").textContent = eta.toFixed(2);
    try {{
      const r = computeJ6GuideMechanics(mu, lBrg, lArm, seal, eta, isRoll);
      renderKpis(document.getElementById("kpiGuide"), [
        {{ lbl: "Hysteresis Loss", val: r.hystPct.toFixed(1) + "%", cls: r.exceeds20PctHyst ? "bad-txt" : "ok-txt" }},
        {{ lbl: "16T Input @ 10.7 N", val: r.tau16tEtaNm.toFixed(4) + " N*m", cls: r.withinCapEta ? "ok-txt" : "warn-txt" }},
        {{ lbl: "Max Pinch @ 0.16 N*m", val: r.fPinchMaxAt0p16Nm.toFixed(2) + " N/jaw", cls: r.fPinchMaxAt0p16Nm >= 8.0 ? "ok-txt" : "warn-txt" }},
        {{ lbl: "Drag per Jaw", val: r.fDragN.toFixed(2) + " N" }},
      ]);
    }} catch (err) {{
      renderKpis(document.getElementById("kpiGuide"), [{{ lbl: "Regime", val: "JAM / LOCKED", cls: "bad-txt" }}]);
    }}
  }}
  document.getElementById("selGuidePreset").addEventListener("change", () => {{
    const vals = guidePresets[document.getElementById("selGuidePreset").value];
    document.getElementById("slMu").value = vals[0];
    document.getElementById("slLbrg").value = vals[1];
    document.getElementById("slLarm").value = vals[2];
    document.getElementById("slSeal").value = vals[3];
    document.getElementById("slEta").value = vals[4];
    updateGuide();
  }});
  ["slMu", "slLbrg", "slLarm", "slSeal", "slEta"].forEach((id) => document.getElementById(id).addEventListener("input", updateGuide));
  updateGuide();

  const sockPresets = {{
    w1: [2.2, 0.40, 0.50, 150],
    w2: [3.0, 0.35, 0.00, 150],
    w3: [60.0, 1.00, 1.20, 150],
  }};
  function updateSock() {{
    const e = Number(document.getElementById("slE").value);
    const tf = Number(document.getElementById("slTf").value);
    const ts = Number(document.getElementById("slTs").value);
    const kpad = Number(document.getElementById("slKpad").value);
    document.getElementById("valSockPreset").textContent = document.getElementById("selSockPreset").value.toUpperCase();
    document.getElementById("valE").textContent = e.toFixed(1) + " MPa";
    document.getElementById("valTf").textContent = tf.toFixed(2) + " mm";
    document.getElementById("valTs").textContent = ts.toFixed(2) + " mm";
    document.getElementById("valKpad").textContent = kpad + " N/mm";
    const r = computeWearSockShunt(e, tf, ts, kpad);
    renderKpis(document.getElementById("kpiSock"), [
      {{ lbl: "Load Shunt (<=10%)", val: r.shuntPct.toFixed(2) + "%", cls: r.passes10PctFloor ? "ok-txt" : "bad-txt" }},
      {{ lbl: "2.23 N Egg Error", val: r.eggErrN.toFixed(3) + " N" }},
      {{ lbl: "Retrofit Closed Gap", val: (r.retrofitClosedGapMm >= 0 ? "+" : "") + r.retrofitClosedGapMm.toFixed(2) + " mm", cls: r.requiresSwStopOffset ? "warn-txt" : "ok-txt" }},
      {{ lbl: "SW Stop Offset?", val: r.requiresSwStopOffset ? "REQUIRED" : "NONE", cls: r.requiresSwStopOffset ? "warn-txt" : "ok-txt" }},
    ]);
  }}
  document.getElementById("selSockPreset").addEventListener("change", () => {{
    const vals = sockPresets[document.getElementById("selSockPreset").value];
    document.getElementById("slE").value = vals[0];
    document.getElementById("slTf").value = vals[1];
    document.getElementById("slTs").value = vals[2];
    document.getElementById("slKpad").value = vals[3];
    updateSock();
  }});
  ["slE", "slTf", "slTs", "slKpad"].forEach((id) => document.getElementById(id).addEventListener("input", updateSock));
  updateSock();

  const j6Rows = Object.entries(DATA.j6.guide_mechanics).map(([k, g]) => [
    k, g.mu.toFixed(3), g.l_bearing_mm.toFixed(1) + " / " + g.l_arm_mm.toFixed(1) + " mm",
    g.force_loss_hysteresis_pct.toFixed(1) + "%",
    g.tau_16t_input_eta88_nm.toFixed(4) + " N*m",
    g.max_pinch_at_0p16nm_eta88_n.toFixed(2) + " N/jaw",
    {{ text: g.exceeds_20pct_hysteresis_g13_trigger ? "ESCALATE" : "OK", cls: g.exceeds_20pct_hysteresis_g13_trigger ? "bad-txt" : "ok-txt" }}
  ]);
  renderTable(document.getElementById("tblJ6Summary"), [
    {{ label: "Regime" }}, {{ label: "mu", num: true }}, {{ label: "L_brg / L_arm", num: true }},
    {{ label: "Hysteresis", num: true }}, {{ label: "16T Input (eta=0.88)", num: true }},
    {{ label: "Max Pinch @ 0.16 N*m", num: true }}, {{ label: "G13 Trigger" }}
  ], j6Rows);

  const sockRows = DATA.j6.wear_sock_options.map((opt) => [
    opt.option_id,
    opt.youngs_modulus_mpa.toFixed(1) + " MPa",
    opt.front_wall_mm.toFixed(2) + " / " + opt.side_wall_mm.toFixed(2) + " mm",
    opt.force_shunt_attenuation_pct.toFixed(2) + "%",
    opt.uncompensated_egg_2p23n_err_n.toFixed(3) + " N",
    (opt.retrofit_closed_gap_raw_mm >= 0 ? "+" : "") + opt.retrofit_closed_gap_raw_mm.toFixed(2) + " mm",
    opt.est_swap_time_pair_s.toFixed(0) + " s",
    {{ text: opt.overall_recommended ? "RECOMMENDED" : "FALSIFIED", cls: opt.overall_recommended ? "ok-txt" : "bad-txt" }}
  ]);
  renderTable(document.getElementById("tblSockSummary"), [
    {{ label: "Wear-Skin Option" }}, {{ label: "E (MPa)", num: true }}, {{ label: "t_f / t_s", num: true }},
    {{ label: "Load Shunt", num: true }}, {{ label: "Egg Err", num: true }},
    {{ label: "Retrofit Gap", num: true }}, {{ label: "Swap", num: true }}, {{ label: "Verdict" }}
  ], sockRows);

  // Tab 4 Tactile & Checklist
  const t9 = DATA.tactile.tasks.find((t) => t.task === "task_9_perturbed_miss_and_recover");
  const t10 = DATA.tactile.tasks.find((t) => t.task === "task_10_vision_touch_bolt_driving");
  document.getElementById("tacNote").textContent =
    DATA.tactile.engine + " | " + DATA.tactile.passed + "/" + DATA.tactile.total + " PASS | mjEQ_WELD = 0 | Saucer hits = 0 | " + t10.cycle_coupling_and_cam_over_note;
  renderTable(document.getElementById("tblTactile"), [
    {{ label: "Task" }}, {{ label: "Key Metrics (SIM_SCREENING_ONLY)" }}, {{ label: "Welds", num: true }}, {{ label: "Verdict" }}
  ], [
    ["Task 9: Perturbed Miss-and-Recover", "Stale 30.5 mm offset -> empty-jaw miss detected (0.0/0.0 N @ 4.6 mm) -> re-observed -> " + t9.attempt2_pad_forces_n[0].toFixed(2) + "/" + t9.attempt2_pad_forces_n[1].toFixed(2) + " N grasp -> lift " + t9.peak_lift_z_mm.toFixed(1) + " mm -> place err " + t9.final_xy_err_mm.toFixed(2) + " mm (R_zz=" + t9.upright_rzz.toFixed(4) + ")", String(t9.mjEQ_WELD_active), {{ text: t9.passed ? "PASS" : "FAIL", cls: t9.passed ? "ok-txt" : "bad-txt" }}],
    ["Task 10: Vision+Touch Multi-Turn Hex Bolt", "18.0 mm hex on M14x2.0 screw joint (0.045 N*m / 0.025 N*m*s/rad) -> 3/3 tactile 180° J5 cycles -> " + t10.cumulative_rotation_deg.toFixed(1) + "° & " + t10.cumulative_thread_advance_mm.toFixed(3) + " mm net advance (kinematic " + t10.kinematic_expected_advance_mm.toFixed(3) + " mm; sag baseline " + t10.post_settle_gravity_sag_baseline_mm.toFixed(4) + " mm)", String(t10.mjEQ_WELD_active), {{ text: t10.passed ? "PASS" : "FAIL", cls: t10.passed ? "ok-txt" : "bad-txt" }}],
  ]);
  renderTable(document.getElementById("tblBoltCycles"), [
    {{ label: "Cycle", num: true }}, {{ label: "Pad R/L (N)", num: true }}, {{ label: "J5 Delta", num: true }},
    {{ label: "Bolt Delta", num: true }}, {{ label: "Cum Angle", num: true }}, {{ label: "Net Advance", num: true }}, {{ label: "Peak J5", num: true }}
  ], t10.ratchet_cycles.map((c) => [
    String(c.cycle),
    c.pad_forces_n[0].toFixed(2) + " / " + c.pad_forces_n[1].toFixed(2),
    c.j5_delta_deg.toFixed(2) + "°",
    c.delta_rot_deg.toFixed(2) + "°",
    c.cum_rot_deg.toFixed(2) + "°",
    c.cum_net_thread_advance_mm.toFixed(3) + " mm",
    c.cycle_peak_j5_nm.toFixed(3) + " N*m",
  ]));

  let state = safeLoadStorageObj((() => {{ try {{ return window.localStorage.getItem(STORAGE_KEY); }} catch (_e) {{ return ""; }} }})());
  function saveState() {{
    try {{ window.localStorage.setItem(STORAGE_KEY, JSON.stringify(state)); }} catch (_e) {{}}
  }}
  function renderChecklist() {{
    const box = document.getElementById("chkList");
    clearNode(box);
    let done = 0;
    for (const item of DATA.checklist) {{
      const checked = Boolean(state[item.id]);
      if (checked) done += 1;
      const cb = el("input", {{ type: "checkbox" }});
      cb.checked = checked;
      cb.addEventListener("change", () => {{ state[item.id] = cb.checked; saveState(); renderChecklist(); }});
      box.appendChild(el("div", {{ className: "chk-row" }}, [
        cb,
        el("span", {{ text: item.id, style: "font-family:var(--mono);color:var(--accent);" }}),
        el("span", {{ text: item.area, style: "font-weight:600;" }}),
        el("span", {{ text: item.item }}),
      ]));
    }}
    document.getElementById("chkCount").textContent = done + " / " + DATA.checklist.length + " Gates Checked";
  }}
  renderChecklist();

  function downloadFile(name, mime, text) {{
    const blob = new Blob([text], {{ type: mime }});
    const url = URL.createObjectURL(blob);
    const a = el("a", {{ href: url, download: name }});
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }}
  document.getElementById("btnExpCsv").addEventListener("click", () => {{
    const hdr = ["id", "area", "checked", "item"].map(csvCell).join(",");
    const rows = DATA.checklist.map((it) => [it.id, it.area, Boolean(state[it.id]), it.item].map(csvCell).join(","));
    downloadFile("tx101_stage2b_gate_checklist.csv", "text/csv;charset=utf-8", [hdr, ...rows].join("\\n") + "\\n");
  }});
  document.getElementById("btnExpJson").addEventListener("click", () => {{
    const payload = {{
      schema: "tx101_stage2b_gate_checklist_v1",
      status: DATA.meta.status,
      open_gates: DATA.meta.open_gates,
      checked: DATA.checklist.map((it) => ({{ id: it.id, area: it.area, checked: Boolean(state[it.id]) }})),
    }};
    downloadFile("tx101_stage2b_gate_checklist.json", "application/json;charset=utf-8", JSON.stringify(payload, null, 2) + "\\n");
  }});
  document.getElementById("btnResetChk").addEventListener("click", () => {{
    state = Object.create(null);
    saveState();
    renderChecklist();
  }});
}}

if (typeof document !== "undefined" && document.addEventListener) {{
  document.addEventListener("DOMContentLoaded", initApp);
}}
if (typeof module !== "undefined" && module.exports) {{
  module.exports = {{
    DATA,
    initApp,
    safeLoadStorageObj,
    csvCell,
    computePlg52PinionWalls,
    computeZvdStoMetrics,
    computeJ6GuideMechanics,
    computeWearSockShunt,
  }};
}}
</script>
</body>
</html>
"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--check", action="store_true", help="Verify committed HTML matches generator bit-for-bit")
    args = ap.parse_args()

    html = build_stage2b_explorer_html()
    if args.check:
        if not OUT_HTML.exists() or OUT_HTML.read_text(encoding="utf-8") != html:
            raise SystemExit("DRIFT: tools/rev211-stage2b-explorer/index.html does not match generator")
        print("OK: tools/rev211-stage2b-explorer/index.html matches generator bit-for-bit")
        return 0

    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    OUT_HTML.write_text(html, encoding="utf-8")
    print(f"OK: Wrote {OUT_HTML} ({len(html.encode('utf-8'))} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
