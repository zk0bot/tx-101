#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Generate the offline, zero-CDN Stage-2 Concept C-Rev2.11 Pre-G6 Machinist Sign-Off & Harness Pinout Inspector.

Reads primary JSON SSOTs directly from docs/:
  - docs/concept_c_rev211_pre_g6_cad_verification.json (8/8 live OCCT invariants, R3 PASS)
  - docs/concept_c_rev211_harness_and_umbilical_spec.json (7/7 corridor fill, 65 C V-drop & RS-485 invariants)
  - docs/concept_c_rev211_rfq_pack.json (6 Pre-G6 critical shop parts + CMM checkpoints)

Emits:
  - tools/rev211-g6-harness-inspector/index.html (100% self-contained single-file HTML5, zero external URLs/CDNs, zero innerHTML)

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

PRE_G6_JSON = REPO_ROOT / "docs" / "concept_c_rev211_pre_g6_cad_verification.json"
HARNESS_JSON = REPO_ROOT / "docs" / "concept_c_rev211_harness_and_umbilical_spec.json"
RFQ_JSON = REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.json"
OUT_HTML = REPO_ROOT / "tools" / "rev211-g6-harness-inspector" / "index.html"

PRE_G6_PART_IDS: tuple[str, ...] = (
    "wrist.wrist_flange",
    "wrist.j6_gear_base",
    "wrist.grip_body_rear",
    "upper.j3_elbow_belt_guard",
    "fore.f_shell_hi",
    "fore.f_shell_lo",
)

SIGN_OFF_CHECKLIST: list[dict[str, str]] = [
    {"id": "G6-01", "rev": "S4B_1", "part": "wrist.wrist_flange", "check": "Mill 2x Ø11.50 +/-0.10 x 1.25 +/-0.05 mm counterbores on +X face at Z=0.0 (closed) & Z=13.6 mm (clean deburred open-rim C-relief); verify >= 3.15 mm solid web."},
    {"id": "G6-02", "rev": "S4B_1", "part": "wrist.j6_* shafts", "check": "Extend 3x keyed Ø4 mm js6 J6 shafts to X=63.00 mm (97.5% F684ZZ engagement, +0.35 mm clear of counterbore floor) and kit 6x Ø4xØ5.5x0.30 mm inner-race thrust washers (no -X E-clip inside 0.25 mm gap)."},
    {"id": "G6-03", "rev": "S4B_2", "part": "wrist.grip_body_rear", "check": "Mill 2x blind stepped Ø6.985 +/-0.010 x 2.50 +0.05/-0.00 mm light Delrin/POM press-fit pockets at Z=0.0 & Z=13.6 mm for catalog shielded MR74ZZ (0.70 / 1.00 mm integral +X POM shoulders)."},
    {"id": "G6-04", "rev": "S4B_2", "part": "wrist.grip_body_rear", "check": "Mill stepped Ø9.000 +0.015/-0.000 mm (H7) bore from +X face at Z=28.0 mm with 0.50 mm integral -X POM step (Ø5.20 mm clearance bore) for +X-flanged F684ZZ (2.77x static FoS vs 81.22 N cantilevered bevel load)."},
    {"id": "G6-05", "rev": "S4B_2", "part": "wrist.j6_transfer_gear", "check": "Extend j6_transfer_gear Ø4 mm shaft +X end to X=75.70 mm inside blind Ø5.20 mm bore (X=75.80 mm -> 0.50 mm blind POM wall behind bore / 0.60 mm behind shaft end)."},
    {"id": "G6-06", "rev": "S4B_2", "part": "firmware / G11", "check": "Lock hardware J6 motor torque/current limit <= 0.16 N*m (10.7 N/jaw pinch cap, 1.2 W hold foldback) so cantilevered Z=28.0 mm F684ZZ never approaches brinelling."},
    {"id": "G6-07", "rev": "S3", "part": "cad / G6 drawing", "check": "Apply exact bottom external tangent b_bot = -pi/2 - phi_bot (nominal u_idler_z = 20.93 mm, 13.34 deg wrap, 11.79T mesh on 24T) on G6 drawing release."},
    {"id": "G6-08", "rev": "S3", "part": "upper.j3_elbow_idler", "check": "Fabricate fixed-height 29.40 mm hardened steel M5 slotted bracket with 5.80 mm vertical travel (z_i = 18.60..24.40 mm, 5.00 mm top boss) & Class 10.9 M5 shoulder bolt (flush -19.20 mm face)."},
    {"id": "G6-09", "rev": "S3", "part": "upper.j3_elbow_belt_guard", "check": "Print/mold raised UL 94 V-0 PC-ABS stadium blister z_stad = 18.60..24.80 mm (z_axle_limit = 25.10 mm) & brk_cut_z >= 29.80 mm; verify >= +0.572 mm axle & >= +0.272 mm top-boss WC clearance."},
    {"id": "G6-10", "rev": "S3", "part": "fore.f_shell_hi & lo", "check": "Trim BOTH forearm clamshells symmetrically +3.5 mm (f_sh_x0: 50.5 -> 54.0 mm, preserving R_out=33.0..32.5 / R_in=30.5..30.0 & vx=96,118,140 mm vents); verify +0.7563 mm 3D clear at q3=-115 deg & 100% f_cross_tie coverage."},
    {"id": "G6-11", "rev": "HARNESS", "part": "umbilical corridors", "check": "Route twisted PWM pairs (J2-J6) opposite shielded RS-485 & G11-FTO cables through Ø36.0 mm spindle (10.14% fill) & Ø16.0 mm EPDM grommet (31.75% fill); keep J1 stationary inside base_shell."},
    {"id": "G6-12", "rev": "HARNESS", "part": "EMI / shielding / G8", "check": "Terminate RS-485 & G11-FTO shields single-point at controller star GND (float distal ends), maintain >= 42 mm bend radius on Ø5.2 mm RS-485 trunk, and verify 19.0 mm axial clearance behind f_cross_tie."},
]


def _load_rfq_critical() -> dict[str, object]:
    rfq = json.loads(RFQ_JSON.read_text(encoding="utf-8"))
    by_id = {p["part_id"]: p for p in rfq["rfq_parts"]}
    parts = [by_id[pid] for pid in PRE_G6_PART_IDS]
    cmms = [c for c in rfq["cmm_first_article_checkpoints"] if c["id"] in {"CMM-03", "CMM-05", "CMM-06", "CMM-07"}]
    return {
        "schema": rfq["schema"],
        "variant": rfq["variant"],
        "live_occt_max_bbox_drift_mm": rfq["live_occt_max_bbox_drift_mm"],
        "parts": parts,
        "cmms": cmms,
    }


def _safe_json_embed(obj: object) -> str:
    return json.dumps(obj, separators=(",", ":"), ensure_ascii=False).replace("</", "<\\/")


def build_g6_harness_inspector_html() -> str:
    pre_g6 = json.loads(PRE_G6_JSON.read_text(encoding="utf-8"))
    harness = json.loads(HARNESS_JSON.read_text(encoding="utf-8"))
    rfq_crit = _load_rfq_critical()

    pre_g6_js = _safe_json_embed(pre_g6)
    harness_js = _safe_json_embed(harness)
    rfq_js = _safe_json_embed(rfq_crit)
    checklist_js = _safe_json_embed(SIGN_OFF_CHECKLIST)

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>TX-101 Stage-2 Concept C-Rev2.11 — Pre-G6 Machinist Sign-Off &amp; Harness Pinout Inspector</title>
<style>
  :root {{
    --bg: #0f131a; --panel: #171d27; --panel2: #1f2735; --border: #2c374b;
    --text: #e6ecf5; --muted: #98a6bd; --accent: #4fa3ff; --ok: #2ecc71;
    --warn: #f1c40f; --bad: #e74c3c; --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
  }}
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; background: var(--bg); color: var(--text); line-height: 1.45; }}
  header {{ background: linear-gradient(135deg, #131b26 0%, #1c283b 100%); border-bottom: 1px solid var(--border); padding: 16px 20px; }}
  h1 {{ margin: 0 0 6px; font-size: 1.25rem; }}
  .sub {{ color: var(--muted); font-size: 0.86rem; }}
  .fence {{ margin-top: 8px; padding: 8px 10px; background: #261f14; border: 1px solid #6b5324; border-radius: 6px; font-size: 0.82rem; color: #f6d58e; }}
  nav.tabs {{ display: flex; gap: 6px; flex-wrap: wrap; padding: 10px 20px; background: var(--panel); border-bottom: 1px solid var(--border); }}
  nav.tabs button {{ background: var(--panel2); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 8px 14px; cursor: pointer; font-weight: 600; font-size: 0.88rem; }}
  nav.tabs button.active {{ background: var(--accent); color: #08121e; border-color: var(--accent); }}
  main {{ max-width: 1360px; margin: 0 auto; padding: 16px 20px 40px; }}
  .tab-pane {{ display: none; }}
  .tab-pane.active {{ display: block; }}
  .kpis {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 10px; margin-bottom: 16px; }}
  .kpi {{ background: var(--panel); border: 1px solid var(--border); border-radius: 8px; padding: 12px 14px; }}
  .kpi .lbl {{ font-size: 0.76rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }}
  .kpi .val {{ font-size: 1.15rem; font-weight: 700; margin-top: 4px; font-family: var(--mono); }}
  .ok {{ color: var(--ok); }} .warn {{ color: var(--warn); }} .bad {{ color: var(--bad); }}
  .card {{ background: var(--panel); border: 1px solid var(--border); border-radius: 8px; padding: 14px 16px; margin-bottom: 16px; }}
  .card h2 {{ margin: 0 0 10px; font-size: 1.02rem; }}
  .toolbar {{ display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin-bottom: 10px; }}
  .toolbar input, .toolbar select {{ background: var(--panel2); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 6px 10px; font-size: 0.86rem; }}
  .toolbar button {{ background: var(--panel2); color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 6px 11px; cursor: pointer; font-size: 0.84rem; font-weight: 600; }}
  .toolbar button.primary {{ background: var(--accent); color: #08121e; border-color: var(--accent); }}
  table {{ width: 100%; border-collapse: collapse; font-size: 0.83rem; }}
  th, td {{ border-bottom: 1px solid var(--border); padding: 7px 8px; text-align: left; vertical-align: top; }}
  th {{ color: var(--muted); font-weight: 600; background: var(--panel2); position: sticky; top: 0; }}
  code {{ font-family: var(--mono); font-size: 0.82em; background: #10151f; padding: 1px 4px; border-radius: 4px; }}
  .pill {{ display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 0.74rem; font-weight: 700; font-family: var(--mono); }}
  .pill.ok {{ background: #143624; color: #7ef2ad; border: 1px solid #236943; }}
  .pill.warn {{ background: #362e14; color: #f6d58e; border: 1px solid #6b5324; }}
  .pill.bad {{ background: #3b1717; color: #ff9c92; border: 1px solid #7d2c2c; }}
  .pill.info {{ background: #172a42; color: #8fc7ff; border: 1px solid #2b4f7c; }}
  .canvas-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(360px, 1fr)); gap: 14px; margin-bottom: 14px; }}
  .canvas-box {{ background: #0c1017; border: 1px solid var(--border); border-radius: 8px; padding: 12px; text-align: center; }}
  .canvas-box canvas {{ max-width: 100%; height: auto; display: block; margin: 6px auto 0; }}
  .controls {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; margin-bottom: 12px; }}
  .ctrl {{ background: var(--panel2); border: 1px solid var(--border); border-radius: 6px; padding: 10px 12px; }}
  .ctrl label {{ display: flex; justify-content: space-between; font-size: 0.82rem; color: var(--muted); margin-bottom: 4px; }}
  .ctrl input[type=range], .ctrl select {{ width: 100%; }}
  ul.rules {{ margin: 6px 0 0; padding-left: 18px; font-size: 0.85rem; }}
  ul.rules li {{ margin-bottom: 5px; }}
  .note {{ font-size: 0.8rem; color: var(--muted); }}
</style>
</head>
<body>
<header>
  <h1>TX-101 Stage-2 Concept C-Rev2.11 — Pre-G6 Machinist Sign-Off &amp; Umbilical Harness Pinout Inspector</h1>
  <div class="sub">100% offline zero-CDN engineering workbook anchored to <code>concept_c_rev211_pre_g6_cad_verification.json</code> (8/8 live OCCT invariants, R3 PASS), <code>concept_c_rev211_rfq_pack.json</code> &amp; <code>concept_c_rev211_harness_and_umbilical_spec.json</code> (7/7 invariants).</div>
  <div class="fence"><strong>HONESTY FENCE:</strong> <code>SIM_SCREENING_ONLY</code> &middot; Physical Bench Gates <code>G2-G15 OPEN</code> &middot; <code>stage2_full_metal_ready = false</code> &middot; Stage-1 Bench Order on Founder <code>HOLD</code> (zero spend) &middot; Frozen Round-11 R2 CAD (<code>dome_study.py</code>) untouched &middot; Zero fabricated quotes.</div>
</header>

<nav class="tabs" id="tabBar">
  <button class="active" data-tab="tab1">1. Pre-G6 Machinist Sign-Off (S4B_1 / S4B_2 / S3)</button>
  <button data-tab="tab2">2. Umbilical Corridors &amp; 11-Circuit Pinout</button>
  <button data-tab="tab3">3. Live 24 V Copper Drop &amp; RS-485 Bus Explorer</button>
</nav>

<main>
  <!-- TAB 1: PRE-G6 MACHINIST SIGN-OFF -->
  <section id="tab1" class="tab-pane active">
    <div class="kpis" id="preG6Kpis"></div>

    <div class="card">
      <h2>Pre-G6 Live OCCT B-Rep Proof — S4B_1 &amp; S4B_2 Flush-Bolted J6 Gearbox (Hybrid 4&times; F684ZZ + 2&times; MR74ZZ)</h2>
      <div class="note" id="s4bStaticsSummary"></div>
      <div style="overflow-x:auto;margin-top:8px;">
        <table id="tblShafts"></table>
      </div>
    </div>

    <div class="card">
      <h2>Pre-G6 Live OCCT B-Rep Proof — S3 426-3MGT-15 Guard, Fixed 29.40 mm Bracket &amp; Symmetric f_shell_hi/lo Trim (50.5 &rarr; 54.0 mm)</h2>
      <div class="note" id="s3RomSummary"></div>
      <div style="overflow-x:auto;margin-top:8px;">
        <table id="tblS3"></table>
      </div>
    </div>

    <div class="card">
      <h2>Critical Pre-G6 First-Article RFQ Callouts (6 Modified Parts &amp; 4 Key CMM Checkpoints)</h2>
      <div style="overflow-x:auto;">
        <table id="tblRfqCrit"></table>
      </div>
      <h3 style="margin:14px 0 8px;font-size:0.94rem;color:var(--muted);">4 Key Pre-G6 First-Article CMM Checkpoints (CMM-03 / CMM-05 / CMM-06 / CMM-07)</h3>
      <div style="overflow-x:auto;">
        <table id="tblCmmCrit"></table>
      </div>
    </div>

    <div class="card">
      <h2>12-Item Pre-Cutting Machinist &amp; Harness Sign-Off Checklist (localStorage Persisted)</h2>
      <div class="toolbar">
        <span class="pill info" id="chkProgress">0 / 12 checked</span>
        <select id="chkFilter">
          <option value="ALL">All Categories (12)</option>
          <option value="S4B_1">S4B_1 (wrist_flange)</option>
          <option value="S4B_2">S4B_2 (grip_body_rear)</option>
          <option value="S3">S3 (elbow belt/guard/shells)</option>
          <option value="HARNESS">HARNESS (corridors &amp; EMI)</option>
        </select>
        <button class="primary" id="btnExportChkJson">Download Sign-Off JSON</button>
        <button id="btnExportChkCsv">Export Sign-Off CSV</button>
        <button id="btnResetChk">Reset Checklist</button>
        <span class="note" id="chkMsg"></span>
      </div>
      <div style="overflow-x:auto;">
        <table id="tblChecklist"></table>
      </div>
    </div>
  </section>

  <!-- TAB 2: UMBILICAL CORRIDORS & PINOUT -->
  <section id="tab2" class="tab-pane">
    <div class="kpis" id="harnessKpis"></div>

    <div class="canvas-grid">
      <div class="canvas-box">
        <div><strong>Corridor A — Hollow Turret Spindle (&Oslash;36.0 mm Clear ID)</strong></div>
        <div class="note" id="capCorrA"></div>
        <canvas id="cvCorrA" width="380" height="300"></canvas>
      </div>
      <div class="canvas-box">
        <div><strong>Corridor B — Dome Lid &Oslash;20.0 mm Collar / &Oslash;16.0 mm EPDM Grommet</strong></div>
        <div class="note" id="capCorrB"></div>
        <canvas id="cvCorrB" width="380" height="300"></canvas>
      </div>
    </div>

    <div class="card">
      <h2>11-Circuit Umbilical Pinout &amp; EMI Schedule (Stationary Base J1 Excluded from Rotary Corridors)</h2>
      <div class="toolbar">
        <input type="text" id="pinSearch" placeholder="Filter circuit, pinout, AWG, EMI..." size="30" />
        <select id="pinFilter">
          <option value="ALL">All 11 Circuits</option>
          <option value="CORR_A">Corridor A: Spindle (10)</option>
          <option value="CORR_B">Corridor B: Lid Grommet (6)</option>
          <option value="BASE_ONLY">Stationary Base Only (J1)</option>
          <option value="SHIELDED">Shielded Signal / Analog (3)</option>
        </select>
        <button class="primary" id="btnExportPinCsv">Export Pinout CSV</button>
      </div>
      <div style="overflow-x:auto;">
        <table id="tblPinout"></table>
      </div>
    </div>

    <div class="card">
      <h2>Mandatory EMI, Shielding &amp; Dynamic Bend-Radius Rules (G8 / G10 / G15)</h2>
      <ul class="rules" id="emiRulesList"></ul>
    </div>
  </section>

  <!-- TAB 3: LIVE VOLTAGE DROP & RS-485 EXPLORER -->
  <section id="tab3" class="tab-pane">
    <div class="card">
      <h2>Interactive Copper Voltage-Drop Explorer (Exact Port of tx101_concept_c_rev211_harness_audit.py)</h2>
      <div class="controls">
        <div class="ctrl">
          <label><span>Ambient / Copper Temp (&deg;C)</span><strong id="lblTemp">65 &deg;C</strong></label>
          <input type="range" id="slTemp" min="20" max="95" step="1" value="65" />
        </div>
        <div class="ctrl">
          <label><span>Supply Bus Voltage (V)</span><strong id="lblVbus">24.0 V</strong></label>
          <input type="range" id="slVbus" min="20" max="28" step="0.1" value="24" />
        </div>
        <div class="ctrl">
          <label><span>Max Allowed Steady Drop (%)</span><strong id="lblDropCap">3.0%</strong></label>
          <div class="note">Anchored to SSOT <code>MAX_VOLTAGE_DROP_PCT = 3.0%</code>; copper &alpha; = 0.00393/K.</div>
        </div>
      </div>
      <div class="kpis" id="vdropKpis"></div>
      <div style="overflow-x:auto;">
        <table id="tblVdrop"></table>
      </div>
    </div>

    <div class="card">
      <h2>Interactive Half-Duplex RS-485 Bus Headroom Calculator (Exact Port of tx101_rs485_budget.py)</h2>
      <div class="controls">
        <div class="ctrl">
          <label><span>AMT212D-V Encoder Count</span><strong id="lblEnc">4</strong></label>
          <input type="range" id="slEnc" min="1" max="8" step="1" value="4" />
        </div>
        <div class="ctrl">
          <label><span>RS-485 Baud Rate</span><strong id="lblBaud">2,000,000 bps</strong></label>
          <select id="selBaud">
            <option value="115200">115,200 bps</option>
            <option value="500000">500,000 bps</option>
            <option value="1000000">1,000,000 bps</option>
            <option value="2000000" selected>2,000,000 bps (SSOT default)</option>
            <option value="4000000">4,000,000 bps</option>
          </select>
        </div>
        <div class="ctrl">
          <label><span>Control Loop Rate (Hz)</span><strong id="lblHz">1,000 Hz</strong></label>
          <select id="selHz">
            <option value="200">200 Hz</option>
            <option value="500">500 Hz</option>
            <option value="1000" selected>1,000 Hz (SSOT default)</option>
            <option value="2000">2,000 Hz</option>
          </select>
        </div>
        <div class="ctrl">
          <label><span>Turnaround (&micro;s; interframe fixed 25 &micro;s)</span><strong id="lblTurn">50 / 25 &micro;s</strong></label>
          <input type="range" id="slTurn" min="15" max="80" step="5" value="50" />
        </div>
        <div class="ctrl">
          <label><span>Harness Length (m)</span><strong id="lblLen">1.20 m</strong></label>
          <input type="range" id="slLen" min="0.5" max="3.0" step="0.1" value="1.2" />
        </div>
      </div>
      <div class="kpis" id="rs485Kpis"></div>
      <div class="note" id="rs485Verdict"></div>
    </div>
  </section>
</main>

<script>
const PRE_G6 = {pre_g6_js};
const HARNESS = {harness_js};
const RFQ_CRIT = {rfq_js};
const CHECKLIST = {checklist_js};

const R_20C_OHM_PER_M = {{ 16: 0.01318, 18: 0.02095, 20: 0.03331, 22: 0.05296, 24: 0.08422, 26: 0.13390 }};
const STORAGE_KEY = "tx101_rev211_pre_g6_signoff_v1";

const ALLOWED_CHK_IDS = new Set(CHECKLIST.map((it) => it.id));

function safeLoadStorageObj(key) {{
  try {{
    const raw = window.localStorage.getItem(key);
    if (!raw) return Object.create(null);
    const parsed = JSON.parse(raw);
    if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) return Object.create(null);
    const clean = Object.create(null);
    for (const id of ALLOWED_CHK_IDS) {{
      if (Object.prototype.hasOwnProperty.call(parsed, id) && typeof parsed[id] === "boolean") {{
        clean[id] = parsed[id];
      }}
    }}
    return clean;
  }} catch (_) {{
    return Object.create(null);
  }}
}}

function safeSaveStorageObj(key, obj) {{
  try {{ window.localStorage.setItem(key, JSON.stringify(obj)); }} catch (_) {{}}
}}

function csvCell(v) {{
  let s = v === null || v === undefined ? "" : String(v);
  if (/^[\\s\\ufeff]*[=+\\-@\\t\\r|]/.test(s)) s = "'" + s;
  if (/[",\\n\\r]/.test(s)) s = '"' + s.replace(/"/g, '""') + '"';
  return s;
}}

function downloadBlob(filename, mime, content) {{
  const blob = new Blob([content], {{ type: mime }});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 500);
}}

function el(tag, attrs, children) {{
  const node = document.createElement(tag);
  if (attrs) {{
    for (const [k, v] of Object.entries(attrs)) {{
      if (k === "class") node.className = v;
      else if (k === "text") node.textContent = v;
      else if (k.startsWith("on") && typeof v === "function") node.addEventListener(k.slice(2), v);
      else node.setAttribute(k, v);
    }}
  }}
  if (Array.isArray(children)) {{
    for (const c of children) {{
      if (c === null || c === undefined) continue;
      node.appendChild(typeof c === "string" ? document.createTextNode(c) : c);
    }}
  }}
  return node;
}}

function computeCopperDrops(tempC, vBus) {{
  if (!Number.isFinite(tempC) || !Number.isFinite(vBus) || vBus <= 0) {{
    throw new RangeError("tempC must be finite and vBus must be positive");
  }}
  const tf = 1.0 + 0.00393 * (tempC - 20.0);
  const out = [];
  for (const h of HARNESS.harness_circuits) {{
    if (h.shielded) continue;
    const r20 = R_20C_OHM_PER_M[h.awg];
    if (r20 === undefined) {{
      throw new RangeError("Unsupported AWG: " + String(h.awg));
    }}
    const rRt = 2.0 * h.run_len_m * r20 * tf;
    const vDrop = h.cont_current_a * rRt;
    const vDropPct = 100.0 * vDrop / vBus;
    const row = {{
      circuit: h.circuit,
      awg: h.awg,
      run_len_m: h.run_len_m,
      cont_current_a: h.cont_current_a,
      roundtrip_r_ohm: Math.round(rRt * 10000) / 10000,
      v_drop_v: Math.round(vDrop * 1000) / 1000,
      v_drop_pct: Math.round(vDropPct * 100) / 100,
      passes_3pct_drop: vDropPct <= 3.0,
    }};
    if (h.circuit.includes("SWB-01")) {{
      row.v_drop_12v_hold_pct = Math.round((100.0 * vDrop / 12.0) * 100) / 100;
    }}
    out.push(row);
  }}
  return out;
}}

function evaluateRs485Poll(nEnc, baud, loopHz, turnaroundUs, interframeUs, harnessLenM) {{
  if (
    !Number.isFinite(nEnc) || nEnc < 1 ||
    !Number.isFinite(baud) || baud <= 0 ||
    !Number.isFinite(loopHz) || loopHz <= 0 ||
    !Number.isFinite(turnaroundUs) || turnaroundUs < 0 ||
    !Number.isFinite(interframeUs) || interframeUs < 0 ||
    !Number.isFinite(harnessLenM) || harnessLenM < 0
  ) {{
    throw new RangeError("Invalid RS-485 poll parameters: nEnc>=1, baud>0, loopHz>0, timings/length>=0 required");
  }}
  const bitUs = 1000000.0 / baud;
  const propRtUs = 0.0101 * harnessLenM;
  const txPerNodeUs = (1 + 2) * 10 * bitUs + turnaroundUs + interframeUs + propRtUs;
  const pollTotalUs = nEnc * txPerNodeUs;
  const periodUs = 1000000.0 / loopHz;
  const utilPct = 100.0 * pollTotalUs / periodUs;
  const budgetUs = periodUs * 0.80;
  const maxRetries = Math.max(0, Math.floor((budgetUs - pollTotalUs) / txPerNodeUs));
  const maxDrops = Math.max(0, Math.floor(50.0 / (periodUs / 1000.0)));
  return {{
    n_encoders: nEnc,
    baud: baud,
    loop_hz: loopHz,
    tx_per_node_us: Math.round(txPerNodeUs * 100) / 100,
    poll_total_us: Math.round(pollTotalUs * 100) / 100,
    period_us: Math.round(periodUs * 100) / 100,
    bus_util_pct: Math.round(utilPct * 100) / 100,
    slack_us: Math.round((periodUs - pollTotalUs) * 100) / 100,
    max_retries_within_80pct: maxRetries,
    max_consecutive_drops_before_stale: maxDrops,
    passes_80pct_budget: utilPct <= 80.0,
  }};
}}

function renderKpis(container, items) {{
  container.textContent = "";
  for (const it of items) {{
    container.appendChild(el("div", {{ class: "kpi" }}, [
      el("div", {{ class: "lbl", text: it.lbl }}),
      el("div", {{ class: "val " + (it.cls || ""), text: it.val }}),
    ]));
  }}
}}

function buildTable(tableEl, headers, rows) {{
  tableEl.textContent = "";
  const thead = el("thead", null, [el("tr", null, headers.map((h) => el("th", {{ text: h }})))]);
  const tbody = el("tbody");
  for (const r of rows) {{
    const tr = el("tr");
    for (const cell of r) {{
      const td = el("td");
      if (cell && typeof cell === "object" && cell.nodeType) td.appendChild(cell);
      else td.textContent = String(cell);
      tr.appendChild(td);
    }}
    tbody.appendChild(tr);
  }}
  tableEl.appendChild(thead);
  tableEl.appendChild(tbody);
}}

function initTab1() {{
  const r1 = PRE_G6.revisions.S4B_1;
  const r2 = PRE_G6.revisions.S4B_2;
  const r3 = PRE_G6.revisions.S3;
  const disc = r3.live_occt_rom_discovery;
  const st = r2.per_shaft_3d_statics_at_10p7n_per_jaw;

  renderKpis(document.getElementById("preG6Kpis"), [
    {{ lbl: "All 3 Pre-G6 Revisions", val: PRE_G6.all_3_pre_g6_revisions_verified_zero_clash ? "0.0000 mm3 (3/3 PASS)" : "FAIL", cls: "ok" }},
    {{ lbl: "S4B_1 wrist_flange Clash", val: r1.frozen_total_clash_mm3.toFixed(2) + " -> " + r1.revised_total_clash_mm3.toFixed(4) + " mm3", cls: "ok" }},
    {{ lbl: "S4B_2 Hybrid Bearing FoS", val: st["Z_0.0mm_MR74ZZ"].static_fos_c0r_min + "x / " + st["Z_13.6mm_MR74ZZ_2x_idler"].static_fos_c0r_min + "x / " + st["Z_28.0mm_F684ZZ_cantilevered_bevel"].static_fos_c0r_225n + "x", cls: "ok" }},
    {{ lbl: "S3 231-Angle ROM Min 3D Clr", val: "+" + disc.exact_min_3d_euclidean_clearance_mm.toFixed(4) + " mm @ q3=" + disc.exact_min_3d_clearance_q3_deg + " deg", cls: "ok" }},
    {{ lbl: "Internal Forearm Solids", val: "11/11 = " + disc.max_internal_fore_clash_mm3.toFixed(4) + " mm3", cls: "ok" }},
    {{ lbl: "Frozen Round-11 R2 CAD", val: PRE_G6.frozen_round11_r2_cad_untouched ? "UNTOUCHED (0 lines)" : "MODIFIED", cls: "ok" }},
  ]);

  document.getElementById("s4bStaticsSummary").textContent =
    "Hardware J6 torque cap <= " + st.required_hardware_j6_torque_cap_nm.toFixed(2) +
    " N*m (10.7 N/jaw pinch). S4B_2 reproduces BOTH frozen F684ZZ clash (" + r2.frozen_total_clash_mm3.toFixed(4) +
    " mm3) & rejected flush 684ZZ clash (" + r2.rejected_unflanged_684zz_flush_bcap_clash_mm3.toFixed(4) +
    " mm3), closing to 0.0000 mm3 with 4x F684ZZ + 2x MR74ZZ (+2.65 mm Z=28.0 3D clear to flush j6_bevel_cap, 0.50 mm blind POM wall behind Ø5.20 mm bore / 0.60 mm behind X=75.70 mm transfer shaft).";

  const shaftRows = [];
  for (const sk of ["Z_0.0mm", "Z_13.6mm", "Z_28.0mm"]) {{
    const a = r1.per_shaft[sk];
    const b = r2.per_shaft[sk];
    shaftRows.push([
      el("code", {{ text: sk }}),
      a.frozen_wf_clash_mm3.toFixed(4),
      el("span", {{ class: "pill ok", text: a.revised_wf_clash_mm3.toFixed(4) }}),
      a.revised_extended_gears_clash_mm3.toFixed(4),
      b.revised_bearing_sku,
      b.frozen_f684zz_vs_bevel_cap_clash_mm3.toFixed(4),
      el("span", {{ class: "pill ok", text: b.revised_bearing_vs_gbr_rev_clash_mm3.toFixed(4) }}),
      el("span", {{ class: "pill ok", text: b.revised_bearing_vs_bcap_flush_clash_mm3.toFixed(4) }}),
      b.revised_bearing_vs_extended_gears_clash_mm3.toFixed(4),
    ]);
  }}
  buildTable(
    document.getElementById("tblShafts"),
    ["Shaft", "S4B_1 Frozen wf (mm3)", "S4B_1 Rev wf (mm3)", "S4B_1 Ext Gears", "S4B_2 Revised Bearing", "S4B_2 Frozen Cap", "S4B_2 vs gbr_rev", "S4B_2 vs bcap_flush", "S4B_2 Ext Gears"],
    shaftRows
  );

  document.getElementById("s3RomSummary").textContent =
    "Guard stadium z_stad = " + r3.guard_stadium_z_range_mm[0].toFixed(2) + ".." + r3.guard_stadium_z_range_mm[1].toFixed(2) +
    " mm, brk_cut_z = " + r3.guard_brk_cut_z_mm.toFixed(2) + " mm, fixed bracket height = " + r3.fixed_slotted_bracket_height_mm.toFixed(2) +
    " mm. Frozen fore.f_shell_hi (50.5 mm) clashed " + disc.q3_neg115_clash_with_frozen_f_shell_hi_mm3.toFixed(4) +
    " mm3 at q3 = -115 deg; symmetric trim to 54.0 mm yields +" + disc.exact_min_3d_euclidean_clearance_mm.toFixed(4) +
    " mm on f_shell_hi (+" + disc.remaining_3d_clearance_after_dual_pcabs_tol_mm.toFixed(4) + " mm after 0.40 mm dual PC-ABS tol) and +" +
    disc.f_shell_lo_min_3d_euclidean_clearance_mm.toFixed(4) + " mm on f_shell_lo across all " + r3.dense_1deg_sweep_angles_checked + " 1-deg angles.";

  const s3Rows = [];
  for (const k of ["wc_loose", "nominal", "wc_tight"]) {{
    const e = r3.belt_idler_extremes[k];
    s3Rows.push([
      el("code", {{ text: k }}),
      e.center_distance_mm.toFixed(3),
      e.zi_mm.toFixed(3),
      e.fixed_bracket_height_mm.toFixed(2),
      e.frozen_guard_vs_idler_clash_mm3.toFixed(4),
      el("span", {{ class: "pill ok", text: e.revised_guard_vs_belt_clash_mm3.toFixed(4) }}),
      el("span", {{ class: "pill ok", text: e.revised_guard_vs_idler_clash_mm3.toFixed(4) }}),
      e.belt_vs_idler_clash_mm3.toFixed(4),
      e.belt_vs_u_cross_tie_clash_mm3.toFixed(4),
    ]);
  }}
  buildTable(
    document.getElementById("tblS3"),
    ["Corner", "CD (mm)", "z_i (mm)", "Fixed Brk (mm)", "Frozen Guard Clash", "Rev Guard vs Belt", "Rev Guard vs Idler+Brk", "Belt vs Idler", "Belt vs u_cross_tie"],
    s3Rows
  );

  const rfqRows = RFQ_CRIT.parts.map((p) => [
    el("code", {{ text: p.part_id }}),
    p.process,
    p.material,
    p.stock_envelope_mm.join(" x ") + " mm",
    p.iso_fit_callout,
    p.cmm_checkpoint,
  ]);
  buildTable(
    document.getElementById("tblRfqCrit"),
    ["Part ID", "Process", "Material", "Stock Envelope", "Pre-G6 ISO Fit & Action Callout", "CMM / FAI Checkpoint"],
    rfqRows
  );

  const cmmRows = RFQ_CRIT.cmms.map((c) => [
    el("span", {{ class: "pill info", text: c.id }}),
    el("code", {{ text: c.part_id }}),
    c.spec,
  ]);
  buildTable(
    document.getElementById("tblCmmCrit"),
    ["CMM ID", "Target Part(s)", "First-Article Inspection Specification"],
    cmmRows
  );

  renderChecklist();
}}

function renderChecklist() {{
  const state = safeLoadStorageObj(STORAGE_KEY);
  const filt = document.getElementById("chkFilter").value;
  let checkedTotal = 0;
  for (const item of CHECKLIST) {{
    if (state[item.id] === true) checkedTotal += 1;
  }}
  const prog = document.getElementById("chkProgress");
  prog.textContent = checkedTotal + " / " + CHECKLIST.length + " checked";
  prog.className = "pill " + (checkedTotal === CHECKLIST.length ? "ok" : "info");

  const rows = [];
  for (const item of CHECKLIST) {{
    if (filt !== "ALL" && item.rev !== filt) continue;
    const cb = el("input", {{ type: "checkbox" }});
    cb.checked = state[item.id] === true;
    cb.addEventListener("change", () => {{
      const s = safeLoadStorageObj(STORAGE_KEY);
      s[item.id] = cb.checked;
      safeSaveStorageObj(STORAGE_KEY, s);
      renderChecklist();
    }});
    rows.push([
      cb,
      el("code", {{ text: item.id }}),
      el("span", {{ class: "pill " + (item.rev === "HARNESS" ? "info" : "warn"), text: item.rev }}),
      el("code", {{ text: item.part }}),
      item.check,
    ]);
  }}
  buildTable(document.getElementById("tblChecklist"), ["Done", "ID", "Group", "Target", "Pre-Cutting Machinist / Harness Action"], rows);
}}

function packCorridorCircles(boreIdMm, circuits, maxRpx) {{
  const scale = maxRpx / (boreIdMm * 0.5);
  const pwrElems = [];
  const sigElems = [];
  for (const c of circuits) {{
    const n = c.is_jacketed_cable ? 1 : c.conductors;
    for (let i = 0; i < n; i++) {{
      const entry = {{ d: c.jacket_od_mm, label: c.circuit.split(" ")[0], shielded: c.shielded }};
      if (c.shielded) sigElems.push(entry);
      else pwrElems.push(entry);
    }}
  }}

  const allPlaced = [];
  function placeSide(elems, sideSign) {{
    elems.sort((a, b) => b.d - a.d);
    for (const e of elems) {{
      const r = e.d * 0.5 * scale;
      let best = null;
      const minX = sideSign < 0 ? -(maxRpx - r - 1) : (r + 1.5);
      const maxX = sideSign < 0 ? -(r + 1.5) : (maxRpx - r - 1);
      for (let rad = r + 2.0; rad <= maxRpx - r - 1.0; rad += 1.0) {{
        for (let step = 0; step < 72; step++) {{
          const ang = sideSign < 0
            ? (Math.PI * 0.52 + (Math.PI * 0.96) * (step / 71))
            : (-Math.PI * 0.48 + (Math.PI * 0.96) * (step / 71));
          const x = rad * Math.cos(ang);
          const y = rad * Math.sin(ang);
          if (x < minX || x > maxX) continue;
          if (Math.hypot(x, y) + r > maxRpx - 1.0) continue;
          let clash = false;
          for (const p of allPlaced) {{
            if (Math.hypot(x - p.x, y - p.y) < r + p.r + 0.8) {{ clash = true; break; }}
          }}
          if (!clash) {{ best = {{ x, y, r, sideSign, shielded: e.shielded, d: e.d }}; break; }}
        }}
        if (best) break;
      }}
      if (best) allPlaced.push(best);
    }}
  }}

  placeSide(pwrElems, -1);
  placeSide(sigElems, +1);
  return {{ placed: allPlaced, pwrCount: pwrElems.length, sigCount: sigElems.length }};
}}

function drawCorridorCanvas(canvasId, boreIdMm, circuits, noteEl, metrics) {{
  const cv = document.getElementById(canvasId);
  const ctx = cv.getContext("2d");
  const W = cv.width, H = cv.height;
  ctx.clearRect(0, 0, W, H);
  const cx = W * 0.5, cy = H * 0.5;
  const maxRpx = Math.min(W, H) * 0.38;

  // Outer grommet/spindle ring
  ctx.beginPath();
  ctx.arc(cx, cy, maxRpx + 10, 0, 2 * Math.PI);
  ctx.fillStyle = "#1c2433";
  ctx.fill();
  ctx.strokeStyle = "#4fa3ff";
  ctx.lineWidth = 2;
  ctx.stroke();

  // Clear bore ID
  ctx.beginPath();
  ctx.arc(cx, cy, maxRpx, 0, 2 * Math.PI);
  ctx.fillStyle = "#0a0e14";
  ctx.fill();
  ctx.strokeStyle = "#6c7f9e";
  ctx.lineWidth = 1.5;
  ctx.stroke();

  // Hemisphere divider (EMI separation: PWM left, Shielded right)
  ctx.save();
  ctx.setLineDash([4, 4]);
  ctx.strokeStyle = "#3a4a66";
  ctx.beginPath();
  ctx.moveTo(cx, cy - maxRpx);
  ctx.lineTo(cx, cy + maxRpx);
  ctx.stroke();
  ctx.restore();

  const packed = packCorridorCircles(boreIdMm, circuits, maxRpx);
  for (const p of packed.placed) {{
    ctx.beginPath();
    ctx.arc(cx + p.x, cy + p.y, p.r, 0, 2 * Math.PI);
    ctx.fillStyle = p.shielded ? "#1e6e9e" : "#b84a39";
    ctx.fill();
    ctx.strokeStyle = p.shielded ? "#8fc7ff" : "#ff9c8a";
    ctx.lineWidth = 1.2;
    ctx.stroke();
  }}

  ctx.fillStyle = "#98a6bd";
  ctx.font = "11px monospace";
  ctx.textAlign = "left";
  ctx.fillText("PWM / Power (" + packed.pwrCount + ")", 8, 16);
  ctx.textAlign = "right";
  ctx.fillText("Shielded Signal (" + packed.sigCount + ")", W - 8, 16);
  ctx.textAlign = "center";
  ctx.fillText("Clear ID: Ø" + boreIdMm.toFixed(1) + " mm | Fill: " + metrics.conduit_fill_pct.toFixed(2) + "% (<=40%)", cx, H - 8);

  noteEl.textContent = metrics.circuit_count + " circuits / " + metrics.discrete_wire_or_cable_count +
    " elements | Packed OD " + metrics.est_packed_bundle_od_mm.toFixed(2) + " mm | Radial clear +" +
    metrics.radial_clearance_mm.toFixed(2) + " mm | Min bend R >= " + metrics.min_dynamic_bend_radius_mm.toFixed(1) + " mm";
}}

function initTab2() {{
  const ca = HARNESS.corridors.corridor_a_hollow_spindle;
  const cb = HARNESS.corridors.corridor_b_lid_umbilical_grommet;
  const rs4 = HARNESS.rs485_2mbaud_1khz_audit.active_4_encoder_bus;
  const rs6 = HARNESS.rs485_2mbaud_1khz_audit.expansion_6_encoder_bus;

  renderKpis(document.getElementById("harnessKpis"), [
    {{ lbl: "Total Harness Circuits", val: String(HARNESS.harness_circuits.length) + " (J1 Base Excluded)", cls: "ok" }},
    {{ lbl: "Corridor A (Ø36 Spindle)", val: ca.conduit_fill_pct.toFixed(2) + "% fill (+" + ca.radial_clearance_mm.toFixed(2) + " mm)", cls: "ok" }},
    {{ lbl: "Corridor B (Ø16 Grommet)", val: cb.conduit_fill_pct.toFixed(2) + "% fill (+" + cb.radial_clearance_mm.toFixed(2) + " mm)", cls: "ok" }},
    {{ lbl: "RS-485 2 Mbaud / 1 kHz", val: rs4.bus_util_pct.toFixed(2) + "% (4-enc) / " + rs6.bus_util_pct.toFixed(2) + "% (6-enc)", cls: "ok" }},
  ]);

  drawCorridorCanvas("cvCorrA", ca.clear_bore_id_mm, HARNESS.harness_circuits.filter((c) => c.corridor_a_spindle), document.getElementById("capCorrA"), ca);
  drawCorridorCanvas("cvCorrB", cb.clear_bore_id_mm, HARNESS.harness_circuits.filter((c) => c.corridor_b_lid_grommet), document.getElementById("capCorrB"), cb);

  const ul = document.getElementById("emiRulesList");
  ul.textContent = "";
  for (const r of HARNESS.emi_and_routing_rules) {{
    ul.appendChild(el("li", {{ text: r }}));
  }}
  renderPinoutTable();
}}

function renderPinoutTable() {{
  const q = document.getElementById("pinSearch").value.trim().toLowerCase();
  const f = document.getElementById("pinFilter").value;
  const rows = [];
  for (const c of HARNESS.harness_circuits) {{
    if (f === "CORR_A" && !c.corridor_a_spindle) continue;
    if (f === "CORR_B" && !c.corridor_b_lid_grommet) continue;
    if (f === "BASE_ONLY" && (c.corridor_a_spindle || c.corridor_b_lid_grommet)) continue;
    if (f === "SHIELDED" && !c.shielded) continue;
    const hay = (c.circuit + " " + c.pinout_note + " " + c.emi_class + " awg" + c.awg).toLowerCase();
    if (q && !hay.includes(q)) continue;
    const corrBadge = (!c.corridor_a_spindle && !c.corridor_b_lid_grommet)
      ? el("span", {{ class: "pill warn", text: "BASE ONLY" }})
      : el("span", {{ class: "pill ok", text: (c.corridor_a_spindle ? "A" : "") + (c.corridor_b_lid_grommet ? "+B" : "") }});
    rows.push([
      c.circuit,
      c.conductors + "x AWG " + c.awg,
      c.jacket_od_mm.toFixed(1) + " mm" + (c.is_jacketed_cable ? " (cable)" : " (wire)"),
      corrBadge,
      c.run_len_m.toFixed(2) + " m",
      c.cont_current_a.toFixed(2) + " A",
      c.emi_class,
      c.pinout_note,
    ]);
  }}
  buildTable(
    document.getElementById("tblPinout"),
    ["Circuit", "Conductors", "OD", "Corridors", "Length", "Cont. I", "EMI Class", "Pinout & Routing Note"],
    rows
  );
}}

function updateTab3() {{
  const tempC = Number(document.getElementById("slTemp").value);
  const vBus = Number(document.getElementById("slVbus").value);
  document.getElementById("lblTemp").textContent = tempC + " °C";
  document.getElementById("lblVbus").textContent = vBus.toFixed(1) + " V";

  const drops = computeCopperDrops(tempC, vBus);
  const maxPct = Math.max(...drops.map((d) => d.v_drop_pct));
  const allOk = drops.every((d) => d.passes_3pct_drop);

  renderKpis(document.getElementById("vdropKpis"), [
    {{ lbl: "Worst-Case Bus Drop", val: maxPct.toFixed(2) + "% (limit <= 3.0%)", cls: allOk ? "ok" : "bad" }},
    {{ lbl: "Power Circuits Checked", val: String(drops.length) + " / " + String(drops.length), cls: "ok" }},
    {{ lbl: "Status at " + tempC + " °C / " + vBus.toFixed(1) + " V", val: allOk ? "PASS" : "EXCEEDS 3% LIMIT", cls: allOk ? "ok" : "bad" }},
  ]);

  buildTable(
    document.getElementById("tblVdrop"),
    ["Power Circuit", "AWG", "Run (m)", "Cont. I (A)", "Round-Trip R (ohm)", "V Drop (V)", "Bus Drop (%)", "Verdict"],
    drops.map((d) => [
      d.circuit,
      "AWG " + d.awg,
      d.run_len_m.toFixed(2),
      d.cont_current_a.toFixed(2),
      d.roundtrip_r_ohm.toFixed(4),
      d.v_drop_v.toFixed(3),
      d.v_drop_pct.toFixed(2) + "%" + (d.v_drop_12v_hold_pct !== undefined ? " (12V hold " + d.v_drop_12v_hold_pct.toFixed(2) + "%)" : ""),
      el("span", {{ class: "pill " + (d.passes_3pct_drop ? "ok" : "bad"), text: d.passes_3pct_drop ? "PASS" : "FAIL" }}),
    ])
  );

  const nEnc = Number(document.getElementById("slEnc").value);
  const baud = Number(document.getElementById("selBaud").value);
  const hz = Number(document.getElementById("selHz").value);
  const turnUs = Number(document.getElementById("slTurn").value);
  const interUs = 25.0;
  const lenM = Number(document.getElementById("slLen").value);

  document.getElementById("lblEnc").textContent = String(nEnc);
  document.getElementById("lblBaud").textContent = baud.toLocaleString() + " bps";
  document.getElementById("lblHz").textContent = hz.toLocaleString() + " Hz";
  document.getElementById("lblTurn").textContent = turnUs + " / " + interUs + " us";
  document.getElementById("lblLen").textContent = lenM.toFixed(2) + " m";

  const rs = evaluateRs485Poll(nEnc, baud, hz, turnUs, interUs, lenM);
  renderKpis(document.getElementById("rs485Kpis"), [
    {{ lbl: "Bus Utilization", val: rs.bus_util_pct.toFixed(2) + "% (<= 80%)", cls: rs.passes_80pct_budget ? "ok" : "bad" }},
    {{ lbl: "Total Poll Window", val: rs.poll_total_us.toFixed(2) + " / " + rs.period_us.toFixed(0) + " us", cls: rs.passes_80pct_budget ? "ok" : "bad" }},
    {{ lbl: "Retries Inside 80%", val: String(rs.max_retries_within_80pct), cls: rs.max_retries_within_80pct >= 1 ? "ok" : "warn" }},
    {{ lbl: "Consecutive Drops < 50 ms", val: String(rs.max_consecutive_drops_before_stale), cls: "ok" }},
  ]);
  document.getElementById("rs485Verdict").textContent =
    (rs.passes_80pct_budget ? "PASS: " : "FAIL (>80% ceiling): ") +
    "Per-node transaction = " + rs.tx_per_node_us.toFixed(2) + " us | Loop slack = " + rs.slack_us.toFixed(2) +
    " us | Physical oscilloscope eye-diagram verification remains OPEN at G10.";
}}

function setupEvents() {{
  document.getElementById("tabBar").addEventListener("click", (ev) => {{
    const btn = ev.target.closest("button[data-tab]");
    if (!btn) return;
    for (const b of document.querySelectorAll("#tabBar button")) b.classList.remove("active");
    for (const p of document.querySelectorAll(".tab-pane")) p.classList.remove("active");
    btn.classList.add("active");
    document.getElementById(btn.dataset.tab).classList.add("active");
  }});

  document.getElementById("chkFilter").addEventListener("change", renderChecklist);
  document.getElementById("btnResetChk").addEventListener("click", () => {{
    safeSaveStorageObj(STORAGE_KEY, {{}});
    renderChecklist();
    document.getElementById("chkMsg").textContent = "Checklist reset.";
  }});
  document.getElementById("btnExportChkJson").addEventListener("click", () => {{
    const state = safeLoadStorageObj(STORAGE_KEY);
    const payload = {{
      schema: "tx101_stage2_pre_g6_machinist_signoff_v1",
      variant: "c_rev211",
      status: "SIM_SCREENING_ONLY",
      open_gates: "G2-G15 OPEN",
      stage2_full_metal_ready: false,
      items: CHECKLIST.map((it) => ({{ ...it, checked: state[it.id] === true }})),
    }};
    downloadBlob("tx101_rev211_pre_g6_signoff.json", "application/json", JSON.stringify(payload, null, 2));
  }});
  document.getElementById("btnExportChkCsv").addEventListener("click", () => {{
    const state = safeLoadStorageObj(STORAGE_KEY);
    const lines = [["id", "group", "target", "checked", "action"].map(csvCell).join(",")];
    for (const it of CHECKLIST) {{
      lines.push([it.id, it.rev, it.part, state[it.id] === true ? "YES" : "NO", it.check].map(csvCell).join(","));
    }}
    downloadBlob("tx101_rev211_pre_g6_signoff.csv", "text/csv", lines.join("\\n") + "\\n");
  }});

  document.getElementById("pinSearch").addEventListener("input", renderPinoutTable);
  document.getElementById("pinFilter").addEventListener("change", renderPinoutTable);
  document.getElementById("btnExportPinCsv").addEventListener("click", () => {{
    const lines = [["circuit", "conductors", "awg", "od_mm", "corridor_a", "corridor_b", "run_len_m", "cont_current_a", "shielded", "emi_class", "pinout_note"].map(csvCell).join(",")];
    for (const c of HARNESS.harness_circuits) {{
      lines.push([c.circuit, c.conductors, c.awg, c.jacket_od_mm, c.corridor_a_spindle, c.corridor_b_lid_grommet, c.run_len_m, c.cont_current_a, c.shielded, c.emi_class, c.pinout_note].map(csvCell).join(","));
    }}
    downloadBlob("tx101_rev211_harness_pinout.csv", "text/csv", lines.join("\\n") + "\\n");
  }});

  for (const id of ["slTemp", "slVbus", "slEnc", "selBaud", "selHz", "slTurn", "slLen"]) {{
    document.getElementById(id).addEventListener("input", updateTab3);
    document.getElementById(id).addEventListener("change", updateTab3);
  }}
}}

if (typeof document !== "undefined") {{
  setupEvents();
  initTab1();
  initTab2();
  updateTab3();
}}
</script>
</body>
</html>
"""


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Generate or check TX-101 Concept C-Rev2.11 Pre-G6 & Harness Inspector HTML.")
    ap.add_argument("--check", action="store_true", help="Exit non-zero if committed HTML differs from freshly generated output.")
    args = ap.parse_args(argv)
    html = build_g6_harness_inspector_html()
    if args.check:
        if not OUT_HTML.exists() or OUT_HTML.read_text(encoding="utf-8") != html:
            print(f"DRIFT: {OUT_HTML.relative_to(REPO_ROOT)} does not match generator output", file=sys.stderr)
            return 1
        print(f"OK: {OUT_HTML.relative_to(REPO_ROOT)} matches generator bit-for-bit ({len(html):,} bytes)")
        return 0
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    OUT_HTML.write_text(html, encoding="utf-8")
    print(f"OK: Wrote zero-CDN offline Pre-G6 & Harness Pinout Inspector -> {OUT_HTML.relative_to(REPO_ROOT)} ({len(html):,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
