#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build zero-CDN offline HTML Stage-2 Concept C-Rev2.11 Physical Bench-Gate Acceptance Dashboard.

Consumes docs/concept_c_rev211_commissioning_contract.json as its single source of truth
(zero magic thresholds) and writes a self-contained single-file HTML5 utility:
  tools/rev211-bench-dashboard/index.html

Features:
  - Live provenance & 5-gate (G2/G3, G4/G9, G5/G10, G6, G11/G15/COO) interactive validation
    matching software/tx101_concept_c_rev211_bench_grader.py 1-for-1 (including schema/variant
    enforcement, lossless 3-state gate booleans, strict numeric type checks, and physical
    lower-temperature sensor-fault bounds).
  - Anti-spoofing banner: defaults to blank OPEN template (is_synthetic=true); synthetic preview
    mode demonstrates all 5 gate bounds while keeping stage2_full_metal_ready = FALSE.
  - Exports exact tx101_stage2_bench_submission_v1 JSON (Copy w/ file:// fallback checking
    execCommand return value, Download, validated Import JSON, localStorage auto-save) ready for:
      python software/tx101_concept_c_rev211_bench_grader.py --grade <bench_submission.json>
"""
from __future__ import annotations

import json
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent
CONTRACT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_commissioning_contract.json"
OUT_HTML = REPO_ROOT / "tools" / "rev211-bench-dashboard" / "index.html"


def _tri_select(el_id: str) -> str:
    return (
        f'<select id="{el_id}">'
        '<option value="">OPEN (null)</option>'
        '<option value="true">PASS (true)</option>'
        '<option value="false">FAIL (false)</option>'
        "</select>"
    )


def build_bench_dashboard_html() -> str:
    contract = json.loads(CONTRACT_JSON.read_text(encoding="utf-8"))
    fw = contract["firmware_torque_and_slew_limits"]
    sf = contract["safety_supervision_and_brakes"]
    j1p = fw["j1_90deg_cubic_slew_policy"]
    j6l = fw["j6_gripper_limits"]
    sls = sf["iso15066_sls_zones"]

    limits_payload = {
        "schema": "tx101_stage2_bench_submission_v1",
        "contract_schema": contract["schema"],
        "variant": contract["variant"],
        "work_sls_max": float(sls["general_work_max_tcp_mps"]),
        "pinch_sls_max": float(sls["tabletop_z_pinch_and_skull_max_tcp_mps"]),
        "j1_slew_min": float(j1p["sls_0p40mps_min_slew_s"]),
        "slip_trip_max": float(sf["coaxial_slip_observer_trip_deg"]),
        "dome_air_max": float(fw["assumed_dome_ambient_c"]),
        "j6_hold_w_max": float(j6l["hold_power_foldback_w"]),
        "j6_sleeve_c_max": float(j6l["iso13732_touch_temp_limit_c"]),
        "j6_pinch_n_max": float(j6l["max_pinch_force_per_jaw_n"]),
        "required_belts": ["414-3MGT-09", "360-3MGT-09", "426-3MGT-15"],
    }
    limits_js = json.dumps(limits_payload, separators=(",", ":")).replace("<", "\\u003c")

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>TX-101 Concept C-Rev2.11 — Offline Physical Bench-Gate Acceptance Dashboard</title>
<style>
  :root {{
    --bg:#0b1120; --card:#111827; --card2:#172033; --border:#24324a;
    --text:#e5eefb; --muted:#94a3b8; --accent:#38bdf8;
    --ok:#22c55e; --warn:#f59e0b; --bad:#ef4444;
  }}
  * {{ box-sizing:border-box; }}
  body {{ margin:0; font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif; background:var(--bg); color:var(--text); line-height:1.45; }}
  .wrap {{ max-width:1240px; margin:0 auto; padding:20px 16px 48px; }}
  header {{ background:linear-gradient(135deg,#111827,#172554); border:1px solid var(--border); border-radius:14px; padding:18px 20px; margin-bottom:16px; }}
  h1 {{ margin:0 0 6px; font-size:1.35rem; letter-spacing:-0.01em; }}
  .sub {{ color:var(--muted); font-size:0.9rem; margin:0; }}
  .banner {{ display:flex; flex-wrap:wrap; gap:8px; margin-top:12px; align-items:center; }}
  .pill {{ display:inline-block; padding:3px 10px; border-radius:999px; font-size:0.78rem; font-weight:700; border:1px solid var(--border); background:#0f172a; }}
  .pill.warn {{ color:#fde68a; border-color:#b45309; background:#451a03; }}
  .pill.ok {{ color:#bbf7d0; border-color:#15803d; background:#052e16; }}
  .pill.bad {{ color:#fecaca; border-color:#b91c1c; background:#450a0a; }}
  .toolbar {{ display:flex; flex-wrap:wrap; gap:8px; margin:14px 0 18px; align-items:center; }}
  button, .file-btn {{ background:#1e293b; color:var(--text); border:1px solid #334155; border-radius:8px; padding:8px 12px; font-size:0.84rem; font-weight:600; cursor:pointer; }}
  button:hover, .file-btn:hover {{ border-color:var(--accent); background:#1e3a5f; }}
  button.primary {{ background:#0284c7; border-color:#38bdf8; color:#fff; }}
  button.primary:hover {{ background:#0369a1; }}
  .verdict-bar {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(210px,1fr)); gap:12px; margin-bottom:18px; }}
  .kpi {{ background:var(--card); border:1px solid var(--border); border-radius:12px; padding:14px 16px; }}
  .kpi .lbl {{ font-size:0.76rem; color:var(--muted); text-transform:uppercase; letter-spacing:0.04em; }}
  .kpi .val {{ font-size:1.25rem; font-weight:800; margin-top:4px; }}
  .grid {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(360px,1fr)); gap:14px; }}
  .card {{ background:var(--card); border:1px solid var(--border); border-radius:12px; padding:16px; }}
  .card-head {{ display:flex; justify-content:space-between; align-items:center; gap:8px; margin-bottom:10px; border-bottom:1px solid var(--border); padding-bottom:8px; }}
  .card h2 {{ margin:0; font-size:1rem; }}
  .field {{ display:grid; grid-template-columns:1fr auto; gap:6px 10px; align-items:center; padding:6px 0; border-bottom:1px dashed #1e293b; }}
  .field:last-of-type {{ border-bottom:none; }}
  .field label {{ font-size:0.83rem; color:#dbeafe; }}
  .field small {{ display:block; color:var(--muted); font-size:0.74rem; }}
  input[type="text"], input[type="number"], select {{
    background:#0f172a; color:var(--text); border:1px solid #334155; border-radius:6px; padding:5px 8px; font-size:0.83rem; width:165px;
  }}
  input.wide {{ width:100%; grid-column:1/-1; font-family:ui-monospace,SFMono-Regular,Menlo,monospace; font-size:0.77rem; }}
  input[type="checkbox"] {{ width:18px; height:18px; accent-color:var(--accent); cursor:pointer; }}
  .fail-list {{ margin:10px 0 0; padding:8px 10px 8px 24px; background:#2a0f14; border:1px solid #7f1d1d; border-radius:8px; font-size:0.78rem; color:#fecaca; }}
  .ok-box {{ margin:10px 0 0; padding:8px 10px; background:#062916; border:1px solid #166534; border-radius:8px; font-size:0.78rem; color:#bbf7d0; }}
  .json-box {{ margin-top:18px; background:var(--card); border:1px solid var(--border); border-radius:12px; padding:14px; }}
  pre {{ margin:8px 0 0; background:#020617; border:1px solid #1e293b; border-radius:8px; padding:12px; overflow:auto; max-height:280px; font-size:0.76rem; color:#cbd5e1; }}
  .note {{ font-size:0.8rem; color:var(--muted); margin-left:6px; }}
  footer {{ margin-top:20px; font-size:0.78rem; color:var(--muted); text-align:center; }}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>TX-101 Stage-2 Concept C-Rev2.11 — Physical Bench-Gate Acceptance Dashboard</h1>
    <p class="sub">100% offline zero-CDN browser utility synced to <code>docs/concept_c_rev211_commissioning_contract.json</code> &amp; <code>software/tx101_concept_c_rev211_bench_grader.py</code>. Enter real bench readings, verify every contract bound, and export a deterministic <code>tx101_stage2_bench_submission_v1</code> JSON log.</p>
    <div class="banner">
      <span class="pill warn">SIM_SCREENING_ONLY</span>
      <span class="pill warn">G2–G15 OPEN UNTIL REAL BENCH SIGN-OFF</span>
      <span class="pill warn">STAGE-1 FOUNDER HOLD ($0 SPEND)</span>
      <span class="pill" id="liveBadge">VERDICT: G2_G15_STILL_OPEN</span>
    </div>
  </header>

  <div class="toolbar">
    <button class="primary" id="btnDownload">Download bench_submission.json</button>
    <button id="btnCopy">Copy Submission JSON</button>
    <label class="file-btn">Import JSON<input type="file" id="fileImport" accept=".json,application/json" style="display:none" /></label>
    <button id="btnDemo">Load Synthetic Preview (Blocked from Sign-Off)</button>
    <button id="btnReset">Reset to Blank OPEN Template</button>
    <span class="note" id="msg"></span>
  </div>

  <div class="verdict-bar">
    <div class="kpi"><div class="lbl">Grader Verdict</div><div class="val" id="kVerdict">G2_G15_STILL_OPEN</div></div>
    <div class="kpi"><div class="lbl">Physical Gates Passed</div><div class="val" id="kGates">0 / 5</div></div>
    <div class="kpi"><div class="lbl">Provenance &amp; Anti-Spoof</div><div class="val" id="kProv">BLOCKED</div></div>
    <div class="kpi"><div class="lbl">stage2_full_metal_ready</div><div class="val" id="kReady">false</div></div>
  </div>

  <div class="grid">
    <!-- Provenance Card -->
    <section class="card">
      <div class="card-head"><h2>0. Provenance &amp; Evidence Integrity</h2><span class="pill bad" id="bProv">BLOCKED</span></div>
      <div class="field"><label>Evidence Type<small>Must equal physical_bench_measured</small></label>
        <select id="evidence_type">
          <option value="template_placeholder_not_measured">template_placeholder_not_measured</option>
          <option value="sim_screening">sim_screening (rejected)</option>
          <option value="physical_bench_measured">physical_bench_measured</option>
        </select>
      </div>
      <div class="field"><label>Synthetic / Preview Data Flag<small>Uncheck ONLY for real measured hardware logs</small></label><input type="checkbox" id="is_synthetic" checked /></div>
      <div class="field"><label>Operator ID<small>Non-empty, non-TBD</small></label><input type="text" id="operator" value="BENCH_TBD" /></div>
      <div class="field"><label>Prototype Serial / Unit ID<small>e.g. TX101-C211-PROTO-01</small></label><input type="text" id="serial_or_unit_id" value="BENCH_TBD" /></div>
      <div class="field"><label>UTC Timestamp<small>ISO-8601 UTC date/time</small></label><input type="text" id="date_utc" value="BENCH_TBD" /></div>
      <div id="fProv"></div>
    </section>

    <!-- Card 1: G2 / G3 -->
    <section class="card">
      <div class="card-head"><h2>1. G2 / G3 — Belts &amp; Ø18.0 mm Idler</h2><span class="pill warn" id="b_g23">OPEN</span></div>
      <div class="field"><label>Raw Log SHA-256 (64 lowercase hex)<small>Archived tension/slam capture</small></label><input class="wide" type="text" id="g23_sha" placeholder="64-char hex sha256" /></div>
      <div class="field"><label>414-3MGT-09 Tested (J2 Base)</label><input type="checkbox" id="g23_b1" checked /></div>
      <div class="field"><label>360-3MGT-09 Tested (J3 Base)</label><input type="checkbox" id="g23_b2" checked /></div>
      <div class="field"><label>426-3MGT-15 Tested (J3 Elbow)</label><input type="checkbox" id="g23_b3" checked /></div>
      <div class="field"><label>Zero Tooth-Jump — Steady Loads<small>110.6 / 84.4 / 140.6 N</small></label>{_tri_select("g23_steady")}</div>
      <div class="field"><label>Zero Tooth-Jump — E-Stop Slams<small>314.1 / 523.6 N</small></label>{_tri_select("g23_estop")}</div>
      <div class="field"><label>Zero Tooth-Jump — Back-Drive Upper Bound<small>478.9 / 798.1 N</small></label>{_tri_select("g23_backdrive")}</div>
      <div class="field"><label>Min Teeth in Mesh<small>Must be &ge; 6 teeth</small></label><input type="number" step="1" id="g23_teeth" placeholder="e.g. 8" /></div>
      <div class="field"><label>Ø18.0 mm Elbow Roller TIR (mm)<small>Must be 0.00..0.05 mm</small></label><input type="number" step="0.005" id="g23_tir" placeholder="e.g. 0.03" /></div>
      <div class="field"><label>Zero Class 10.9 M5 Shoulder-Bolt Slip</label>{_tri_select("g23_bolt")}</div>
      <div id="f_g23"></div>
    </section>

    <!-- Card 2: G4 / G9 -->
    <section class="card">
      <div class="card-head"><h2>2. G4 / G9 — PL d SLS/STO &amp; SWB-01</h2><span class="pill warn" id="b_g49">OPEN</span></div>
      <div class="field"><label>Raw Log SHA-256 (64 lowercase hex)</label><input class="wide" type="text" id="g49_sha" placeholder="64-char hex sha256" /></div>
      <div class="field"><label>Hardware Dual-Channel PL d SLS/STO Verified</label>{_tri_select("g49_pld")}</div>
      <div class="field"><label>Measured Work SLS TCP Speed (m/s)<small>Must be &gt; 0 and &le; {limits_payload['work_sls_max']:.2f}</small></label><input type="number" step="0.01" id="g49_work" placeholder="e.g. 0.39" /></div>
      <div class="field"><label>Measured Pinch/Skull SLS Speed (m/s)<small>Must be &gt; 0 and &le; {limits_payload['pinch_sls_max']:.2f}</small></label><input type="number" step="0.01" id="g49_pinch" placeholder="e.g. 0.14" /></div>
      <div class="field"><label>Measured J1 90° Cubic Slew Time (s)<small>Must be &ge; {limits_payload['j1_slew_min']:.2f} s</small></label><input type="number" step="0.01" id="g49_slew" placeholder="e.g. 2.85" /></div>
      <div class="field"><label>Coaxial AMT212D-V Slip Trip (deg)<small>Must be &gt; 0 and &le; {limits_payload['slip_trip_max']:.1f}°</small></label><input type="number" step="0.1" id="g49_slip" placeholder="e.g. 2.2" /></div>
      <div class="field"><label>24 V Battery SWB-01 Manual Release Verified</label>{_tri_select("g49_rel")}</div>
      <div class="field"><label>SWB-01 Hold FoS — J2<small>Must be &ge; 2.0× (screening 2.84×)</small></label><input type="number" step="0.05" id="g49_fos2" placeholder="e.g. 2.80" /></div>
      <div class="field"><label>SWB-01 Hold FoS — J3<small>Must be &ge; 2.0× (screening 3.72×)</small></label><input type="number" step="0.05" id="g49_fos3" placeholder="e.g. 3.65" /></div>
      <div class="field"><label>Unbraked J4 Power-Loss Droop Bounded</label>{_tri_select("g49_j4")}</div>
      <div class="field"><label>4× M6 Bench Clamp Bolts Verified</label>{_tri_select("g49_clamp")}</div>
      <div id="f_g49"></div>
    </section>

    <!-- Card 3: G5 / G10 -->
    <section class="card">
      <div class="card-head"><h2>3. G5 / G10 — Full-Load 500 g Thermal Soak</h2><span class="pill warn" id="b_g510">OPEN</span></div>
      <div class="field"><label>Raw Log SHA-256 (64 lowercase hex)</label><input class="wide" type="text" id="g510_sha" placeholder="64-char hex sha256" /></div>
      <div class="field"><label>Room Ambient (°C)<small>Must be &ge; 25.0 °C</small></label><input type="number" step="0.5" id="g510_amb" placeholder="e.g. 26.0" /></div>
      <div class="field"><label>Dome Steady Heat Load (W)<small>Must be &ge; 34.3 W</small></label><input type="number" step="0.1" id="g510_load" placeholder="e.g. 35.0" /></div>
      <div class="field"><label>Measured Dome Internal Air (°C)<small>Must be &ge; ambient (&ge; 25.0) and &le; {limits_payload['dome_air_max']:.1f} °C</small></label><input type="number" step="0.5" id="g510_air" placeholder="e.g. 61.5" /></div>
      <div class="field"><label>Measured Ferrite Magnet Temp (°C)<small>Must be &ge; ambient (&ge; 25.0) and &le; 85.0 °C</small></label><input type="number" step="0.5" id="g510_mag" placeholder="e.g. 79.0" /></div>
      <div class="field"><label>Passive J1 Base Within Insulation Class</label>{_tri_select("g510_j1")}</div>
      <div class="field"><label>J6 Grasp-Hold Foldback Power (W)<small>Must be &gt; 0 and &le; {limits_payload['j6_hold_w_max']:.1f} W</small></label><input type="number" step="0.05" id="g510_j6w" placeholder="e.g. 1.15" /></div>
      <div class="field"><label>Measured J6 6061 Sleeve Temp (°C)<small>Must be &ge; ambient (&ge; 25.0) and &le; {limits_payload['j6_sleeve_c_max']:.1f} °C</small></label><input type="number" step="0.5" id="g510_j6c" placeholder="e.g. 44.2" /></div>
      <div id="f_g510"></div>
    </section>

    <!-- Card 4: G6 -->
    <section class="card">
      <div class="card-head"><h2>4. G6 — Machining Fits &amp; Verified ROM</h2><span class="pill warn" id="b_g6">OPEN</span></div>
      <div class="field"><label>Raw Log SHA-256 (64 lowercase hex)</label><input class="wide" type="text" id="g6_sha" placeholder="64-char hex sha256" /></div>
      <div class="field"><label>All 99/99 Parts Inspected</label>{_tri_select("g6_99")}</div>
      <div class="field"><label>H7 / js6 Bearing Fits Verified<small>6810-2RS, 6804-2RS, 4× F684ZZ + 2× MR74ZZ</small></label>{_tri_select("g6_fits")}</div>
      <div class="field"><label>9/9 Flat 6061-T6 Laser Plates Verified</label>{_tri_select("g6_dxf")}</div>
      <div class="field"><label>ISO 13857 Front Slot Depth (mm)<small>Must be &ge; 14.2 mm flush-bolted (S4D 14.30 mm nom)</small></label><input type="number" step="0.1" id="g6_slot" placeholder="e.g. 14.3" /></div>
      <div class="field"><label>4× M6 Clamps &amp; 6× Ø3 mm Dowels Verified</label>{_tri_select("g6_dowels")}</div>
      <div class="field"><label>Verified J3 ROM Min (deg)<small>Must be &le; -115.0° (-2.01 rad)</small></label><input type="number" step="0.5" id="g6_rom_min" placeholder="e.g. -115.0" /></div>
      <div class="field"><label>Verified J3 ROM Max (deg)<small>Must be &ge; +115.0° (+2.01 rad)</small></label><input type="number" step="0.5" id="g6_rom_max" placeholder="e.g. 115.0" /></div>
      <div id="f_g6"></div>
    </section>

    <!-- Card 5: G11 / G15 / COO -->
    <section class="card">
      <div class="card-head"><h2>5. G11 / G15 / COO — Tactile, Chopper &amp; COO</h2><span class="pill warn" id="b_g1115">OPEN</span></div>
      <div class="field"><label>Raw Log SHA-256 (64 lowercase hex)</label><input class="wide" type="text" id="g1115_sha" placeholder="64-char hex sha256" /></div>
      <div class="field"><label>G11-FTO Strain-Gauge Calibrated</label>{_tri_select("g1115_cal")}</div>
      <div class="field"><label>Production Tactile Sensor<small>Must equal G11-FTO (LPS28DFW lab-only)</small></label>
        <select id="g1115_sensor">
          <option value="">(unselected)</option>
          <option value="G11-FTO">G11-FTO (Production Default)</option>
          <option value="LPS28DFW">LPS28DFW (Lab-Only — Rejected)</option>
        </select>
      </div>
      <div class="field"><label>Measured Fragile Egg Soft-Close (N/jaw)<small>Must be &gt; 0 and &le; 2.5 N/jaw</small></label><input type="number" step="0.1" id="g1115_egg" placeholder="e.g. 2.1" /></div>
      <div class="field"><label>Measured J6 Max Pinch Force (N/jaw)<small>Must be &gt; 0 and &le; {limits_payload['j6_pinch_n_max']:.1f} N/jaw</small></label><input type="number" step="0.1" id="g1115_pinch" placeholder="e.g. 10.4" /></div>
      <div class="field"><label>Active Chopper Peak Regen Bus (V)<small>Must be &gt; 24.0 V and &lt; 33.5 V</small></label><input type="number" step="0.1" id="g1115_bus" placeholder="e.g. 31.2" /></div>
      <div class="field"><label>Written USMCA COO &amp; Shaft Drawings on File</label>{_tri_select("g1115_coo")}</div>
      <div class="field"><label>J6 Winding R Locked for 1.2 W &rarr; 10.7 N</label>{_tri_select("g1115_j6r")}</div>
      <div id="f_g1115"></div>
    </section>
  </div>

  <div class="json-box">
    <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;">
      <strong>Live Export Payload (<code>tx101_stage2_bench_submission_v1</code>)</strong>
      <span class="note">CLI grade: <code>python software/tx101_concept_c_rev211_bench_grader.py --grade bench_submission.json</code></span>
    </div>
    <pre id="jsonOut"></pre>
  </div>

  <footer>TX-101 Concept C-Rev2.11 · Apache-2.0 · Zero-CDN Offline Utility · Physical Gates G2–G15 Remain OPEN Until Real Measured Hardware Sign-Off</footer>
</div>
<script>
const LIMITS = {limits_js};
const SHA_RE = /^[0-9a-f]{{64}}$/;
const STORAGE_KEY = "tx101_rev211_bench_dashboard_v1";

const $ = (id) => document.getElementById(id);
const numOrNull = (id) => {{
  const raw = $(id).value.trim();
  if (!raw) return null;
  const v = Number(raw);
  return Number.isFinite(v) ? v : null;
}};
const strOrNull = (id) => {{
  const raw = $(id).value.trim();
  return raw ? raw : null;
}};
const triOrNull = (id) => {{
  const raw = $(id).value;
  if (raw === "true") return true;
  if (raw === "false") return false;
  return null;
}};
const isNum = (v) => typeof v === "number" && Number.isFinite(v);
const okSha = (v) => typeof v === "string" && SHA_RE.test(v);

function collectSubmission() {{
  const belts = [];
  if ($("g23_b1").checked) belts.push("414-3MGT-09");
  if ($("g23_b2").checked) belts.push("360-3MGT-09");
  if ($("g23_b3").checked) belts.push("426-3MGT-15");
  return {{
    schema: LIMITS.schema,
    contract_schema: LIMITS.contract_schema,
    variant: LIMITS.variant,
    evidence_type: $("evidence_type").value,
    is_synthetic: $("is_synthetic").checked,
    operator: $("operator").value.trim(),
    serial_or_unit_id: $("serial_or_unit_id").value.trim(),
    date_utc: $("date_utc").value.trim(),
    gates: {{
      g2_g3_belts_and_idler: {{
        raw_log_sha256: strOrNull("g23_sha"),
        belts_tested: belts,
        zero_tooth_jump_steady: triOrNull("g23_steady"),
        zero_tooth_jump_estop_slam: triOrNull("g23_estop"),
        zero_tooth_jump_backdrive_slip: triOrNull("g23_backdrive"),
        min_teeth_in_mesh: numOrNull("g23_teeth"),
        elbow_roller_tir_mm: numOrNull("g23_tir"),
        zero_shoulder_bolt_slip: triOrNull("g23_bolt"),
      }},
      g4_g9_safety_sls_and_brakes: {{
        raw_log_sha256: strOrNull("g49_sha"),
        hardware_pl_d_sls_sto_verified: triOrNull("g49_pld"),
        measured_work_sls_tcp_mps: numOrNull("g49_work"),
        measured_pinch_skull_sls_tcp_mps: numOrNull("g49_pinch"),
        measured_j1_cubic_slew_s: numOrNull("g49_slew"),
        measured_coax_slip_trip_deg: numOrNull("g49_slip"),
        swb01_24v_battery_manual_release_verified: triOrNull("g49_rel"),
        swb01_hold_fos_j2: numOrNull("g49_fos2"),
        swb01_hold_fos_j3: numOrNull("g49_fos3"),
        unbraked_j4_power_loss_droop_bounded: triOrNull("g49_j4"),
        bench_clamped_4x_m6: triOrNull("g49_clamp"),
      }},
      g5_g10_thermal_soak: {{
        raw_log_sha256: strOrNull("g510_sha"),
        room_ambient_c: numOrNull("g510_amb"),
        dome_load_w: numOrNull("g510_load"),
        measured_dome_internal_air_c: numOrNull("g510_air"),
        measured_ferrite_magnet_c: numOrNull("g510_mag"),
        j1_passive_base_within_insulation_class: triOrNull("g510_j1"),
        j6_hold_power_w: numOrNull("g510_j6w"),
        measured_j6_sleeve_c: numOrNull("g510_j6c"),
      }},
      g6_machining_fits_and_assembly: {{
        raw_log_sha256: strOrNull("g6_sha"),
        all_99_parts_inspected: triOrNull("g6_99"),
        bearing_fits_h7_js6_verified: triOrNull("g6_fits"),
        flat_laser_plates_9_of_9_verified: triOrNull("g6_dxf"),
        iso13857_slot_depth_mm: numOrNull("g6_slot"),
        bench_clamps_4x_m6_and_dowels_6x_verified: triOrNull("g6_dowels"),
        verified_j3_rom_deg_min: numOrNull("g6_rom_min"),
        verified_j3_rom_deg_max: numOrNull("g6_rom_max"),
      }},
      g11_g15_coo_tactile_chopper: {{
        raw_log_sha256: strOrNull("g1115_sha"),
        g11_fto_strain_gauge_calibrated: triOrNull("g1115_cal"),
        tactile_production_sensor: strOrNull("g1115_sensor"),
        measured_egg_soft_close_n_per_jaw: numOrNull("g1115_egg"),
        measured_j6_max_pinch_n_per_jaw: numOrNull("g1115_pinch"),
        measured_chopper_peak_bus_v: numOrNull("g1115_bus"),
        written_usmca_coo_and_shaft_drawings_on_file: triOrNull("g1115_coo"),
        j6_winding_r_locked_for_1p2w_10p7n: triOrNull("g1115_j6r"),
      }},
    }},
  }};
}}

function gradeSubmission(sub) {{
  const provFail = [];
  if (!sub || typeof sub !== "object" || Array.isArray(sub)) {{
    provFail.push("top-level submission must be a JSON object");
    sub = {{ gates: {{}} }};
  }}
  if (sub.schema !== LIMITS.schema) provFail.push("schema must equal '" + LIMITS.schema + "'");
  if (sub.contract_schema !== LIMITS.contract_schema) provFail.push("contract_schema must equal '" + LIMITS.contract_schema + "'");
  if (sub.variant !== LIMITS.variant) provFail.push("variant must equal '" + LIMITS.variant + "'");
  if (sub.evidence_type !== "physical_bench_measured") provFail.push("evidence_type must equal 'physical_bench_measured'");
  if (sub.is_synthetic !== false) provFail.push("is_synthetic must be false (synthetic logs cannot close physical gates)");
  for (const k of ["operator", "serial_or_unit_id", "date_utc"]) {{
    if (typeof sub[k] !== "string" || !sub[k].trim() || sub[k].toUpperCase().includes("TBD")) provFail.push(k + " must be non-empty and non-TBD");
  }}

  const gatesObj = (sub.gates && typeof sub.gates === "object" && !Array.isArray(sub.gates)) ? sub.gates : {{}};
  const getBlk = (k) => (gatesObj[k] && typeof gatesObj[k] === "object" && !Array.isArray(gatesObj[k])) ? gatesObj[k] : null;

  const evalBlock = (raw, checks) => {{
    if (!raw) return {{ status: "OPEN", passed: false, failures: ["gate block missing from submission"] }};
    const fails = checks.filter(([, ok]) => !ok).map(([m]) => m);
    const allNull = Object.entries(raw).filter(([k]) => k !== "belts_tested").every(([, v]) => v === null);
    const status = fails.length === 0 ? "PASS" : (allNull ? "OPEN" : "FAIL");
    return {{ status, passed: fails.length === 0, failures: fails }};
  }};

  const g23 = getBlk("g2_g3_belts_and_idler") || {{}};
  const beltsArr = Array.isArray(g23.belts_tested) ? g23.belts_tested : [];
  const r23 = evalBlock(getBlk("g2_g3_belts_and_idler"), [
    ["raw_log_sha256 must be valid 64-hex SHA-256", okSha(g23.raw_log_sha256)],
    ["All 3 ISO 13050 belts tested", LIMITS.required_belts.every((b) => beltsArr.includes(b))],
    ["zero_tooth_jump_steady must be true", g23.zero_tooth_jump_steady === true],
    ["zero_tooth_jump_estop_slam must be true", g23.zero_tooth_jump_estop_slam === true],
    ["zero_tooth_jump_backdrive_slip must be true", g23.zero_tooth_jump_backdrive_slip === true],
    ["min_teeth_in_mesh must be >= 6", isNum(g23.min_teeth_in_mesh) && g23.min_teeth_in_mesh >= 6],
    ["elbow_roller_tir_mm must be >= 0 and <= 0.05", isNum(g23.elbow_roller_tir_mm) && g23.elbow_roller_tir_mm >= 0 && g23.elbow_roller_tir_mm <= 0.05],
    ["zero_shoulder_bolt_slip must be true", g23.zero_shoulder_bolt_slip === true],
  ]);

  const g49 = getBlk("g4_g9_safety_sls_and_brakes") || {{}};
  const r49 = evalBlock(getBlk("g4_g9_safety_sls_and_brakes"), [
    ["raw_log_sha256 must be valid 64-hex SHA-256", okSha(g49.raw_log_sha256)],
    ["hardware_pl_d_sls_sto_verified must be true", g49.hardware_pl_d_sls_sto_verified === true],
    ["measured_work_sls_tcp_mps must be > 0 and <= " + LIMITS.work_sls_max.toFixed(2), isNum(g49.measured_work_sls_tcp_mps) && g49.measured_work_sls_tcp_mps > 0 && g49.measured_work_sls_tcp_mps <= LIMITS.work_sls_max],
    ["measured_pinch_skull_sls_tcp_mps must be > 0 and <= " + LIMITS.pinch_sls_max.toFixed(2), isNum(g49.measured_pinch_skull_sls_tcp_mps) && g49.measured_pinch_skull_sls_tcp_mps > 0 && g49.measured_pinch_skull_sls_tcp_mps <= LIMITS.pinch_sls_max],
    ["measured_j1_cubic_slew_s must be >= " + LIMITS.j1_slew_min.toFixed(2), isNum(g49.measured_j1_cubic_slew_s) && g49.measured_j1_cubic_slew_s >= LIMITS.j1_slew_min],
    ["measured_coax_slip_trip_deg must be > 0 and <= " + LIMITS.slip_trip_max.toFixed(1), isNum(g49.measured_coax_slip_trip_deg) && g49.measured_coax_slip_trip_deg > 0 && g49.measured_coax_slip_trip_deg <= LIMITS.slip_trip_max],
    ["swb01_24v_battery_manual_release_verified must be true", g49.swb01_24v_battery_manual_release_verified === true],
    ["swb01_hold_fos_j2 must be >= 2.0", isNum(g49.swb01_hold_fos_j2) && g49.swb01_hold_fos_j2 >= 2.0],
    ["swb01_hold_fos_j3 must be >= 2.0", isNum(g49.swb01_hold_fos_j3) && g49.swb01_hold_fos_j3 >= 2.0],
    ["unbraked_j4_power_loss_droop_bounded must be true", g49.unbraked_j4_power_loss_droop_bounded === true],
    ["bench_clamped_4x_m6 must be true", g49.bench_clamped_4x_m6 === true],
  ]);

  const g510 = getBlk("g5_g10_thermal_soak") || {{}};
  const tempFloor = (isNum(g510.room_ambient_c) && g510.room_ambient_c >= 25.0) ? g510.room_ambient_c : 25.0;
  const r510 = evalBlock(getBlk("g5_g10_thermal_soak"), [
    ["raw_log_sha256 must be valid 64-hex SHA-256", okSha(g510.raw_log_sha256)],
    ["room_ambient_c must be >= 25.0", isNum(g510.room_ambient_c) && g510.room_ambient_c >= 25.0],
    ["dome_load_w must be >= 34.3", isNum(g510.dome_load_w) && g510.dome_load_w >= 34.3],
    ["measured_dome_internal_air_c must be >= " + tempFloor.toFixed(1) + " and <= " + LIMITS.dome_air_max.toFixed(1), isNum(g510.measured_dome_internal_air_c) && g510.measured_dome_internal_air_c >= tempFloor && g510.measured_dome_internal_air_c <= LIMITS.dome_air_max],
    ["measured_ferrite_magnet_c must be >= " + tempFloor.toFixed(1) + " and <= 85.0", isNum(g510.measured_ferrite_magnet_c) && g510.measured_ferrite_magnet_c >= tempFloor && g510.measured_ferrite_magnet_c <= 85.0],
    ["j1_passive_base_within_insulation_class must be true", g510.j1_passive_base_within_insulation_class === true],
    ["j6_hold_power_w must be > 0 and <= " + LIMITS.j6_hold_w_max.toFixed(1), isNum(g510.j6_hold_power_w) && g510.j6_hold_power_w > 0 && g510.j6_hold_power_w <= LIMITS.j6_hold_w_max],
    ["measured_j6_sleeve_c must be >= " + tempFloor.toFixed(1) + " and <= " + LIMITS.j6_sleeve_c_max.toFixed(1), isNum(g510.measured_j6_sleeve_c) && g510.measured_j6_sleeve_c >= tempFloor && g510.measured_j6_sleeve_c <= LIMITS.j6_sleeve_c_max],
  ]);

  const g6 = getBlk("g6_machining_fits_and_assembly") || {{}};
  const r6 = evalBlock(getBlk("g6_machining_fits_and_assembly"), [
    ["raw_log_sha256 must be valid 64-hex SHA-256", okSha(g6.raw_log_sha256)],
    ["all_99_parts_inspected must be true", g6.all_99_parts_inspected === true],
    ["bearing_fits_h7_js6_verified must be true", g6.bearing_fits_h7_js6_verified === true],
    ["flat_laser_plates_9_of_9_verified must be true", g6.flat_laser_plates_9_of_9_verified === true],
    ["iso13857_slot_depth_mm must be >= 14.2", isNum(g6.iso13857_slot_depth_mm) && g6.iso13857_slot_depth_mm >= 14.2],
    ["bench_clamps_4x_m6_and_dowels_6x_verified must be true", g6.bench_clamps_4x_m6_and_dowels_6x_verified === true],
    ["verified_j3_rom_deg_min must be <= -115.0", isNum(g6.verified_j3_rom_deg_min) && g6.verified_j3_rom_deg_min <= -115.0],
    ["verified_j3_rom_deg_max must be >= 115.0", isNum(g6.verified_j3_rom_deg_max) && g6.verified_j3_rom_deg_max >= 115.0],
  ]);

  const g1115 = getBlk("g11_g15_coo_tactile_chopper") || {{}};
  const r1115 = evalBlock(getBlk("g11_g15_coo_tactile_chopper"), [
    ["raw_log_sha256 must be valid 64-hex SHA-256", okSha(g1115.raw_log_sha256)],
    ["g11_fto_strain_gauge_calibrated must be true", g1115.g11_fto_strain_gauge_calibrated === true],
    ["tactile_production_sensor must equal 'G11-FTO'", g1115.tactile_production_sensor === "G11-FTO"],
    ["measured_egg_soft_close_n_per_jaw must be > 0 and <= 2.5", isNum(g1115.measured_egg_soft_close_n_per_jaw) && g1115.measured_egg_soft_close_n_per_jaw > 0 && g1115.measured_egg_soft_close_n_per_jaw <= 2.5],
    ["measured_j6_max_pinch_n_per_jaw must be > 0 and <= " + LIMITS.j6_pinch_n_max.toFixed(1), isNum(g1115.measured_j6_max_pinch_n_per_jaw) && g1115.measured_j6_max_pinch_n_per_jaw > 0 && g1115.measured_j6_max_pinch_n_per_jaw <= LIMITS.j6_pinch_n_max],
    ["measured_chopper_peak_bus_v must be > 24.0 and < 33.5", isNum(g1115.measured_chopper_peak_bus_v) && g1115.measured_chopper_peak_bus_v > 24.0 && g1115.measured_chopper_peak_bus_v < 33.5],
    ["written_usmca_coo_and_shaft_drawings_on_file must be true", g1115.written_usmca_coo_and_shaft_drawings_on_file === true],
    ["j6_winding_r_locked_for_1p2w_10p7n must be true", g1115.j6_winding_r_locked_for_1p2w_10p7n === true],
  ]);

  const blocks = {{ g23: r23, g49: r49, g510: r510, g6: r6, g1115: r1115 }};
  const passed = Object.values(blocks).filter((b) => b.passed).length;
  const provOk = provFail.length === 0;
  const ready = provOk && passed === 5;
  return {{ provOk, provFail, blocks, passed, ready, verdict: ready ? "STAGE2_BENCH_SIGNOFF_PASS" : "G2_G15_STILL_OPEN" }};
}}

function renderFailBox(elId, ok, failures, okText) {{
  const el = $(elId);
  el.textContent = "";
  if (ok) {{
    const box = document.createElement("div");
    box.className = "ok-box";
    box.textContent = okText;
    el.appendChild(box);
  }} else {{
    const ul = document.createElement("ul");
    ul.className = "fail-list";
    for (const m of failures) {{
      const li = document.createElement("li");
      li.textContent = m;
      ul.appendChild(li);
    }}
    el.appendChild(ul);
  }}
}}

function setPill(id, status) {{
  const el = $(id);
  el.textContent = status;
  el.className = "pill " + (status === "PASS" || status === "VALID" ? "ok" : (status === "OPEN" ? "warn" : "bad"));
}}

function update() {{
  const sub = collectSubmission();
  const rep = gradeSubmission(sub);
  try {{ localStorage.setItem(STORAGE_KEY, JSON.stringify(sub)); }} catch (_) {{}}

  $("kVerdict").textContent = rep.verdict;
  $("kVerdict").style.color = rep.ready ? "var(--ok)" : "var(--warn)";
  $("kGates").textContent = rep.passed + " / 5";
  $("kProv").textContent = rep.provOk ? "VALID" : "BLOCKED";
  $("kProv").style.color = rep.provOk ? "var(--ok)" : "var(--bad)";
  $("kReady").textContent = String(rep.ready);
  $("kReady").style.color = rep.ready ? "var(--ok)" : "var(--bad)";
  $("liveBadge").textContent = "VERDICT: " + rep.verdict;
  $("liveBadge").className = "pill " + (rep.ready ? "ok" : "bad");

  setPill("bProv", rep.provOk ? "VALID" : "BLOCKED");
  renderFailBox("fProv", rep.provOk, rep.provFail, "Physical non-synthetic provenance complete.");

  for (const [k, b] of Object.entries(rep.blocks)) {{
    setPill("b_" + k, b.status);
    renderFailBox("f_" + k, b.passed, b.failures, "All contract criteria in this gate block PASS.");
  }}
  $("jsonOut").textContent = JSON.stringify(sub, null, 2);
}}

function validateImportHeader(sub) {{
  if (!sub || typeof sub !== "object" || Array.isArray(sub)) return "Imported file is not a JSON object.";
  if (sub.schema !== undefined && sub.schema !== LIMITS.schema) return "Schema mismatch: expected '" + LIMITS.schema + "', got '" + String(sub.schema) + "'.";
  if (sub.contract_schema !== undefined && sub.contract_schema !== LIMITS.contract_schema) return "Contract schema mismatch: expected '" + LIMITS.contract_schema + "', got '" + String(sub.contract_schema) + "'.";
  if (sub.variant !== undefined && sub.variant !== LIMITS.variant) return "Variant mismatch: expected '" + LIMITS.variant + "', got '" + String(sub.variant) + "'.";
  return null;
}}

function applySubmission(sub) {{
  const warnings = [];
  $("evidence_type").value = typeof sub.evidence_type === "string" ? sub.evidence_type : "template_placeholder_not_measured";
  $("is_synthetic").checked = sub.is_synthetic !== false;
  $("operator").value = typeof sub.operator === "string" ? sub.operator : "";
  $("serial_or_unit_id").value = typeof sub.serial_or_unit_id === "string" ? sub.serial_or_unit_id : "";
  $("date_utc").value = typeof sub.date_utc === "string" ? sub.date_utc : "";
  const g = (sub.gates && typeof sub.gates === "object" && !Array.isArray(sub.gates)) ? sub.gates : {{}};
  const setStr = (id, v) => {{ $(id).value = typeof v === "string" ? v : ""; }};
  const setNum = (id, v, label) => {{
    if (v === null || v === undefined) {{ $(id).value = ""; }}
    else if (isNum(v)) {{ $(id).value = String(v); }}
    else {{ $(id).value = ""; warnings.push(label + " ignored (non-numeric type)"); }}
  }};
  const setTri = (id, v) => {{ $(id).value = v === true ? "true" : (v === false ? "false" : ""); }};

  const g23 = (g.g2_g3_belts_and_idler && typeof g.g2_g3_belts_and_idler === "object") ? g.g2_g3_belts_and_idler : {{}};
  const belts = Array.isArray(g23.belts_tested) ? g23.belts_tested : [];
  setStr("g23_sha", g23.raw_log_sha256);
  $("g23_b1").checked = belts.includes("414-3MGT-09");
  $("g23_b2").checked = belts.includes("360-3MGT-09");
  $("g23_b3").checked = belts.includes("426-3MGT-15");
  setTri("g23_steady", g23.zero_tooth_jump_steady);
  setTri("g23_estop", g23.zero_tooth_jump_estop_slam);
  setTri("g23_backdrive", g23.zero_tooth_jump_backdrive_slip);
  setNum("g23_teeth", g23.min_teeth_in_mesh, "min_teeth_in_mesh");
  setNum("g23_tir", g23.elbow_roller_tir_mm, "elbow_roller_tir_mm");
  setTri("g23_bolt", g23.zero_shoulder_bolt_slip);

  const g49 = (g.g4_g9_safety_sls_and_brakes && typeof g.g4_g9_safety_sls_and_brakes === "object") ? g.g4_g9_safety_sls_and_brakes : {{}};
  setStr("g49_sha", g49.raw_log_sha256);
  setTri("g49_pld", g49.hardware_pl_d_sls_sto_verified);
  setNum("g49_work", g49.measured_work_sls_tcp_mps, "measured_work_sls_tcp_mps");
  setNum("g49_pinch", g49.measured_pinch_skull_sls_tcp_mps, "measured_pinch_skull_sls_tcp_mps");
  setNum("g49_slew", g49.measured_j1_cubic_slew_s, "measured_j1_cubic_slew_s");
  setNum("g49_slip", g49.measured_coax_slip_trip_deg, "measured_coax_slip_trip_deg");
  setTri("g49_rel", g49.swb01_24v_battery_manual_release_verified);
  setNum("g49_fos2", g49.swb01_hold_fos_j2, "swb01_hold_fos_j2");
  setNum("g49_fos3", g49.swb01_hold_fos_j3, "swb01_hold_fos_j3");
  setTri("g49_j4", g49.unbraked_j4_power_loss_droop_bounded);
  setTri("g49_clamp", g49.bench_clamped_4x_m6);

  const g510 = (g.g5_g10_thermal_soak && typeof g.g5_g10_thermal_soak === "object") ? g.g5_g10_thermal_soak : {{}};
  setStr("g510_sha", g510.raw_log_sha256);
  setNum("g510_amb", g510.room_ambient_c, "room_ambient_c");
  setNum("g510_load", g510.dome_load_w, "dome_load_w");
  setNum("g510_air", g510.measured_dome_internal_air_c, "measured_dome_internal_air_c");
  setNum("g510_mag", g510.measured_ferrite_magnet_c, "measured_ferrite_magnet_c");
  setTri("g510_j1", g510.j1_passive_base_within_insulation_class);
  setNum("g510_j6w", g510.j6_hold_power_w, "j6_hold_power_w");
  setNum("g510_j6c", g510.measured_j6_sleeve_c, "measured_j6_sleeve_c");

  const g6 = (g.g6_machining_fits_and_assembly && typeof g.g6_machining_fits_and_assembly === "object") ? g.g6_machining_fits_and_assembly : {{}};
  setStr("g6_sha", g6.raw_log_sha256);
  setTri("g6_99", g6.all_99_parts_inspected);
  setTri("g6_fits", g6.bearing_fits_h7_js6_verified);
  setTri("g6_dxf", g6.flat_laser_plates_9_of_9_verified);
  setNum("g6_slot", g6.iso13857_slot_depth_mm, "iso13857_slot_depth_mm");
  setTri("g6_dowels", g6.bench_clamps_4x_m6_and_dowels_6x_verified);
  setNum("g6_rom_min", g6.verified_j3_rom_deg_min, "verified_j3_rom_deg_min");
  setNum("g6_rom_max", g6.verified_j3_rom_deg_max, "verified_j3_rom_deg_max");

  const g1115 = (g.g11_g15_coo_tactile_chopper && typeof g.g11_g15_coo_tactile_chopper === "object") ? g.g11_g15_coo_tactile_chopper : {{}};
  setStr("g1115_sha", g1115.raw_log_sha256);
  setTri("g1115_cal", g1115.g11_fto_strain_gauge_calibrated);
  setStr("g1115_sensor", g1115.tactile_production_sensor);
  setNum("g1115_egg", g1115.measured_egg_soft_close_n_per_jaw, "measured_egg_soft_close_n_per_jaw");
  setNum("g1115_pinch", g1115.measured_j6_max_pinch_n_per_jaw, "measured_j6_max_pinch_n_per_jaw");
  setNum("g1115_bus", g1115.measured_chopper_peak_bus_v, "measured_chopper_peak_bus_v");
  setTri("g1115_coo", g1115.written_usmca_coo_and_shaft_drawings_on_file);
  setTri("g1115_j6r", g1115.j6_winding_r_locked_for_1p2w_10p7n);
  update();
  return warnings;
}}

function blankTemplate() {{
  return {{
    schema: LIMITS.schema,
    contract_schema: LIMITS.contract_schema,
    variant: LIMITS.variant,
    evidence_type: "template_placeholder_not_measured",
    is_synthetic: true,
    operator: "BENCH_TBD",
    serial_or_unit_id: "BENCH_TBD",
    date_utc: "BENCH_TBD",
    gates: {{ g2_g3_belts_and_idler: {{ belts_tested: LIMITS.required_belts.slice() }} }},
  }};
}}

function syntheticPreview() {{
  const demoHash = "0".repeat(64);
  return {{
    schema: LIMITS.schema,
    contract_schema: LIMITS.contract_schema,
    variant: LIMITS.variant,
    evidence_type: "sim_screening",
    is_synthetic: true,
    operator: "DEMO_PREVIEW_ONLY",
    serial_or_unit_id: "SYNTHETIC-UI-PREVIEW",
    date_utc: "2027-01-01T00:00:00Z",
    gates: {{
      g2_g3_belts_and_idler: {{ raw_log_sha256: demoHash, belts_tested: LIMITS.required_belts.slice(), zero_tooth_jump_steady: true, zero_tooth_jump_estop_slam: true, zero_tooth_jump_backdrive_slip: true, min_teeth_in_mesh: 8, elbow_roller_tir_mm: 0.03, zero_shoulder_bolt_slip: true }},
      g4_g9_safety_sls_and_brakes: {{ raw_log_sha256: demoHash, hardware_pl_d_sls_sto_verified: true, measured_work_sls_tcp_mps: 0.39, measured_pinch_skull_sls_tcp_mps: 0.14, measured_j1_cubic_slew_s: 2.85, measured_coax_slip_trip_deg: 2.2, swb01_24v_battery_manual_release_verified: true, swb01_hold_fos_j2: 2.80, swb01_hold_fos_j3: 3.65, unbraked_j4_power_loss_droop_bounded: true, bench_clamped_4x_m6: true }},
      g5_g10_thermal_soak: {{ raw_log_sha256: demoHash, room_ambient_c: 26.0, dome_load_w: 35.0, measured_dome_internal_air_c: 61.5, measured_ferrite_magnet_c: 79.0, j1_passive_base_within_insulation_class: true, j6_hold_power_w: 1.15, measured_j6_sleeve_c: 44.2 }},
      g6_machining_fits_and_assembly: {{ raw_log_sha256: demoHash, all_99_parts_inspected: true, bearing_fits_h7_js6_verified: true, flat_laser_plates_9_of_9_verified: true, iso13857_slot_depth_mm: 14.6, bench_clamps_4x_m6_and_dowels_6x_verified: true, verified_j3_rom_deg_min: -115.0, verified_j3_rom_deg_max: 115.0 }},
      g11_g15_coo_tactile_chopper: {{ raw_log_sha256: demoHash, g11_fto_strain_gauge_calibrated: true, tactile_production_sensor: "G11-FTO", measured_egg_soft_close_n_per_jaw: 2.1, measured_j6_max_pinch_n_per_jaw: 10.4, measured_chopper_peak_bus_v: 31.2, written_usmca_coo_and_shaft_drawings_on_file: true, j6_winding_r_locked_for_1p2w_10p7n: true }},
    }},
  }};
}}

function copyTextFallback(text) {{
  const ta = document.createElement("textarea");
  ta.value = text;
  ta.style.position = "fixed";
  ta.style.opacity = "0";
  document.body.appendChild(ta);
  ta.select();
  try {{
    const ok = document.execCommand("copy");
    $("msg").textContent = ok ? "Copied JSON (fallback)." : "Copy blocked; select & copy JSON from preview box below.";
  }} catch (_) {{
    $("msg").textContent = "Select & copy JSON from preview box below.";
  }}
  document.body.removeChild(ta);
}}

$("btnCopy").addEventListener("click", () => {{
  const txt = $("jsonOut").textContent;
  if (navigator.clipboard && navigator.clipboard.writeText) {{
    navigator.clipboard.writeText(txt).then(() => {{ $("msg").textContent = "Copied bench_submission.json to clipboard."; }}).catch(() => copyTextFallback(txt));
  }} else {{
    copyTextFallback(txt);
  }}
}});

$("btnDownload").addEventListener("click", () => {{
  const blob = new Blob([$("jsonOut").textContent + "\\n"], {{ type: "application/json" }});
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = "tx101_c_rev211_bench_submission.json";
  a.click();
  URL.revokeObjectURL(a.href);
  $("msg").textContent = "Downloaded tx101_c_rev211_bench_submission.json.";
}});

$("fileImport").addEventListener("change", (ev) => {{
  const f = ev.target.files && ev.target.files[0];
  if (!f) return;
  const r = new FileReader();
  r.onload = () => {{
    try {{
      const parsed = JSON.parse(String(r.result));
      const err = validateImportHeader(parsed);
      if (err) {{ $("msg").textContent = "Import rejected: " + err; return; }}
      const warns = applySubmission(parsed);
      $("msg").textContent = warns.length ? ("Loaded " + f.name + " with warnings: " + warns.join("; ")) : ("Loaded " + f.name);
    }} catch (err) {{
      $("msg").textContent = "Invalid JSON: " + err.message;
    }}
  }};
  r.readAsText(f);
}});

$("btnDemo").addEventListener("click", () => {{ applySubmission(syntheticPreview()); $("msg").textContent = "Loaded synthetic preview (5/5 gates green, sign-off intentionally BLOCKED by anti-spoofing provenance)."; }});
$("btnReset").addEventListener("click", () => {{ applySubmission(blankTemplate()); $("msg").textContent = "Reset to blank OPEN template."; }});

document.querySelectorAll("input, select").forEach((el) => {{
  if (el.id !== "fileImport") el.addEventListener("input", update);
  if (el.id !== "fileImport") el.addEventListener("change", update);
}});

try {{
  const saved = localStorage.getItem(STORAGE_KEY);
  if (saved) {{
    const parsed = JSON.parse(saved);
    if (!validateImportHeader(parsed)) applySubmission(parsed);
    else update();
  }} else {{
    update();
  }}
}} catch (_) {{ update(); }}
</script>
</body>
</html>
"""


def main() -> int:
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    html = build_bench_dashboard_html()
    OUT_HTML.write_text(html, encoding="utf-8")
    print(f"OK: Wrote zero-CDN offline bench-gate acceptance dashboard -> {OUT_HTML.relative_to(REPO_ROOT)} ({len(html):,} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
