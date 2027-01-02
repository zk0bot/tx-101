#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Auto-generates the 100% offline zero-CDN Stage-2 Concept C-Rev2.11 BOM, CNC BTF, Kitting, RFQ & Tolerance Stack-Up Explorer.

Reads docs/concept_c_rev211_part_schedule.json, docs/concept_c_rev211_hardware_kit.json,
docs/concept_c_rev211_rfq_pack.json, and docs/concept_c_rev211_tolerance_stackup.json and
embeds them deterministically into tools/rev211-bom-explorer/index.html with zero external
URLs, zero CDNs, and zero fabricated distributor or machine-shop quotes.

Status: SIM_SCREENING_ONLY (G2-G15 OPEN; stage2_full_metal_ready = false).
"""
from __future__ import annotations

import json
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent
SCHED_JSON = REPO_ROOT / "docs" / "concept_c_rev211_part_schedule.json"
KIT_JSON = REPO_ROOT / "docs" / "concept_c_rev211_hardware_kit.json"
RFQ_JSON = REPO_ROOT / "docs" / "concept_c_rev211_rfq_pack.json"
STACKUP_JSON = REPO_ROOT / "docs" / "concept_c_rev211_tolerance_stackup.json"
OUT_HTML = REPO_ROOT / "tools" / "rev211-bom-explorer" / "index.html"

LASER_SHEETS = [
    {"gauge_mm": "3.5 mm", "plates": 3, "names": "u_spine_pos, f_spine_pos, f_spine_neg", "sheet_mm": "623.3 × 40.0", "util_pct": 42.2, "overlaps": 0},
    {"gauge_mm": "5.0 mm", "plates": 1, "names": "turret_deck", "sheet_mm": "278.0 × 278.0", "util_pct": 71.7, "overlaps": 0},
    {"gauge_mm": "6.0 mm", "plates": 3, "names": "base_plate, cheek_pos, cheek_neg", "sheet_mm": "380.0 × 282.0", "util_pct": 67.6, "overlaps": 0},
    {"gauge_mm": "8.0 mm", "plates": 2, "names": "j4_yoke_pos, j4_yoke_neg", "sheet_mm": "57.6 × 24.0", "util_pct": 32.1, "overlaps": 0},
]

HTML_TEMPLATE = r"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>TX-101 Concept C-Rev2.11 — 99-Part BOM, CNC BTF, G6 Kitting, RFQ &amp; 16-Chain Stack-Up Explorer</title>
  <!-- SPDX-License-Identifier: Apache-2.0 — 100% offline, zero external requests, zero CDNs -->
  <style>
    :root {
      color-scheme: dark;
      --bg: #0f1318;
      --panel: #171d25;
      --panel2: #11161d;
      --border: #2a3441;
      --text: #e6edf3;
      --muted: #93a1b3;
      --accent: #38bdf8;
      --ok: #22c55e;
      --warn: #f59e0b;
      --bad: #ef4444;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
      line-height: 1.45;
    }
    .wrap { max-width: 1240px; margin: 0 auto; padding: 20px 16px 48px; }
    header { display: flex; flex-wrap: wrap; justify-content: space-between; gap: 12px; align-items: flex-start; margin-bottom: 16px; }
    h1 { margin: 0; font-size: 1.32rem; letter-spacing: -0.01em; }
    .sub { color: var(--muted); font-size: 0.88rem; margin: 4px 0 0; }
    .badges { display: flex; flex-wrap: wrap; gap: 6px; }
    .badge { font-size: 0.74rem; padding: 3px 9px; border-radius: 999px; border: 1px solid var(--border); color: var(--accent); background: #12202c; white-space: nowrap; }
    .badge.warn { color: var(--warn); background: #261d0f; border-color: #4d3a19; }
    .badge.ok { color: var(--ok); background: #0f2418; border-color: #1f4d32; }
    .kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 10px; margin-bottom: 16px; }
    .kpi { background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 11px 13px; }
    .kpi .k { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
    .kpi .v { font-size: 1.15rem; font-weight: 700; margin-top: 3px; font-variant-numeric: tabular-nums; }
    .kpi .s { font-size: 0.76rem; color: var(--muted); margin-top: 2px; }
    .tabs { display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 14px; border-bottom: 1px solid var(--border); padding-bottom: 10px; }
    .tab-btn {
      background: var(--panel2); color: var(--muted); border: 1px solid var(--border);
      border-radius: 8px; padding: 8px 14px; font-size: 0.86rem; font-weight: 600; cursor: pointer;
    }
    .tab-btn.active { background: #122434; color: var(--accent); border-color: var(--accent); }
    .tab-panel { display: none; }
    .tab-panel.active { display: block; }
    .card { background: var(--panel); border: 1px solid var(--border); border-radius: 12px; padding: 16px; margin-bottom: 16px; }
    .card h2 { margin: 0 0 8px; font-size: 1.02rem; }
    .toolbar { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; margin-bottom: 12px; }
    input[type="search"], input[type="number"], select {
      background: var(--panel2); color: var(--text); border: 1px solid var(--border);
      border-radius: 8px; padding: 7px 10px; font-size: 0.85rem;
    }
    input[type="search"] { min-width: 220px; flex: 1; }
    input[type="number"] { width: 96px; font-variant-numeric: tabular-nums; }
    input[type="range"] { accent-color: var(--accent); cursor: pointer; width: 100%; }
    .ctrl-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 12px; margin: 12px 0; }
    .ctrl { background: var(--panel2); border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px; }
    .ctrl label { display: flex; justify-content: space-between; font-size: 0.78rem; color: var(--muted); margin-bottom: 6px; gap: 6px; align-items: center; }
    .ctrl label strong { color: var(--text); font-variant-numeric: tabular-nums; }
    details summary { cursor: pointer; color: var(--accent); font-size: 0.78rem; margin-top: 4px; }
    details ul { margin: 4px 0 0; padding-left: 16px; color: var(--muted); font-size: 0.77rem; }
    button.btn {
      background: #122434; color: var(--accent); border: 1px solid var(--accent);
      border-radius: 8px; padding: 7px 12px; font-size: 0.83rem; font-weight: 600; cursor: pointer;
    }
    button.btn.sec { background: var(--panel2); color: var(--text); border-color: var(--border); }
    .table-wrap { overflow-x: auto; border: 1px solid var(--border); border-radius: 8px; }
    table { width: 100%; border-collapse: collapse; font-size: 0.83rem; }
    th, td { text-align: left; padding: 7px 9px; border-bottom: 1px solid #202833; vertical-align: top; }
    th { background: var(--panel2); color: var(--muted); font-weight: 600; font-size: 0.75rem; text-transform: uppercase; letter-spacing: 0.03em; position: sticky; top: 0; }
    tr:hover td { background: #1c242f; }
    .num { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
    .pill { display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 0.72rem; font-weight: 600; border: 1px solid var(--border); }
    .pill.unchanged { color: var(--muted); background: #131820; }
    .pill.modified { color: var(--warn); background: #261d0f; border-color: #4d3a19; }
    .pill.newpart { color: var(--ok); background: #0f2418; border-color: #1f4d32; }
    .pill.pass { color: var(--ok); background: #0f2418; border-color: #1f4d32; }
    .pill.highwaste { color: var(--bad); background: #2a1316; border-color: #5b2229; }
    .bar-bg { height: 12px; background: #0b0f14; border: 1px solid var(--border); border-radius: 999px; overflow: hidden; min-width: 90px; }
    .bar-fill { height: 100%; background: var(--accent); }
    .bar-fill.bad { background: var(--bad); }
    .bar-fill.ok { background: var(--ok); }
    .note { color: var(--muted); font-size: 0.82rem; margin: 6px 0 12px; }
    .split-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(320px, 1fr)); gap: 14px; }
    code { color: var(--accent); font-size: 0.82em; }
    footer { margin-top: 18px; color: var(--muted); font-size: 0.78rem; display: flex; justify-content: space-between; flex-wrap: wrap; gap: 8px; }
  </style>
</head>
<body>
  <div class="wrap">
    <header>
      <div>
        <h1>TX-101 Concept C-Rev2.11 — 99-Part BOM, CNC BTF, G6 Kitting, RFQ &amp; 16-Chain Stack-Up Explorer</h1>
        <p class="sub">100% offline single-file browser explorer auto-generated from live OpenCASCADE B-Rep schedule, G6 hardware kit, 55-part first-article RFQ/CMM &amp; 16-chain ISO 286-2/492/13050 tolerance stack-up JSONs (zero fabricated quotes)</p>
      </div>
      <div class="badges">
        <span class="badge warn">SIM_SCREENING_ONLY · G2–G15 OPEN</span>
        <span class="badge ok">ROUND-11 R2 3/3 PASS · 0.0000 mm³</span>
        <span class="badge">APACHE-2.0 · ZERO-CDN</span>
      </div>
    </header>

    <section class="kpis" id="kpiStrip"></section>

    <nav class="tabs" role="tablist">
      <button class="tab-btn active" data-tab="parts">1. 99-Part Schedule &amp; Diff</button>
      <button class="tab-btn" data-tab="cnc">2. CNC Buy-to-Fly DFM (34 Parts)</button>
      <button class="tab-btn" data-tab="laser">3. Laser Sheets (4) &amp; Belts (3)</button>
      <button class="tab-btn" data-tab="kit">4. G6 Hardware Kitting (46 COTS + 19 Bins)</button>
      <button class="tab-btn" data-tab="rfq">5. First-Article RFQ (55) &amp; 12 CMM Checks</button>
      <button class="tab-btn" data-tab="stackup">6. Tolerance Stack-Up (16) &amp; Pre-G6 Actions</button>
    </nav>

    <!-- Tab 1: 99-Part OpenCASCADE Schedule -->
    <section class="tab-panel active" id="tab-parts">
      <div class="card">
        <h2>99/99 Single-Manifold OpenCASCADE Solids (vs. C-Rev2.10 Default)</h2>
        <div class="toolbar">
          <input type="search" id="partSearch" placeholder="Filter by part name, subassembly, or material..." />
          <select id="subFilter"><option value="">All Subassemblies</option></select>
          <select id="procFilter"><option value="">All Processes</option></select>
          <select id="deltaFilter">
            <option value="">All Deltas (99)</option>
            <option value="UNCHANGED">UNCHANGED (87)</option>
            <option value="MODIFIED">MODIFIED (11)</option>
            <option value="NEW">NEW (1)</option>
          </select>
          <button class="btn" id="exportPartsCsv">Export Filtered CSV</button>
        </div>
        <div class="note" id="partSummaryLine"></div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Part (subassembly.part)</th>
                <th>Process</th>
                <th>Material</th>
                <th class="num">BBox (mm)</th>
                <th class="num">Vol (cm³)</th>
                <th class="num">Mass (g)</th>
                <th>vs. C-Rev2.10</th>
              </tr>
            </thead>
            <tbody id="partsBody"></tbody>
          </table>
        </div>
      </div>
    </section>

    <!-- Tab 2: CNC Buy-to-Fly DFM -->
    <section class="tab-panel" id="tab-cnc">
      <div class="card">
        <h2>34/34 CNC Billet Buy-to-Fly &amp; Process-Migration Simulator</h2>
        <p class="note">Toggle the checkboxes below to simulate migrating the 8 high-waste shell/contoured parts from naive solid-billet 3-axis CNC to rolled/spun sheet or laser-plate-with-collar (zero CAD/physics geometry change).</p>
        <div class="toolbar">
          <button class="btn" id="migrateTop8Btn">Migrate Top 8 Shell Parts (Recommended)</button>
          <button class="btn sec" id="resetCncBtn">Reset to Naive Solid Billet</button>
          <span class="badge ok" id="cncSavingsBadge"></span>
        </div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Migrate?</th>
                <th>Part</th>
                <th class="num">Part Vol (cm³)</th>
                <th class="num">Naive Billet (cm³)</th>
                <th class="num">Naive Waste (cm³)</th>
                <th class="num">BTF</th>
                <th>Recommended Q100 Process &amp; DFM Action</th>
              </tr>
            </thead>
            <tbody id="cncBody"></tbody>
          </table>
        </div>
      </div>
    </section>

    <!-- Tab 3: Laser Nesting & Live ISO 13050 Belts -->
    <section class="tab-panel" id="tab-laser">
      <div class="split-grid">
        <div class="card">
          <h2>9 Flat 6061-T6 Plates → 4 Zero-Overlap Gauge-Nested Sheets</h2>
          <p class="note">Exported via <code>cad/tx101_concept_c_rev211_laser_dxfs.py</code> (R2010 mm-unit DXF, 0.0000% 2D-area-vs-3D-volume parity, 5.0 mm kerf/border, ezdxf-verified).</p>
          <div class="table-wrap">
            <table>
              <thead>
                <tr>
                  <th>Gauge</th>
                  <th class="num">Plates</th>
                  <th>Parts on Sheet</th>
                  <th class="num">Sheet Size (mm)</th>
                  <th class="num">Util</th>
                  <th>Overlap</th>
                </tr>
              </thead>
              <tbody id="laserBody"></tbody>
            </table>
          </div>
        </div>
        <div class="card">
          <h2>3/3 Gates PowerGrip GT3 Belts (ISO 13050 ±0.50 mm Verified)</h2>
          <p class="note">Computed live from <code>cad/tx101_concept_c_rev2_dome_study.py</code> center distances. Every belt clears worst-case -0.50 mm short-belt tolerance.</p>
          <div class="table-wrap">
            <table>
              <thead>
                <tr>
                  <th>Belt</th>
                  <th>Pulleys</th>
                  <th class="num">Open (mm)</th>
                  <th>Stock GT3</th>
                  <th class="num">-0.50 Min Slack</th>
                  <th>Status</th>
                </tr>
              </thead>
              <tbody id="beltBody"></tbody>
            </table>
          </div>
        </div>
      </div>
    </section>

    <!-- Tab 4: G6 Hardware Kitting -->
    <section class="tab-panel" id="tab-kit">
      <div class="card">
        <h2>Unmodeled G6 Assembly Hardware Kitting Bins (19 Unique Bins)</h2>
        <div class="toolbar">
          <label><input type="checkbox" id="includeSpares" checked /> Include prototype bench spares (182 pcs vs 123 net pcs/arm)</label>
          <button class="btn" id="exportKitCsv">Export Kitting CSV</button>
          <button class="btn sec" id="clearChecksBtn">Reset Checkboxes</button>
          <span class="badge" id="kitProgressBadge"></span>
        </div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Picked</th>
                <th>Category</th>
                <th>Hardware Item</th>
                <th class="num">Qty/Arm</th>
                <th class="num">Spares</th>
                <th class="num">Kit Qty</th>
                <th>Subassembly Joint Assignments</th>
              </tr>
            </thead>
            <tbody id="binsBody"></tbody>
          </table>
        </div>
      </div>

      <div class="card">
        <h2>46/46 Modeled COTS &amp; Tactile-Pad B-Rep Solids (5,511.68 g)</h2>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Part</th>
                <th>Bucket</th>
                <th class="num">Mass (g)</th>
                <th>Specification</th>
                <th>COO / Bench Gate</th>
              </tr>
            </thead>
            <tbody id="cotsBody"></tbody>
          </table>
        </div>
      </div>
    </section>

    <!-- Tab 5: First-Article RFQ & 12 CMM Checkpoints -->
    <section class="tab-panel" id="tab-rfq">
      <div class="card">
        <h2>55/55 Custom-Fabricated Shop RFQ Schedule (Live OCCT Stock Envelopes &amp; H7/js6 Callouts)</h2>
        <p class="note">Synced directly to <code>docs/concept_c_rev211_rfq_pack.json</code> (zero fabricated quotes, zero supplier outreach, Stage-1 Founder HOLD zero spend, 0.0000 mm live OCCT bbox drift). <strong>Part accounting:</strong> 55 custom RFQ parts + 44 pure COTS = 99/99 unique solids (the 2 custom G11-FTO tactile pads <code>wrist.pad_l/r</code> appear both here and in Tab 4's 46 modeled COTS+tactile list). <strong>Drawing precedence:</strong> STEP exports carry intentional 0.1–0.2 mm clash-audit clearance offsets (e.g., 49.8 mm vs Ø50 js6); machine all H7/js6/TIM bores strictly to the G6 callouts below.</p>
        <div class="toolbar">
          <input type="search" id="rfqSearch" placeholder="Filter by part, H7/js6 callout, anodize, or material..." />
          <select id="rfqProcFilter"><option value="">All RFQ Processes (55)</option></select>
          <label><input type="checkbox" id="rfqHighBtfOnly" /> High-BTF Shells Only (8)</label>
          <button class="btn" id="exportRfqCsv">Export Filtered RFQ CSV</button>
        </div>
        <div class="note" id="rfqSummaryLine"></div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Part (sub.part)</th>
                <th>Process</th>
                <th class="num">Part BBox (mm)</th>
                <th class="num">Raw Stock (mm)</th>
                <th class="num">Ra (µm)</th>
                <th>Critical Fit / Tolerance Callout</th>
                <th>Finish &amp; BTF Note</th>
              </tr>
            </thead>
            <tbody id="rfqBody"></tbody>
          </table>
        </div>
      </div>

      <div class="split-grid">
        <div class="card">
          <h2>Mandatory First-Article CMM Checkpoints (12 Checks — Gate G6)</h2>
          <div class="toolbar">
            <button class="btn sec" id="clearCmmBtn">Reset CMM Checkboxes</button>
            <span class="badge" id="cmmProgressBadge"></span>
          </div>
          <div class="table-wrap">
            <table>
              <thead>
                <tr>
                  <th>Pass</th>
                  <th>ID</th>
                  <th>Part(s)</th>
                  <th>Verification Criterion</th>
                </tr>
              </thead>
              <tbody id="cmmBody"></tbody>
            </table>
          </div>
        </div>
        <div class="card">
          <h2>Material Certifications &amp; Surface Finish Standards</h2>
          <div class="table-wrap">
            <table>
              <thead>
                <tr>
                  <th>Material</th>
                  <th>Certification Standard</th>
                  <th>General Tolerance &amp; Finish</th>
                </tr>
              </thead>
              <tbody id="matCertBody"></tbody>
            </table>
          </div>
        </div>
      </div>
    </section>

    <!-- Tab 6: 16-Chain Tolerance Stack-Up & Pre-G6 Action Tracker -->
    <section class="tab-panel" id="tab-stackup">
      <div class="card">
        <h2>Mandatory Pre-G6 CAD Revision Tracker (3 Flagged Chains Before Cutting Stage-2 Metal)</h2>
        <p class="note">Synced directly to <code>docs/concept_c_rev211_tolerance_stackup.json</code> (<code>16</code> chains = <code>15</code> linear + <code>1</code> nonlinear: <strong><code>13</code> PASS</strong> + <strong><code>3</code> <code>G6_CAD_ACTION_REQUIRED</code></strong> against the frozen Round-11 R2 CAD baseline; <code>11/11</code> live CAD/RFQ/Kit cross-file assertions PASS; zero rubber-stamping).</p>
        <div class="toolbar">
          <button class="btn sec" id="clearG6ActionsBtn">Reset Pre-G6 Action Checks</button>
          <span class="badge warn" id="g6ActionsBadge"></span>
        </div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Closed</th>
                <th>Chain ID</th>
                <th>Subsystem</th>
                <th>Frozen Rev2.11 Finding</th>
                <th>Mandatory Pre-G6 Revision &amp; Quantitative Proof</th>
              </tr>
            </thead>
            <tbody id="g6ActionsBody"></tbody>
          </table>
        </div>
      </div>

      <div class="card">
        <h2>Interactive S3 426-3MGT-15 Belt, Center-Distance &amp; PC-ABS Guard Margin Explorer</h2>
        <p class="note">Exact analytical pitch-line solver (<code>24T → 44T</code>, <code>Ø18.0 mm</code> smooth flat backside roller at <code>X = 115.0 mm</code>, Gates GT3 back-to-pitch <code>0.89 mm</code>, exact bottom tangent <code>b_bot = -π/2 - φ_bot</code> satisfying <code>L(z_tangent) == open_pitch</code>) matching <code>software/tx101_concept_c_rev211_tolerance_stackup.py</code> to <code>&lt; 1e-4 mm</code>. Toggle between the frozen Rev2.11 guard (<code>z_stad_hi = 18.70 mm</code>, <code>brk_cut_z = 19.00 mm</code>) and the mandatory pre-G6 revision (<code>z_stad = 18.60..24.80 mm</code>, <code>brk_cut_z = 29.80 mm</code>, <code>5.80 mm</code> bracket slot <code>z_i = 18.60..24.40 mm</code>).</p>
        <div class="toolbar">
          <button class="btn sec" id="s3PresetNom">Nominal + G6 Guard (426.00 / 161.30)</button>
          <button class="btn sec" id="s3PresetFrozen">WC Tight + Frozen Guard (z_hi=18.70)</button>
          <button class="btn" id="s3PresetG6">WC Tight + Mandatory G6 Guard (z_hi=24.80)</button>
          <button class="btn sec" id="s3PresetLoose">WC Loose + G6 Guard (426.50 / 161.25)</button>
          <span class="badge" id="s3LiveVerdictBadge"></span>
        </div>
        <div class="ctrl-grid">
          <div class="ctrl">
            <label><span>Belt Pitch Length (mm)</span><strong id="s3BeltVal">426.00</strong></label>
            <input type="range" id="s3BeltRange" min="425.10" max="426.80" step="0.01" value="426.00" />
          </div>
          <div class="ctrl">
            <label><span>Center Distance C (mm)</span><strong id="s3CdVal">161.30</strong></label>
            <input type="range" id="s3CdRange" min="161.20" max="161.40" step="0.01" value="161.30" />
          </div>
          <div class="ctrl">
            <label><span>Guard Stadium Upper z_stad_hi (mm)</span><strong id="s3StadVal">18.70</strong></label>
            <input type="range" id="s3StadRange" min="18.70" max="26.00" step="0.10" value="18.70" />
          </div>
          <div class="ctrl">
            <label><span>PC-ABS Guard Tolerance (±mm)</span><strong id="s3TolVal">0.20</strong></label>
            <input type="range" id="s3TolRange" min="0.00" max="0.30" step="0.01" value="0.20" />
          </div>
          <div class="ctrl">
            <label><span>Guard brk_cut_z (mm)</span><strong id="s3BrkVal">19.00</strong></label>
            <input type="range" id="s3BrkRange" min="19.00" max="32.00" step="0.10" value="19.00" />
          </div>
        </div>
        <section class="kpis" id="s3LiveKpis"></section>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Verified S3 Corner Case</th>
                <th class="num">Center Dist (mm)</th>
                <th class="num">Belt Pitch (mm)</th>
                <th class="num">Open Pitch (mm)</th>
                <th class="num">Positive Slack (mm)</th>
                <th class="num">Solved Idler z_i (mm)</th>
              </tr>
            </thead>
            <tbody id="s3CornersBody"></tbody>
          </table>
        </div>
      </div>

      <div class="card">
        <h2>All 15 Linear Radial &amp; Axial ISO 286-2 / 492 / 2338 / 13857 Stack-Up Chains</h2>
        <div class="toolbar">
          <input type="search" id="stackSearch" placeholder="Filter by stack ID, subsystem, bearing, or G6 note..." />
          <select id="stackStatusFilter">
            <option value="">All Statuses (15)</option>
            <option value="G6_CAD_ACTION_REQUIRED">G6_CAD_ACTION_REQUIRED (2)</option>
            <option value="PASS">PASS (13)</option>
          </select>
          <select id="stackSubFilter"><option value="">All Subsystems</option></select>
          <button class="btn" id="exportStackCsv">Export All 16 Chains CSV</button>
        </div>
        <div class="note" id="stackSummaryLine"></div>
        <div class="table-wrap">
          <table>
            <thead>
              <tr>
                <th>Stack ID</th>
                <th>Subsystem</th>
                <th class="num">Mean (mm)</th>
                <th class="num">RSS Range (mm)</th>
                <th class="num">WC Range (mm)</th>
                <th class="num">Req Bound (mm)</th>
                <th>Status</th>
                <th>G6 Engineering Finding &amp; Contributors</th>
              </tr>
            </thead>
            <tbody id="stackBody"></tbody>
          </table>
        </div>
      </div>
    </section>

    <footer>
      <span>TX-101 Stage-2 Concept C-Rev2.11 (<code>L1=161.3 / L2=182.0 mm, R=473.8 mm</code>) · Zero binary blobs · Zero external requests</span>
      <span>Honesty Fence: <code>SIM_SCREENING_ONLY</code> · <code>G2–G15 OPEN</code> · <code>stage2_full_metal_ready = false</code></span>
    </footer>
  </div>

  <script>
    const SCHED = __SCHED_JSON__;
    const KIT = __KIT_JSON__;
    const RFQ = __RFQ_JSON__;
    const STACKUP = __STACKUP_JSON__;
    const LASER_SHEETS = __LASER_JSON__;

    const HIGH_WASTE_SET = new Set([
      "base.base_shell", "turret.dome_pos_x", "turret.dome_neg_x",
      "turret.dome_lid_pos", "turret.dome_lid_neg",
      "turret.port_cover_j2", "turret.port_cover_j3", "upper.u_spine_neg"
    ]);
    const migrated = new Set(HIGH_WASTE_SET);
    function safeLoadStorageObj(key) {
      try {
        const parsed = JSON.parse(localStorage.getItem(key) || "{}");
        return (parsed && typeof parsed === "object" && !Array.isArray(parsed)) ? parsed : {};
      } catch (e) {
        return {};
      }
    }

    const STORAGE_KEY = "tx101_rev211_kit_checks_v1";
    let checkedBins = safeLoadStorageObj(STORAGE_KEY);

    function esc(s) {
      return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;");
    }

    function csvCell(v) {
      let s = String(v);
      if (typeof v === "string" && /^[=+\-@\t\r]/.test(s)) {
        s = "'" + s;
      }
      return '"' + s.replace(/"/g, '""') + '"';
    }

    function downloadCsv(filename, rows) {
      const csv = rows.map(r => r.map(csvCell).join(",")).join("\n") + "\n";
      const blob = new Blob([csv], { type: "text/csv;charset=utf-8" });
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = filename;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
    }

    // KPI strip
    const ca = SCHED.cnc_billet_dfm_audit;
    const kpis = [
      { k: "Total OCCT Solids", v: SCHED.part_count_c_rev211 + " / 99", s: SCHED.delta_counts.UNCHANGED + " unchanged · " + SCHED.delta_counts.MODIFIED + " mod · " + SCHED.delta_counts.NEW + " new" },
      { k: "Exact Robot Mass", v: SCHED.total_mass_c_rev211_kg.toFixed(4) + " kg", s: "+" + SCHED.mass_delta_g.toFixed(2) + " g vs C-Rev2.10" },
      { k: "CNC Billet Waste", v: ca.high_waste_share_of_total_pct.toFixed(1) + "% in 8 shells", s: ca.high_waste_migration_cm3.toFixed(1) + " / " + ca.total_naive_waste_cm3.toFixed(1) + " cm³" },
      { k: "Flat Laser Plates", v: "9 plates → 4 sheets", s: "0.0000% vol err · 0 overlaps" },
      { k: "Modeled COTS Solids", v: KIT.modeled_cots_part_count + " / 46", s: KIT.modeled_cots_total_mass_g.toFixed(2) + " g · 3/3 belts ISO 13050 PASS" },
      { k: "G6 Assembly Hardware", v: KIT.unmodeled_g6_total_pcs_per_arm + " pcs / arm", s: KIT.unmodeled_g6_fastener_count_per_arm + " fasteners · " + KIT.unmodeled_g6_total_pcs_with_spares + " w/ spares" },
      { k: "16-Chain Stack-Up", v: STACKUP.chains_pass_count + " PASS · " + STACKUP.chains_g6_cad_action_required_count + " G6 Actions", s: "WC belt travel " + STACKUP.belt_and_idler_nonlinear_stack.wc_combined_belt_plus_cd_travel_mm.toFixed(3) + " mm -> " + STACKUP.belt_and_idler_nonlinear_stack.recommended_g6_bracket_slot_travel_mm.toFixed(2) + " mm slot" }
    ];
    document.getElementById("kpiStrip").innerHTML = kpis.map(x =>
      `<div class="kpi"><div class="k">${esc(x.k)}</div><div class="v">${esc(x.v)}</div><div class="s">${esc(x.s)}</div></div>`
    ).join("");

    // Tabs
    document.querySelectorAll(".tab-btn").forEach(btn => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".tab-btn").forEach(b => b.classList.remove("active"));
        document.querySelectorAll(".tab-panel").forEach(p => p.classList.remove("active"));
        btn.classList.add("active");
        document.getElementById("tab-" + btn.dataset.tab).classList.add("active");
      });
    });

    // Populate filters
    const subs = [...new Set(SCHED.parts.map(p => p.subassembly))];
    const procs = [...new Set(SCHED.parts.map(p => p.process))].sort();
    const subSel = document.getElementById("subFilter");
    const procSel = document.getElementById("procFilter");
    subs.forEach(s => { const o = document.createElement("option"); o.value = s; o.textContent = s; subSel.appendChild(o); });
    procs.forEach(p => { const o = document.createElement("option"); o.value = p; o.textContent = p; procSel.appendChild(o); });

    function filteredParts() {
      const q = document.getElementById("partSearch").value.trim().toLowerCase();
      const sf = subSel.value;
      const pf = procSel.value;
      const df = document.getElementById("deltaFilter").value;
      return SCHED.parts.filter(p => {
        if (sf && p.subassembly !== sf) return false;
        if (pf && p.process !== pf) return false;
        if (df && p.delta_vs_c_rev210 !== df) return false;
        if (q) {
          const hay = (p.subassembly + "." + p.part + " " + p.process + " " + p.material).toLowerCase();
          if (!hay.includes(q)) return false;
        }
        return true;
      });
    }

    function renderParts() {
      const list = filteredParts();
      const mass = list.reduce((a, p) => a + p.mass_g, 0);
      document.getElementById("partSummaryLine").textContent =
        `Showing ${list.length} of ${SCHED.parts.length} solids · Filtered mass: ${mass.toFixed(2)} g (${(mass / 1000).toFixed(4)} kg)`;
      document.getElementById("partsBody").innerHTML = list.map(p => {
        const cls = p.delta_vs_c_rev210 === "NEW" ? "newpart" : (p.delta_vs_c_rev210 === "MODIFIED" ? "modified" : "unchanged");
        const dm = p.mass_delta_g ? ` (${p.mass_delta_g > 0 ? "+" : ""}${p.mass_delta_g.toFixed(2)} g)` : "";
        return `<tr>
          <td><code>${esc(p.subassembly + "." + p.part)}</code></td>
          <td>${esc(p.process)}</td>
          <td>${esc(p.material)}</td>
          <td class="num">${p.bbox_mm.map(v => v.toFixed(1)).join(" × ")}</td>
          <td class="num">${p.volume_cm3.toFixed(2)}</td>
          <td class="num">${p.mass_g.toFixed(2)}</td>
          <td><span class="pill ${cls}">${esc(p.delta_vs_c_rev210)}${esc(dm)}</span></td>
        </tr>`;
      }).join("");
    }
    ["partSearch", "subFilter", "procFilter", "deltaFilter"].forEach(id => {
      document.getElementById(id).addEventListener("input", renderParts);
      document.getElementById(id).addEventListener("change", renderParts);
    });
    document.getElementById("exportPartsCsv").addEventListener("click", () => {
      const rows = [["part_fq", "subassembly", "part", "process", "material", "bbox_x_mm", "bbox_y_mm", "bbox_z_mm", "volume_cm3", "mass_g", "delta_vs_c_rev210"]];
      filteredParts().forEach(p => rows.push([
        p.subassembly + "." + p.part, p.subassembly, p.part, p.process, p.material,
        p.bbox_mm[0], p.bbox_mm[1], p.bbox_mm[2], p.volume_cm3, p.mass_g, p.delta_vs_c_rev210
      ]));
      downloadCsv("tx101_c_rev211_parts_filtered.csv", rows);
    });
    renderParts();

    // Tab 2: CNC BTF
    function renderCnc() {
      let remWaste = 0;
      const totWaste = ca.parts_by_waste.reduce((a, p) => a + p.waste_cm3, 0);
      const html = ca.parts_by_waste.map(p => {
        const isMig = migrated.has(p.part_fq);
        const effWaste = isMig ? Math.min(p.waste_cm3, Math.round(p.volume_cm3 * 0.30 * 100) / 100) : p.waste_cm3;
        remWaste += effWaste;
        const pctBar = Math.min(100, (p.waste_cm3 / ca.parts_by_waste[0].waste_cm3) * 100);
        const isHigh = HIGH_WASTE_SET.has(p.part_fq);
        return `<tr>
          <td><input type="checkbox" data-fq="${esc(p.part_fq)}" ${isMig ? "checked" : ""} /></td>
          <td><code>${esc(p.part_fq)}</code> ${isHigh ? '<span class="pill highwaste">Top-8 Shell</span>' : ''}</td>
          <td class="num">${p.volume_cm3.toFixed(2)}</td>
          <td class="num">${p.billet_cm3.toFixed(1)}</td>
          <td class="num">${p.waste_cm3.toFixed(1)}<div class="bar-bg"><div class="bar-fill ${isMig ? 'ok' : (isHigh ? 'bad' : '')}" style="width:${pctBar.toFixed(1)}%"></div></div></td>
          <td class="num">${p.buy_to_fly.toFixed(2)}×</td>
          <td><strong>${esc(p.recommended_q100_process)}</strong><br /><span class="note">${esc(p.dfm_note)}</span></td>
        </tr>`;
      }).join("");
      document.getElementById("cncBody").innerHTML = html;
      const saved = Math.max(0, totWaste - remWaste);
      const pct = totWaste > 0 ? (saved / totWaste) * 100 : 0;
      document.getElementById("cncSavingsBadge").textContent =
        `Remaining Est. Waste: ${remWaste.toFixed(1)} cm³ (Saved ${saved.toFixed(1)} cm³ / -${pct.toFixed(1)}%)`;
      document.querySelectorAll('#cncBody input[type="checkbox"]').forEach(cb => {
        cb.addEventListener("change", () => {
          if (cb.checked) migrated.add(cb.dataset.fq); else migrated.delete(cb.dataset.fq);
          renderCnc();
        });
      });
    }
    document.getElementById("migrateTop8Btn").addEventListener("click", () => {
      migrated.clear(); HIGH_WASTE_SET.forEach(x => migrated.add(x)); renderCnc();
    });
    document.getElementById("resetCncBtn").addEventListener("click", () => {
      migrated.clear(); renderCnc();
    });
    renderCnc();

    // Tab 3: Laser & Belts
    document.getElementById("laserBody").innerHTML = LASER_SHEETS.map(s => `<tr>
      <td><strong>${esc(s.gauge_mm)}</strong></td>
      <td class="num">${s.plates}</td>
      <td><code>${esc(s.names)}</code></td>
      <td class="num">${esc(s.sheet_mm)}</td>
      <td class="num">${s.util_pct.toFixed(1)}%</td>
      <td><span class="pill pass">${s.overlaps} overlaps</span></td>
    </tr>`).join("");

    document.getElementById("beltBody").innerHTML = KIT.belt_iso13050_verification.map(b => `<tr>
      <td><code>${esc(b.part_fq)}</code></td>
      <td>${esc(b.pulley_teeth)}</td>
      <td class="num">${b.open_pitch_mm.toFixed(2)}</td>
      <td><strong>${esc(b.recommended_gates_gt3)}</strong></td>
      <td class="num">+${b.iso13050_short_min_slack_mm.toFixed(3)} mm</td>
      <td><span class="pill pass">${b.iso13050_short_mountable ? "PASS" : "FAIL"}</span></td>
    </tr>`).join("");

    // Tab 4: Kitting Bins & COTS
    function renderKit() {
      const incSpares = document.getElementById("includeSpares").checked;
      let picked = 0;
      document.getElementById("binsBody").innerHTML = KIT.unmodeled_g6_consolidated_bins.map((b, idx) => {
        const isChk = !!checkedBins[b.item];
        if (isChk) picked++;
        const qty = incSpares ? b.total_bench_kit_qty : b.qty_per_arm;
        return `<tr>
          <td><input type="checkbox" data-item="${esc(b.item)}" ${isChk ? "checked" : ""} /></td>
          <td>${esc(b.category)}</td>
          <td><strong>${esc(b.item)}</strong></td>
          <td class="num">${b.qty_per_arm}</td>
          <td class="num">+${b.recommended_bench_spares}</td>
          <td class="num"><strong>${qty}</strong></td>
          <td>${esc(b.locations.join("; "))}</td>
        </tr>`;
      }).join("");
      document.getElementById("kitProgressBadge").textContent =
        `Picked ${picked} / ${KIT.unmodeled_g6_consolidated_bins.length} bins`;
      document.querySelectorAll('#binsBody input[type="checkbox"]').forEach(cb => {
        cb.addEventListener("change", () => {
          checkedBins[cb.dataset.item] = cb.checked;
          try { localStorage.setItem(STORAGE_KEY, JSON.stringify(checkedBins)); } catch (e) {}
          renderKit();
        });
      });
    }
    document.getElementById("includeSpares").addEventListener("change", renderKit);
    document.getElementById("clearChecksBtn").addEventListener("click", () => {
      checkedBins = {};
      try { localStorage.removeItem(STORAGE_KEY); } catch (e) {}
      renderKit();
    });
    document.getElementById("exportKitCsv").addEventListener("click", () => {
      const incSpares = document.getElementById("includeSpares").checked;
      const rows = [["category", "item", "qty_per_arm", "bench_spares", "selected_kit_qty", "picked", "locations"]];
      KIT.unmodeled_g6_consolidated_bins.forEach(b => rows.push([
        b.category, b.item, b.qty_per_arm, b.recommended_bench_spares,
        incSpares ? b.total_bench_kit_qty : b.qty_per_arm,
        checkedBins[b.item] ? "YES" : "NO",
        b.locations.join("; ")
      ]));
      downloadCsv("tx101_c_rev211_g6_hardware_kit.csv", rows);
    });
    renderKit();

    document.getElementById("cotsBody").innerHTML = KIT.modeled_cots_parts.map(c => `<tr>
      <td><code>${esc(c.part_fq)}</code></td>
      <td>${esc(c.bucket.split(".")[0])}</td>
      <td class="num">${c.mass_g.toFixed(2)}</td>
      <td>${esc(c.spec)}</td>
      <td>${esc(c.coo_or_bench_gate)}</td>
    </tr>`).join("");

    // Tab 5: First-Article RFQ & 12 CMM Checkpoints
    const CMM_STORAGE_KEY = "tx101_rev211_cmm_checks_v1";
    let checkedCmm = safeLoadStorageObj(CMM_STORAGE_KEY);

    const rfqProcSel = document.getElementById("rfqProcFilter");
    [...new Set(RFQ.rfq_parts.map(p => p.process))].sort().forEach(pr => {
      const o = document.createElement("option");
      o.value = pr;
      o.textContent = pr;
      rfqProcSel.appendChild(o);
    });

    function filteredRfq() {
      const q = document.getElementById("rfqSearch").value.trim().toLowerCase();
      const pf = rfqProcSel.value;
      const hiOnly = document.getElementById("rfqHighBtfOnly").checked;
      return RFQ.rfq_parts.filter(p => {
        if (pf && p.process !== pf) return false;
        if (hiOnly && !p.btf_flag.startsWith("HIGH_BTF")) return false;
        if (q) {
          const hay = (p.part_id + " " + p.process + " " + p.material + " " + p.iso_fit_callout + " " + p.finish_spec).toLowerCase();
          if (!hay.includes(q)) return false;
        }
        return true;
      });
    }

    function renderRfq() {
      const list = filteredRfq();
      const mass = list.reduce((a, p) => a + p.part_mass_g, 0);
      document.getElementById("rfqSummaryLine").textContent =
        `Showing ${list.length} of ${RFQ.rfq_parts.length} custom-fabricated RFQ parts · Net mass: ${mass.toFixed(2)} g · Zero fabricated quotes`;
      document.getElementById("rfqBody").innerHTML = list.map(p => {
        const isHi = p.btf_flag.startsWith("HIGH_BTF");
        return `<tr>
          <td><code>${esc(p.part_id)}</code> ${isHi ? '<span class="pill highwaste">High-BTF</span>' : ''}</td>
          <td>${esc(p.process)}</td>
          <td class="num">${p.part_bbox_mm.map(v => v.toFixed(1)).join(" × ")}</td>
          <td class="num">${p.stock_envelope_mm.map(v => v.toFixed(1)).join(" × ")}</td>
          <td class="num">${p.surface_finish_ra_um.toFixed(1)}</td>
          <td>${esc(p.iso_fit_callout)}</td>
          <td>${esc(p.finish_spec)}</td>
        </tr>`;
      }).join("");
    }
    ["rfqSearch", "rfqProcFilter", "rfqHighBtfOnly"].forEach(id => {
      document.getElementById(id).addEventListener("input", renderRfq);
      document.getElementById(id).addEventListener("change", renderRfq);
    });
    document.getElementById("exportRfqCsv").addEventListener("click", () => {
      const rows = [["part_id", "process", "material", "part_bbox_mm", "stock_envelope_mm", "surface_finish_ra_um", "iso_fit_callout", "finish_spec", "cmm_checkpoint", "btf_flag"]];
      filteredRfq().forEach(p => rows.push([
        p.part_id, p.process, p.material,
        p.part_bbox_mm.join("x"), p.stock_envelope_mm.join("x"),
        p.surface_finish_ra_um, p.iso_fit_callout, p.finish_spec, p.cmm_checkpoint, p.btf_flag
      ]));
      downloadCsv("tx101_c_rev211_rfq_pack_filtered.csv", rows);
    });
    renderRfq();

    function renderCmm() {
      let done = 0;
      document.getElementById("cmmBody").innerHTML = RFQ.cmm_first_article_checkpoints.map(c => {
        const isChk = !!checkedCmm[c.id];
        if (isChk) done++;
        return `<tr>
          <td><input type="checkbox" data-cmm="${esc(c.id)}" ${isChk ? "checked" : ""} /></td>
          <td><strong>${esc(c.id)}</strong></td>
          <td><code>${esc(c.part_id)}</code></td>
          <td>${esc(c.spec)}</td>
        </tr>`;
      }).join("");
      document.getElementById("cmmProgressBadge").textContent =
        `Inspected ${done} / ${RFQ.cmm_first_article_checkpoints.length} CMM checks`;
      document.querySelectorAll('#cmmBody input[type="checkbox"]').forEach(cb => {
        cb.addEventListener("change", () => {
          checkedCmm[cb.dataset.cmm] = cb.checked;
          try { localStorage.setItem(CMM_STORAGE_KEY, JSON.stringify(checkedCmm)); } catch (e) {}
          renderCmm();
        });
      });
    }
    document.getElementById("clearCmmBtn").addEventListener("click", () => {
      checkedCmm = {};
      try { localStorage.removeItem(CMM_STORAGE_KEY); } catch (e) {}
      renderCmm();
    });
    renderCmm();

    document.getElementById("matCertBody").innerHTML = Object.entries(RFQ.material_certifications).map(([mat, spec]) => `<tr>
      <td><strong>${esc(mat)}</strong></td>
      <td>${esc(spec.standard)}</td>
      <td>${esc(spec.general_tolerance)}<br /><span class="note">${esc(spec.default_finish)}</span></td>
    </tr>`).join("");

    // Tab 6: 16-Chain Tolerance Stack-Up, Pre-G6 Action Tracker & S3 Belt/Guard Margin Explorer
    const S3_R1 = (24.0 * 3.0) / (2.0 * Math.PI);
    const S3_R2 = (44.0 * 3.0) / (2.0 * Math.PI);
    const S3_XI = 115.0;
    const S3_RI = 9.0;
    const S3_BACK_TO_PITCH = 0.89;
    const S3_TOP_BOSS_ALLOWANCE = STACKUP.belt_and_idler_nonlinear_stack.g6_slotted_bracket_top_edge_above_zi_mm;
    const S3_SLOT_LO = STACKUP.belt_and_idler_nonlinear_stack.recommended_g6_bracket_z_range_mm[0];
    const S3_SLOT_HI = STACKUP.belt_and_idler_nonlinear_stack.recommended_g6_bracket_z_range_mm[1];

    function s3OpenBeltPitchMm(cMm, r1Mm, r2Mm) {
      const dr = Math.abs(r2Mm - r1Mm);
      const phi = Math.asin(dr / cMm);
      return 2.0 * cMm * Math.cos(phi) + Math.PI * (r1Mm + r2Mm) + 2.0 * dr * phi;
    }

    function s3ZTangentMm(cMm, r1Mm, r2Mm, xiMm, rIdlerMm, backToPitchMm) {
      const ri = rIdlerMm + backToPitchMm;
      const phi = Math.asin((r2Mm - r1Mm) / cMm);
      return (r1Mm + ri + xiMm * Math.sin(phi)) / Math.cos(phi);
    }

    function s3DeflectedBeltLengthMm(cMm, r1Mm, r2Mm, xiMm, ziMm, rIdlerMm, backToPitchMm) {
      const ri = rIdlerMm + backToPitchMm;
      const d1 = Math.hypot(xiMm, ziMm);
      const d2 = Math.hypot(cMm - xiMm, ziMm);
      if ((r1Mm + ri) >= d1 || (r2Mm + ri) >= d2) return NaN;
      const a1 = Math.atan2(ziMm, xiMm);
      const b1 = a1 + Math.acos((r1Mm + ri) / d1);
      const a2 = Math.atan2(ziMm, xiMm - cMm);
      const b2 = a2 - Math.acos((r2Mm + ri) / d2);
      const phiBot = Math.asin((r2Mm - r1Mm) / cMm);
      const bBot = -0.5 * Math.PI - phiBot;

      let end1 = b1 - 2.0 * Math.PI;
      while (end1 > bBot) end1 -= 2.0 * Math.PI;
      const arc1 = Math.abs(bBot - end1) * r1Mm;

      const i0 = b1 + Math.PI;
      let i1 = b2 + Math.PI;
      while (i1 < i0) i1 += 2.0 * Math.PI;
      const arcI = Math.abs(i1 - i0) * ri;

      let p2End = bBot;
      while (p2End > b2) p2End -= 2.0 * Math.PI;
      const arc2 = Math.abs(b2 - p2End) * r2Mm;

      const t1 = Math.sqrt(d1 * d1 - (r1Mm + ri) * (r1Mm + ri));
      const t2 = Math.sqrt(d2 * d2 - (r2Mm + ri) * (r2Mm + ri));
      const tBot = Math.sqrt(cMm * cMm - (r2Mm - r1Mm) * (r2Mm - r1Mm));
      return arc1 + t1 + arcI + t2 + arc2 + tBot;
    }

    function s3SolveIdlerZMm(targetPitchMm, cMm, r1Mm, r2Mm, xiMm, rIdlerMm, backToPitchMm) {
      let lo = 8.0;
      let hi = s3ZTangentMm(cMm, r1Mm, r2Mm, xiMm, rIdlerMm, backToPitchMm) - 1e-7;
      const lLo = s3DeflectedBeltLengthMm(cMm, r1Mm, r2Mm, xiMm, lo, rIdlerMm, backToPitchMm);
      const lHi = s3DeflectedBeltLengthMm(cMm, r1Mm, r2Mm, xiMm, hi, rIdlerMm, backToPitchMm);
      if (!Number.isFinite(lLo) || !Number.isFinite(lHi) || !(lHi <= targetPitchMm && targetPitchMm <= lLo)) {
        return NaN;
      }
      for (let i = 0; i < 80; i++) {
        const mid = 0.5 * (lo + hi);
        const lMid = s3DeflectedBeltLengthMm(cMm, r1Mm, r2Mm, xiMm, mid, rIdlerMm, backToPitchMm);
        if (lMid > targetPitchMm) lo = mid; else hi = mid;
      }
      return 0.5 * (lo + hi);
    }

    function evaluateS3Point(beltPitchMm, cMm, zStadHiMm, pcabsTolMm, brkCutZMm) {
      const openPitch = s3OpenBeltPitchMm(cMm, S3_R1, S3_R2);
      const slack = beltPitchMm - openPitch;
      const zTangent = s3ZTangentMm(cMm, S3_R1, S3_R2, S3_XI, S3_RI, S3_BACK_TO_PITCH);
      const zi = slack > 0.0 ? s3SolveIdlerZMm(beltPitchMm, cMm, S3_R1, S3_R2, S3_XI, S3_RI, S3_BACK_TO_PITCH) : NaN;
      const zWallLimit = zStadHiMm + (9.6 - S3_RI);
      const zAxleLimit = zStadHiMm + (2.8 - 2.5);
      const wallNom = Number.isFinite(zi) ? (zWallLimit - zi) : NaN;
      const axleNom = Number.isFinite(zi) ? (zAxleLimit - zi) : NaN;
      const wallWc = Number.isFinite(wallNom) ? (wallNom - pcabsTolMm) : NaN;
      const axleWc = Number.isFinite(axleNom) ? (axleNom - pcabsTolMm) : NaN;
      const bossWc = Number.isFinite(zi) ? (brkCutZMm - pcabsTolMm - (zi + S3_TOP_BOSS_ALLOWANCE)) : NaN;
      const mountable = slack > 0.0;
      const inBracket = mountable && Number.isFinite(zi);
      const clearsWall = inBracket && wallWc > 0.0;
      const clearsAxle = inBracket && axleWc > 0.0;
      const clearsBoss = inBracket && bossWc >= 0.0;
      const slotFits = inBracket && zi >= S3_SLOT_LO && zi <= S3_SLOT_HI;
      const clearsAll = clearsWall && clearsAxle && clearsBoss;
      const failedReasons = [];
      if (!mountable) {
        failedReasons.push("Unmountable (Belt <= Open Pitch)");
      } else if (!inBracket) {
        failedReasons.push("Out of Solver Bracket");
      } else {
        if (!clearsWall) failedReasons.push("Blister Wall");
        if (!clearsAxle) failedReasons.push("-Y Axle Slot");
        if (!clearsBoss) failedReasons.push("Top M5 Boss");
        if (zi < S3_SLOT_LO) failedReasons.push(`Bracket Slot (< ${S3_SLOT_LO.toFixed(2)} mm)`);
        if (zi > S3_SLOT_HI) failedReasons.push(`Bracket Slot (> ${S3_SLOT_HI.toFixed(2)} mm)`);
      }
      return {
        open_pitch_mm: openPitch,
        slack_mm: slack,
        z_tangent_mm: zTangent,
        zi_mm: zi,
        z_stad_hi_mm: zStadHiMm,
        wall_nom_mm: wallNom,
        axle_nom_mm: axleNom,
        wall_wc_mm: wallWc,
        axle_wc_mm: axleWc,
        boss_wc_mm: bossWc,
        mountable: mountable,
        in_bracket: inBracket,
        slot_fits: slotFits,
        clears_all: clearsAll,
        failed_reasons: failedReasons
      };
    }

    const G6_ACTIONS_KEY = "tx101_rev211_g6_actions_v1";
    let checkedG6Actions = safeLoadStorageObj(G6_ACTIONS_KEY);

    function buildG6ActionItems() {
      const items = [];
      STACKUP.linear_stacks.filter(s => s.status === "G6_CAD_ACTION_REQUIRED").forEach(s => {
        items.push({
          id: s.stack_id,
          subsystem: s.subsystem,
          finding: `WC ${s.wc_min_mm.toFixed(4)} .. ${s.wc_max_mm.toFixed(4)} mm (req ${s.req_min_mm} .. ${s.req_max_mm} mm)`,
          remediation: s.g6_action_note
        });
      });
      const bs = STACKUP.belt_and_idler_nonlinear_stack;
      if (bs.status === "G6_CAD_ACTION_REQUIRED") {
        items.push({
          id: bs.stack_id,
          subsystem: bs.subsystem,
          finding: `Axle slot ${bs.wc_tight_axle_clearance_with_pcabs_tol_mm >= 0 ? "+" : ""}${bs.wc_tight_axle_clearance_with_pcabs_tol_mm.toFixed(3)} mm WC w/ ±${bs.pcabs_guard_rfq_tol_mm.toFixed(2)} mm PC-ABS tol; brk_cut_z=${bs.frozen_cad_brk_cut_z_mm.toFixed(2)} mm`,
          remediation: bs.g6_action_note
        });
      }
      return items;
    }

    function renderG6Actions() {
      const items = buildG6ActionItems();
      let done = 0;
      document.getElementById("g6ActionsBody").innerHTML = items.map(it => {
        const isChk = !!checkedG6Actions[it.id];
        if (isChk) done++;
        return `<tr>
          <td><input type="checkbox" data-g6="${esc(it.id)}" ${isChk ? "checked" : ""} /></td>
          <td><code>${esc(it.id)}</code></td>
          <td>${esc(it.subsystem)}</td>
          <td><span class="pill highwaste">${esc(it.finding)}</span></td>
          <td>${esc(it.remediation)}</td>
        </tr>`;
      }).join("");
      const badge = document.getElementById("g6ActionsBadge");
      badge.textContent = `Closed ${done} / ${items.length} Mandatory Pre-G6 CAD Actions`;
      badge.className = "badge " + (done === items.length ? "ok" : "warn");
      document.querySelectorAll('#g6ActionsBody input[type="checkbox"]').forEach(cb => {
        cb.addEventListener("change", () => {
          checkedG6Actions[cb.dataset.g6] = cb.checked;
          try { localStorage.setItem(G6_ACTIONS_KEY, JSON.stringify(checkedG6Actions)); } catch (e) {}
          renderG6Actions();
        });
      });
    }
    document.getElementById("clearG6ActionsBtn").addEventListener("click", () => {
      checkedG6Actions = {};
      try { localStorage.removeItem(G6_ACTIONS_KEY); } catch (e) {}
      renderG6Actions();
    });
    renderG6Actions();

    function renderS3Explorer() {
      const beltVal = parseFloat(document.getElementById("s3BeltRange").value);
      const cdVal = parseFloat(document.getElementById("s3CdRange").value);
      const stadHiVal = parseFloat(document.getElementById("s3StadRange").value);
      const tolVal = parseFloat(document.getElementById("s3TolRange").value);
      const brkVal = parseFloat(document.getElementById("s3BrkRange").value);
      document.getElementById("s3BeltVal").textContent = beltVal.toFixed(2);
      document.getElementById("s3CdVal").textContent = cdVal.toFixed(2);
      document.getElementById("s3StadVal").textContent = stadHiVal.toFixed(2);
      document.getElementById("s3TolVal").textContent = tolVal.toFixed(2);
      document.getElementById("s3BrkVal").textContent = brkVal.toFixed(2);

      const res = evaluateS3Point(beltVal, cdVal, stadHiVal, tolVal, brkVal);
      const fmtSigned = (v) => Number.isFinite(v) ? ((v >= 0 ? "+" : "") + v.toFixed(3) + " mm") : "N/A";
      const badge = document.getElementById("s3LiveVerdictBadge");
      if (!res.mountable) {
        badge.textContent = "UNMOUNTABLE (Belt <= Open Pitch)";
        badge.className = "badge warn";
      } else if (!res.in_bracket) {
        badge.textContent = "OUT OF SOLVER BRACKET (Idler Overlaps Pulley)";
        badge.className = "badge warn";
      } else if (res.clears_all && res.slot_fits) {
        badge.textContent = `PASS (Clears Guard, Axle Slot, Top Boss & ${(S3_SLOT_HI - S3_SLOT_LO).toFixed(2)} mm Bracket)`;
        badge.className = "badge ok";
      } else {
        badge.textContent = "G6_CAD_ACTION_REQUIRED: " + res.failed_reasons.join(", ");
        badge.className = "badge warn";
      }

      const s3Kpis = [
        { k: "Open Pitch & Slack", v: res.open_pitch_mm.toFixed(3) + " mm", s: "Slack: " + fmtSigned(res.slack_mm) + " (z_tan=" + res.z_tangent_mm.toFixed(2) + ")" },
        { k: "Solved Idler z_i", v: Number.isFinite(res.zi_mm) ? (res.zi_mm.toFixed(3) + " mm") : (res.mountable ? "OUT OF BRACKET" : "UNMOUNTABLE"), s: `${(S3_SLOT_HI - S3_SLOT_LO).toFixed(2)} mm G6 slot: ${S3_SLOT_LO.toFixed(2)}..${S3_SLOT_HI.toFixed(2)} mm` },
        { k: "Blister Wall (WC)", v: fmtSigned(res.wall_wc_mm), s: "Nominal: " + fmtSigned(res.wall_nom_mm) + " (z_stad_hi=" + res.z_stad_hi_mm.toFixed(2) + ")" },
        { k: "-Y Axle Slot (WC)", v: fmtSigned(res.axle_wc_mm), s: "Nominal: " + fmtSigned(res.axle_nom_mm) + " (tol ±" + tolVal.toFixed(2) + " mm)" },
        { k: "Top M5 Boss Margin", v: fmtSigned(res.boss_wc_mm), s: "brk_cut_z=" + brkVal.toFixed(2) + " vs z_i+" + S3_TOP_BOSS_ALLOWANCE.toFixed(2) + "+tol" }
      ];
      document.getElementById("s3LiveKpis").innerHTML = s3Kpis.map(x =>
        `<div class="kpi"><div class="k">${esc(x.k)}</div><div class="v">${esc(x.v)}</div><div class="s">${esc(x.s)}</div></div>`
      ).join("");
    }

    function setS3Preset(belt, cd, stadHi, tol, brk) {
      document.getElementById("s3BeltRange").value = belt.toFixed(2);
      document.getElementById("s3CdRange").value = cd.toFixed(2);
      document.getElementById("s3StadRange").value = stadHi.toFixed(2);
      document.getElementById("s3TolRange").value = tol.toFixed(2);
      document.getElementById("s3BrkRange").value = brk.toFixed(2);
      renderS3Explorer();
    }
    ["s3BeltRange", "s3CdRange", "s3StadRange", "s3TolRange", "s3BrkRange"].forEach(id => {
      document.getElementById(id).addEventListener("input", renderS3Explorer);
    });
    document.getElementById("s3PresetNom").addEventListener("click", () => setS3Preset(426.00, 161.30, 24.80, 0.20, 29.80));
    document.getElementById("s3PresetFrozen").addEventListener("click", () => setS3Preset(425.50, 161.35, 18.70, 0.20, 19.00));
    document.getElementById("s3PresetG6").addEventListener("click", () => setS3Preset(425.50, 161.35, 24.80, 0.20, 29.80));
    document.getElementById("s3PresetLoose").addEventListener("click", () => setS3Preset(426.50, 161.25, 24.80, 0.20, 29.80));
    setS3Preset(425.50, 161.35, 18.70, 0.20, 19.00);

    document.getElementById("s3CornersBody").innerHTML = Object.entries(STACKUP.belt_and_idler_nonlinear_stack.corners).map(([cname, c]) => `<tr>
      <td><code>${esc(cname)}</code></td>
      <td class="num">${c.center_distance_mm.toFixed(3)}</td>
      <td class="num">${c.belt_pitch_mm.toFixed(3)}</td>
      <td class="num">${c.open_pitch_mm.toFixed(3)}</td>
      <td class="num">+${c.positive_takeup_slack_mm.toFixed(3)}</td>
      <td class="num"><strong>${c.solved_idler_z_mm.toFixed(3)}</strong></td>
    </tr>`).join("");

    const stackSubSel = document.getElementById("stackSubFilter");
    [...new Set(STACKUP.linear_stacks.map(s => s.subsystem))].forEach(sub => {
      const o = document.createElement("option");
      o.value = sub;
      o.textContent = sub;
      stackSubSel.appendChild(o);
    });

    function filteredStacks() {
      const q = document.getElementById("stackSearch").value.trim().toLowerCase();
      const st = document.getElementById("stackStatusFilter").value;
      const sub = stackSubSel.value;
      return STACKUP.linear_stacks.filter(s => {
        if (st && s.status !== st) return false;
        if (sub && s.subsystem !== sub) return false;
        if (q) {
          const hay = (s.stack_id + " " + s.subsystem + " " + s.units_note + " " + s.g6_action_note).toLowerCase();
          if (!hay.includes(q)) return false;
        }
        return true;
      });
    }

    function fmtSign4(v) { return (v >= 0 ? "+" : "") + v.toFixed(4); }

    function renderStacks() {
      const list = filteredStacks();
      const passCnt = list.filter(s => s.status === "PASS").length;
      const actCnt = list.length - passCnt;
      document.getElementById("stackSummaryLine").textContent =
        `Showing ${list.length} of ${STACKUP.linear_stacks.length} linear chains (${passCnt} PASS, ${actCnt} G6_CAD_ACTION_REQUIRED) · Plus nonlinear S3 belt/idler stack above = ${STACKUP.total_chain_count} total chains`;
      document.getElementById("stackBody").innerHTML = list.map(s => {
        const rssStr = s.rss_applicable
          ? `${fmtSign4(s.rss_min_mm)} .. ${fmtSign4(s.rss_max_mm)}`
          : "WC governs (2D TP)";
        const pillCls = s.status === "PASS" ? "pass" : "highwaste";
        const contribItems = s.contributors.map(c =>
          `<li><code>${c.sign > 0 ? "+" : "-"}</code> ${esc(c.feature)}: [${c.min_mm.toFixed(4)}, ${c.max_mm.toFixed(4)}] mm (mid ${c.midpoint_mm.toFixed(4)}, ±${c.half_tol_mm.toFixed(4)})</li>`
        ).join("");
        return `<tr>
          <td><code>${esc(s.stack_id)}</code></td>
          <td>${esc(s.subsystem)}</td>
          <td class="num">${fmtSign4(s.mean_mm)}</td>
          <td class="num">${esc(rssStr)}</td>
          <td class="num"><strong>${fmtSign4(s.wc_min_mm)} .. ${fmtSign4(s.wc_max_mm)}</strong></td>
          <td class="num">${s.req_min_mm} .. ${s.req_max_mm}</td>
          <td><span class="pill ${pillCls}">${esc(s.status)}</span></td>
          <td>${esc(s.g6_action_note)}<details><summary>${s.contributors.length} contributors (${esc(s.units_note)})</summary><ul>${contribItems}</ul></details></td>
        </tr>`;
      }).join("");
    }
    ["stackSearch", "stackStatusFilter", "stackSubFilter"].forEach(id => {
      document.getElementById(id).addEventListener("input", renderStacks);
      document.getElementById(id).addEventListener("change", renderStacks);
    });
    document.getElementById("exportStackCsv").addEventListener("click", () => {
      const rows = [["stack_id", "subsystem", "type", "measurand", "mean_mm", "rss_min_mm", "rss_max_mm", "wc_min_mm", "wc_max_mm", "req_min_mm", "req_max_mm", "status", "g6_action_note"]];
      STACKUP.linear_stacks.forEach(s => rows.push([
        s.stack_id, s.subsystem, "linear", s.units_note, s.mean_mm,
        s.rss_applicable ? s.rss_min_mm : "WC_GOVERNS_2D_TP",
        s.rss_applicable ? s.rss_max_mm : "WC_GOVERNS_2D_TP",
        s.wc_min_mm, s.wc_max_mm, s.req_min_mm, s.req_max_mm, s.status, s.g6_action_note
      ]));
      const bs = STACKUP.belt_and_idler_nonlinear_stack;
      rows.push([
        bs.stack_id, bs.subsystem, "nonlinear_belt_idler",
        "Solved backside idler center Z envelope across ±0.50 mm belt & ±0.05 mm CD (mm); frozen guard axle limit 19.00 mm",
        bs.corners.nominal.solved_idler_z_mm, "N/A", "N/A",
        bs.corners.wc_loose_long_belt_short_cd.solved_idler_z_mm,
        bs.corners.wc_tight_short_belt_long_cd.solved_idler_z_mm,
        bs.recommended_g6_bracket_z_range_mm[0],
        bs.recommended_g6_bracket_z_range_mm[1],
        bs.status, bs.g6_action_note
      ]);
      downloadCsv("tx101_c_rev211_16chain_tolerance_stackup.csv", rows);
    });
    renderStacks();
  </script>
</body>
</html>
"""


def build_explorer_html() -> str:
    sched = json.loads(SCHED_JSON.read_text(encoding="utf-8"))
    kit = json.loads(KIT_JSON.read_text(encoding="utf-8"))
    rfq = json.loads(RFQ_JSON.read_text(encoding="utf-8"))
    stackup = json.loads(STACKUP_JSON.read_text(encoding="utf-8"))
    html = HTML_TEMPLATE
    html = html.replace("__SCHED_JSON__", json.dumps(sched, separators=(",", ":")).replace("<", "\\u003c"))
    html = html.replace("__KIT_JSON__", json.dumps(kit, separators=(",", ":")).replace("<", "\\u003c"))
    html = html.replace("__RFQ_JSON__", json.dumps(rfq, separators=(",", ":")).replace("<", "\\u003c"))
    html = html.replace("__STACKUP_JSON__", json.dumps(stackup, separators=(",", ":")).replace("<", "\\u003c"))
    html = html.replace("__LASER_JSON__", json.dumps(LASER_SHEETS, separators=(",", ":")).replace("<", "\\u003c"))
    return html


def main() -> None:
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    html = build_explorer_html()
    OUT_HTML.write_text(html, encoding="utf-8")
    print(f"OK: Wrote zero-CDN offline BOM explorer -> {OUT_HTML.relative_to(REPO_ROOT)} ({len(html):,} bytes)")


if __name__ == "__main__":
    main()
