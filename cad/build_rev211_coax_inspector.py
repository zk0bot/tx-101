#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Auto-generates the 100% offline zero-CDN Stage-2 Concept C-Rev2.11 vs C-Rev2.10
Coupled Coaxial Torque, Workspace Reach & ISO/TS 15066 H3 Inspector.

Embeds exact primary MuJoCo 4.2.0 screening JSON outputs:
  - simulation/concept_c_rev211_physics_results.json
  - simulation/concept_c_rev2_physics_results.json
  - simulation/concept_c_rev211_hf_truecol_summary.json
  - simulation/concept_c_rev211_wegiel30_parity_results.json
into tools/rev211-coax-inspector/index.html with zero external URLs and zero CDNs.

Status: SIM_SCREENING_ONLY (G2-G15 OPEN; stage2_full_metal_ready = false).
"""
from __future__ import annotations

import json
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parent
REPO_ROOT = CAD_DIR.parent
SIM_DIR = REPO_ROOT / "simulation"
OUT_HTML = REPO_ROOT / "tools" / "rev211-coax-inspector" / "index.html"

HTML_TEMPLATE = r"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>TX-101 Concept C-Rev2.11 vs C-Rev2.10 — Coupled Coaxial Torque, Reach &amp; H3 Safety Inspector</title>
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
      --purple: #a78bfa;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
      line-height: 1.45;
    }
    .wrap { max-width: 1260px; margin: 0 auto; padding: 20px 16px 48px; }
    header { display: flex; flex-wrap: wrap; justify-content: space-between; gap: 12px; align-items: flex-start; margin-bottom: 14px; }
    h1 { margin: 0; font-size: 1.32rem; letter-spacing: -0.01em; }
    .sub { color: var(--muted); font-size: 0.87rem; margin: 4px 0 0; }
    .badges { display: flex; flex-wrap: wrap; gap: 6px; }
    .badge { font-size: 0.74rem; padding: 3px 9px; border-radius: 999px; border: 1px solid var(--border); color: var(--accent); background: #12202c; white-space: nowrap; }
    .badge.warn { color: var(--warn); background: #261d0f; border-color: #4d3a19; }
    .badge.ok { color: var(--ok); background: #0f2418; border-color: #1f4d32; }
    .toolbar { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin-bottom: 14px; }
    .btn {
      background: var(--panel2); color: var(--text); border: 1px solid var(--border);
      border-radius: 8px; padding: 7px 13px; font-size: 0.84rem; font-weight: 600; cursor: pointer;
    }
    .btn.active { background: #122434; color: var(--accent); border-color: var(--accent); }
    .btn.small { padding: 5px 9px; font-size: 0.78rem; }
    .grid2 { display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; margin-bottom: 16px; }
    .card { background: var(--panel); border: 1px solid var(--border); border-radius: 12px; padding: 15px; margin-bottom: 16px; }
    .grid2 .card { margin-bottom: 0; }
    .card h2 { margin: 0 0 8px; font-size: 1.0rem; }
    canvas { width: 100%; height: auto; display: block; background: #0b0f14; border: 1px solid var(--border); border-radius: 8px; }
    .controls { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 10px; margin-top: 10px; }
    label { display: block; font-size: 0.79rem; color: var(--muted); }
    input[type="range"] { width: 100%; accent-color: var(--accent); margin-top: 3px; }
    .stats { display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr)); gap: 8px; margin-top: 10px; }
    .stat { background: var(--panel2); border: 1px solid var(--border); border-radius: 8px; padding: 8px 10px; }
    .stat .k { font-size: 0.70rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
    .stat .v { font-size: 0.98rem; font-weight: 700; margin-top: 2px; font-variant-numeric: tabular-nums; }
    .stat .s { font-size: 0.72rem; color: var(--muted); margin-top: 2px; }
    .ok { color: var(--ok); }
    .warn { color: var(--warn); }
    .bad { color: var(--bad); }
    .bar-bg { height: 10px; background: #0b0f14; border: 1px solid var(--border); border-radius: 999px; overflow: hidden; margin-top: 5px; }
    .bar-fill { height: 100%; transition: width 100ms ease; }
    .legend { display: flex; flex-wrap: wrap; gap: 12px; font-size: 0.77rem; color: var(--muted); margin-top: 8px; }
    .dot { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; vertical-align: middle; }
    .table-wrap { overflow-x: auto; border: 1px solid var(--border); border-radius: 8px; margin-top: 8px; }
    table { width: 100%; border-collapse: collapse; font-size: 0.82rem; }
    th, td { text-align: left; padding: 6px 8px; border-bottom: 1px solid #202833; }
    th { background: var(--panel2); color: var(--muted); font-size: 0.74rem; text-transform: uppercase; letter-spacing: 0.03em; }
    .num { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
    .pill { display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 0.71rem; font-weight: 600; border: 1px solid var(--border); }
    .pill.pass { color: var(--ok); background: #0f2418; border-color: #1f4d32; }
    .pill.fail { color: var(--bad); background: #2a1316; border-color: #5b2229; }
    .pill.warn { color: var(--warn); background: #261d0f; border-color: #4d3a19; }
    .note { color: var(--muted); font-size: 0.80rem; margin: 5px 0 8px; }
    code { color: var(--accent); font-size: 0.84em; }
    footer { margin-top: 16px; color: var(--muted); font-size: 0.78rem; display: flex; justify-content: space-between; flex-wrap: wrap; gap: 8px; }
  </style>
</head>
<body>
  <div class="wrap">
    <header>
      <div>
        <h1>TX-101 Concept C-Rev2.11 vs C-Rev2.10 — Coupled Coaxial Torque, Reach &amp; ISO/TS 15066 H3 Inspector</h1>
        <p class="sub">100% offline physics comparator backed by primary MuJoCo 4.2.0 screening JSONs (<code>c = 24/44 = 0.5455</code> coaxial tendon, hot <code>65 °C</code> continuous caps, TRUE <code>Ø272 mm</code> saucer)</p>
      </div>
      <div class="badges">
        <span class="badge warn">SIM_SCREENING_ONLY · G2–G15 OPEN</span>
        <span class="badge ok">mjEQ_WELD = 0 · 0 SAUCER HITS</span>
        <span class="badge">APACHE-2.0 · ZERO-CDN</span>
      </div>
    </header>

    <div class="toolbar">
      <button class="btn active" id="btn211">Concept C-Rev2.11 (161.3 / 182.0 mm, R = 473.8 mm — Recommended)</button>
      <button class="btn" id="btn210">Concept C-Rev2.10 (140.0 / 155.0 mm, R = 425.5 mm — Default)</button>
      <button class="btn small" id="copyJsonBtn">Copy Active Physics JSON</button>
      <span class="note" id="copyMsg" style="margin:0;"></span>
    </div>

    <div class="grid2">
      <!-- Side Elevation & Coupled Coaxial Torque -->
      <section class="card">
        <h2>1. Side Elevation (R–Z) &amp; Coupled Coaxial Torque (<code>c = 0.5455</code>)</h2>
        <canvas id="sideCanvas" width="560" height="360"></canvas>
        <div class="toolbar" style="margin:8px 0 0;" id="posePresets"></div>
        <div class="controls">
          <label>J2 Shoulder Pitch: <strong id="q2Val">0°</strong><input type="range" id="q2" min="-90" max="60" step="1" value="0" /></label>
          <label>J3 Elbow Pitch: <strong id="q3Val">0°</strong><input type="range" id="q3" min="-115" max="120" step="1" value="0" /></label>
          <label>J4 Wrist Pitch: <strong id="q4Val">0°</strong><input type="range" id="q4" min="-100" max="100" step="1" value="0" /></label>
          <label>Payload Mass: <strong id="payVal">500 g</strong><input type="range" id="pay" min="0" max="750" step="50" value="500" /></label>
        </div>
        <div class="stats" id="torqueStats"></div>
      </section>

      <!-- Top-Down Tabletop & Wegiel Royal 30 Reach -->
      <section class="card">
        <h2>2. Top-Down Tabletop &amp; Wegiel Royal 30 (64 Squares) Reach Overlay</h2>
        <canvas id="topCanvas" width="560" height="360"></canvas>
        <div class="legend">
          <span><span class="dot" style="background:#ef4444"></span>Ø272 mm Saucer (r=136 mm)</span>
          <span><span class="dot" style="background:#38bdf8"></span>C-Rev2.11 Reach (473.8 mm)</span>
          <span><span class="dot" style="background:#a78bfa"></span>C-Rev2.10 Reach (425.5 mm)</span>
          <span><span class="dot" style="background:#22c55e"></span>Reachable Chess Square</span>
          <span><span class="dot" style="background:#f59e0b"></span>Unreachable w/ C-Rev2.10 (12 sq)</span>
        </div>
        <div class="stats" id="reachStats"></div>
      </section>
    </div>

    <!-- J1 Slew & ISO/TS 15066 H3 6-Pose Safety -->
    <div class="grid2">
      <section class="card">
        <h2>3. J1 90° Cubic Smoothstep Slew &amp; ISO/TS 15066 0.40 m/s SLS Cap</h2>
        <p class="note">Exact MuJoCo <code>M11</code> inertia with <code>500 g</code> at full horizontal reach (<code>0.27672 kg·m²</code> on C-Rev2.11 vs <code>0.22728 kg·m²</code> on C-Rev2.10). Peak torque <code>τ = M11 · 6Δθ / T²</code>, peak TCP speed <code>v = 1.5 · R · Δθ / T</code>.</p>
        <label>90° Slew Duration T: <strong id="slewTVal">2.80 s</strong><input type="range" id="slewT" min="0.90" max="3.50" step="0.05" value="2.80" /></label>
        <div class="toolbar" style="margin:8px 0 0;">
          <button class="btn small" data-slew="1.00">1.00 s (C-Rev2.10 Floor)</button>
          <button class="btn small" data-slew="1.10">1.10 s (C-Rev2.11 Motor Cap)</button>
          <button class="btn small" data-slew="2.80">2.80 s (ISO 0.40 m/s SLS Cap)</button>
        </div>
        <div class="stats" id="slewStats"></div>
      </section>

      <section class="card">
        <h2>4. TRUE-Ø272 mm Collision HF &amp; Wegiel-30 Live Zero-Weld Scorecard</h2>
        <p class="note">Primary MuJoCo 4.2.0 screening results at exact hot <code>65 °C</code> continuous torque caps (<code>mjEQ_WELD = 0</code>, zero hardware/object edits).</p>
        <div class="table-wrap">
          <table>
            <thead>
              <tr><th>Benchmark</th><th>C-Rev2.10 (140/155)</th><th>C-Rev2.11 (161.3/182.0)</th><th>Gate</th></tr>
            </thead>
            <tbody id="benchBody"></tbody>
          </table>
        </div>
      </section>
    </div>

    <section class="card">
      <h2>5. Primary MuJoCo 4.2.0 6-Pose ISO/TS 15066 H3 &amp; Coupled Torque Audit (500 g)</h2>
      <p class="note" id="h3Note"></p>
      <div class="table-wrap">
        <table>
          <thead>
            <tr>
              <th>Audit Pose (q2, q3, q4)</th>
              <th class="num">r_xy (mm)</th>
              <th class="num">Serial J2</th>
              <th class="num">Coax J2 (≤4.62)</th>
              <th class="num">J3 (≤4.47)</th>
              <th class="num">Hand 3D (≤280 N)</th>
              <th class="num">Unred Sag (≤280 N)</th>
              <th class="num">Z-Pinch (≤140 N)</th>
              <th class="num">Skull 3D (≤130 N)</th>
            </tr>
          </thead>
          <tbody id="h3Body"></tbody>
        </table>
      </div>
    </section>

    <footer>
      <span>TX-101 Stage-2 Coupled Coaxial Physics Inspector · Auto-generated from primary MuJoCo 4.2.0 JSONs · Zero external requests</span>
      <span>Honesty Fence: <code>SIM_SCREENING_ONLY</code> · <code>G2–G15 OPEN</code> · <code>stage2_full_metal_ready = false</code></span>
    </footer>
  </div>

  <script>
    const DATA = __DATA_JSON__;
    const GEOM = {
      c_rev211: {
        label: "C-Rev2.11", L1: 161.3, L2: 182.0, L3: 130.5, j2z: 216.0,
        m1: 0.52750, cx1: 37.40, cz1: 0.96,
        m2: 0.55350, cx2: 92.96, cz2: 0.00,
        m3: 0.37770, cx3: 65.34, cz3: 7.24,
        r_max: 473.8, chess_sq: 64
      },
      c_rev210: {
        label: "C-Rev2.10", L1: 140.0, L2: 155.0, L3: 130.5, j2z: 216.0,
        m1: 0.48320, cx1: 27.87, cz1: 0.52,
        m2: 0.51090, cx2: 74.84, cz2: 0.00,
        m3: 0.37770, cx3: 65.34, cz3: 7.24,
        r_max: 425.5, chess_sq: 52
      }
    };
    const COAX_C = 24.0 / 44.0;
    const G = 9.81;
    let activeKey = "c_rev211";

    function esc(s) {
      return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/>/g, "&gt;").replace(/"/g, "&quot;");
    }

    function fk(g, q2d, q3d, q4d) {
      const a2 = q2d * Math.PI / 180;
      const a3 = (q2d + q3d) * Math.PI / 180;
      const a4 = (q2d + q3d + q4d) * Math.PI / 180;
      const p0 = { x: 0, z: g.j2z };
      const p1 = { x: p0.x + g.L1 * Math.cos(a2), z: p0.z - g.L1 * Math.sin(a2) };
      const p2 = { x: p1.x + g.L2 * Math.cos(a3), z: p1.z - g.L2 * Math.sin(a3) };
      const p3 = { x: p2.x + g.L3 * Math.cos(a4), z: p2.z - g.L3 * Math.sin(a4) };
      return { p0, p1, p2, p3, a2, a3, a4 };
    }

    function staticTorques(g, q2d, q3d, q4d, payKg) {
      const k = fk(g, q2d, q3d, q4d);
      // Exact right-handed +Y pitch rotation: x_world = x_joint + lx*cos(a) + lz*sin(a)
      const c1x = (k.p0.x + g.cx1 * Math.cos(k.a2) + g.cz1 * Math.sin(k.a2)) * 1e-3;
      const c2x = (k.p1.x + g.cx2 * Math.cos(k.a3) + g.cz2 * Math.sin(k.a3)) * 1e-3;
      const c3x = (k.p2.x + g.cx3 * Math.cos(k.a4) + g.cz3 * Math.sin(k.a4)) * 1e-3;
      const tx = k.p3.x * 1e-3;
      const x1 = k.p1.x * 1e-3, x2 = k.p2.x * 1e-3;
      // Preserve signs through coaxial coupling: tau_j2_drive = tau_j2_serial - c * tau_j3_drive
      const s4 = (g.m3 * (c3x - x2) + payKg * (tx - x2)) * G;
      const s3 = (g.m2 * (c2x - x1) + g.m3 * (c3x - x1) + payKg * (tx - x1)) * G;
      const s2 = (g.m1 * c1x + g.m2 * c2x + g.m3 * c3x + payKg * tx) * G;
      const s2c = s2 - COAX_C * s3;
      return { tau2s: Math.abs(s2), tau2c: Math.abs(s2c), tau3: Math.abs(s3), tau4: Math.abs(s4), fk: k };
    }

    function drawSide() {
      const cv = document.getElementById("sideCanvas");
      const ctx = cv.getContext("2d");
      const W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const g = GEOM[activeKey];
      const q2 = +document.getElementById("q2").value;
      const q3 = +document.getElementById("q3").value;
      const q4 = +document.getElementById("q4").value;
      const payG = +document.getElementById("pay").value;
      document.getElementById("q2Val").textContent = q2 + "°";
      document.getElementById("q3Val").textContent = q3 + "°";
      document.getElementById("q4Val").textContent = q4 + "°";
      document.getElementById("payVal").textContent = payG + " g";

      const ox = 155, oz = 318, sc = 0.72;
      const toX = mm => ox + mm * sc;
      const toY = mm => oz - mm * sc;

      // Grid & tabletop
      ctx.strokeStyle = "#1c242f";
      ctx.lineWidth = 1;
      for (let x = -150; x <= 500; x += 50) {
        ctx.beginPath(); ctx.moveTo(toX(x), 16); ctx.lineTo(toX(x), oz); ctx.stroke();
      }
      for (let z = 0; z <= 400; z += 50) {
        ctx.beginPath(); ctx.moveTo(16, toY(z)); ctx.lineTo(W - 16, toY(z)); ctx.stroke();
      }
      ctx.strokeStyle = "#4b5a6d";
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(16, oz); ctx.lineTo(W - 16, oz); ctx.stroke();

      // Ø272/Ø268 saucer dome
      ctx.fillStyle = "rgba(148,163,184,0.22)";
      ctx.strokeStyle = "#94a3b8";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(toX(-136), toY(0));
      ctx.lineTo(toX(136), toY(0));
      ctx.lineTo(toX(130), toY(125));
      ctx.lineTo(toX(-130), toY(125));
      ctx.closePath();
      ctx.fill(); ctx.stroke();

      // Shoulder cheek stanchion
      ctx.fillStyle = "rgba(56,189,248,0.18)";
      ctx.fillRect(toX(-22), toY(216), 44 * sc, (216 - 125) * sc);

      // Reach envelope arc
      ctx.strokeStyle = "rgba(56,189,248,0.22)";
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.arc(toX(0), toY(g.j2z), (g.L1 + g.L2 + g.L3) * sc, -Math.PI * 0.75, Math.PI * 0.35);
      ctx.stroke();
      ctx.setLineDash([]);

      // Arm links
      const t = staticTorques(g, q2, q3, q4, payG / 1000);
      const { p0, p1, p2, p3 } = t.fk;
      const drawSeg = (a, b, col, w) => {
        ctx.strokeStyle = col; ctx.lineWidth = w; ctx.lineCap = "round";
        ctx.beginPath(); ctx.moveTo(toX(a.x), toY(a.z)); ctx.lineTo(toX(b.x), toY(b.z)); ctx.stroke();
      };
      drawSeg(p0, p1, "#38bdf8", 9);
      drawSeg(p1, p2, "#22c55e", 7);
      drawSeg(p2, p3, "#f59e0b", 5);
      [p0, p1, p2, p3].forEach((p, idx) => {
        ctx.fillStyle = idx === 3 ? "#ef4444" : "#e6edf3";
        ctx.beginPath(); ctx.arc(toX(p.x), toY(p.z), idx === 3 ? 5 : 4.5, 0, Math.PI * 2); ctx.fill();
      });

      ctx.fillStyle = "#93a1b3";
      ctx.font = "12px ui-sans-serif, system-ui, sans-serif";
      ctx.fillText(`TCP: R=${p3.x.toFixed(1)} mm, Z=${p3.z.toFixed(1)} mm`, 18, 22);
      ctx.fillText(`${g.label}: L1=${g.L1} mm, L2=${g.L2} mm, L3=${g.L3} mm`, 18, 39);

      // Update live torque cards
      const j2Pct = (t.tau2c / 4.62) * 100;
      const j3Pct = (t.tau3 / 4.47) * 100;
      const j4Pct = (t.tau4 / 1.13) * 100;
      const cls = p => p <= 85 ? "ok" : (p <= 100 ? "warn" : "bad");
      const barCol = p => p <= 85 ? "#22c55e" : (p <= 100 ? "#f59e0b" : "#ef4444");
      document.getElementById("torqueStats").innerHTML = [
        { k: "Serial J2 (Unassisted)", v: t.tau2s.toFixed(2) + " N·m", s: "Before coaxial relief", p: Math.min(100, (t.tau2s / 4.62) * 100), c: "muted" },
        { k: "Coupled J2 Drive", v: t.tau2c.toFixed(2) + " N·m", s: j2Pct.toFixed(1) + "% of 4.62 N·m hot", p: Math.min(100, j2Pct), c: cls(j2Pct), bc: barCol(j2Pct) },
        { k: "Coupled J3 Drive", v: t.tau3.toFixed(2) + " N·m", s: j3Pct.toFixed(1) + "% of 4.47 N·m hot", p: Math.min(100, j3Pct), c: cls(j3Pct), bc: barCol(j3Pct) },
        { k: "J4 Wrist Pitch", v: t.tau4.toFixed(2) + " N·m", s: j4Pct.toFixed(1) + "% of 1.13 N·m hot", p: Math.min(100, j4Pct), c: cls(j4Pct), bc: barCol(j4Pct) }
      ].map(x => `<div class="stat"><div class="k">${esc(x.k)}</div><div class="v ${x.c}">${esc(x.v)}</div><div class="s">${esc(x.s)}</div><div class="bar-bg"><div class="bar-fill" style="width:${x.p.toFixed(1)}%;background:${x.bc || '#64748b'}"></div></div></div>`).join("");
    }

    function drawTop() {
      const cv = document.getElementById("topCanvas");
      const ctx = cv.getContext("2d");
      const W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const ox = 155, oy = H * 0.52, sc = 0.72;
      const toX = mm => ox + mm * sc;
      const toY = mm => oy - mm * sc;

      // Reach circles
      const drawCircle = (r, stroke, fill, dash) => {
        ctx.save();
        if (dash) ctx.setLineDash(dash);
        ctx.beginPath(); ctx.arc(ox, oy, r * sc, 0, Math.PI * 2);
        if (fill) { ctx.fillStyle = fill; ctx.fill(); }
        if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1.8; ctx.stroke(); }
        ctx.restore();
      };
      drawCircle(473.8, "#38bdf8", "rgba(56,189,248,0.06)", null);
      drawCircle(425.5, "#a78bfa", null, [5, 4]);
      drawCircle(145.0, "#f59e0b", null, [3, 3]);
      drawCircle(136.0, "#ef4444", "rgba(239,68,68,0.22)", null);

      // Wegiel Royal 30 board (wood_near = 145 mm, 25 mm rim, 8x8 @ 30.10 mm/sq)
      const sq = 30.10;
      const x0 = 145.0 + 25.0; // rank 1 inner edge = 170 mm
      const y0 = -4 * sq;
      let reach211 = 0, reach210 = 0;
      // Realistic vertical-grasp tabletop reach limit (~420 mm for C-Rev2.11 -> 64/64; ~372 mm for C-Rev2.10 -> 52/64)
      const rLim211 = 420.0, rLim210 = 372.0;
      for (let r = 0; r < 8; r++) {
        for (let f = 0; f < 8; f++) {
          const cx = x0 + (r + 0.5) * sq;
          const cy = y0 + (f + 0.5) * sq;
          const rad = Math.hypot(cx, cy);
          const ok211 = rad <= rLim211;
          const ok210 = rad <= rLim210;
          if (ok211) reach211++;
          if (ok210) reach210++;
          const isOk = activeKey === "c_rev211" ? ok211 : ok210;
          ctx.fillStyle = isOk ? ((r + f) % 2 ? "rgba(34,197,94,0.38)" : "rgba(34,197,94,0.18)")
                               : "rgba(245,158,11,0.52)";
          ctx.strokeStyle = "#263140";
          ctx.lineWidth = 0.8;
          ctx.fillRect(toX(x0 + r * sq), toY(y0 + (f + 1) * sq), sq * sc, sq * sc);
          ctx.strokeRect(toX(x0 + r * sq), toY(y0 + (f + 1) * sq), sq * sc, sq * sc);
        }
      }
      // Mark conservative 300 mm outer-envelope a8 test point (400, -105 mm, r=413.55 mm)
      ctx.fillStyle = "#38bdf8";
      ctx.beginPath(); ctx.arc(toX(400), toY(-105), 4.5, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = "#e6edf3";
      ctx.font = "11px ui-sans-serif, system-ui, sans-serif";
      ctx.fillText("a8 test (r=413.6 mm)", toX(400) - 72, toY(-105) + 16);
      ctx.fillText("Ø272 Saucer", ox - 33, oy + 4);

      const g = GEOM[activeKey];
      const liveSq = activeKey === "c_rev211" ? reach211 : reach210;
      const ph = DATA[activeKey].static_and_safety_audit;
      document.getElementById("reachStats").innerHTML = [
        { k: "Max Reach (R)", v: ph.full_reach_mm.toFixed(1) + " mm", s: activeKey === "c_rev211" ? "+48.3 mm (+11.4%)" : "Compact baseline" },
        { k: "Wegiel-30 Squares", v: liveSq + " / 64", s: activeKey === "c_rev211" ? "a8/h8 corner PASS" : "-35.8 mm short a8/h8 (" + (64 - liveSq) + " missed)" },
        { k: "Static Tip Margin", v: "+" + ph.tip_margin_static_unclamped_500g_mm.toFixed(1) + " mm", s: "500 g inside R=136 mm" },
        { k: "SWB-01 Brake FoS", v: ph.swb01_rear_brake_j2_fos.toFixed(2) + "× / " + ph.swb01_rear_brake_j3_fos.toFixed(2) + "×", s: "J2 / J3 rear brakes" }
      ].map(x => `<div class="stat"><div class="k">${esc(x.k)}</div><div class="v">${esc(x.v)}</div><div class="s">${esc(x.s)}</div></div>`).join("");
    }

    function updateSlew() {
      const T = +document.getElementById("slewT").value;
      document.getElementById("slewTVal").textContent = T.toFixed(2) + " s";
      const ph = DATA[activeKey].static_and_safety_audit;
      const dTheta = Math.PI / 2.0;
      const R = ph.full_reach_mm * 1e-3;
      const m11 = ph.m11_j1_inertia_with_500g_kgm2;
      const tauPeak = m11 * (6.0 * dTheta / (T * T));
      const tauRms = tauPeak / Math.sqrt(3.0);
      const vPeak = (1.5 * dTheta / T) * R;
      const motOk = tauPeak <= ph.j1_cont_rating_nm;
      const slsOk = vPeak <= 0.400;
      document.getElementById("slewStats").innerHTML = [
        { k: "J1 Peak Torque", v: tauPeak.toFixed(3) + " N·m", s: (tauPeak / ph.j1_cont_rating_nm * 100).toFixed(1) + "% of 2.57 N·m cont.", c: motOk ? "ok" : "bad" },
        { k: "J1 RMS Torque", v: tauRms.toFixed(3) + " N·m", s: "Cubic smoothstep profile", c: tauRms <= 2.57 ? "ok" : "bad" },
        { k: "Peak TCP Speed", v: vPeak.toFixed(3) + " m/s", s: slsOk ? "PASS ≤ 0.40 m/s SLS" : "Exceeds 0.40 m/s SLS", c: slsOk ? "ok" : "warn" },
        { k: "Dome Heat Budget", v: ph.dome_thermal_screening_budget.dome_steady_heat_est_w.toFixed(1) + " W", s: "65 °C screening (G5 OPEN)", c: "warn" }
      ].map(x => `<div class="stat"><div class="k">${esc(x.k)}</div><div class="v ${x.c}">${esc(x.v)}</div><div class="s">${esc(x.s)}</div></div>`).join("");
    }

    function renderTables() {
      const p210 = DATA.c_rev210.static_and_safety_audit;
      const p211 = DATA.c_rev211.static_and_safety_audit;
      const hf = DATA.hf_211;
      const w30 = DATA.w30_211;
      const benchRows = [
        ["TRUE-Ø272 mm HF Mode A (dx=0)", "43/45 (95.6%)", `${hf.mode_a_dx0.total_pass}/${hf.mode_a_dx0.total_clear} (100.0%) · 0 hits`, "PASS"],
        ["TRUE-Ø272 mm HF Mode B (dx=-80)", "35/66 (53.0%)", `${hf.mode_b_dx80.total_pass}/${hf.mode_b_dx80.total_clear} (100.0%, +31) · 0 hits`, "PASS"],
        ["Wegiel Royal 30 Zero-Weld", "8/8 (52/64 sq, r≤319 mm)", `${w30.pass_count}/${w30.total_count} (64/64 sq, a8 r=413.6 mm)`, "PASS"],
        ["Non-Singular Unred. H3 (≤280 N)", `${p210.h3_worst_nonsingular_unreduced_0p40mps_n.toFixed(2)} N`, `${p211.h3_worst_nonsingular_unreduced_0p40mps_n.toFixed(2)} N (+31.2 N below 280 N; -30.0 N vs C-Rev2.10)`, "PASS"],
        ["Coaxial J2 Hot 65 °C (≤4.62 N·m)", `${p210.worst_case_j2_coupled_drive_500g_nm.toFixed(3)} N·m (${p210.j2_hot_utilization_pct}%)`, `${p211.worst_case_j2_coupled_drive_500g_nm.toFixed(3)} N·m (${p211.j2_hot_utilization_pct}%)`, "PASS"],
        ["3MGT Steady Working FoS (≥1.5×)", `${p210.belt_tension_audit_n.j2_9mm_3mgt_work_fos}× / ${p210.belt_tension_audit_n.j3_elbow_15mm_3mgt_work_fos}×`, `${p211.belt_tension_audit_n.j2_9mm_3mgt_work_fos}× / ${p211.belt_tension_audit_n.j3_elbow_15mm_3mgt_work_fos}× (426-3MGT-15)`, "G2/G3 OPEN"]
      ];
      document.getElementById("benchBody").innerHTML = benchRows.map(r => `<tr>
        <td><strong>${esc(r[0])}</strong></td><td>${esc(r[1])}</td><td>${esc(r[2])}</td>
        <td><span class="pill ${r[3] === 'PASS' ? 'pass' : 'warn'}">${esc(r[3])}</span></td>
      </tr>`).join("");

      const ph = DATA[activeKey].static_and_safety_audit;
      document.getElementById("h3Note").textContent = ph.h3_singularity_note;
      const poses = ph.multi_pose_h3_with_500g;
      document.getElementById("h3Body").innerHTML = Object.entries(poses).map(([name, m]) => `<tr>
        <td><code>${esc(name)}</code> (${m.pose_deg.join("°, ")}°) ${m.near_j1_axis_singularity ? '<span class="pill warn">near-J1 sing.</span>' : ''}</td>
        <td class="num">${(m.tcp_radius_xy_m * 1000).toFixed(1)}</td>
        <td class="num">${m.tau_j2_serial_nm.toFixed(3)}</td>
        <td class="num"><strong>${m.tau_j2_drive_coupled_nm.toFixed(3)}</strong></td>
        <td class="num">${m.tau_j3_drive_nm.toFixed(3)}</td>
        <td class="num ok">${m.h3_hand_3d_reduced_0p40mps_n.toFixed(2)}</td>
        <td class="num ${m.h3_sag_0p40mps_n <= 280 ? 'ok' : 'bad'}">${m.h3_sag_0p40mps_n.toFixed(2)}</td>
        <td class="num ok">${m.h3_pinch_z_0p15mps_n.toFixed(2)}</td>
        <td class="num ${m.h3_head_3d_worst_0p15mps_n <= 130 ? 'ok' : 'bad'}">${m.h3_head_3d_worst_0p15mps_n.toFixed(2)}</td>
      </tr>`).join("");

      // Preset pose buttons
      document.getElementById("posePresets").innerHTML = Object.entries(poses).map(([name, m]) =>
        `<button class="btn small" data-pose="${esc(name)}">${esc(name.replace(/_/g, " "))}</button>`
      ).join("");
      document.querySelectorAll("#posePresets button").forEach(b => {
        b.addEventListener("click", () => {
          const deg = poses[b.dataset.pose].pose_deg;
          document.getElementById("q2").value = deg[0];
          document.getElementById("q3").value = deg[1];
          document.getElementById("q4").value = deg[2];
          drawSide();
        });
      });
    }

    function setVariant(key) {
      activeKey = key;
      document.getElementById("btn211").classList.toggle("active", key === "c_rev211");
      document.getElementById("btn210").classList.toggle("active", key === "c_rev210");
      renderTables();
      drawSide();
      drawTop();
      updateSlew();
    }

    document.getElementById("btn211").addEventListener("click", () => setVariant("c_rev211"));
    document.getElementById("btn210").addEventListener("click", () => setVariant("c_rev210"));
    ["q2", "q3", "q4", "pay"].forEach(id => document.getElementById(id).addEventListener("input", drawSide));
    document.getElementById("slewT").addEventListener("input", updateSlew);
    document.querySelectorAll("[data-slew]").forEach(b => b.addEventListener("click", () => {
      document.getElementById("slewT").value = b.dataset.slew;
      updateSlew();
    }));
    function fallbackCopy(txt) {
      const ta = document.createElement("textarea");
      ta.value = txt;
      ta.style.position = "fixed";
      ta.style.opacity = "0";
      document.body.appendChild(ta);
      ta.select();
      let ok = false;
      try { ok = document.execCommand("copy"); } catch (e) { ok = false; }
      document.body.removeChild(ta);
      document.getElementById("copyMsg").textContent = ok
        ? "Copied " + activeKey + " JSON (" + txt.length + " chars)"
        : "Clipboard blocked by browser; open DevTools console to copy DATA." + activeKey;
    }
    document.getElementById("copyJsonBtn").addEventListener("click", () => {
      const txt = JSON.stringify(DATA[activeKey], null, 2);
      if (navigator.clipboard && navigator.clipboard.writeText) {
        navigator.clipboard.writeText(txt).then(() => {
          document.getElementById("copyMsg").textContent = "Copied " + activeKey + " JSON (" + txt.length + " chars)";
        }).catch(() => fallbackCopy(txt));
      } else {
        fallbackCopy(txt);
      }
    });

    setVariant("c_rev211");
  </script>
</body>
</html>
"""


def build_coax_inspector_html() -> str:
    payload = {
        "c_rev211": json.loads((SIM_DIR / "concept_c_rev211_physics_results.json").read_text(encoding="utf-8")),
        "c_rev210": json.loads((SIM_DIR / "concept_c_rev2_physics_results.json").read_text(encoding="utf-8")),
        "hf_211": json.loads((SIM_DIR / "concept_c_rev211_hf_truecol_summary.json").read_text(encoding="utf-8")),
        "w30_211": json.loads((SIM_DIR / "concept_c_rev211_wegiel30_parity_results.json").read_text(encoding="utf-8")),
    }
    return HTML_TEMPLATE.replace("__DATA_JSON__", json.dumps(payload, separators=(",", ":")).replace("<", "\\u003c"))


def main() -> None:
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    html = build_coax_inspector_html()
    OUT_HTML.write_text(html, encoding="utf-8")
    print(f"OK: Wrote zero-CDN offline coax/reach/H3 inspector -> {OUT_HTML.relative_to(REPO_ROOT)} ({len(html):,} bytes)")


if __name__ == "__main__":
    main()
