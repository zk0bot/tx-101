#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Bit-exact parity, zero-CDN/XSS security, and live Node.js math tests for tools/rev211-stage2b-explorer/index.html."""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
BUILDER = REPO_ROOT / "cad" / "build_rev211_stage2b_explorer.py"
OUT_HTML = REPO_ROOT / "tools" / "rev211-stage2b-explorer" / "index.html"
J6_JSON = REPO_ROOT / "docs" / "concept_c_rev211_j6_guide_and_wear_sock_study.json"
A01_JSON = REPO_ROOT / "docs" / "concept_c_rev211_stage2b_a01_feasibility_audit.json"
ZVD_JSON = REPO_ROOT / "docs" / "concept_c_rev211_zvd_belt_flex_study.json"


def _extract_script(html: str) -> str:
    m = re.search(r"<script>\s*(.*?)\s*</script>", html, flags=re.S)
    assert m is not None, "Missing inline <script> block"
    return m.group(1)


def test_stage2b_explorer_bit_exact_zero_cdn_and_no_xss_sinks() -> None:
    proc = subprocess.run(
        [sys.executable, str(BUILDER), "--check"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"--check failed:\n{proc.stdout}\n{proc.stderr}"

    html = OUT_HTML.read_text(encoding="utf-8")
    # Zero external CDNs / URLs, zero dangerous DOM sinks, zero fabricated pricing
    assert "http://" not in html and "https://" not in html
    for bad_sink in ("innerHTML", "outerHTML", "insertAdjacentHTML", "document.write"):
        assert bad_sink not in html
    assert "$" not in html
    assert "SIM_SCREENING_ONLY" in html and "G2-G15 OPEN" in html


def test_stage2b_explorer_live_node_math_parity_and_security(tmp_path: Path) -> None:
    if shutil.which("node") is None:
        pytest.skip("node not installed")
    html = OUT_HTML.read_text(encoding="utf-8")
    js = _extract_script(html)
    j6 = json.loads(J6_JSON.read_text(encoding="utf-8"))
    a01 = json.loads(A01_JSON.read_text(encoding="utf-8"))
    zvd = json.loads(ZVD_JSON.read_text(encoding="utf-8"))

    harness = r"""
const assert = require("assert");
const vm = require("vm");
const fs = require("fs");
const src = fs.readFileSync(process.argv[1], "utf8");
const html = fs.readFileSync(process.argv[5], "utf8");

// --- Part A: Pure solver parity & security hardening ---
const mod = { exports: {} };
vm.runInNewContext(src, { module: mod, exports: mod.exports, Math, Number, Object, Array, JSON, RegExp, String, Boolean, RangeError });
const api = mod.exports;

const refJ6 = JSON.parse(process.argv[2]);
const refA01 = JSON.parse(process.argv[3]);
const refZvd = JSON.parse(process.argv[4]);

// 1. PLG52 pinion tooth-root parity vs Python SSOT (18T, 20T, 22T, 24T)
for (const [label, z] of [["18T", 18], ["20T", 20], ["22T", 22], ["24T", 24]]) {
  const ref = refA01.plg52_pinion_bore_audit.pinion_tooth_root_walls_mm[label];
  assert(Math.abs(Number(api.computePlg52PinionWalls(z, "d12_key").wallMm.toFixed(2)) - ref.wall_over_12mm_din6885_keyway_mm) < 1e-6);
  assert(Math.abs(Number(api.computePlg52PinionWalls(z, "d12_dflat").wallMm.toFixed(2)) - ref.wall_over_12mm_d_flat_mm) < 1e-6);
  assert(Math.abs(Number(api.computePlg52PinionWalls(z, "d10_key").wallMm.toFixed(2)) - ref.wall_over_10mm_din6885_keyway_mm) < 1e-6);
}
assert.strictEqual(api.computePlg52PinionWalls(18, "d12_key").breakthrough, true);
assert.strictEqual(api.computePlg52PinionWalls(22, "d12_key").viable, true);

// 2. ZVD STO floor & fn parity vs Python SSOT
const j3I = refZvd.physics_anchors.mujoco_link_inertias_kgm2.J3_elbow.outstretched_500g;
const z211 = api.computeZvdStoMetrics(160.0, 2.954, j3I, 0.06);
const za01 = api.computeZvdStoMetrics(160.0, 3.216, j3I, 0.06);
assert(Math.abs(z211.fnHz - refZvd.zvd_shapers.J3_500g_nominal.fn_hz) < 1e-3);
assert(Math.abs(z211.kFloorNmRad - 94.1) < 1e-6);
assert(Math.abs(za01.kFloorNmRad - 102.4) < 1e-6);

// 3. J6 guide mechanics parity vs Python SSOT (exact 16:14 input-shaft mapping)
for (const [k, g] of Object.entries(refJ6.study1_j6_guide_mechanics)) {
  const r = api.computeJ6GuideMechanics(g.mu, g.l_bearing_mm, g.l_arm_mm, g.seal_preload_drag_n, 0.88, g.is_rolling_guide);
  assert(Math.abs(r.fDriveN - g.f_drive_per_jaw_n) < 0.01, k + " fDrive mismatch");
  assert(Math.abs(r.hystPct - g.force_loss_hysteresis_pct) < 0.05, k + " hyst mismatch");
  assert(Math.abs(r.tau16tEtaNm - g.tau_16t_input_eta88_nm) < 0.001, k + " tau16t mismatch");
  assert(Math.abs(r.fPinchMaxAt0p16Nm - g.max_pinch_at_0p16nm_eta88_n) < 0.02, k + " fPinchMax mismatch");
}

// 4. Wear-sock shunt parity vs Python SSOT (exact 2.35 mm pad span + 13 mm toe)
for (const opt of refJ6.study2_wear_sock_options) {
  const r = api.computeWearSockShunt(opt.youngs_modulus_mpa, opt.front_wall_mm, opt.side_wall_mm, opt.pad_flexure_stiffness_bench_tbd_n_mm);
  assert(Math.abs(r.kShuntNmm - opt.k_shunt_n_mm) < 0.01, opt.option_id + " kShunt mismatch");
  assert(Math.abs(r.shuntPct - opt.force_shunt_attenuation_pct) < 0.02, opt.option_id + " shuntPct mismatch");
  assert(Math.abs(r.retrofitClosedGapMm - opt.retrofit_closed_gap_raw_mm) < 1e-6, opt.option_id + " gap mismatch");
}

// 5. Security hardening: Object.create(null) prototype safety, CSV formula neutralization, RangeError guards
for (const raw of ["", "{bad", "[]", '{"__proto__":{"polluted":true},"S2B-01":true,"x":"bad"}']) {
  const obj = api.safeLoadStorageObj(raw);
  assert.strictEqual(Object.getPrototypeOf(obj), null);
  assert.strictEqual(({}).polluted, undefined);
}
for (const bad of ["=cmd", "+1+1", "-2", "@sum", "\ufeff=1", "|calc"]) {
  assert(api.csvCell(bad).startsWith('"\''), "CSV did not neutralize " + bad);
}
assert.throws(() => api.computePlg52PinionWalls(5, "d10_key"), RangeError);
assert.throws(() => api.computePlg52PinionWalls(20, "bad"), RangeError);
assert.throws(() => api.computeZvdStoMetrics(0, 3.0, 0.07, 0.06), RangeError);
assert.throws(() => api.computeJ6GuideMechanics(1.5, 49, 70, 0, 0.88, false), RangeError);
assert.throws(() => api.computeWearSockShunt(-1, 0.4, 0.5, 150), RangeError);

// --- Part B: Full Mock-DOM DOMContentLoaded + Preset + Tab + Export Runtime Verification ---
function makeNode(tag, id, initVal, rangeSpec) {
  const classes = new Set();
  const listeners = Object.create(null);
  const attrs = Object.create(null);
  const children = [];
  function sanitizeVal(v) {
    if (!rangeSpec) return String(v);
    let num = Number(v);
    if (!Number.isFinite(num)) num = rangeSpec.min;
    num = Math.min(rangeSpec.max, Math.max(rangeSpec.min, num));
    if (rangeSpec.step > 0) {
      const steps = Math.round((num - rangeSpec.min) / rangeSpec.step);
      num = Math.min(rangeSpec.max, rangeSpec.min + steps * rangeSpec.step);
      num = Number(num.toFixed(6));
    }
    return String(num);
  }
  let _val = initVal !== undefined ? sanitizeVal(initVal) : "";
  const node = {
    tagName: tag.toUpperCase(),
    id: id || "",
    get value() { return _val; },
    set value(v) { _val = sanitizeVal(v); },
    checked: false,
    textContent: "",
    className: "",
    dataset: Object.create(null),
    width: 520,
    height: 320,
    children,
    classList: {
      add: (c) => classes.add(c),
      remove: (c) => classes.delete(c),
      toggle: (c, force) => (force === undefined ? (classes.has(c) ? classes.delete(c) : classes.add(c)) : (force ? classes.add(c) : classes.delete(c))),
      contains: (c) => classes.has(c),
    },
    get firstChild() { return children[0] || null; },
    appendChild(ch) { children.push(ch); return ch; },
    removeChild(ch) { const i = children.indexOf(ch); if (i >= 0) children.splice(i, 1); return ch; },
    setAttribute(k, v) { attrs[k] = String(v); },
    getAttribute(k) { return attrs[k]; },
    addEventListener(ev, fn) { (listeners[ev] = listeners[ev] || []).push(fn); },
    dispatch(ev) { for (const fn of (listeners[ev] || [])) fn({ target: node }); },
    click() { node.dispatch("click"); },
    getContext() {
      return {
        clearRect() {}, beginPath() {}, arc() {}, stroke() {}, fill() {},
        setLineDash() {}, fillRect() {}, strokeRect() {}, fillText() {},
        moveTo() {}, lineTo() {},
      };
    },
  };
  return node;
}

function collectText(node) {
  let out = node.textContent || "";
  for (const ch of node.children) out += " " + collectText(ch);
  return out;
}

const byId = Object.create(null);
// Parse all id="..." elements from the real generated HTML + initial values for selects/inputs
const tagRe = /<(input|select|section|table|div|span|p|canvas|button)\b([^>]*)>/gi;
let m;
while ((m = tagRe.exec(html)) !== null) {
  const tag = m[1].toLowerCase();
  const attrStr = m[2];
  const idM = /\bid="([^"]+)"/.exec(attrStr);
  if (!idM) continue;
  const valM = /\bvalue="([^"]*)"/.exec(attrStr);
  let rangeSpec = null;
  if (tag === "input" && /\btype="range"/.test(attrStr)) {
    const minM = /\bmin="([^"]*)"/.exec(attrStr);
    const maxM = /\bmax="([^"]*)"/.exec(attrStr);
    const stepM = /\bstep="([^"]*)"/.exec(attrStr);
    rangeSpec = {
      min: minM ? Number(minM[1]) : 0,
      max: maxM ? Number(maxM[1]) : 100,
      step: stepM ? Number(stepM[1]) : 1,
    };
  }
  byId[idM[1]] = makeNode(tag, idM[1], valM ? valM[1] : "", rangeSpec);
}
// Set initial selected values for <select> elements from HTML <option ... selected>
const selRe = /<select\b[^>]*\bid="([^"]+)"[^>]*>([\s\S]*?)<\/select>/gi;
while ((m = selRe.exec(html)) !== null) {
  const selId = m[1];
  const body = m[2];
  const optSel = /<option\b[^>]*value="([^"]+)"[^>]*\bselected\b/i.exec(body) || /<option\b[^>]*value="([^"]+)"/i.exec(body);
  if (optSel && byId[selId]) byId[selId].value = optSel[1];
}

const navButtons = [];
const navRe = /<button\b[^>]*\bdata-tab="([^"]+)"[^>]*>/gi;
while ((m = navRe.exec(html)) !== null) {
  const b = makeNode("button", "");
  b.setAttribute("data-tab", m[1]);
  b.dataset.tab = m[1];
  navButtons.push(b);
}
assert.strictEqual(navButtons.length, 4, "Expected 4 tab nav buttons");
const tabSections = ["t1", "t2", "t3", "t4"].map((id) => byId[id]);

const storage = Object.create(null);
const downloads = [];
const docListeners = Object.create(null);
const bodyNode = makeNode("body", "body");
const mockDoc = {
  body: bodyNode,
  getElementById(id) {
    assert(byId[id], "Missing DOM element id in generated HTML: " + id);
    return byId[id];
  },
  querySelectorAll(sel) {
    if (sel === "#tabNav button" || sel === "nav button") return navButtons;
    if (sel === "main section.tab" || sel === "section.tab") return tabSections;
    return [];
  },
  createElement(tag) { return makeNode(tag, ""); },
  addEventListener(ev, fn) { (docListeners[ev] = docListeners[ev] || []).push(fn); },
};

const mockMod = { exports: {} };
const mockWin = {
  localStorage: {
    getItem: (k) => (Object.prototype.hasOwnProperty.call(storage, k) ? storage[k] : null),
    setItem: (k, v) => { storage[k] = String(v); },
  },
};
class MockBlob {
  constructor(parts, opts) { this.text = parts.join(""); this.type = (opts && opts.type) || ""; }
}
const mockURL = {
  createObjectURL(blob) { downloads.push(blob); return "blob:mock-" + downloads.length; },
  revokeObjectURL() {},
};

vm.runInNewContext(src, {
  module: mockMod,
  exports: mockMod.exports,
  document: mockDoc,
  window: mockWin,
  Blob: MockBlob,
  URL: mockURL,
  Math, Number, Object, Array, JSON, RegExp, String, Boolean, RangeError,
});
assert((docListeners.DOMContentLoaded || []).length === 1, "DOMContentLoaded handler not registered");
docListeners.DOMContentLoaded[0]();

// Assert zero "undefined" or "NaN" rendered across all populated DOM nodes
for (const [id, node] of Object.entries(byId)) {
  const txt = collectText(node);
  assert(!/\bundefined\b/.test(txt), "Rendered 'undefined' inside #" + id + ": " + txt);
  assert(!/\bNaN\b/.test(txt), "Rendered 'NaN' inside #" + id + ": " + txt);
}

// Assert all 4 tabs' tables and checklist rendered non-empty & accurate
for (const tid of ["tblCandidates", "tblZvdBench", "tblJ6Summary", "tblSockSummary", "tblTactile", "tblBoltCycles"]) {
  assert(byId[tid].children.length >= 2, "Table #" + tid + " missing thead/tbody");
  assert(byId[tid].children[1].children.length >= 2, "Table #" + tid + " tbody too few rows");
}
const tacTxt = collectText(byId.tblTactile);
assert(tacTxt.includes("0.80 mm") && tacTxt.includes("1.818 mm"), "Tab 4 tactile metrics missing: " + tacTxt);
assert(tacTxt.includes("PASS") && !tacTxt.includes("FAIL"), "Tab 4 tasks should render PASS, got: " + tacTxt);
assert.strictEqual(byId.chkList.children.length, 8, "Expected 8 Stage-2B checklist items");
assert(byId.chkCount.textContent.includes("0 / 8"), "Expected initial 0 / 8 checklist count");

// Exercise ZVD preset switching (verify exact 94.1 and 102.4 STO floors)
assert(collectText(byId.kpiZvd).includes(">= 102.4 N*m/rad"), "Default A01-20T ZVD floor mismatch: " + collectText(byId.kpiZvd));
byId.selZvdVar.value = "rev211";
byId.selZvdVar.dispatch("change");
assert(collectText(byId.kpiZvd).includes(">= 94.1 N*m/rad"), "C-Rev2.11 ZVD floor mismatch: " + collectText(byId.kpiZvd));

// Exercise Wear-Sock W3 preset (verify exact SSOT 86.52% shunt & -1.40 mm gap)
byId.selSockPreset.value = "w3";
byId.selSockPreset.dispatch("change");
const sockKpiTxt = collectText(byId.kpiSock);
assert(sockKpiTxt.includes("86.52%") && sockKpiTxt.includes("-1.40 mm"), "W3 preset SSOT mismatch: " + sockKpiTxt);

// Exercise Guide preset switching (mgn7h_tip 21.8 mm)
byId.selGuidePreset.value = "mgn7h_tip";
byId.selGuidePreset.dispatch("change");
assert(byId.valLbrg.textContent === "21.8 mm", "MGN7H L_brg mismatch: " + byId.valLbrg.textContent);

// Exercise tab switching across all 4 tabs
for (let i = 0; i < 4; i++) {
  navButtons[i].click();
  assert.strictEqual(navButtons[i].classList.contains("active"), true, "Tab button " + i + " not active");
  assert.strictEqual(tabSections[i].classList.contains("active"), true, "Tab section " + i + " not active");
}

// Exercise CSV & JSON exports + Reset
byId.btnExpCsv.click();
byId.btnExpJson.click();
byId.btnResetChk.click();
assert.strictEqual(downloads.length, 2, "Expected 2 downloads (CSV + JSON)");
assert(downloads[0].text.includes("S2B-01") && downloads[0].text.includes("S2B-08"), "CSV export incomplete");
const parsedJson = JSON.parse(downloads[1].text);
assert.strictEqual(parsedJson.checked.length, 8, "JSON export should contain 8 checklist items");

console.log("STAGE2B_EXPLORER_NODE_PARITY_AND_DOM_OK");
"""
    tmp_js = tmp_path / "stage2b_explorer_check.js"
    tmp_js.write_text(js, encoding="utf-8")
    proc = subprocess.run(
        ["node", "-e", harness, str(tmp_js), json.dumps(j6), json.dumps(a01), json.dumps(zvd), str(OUT_HTML)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"Node parity/DOM failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert "STAGE2B_EXPLORER_NODE_PARITY_AND_DOM_OK" in proc.stdout
