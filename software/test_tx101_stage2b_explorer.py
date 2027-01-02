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


def test_stage2b_explorer_live_node_math_parity_and_security() -> None:
    if shutil.which("node") is None:
        pytest.skip("node not installed")
    js = _extract_script(OUT_HTML.read_text(encoding="utf-8"))
    j6 = json.loads(J6_JSON.read_text(encoding="utf-8"))
    a01 = json.loads(A01_JSON.read_text(encoding="utf-8"))
    zvd = json.loads(ZVD_JSON.read_text(encoding="utf-8"))

    harness = r"""
const assert = require("assert");
const vm = require("vm");
const fs = require("fs");
const src = fs.readFileSync(process.argv[1], "utf8");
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
console.log("STAGE2B_EXPLORER_NODE_PARITY_OK");
"""
    tmp_js = REPO_ROOT / "tools" / "rev211-stage2b-explorer" / "_tmp_check.js"
    try:
        tmp_js.write_text(js, encoding="utf-8")
        proc = subprocess.run(
            ["node", "-e", harness, str(tmp_js), json.dumps(j6), json.dumps(a01), json.dumps(zvd)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, f"Node parity failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        assert "STAGE2B_EXPLORER_NODE_PARITY_OK" in proc.stdout
    finally:
        tmp_js.unlink(missing_ok=True)
