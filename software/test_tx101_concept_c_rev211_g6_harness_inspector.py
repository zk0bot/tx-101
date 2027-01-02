#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Parity and live Node.js math tests for the offline Pre-G6 Machinist Sign-Off & Harness Pinout Inspector."""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
CAD_DIR = REPO_ROOT / "cad"
SOFT_DIR = REPO_ROOT / "software"


def test_g6_harness_inspector_html_parity_zero_cdn_and_embedded_ssots() -> None:
    if str(CAD_DIR) not in sys.path:
        sys.path.insert(0, str(CAD_DIR))
    import build_rev211_g6_harness_inspector as MOD

    expected = MOD.build_g6_harness_inspector_html()
    saved = MOD.OUT_HTML.read_text(encoding="utf-8")
    assert saved == expected
    assert "http://" not in saved.lower() and "https://" not in saved.lower()
    assert "//cdn." not in saved.lower()
    assert "innerHTML" not in saved
    assert "$" not in saved
    assert "SIM_SCREENING_ONLY" in saved and "G2-G15 OPEN" in saved
    assert "stage2_full_metal_ready = false" in saved

    # Verify bit-exact embedded PRE_G6 & HARNESS JSON constants
    m_pre = re.search(r"const PRE_G6 = (\{[^\n]+\});", saved)
    m_har = re.search(r"const HARNESS = (\{[^\n]+\});", saved)
    m_rfq = re.search(r"const RFQ_CRIT = (\{[^\n]+\});", saved)
    assert m_pre is not None and m_har is not None and m_rfq is not None
    assert json.loads(m_pre.group(1)) == json.loads(MOD.PRE_G6_JSON.read_text(encoding="utf-8"))
    assert json.loads(m_har.group(1)) == json.loads(MOD.HARNESS_JSON.read_text(encoding="utf-8"))
    rfq_emb = json.loads(m_rfq.group(1))
    assert [p["part_id"] for p in rfq_emb["parts"]] == list(MOD.PRE_G6_PART_IDS)
    assert [c["id"] for c in rfq_emb["cmms"]] == ["CMM-03", "CMM-05", "CMM-06", "CMM-07"]
    assert 'id="tblCmmCrit"' in saved and "RFQ_CRIT.cmms.map" in saved
    assert 'id="slVbus" min="20" max="28" step="0.1"' in saved
    assert "interframe fixed 25" in saved
    assert MOD.main(["--check"]) == 0


@pytest.mark.skipif(shutil.which("node") is None, reason="node not installed")
def test_g6_harness_inspector_js_vs_python_live_parity_and_csv_neutralization() -> None:
    if str(CAD_DIR) not in sys.path:
        sys.path.insert(0, str(CAD_DIR))
    if str(SOFT_DIR) not in sys.path:
        sys.path.insert(0, str(SOFT_DIR))
    import build_rev211_g6_harness_inspector as MOD
    import tx101_concept_c_rev211_harness_audit as HA
    from tx101_rs485_budget import evaluate_rs485_poll

    html = MOD.OUT_HTML.read_text(encoding="utf-8")
    m = re.search(r"<script>([\s\S]*?)</script>", html)
    assert m is not None
    js_src = m.group(1)

    driver = (
        js_src
        + """
const drops65 = computeCopperDrops(65, 24.0);
const drops95 = computeCopperDrops(95, 20.0);
const rs4 = evaluateRs485Poll(4, 2000000, 1000, 50.0, 25.0, 1.2);
const rs6 = evaluateRs485Poll(6, 2000000, 1000, 50.0, 25.0, 1.5);
const rsSlow = evaluateRs485Poll(6, 115200, 1000, 50.0, 25.0, 1.5);
const csvSafe = [
  csvCell("=CMD()"), csvCell(" +1+1"), csvCell("-2"), csvCell("@sum"),
  csvCell("|pipe"), csvCell("\\ufeff=BOM"), csvCell("\\tlead"), csvCell("a,\\"b\\"\\nc"), csvCell(null), csvCell("plain")
];

function auditPack(boreId, circuits) {
  const maxR = 114.0;
  const res = packCorridorCircles(boreId, circuits, maxR);
  let overlaps = 0, hemiViol = 0, boreViol = 0;
  for (let i = 0; i < res.placed.length; i++) {
    const a = res.placed[i];
    if (a.sideSign < 0 && a.x + a.r > 0) hemiViol++;
    if (a.sideSign > 0 && a.x - a.r < 0) hemiViol++;
    if (Math.hypot(a.x, a.y) + a.r > maxR) boreViol++;
    for (let j = i + 1; j < res.placed.length; j++) {
      const b = res.placed[j];
      if (Math.hypot(a.x - b.x, a.y - b.y) < a.r + b.r) overlaps++;
    }
  }
  return { expected: res.pwrCount + res.sigCount, placed: res.placed.length, overlaps, hemiViol, boreViol };
}
const packA = auditPack(36.0, HARNESS.harness_circuits.filter((c) => c.corridor_a_spindle));
const packB = auditPack(16.0, HARNESS.harness_circuits.filter((c) => c.corridor_b_lid_grommet));

const storageTests = [];
for (const rawVal of [null, "", "null", "[1,2,3]", "{bad", "42"]) {
  globalThis.window = { localStorage: { getItem: () => rawVal } };
  storageTests.push(JSON.stringify(safeLoadStorageObj("k")));
}
globalThis.window = { localStorage: { getItem: () => JSON.stringify({ "G6-01": true, "G6-02": "yes", "__proto__": { polluted: true }, "EXTRA": true }) } };
const cleanAllow = safeLoadStorageObj("k");
const allowlistOk = cleanAllow["G6-01"] === true && !("G6-02" in cleanAllow) && !("EXTRA" in cleanAllow) && ({}).polluted === undefined;
const guardThrows = {};
for (const [name, fn] of [
  ["loopHz0", () => evaluateRs485Poll(4, 2000000, 0, 50, 25, 1.2)],
  ["baud0", () => evaluateRs485Poll(4, 0, 1000, 50, 25, 1.2)],
  ["nEnc0", () => evaluateRs485Poll(0, 2000000, 1000, 50, 25, 1.2)],
  ["vBus0", () => computeCopperDrops(65, 0)],
]) {
  let threw = false;
  try { fn(); } catch (e) { threw = e instanceof RangeError; }
  guardThrows[name] = threw;
}
console.log(JSON.stringify({ drops65, drops95, rs4, rs6, rsSlow, csvSafe, packA, packB, storageTests, allowlistOk, guardThrows }));
"""
    )
    proc = subprocess.run(["node", "-e", driver], capture_output=True, text=True, check=True)
    res = json.loads(proc.stdout)

    # 1. Exact parity against Python harness_audit.py at 65 C / 24 V (incl. 12 V brake hold drop)
    py_audit = HA.build_harness_audit()
    py_drops = py_audit["power_voltage_drop_65c_24v"]
    assert len(res["drops65"]) == len(py_drops) == 8
    for js_r, py_r in zip(res["drops65"], py_drops):
        assert js_r["circuit"] == py_r["circuit"]
        assert abs(js_r["roundtrip_r_ohm"] - py_r["roundtrip_r_65c_ohm"]) < 1e-6
        assert abs(js_r["v_drop_v"] - py_r["v_drop_65c_v"]) < 1e-6
        assert abs(js_r["v_drop_pct"] - py_r["v_drop_24v_pct"]) < 1e-6
        assert js_r["passes_3pct_drop"] is py_r["passes_3pct_drop"]
        if "v_drop_12v_hold_pct" in py_r:
            assert abs(js_r["v_drop_12v_hold_pct"] - py_r["v_drop_12v_hold_pct"]) < 1e-6
    assert max(r["v_drop_pct"] for r in res["drops95"]) > max(r["v_drop_pct"] for r in res["drops65"])

    # 2. Exact parity against Python evaluate_rs485_poll()
    py_rs4 = evaluate_rs485_poll(n_encoders=4, baud=2_000_000, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0, harness_len_m=1.2)
    py_rs6 = evaluate_rs485_poll(n_encoders=6, baud=2_000_000, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0, harness_len_m=1.5)
    py_slow = evaluate_rs485_poll(n_encoders=6, baud=115_200, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0, harness_len_m=1.5)
    for js_rs, py_rs in ((res["rs4"], py_rs4), (res["rs6"], py_rs6), (res["rsSlow"], py_slow)):
        assert abs(js_rs["poll_total_us"] - py_rs.poll_total_us) < 1e-6
        assert abs(js_rs["bus_util_pct"] - py_rs.bus_util_pct) < 1e-6
        assert js_rs["max_retries_within_80pct"] == py_rs.max_retries_within_80pct
        assert js_rs["passes_80pct_budget"] is py_rs.passes_80pct_budget
    assert res["rsSlow"]["passes_80pct_budget"] is False

    # 3. Corridor canvas packing: 19/19 A & 9/9 B placed, 0 overlaps, 0 hemisphere crossings, 0 bore breaches
    assert res["packA"] == {"expected": 19, "placed": 19, "overlaps": 0, "hemiViol": 0, "boreViol": 0}
    assert res["packB"] == {"expected": 9, "placed": 9, "overlaps": 0, "hemiViol": 0, "boreViol": 0}

    # 4. CSV neutralization, localStorage resilience/allowlist, and invalid-input RangeError guards
    assert res["csvSafe"] == [
        "'=CMD()", "' +1+1", "'-2", "'@sum", "'|pipe", "'\ufeff=BOM", "'\tlead", '"a,""b""\nc"', "", "plain"
    ]
    assert res["storageTests"] == ["{}"] * 6
    assert res["allowlistOk"] is True
    assert all(res["guardThrows"].values()) and len(res["guardThrows"]) == 4
