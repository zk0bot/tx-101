# SPDX-License-Identifier: Apache-2.0
"""Unit tests for TX-101 Wegiel Royal 30 Gate 3b pocket-offset sweep (MuJoCo 4.2.0)."""
from __future__ import annotations

import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
RESULTS_JSON = REPO_ROOT / "simulation" / "wegiel30_pocket_offset_results.json"


def test_wegiel30_pocket_offset_results_honest_and_zero_weld() -> None:
    data = json.loads(RESULTS_JSON.read_text(encoding="utf-8"))
    assert data["status"] == "SIM_SCREENING_ONLY"
    assert data["mjEQ_WELD_active"] == 0
    assert data["total_trials"] == 22
    assert len(data["trials"]) == 22
    assert all(t["weld_count"] == 0 for t in data["trials"])
    assert data["band_pm1p5mm_total"] == 18
    # Nominal 0 deg and 45 deg centered pick-place must pass cleanly
    nom = [t for t in data["trials"] if t["dx_mm"] == 0.0 and t["dy_mm"] == 0.0]
    assert len(nom) == 2 and all(t["pass"] for t in nom)
    # 0 deg symmetric parallel jaws must pass >= 8/9 offsets in ±1.5 mm band
    assert data["j5_0deg_pm1p5mm_passed"] >= 8
    # Speed parity telemetry present (Founder 14:32 CT rule)
    assert data["mean_cycle_time_s"] > 0.0
    assert all(t["cycle_time_s"] > 0.0 for t in data["trials"])
