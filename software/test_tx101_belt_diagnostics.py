# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G12/S4 acoustic pluck & locked-idler stiffness diagnostics."""
from __future__ import annotations

import math
import random

from tx101_belt_diagnostics import (
    BELT_PRESETS,
    assess_run_in_relaxation,
    estimate_pluck_tension,
    fit_compliance_and_drift,
    target_freq_hz,
)


def _damped_sine(freq_hz: float, fs: float = 4000.0, n: int = 1024, noise: float = 0.0, seed: int = 7) -> list[float]:
    rng = random.Random(seed)
    return [
        math.sin(2.0 * math.pi * freq_hz * i / fs) * math.exp(-3.0 * i / fs)
        + (rng.uniform(-noise, noise) if noise > 0.0 else 0.0)
        for i in range(n)
    ]


def test_pluck_estimator_recovers_j2_and_j3_targets_within_1pct():
    for key in ("j1", "j2", "j3"):
        pr = BELT_PRESETS[key]
        f_tgt = target_freq_hz(pr.placeholder_target_n, pr.span_m, pr.lambda_kg_per_m)
        res = estimate_pluck_tension(_damped_sine(f_tgt, noise=0.01), 4000.0, pr)
        assert res.status == "ok"
        assert math.isclose(res.peak_hz, f_tgt, rel_tol=0.005)
        assert math.isclose(res.tension_n, pr.placeholder_target_n, rel_tol=0.01)


def test_pluck_flags_low_tension_high_tension_and_low_snr():
    pr = BELT_PRESETS["j2"]
    f_low = target_freq_hz(80.0, pr.span_m, pr.lambda_kg_per_m)
    assert estimate_pluck_tension(_damped_sine(f_low), 4000.0, pr).status == "low_tension"

    f_hi = target_freq_hz(160.0, pr.span_m, pr.lambda_kg_per_m)
    assert estimate_pluck_tension(_damped_sine(f_hi), 4000.0, pr).status == "high_tension"

    rng = random.Random(42)
    noise_only = [rng.uniform(-1.0, 1.0) for _ in range(1024)]
    assert estimate_pluck_tension(noise_only, 4000.0, pr).status == "low_snr"


def test_run_in_relaxation_flags_15pct_loss():
    pr = BELT_PRESETS["j2"]
    f0 = target_freq_hz(120.0, pr.span_m, pr.lambda_kg_per_m)
    # 10% frequency drop -> ~19% tension drop (T proportional to f^2) -> retension required
    r_bad = assess_run_in_relaxation(f0, f0 * 0.90, pr)
    assert r_bad["retension_required"] is True
    assert math.isclose(r_bad["tension_loss_pct"], 19.0, abs_tol=0.1)

    r_ok = assess_run_in_relaxation(f0, f0 * 0.96, pr)
    assert r_ok["retension_required"] is False


def test_compliance_drift_ok_warn_fault_and_noisy_inconclusive():
    taus = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]
    base = 0.0040
    assert fit_compliance_and_drift(taus, [base * 1.05 * t for t in taus], baseline_compliance_rad_per_nm=base).status == "ok"
    assert fit_compliance_and_drift(taus, [base * 1.20 * t for t in taus], baseline_compliance_rad_per_nm=base).status == "warn_drift"
    assert fit_compliance_and_drift(taus, [base * 1.38 * t for t in taus], baseline_compliance_rad_per_nm=base).status == "fault_drift"
    noisy = [0.01, -0.02, 0.03, -0.01, 0.005, 0.002]
    assert fit_compliance_and_drift(taus, noisy, baseline_compliance_rad_per_nm=base).status == "inconclusive"
