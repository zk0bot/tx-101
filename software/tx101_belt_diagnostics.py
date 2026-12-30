# SPDX-License-Identifier: Apache-2.0
"""G12 / S4 acoustic pluck tension & locked-idler stiffness/drift diagnostics.

Pure Python stdlib (zero third-party runtime deps). Reuses `acoustic_tension_n`
from `tx101_kinematics.py` and matches the editable placeholder presets in
`tools/belt-tuner/index.html` verbatim (`T = 4 * L^2 * lambda * f1^2`).

Also implements the `DESIGN.md` §5 `Delta(dtheta/dtau)` locked-idler compliance
trending check using ordinary least squares with R^2 quality gating.

SIM_SCREENING_ONLY: physical G12 belt weight (lambda), acoustic target T0, and
chirp thresholds remain OPEN.

Usage:
    python software/tx101_belt_diagnostics.py
"""
from __future__ import annotations

import cmath
import json
import math
from dataclasses import asdict, dataclass
from typing import Sequence

try:
    from tx101_kinematics import acoustic_tension_n
except ImportError:  # pragma: no cover
    from software.tx101_kinematics import acoustic_tension_n


@dataclass(frozen=True)
class BeltPreset:
    stage: str
    span_m: float
    lambda_kg_per_m: float
    placeholder_target_n: float
    min_hz: float
    max_hz: float


# Matches tools/belt-tuner/index.html verbatim (editable placeholders until G12 weighs cut belts).
BELT_PRESETS: dict[str, BeltPreset] = {
    "j1": BeltPreset("j1", 0.100, 0.025, 100.0, 60.0, 800.0),
    "j2": BeltPreset("j2", 0.116, 0.025, 120.0, 60.0, 700.0),
    "j3": BeltPreset("j3", 0.116, 0.025, 140.0, 60.0, 750.0),
}


def target_freq_hz(tension_n: float, span_m: float, lambda_kg_per_m: float) -> float:
    """Inverse of `acoustic_tension_n`: f1 = (1 / 2L) * sqrt(T / lambda)."""
    if tension_n < 0.0 or span_m <= 0.0 or lambda_kg_per_m <= 0.0:
        raise ValueError("tension_n must be >= 0; span_m and lambda_kg_per_m must be > 0")
    return math.sqrt(tension_n / lambda_kg_per_m) / (2.0 * span_m)


def _fft_radix2(x: list[complex]) -> list[complex]:
    """In-place iterative Cooley-Tukey radix-2 FFT (zero external deps)."""
    n = len(x)
    if n & (n - 1) != 0:
        raise ValueError("FFT length must be a power of 2")
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j |= bit
        if i < j:
            x[i], x[j] = x[j], x[i]
    length = 2
    while length <= n:
        ang = -2.0 * math.pi / length
        wlen = cmath.exp(1j * ang)
        half = length // 2
        for i in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = x[i + k]
                v = x[i + k + half] * w
                x[i + k] = u + v
                x[i + k + half] = u - v
                w *= wlen
        length <<= 1
    return x


@dataclass(frozen=True)
class PluckAnalysis:
    stage: str
    peak_hz: float
    tension_n: float
    target_n: float
    delta_pct: float
    snr_db: float
    status: str


def estimate_pluck_tension(
    samples: Sequence[float],
    sample_rate_hz: float,
    preset: BeltPreset,
    *,
    tol_pct: float = 10.0,
    min_snr_db: float = 12.0,
) -> PluckAnalysis:
    """Estimate fundamental pluck frequency f1 and span tension T from raw audio samples."""
    if len(samples) < 64 or sample_rate_hz <= 0.0:
        raise ValueError("Need >= 64 samples and positive sample_rate_hz")
    # Zero-pad to next power of 2 (at least 4096) for fine frequency resolution.
    n_sig = len(samples)
    n_fft = 1 << max(12, math.ceil(math.log2(n_sig)))
    buf: list[complex] = [0.0j] * n_fft
    mean_val = sum(samples) / n_sig
    for i, s in enumerate(samples):
        hann = 0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n_sig - 1)))
        buf[i] = complex((s - mean_val) * hann, 0.0)
    spec = _fft_radix2(buf)

    df = sample_rate_hz / n_fft
    k_lo = max(1, int(math.floor(preset.min_hz / df)))
    k_hi = min(n_fft // 2 - 2, int(math.ceil(preset.max_hz / df)))
    mags = [abs(spec[k]) for k in range(k_lo, k_hi + 1)]
    if not mags:
        raise ValueError("Empty frequency search band")

    rel_idx = max(range(len(mags)), key=lambda i: mags[i])
    k_pk = k_lo + rel_idx
    m_pk = mags[rel_idx]
    sorted_m = sorted(mags)
    med = max(1e-12, sorted_m[len(sorted_m) // 2])
    snr_db = 20.0 * math.log10(max(m_pk, 1e-12) / med)

    # Parabolic interpolation on log-magnitude spectrum around peak bin
    if k_lo < k_pk < k_hi:
        a = math.log(max(abs(spec[k_pk - 1]), 1e-12))
        b = math.log(max(abs(spec[k_pk]), 1e-12))
        c = math.log(max(abs(spec[k_pk + 1]), 1e-12))
        denom = a - 2.0 * b + c
        shift = 0.5 * (a - c) / denom if abs(denom) > 1e-12 else 0.0
        shift = max(-0.5, min(0.5, shift))
    else:
        shift = 0.0

    f_hz = (k_pk + shift) * df
    t_n = acoustic_tension_n(f_hz, preset.span_m, preset.lambda_kg_per_m)
    delta_pct = 100.0 * (t_n - preset.placeholder_target_n) / preset.placeholder_target_n

    if snr_db < min_snr_db:
        status = "low_snr"
    elif delta_pct < -tol_pct:
        status = "low_tension"
    elif delta_pct > tol_pct:
        status = "high_tension"
    else:
        status = "ok"

    return PluckAnalysis(
        stage=preset.stage,
        peak_hz=round(f_hz, 3),
        tension_n=round(t_n, 2),
        target_n=preset.placeholder_target_n,
        delta_pct=round(delta_pct, 2),
        snr_db=round(snr_db, 2),
        status=status,
    )


def assess_run_in_relaxation(
    t0_hz: float,
    t_now_hz: float,
    preset: BeltPreset,
    *,
    max_tension_loss_pct: float = 15.0,
) -> dict:
    """Compare 24/48 h belt pluck against initial T0 acoustic target."""
    t0_n = acoustic_tension_n(t0_hz, preset.span_m, preset.lambda_kg_per_m)
    t_now_n = acoustic_tension_n(t_now_hz, preset.span_m, preset.lambda_kg_per_m)
    loss_pct = 100.0 * (t0_n - t_now_n) / max(t0_n, 1e-12)
    return {
        "stage": preset.stage,
        "t0_hz": round(t0_hz, 2),
        "t_now_hz": round(t_now_hz, 2),
        "t0_n": round(t0_n, 2),
        "t_now_n": round(t_now_n, 2),
        "tension_loss_pct": round(loss_pct, 2),
        "retension_required": loss_pct > max_tension_loss_pct,
    }


@dataclass(frozen=True)
class StiffnessHealthResult:
    compliance_rad_per_nm: float
    baseline_rad_per_nm: float
    drift_pct: float
    r_squared: float
    status: str


def fit_compliance_and_drift(
    tau_nm: Sequence[float],
    theta_rad: Sequence[float],
    *,
    baseline_compliance_rad_per_nm: float,
    warn_drift_pct: float = 15.0,
    fault_drift_pct: float = 30.0,
    min_r2: float = 0.90,
) -> StiffnessHealthResult:
    """Fit locked-idler compliance (dtheta/dtau) by OLS and detect belt-slack drift."""
    n = len(tau_nm)
    if n < 3 or n != len(theta_rad) or baseline_compliance_rad_per_nm <= 0.0:
        raise ValueError("Need >= 3 matched (tau, theta) samples and positive baseline")
    mx = sum(tau_nm) / n
    my = sum(theta_rad) / n
    sxx = sum((x - mx) ** 2 for x in tau_nm)
    if sxx <= 1e-12:
        raise ValueError("Torque samples have zero variance")
    sxy = sum((x - mx) * (y - my) for x, y in zip(tau_nm, theta_rad))
    slope = sxy / sxx
    intercept = my - slope * mx
    ss_res = sum((y - (slope * x + intercept)) ** 2 for x, y in zip(tau_nm, theta_rad))
    ss_tot = sum((y - my) ** 2 for y in theta_rad)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-15 else 1.0
    drift_pct = 100.0 * (slope - baseline_compliance_rad_per_nm) / baseline_compliance_rad_per_nm

    if r2 < min_r2:
        status = "inconclusive"
    elif drift_pct >= fault_drift_pct:
        status = "fault_drift"
    elif drift_pct >= warn_drift_pct:
        status = "warn_drift"
    else:
        status = "ok"

    return StiffnessHealthResult(
        compliance_rad_per_nm=round(slope, 6),
        baseline_rad_per_nm=baseline_compliance_rad_per_nm,
        drift_pct=round(drift_pct, 2),
        r_squared=round(r2, 4),
        status=status,
    )


def main() -> int:
    fs = 4000.0
    pr = BELT_PRESETS["j2"]
    f_tgt = target_freq_hz(pr.placeholder_target_n, pr.span_m, pr.lambda_kg_per_m)
    samples = [math.sin(2.0 * math.pi * f_tgt * i / fs) * math.exp(-3.0 * i / fs) for i in range(1024)]
    pluck = estimate_pluck_tension(samples, fs, pr)
    relax = assess_run_in_relaxation(f_tgt, f_tgt * 0.90, pr)
    taus = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]
    thetas = [0.0040 * t for t in taus]
    stiff = fit_compliance_and_drift(taus, thetas, baseline_compliance_rad_per_nm=0.0038)
    print(json.dumps({
        "note": "SIM_SCREENING_ONLY — G12 lambda/T0/chirp thresholds remain OPEN.",
        "j2_target_hz": round(f_tgt, 2),
        "pluck_demo": asdict(pluck),
        "run_in_relax_demo": relax,
        "stiffness_demo": asdict(stiff),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
