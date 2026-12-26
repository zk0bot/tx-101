# SPDX-License-Identifier: Apache-2.0
"""G10 / S1 RS-485 AMT21-class encoder polling bandwidth & parity-check audit.

Pure Python stdlib (zero third-party runtime deps). Models half-duplex RS-485
(8N1, 10 bits/byte) daisy-chained polling across 3 (`J1-J3` minimum) and 6
(`J1-J6` full-arm) absolute encoders at 115.2 kbaud - 2 Mbaud and 200-1,000 Hz
control loops, plus CRC/parity retry headroom against `HomingConfig.max_frame_age_ms`
(`50.0 ms` in `tx101_homing_recovery.py`).

Zero invented SKUs or prices — exact AMT21/transceiver SKUs and `CUI-313x`
cables freeze at **OPEN GATES G8 & G10**.

SIM_SCREENING_ONLY: physical oscilloscope bus-timing & EMI check required at G10.

Usage:
    python software/tx101_rs485_budget.py
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

try:
    from tx101_homing_recovery import HomingConfig
except ImportError:  # pragma: no cover
    from software.tx101_homing_recovery import HomingConfig

BITS_PER_BYTE_8N1 = 10
DEFAULT_STALE_MS = HomingConfig().max_frame_age_ms  # 50.0 ms
SAFE_BUS_UTIL_PCT = 80.0  # Reserve >= 20% loop margin for retries/telemetry/DE-RE skew


@dataclass(frozen=True)
class RS485PollResult:
    n_encoders: int
    baud: int
    loop_hz: int
    turnaround_us: float
    interframe_us: float
    tx_per_node_us: float
    poll_total_us: float
    period_us: float
    bus_util_pct: float
    slack_us: float
    max_retries_within_80pct: int
    max_consecutive_drops_before_stale: int
    passes_80pct_budget: bool


def evaluate_rs485_poll(
    *,
    n_encoders: int,
    baud: int,
    loop_hz: int,
    req_bytes: int = 1,
    reply_bytes: int = 2,
    turnaround_us: float = 20.0,
    interframe_us: float = 15.0,
    harness_len_m: float = 1.5,
    stale_limit_ms: float = DEFAULT_STALE_MS,
) -> RS485PollResult:
    """Compute exact worst-case half-duplex RS-485 polling latency & headroom."""
    if n_encoders < 1 or baud <= 0 or loop_hz <= 0:
        raise ValueError("n_encoders, baud, and loop_hz must be positive")
    bit_us = 1_000_000.0 / float(baud)
    # Typical twisted-pair velocity factor (~0.66c -> ~5.05 ns/m one-way -> ~10.1 ns/m round-trip)
    prop_rt_us = 0.0101 * harness_len_m
    tx_per_node_us = (req_bytes + reply_bytes) * BITS_PER_BYTE_8N1 * bit_us + turnaround_us + interframe_us + prop_rt_us
    poll_total_us = n_encoders * tx_per_node_us
    period_us = 1_000_000.0 / float(loop_hz)
    util_pct = 100.0 * poll_total_us / period_us
    budget_us = period_us * (SAFE_BUS_UTIL_PCT / 100.0)
    max_retries = max(0, int(math.floor((budget_us - poll_total_us) / tx_per_node_us)))
    period_ms = period_us / 1000.0
    max_drops = max(0, int(math.floor(stale_limit_ms / period_ms)))
    return RS485PollResult(
        n_encoders=n_encoders,
        baud=baud,
        loop_hz=loop_hz,
        turnaround_us=turnaround_us,
        interframe_us=interframe_us,
        tx_per_node_us=round(tx_per_node_us, 2),
        poll_total_us=round(poll_total_us, 2),
        period_us=round(period_us, 2),
        bus_util_pct=round(util_pct, 2),
        slack_us=round(period_us - poll_total_us, 2),
        max_retries_within_80pct=max_retries,
        max_consecutive_drops_before_stale=max_drops,
        passes_80pct_budget=util_pct <= SAFE_BUS_UTIL_PCT,
    )


def amt21_encode_14bit_word(pos_14bit: int) -> int:
    """Pack a 14-bit unsigned angle with inverted even/odd parity check bits [15:14]."""
    if not (0 <= pos_14bit < (1 << 14)):
        raise ValueError("pos_14bit must be in [0, 16383]")
    even_xor = 0
    odd_xor = 0
    for i in range(14):
        bit = (pos_14bit >> i) & 1
        if i % 2 == 0:
            even_xor ^= bit
        else:
            odd_xor ^= bit
    k0 = 1 ^ even_xor  # bit 14 checks even data bits (b0,b2,...,b12)
    k1 = 1 ^ odd_xor   # bit 15 checks odd data bits (b1,b3,...,b13)
    return (k1 << 15) | (k0 << 14) | pos_14bit


def amt21_check_word_valid(word16: int) -> bool:
    """Verify inverted even/odd parity check bits [15:14] of a 16-bit encoder reply."""
    if not (0 <= word16 <= 0xFFFF):
        return False
    pos = word16 & 0x3FFF
    return amt21_encode_14bit_word(pos) == word16


def run_rs485_sweep() -> dict:
    rows = []
    for n_enc in (3, 6):
        for baud in (115_200, 500_000, 1_000_000, 2_000_000):
            for hz in (200, 500, 1_000):
                rows.append(asdict(evaluate_rs485_poll(n_encoders=n_enc, baud=baud, loop_hz=hz)))
    # Also screen conservative 50 us turnaround at 2 Mbaud / 1 kHz / 6 encoders
    cons_6_2m_1k = asdict(
        evaluate_rs485_poll(n_encoders=6, baud=2_000_000, loop_hz=1_000, turnaround_us=50.0, interframe_us=25.0)
    )
    return {
        "note": "SIM_SCREENING_ONLY — verify DE/RE timing, cable termination & CRC on oscilloscope at G10. Zero invented SKUs/prices.",
        "stale_limit_ms": DEFAULT_STALE_MS,
        "safe_bus_util_pct": SAFE_BUS_UTIL_PCT,
        "conservative_6enc_2mbaud_1khz": cons_6_2m_1k,
        "sweep": rows,
    }


def main() -> int:
    print(json.dumps(run_rs485_sweep(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
