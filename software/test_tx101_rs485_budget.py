# SPDX-License-Identifier: Apache-2.0
"""Unit tests for G10/S1 RS-485 AMT21 polling bandwidth & parity-check audit."""
from __future__ import annotations

import pytest

from tx101_rs485_budget import (
    amt21_check_word_valid,
    amt21_encode_14bit_word,
    evaluate_rs485_poll,
    run_rs485_sweep,
)


def test_115k2_fails_1khz_even_for_3_encoders():
    r_3_1k = evaluate_rs485_poll(n_encoders=3, baud=115_200, loop_hz=1_000)
    assert r_3_1k.passes_80pct_budget is False
    assert r_3_1k.max_retries_within_80pct == 0
    r_6_1k = evaluate_rs485_poll(n_encoders=6, baud=115_200, loop_hz=1_000)
    assert r_6_1k.bus_util_pct > 150.0
    r_3_200 = evaluate_rs485_poll(n_encoders=3, baud=115_200, loop_hz=200)
    assert r_3_200.passes_80pct_budget is True
    assert r_3_200.bus_util_pct < 25.0


def test_2mbaud_passes_1khz_for_3_and_6_encoders_with_retry_headroom():
    r3 = evaluate_rs485_poll(n_encoders=3, baud=2_000_000, loop_hz=1_000)
    r6 = evaluate_rs485_poll(n_encoders=6, baud=2_000_000, loop_hz=1_000)
    assert r3.passes_80pct_budget is True
    assert r6.passes_80pct_budget is True
    assert r3.max_retries_within_80pct >= 5
    assert r6.max_retries_within_80pct >= 5
    assert r6.max_consecutive_drops_before_stale == 50

    # Conservative 50 us turnaround + 25 us interframe @ 2 Mbaud / 1 kHz / 6 encoders stays < 80%
    rep = run_rs485_sweep()
    assert rep["conservative_6enc_2mbaud_1khz"]["passes_80pct_budget"] is True
    assert rep["conservative_6enc_2mbaud_1khz"]["bus_util_pct"] < 60.0


def test_amt21_parity_catches_every_single_bit_flip():
    for sample_pos in (0, 1, 0x1555, 0x2AAA, 0x3FFF):
        word = amt21_encode_14bit_word(sample_pos)
        assert amt21_check_word_valid(word) is True
        for bit in range(16):
            corrupted = word ^ (1 << bit)
            assert amt21_check_word_valid(corrupted) is False


def test_invalid_inputs_rejected():
    with pytest.raises(ValueError):
        evaluate_rs485_poll(n_encoders=0, baud=2_000_000, loop_hz=1_000)
    with pytest.raises(ValueError):
        amt21_encode_14bit_word(16384)
