# SPDX-License-Identifier: Apache-2.0
"""Tests for non-blocking off-box telemetry spool & ring-buffer watchdog."""
from __future__ import annotations

import json

from tx101_telemetry_spool import NonBlockingTelemetrySpool, SpoolConfig, main


def test_repeated_rc30_timeouts_degrade_loudly_and_recover():
    spool = NonBlockingTelemetrySpool(
        SpoolConfig(max_pending=16, max_batch_size=4, degraded_fail_threshold=3, backoff_base_s=5.0, backoff_max_s=300.0)
    )
    for i in range(6):
        assert spool.enqueue({"tick": i}) is True

    # Five consecutive rc=30 timeouts verify backoff schedule (5, 10, 20, 40, 80 s)
    expected_backoffs = [5.0, 10.0, 20.0, 40.0, 80.0]
    t = 0.0
    for idx, exp in enumerate(expected_backoffs, start=1):
        out = spool.flush_once(lambda _b: 30, now_s=t)
        assert out.attempted is True
        assert out.failed is True
        assert out.error_code == 30
        assert out.backoff_s == exp
        if idx < 3:
            assert out.status.alert_active is False
            assert out.status.state == "healthy"
        else:
            assert out.status.alert_active is True
            assert out.status.state == "degraded"
            assert f"rc=30:consecutive={idx}" in out.status.alert_reason
        # Attempting before backoff expires must NOT call transport
        skipped = spool.flush_once(lambda _b: 0, now_s=t + exp - 0.1)
        assert skipped.attempted is False
        t += exp

    # Reconnect drains in two FIFO batches (4 then 2) and returns healthy
    received: list[int] = []

    def _ok(batch: list[dict[str, object]]) -> int:
        received.extend(int(r["tick"]) for r in batch)
        return 0

    o1 = spool.flush_once(_ok, now_s=t)
    assert o1.attempted is True and o1.sent == 4
    assert o1.status.state == "recovering" and o1.status.alert_active is False

    o2 = spool.flush_once(_ok, now_s=t + 1.0)
    assert o2.attempted is True and o2.sent == 2
    assert o2.status.state == "healthy"
    assert o2.status.pending_count == 0
    assert o2.status.sent_total == 6
    assert received == [0, 1, 2, 3, 4, 5]


def test_ring_buffer_preserves_fault_frames_during_outage():
    spool = NonBlockingTelemetrySpool(SpoolConfig(max_pending=8, max_batch_size=8, preserve_fault_frames=True))
    spool.enqueue({"label": "r0"})
    spool.enqueue({"label": "fault_slip", "tx101.slip_fault": True})
    spool.enqueue({"label": "r1"})
    spool.enqueue({"label": "fault_manual"}, critical=True)
    for i in range(2, 12):
        spool.enqueue({"label": f"r{i}"})

    st = spool.status()
    assert st.pending_count == 8
    assert st.dropped_non_fault_count == 6
    assert st.dropped_fault_count == 0

    labels: list[str] = []
    spool.flush_once(lambda b: (labels.extend(str(r["label"]) for r in b), 0)[1], now_s=0.0)
    assert "fault_slip" in labels
    assert "fault_manual" in labels
    assert labels == ["fault_slip", "fault_manual", "r6", "r7", "r8", "r9", "r10", "r11"]


def test_exception_isolated_and_nonblocking_enqueue_budget():
    spool = NonBlockingTelemetrySpool(SpoolConfig(max_pending=512, max_batch_size=16))
    for i in range(500):
        spool.enqueue({"i": i})
    st = spool.status()
    assert st.max_enqueue_ms < 5.0

    def _boom(_b: list[dict[str, object]]) -> int:
        raise TimeoutError("simulated rsync hang")

    out = spool.flush_once(_boom, now_s=10.0)
    assert out.attempted is True
    assert out.failed is True
    assert out.error_code == -1
    assert "TimeoutError" in out.error_msg
    assert out.status.pending_count == 500


def test_all_critical_overflow_counts_dropped_fault_loudly():
    spool = NonBlockingTelemetrySpool(SpoolConfig(max_pending=2, preserve_fault_frames=True))
    assert spool.enqueue({"id": 1}, critical=True) is True
    assert spool.enqueue({"id": 2}, critical=True) is True
    assert spool.enqueue({"id": 3}, critical=True) is False
    st = spool.status()
    assert st.pending_count == 2
    assert st.dropped_fault_count == 1
    assert st.dropped_non_fault_count == 0


def test_cli_demo_json_report(capsys):
    rc = main()
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["degraded_observed"] is True
    assert payload["recovered_state"] == "healthy"
    assert payload["preserved_faults"] == 1
    assert payload["status"]["dropped_fault_count"] == 0
    assert payload["received_seqs"] == sorted(payload["received_seqs"])
