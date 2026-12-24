#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Non-blocking off-box telemetry spool & ring-buffer watchdog (SIM_SCREENING_ONLY).

Prevents remote upload/mirror timeouts (for example rsync I/O timeout rc=30 or
transient SSH drops rc=255) from stalling or crashing the robot's local control
loop during multi-day unattended operation.

Design guarantees (pure Python stdlib, zero third-party runtime deps):
  1. Bounded local ring buffer (`deque`) — never grows unboundedly on disk/RAM.
  2. Fault-frame priority preservation — during prolonged outages, routine
     telemetry frames are evicted oldest-first so `belt_slip`, `bus_fault`,
     `stall_fault`, and `episode_quarantined` records survive for triage.
  3. Exponential backoff & exception isolation — failed uploads return or map
     to numeric codes without raising into the caller or retrying every tick.
  4. Loud `mirror_degraded` alert latch — surfaces consecutive failures cleanly
     once `consecutive_fails >= degraded_fail_threshold` and clears on recovery.

Usage:
    python software/tx101_telemetry_spool.py
"""
from __future__ import annotations

import collections
import json
import time
from dataclasses import asdict, dataclass
from typing import Callable, Mapping

FAULT_FLAG_KEYS: tuple[str, ...] = (
    "tx101.episode_quarantined",
    "tx101.slip_fault",
    "tx101.bus_fault",
    "tx101.stall_fault",
)


@dataclass(frozen=True)
class SpoolConfig:
    """Bounded ring-buffer & retry watchdog configuration."""

    max_pending: int = 256
    max_batch_size: int = 32
    degraded_fail_threshold: int = 3
    backoff_base_s: float = 5.0
    backoff_max_s: float = 300.0
    preserve_fault_frames: bool = True

    def __post_init__(self) -> None:
        if self.max_pending <= 0:
            raise ValueError("max_pending must be positive")
        if self.max_batch_size <= 0:
            raise ValueError("max_batch_size must be positive")
        if self.degraded_fail_threshold <= 0:
            raise ValueError("degraded_fail_threshold must be positive")
        if self.backoff_base_s <= 0.0 or self.backoff_max_s < self.backoff_base_s:
            raise ValueError("invalid backoff bounds")


@dataclass(frozen=True)
class SpoolStatus:
    state: str
    pending_count: int
    enqueued_total: int
    sent_total: int
    dropped_non_fault_count: int
    dropped_fault_count: int
    consecutive_fails: int
    last_error_code: int
    last_error_msg: str
    next_retry_after_s: float
    max_enqueue_ms: float
    alert_active: bool
    alert_reason: str


@dataclass(frozen=True)
class FlushOutcome:
    attempted: bool
    sent: int
    failed: bool
    error_code: int
    error_msg: str
    backoff_s: float
    status: SpoolStatus


def _is_critical_record(record: Mapping[str, object], explicit: bool) -> bool:
    if explicit:
        return True
    return any(bool(record.get(k)) for k in FAULT_FLAG_KEYS)


class NonBlockingTelemetrySpool:
    """In-memory bounded spool with fault preservation & mirror health latch."""

    def __init__(self, config: SpoolConfig | None = None) -> None:
        self.config = config or SpoolConfig()
        self._buf: collections.deque[tuple[bool, dict[str, object]]] = collections.deque()
        self._seq = 0
        self._enqueued_total = 0
        self._sent_total = 0
        self._dropped_non_fault = 0
        self._dropped_fault = 0
        self._consecutive_fails = 0
        self._ever_degraded = False
        self._last_error_code = 0
        self._last_error_msg = ""
        self._next_retry_after_s = 0.0
        self._max_enqueue_ms = 0.0
        self._alert_active = False
        self._alert_reason = ""

    def _evict_one_for_space(self) -> None:
        if self.config.preserve_fault_frames:
            for idx, (is_crit, _) in enumerate(self._buf):
                if not is_crit:
                    del self._buf[idx]
                    self._dropped_non_fault += 1
                    return
        was_crit, _ = self._buf.popleft()
        if was_crit:
            self._dropped_fault += 1
        else:
            self._dropped_non_fault += 1

    def enqueue(self, record: Mapping[str, object], *, critical: bool = False) -> bool:
        """Append one telemetry record without blocking or performing network I/O.

        Returns True if no record had to be evicted, False if an older record was
        dropped to enforce `max_pending`.
        """
        t0 = time.perf_counter()
        dropped = False
        if len(self._buf) >= self.config.max_pending:
            self._evict_one_for_space()
            dropped = True
        is_crit = _is_critical_record(record, critical)
        item = dict(record)
        item.setdefault("spool_seq", self._seq)
        item.setdefault("spool_critical", is_crit)
        self._seq += 1
        self._enqueued_total += 1
        self._buf.append((is_crit, item))
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        if elapsed_ms > self._max_enqueue_ms:
            self._max_enqueue_ms = elapsed_ms
        return not dropped

    def _state_name(self) -> str:
        if self._alert_active:
            return "degraded"
        if self._ever_degraded and len(self._buf) > 0:
            return "recovering"
        return "healthy"

    def status(self) -> SpoolStatus:
        return SpoolStatus(
            state=self._state_name(),
            pending_count=len(self._buf),
            enqueued_total=self._enqueued_total,
            sent_total=self._sent_total,
            dropped_non_fault_count=self._dropped_non_fault,
            dropped_fault_count=self._dropped_fault,
            consecutive_fails=self._consecutive_fails,
            last_error_code=self._last_error_code,
            last_error_msg=self._last_error_msg,
            next_retry_after_s=round(self._next_retry_after_s, 4),
            max_enqueue_ms=round(self._max_enqueue_ms, 4),
            alert_active=self._alert_active,
            alert_reason=self._alert_reason,
        )

    def flush_once(
        self,
        transport_fn: Callable[[list[dict[str, object]]], int],
        now_s: float,
    ) -> FlushOutcome:
        """Attempt one bounded FIFO batch upload if backoff allows.

        `transport_fn(batch)` must return `0` on success or a non-zero status
        code (e.g., `30` for I/O timeout, `255` for connection drop). Raised
        exceptions are caught and recorded as `error_code=-1`.
        """
        if not self._buf or now_s < self._next_retry_after_s:
            return FlushOutcome(
                attempted=False,
                sent=0,
                failed=False,
                error_code=0,
                error_msg="",
                backoff_s=0.0,
                status=self.status(),
            )

        n = min(self.config.max_batch_size, len(self._buf))
        batch = [self._buf[i][1] for i in range(n)]
        err_msg = ""
        try:
            rc = int(transport_fn(batch))
        except Exception as exc:  # pragma: no cover - defensive isolation
            rc = -1
            err_msg = f"{type(exc).__name__}: {exc}"

        if rc == 0:
            for _ in range(n):
                self._buf.popleft()
            self._sent_total += n
            self._consecutive_fails = 0
            self._last_error_code = 0
            self._last_error_msg = ""
            self._next_retry_after_s = 0.0
            self._alert_active = False
            self._alert_reason = ""
            if len(self._buf) == 0:
                self._ever_degraded = False
            return FlushOutcome(
                attempted=True,
                sent=n,
                failed=False,
                error_code=0,
                error_msg="",
                backoff_s=0.0,
                status=self.status(),
            )

        self._consecutive_fails += 1
        self._last_error_code = rc
        self._last_error_msg = err_msg or f"transport_rc_{rc}"
        exp = min(self._consecutive_fails - 1, 16)
        backoff = min(self.config.backoff_max_s, self.config.backoff_base_s * (2.0**exp))
        self._next_retry_after_s = now_s + backoff
        if self._consecutive_fails >= self.config.degraded_fail_threshold:
            self._alert_active = True
            self._ever_degraded = True
            self._alert_reason = f"mirror_degraded:rc={rc}:consecutive={self._consecutive_fails}"
        return FlushOutcome(
            attempted=True,
            sent=0,
            failed=True,
            error_code=rc,
            error_msg=self._last_error_msg,
            backoff_s=round(backoff, 4),
            status=self.status(),
        )


def run_demo() -> dict:
    """Deterministic offline demonstration of outage survival & recovery."""
    spool = NonBlockingTelemetrySpool(SpoolConfig(max_pending=6, max_batch_size=3, degraded_fail_threshold=3))
    spool.enqueue({"kind": "tick", "i": 0})
    spool.enqueue({"kind": "fault", "tx101.slip_fault": True})
    for i in range(1, 7):
        spool.enqueue({"kind": "tick", "i": i})

    # Simulate 5 consecutive rc=30 I/O timeouts with backoff advancement
    t = 0.0
    degraded_observed = False
    for _ in range(5):
        out = spool.flush_once(lambda _batch: 30, now_s=t)
        if out.status.alert_active:
            degraded_observed = True
        t += max(out.backoff_s, 1.0)

    # Reconnect and drain FIFO cleanly
    received: list[dict[str, object]] = []

    def _ok(batch: list[dict[str, object]]) -> int:
        received.extend(batch)
        return 0

    while spool.status().pending_count > 0:
        spool.flush_once(_ok, now_s=t)
        t += 1.0

    st = spool.status()
    return {
        "note": "SIM_SCREENING_ONLY — off-box telemetry spool & watchdog demo.",
        "degraded_observed": degraded_observed,
        "recovered_state": st.state,
        "received_seqs": [r["spool_seq"] for r in received],
        "preserved_faults": sum(1 for r in received if r.get("spool_critical")),
        "status": asdict(st),
    }


def main() -> int:
    print(json.dumps(run_demo(), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
