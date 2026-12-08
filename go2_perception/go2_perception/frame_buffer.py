"""Single-slot latest-frame buffer and rolling performance metrics tracker."""

from collections import deque
from dataclasses import dataclass
import threading
import time
from typing import Any, Deque, Dict, Optional


@dataclass(frozen=True)
class BufferedFrame:
    """Latest frame envelope captured from the subscriber callback."""

    payload: Any
    arrival_mono_sec: float
    sequence: int


class LatestFrameBuffer:
    """Thread-safe 1-slot buffer that always drops stale frames under load."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._slot: Optional[BufferedFrame] = None
        self._closed = False
        self._seq = 0
        self.received_count = 0
        self.processed_count = 0
        self.dropped_overwrite_count = 0
        self.dropped_stale_count = 0

    def put(self, payload: Any, arrival_mono_sec: Optional[float] = None) -> bool:
        """Store payload as the newest frame; returns True if an unread frame was dropped."""
        stamp = time.monotonic() if arrival_mono_sec is None else float(arrival_mono_sec)
        with self._cond:
            overwrote = self._slot is not None
            if overwrote:
                self.dropped_overwrite_count += 1
            self._seq += 1
            self.received_count += 1
            self._slot = BufferedFrame(
                payload=payload,
                arrival_mono_sec=stamp,
                sequence=self._seq,
            )
            self._cond.notify()
            return overwrote

    def take_latest(
        self,
        timeout_sec: float = 0.05,
        max_age_sec: Optional[float] = None,
        now_mono_sec: Optional[float] = None,
    ) -> Optional[BufferedFrame]:
        """Pop the newest unread frame if fresh; drops and returns None if stale."""
        with self._cond:
            if self._slot is None and not self._closed and timeout_sec > 0.0:
                self._cond.wait(timeout=timeout_sec)
            if self._closed or self._slot is None:
                return None

            frame = self._slot
            self._slot = None

            if max_age_sec is not None and max_age_sec > 0.0:
                now = time.monotonic() if now_mono_sec is None else float(now_mono_sec)
                if (now - frame.arrival_mono_sec) > max_age_sec:
                    self.dropped_stale_count += 1
                    return None

            self.processed_count += 1
            return frame

    def close(self) -> None:
        """Wake any waiting consumer and mark buffer closed."""
        with self._cond:
            self._closed = True
            self._cond.notify_all()

    def stats(self) -> Dict[str, int]:
        """Return snapshot counters for diagnostics."""
        with self._cond:
            return {
                'received': self.received_count,
                'processed': self.processed_count,
                'dropped_overwrite': self.dropped_overwrite_count,
                'dropped_stale': self.dropped_stale_count,
            }


class PerformanceTracker:
    """Rolling window tracker for inference latency, pipeline latency, and FPS."""

    def __init__(self, window_size: int = 30) -> None:
        size = max(int(window_size), 2)
        self._infer_ms: Deque[float] = deque(maxlen=size)
        self._pipeline_ms: Deque[float] = deque(maxlen=size)
        self._timestamps: Deque[float] = deque(maxlen=size)

    def record(
        self,
        inference_ms: float,
        pipeline_ms: float,
        completion_mono_sec: Optional[float] = None,
    ) -> None:
        """Record one completed frame measurement."""
        now = time.monotonic() if completion_mono_sec is None else float(completion_mono_sec)
        self._infer_ms.append(float(inference_ms))
        self._pipeline_ms.append(float(pipeline_ms))
        self._timestamps.append(now)

    @property
    def avg_inference_ms(self) -> float:
        return sum(self._infer_ms) / len(self._infer_ms) if self._infer_ms else 0.0

    @property
    def avg_pipeline_ms(self) -> float:
        return sum(self._pipeline_ms) / len(self._pipeline_ms) if self._pipeline_ms else 0.0

    @property
    def fps(self) -> float:
        if len(self._timestamps) < 2:
            avg_ms = self.avg_pipeline_ms
            return (1000.0 / avg_ms) if avg_ms > 1e-3 else 0.0
        span = self._timestamps[-1] - self._timestamps[0]
        if span <= 1e-6:
            avg_ms = self.avg_pipeline_ms
            return (1000.0 / avg_ms) if avg_ms > 1e-3 else 0.0
        return (len(self._timestamps) - 1) / span
