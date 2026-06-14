"""Rolling latency / throughput metrics.

Deliberately free of ROS2 / numpy / OpenCV imports so the math can be unit
tested on any machine. The detector node wraps an instance of RollingMetrics.

Three quantities are tracked:
  * fps          - frames actually processed per second (sliding window)
  * inference_ms - model forward-pass time, exponential moving average
  * e2e_ms       - capture-stamp -> publish, exponential moving average
                   (the number a downstream safety controller actually cares
                   about, since it includes transport + queueing, not just GPU)
"""

import time
from collections import deque


class RollingMetrics:
    def __init__(self, window: int = 30, alpha: float = 0.2):
        self._dt = deque(maxlen=window)     # inter-frame intervals
        self._alpha = alpha
        self._infer_ema = None
        self._e2e_ema = None
        self._last_tick = None

    def tick(self) -> None:
        """Call once per processed frame to update the FPS window."""
        now = time.monotonic()
        if self._last_tick is not None:
            self._dt.append(now - self._last_tick)
        self._last_tick = now

    def record_inference(self, seconds: float) -> None:
        self._infer_ema = self._ema(self._infer_ema, seconds)

    def record_e2e(self, seconds: float) -> None:
        self._e2e_ema = self._ema(self._e2e_ema, seconds)

    def _ema(self, prev, value):
        if prev is None:
            return value
        return self._alpha * value + (1.0 - self._alpha) * prev

    @property
    def fps(self) -> float:
        if not self._dt:
            return 0.0
        avg = sum(self._dt) / len(self._dt)
        return 1.0 / avg if avg > 0 else 0.0

    @property
    def inference_ms(self) -> float:
        return (self._infer_ema or 0.0) * 1000.0

    @property
    def e2e_ms(self) -> float:
        return (self._e2e_ema or 0.0) * 1000.0

    def as_dict(self) -> dict:
        return {
            "fps": round(self.fps, 2),
            "inference_ms": round(self.inference_ms, 2),
            "e2e_ms": round(self.e2e_ms, 2),
        }
