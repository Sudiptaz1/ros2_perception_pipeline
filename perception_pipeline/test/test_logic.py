"""Unit tests for the dependency-free logic. Run with: pytest -q
These do NOT require a ROS2 install, which makes them CI-friendly.
"""

import time

from perception_pipeline.latency import RollingMetrics
from perception_pipeline.safety_logic import SafetyDecider, SafetyState, Detection


def test_fps_and_emas():
    m = RollingMetrics(window=10)
    for _ in range(5):
        m.tick()
        time.sleep(0.01)
    m.record_inference(0.02)
    m.record_e2e(0.05)
    assert m.fps > 0
    assert m.inference_ms > 0
    assert m.e2e_ms > 0


def _decider():
    return SafetyDecider(stop_classes=("person",), conf_threshold=0.5,
                         min_area_frac=0.05, roi=(0.25, 0.75),
                         detection_timeout=0.5)


def test_failsafe_when_never_received():
    s, _ = _decider().decide([], now=10.0, last_msg_time=None)
    assert s is SafetyState.FAILSAFE


def test_failsafe_when_stale():
    d = [Detection("person", 0.9, 0.5, 0.2)]
    s, _ = _decider().decide(d, now=10.0, last_msg_time=9.0)
    assert s is SafetyState.FAILSAFE


def test_stop_on_centred_person():
    d = [Detection("person", 0.9, 0.5, 0.2)]
    s, _ = _decider().decide(d, now=10.0, last_msg_time=9.9)
    assert s is SafetyState.STOP


def test_go_when_person_off_to_side():
    d = [Detection("person", 0.9, 0.05, 0.2)]
    s, _ = _decider().decide(d, now=10.0, last_msg_time=9.9)
    assert s is SafetyState.GO


def test_go_on_low_confidence():
    d = [Detection("person", 0.30, 0.5, 0.2)]
    s, _ = _decider().decide(d, now=10.0, last_msg_time=9.9)
    assert s is SafetyState.GO


def test_size_fallback_stops_untrained_class():
    d = [Detection("traffic light", 0.8, 0.5, 0.30)]
    s, _ = _decider().decide(d, now=10.0, last_msg_time=9.9)
    assert s is SafetyState.STOP


def test_small_untrained_class_is_ignored():
    d = [Detection("traffic light", 0.8, 0.5, 0.01)]
    s, _ = _decider().decide(d, now=10.0, last_msg_time=9.9)
    assert s is SafetyState.GO
