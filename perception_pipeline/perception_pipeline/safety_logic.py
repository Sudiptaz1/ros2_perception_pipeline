"""Safety decision logic for the obstacle-stop behaviour.

This is the heart of the "autonomous obstacle-stop with reliability
monitoring" claim, and it is intentionally a pure function of its inputs so it
can be unit tested without a running ROS2 graph.

State machine
-------------
    FAILSAFE : we have NOT received a fresh detection message within
               `detection_timeout` seconds. We do not know the world state, so
               we fail to the safe action (STOP). This covers a crashed /
               starved detector, a dropped camera, or transport back-pressure.
    STOP     : at least one qualifying obstacle is in the safety corridor.
    GO       : detections are fresh and the corridor is clear.

A detection "qualifies" when it is fresh, scores above threshold, sits inside
the central region-of-interest, and is either (a) one of the configured
stop classes (e.g. person) or (b) large enough to be a generic hazard
(area fraction >= min_area_frac) regardless of class. The size fallback means
the robot still stops for an un-trained object (cone/box) that fills the frame.
"""

from dataclasses import dataclass
from enum import Enum


class SafetyState(str, Enum):
    GO = "GO"
    STOP = "STOP"
    FAILSAFE = "FAILSAFE"


@dataclass
class Detection:
    class_id: str
    score: float
    cx_norm: float      # bbox centre x, normalised 0..1
    area_frac: float    # bbox area / image area, 0..1


class SafetyDecider:
    def __init__(
        self,
        stop_classes=("person",),
        conf_threshold: float = 0.50,
        min_area_frac: float = 0.05,
        roi=(0.25, 0.75),
        detection_timeout: float = 0.5,
    ):
        self.stop_classes = set(stop_classes)
        self.conf_threshold = conf_threshold
        self.min_area_frac = min_area_frac
        self.roi = roi
        self.detection_timeout = detection_timeout

    def _qualifies(self, d: Detection) -> bool:
        if d.score < self.conf_threshold:
            return False
        if not (self.roi[0] <= d.cx_norm <= self.roi[1]):
            return False
        is_stop_class = d.class_id in self.stop_classes
        is_big = d.area_frac >= self.min_area_frac
        return is_stop_class or is_big

    def decide(self, detections, now: float, last_msg_time):
        """Return (SafetyState, human-readable reason)."""
        if last_msg_time is None or (now - last_msg_time) > self.detection_timeout:
            age = "never" if last_msg_time is None else f"{now - last_msg_time:.2f}s"
            return SafetyState.FAILSAFE, f"detection watchdog tripped (last={age})"

        triggers = [d for d in detections if self._qualifies(d)]
        if triggers:
            d = max(triggers, key=lambda x: x.area_frac)
            return SafetyState.STOP, f"{d.class_id} score={d.score:.2f} area={d.area_frac:.2f}"

        return SafetyState.GO, "corridor clear"
