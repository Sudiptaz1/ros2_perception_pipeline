"""safety_node - the obstacle-stop controller with reliability monitoring.

Subscribes to /perception/detections and decides GO / STOP / FAILSAFE using the
pure SafetyDecider. Runs on a fixed timer (not on the detection callback) so the
watchdog still fires when detections STOP ARRIVING - which is the whole point of
the fail-safe.

Publishes:
  * /cmd_vel            geometry_msgs/Twist   (0 on STOP/FAILSAFE, fwd on GO)
  * /emergency_stop     std_msgs/Bool         (True when not GO)
  * /perception/safety_state  std_msgs/String
  * /perception/markers       visualization_msgs/MarkerArray  (for RViz)
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from visualization_msgs.msg import MarkerArray
from vision_msgs.msg import Detection2DArray

from perception_pipeline.safety_logic import SafetyDecider, SafetyState, Detection
from perception_pipeline.viz import detection_markers, status_marker


class SafetyNode(Node):
    def __init__(self):
        super().__init__("safety_node")
        self.declare_parameter("stop_classes", ["person"])
        self.declare_parameter("conf_threshold", 0.50)
        self.declare_parameter("min_area_frac", 0.05)
        self.declare_parameter("roi_left", 0.25)
        self.declare_parameter("roi_right", 0.75)
        self.declare_parameter("detection_timeout", 0.5)
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("forward_speed", 0.20)
        self.declare_parameter("image_width", 640)
        self.declare_parameter("image_height", 480)

        self.decider = SafetyDecider(
            stop_classes=tuple(self.get_parameter("stop_classes").value),
            conf_threshold=float(self.get_parameter("conf_threshold").value),
            min_area_frac=float(self.get_parameter("min_area_frac").value),
            roi=(float(self.get_parameter("roi_left").value),
                 float(self.get_parameter("roi_right").value)),
            detection_timeout=float(self.get_parameter("detection_timeout").value),
        )
        self.fwd = float(self.get_parameter("forward_speed").value)
        self.img_w = int(self.get_parameter("image_width").value)
        self.img_h = int(self.get_parameter("image_height").value)
        self.img_area = float(self.img_w * self.img_h)

        self._last_dets = []
        self._last_plain = []
        self._last_msg_time = None
        self._last_header = None
        self._last_state = None

        self.create_subscription(Detection2DArray, "/perception/detections",
                                 self.on_detections, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.estop_pub = self.create_publisher(Bool, "/emergency_stop", 10)
        self.state_pub = self.create_publisher(String, "/perception/safety_state", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/perception/markers", 10)

        rate = float(self.get_parameter("control_rate").value)
        self.create_timer(1.0 / max(rate, 1.0), self.control_step)
        self.get_logger().info("safety_node up; failing safe until detections arrive")

    def on_detections(self, msg: Detection2DArray):
        self._last_msg_time = time.monotonic()
        self._last_header = msg.header
        dets, plain = [], []
        for d in msg.detections:
            if not d.results:
                continue
            top = max(d.results, key=lambda r: r.hypothesis.score)
            cx = d.bbox.center.position.x
            w, h = d.bbox.size_x, d.bbox.size_y
            dets.append(Detection(
                class_id=top.hypothesis.class_id,
                score=top.hypothesis.score,
                cx_norm=cx / self.img_w if self.img_w else 0.5,
                area_frac=(w * h) / self.img_area if self.img_area else 0.0,
            ))
            plain.append({"label": top.hypothesis.class_id,
                          "x1": cx - w / 2, "y1": d.bbox.center.position.y - h / 2,
                          "x2": cx + w / 2, "y2": d.bbox.center.position.y + h / 2})
        self._last_dets = dets
        self._last_plain = plain

    def control_step(self):
        now = time.monotonic()
        state, reason = self.decider.decide(self._last_dets, now, self._last_msg_time)

        cmd = Twist()
        if state is SafetyState.GO:
            cmd.linear.x = self.fwd
        # STOP and FAILSAFE both leave cmd at all-zero

        self.cmd_pub.publish(cmd)
        self.estop_pub.publish(Bool(data=(state is not SafetyState.GO)))
        self.state_pub.publish(String(data=f"{state.value}: {reason}"))
        self._publish_markers(state)

        if state is not self._last_state:
            lvl = self.get_logger().warn if state is not SafetyState.GO else self.get_logger().info
            lvl(f"state -> {state.value} ({reason})")
            self._last_state = state

    def _publish_markers(self, state):
        if self._last_header is None:
            return
        arr = detection_markers(self._last_plain, self._last_header)
        arr.markers.append(status_marker(state.value, self._last_header))
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
