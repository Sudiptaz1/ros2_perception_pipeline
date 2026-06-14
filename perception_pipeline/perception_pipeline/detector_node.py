"""detector_node - the AI perception stage.

Subscribes to an Image, runs an Ultralytics YOLO model, and publishes:
  * /perception/detections   vision_msgs/Detection2DArray  (machine readable)
  * /perception/image_annotated  sensor_msgs/Image         (for RViz / rqt)
  * /perception/fps              std_msgs/Float32
  * /perception/inference_ms     std_msgs/Float32
  * /perception/e2e_ms           std_msgs/Float32          (capture -> publish)
  * /perception/metrics          std_msgs/String           (JSON, one line)

Model selection (param `model`) drives the backend automatically via
Ultralytics:
  yolov8n.pt        -> PyTorch (CPU or CUDA)         <- default, runs anywhere
  yolov8n.onnx      -> ONNX Runtime
  yolov8n.engine    -> TensorRT (build on the Jetson it will run on)

Targets ROS2 Humble (vision_msgs 4.x: BoundingBox2D.center.position.x,
ObjectHypothesisWithPose.hypothesis.class_id/score). On Foxy/Galactic those
field paths differ.
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
from vision_msgs.msg import (
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)
from cv_bridge import CvBridge

from perception_pipeline.latency import RollingMetrics

try:
    from ultralytics import YOLO
except ImportError:      # keep the node importable for tooling/tests
    YOLO = None


class DetectorNode(Node):
    def __init__(self):
        super().__init__("detector_node")
        self.declare_parameter("model", "yolov8n.pt")
        self.declare_parameter("device", "cpu")          # cpu | cuda | 0
        self.declare_parameter("conf_threshold", 0.45)
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("publish_annotated", True)

        model_path = self.get_parameter("model").value
        self.device = self.get_parameter("device").value
        self.conf = float(self.get_parameter("conf_threshold").value)
        self.imgsz = int(self.get_parameter("imgsz").value)
        self.publish_annotated = bool(self.get_parameter("publish_annotated").value)

        if YOLO is None:
            self.get_logger().fatal("ultralytics not installed: pip install ultralytics")
            raise RuntimeError("ultralytics missing")

        self.get_logger().info(f"loading model '{model_path}' on device '{self.device}'")
        self.model = YOLO(model_path)
        self.names = self.model.names
        self.bridge = CvBridge()
        self.metrics = RollingMetrics(window=30)

        self.sub = self.create_subscription(
            Image, "image", self.on_image, qos_profile_sensor_data)
        self.det_pub = self.create_publisher(Detection2DArray, "/perception/detections", 10)
        self.img_pub = self.create_publisher(Image, "/perception/image_annotated", 10)
        self.fps_pub = self.create_publisher(Float32, "/perception/fps", 10)
        self.inf_pub = self.create_publisher(Float32, "/perception/inference_ms", 10)
        self.e2e_pub = self.create_publisher(Float32, "/perception/e2e_ms", 10)
        self.met_pub = self.create_publisher(String, "/perception/metrics", 10)

        self._log_timer = self.create_timer(2.0, self._log_metrics)

    def on_image(self, msg: Image):
        recv_wall = time.time()
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = frame.shape[:2]

        t0 = time.monotonic()
        results = self.model.predict(
            frame, conf=self.conf, imgsz=self.imgsz,
            device=self.device, verbose=False)
        infer_s = time.monotonic() - t0

        self.metrics.tick()
        self.metrics.record_inference(infer_s)

        det_array = Detection2DArray()
        det_array.header = msg.header
        plain = []      # for marker/debug consumers

        r = results[0]
        boxes = r.boxes
        for b in boxes:
            x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
            score = float(b.conf[0])
            cls = int(b.cls[0])
            label = self.names.get(cls, str(cls)) if isinstance(self.names, dict) else self.names[cls]

            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = (x1 + x2) / 2.0
            det.bbox.center.position.y = (y1 + y2) / 2.0
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(label)
            hyp.hypothesis.score = score
            det.results.append(hyp)
            det_array.detections.append(det)
            plain.append({"label": label, "score": score,
                          "x1": x1, "y1": y1, "x2": x2, "y2": y2})

        self.det_pub.publish(det_array)

        # end-to-end latency: capture stamp (set in camera_node) -> now
        stamp = msg.header.stamp
        capture_wall = stamp.sec + stamp.nanosec * 1e-9
        if capture_wall > 0:
            self.metrics.record_e2e(max(0.0, recv_wall - capture_wall + infer_s))

        if self.publish_annotated:
            annotated = r.plot()      # BGR ndarray with boxes drawn
            out = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            out.header = msg.header
            self.img_pub.publish(out)

        self._publish_metrics()

    def _publish_metrics(self):
        d = self.metrics.as_dict()
        self.fps_pub.publish(Float32(data=float(d["fps"])))
        self.inf_pub.publish(Float32(data=float(d["inference_ms"])))
        self.e2e_pub.publish(Float32(data=float(d["e2e_ms"])))
        self.met_pub.publish(String(data=json.dumps(d)))

    def _log_metrics(self):
        d = self.metrics.as_dict()
        self.get_logger().info(
            f"fps={d['fps']:.1f}  infer={d['inference_ms']:.1f}ms  e2e={d['e2e_ms']:.1f}ms")


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
