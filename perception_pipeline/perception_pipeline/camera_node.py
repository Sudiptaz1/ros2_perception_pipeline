"""camera_node - a flexible image source.

Publishes sensor_msgs/Image so the rest of the pipeline does not care where
frames come from. Source is selectable so the repo runs on a bare laptop today
and on a robot later:

  source:=webcam   -> cv2.VideoCapture(device_index)        (default)
  source:=video    -> loop a video file at video_path
  source:=folder   -> loop *.jpg/*.png in image_dir

If you instead have a Gazebo / RealSense / OAK camera already publishing an
Image topic, DO NOT run this node. Just remap the detector's input:
    ros2 run perception_pipeline detector_node --ros-args -r image:=/your/camera/topic

Every frame is stamped with the current time so the detector can measure true
end-to-end latency from capture to detection.
"""

import glob
import os

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")
        self.declare_parameter("source", "webcam")        # webcam|video|folder
        self.declare_parameter("device_index", 0)
        self.declare_parameter("video_path", "")
        self.declare_parameter("image_dir", "")
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("frame_id", "camera")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)

        self.source = self.get_parameter("source").value
        self.frame_id = self.get_parameter("frame_id").value
        fps = float(self.get_parameter("fps").value)

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, "image", 10)

        self._frames = None       # for folder mode
        self._idx = 0
        self._cap = None
        self._open_source()

        self.timer = self.create_timer(1.0 / max(fps, 1.0), self._on_timer)
        self.get_logger().info(f"camera_node publishing from source='{self.source}'")

    def _open_source(self):
        if self.source == "webcam":
            idx = int(self.get_parameter("device_index").value)
            self._cap = cv2.VideoCapture(idx)
            self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter("width").value))
            self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter("height").value))
            if not self._cap.isOpened():
                self.get_logger().error(f"could not open webcam index {idx}")
        elif self.source == "video":
            path = self.get_parameter("video_path").value
            self._cap = cv2.VideoCapture(path)
            if not self._cap.isOpened():
                self.get_logger().error(f"could not open video '{path}'")
        elif self.source == "folder":
            d = self.get_parameter("image_dir").value
            self._frames = sorted(glob.glob(os.path.join(d, "*.jpg")) +
                                  glob.glob(os.path.join(d, "*.png")))
            if not self._frames:
                self.get_logger().error(f"no images found in '{d}'")
        else:
            self.get_logger().error(f"unknown source '{self.source}'")

    def _read(self):
        if self.source in ("webcam", "video"):
            ok, frame = self._cap.read()
            if not ok and self.source == "video":      # loop the clip
                self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, frame = self._cap.read()
            return frame if ok else None
        if self.source == "folder" and self._frames:
            frame = cv2.imread(self._frames[self._idx % len(self._frames)])
            self._idx += 1
            return frame
        return None

    def _on_timer(self):
        frame = self._read()
        if frame is None:
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._cap is not None:
            node._cap.release()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
