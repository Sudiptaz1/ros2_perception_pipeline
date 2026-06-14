"""lidar_obstacle_node - optional secondary obstacle source.

A deliberately simple, explainable lidar/depth path: count PointCloud2 points
that fall inside a forward safety box and raise a flag when the count crosses a
threshold. This is NOT segmentation/clustering - it is a robust "something solid
is in my stopping corridor" guard that complements the camera (works in the
dark, no class needed).

Publishes:
  * /perception/lidar_obstacle   std_msgs/Bool

You can OR this with the camera e-stop in your robot's base controller, or
extend safety_node to subscribe to it.

Input: sensor_msgs/PointCloud2 on `points` (remap to your sensor's topic).
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool


class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__("lidar_obstacle_node")
        # forward safety box, metres, sensor frame (x fwd, y left, z up)
        self.declare_parameter("x_min", 0.1)
        self.declare_parameter("x_max", 1.5)
        self.declare_parameter("y_abs", 0.4)
        self.declare_parameter("z_min", -0.3)
        self.declare_parameter("z_max", 1.0)
        self.declare_parameter("min_points", 30)

        self.x_min = float(self.get_parameter("x_min").value)
        self.x_max = float(self.get_parameter("x_max").value)
        self.y_abs = float(self.get_parameter("y_abs").value)
        self.z_min = float(self.get_parameter("z_min").value)
        self.z_max = float(self.get_parameter("z_max").value)
        self.min_points = int(self.get_parameter("min_points").value)

        self.create_subscription(PointCloud2, "points", self.on_cloud,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Bool, "/perception/lidar_obstacle", 10)
        self.get_logger().info("lidar_obstacle_node up")

    def on_cloud(self, msg: PointCloud2):
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
        if pts.size == 0:
            self.pub.publish(Bool(data=False))
            return
        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
        in_box = ((x > self.x_min) & (x < self.x_max) &
                  (np.abs(y) < self.y_abs) &
                  (z > self.z_min) & (z < self.z_max))
        count = int(np.count_nonzero(in_box))
        obstacle = count >= self.min_points
        self.pub.publish(Bool(data=obstacle))
        if obstacle:
            self.get_logger().warn(f"lidar obstacle: {count} pts in safety box")


def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
