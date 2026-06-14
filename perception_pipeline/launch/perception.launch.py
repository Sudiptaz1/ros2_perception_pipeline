"""Bring up the full pipeline: camera -> detector -> safety.

Examples:
  ros2 launch perception_pipeline perception.launch.py
  ros2 launch perception_pipeline perception.launch.py source:=video video_path:=/data/clip.mp4
  ros2 launch perception_pipeline perception.launch.py device:=cuda model:=yolov8n.engine

To use an EXISTING camera topic (Gazebo / RealSense), set use_camera:=false and
remap the detector input via the image_topic arg.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("perception_pipeline")
    params = os.path.join(pkg, "config", "params.yaml")

    args = [
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("source", default_value="webcam"),
        DeclareLaunchArgument("video_path", default_value=""),
        DeclareLaunchArgument("image_topic", default_value="/camera/image"),
        DeclareLaunchArgument("model", default_value="yolov8n.pt"),
        DeclareLaunchArgument("device", default_value="cpu"),
    ]

    use_camera = LaunchConfiguration("use_camera")
    image_topic = LaunchConfiguration("image_topic")

    camera = Node(
        package="perception_pipeline", executable="camera_node", name="camera_node",
        parameters=[params, {
            "source": LaunchConfiguration("source"),
            "video_path": LaunchConfiguration("video_path"),
        }],
        remappings=[("image", image_topic)],
        condition=IfCondition(use_camera),
        output="screen",
    )

    detector = Node(
        package="perception_pipeline", executable="detector_node", name="detector_node",
        parameters=[params, {
            "model": LaunchConfiguration("model"),
            "device": LaunchConfiguration("device"),
        }],
        remappings=[("image", image_topic)],
        output="screen",
    )

    safety = Node(
        package="perception_pipeline", executable="safety_node", name="safety_node",
        parameters=[params],
        output="screen",
    )

    return LaunchDescription(args + [camera, detector, safety])
