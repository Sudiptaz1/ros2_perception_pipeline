"""Same pipeline as perception.launch.py but also opens RViz with the bundled
config so you can see the annotated image, detection markers, and GO/STOP/
FAILSAFE status marker at a glance. Good for the GitHub demo recording.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("perception_pipeline")
    rviz_cfg = os.path.join(pkg, "config", "perception.rviz")
    perception_launch = os.path.join(pkg, "launch", "perception.launch.py")

    args = [
        DeclareLaunchArgument("source", default_value="webcam"),
        DeclareLaunchArgument("video_path", default_value=""),
        DeclareLaunchArgument("device", default_value="cpu"),
    ]

    pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(perception_launch),
        launch_arguments={
            "source": LaunchConfiguration("source"),
            "video_path": LaunchConfiguration("video_path"),
            "device": LaunchConfiguration("device"),
        }.items(),
    )

    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", rviz_cfg], output="screen",
    )

    return LaunchDescription(args + [pipeline, rviz])
