import os
from glob import glob
from setuptools import find_packages, setup

package_name = "perception_pipeline"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sudipta Das Gupta",
    maintainer_email="you@example.com",
    description="ROS2 YOLO perception pipeline with obstacle-stop safety controller.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "camera_node = perception_pipeline.camera_node:main",
            "detector_node = perception_pipeline.detector_node:main",
            "safety_node = perception_pipeline.safety_node:main",
            "lidar_obstacle_node = perception_pipeline.lidar_obstacle_node:main",
        ],
    },
)
