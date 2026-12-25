# SPDX-FileCopyrightText: 2026 Edgar Carrasco
# SPDX-License-Identifier: MIT

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera_url = LaunchConfiguration("camera_url")
    publish_rate = LaunchConfiguration("publish_rate")
    poll_rate = LaunchConfiguration("poll_rate")

    return LaunchDescription([
        DeclareLaunchArgument(
            "camera_url",
            default_value="http://192.168.77.1",
            description="Base URL of the 4reel camera HTTP API",
        ),
        DeclareLaunchArgument(
            "publish_rate",
            default_value="5.0",
            description="Camera image and depth publishing rate in Hz",
        ),
        DeclareLaunchArgument(
            "poll_rate",
            default_value="5.0",
            description="YOLO HTTP polling rate in Hz",
        ),
        Node(
            package="fourreel_camera",
            executable="fourreel_cam",
            name="fourreel_cam",
            output="screen",
            parameters=[{
                "camera_url": camera_url,
                "publish_rate": publish_rate,
            }],
        ),
        Node(
            package="fourreel_camera",
            executable="fourreel_yolo",
            name="fourreel_yolo",
            output="screen",
            parameters=[{
                "camera_url": camera_url,
                "poll_rate": poll_rate,
            }],
        ),
    ])
