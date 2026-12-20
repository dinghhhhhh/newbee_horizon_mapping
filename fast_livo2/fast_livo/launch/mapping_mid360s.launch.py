import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_path = get_package_share_directory("fast_livo")
    use_sim_time = LaunchConfiguration("use_sim_time")
    rviz_use = LaunchConfiguration("rviz")
    republish = LaunchConfiguration("republish")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false", description="Play bags with /clock"),
            DeclareLaunchArgument("rviz", default_value="true", description="Start RViz2"),
            DeclareLaunchArgument("republish", default_value="true", description="Republish compressed images"),
            Node(
                package="fast_livo",
                executable="fast_livo_mapping",
                name="fastLivoMapping",
                output="screen",
                parameters=[
                    os.path.join(package_path, "config", "mid360s.yaml"),
                    os.path.join(package_path, "config", "camera_pinhole.yaml"),
                    {"use_sim_time": use_sim_time},
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", os.path.join(package_path, "rviz_cfg", "fast_livo2.rviz")],
                parameters=[{"use_sim_time": use_sim_time}],
                condition=IfCondition(rviz_use),
            ),
            Node(
                package="image_transport",
                executable="republish",
                name="republish",
                arguments=["compressed", "raw"],
                remappings=[
                    ("in/compressed", "/left_camera/image/compressed"),
                    ("out", "/left_camera/image"),
                ],
                output="screen",
                condition=IfCondition(republish),
            ),
        ]
    )
