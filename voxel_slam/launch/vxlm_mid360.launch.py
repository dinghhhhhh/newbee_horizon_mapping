import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory("voxel_slam")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "voxel_slam.launch.py")),
            launch_arguments={
                "config_file": os.path.join(pkg, "config", "mid360.yaml"),
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),
    ])
