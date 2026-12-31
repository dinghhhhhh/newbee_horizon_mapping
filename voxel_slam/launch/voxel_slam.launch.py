import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    pkg = get_package_share_directory("voxel_slam")
    default_config = os.path.join(pkg, "config", "mid360.yaml")
    default_rviz = os.path.join(pkg, "rviz_cfg", "back.rviz")

    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=default_config),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rviz_cfg", default_value=default_rviz),
        ComposableNodeContainer(
            name="voxel_slam_container",
            namespace="",
            package="rclcpp_components",
            executable="component_container_mt",
            composable_node_descriptions=[
                ComposableNode(
                    package="voxel_slam",
                    plugin="VoxelSlamNode",
                    name="voxelslam",
                    parameters=[
                        ParameterFile(LaunchConfiguration("config_file"), allow_substs=True),
                        {"finish": False},
                    ],
                ),
            ],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", LaunchConfiguration("rviz_cfg")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
