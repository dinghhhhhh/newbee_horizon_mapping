import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')

    # 在当前终端里用 gdb 拉起节点。参数仍来自 mid360.yaml，不在这里另写一套。
    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='lidar_mapping_node',
        output='screen',
        prefix='gdb -ex run --args',
        parameters=[
            PathJoinSubstitution([config_path, config_file]),
            {'use_sim_time': use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='为 true 时使用 /clock。播 bag 时打开',
        ),
        DeclareLaunchArgument(
            'config_path',
            default_value=default_config_path,
            description='参数 yaml 所在目录',
        ),
        DeclareLaunchArgument(
            'config_file',
            default_value='mid360.yaml',
            description='参数文件名，默认是 MID-360',
        ),
        fast_lio_node,
    ])
