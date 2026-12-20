import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(package_path, 'rviz', 'fastlio.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='为 true 时使用 /clock。播 bag 时打开',
    )
    declare_config_path = DeclareLaunchArgument(
        'config_path',
        default_value=default_config_path,
        description='参数 yaml 所在目录',
    )
    declare_config_file = DeclareLaunchArgument(
        'config_file',
        default_value='mid360.yaml',
        description='参数文件名，默认是 MID-360',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='是否启动 RViz2',
    )
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_cfg',
        default_value=default_rviz_config_path,
        description='RViz2 配置文件',
    )

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='lidar_mapping_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([config_path, config_file]),
            {'use_sim_time': use_sim_time},
        ],
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_use),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_config_path,
        declare_config_file,
        declare_rviz,
        declare_rviz_config,
        fast_lio_node,
        rviz_node,
    ])
