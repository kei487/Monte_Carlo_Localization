#!/usr/bin/env python3
"""
MCL (Monte Carlo Localization) Launch File
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # パッケージのディレクトリを取得
    pkg_dir = get_package_share_directory('Monte_Carlo_Localization')

    # デフォルトのパラメータファイルパス
    default_params_file = os.path.join(pkg_dir, 'config', 'mcl_params.yaml')

    # Launch引数の宣言
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Path to the MCL parameters file'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time if true'
    )

    map_topic_arg = DeclareLaunchArgument(
        'map_topic',
        default_value='/map',
        description='Map topic name'
    )

    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic',
        default_value='/scan',
        description='LaserScan topic name'
    )

    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/odom',
        description='Odometry topic name'
    )

    imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value='/imu',
        description='IMU topic name'
    )

    # MCLノード
    mcl_node = Node(
        package='Monte_Carlo_Localization',
        executable='mcl_node',
        name='mcl_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        remappings=[
            ('/map', LaunchConfiguration('map_topic')),
            ('/scan', LaunchConfiguration('scan_topic')),
            ('/odom', LaunchConfiguration('odom_topic')),
            ('/imu', LaunchConfiguration('imu_topic')),
        ]
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        map_topic_arg,
        scan_topic_arg,
        odom_topic_arg,
        imu_topic_arg,
        mcl_node,
    ])

