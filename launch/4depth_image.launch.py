# Depth images from the on-device disparity.
#
#   ros2 launch seeker 4depth_image.launch.py
#
# Publishes /front/depth/image_raw, /right/depth/image_raw,
#           /back/depth/image_raw,  /left/depth/image_raw
# (32FC1 metres by default, depth_encoding:=16UC1 for millimetres), plus
# everything 3undistort.launch.py publishes.

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import LoadComposableNodes  # noqa: E402
from launch_ros.descriptions import ComposableNode  # noqa: E402

from _seeker_launch_common import (  # noqa: E402
    INTRA_PROCESS, as_float, include_launch)

SIDES = ['front', 'right', 'back', 'left']


def depth_node(side):
    return ComposableNode(
        package='seeker',
        plugin='seeker::DisparityToDepthNode',
        name=f'disparity_to_depth_{side}',
        parameters=[{
            'min_depth': as_float('min_depth'),
            'max_depth': as_float('max_depth'),
            'output_encoding': LaunchConfiguration('depth_encoding'),
        }],
        remappings=[
            ('disparity', f'/{side}/disparity'),
            ('depth_image', f'/{side}/depth/image_raw'),
        ],
        extra_arguments=INTRA_PROCESS,
    )


def generate_launch_description():
    args = [
        DeclareLaunchArgument('container_name', default_value='seeker_container'),
        DeclareLaunchArgument('depth_encoding', default_value='32FC1',
                              description='32FC1 (metres) or 16UC1 (millimetres)'),
        DeclareLaunchArgument('min_depth', default_value='0.0',
                              description='Depths below this (m) are set invalid'),
        DeclareLaunchArgument('max_depth', default_value='0.0',
                              description='Depths above this (m) are set invalid, 0 = off'),
    ]

    return LaunchDescription(args + [
        include_launch('3undistort.launch.py'),
        LoadComposableNodes(
            target_container=LaunchConfiguration('container_name'),
            composable_node_descriptions=[depth_node(s) for s in SIDES],
        ),
    ])
