# Coloured point clouds from the on-device disparity.
# Uses stereo_image_proc::PointCloudNode (sudo apt install ros-$ROS_DISTRO-stereo-image-proc).
#
#   ros2 launch seeker 5point_cloud.launch.py
#
# Publishes /front/points2 (frame depth0), /right/points2 (depth1),
#           /back/points2 (depth2),  /left/points2 (depth3).
# All depthN frames hang off the IMU frame in TF, so in rviz2 you can set the
# Fixed Frame to "imu" and show all four clouds together.

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import LoadComposableNodes  # noqa: E402
from launch_ros.descriptions import ComposableNode  # noqa: E402

from _seeker_launch_common import INTRA_PROCESS, as_bool, include_launch  # noqa: E402

SIDES = ['front', 'right', 'back', 'left']


def point_cloud_node(side):
    return ComposableNode(
        package='stereo_image_proc',
        plugin='stereo_image_proc::PointCloudNode',
        name=f'{side}_point_cloud2',
        parameters=[{
            'approximate_sync': True,
            'use_color': as_bool('use_color'),
            'avoid_point_cloud_padding': as_bool('avoid_point_cloud_padding'),
        }],
        remappings=[
            ('left/image_rect_color', f'/{side}/left/image_raw'),
            ('left/camera_info', f'/{side}/left/camera_info'),
            ('right/camera_info', f'/{side}/right/camera_info'),
            ('disparity', f'/{side}/disparity'),
            ('points2', f'/{side}/points2'),
        ],
        extra_arguments=INTRA_PROCESS,
    )


def generate_launch_description():
    args = [
        DeclareLaunchArgument('container_name', default_value='seeker_container'),
        DeclareLaunchArgument('use_color', default_value='true'),
        DeclareLaunchArgument('avoid_point_cloud_padding', default_value='false'),
    ]

    return LaunchDescription(args + [
        include_launch('3undistort.launch.py'),
        LoadComposableNodes(
            target_container=LaunchConfiguration('container_name'),
            composable_node_descriptions=[point_cloud_node(s) for s in SIDES],
        ),
    ])
