# Fisheye -> rectified pinhole stereo pairs (front / right / back / left).
#
#   ros2 launch seeker 3undistort.launch.py
#
# Publishes for each <side> in front, right, back, left:
#   /<side>/left/image_raw   /<side>/left/camera_info
#   /<side>/right/image_raw  /<side>/right/camera_info
# The rectified left image of each pair is pixel-aligned with /<side>/disparity
# and uses frame depth0 (front), depth1 (right), depth2 (back), depth3 (left).
# With publish_tf:=true static TFs imu -> camN and imu -> depthN(_right) are
# published, so all four sides share one TF tree.
#
# With publish_hires:=true (default) a second, higher-resolution rectification
# of the same pairs is published as well:
#   /<side>/left/hires/image_raw   /<side>/left/hires/camera_info
#   /<side>/right/hires/image_raw  /<side>/right/hires/camera_info
# It uses the same rectified frames (depthN, depthN_right) and field of view
# (hires_fx / hires_width = output_fx / output_width), only with more pixels,
# so it is NOT pixel-aligned with /<side>/disparity: scale pixel coordinates
# by hires_width / output_width to look up depth.

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.conditions import IfCondition  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import LoadComposableNodes  # noqa: E402
from launch_ros.descriptions import ComposableNode  # noqa: E402

from _seeker_launch_common import (  # noqa: E402
    INTRA_PROCESS, as_bool, as_float, as_int, calibration_arguments, camera_name_arguments,
    include_launch)

# side, first camera arg, second camera arg, first raw topic, second raw topic, index
STEREO_PAIRS = [
    ('front', 'front_left_camera_name', 'front_right_camera_name',
     '/fisheye/left/image_raw', '/fisheye/right/image_raw', 0),
    ('right', 'front_right_camera_name', 'back_right_camera_name',
     '/fisheye/right/image_raw', '/fisheye/bright/image_raw', 1),
    ('back', 'back_right_camera_name', 'back_left_camera_name',
     '/fisheye/bright/image_raw', '/fisheye/bleft/image_raw', 2),
    ('left', 'back_left_camera_name', 'front_left_camera_name',
     '/fisheye/bleft/image_raw', '/fisheye/left/image_raw', 3),
]


def stereo_undistort_node(side, first_cam, second_cam, first_raw, second_raw, index,
                          hires=False):
    # The hires instance only adds intrinsics: the rectified frames and their
    # TFs are identical, so it leaves publishing them to the main instance.
    arg = 'hires_' if hires else 'output_'
    topic = '/hires' if hires else ''
    return ComposableNode(
        package='seeker',
        plugin='seeker::StereoUndistortNode',
        name=f'{side}_stereo_undistort' + ('_hires' if hires else ''),
        parameters=[{
            'calib_file': LaunchConfiguration('calib_file'),
            'first_camera_namespace': LaunchConfiguration(first_cam),
            'second_camera_namespace': LaunchConfiguration(second_cam),
            'first_output_frame': f'depth{index}',
            'second_output_frame': f'depth{index}_right',
            'imu_frame': LaunchConfiguration('imu_link'),
            'publish_tf': False if hires else as_bool('publish_tf'),
            'process_every_nth_frame': as_int('process_every_nth_frame'),
            'output_width': as_int(arg + 'width'),
            'output_height': as_int(arg + 'height'),
            'output_fx': as_float(arg + 'fx'),
        }],
        remappings=[
            ('raw/first/image', first_raw),
            ('raw/second/image', second_raw),
            ('rect/first/image', f'/{side}/left{topic}/image_raw'),
            ('rect/second/image', f'/{side}/right{topic}/image_raw'),
            ('rect/first/camera_info', f'/{side}/left{topic}/camera_info'),
            ('rect/second/camera_info', f'/{side}/right{topic}/camera_info'),
        ],
        extra_arguments=INTRA_PROCESS,
    )


def generate_launch_description():
    args = calibration_arguments() + camera_name_arguments() + [
        DeclareLaunchArgument('process_every_nth_frame', default_value='1'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        # Rectified output camera. Must match the on-device disparity geometry
        # (640x480, f=320) for depth / point clouds to line up with the images.
        DeclareLaunchArgument('output_width', default_value='640'),
        DeclareLaunchArgument('output_height', default_value='480'),
        DeclareLaunchArgument('output_fx', default_value='320.0'),
        # Additional high-resolution rectified output (same frames and FOV as
        # above, 2x the pixels). Keep hires_fx / hires_width = output_fx /
        # output_width to preserve the field of view.
        DeclareLaunchArgument('publish_hires', default_value='true'),
        DeclareLaunchArgument('hires_width', default_value='1280'),
        DeclareLaunchArgument('hires_height', default_value='960'),
        DeclareLaunchArgument('hires_fx', default_value='640.0'),
    ]

    return LaunchDescription(args + [
        include_launch('1seeker.launch.py'),
        LoadComposableNodes(
            target_container=LaunchConfiguration('container_name'),
            composable_node_descriptions=[stereo_undistort_node(*p) for p in STEREO_PAIRS],
        ),
        LoadComposableNodes(
            condition=IfCondition(LaunchConfiguration('publish_hires')),
            target_container=LaunchConfiguration('container_name'),
            composable_node_descriptions=[
                stereo_undistort_node(*p, hires=True) for p in STEREO_PAIRS],
        ),
    ])
