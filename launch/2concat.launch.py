# Panoramic stitching of the four fisheye cameras.
#
#   ros2 launch seeker 2concat.launch.py concat_method:=3
#   ros2 run rqt_image_view rqt_image_view /concat_undistort_node/image
#
# concat_method
#   0  simple cylindrical 360 panorama (visible seams, cheapest)
#   1  blended bird's-eye view   (blend_weight, bev_ground_height, bev_fx)
#   2  blended cylindrical 360   (blend_weight, pano_radius)
#   3  blended stereographic 720 (blend_weight, pano_radius)
# blend_weight: 0 = average overlapping cameras (ghosting) ... 1 = hard seams.
# pano_radius:  distance (cm) at which the cameras are fused, i.e. the typical
#               distance of the scene.
# bev_ground_height: ground height relative to the module in metres (e.g. -1.0).

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription  # noqa: E402
from launch.actions import DeclareLaunchArgument  # noqa: E402
from launch.substitutions import LaunchConfiguration  # noqa: E402
from launch_ros.actions import LoadComposableNodes  # noqa: E402
from launch_ros.descriptions import ComposableNode  # noqa: E402

from _seeker_launch_common import (  # noqa: E402
    INTRA_PROCESS, as_float, as_int, calibration_arguments, camera_name_arguments,
    include_launch)


def generate_launch_description():
    args = calibration_arguments() + camera_name_arguments() + [
        DeclareLaunchArgument('process_every_nth_frame', default_value='1'),
        DeclareLaunchArgument('concat_method', default_value='3'),
        DeclareLaunchArgument('concat_width', default_value='640'),
        DeclareLaunchArgument('concat_height', default_value='640'),
        DeclareLaunchArgument('blend_weight', default_value='0.4'),
        DeclareLaunchArgument('pano_radius', default_value='300'),
        DeclareLaunchArgument('bev_ground_height', default_value='-1.5'),
        DeclareLaunchArgument('bev_fx', default_value='100'),
        DeclareLaunchArgument('undistort_node_name', default_value='concat_undistort_node',
                              description='Output topic is /<undistort_node_name>/image'),
    ]

    concat = ComposableNode(
        package='seeker',
        plugin='seeker::ImageConcatNode',
        name='concat_node',
        parameters=[{
            'calib_file': LaunchConfiguration('calib_file'),
            'first_camera_namespace': LaunchConfiguration('front_left_camera_name'),
            'second_camera_namespace': LaunchConfiguration('front_right_camera_name'),
            'third_camera_namespace': LaunchConfiguration('back_right_camera_name'),
            'fourth_camera_namespace': LaunchConfiguration('back_left_camera_name'),
            'process_every_nth_frame': as_int('process_every_nth_frame'),
            'concat_method': as_int('concat_method'),
            'concat_width': as_int('concat_width'),
            'concat_height': as_int('concat_height'),
            'blend_weight': as_float('blend_weight'),
            'pano_radius': as_float('pano_radius'),
            'bev_ground_height': as_float('bev_ground_height'),
            'bev_fx': as_float('bev_fx'),
            'frame_id': LaunchConfiguration('imu_link'),
        }],
        remappings=[
            ('raw/first/image', '/fisheye/left/image_raw'),
            ('raw/second/image', '/fisheye/right/image_raw'),
            ('raw/third/image', '/fisheye/bright/image_raw'),
            ('raw/fourth/image', '/fisheye/bleft/image_raw'),
            ('rect/image', ['/', LaunchConfiguration('undistort_node_name'), '/image']),
        ],
        extra_arguments=INTRA_PROCESS,
    )

    return LaunchDescription(args + [
        include_launch('1seeker.launch.py'),
        LoadComposableNodes(
            target_container=LaunchConfiguration('container_name'),
            composable_node_descriptions=[concat],
        ),
    ])
