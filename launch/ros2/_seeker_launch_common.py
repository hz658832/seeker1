# Helpers shared by the Seeker ROS2 launch files (not a launch file itself).

import os

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

LAUNCH_DIR = os.path.dirname(os.path.abspath(__file__))

# Load every processing component into the driver's container with
# intra-process communication, so images are passed without copying.
INTRA_PROCESS = [{'use_intra_process_comms': True}]


def include_launch(file_name):
    """Include another launch file of this package (arguments pass through)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, file_name)))


def calibration_arguments():
    """'config' / 'calib_file' arguments, shared by all launch files."""
    return [
        DeclareLaunchArgument(
            'config', default_value='seeker_omni_depth',
            description='Config folder under share/seeker/config'),
        DeclareLaunchArgument(
            'calib_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('seeker'), 'config', LaunchConfiguration('config'),
                'kalibr_cam_chain.yaml']),
            description='Kalibr camchain yaml (generate it with script/1get_kalibr_info.py)'),
        DeclareLaunchArgument(
            'container_name', default_value='seeker_container',
            description='Component container created by 1seeker.launch.py'),
        DeclareLaunchArgument(
            'imu_link', default_value='imu',
            description='IMU frame id (root of the published TF tree)'),
    ]


def camera_name_arguments():
    return [
        DeclareLaunchArgument('front_left_camera_name', default_value='cam0'),
        DeclareLaunchArgument('front_right_camera_name', default_value='cam1'),
        DeclareLaunchArgument('back_right_camera_name', default_value='cam2'),
        DeclareLaunchArgument('back_left_camera_name', default_value='cam3'),
    ]


def as_int(name):
    return ParameterValue(LaunchConfiguration(name), value_type=int)


def as_float(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def as_bool(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)
