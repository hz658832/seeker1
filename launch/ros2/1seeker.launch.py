# Basic data stream: fisheye images + disparity + IMU.
#
# The driver runs as a component inside a multi-threaded container, so the
# other launch files can load their processing components into the same
# process and get the images zero-copy.
#
#   ros2 launch seeker 1seeker.launch.py

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    args = [
        DeclareLaunchArgument('pub_disparity_img', default_value='true',
                              description='是否发布视差图像 (16UC1 */disparity/image_raw)'),
        DeclareLaunchArgument('pub_disparity', default_value='true',
                              description='是否发布视差消息 (stereo_msgs/DisparityImage)'),
        DeclareLaunchArgument('pub_imu', default_value='true',
                              description='是否发布IMU数据'),
        DeclareLaunchArgument('time_sync', default_value='true',
                              description='是否启用时间同步 (device clock <- host clock)'),
        DeclareLaunchArgument('imu_link', default_value='imu',
                              description='IMU frame id (root of the published TF tree)'),
        DeclareLaunchArgument('container_name', default_value='seeker_container',
                              description='Name of the component container'),
    ]

    seeker_driver = ComposableNode(
        package='seeker',
        plugin='seeker::SeekerNode',
        name='seeker_node',
        parameters=[{
            'pub_disparity_img': LaunchConfiguration('pub_disparity_img'),
            'pub_disparity': LaunchConfiguration('pub_disparity'),
            'pub_imu': LaunchConfiguration('pub_imu'),
            'time_sync': LaunchConfiguration('time_sync'),
            'imu_link': LaunchConfiguration('imu_link'),
        }],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    container = ComposableNodeContainer(
        name=LaunchConfiguration('container_name'),
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[seeker_driver],
        output='screen',
    )

    return LaunchDescription(args + [container])
