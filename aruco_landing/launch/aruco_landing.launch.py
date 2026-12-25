"""Start the camera bridge, MAVROS and the marker detector."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mavros = os.path.join(get_package_share_directory('mavros'), 'launch')
    config = os.path.join(get_package_share_directory('aruco_landing'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='udp://:14550@127.0.0.1:14555'),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[
                '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ]),
        Node(
            package='mavros', executable='mavros_node', namespace='mavros', output='screen',
            parameters=[
                os.path.join(mavros, 'apm_pluginlists.yaml'),
                os.path.join(mavros, 'apm_config.yaml'),
                os.path.join(config, 'mavros.yaml'),
                {'fcu_url': LaunchConfiguration('fcu_url')},
            ]),
        Node(package='aruco_landing', executable='marker_detector', output='screen'),
    ])
