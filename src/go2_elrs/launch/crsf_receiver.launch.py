from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('go2_elrs'), 'config', 'crsf_receiver.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('config', default_value=default_config),
        Node(
            package='go2_elrs',
            executable='crsf_receiver_node',
            name='crsf_receiver_node',
            output='screen',
            parameters=[LaunchConfiguration('config'), {
                'device': LaunchConfiguration('device'),
            }],
        ),
    ])
