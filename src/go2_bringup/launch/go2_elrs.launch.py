import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


class Go2LaunchConfig:
    def __init__(self):
        elrs_share = get_package_share_directory('go2_elrs')
        self.configs = {
            'crsf_receiver': os.path.join(elrs_share, 'config', 'crsf_receiver.yaml'),
        }


class Go2NodeFactory:
    def __init__(self, config: Go2LaunchConfig):
        self.config = config

    def create_launch_args(self):
        return [
            DeclareLaunchArgument(
                'device',
                default_value='/dev/ttyTHS1',
                description='CRSF receiver UART device',
            ),
            DeclareLaunchArgument(
                'config',
                default_value=self.config.configs['crsf_receiver'],
                description='CRSF receiver parameter file',
            ),
        ]

    def create_receiver_node(self):
        return [
            Node(
                package='go2_elrs',
                executable='crsf_receiver_node',
                name='crsf_receiver_node',
                output='screen',
                parameters=[LaunchConfiguration('config'), {
                    'device': LaunchConfiguration('device'),
                }],
            ),
        ]


def generate_launch_description():
    config = Go2LaunchConfig()
    factory = Go2NodeFactory(config)

    return LaunchDescription([
        *factory.create_launch_args(),
        *factory.create_receiver_node(),
    ])
