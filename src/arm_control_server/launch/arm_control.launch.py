from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('arm_control_server')
    return LaunchDescription([
        DeclareLaunchArgument('operating_mode', default_value='game',
                              choices=['game', 'calibration']),
        DeclareLaunchArgument('board_config', default_value=PathJoinSubstitution([
            share, 'config', 'board.yaml',
        ])),
        DeclareLaunchArgument('hardware_config', default_value=PathJoinSubstitution([
            share, 'config', 'hardware.yaml',
        ])),
        Node(package='arm_control_server', executable='arm_control_action_server',
             name='arm_control_ur', output='screen',
             parameters=[LaunchConfiguration('board_config'),
                         LaunchConfiguration('hardware_config'),
                         {'operating_mode': LaunchConfiguration('operating_mode')}]),
    ])
