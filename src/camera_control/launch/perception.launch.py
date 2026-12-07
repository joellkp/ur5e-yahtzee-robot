from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='detect_dice',
                              choices=['calibrate', 'detect_dice']),
        DeclareLaunchArgument('camera_config', default_value=PathJoinSubstitution([
            FindPackageShare('camera_control'), 'config', 'camera.yaml',
        ])),
        DeclareLaunchArgument('board_config', default_value=PathJoinSubstitution([
            FindPackageShare('arm_control_server'), 'config', 'board.yaml',
        ])),
        Node(package='camera_control', executable=LaunchConfiguration('mode'),
             name=LaunchConfiguration('mode'), output='screen',
             parameters=[LaunchConfiguration('board_config'), LaunchConfiguration('camera_config')]),
    ])
