from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile_args = ('rgb_camera.color_profile', 'depth_module.depth_profile')
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value='640x480x30') for name in profile_args],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py',
            ])),
            launch_arguments={
                'camera_namespace': 'camera', 'camera_name': 'camera', 'device_type': 'd415',
                'enable_color': 'true', 'enable_depth': 'true', 'enable_sync': 'true',
                'publish_tf': 'true',
                'align_depth.enable': 'true', 'pointcloud.enable': 'false',
                **{name: LaunchConfiguration(name) for name in profile_args},
            }.items(),
        ),
    ])
