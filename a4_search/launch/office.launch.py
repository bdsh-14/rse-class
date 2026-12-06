"""Start the existing course office/Nav2 stack and optionally its detector."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_detector', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rse_nav2'), 'launch', 'office_nav.launch.py',
            ])
        )),
        Node(
            package='apriltag_ros',
            executable='apriltag_node',
            name='apriltag',
            condition=IfCondition(LaunchConfiguration('start_detector')),
            parameters=[{
                'family': '36h11',
                'size': 0.24,
                'tag.ids': [0],
                'tag.frames': ['tag_0'],
                'tag.sizes': [0.24],
                'use_sim_time': True,
            }],
            remappings=[
                ('image_rect', '/camera/image_raw'),
                ('camera_info', '/camera/camera_info'),
            ],
            output='screen',
        ),
    ])
