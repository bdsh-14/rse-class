"""Launch your A4 nodes after the classroom office stack is running."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock'),

        Node(
            package='a4_search',
            executable='search_coordinator',          # ← use the name that appears in ros2 pkg executables
            name='search_coordinator',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'dwell_duration': 4.0,
                'scan_angular_z': 0.35,
                'detection_topic': '/fiducial_pose/camera',
                'max_detection_age': 0.8,
            }],
        ),
    ])