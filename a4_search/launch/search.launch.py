"""Launch your A4 nodes after the classroom office stack is running."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # Add a launch_ros.actions.Node for your coordinator once installed.
        # Pass parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}].
        # Add any separate detection/marker nodes you write. Do not start
        # a second Nav2 stack or a second detector if already running.
        LogInfo(msg='A4 starter: add your nodes in search.launch.py.'),
    ])
