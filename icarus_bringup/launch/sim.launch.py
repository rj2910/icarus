"""Shortcut: bringup.launch.py with hardware:=mujoco. Other arguments pass through.

    ros2 launch icarus_bringup sim.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('icarus_bringup'), 'launch', 'bringup.launch.py'])),
        launch_arguments={'hardware': 'mujoco'}.items())])
