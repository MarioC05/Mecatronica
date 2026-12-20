"""Launch principal del robot (ejemplo con talker/listener).

Uso:
  ros2 launch robot_common robot.launch.py
  ros2 launch robot_common robot.launch.py use_listener:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_common')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    use_listener = LaunchConfiguration('use_listener')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_listener', default_value='true',
            description='Lanzar también el nodo listener'),

        LogInfo(msg='Arrancando robot_common...'),

        # Sustituye estos nodos de ejemplo por los de tu robot
        Node(
            package='demo_nodes_cpp',
            executable='talker',
            name='talker',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='demo_nodes_py',
            executable='listener',
            name='listener',
            output='screen',
            condition=IfCondition(use_listener),
        ),
    ])
