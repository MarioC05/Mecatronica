"""Nodo de posición. El servidor debe estar en marcha (servidor.launch.py) y la TUI cerrada."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('eltronico_common'), 'config', 'posicion.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default,
                              description='YAML de parámetros del nodo de posición'),
        Node(package='eltronico_common', executable='posicion', name='eltronico_posicion',
             parameters=[LaunchConfiguration('params_file')], output='screen'),
    ])
