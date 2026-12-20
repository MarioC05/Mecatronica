"""Abre RViz y republica los TF del gemelo a partir de sus ángulos."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from eltronico_twin.cli import find_urdf


def launch_view(context):
    filename = LaunchConfiguration('urdf').perform(context)
    urdf = Path(filename).resolve() if filename else find_urdf()
    if urdf is None or not urdf.is_file():
        raise FileNotFoundError('Indica el URDF de Eltronico con urdf:=/ruta/eltronico.urdf')
    description = urdf.read_text().replace('package://eltronico/', urdf.parent.parent.resolve().as_uri() + '/')
    share = Path(get_package_share_directory('eltronico_twin'))
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='gemelo_robot_state_publisher',
             parameters=[{'robot_description': description, 'frame_prefix': 'gemelo/'}],
             remappings=[('joint_states', '/digital_twin/joint_states'),
                         ('robot_description', '/digital_twin/robot_description')]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'config/gemelo.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('urdf', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_view),
    ])
