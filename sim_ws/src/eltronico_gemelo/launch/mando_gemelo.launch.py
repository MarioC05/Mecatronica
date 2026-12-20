"""Deslizadores para mandar posiciones al robot (real o --simulate) a través del nodo posicion.
Necesita servidor + posicion en marcha y `ros2 service call /eltronico_posicion/arm ...`.
Los límites de los deslizadores salen del mismo YAML que usa posicion."""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

JOINTS = ['hip_left', 'knee_left', 'hip_right', 'knee_right']


def slider_urdf(lower_deg, upper_deg):
    """URDF mínimo: sólo las 4 articulaciones, con los límites de posicion, para la GUI."""
    joints = ''.join(
        f'<link name="{name}_link"/><joint name="{name}" type="revolute">'
        f'<parent link="base"/><child link="{name}_link"/><axis xyz="0 1 0"/>'
        f'<limit lower="{math.radians(lo)}" upper="{math.radians(hi)}" effort="1" velocity="1"/>'
        '</joint>'
        for name, lo, hi in zip(JOINTS, lower_deg, upper_deg))
    return f'<robot name="eltronico_mando"><link name="base"/>{joints}</robot>'


def _launch_setup(context):
    with open(LaunchConfiguration('params_file').perform(context), encoding='utf-8') as params:
        config = yaml.safe_load(params)['eltronico_posicion']['ros__parameters']
    description = slider_urdf(config['lower_limit_deg'], config['upper_limit_deg'])
    # Todo bajo /mando para no mezclarse con el TF ni el /joint_states del robot o del gemelo.
    remappings = [('/joint_states', '/mando/joint_states'),
                  ('/robot_description', '/mando/robot_description'),
                  ('/tf', '/mando/tf'), ('/tf_static', '/mando/tf_static')]
    return [
        # La GUI de Jazzy lee el modelo del topic robot_description.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='mando_description', output='screen', remappings=remappings,
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             name='mando_sliders', output='screen', remappings=remappings),
        Node(package='eltronico_gemelo', executable='mando_gemelo', name='eltronico_mando',
             output='screen'),
        # Botón gemelo digital <-> simulación, armar y parar.
        Node(package='eltronico_gemelo', executable='panel_gemelo', name='eltronico_panel',
             output='screen'),
    ]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('eltronico_common'), 'config', 'posicion.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='YAML de posicion: de aquí salen los límites'),
        OpaqueFunction(function=_launch_setup),
    ])

