"""Arranque del robot en modo examen (19/12/2026): servidor + nodo del mando IR + lector «examen» + bridges.

    ros2 launch eltronico_common examen.launch.py

Lo lanza al encender la Pi el servicio config/arranque/eltronico-examen.service (no activado).
Botones: 0 subir (LIFECYCLE 7), 1 esquivar (ANDAR 8), 2 andar (ANDAR 4); siempre botón + PLAY.
"""
import shlex

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SERVER_OPTIONS = '--distance-backend gpio'


def _launch(context):
    share = get_package_share_directory('eltronico_common')
    options = shlex.split(LaunchConfiguration('opciones').perform(context))
    actions = [
        # respawn: si el servidor se cae (p. ej. I2C al arrancar), se vuelve a lanzar solo a los 3 s.
        Node(package='eltronico_common', executable='servidor', name='eltronico_devices', output='screen',
             arguments=options + ['--walk-real-config', f'{share}/config/posicion.yaml'],
             respawn=True, respawn_delay=3.0),
        Node(package='eltronico_common', executable='examen', name='eltronico_examen', output='screen'),
    ]
    try:
        ir_share = get_package_share_directory('eltronico_ir')
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(f'{ir_share}/launch/mando_ir.launch.py')))
    except PackageNotFoundError:
        actions.append(LogInfo(msg='examen: falta el paquete eltronico_ir; el mando IR no funcionará.'))
    if LaunchConfiguration('bridges').perform(context).lower() in ('true', '1', 'si', 'sí'):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(f'{share}/launch/bridges.launch.py')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('opciones', default_value=SERVER_OPTIONS,
                              description='Opciones del servidor (servos_tui)'),
        DeclareLaunchArgument('bridges', default_value='true',
                              description='true: lanza también launch/bridges.launch.py'),
        OpaqueFunction(function=_launch),
    ])
