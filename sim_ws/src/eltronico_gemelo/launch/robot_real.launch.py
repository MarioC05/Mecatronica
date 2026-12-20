"""Robot real: servidor de dispositivos + nodo de posición + controlador /eltronico.
/eltronico arranca sin configurar; usar `ros2 lifecycle set /eltronico configure|activate`.
Sin /eltronico/odom el controlador sólo mantiene postura (IDLE)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    common = get_package_share_directory('eltronico_common')
    server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(common, 'launch', 'servidor.launch.py')),
        launch_arguments={'simulate': LaunchConfiguration('simulate'),
                          'options': LaunchConfiguration('options')}.items())
    position = Node(package='eltronico_common', executable='posicion', name='eltronico_posicion',
                    parameters=[LaunchConfiguration('params_file')], output='screen')
    # Reloj real: el use_sim_time de los launch de Gazebo dejaría el controlador parado.
    controller = Node(
        package='eltronico', executable='eltronico_node', name='eltronico', output='screen',
        parameters=[os.path.join(get_package_share_directory('eltronico'), 'config', 'params.yaml'),
                    {'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('controller')))
    return LaunchDescription([
        DeclareLaunchArgument('simulate', default_value='false',
                              description='true: servidor sin hardware'),
        DeclareLaunchArgument('options', default_value='', description='Opciones de servos_tui'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(common, 'config', 'posicion.yaml'),
                              description='YAML del nodo de posición'),
        DeclareLaunchArgument('controller', default_value='true',
                              description='false: sólo servidor y nodo de posición'),
        server, position, controller,
    ])
