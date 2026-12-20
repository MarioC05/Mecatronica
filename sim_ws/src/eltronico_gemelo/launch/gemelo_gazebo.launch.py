"""Gemelo digital en Gazebo: el modelo de `eltronico` copia la postura del robot real.
Robot real: en la Pi corre servidor; en el PC, este launch con el mismo ROS_DOMAIN_ID.
Prueba sin robot: simulate:=true arranca aquí servidor --simulate y posicion."""
import atexit
import os
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONTROLLERS_MARKER = '$(find eltronico)/config/controllers.yaml'


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def _launch_setup(context):
    robot_share = Path(get_package_share_directory('eltronico'))
    common_share = Path(get_package_share_directory('eltronico_gemelo'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    world = robot_share / 'worlds' / 'eltronico.world.sdf'

    # Copia temporal del URDF que apunta al YAML del gemelo; el original no se toca.
    urdf_text = (robot_share / 'urdf' / 'eltronico.urdf').read_text(encoding='utf-8')
    if urdf_text.count(CONTROLLERS_MARKER) != 1:
        raise RuntimeError('No se ha encontrado una única referencia al YAML en el URDF')
    urdf_text = urdf_text.replace(
        CONTROLLERS_MARKER, str(common_share / 'config' / 'controllers_gemelo.yaml'))
    # El gemelo manda los cuatro piñones de forma explícita con su relación 3:1.
    # En Jazzy, ros2_control reserva las articulaciones mimic para estado.
    robot = ET.fromstring(urdf_text)
    for joint in robot.findall('joint'):
        mimic = joint.find('mimic')
        if joint.attrib['name'].startswith('motor_') and mimic is not None:
            joint.remove(mimic)
    for joint in robot.findall('ros2_control/joint'):
        if joint.attrib['name'].startswith('motor_') and joint.find('command_interface') is None:
            ET.SubElement(joint, 'command_interface', {'name': 'position'})
    if not _is_true(context, 'headless') or LaunchConfiguration('physics_mode').perform(context) == 'imu':
        gazebo = ET.SubElement(robot, 'gazebo')
        loader = ET.SubElement(gazebo, 'plugin', {
            'filename': 'gz-sim-python-system-loader-system',
            'name': 'gz::sim::systems::PythonSystemLoader',
        })
        ET.SubElement(loader, 'module_name').text = 'eltronico_gemelo.gemelo_soporte'
    urdf_text = ET.tostring(robot, encoding='unicode')
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', suffix='.urdf',
                                     prefix='eltronico_gemelo_', delete=False) as tmp_file:
        tmp_file.write(urdf_text)
        urdf_path = Path(tmp_file.name)
    atexit.register(lambda: urdf_path.unlink(missing_ok=True))

    resources = [str(robot_share.parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    gz_args = f"{'-s ' if _is_true(context, 'headless') else ''}-r -v 3 {world}"
    spawner_args = ['--controller-manager', '/controller_manager',
                    '--controller-manager-timeout', '60', '--switch-timeout', '20']

    actions = [
        SetEnvironmentVariable('PYTHONPATH', os.pathsep.join(p for p in sys.path if p)),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        # gz_ros2_control lee el modelo de /robot_description.
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(urdf_text, value_type=str),
                          'use_sim_time': True}],
             remappings=[('/joint_states', '/joint_state_broadcaster/joint_states')]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'eltronico_world', '-file', str(urdf_path),
                        '-name', 'eltronico_gemelo', '-x', '0', '-y', '0', '-z', '0']),
        # Sólo /clock: odometría y contactos del gemelo no son los del robot real.
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/gemelo/soporte@geometry_msgs/msg/Pose]gz.msgs.Pose']),
        TimerAction(period=6.0, actions=[Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', 'gemelo_position_controller'] + spawner_args)]),
        TimerAction(period=9.0, actions=[Node(
            package='eltronico_gemelo', executable='gemelo_gazebo', name='eltronico_gemelo',
            parameters=[{'swap_sides': _is_true(context, 'swap_sides'),
                         'use_tui_calibration': not _is_true(context, 'simulate')
                         and _is_true(context, 'use_tui_calibration'),
                         'physics_mode': LaunchConfiguration('physics_mode'),
                         'physics_selector': not _is_true(context, 'headless')}], output='screen')]),
    ]
    if _is_true(context, 'simulate'):
        actions += [
            Node(package='eltronico_common', executable='servidor', arguments=['--simulate'],
                 output='screen'),
            Node(package='eltronico_common', executable='posicion', name='eltronico_posicion',
                 parameters=[LaunchConfiguration('params_file')], output='screen'),
        ]
    return actions


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('eltronico_common'), 'config', 'posicion.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('simulate', default_value='false',
                              description='true: servidor --simulate y posicion en este equipo'),
        DeclareLaunchArgument('swap_sides', default_value='true',
                              description='true: pata real izquierda -> *_right del URDF (en -Y)'),
        DeclareLaunchArgument('use_tui_calibration', default_value='true',
                              description='Usar el cero y la orientación de la TUI en hardware'),
        DeclareLaunchArgument('physics_mode', default_value='physics', choices=['physics', 'imu'],
                              description='Modo del chasis al arrancar: physics o imu'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: sólo física, sin ventana de Gazebo'),
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='YAML del nodo posicion (sólo con simulate:=true)'),
        OpaqueFunction(function=_launch_setup),
    ])
