"""Gazebo con Eltronico mandado por VELOCIDAD, como los servos continuos reales.
/eltronico (posiciones) -> posicion -> /servos/servoN/set -> servos_gazebo -> leg_velocity_controller.
Usa el URDF, el mundo y el nodo de `eltronico` sin modificarlos (el URDF se adapta en una copia temporal)."""
import atexit
import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

LEG_JOINTS = ('hip_left', 'knee_left', 'hip_right', 'knee_right')
CONTROLLERS_MARKER = '$(find eltronico)/config/controllers.yaml'


def build_velocity_urdf(urdf_text, controllers_yaml):
    """Apunta al YAML de velocidad y cambia el mando de las patas de posición a velocidad."""
    if urdf_text.count(CONTROLLERS_MARKER) != 1:
        raise RuntimeError('No se ha encontrado una única referencia al YAML en el URDF')
    urdf_text = urdf_text.replace(CONTROLLERS_MARKER, str(controllers_yaml))
    for joint in LEG_JOINTS:
        old = f'<joint name="{joint}">\n      <command_interface name="position" />'
        if urdf_text.count(old) != 1:
            raise RuntimeError(f'No se encuentra la interfaz de posición de {joint} en el URDF')
        urdf_text = urdf_text.replace(
            old, f'<joint name="{joint}">\n      <command_interface name="velocity" />')
    return urdf_text


def _launch_setup(context):
    robot_share = Path(get_package_share_directory('eltronico'))
    common_config = Path(get_package_share_directory('eltronico_gemelo')) / 'config'
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    world = robot_share / 'worlds' / 'eltronico.world.sdf'

    description_xml = build_velocity_urdf(
        (robot_share / 'urdf' / 'eltronico.urdf').read_text(encoding='utf-8'),
        common_config / 'controllers_velocity.yaml')
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', suffix='.urdf',
                                     prefix='eltronico_vel_', delete=False) as tmp_file:
        tmp_file.write(description_xml)
        urdf_path = Path(tmp_file.name)
    atexit.register(lambda: urdf_path.unlink(missing_ok=True))

    resources = [str(robot_share.parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1')
    gz_args = f"{'-s ' if headless else ''}-r -v 3 {world}"

    spawner_args = ['--controller-manager', '/controller_manager',
                    '--controller-manager-timeout', '60', '--switch-timeout', '20']
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(description_xml, value_type=str),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'eltronico_world', '-file', str(urdf_path), '-name', 'eltronico',
                        '-x', '0', '-y', '0', '-z', '0']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/eltronico/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/eltronico/caster_left/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/eltronico/caster_right/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts']),
        # Nodo de comportamientos de `eltronico`: sigue publicando posiciones como siempre.
        Node(package='eltronico', executable='main', name='eltronico', output='screen',
             parameters=[str(robot_share / 'config' / 'params.yaml'), {'use_sim_time': True}]),
        # Esperar a que Gazebo haya insertado el robot.
        TimerAction(period=6.0, actions=[Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster'] + spawner_args)]),
        TimerAction(period=8.0, actions=[Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['leg_velocity_controller', 'front_pitch_controller'] + spawner_args)]),
        TimerAction(period=10.0, actions=[
            Node(package='eltronico_gemelo', executable='servos_gazebo',
                 name='eltronico_servos_gazebo', output='screen',
                 parameters=[str(common_config / 'servos_gazebo.yaml')]),
            # Su /joint_states (medido por feedback) no se mezcla con el de Gazebo.
            Node(package='eltronico_common', executable='posicion', name='eltronico_posicion',
                 output='screen', parameters=[str(common_config / 'posicion_gazebo.yaml')],
                 remappings=[('/joint_states', '/eltronico_posicion/joint_states')]),
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: sólo física, sin ventana de Gazebo'),
        OpaqueFunction(function=_launch_setup),
    ])
