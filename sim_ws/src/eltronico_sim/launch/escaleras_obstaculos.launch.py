"""Gazebo con escalera y tubo de 11 x 25 cm para probar a esquivar andando por arrastre.
Usa el URDF de `eltronico` sin modificarlo: una copia temporal añade IMU y ultrasonido.
Las patas van por posición con forward_position_controller (config de eltronico)."""
import atexit
import math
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
import yaml

from eltronico_sim.esquivar_arrastre import JOINTS, DragAvoider, DragParams

WORLD_NAME = 'eltronico_obstaculos'
CONTROLLERS_MARKER = '$(find eltronico)/config/controllers.yaml'
TUBE_DIAMETER = 0.11
TUBE_LENGTH = 0.25

# HC-SR04 en la placa delantera (o en la trasera, mirando atrás) con un cono de ±15°.
US_FRONT = '0.126 0 0.218 0 0 0'
US_REAR = '-0.106 0 0.218 0 0 3.141593'

# IMU con el ruido y sesgo de giróscopo usados en la simulación PyBullet (0,3 y 0,5 °/s).
# A 1 kHz, como el muestreo interno del MPU6050: a 50 Hz los golpes de las patas se integran x20.
SENSORS_XML = """
  <gazebo reference="base">
    <sensor name="ultrasonido" type="gpu_lidar">
      <pose>{us_pose}</pose>
      <topic>/eltronico/ultrasonido</topic>
      <update_rate>20</update_rate>
      <always_on>true</always_on>
      <lidar>
        <scan>
          <horizontal><samples>7</samples><min_angle>-0.2618</min_angle><max_angle>0.2618</max_angle></horizontal>
          <vertical><samples>3</samples><min_angle>-0.2618</min_angle><max_angle>0.2618</max_angle></vertical>
        </scan>
        <range><min>0.02</min><max>4.0</max><resolution>0.003</resolution></range>
      </lidar>
    </sensor>
    <sensor name="imu" type="imu">
      <pose>0 0 0.216 0 0 0</pose>
      <topic>/eltronico/imu</topic>
      <update_rate>1000</update_rate>
      <always_on>true</always_on>
      <imu>
        <angular_velocity>
          <x><noise type="gaussian"><mean>0</mean><stddev>0.005</stddev><bias_mean>0.0087</bias_mean></noise></x>
          <y><noise type="gaussian"><mean>0</mean><stddev>0.005</stddev><bias_mean>0.0087</bias_mean></noise></y>
          <z><noise type="gaussian"><mean>0</mean><stddev>0.005</stddev><bias_mean>0.0087</bias_mean></noise></z>
        </angular_velocity>
      </imu>
    </sensor>
  </gazebo>
"""


# Pose de arrastre al arrancar (rad), como en PyBullet: con 0,18 N·m la retráctil no se
# recoge mientras soporta el peso, así que el robot empieza ya recogido y caído de morro.
DRAG_START = {'hip_left': math.radians(120), 'hip_right': math.radians(120),
              'knee_left': 0.0, 'knee_right': math.pi, 'front_pitch': math.pi / 2}
# Modo 7 de la Pi: patas a cero y retráctil ya recogida (en el robot se recoge de pie y cae de morro).
MODE7_START = {'front_pitch': math.pi / 2}
# Arrastre: base apoyada en el suelo y retráctil recogida; caderas hacia delante (120°) y tibias
# apuntando abajo-delante (rodilla -40°: pie justo sobre el suelo). Aparece ya tumbado (base a 0,19 m del origen).
CRAWL_START = {'hip_left': math.radians(120), 'hip_right': math.radians(120),
               'knee_left': math.radians(-40), 'knee_right': math.radians(-40), 'front_pitch': math.pi / 2}
CRAWL_SPAWN = ('0', '-0.186', '0')
# Postura de reposo medida en Gazebo tras esa caída (morro apoyado, cabeceo ~56°): el robot
# aparece ya así, con el cuerpo en el suelo, y no vuelca al empezar. (x, z en m; cabeceo en rad)
MODE7_SPAWN = ('0.006', '0.002', '0.98')


def build_urdf(urdf_text, controllers_yaml, initial=None, us_pose=US_FRONT):
    """Ruta absoluta al YAML, sensores añadidos y, si se pide, posición inicial de las articulaciones."""
    if urdf_text.count(CONTROLLERS_MARKER) != 1 or urdf_text.count('</robot>') != 1:
        raise RuntimeError('El URDF de eltronico no tiene la estructura esperada')
    urdf_text = urdf_text.replace(CONTROLLERS_MARKER, str(controllers_yaml))
    for joint, value in (initial or {}).items():
        old = (f'<joint name="{joint}">\n      <command_interface name="position" />\n'
               f'      <state_interface name="position" />')
        if urdf_text.count(old) != 1:
            raise RuntimeError(f'No se encuentra la interfaz de posición de {joint} en el URDF')
        urdf_text = urdf_text.replace(old, (
            f'<joint name="{joint}">\n      <command_interface name="position" />\n'
            f'      <state_interface name="position"><param name="initial_value">{value:.6f}</param>'
            f'</state_interface>'))
    return urdf_text.replace('</robot>', SENSORS_XML.replace('{us_pose}', us_pose) + '</robot>')


def walk_pose(params_file):
    """Pose inicial de la marcha del YAML (rad): la misma que el nodo busca antes de andar."""
    data = yaml.safe_load(Path(params_file).read_text(encoding='utf-8')) or {}
    values = (data.get('eltronico_esquivar') or {}).get('ros__parameters') or {}
    params = DragParams()
    for name, value in values.items():
        if hasattr(params, name):
            setattr(params, name, type(getattr(params, name))(value))
    core = DragAvoider(params, [0.0, 0.0, 0.0, 0.0, math.radians(params.front_deg)])
    pose = core._pose_goal() + [math.radians(params.front_deg)]
    return dict(zip(JOINTS, pose))


def andar_pose(mode, step_hip_deg):
    """Pose inicial de la pestaña ANDAR (rueda.py): la de su modo; paso a paso no tiene pose y usa
    step_hip_deg en las caderas (en el robot la deja el usuario). Rodilla izq. = PCA3 = knee_offset."""
    from eltronico_sim.rueda import MODES
    cfg = MODES[mode]
    hip = step_hip_deg if cfg.get('kind') == 'pasos' else cfg['hip']
    offset = 0.0 if cfg.get('kind') == 'pasos' else cfg['knee_offset']
    return {'hip_left': math.radians(hip), 'hip_right': math.radians(hip), 'knee_left': math.radians(offset),
            'knee_right': 0.0, 'front_pitch': math.pi / 2}


def tube_sdf(lying):
    """Tubo estático de 11 cm de diámetro y 25 cm de largo (de pie o tumbado)."""
    radius, length = TUBE_DIAMETER / 2, TUBE_LENGTH
    # Tumbado: eje a lo largo de Y, cruzado en el camino.
    pose = f'0 0 {radius} {math.pi / 2} 0 0' if lying else f'0 0 {length / 2} 0 0 0'
    geometry = f'<geometry><cylinder><radius>{radius}</radius><length>{length}</length></cylinder></geometry>'
    return (f'<?xml version="1.0"?><sdf version="1.9"><model name="tubo"><static>true</static>'
            f'<link name="tubo_link"><pose>{pose}</pose>'
            f'<collision name="tubo_collision">{geometry}</collision>'
            f'<visual name="tubo_visual">{geometry}<material><ambient>0.8 0.35 0.1 1</ambient>'
            f'<diffuse>0.9 0.45 0.15 1</diffuse></material></visual></link></model></sdf>')


def _launch_setup(context):
    robot_share = Path(get_package_share_directory('eltronico'))
    common_share = Path(get_package_share_directory('eltronico_sim'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    world = common_share / 'worlds' / 'escaleras_obstaculos.world.sdf'
    arg = lambda name: LaunchConfiguration(name).perform(context)

    standing = arg('marcha') == 'pie'
    # De pie arranca con todo a cero (retráctil extendida); en rueda, ya recogido y caído de morro.
    drag_start = not standing and arg('pose_arrastre').lower() in ('true', '1')
    default_yaml = {'pie': 'esquivar_pie.yaml', 'arrastre': 'esquivar_arrastre.yaml',
                    'modo7': 'esquivar_modo7.yaml'}.get(arg('marcha'), 'esquivar.yaml')
    params_file = arg('params_file') or str(common_share / 'config' / default_yaml)
    andar = arg('marcha') == 'andar'
    if not andar and not Path(params_file).is_file():
        # Sin esto el nodo arrancaba con los valores internos (marcha 'wheel') sin avisar.
        raise RuntimeError(f'No existe params_file: {params_file}')
    # Rueda y arrastre: aparece tumbado y ya en la pose de caminar de su YAML (sin colocación inicial).
    lying_walk = drag_start and arg('marcha') in ('rueda', 'arrastre', 'andar')
    # De pie para el escalón: todo a 0 (retráctil extendida) y sobre el suelo, como el cero del robot.
    up = arg('de_pie').lower() in ('true', '1')
    if up:
        start_pose, lying_walk = {}, False
    elif andar:
        start_pose = andar_pose(arg('modo_andar'), float(arg('cadera_andar')))
    else:
        start_pose = MODE7_START if arg('marcha') == 'modo7' else (
            walk_pose(params_file) if lying_walk else (DRAG_START if drag_start else None))
    description_xml = build_urdf((robot_share / 'urdf' / 'eltronico.urdf').read_text(encoding='utf-8'),
                                 robot_share / 'config' / 'controllers.yaml',
                                 start_pose,
                                 US_REAR if arg('ultrasonido_detras').lower() in ('true', '1') else US_FRONT)
    if arg('ensayo_par').lower() == 'true':
        original = 'effort="0.18" velocity="0.8"'
        if description_xml.count(original) != 1:
            raise RuntimeError('No se pudo identificar el límite de la retráctil')
        description_xml = description_xml.replace(original, 'effort="3.5" velocity="0.8"')
        print('ENSAYO: retráctil simulada de 3,5 N·m')
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', suffix='.urdf',
                                     prefix='eltronico_obst_', delete=False) as tmp_file:
        tmp_file.write(description_xml)
        urdf_path = Path(tmp_file.name)
    atexit.register(lambda: urdf_path.unlink(missing_ok=True))

    resources = [str(robot_share.parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    headless = arg('headless').lower() in ('true', '1')
    gz_args = f"{'-s --headless-rendering ' if headless else ''}-r -v 3 {world}"
    lying = arg('tubo_tumbado').lower() in ('true', '1')
    spawn = MODE7_SPAWN if arg('marcha') == 'modo7' else (CRAWL_SPAWN if lying_walk else ('0', '0', '0'))

    # De pie sin robot_x: la retráctil a 8 cm del escalón (frente en x=1,6 m; pie en robot_x+0,09).
    robot_x = 1.43 if up and arg('robot_x') in ('', '0.0') else float(arg('robot_x'))
    spawner_args = ['--controller-manager', '/controller_manager',
                    '--controller-manager-timeout', '60', '--switch-timeout', '20']
    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(description_xml, value_type=str),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', WORLD_NAME, '-file', str(urdf_path), '-name', 'eltronico',
                        '-x', str(float(spawn[0]) + robot_x), '-y', '0',
                        '-z', spawn[1], '-P', spawn[2]]),
        Node(package='ros_gz_sim', executable='create', output='screen', name='spawn_tubo',
             arguments=['-world', WORLD_NAME, '-string', tube_sdf(lying), '-name', 'tubo',
                        '-x', arg('tubo_x'), '-y', arg('tubo_y'), '-z', '0', '-Y', arg('tubo_yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/eltronico/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/eltronico/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/eltronico/ultrasonido@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/eltronico/caster_left/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/eltronico/caster_right/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts']),
        TimerAction(period=6.0, actions=[Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster'] + spawner_args)]),
        TimerAction(period=8.0, actions=[Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['forward_position_controller'] + spawner_args)]),
    ]
    if andar and arg('esquivar').lower() in ('true', '1'):
        params = {'use_sim_time': True, 'log_file': arg('registro'), 'modo': arg('modo_andar'),
                  'velocidad': float(arg('velocidad')), 'lado': arg('lado'),
                  'vueltas_rodeo': int(arg('vueltas_rodeo')), 'angulo_giro': float(arg('angulo_giro'))}
        actions.append(TimerAction(period=11.0, actions=[Node(
            package='eltronico_sim', executable='andar_sim', name='eltronico_andar',
            output='screen', parameters=[params])]))
    elif arg('esquivar').lower() in ('true', '1'):
        params = {'use_sim_time': True, 'log_file': arg('registro')}
        actions.append(TimerAction(period=11.0, actions=[Node(
            package='eltronico_sim', executable='esquivar', name='eltronico_esquivar',
            output='screen', parameters=[params_file, params])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ensayo_par', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false', description='true: sólo física, sin ventana'),
        DeclareLaunchArgument('esquivar', default_value='true',
                              description='false: sólo el mundo, sin el nodo que mueve el robot'),
        DeclareLaunchArgument('tubo_x', default_value='0.6', description='Centro del tubo (m)'),
        DeclareLaunchArgument('tubo_y', default_value='0.0', description='Centro del tubo (m)'),
        DeclareLaunchArgument('tubo_yaw', default_value='0.0', description='Giro del tubo (rad)'),
        DeclareLaunchArgument('tubo_tumbado', default_value='false',
                              description='true: tumbado y cruzado (11 cm de alto); false: de pie (25 cm)'),
        DeclareLaunchArgument('marcha', default_value='rueda',
                              description='arrastre: recogido, pasos cortos sin vueltas (esquivar_arrastre.yaml); '
                                          'pie: de pie (esquivar_pie.yaml); rueda: rodillas dando vueltas; '
                                          'modo7: ADVANCE del modo 7 de la Pi (esquivar_modo7.yaml); '
                                          'andar: pestaña ANDAR del robot real (rueda.py), ver modo_andar'),
        DeclareLaunchArgument('modo_andar', default_value='pasos_adelante',
                              description='marcha:=andar: adelante, atras, cadera180, pasos_adelante, '
                                          'pasos_atras, esquivar'),
        DeclareLaunchArgument('cadera_andar', default_value='180.0',
                              description='marcha:=andar, modos paso a paso: caderas al empezar (°)'),
        DeclareLaunchArgument('velocidad', default_value='2.0',
                              description='marcha:=andar, modos rueda: rodillas en rad/s (0,5-4)'),
        DeclareLaunchArgument('lado', default_value='izquierda',
                              description='marcha:=andar modo esquivar: izquierda, derecha o auto'),
        DeclareLaunchArgument('vueltas_rodeo', default_value='40',
                              description='marcha:=andar modo esquivar: vueltas avanzando de lado'),
        DeclareLaunchArgument('angulo_giro', default_value='90.0',
                              description='marcha:=andar modo esquivar: giro para rodear (°)'),
        DeclareLaunchArgument('robot_x', default_value='0.0', description='Posición inicial del robot (m)'),
        DeclareLaunchArgument('de_pie', default_value='false',
                              description='true: aparece de pie con todo a 0, por defecto a 8 cm del escalón (x=1,43 m)'),
        DeclareLaunchArgument('pose_arrastre', default_value='true',
                              description='true: arranca con retráctil recogida, caderas 120° y rodillas desfasadas'),
        DeclareLaunchArgument('ultrasonido_detras', default_value='false',
                              description='true: ultrasonido en la placa trasera (marcha hacia atrás)'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='YAML del nodo de esquivar (por defecto config/esquivar.yaml)'),
        DeclareLaunchArgument('registro', default_value='',
                              description='Archivo JSONL con estado, rumbo, ultrasonido y odometría'),
        OpaqueFunction(function=_launch_setup),
    ])
