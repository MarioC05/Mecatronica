"""Inicia Gazebo Harmonic con Eltronico y la configuracion de ros2_control.

El robot se inserta desde un archivo URDF generado temporalmente para conservar
la carga fiable que ya funciona, sin depender de la llegada de un topic.
"""

import atexit
import os
import math
import subprocess
import xml.etree.ElementTree as ET
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def read_stair_origin(world):
    """El SDF es la única fuente de la posición longitudinal de la escalera."""
    pose = ET.parse(world).find("./world/model[@name='escaleras']/pose")
    if pose is None or not pose.text:
        raise RuntimeError('No se encuentra la pose de escaleras en el SDF')
    values = [float(v) for v in pose.text.split()]
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise RuntimeError('Pose de escaleras no válida')
    if any(abs(v) > 1e-9 for v in values[1:]):
        raise RuntimeError('CLIMB supone escaleras alineadas con +X, sin giro ni traslación Y/Z')
    return values[0]


def fix_contact_references(root):
    """Comprueba los nombres efectivos de colisión después de convertir URDF a SDF."""
    changed = False
    for side in ('left', 'right'):
        link_name = f'caster_{side}'
        link = root.find(f"./model/link[@name='{link_name}']")
        if link is None:
            raise RuntimeError(f'No aparece el link {link_name} en el SDF convertido')
        collisions = link.findall('collision')
        sensor = link.find(f"sensor[@name='{link_name}_contact']")
        if len(collisions) != 1 or sensor is None:
            raise RuntimeError(f'Colisión o sensor ambiguo/ausente en {link_name}')
        name = collisions[0].get('name')
        reference = sensor.find('contact/collision')
        if not name or reference is None:
            raise RuntimeError(f'Referencia de contacto ausente en {link_name}')
        if reference.text != name:
            print(f'[CLIMB] Corrigiendo sensor {link_name}: {reference.text} -> {name}', flush=True)
            reference.text = name
            changed = True
        # Los bridges usan los topics explícitos del modelo.
        topic = sensor.find('topic')
        if topic is None:
            topic = ET.SubElement(sensor, 'topic')
        expected = f'/eltronico/{link_name}/contacts'
        if topic.text != expected:
            topic.text = expected
            changed = True
        print(f'[CLIMB] Sensor {link_name}: {name} -> {expected}', flush=True)
    return changed


def prepare_spawn_file(urdf_file, resource_path):
    # Mantener la inserción URDF original si ya tiene las referencias correctas.
    # En caso contrario insertar su SDF convertido con los nombres corregidos,
    # sin editar el URDF compartido ni sus parámetros físicos.
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=resource_path)
    result = subprocess.run(['gz', 'sdf', '-p', str(urdf_file)], env=env,
                            capture_output=True, text=True, timeout=30, check=True)
    root = ET.fromstring(result.stdout)
    if not fix_contact_references(root):
        return urdf_file
    with tempfile.NamedTemporaryFile(mode='wb', suffix='.sdf',
                                     prefix='eltronico_climb_', delete=False) as f:
        ET.ElementTree(root).write(f, encoding='utf-8', xml_declaration=True)
        sdf_file = Path(f.name)
    atexit.register(lambda: sdf_file.unlink(missing_ok=True))
    return sdf_file


def add_front_ballast(description, mass):
    """Add a rigid steel-like ballast to base using the parallel-axis theorem."""
    if not math.isfinite(mass) or mass < 0:
        raise ValueError('ELTRONICO_FRONT_BALLAST_KG debe ser finito y >= 0')
    if mass == 0:
        return description
    root = ET.fromstring(description)
    inertial = root.find("./link[@name='base']/inertial")
    origin = inertial.find('origin')
    mass_node = inertial.find('mass')
    inertia = inertial.find('inertia')
    m0 = float(mass_node.get('value'))
    c0 = [float(v) for v in origin.get('xyz').split()]
    # Centro del contrapeso dentro de la parte delantera del chasis.
    c1 = [0.105, 0.0, 0.216]
    dims = [0.02, 0.05, 0.025]
    total = m0 + mass
    center = [(m0*a + mass*b)/total for a, b in zip(c0, c1)]
    for i, j, key in [(0,0,'ixx'), (1,1,'iyy'), (2,2,'izz'),
                      (0,1,'ixy'), (0,2,'ixz'), (1,2,'iyz')]:
        value = float(inertia.get(key))
        if i == j:
            value += mass * sum(dims[k]**2 for k in range(3) if k != i)/12
        for m, c in ((m0, c0), (mass, c1)):
            d = [a-b for a,b in zip(c,center)]
            value += m * ((sum(v*v for v in d) if i == j else 0) - d[i]*d[j])
        inertia.set(key, format(value, '.12g'))
    mass_node.set('value', format(total, '.12g'))
    origin.set('xyz', ' '.join(format(v, '.12g') for v in center))
    print(f'[CLIMB] Contrapeso delantero: {mass:.3f} kg; masa base: {total:.3f} kg; CoM x: {center[0]:.4f} m', flush=True)
    return ET.tostring(root, encoding='unicode')


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('eltronico'))
    climb_share = Path(get_package_share_directory('eltronico_climb'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    world = climb_share / 'worlds' / 'climb.world.sdf'
    stair_origin_x = read_stair_origin(world)
    # Modelo común con bola rodante. El modelo original del giro derecho
    # sigue disponible para reproducir su configuración física exacta.
    bola_fija = os.environ.get('ELTRONICO_BOLA_FIJA', '0').lower() in ('1', 'true', 'yes')
    urdf = pkg_share / 'urdf' / ('eltronico_bola_fija.urdf' if bola_fija else 'eltronico.urdf')
    controllers = pkg_share / 'config' / 'controllers.yaml'

    # Gazebo necesita una ruta absoluta al YAML. No se modifica el URDF original.
    marcador = '$(find eltronico)/config/controllers.yaml'
    contenido = urdf.read_text(encoding='utf-8')
    if contenido.count(marcador) != 1:
        raise RuntimeError('No se ha encontrado una unica referencia al YAML en el URDF')
    if not controllers.is_file():
        raise FileNotFoundError(f'No existe la configuracion de control: {controllers}')
    descripcion_xml = contenido.replace(marcador, str(controllers))
    ballast_mass = float(os.environ.get('ELTRONICO_FRONT_BALLAST_KG', '0.20'))
    descripcion_xml = add_front_ballast(descripcion_xml, ballast_mass)

    # Se mantiene la insercion con -file, que ya funciona en este proyecto.
    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', suffix='.urdf',
        prefix='eltronico_gz_', delete=False
    ) as temporal:
        temporal.write(descripcion_xml)
        urdf_gazebo = Path(temporal.name)
    atexit.register(lambda: urdf_gazebo.unlink(missing_ok=True))

    resources = [str(pkg_share.parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])

    spawn_file = prepare_spawn_file(urdf_gazebo, os.pathsep.join(resources))

    # Permite aislar la simulacion fisica de la interfaz grafica de Gazebo.
    # Uso: ELTRONICO_HEADLESS=1 ros2 launch eltronico_climb climb.launch.py
    solo_servidor = os.environ.get('ELTRONICO_HEADLESS', '0').lower() in ('1', 'true', 'yes')
    gz_args = f"{'-s ' if solo_servidor else ''}-r -v 3 {world}"

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={
            # Se inicia en Play; ros2_control necesita que avance la física.
            'gz_args': gz_args,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    description = ParameterValue(descripcion_xml, value_type=str)
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_eltronico',
        output='screen',
        arguments=[
            '-world', 'eltronico_world',
            '-file', str(spawn_file),
            '-name', 'eltronico',
            '-x', '0', '-y', '0', '-z', '0',
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='eltronico_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/eltronico/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/eltronico/caster_left/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/eltronico/caster_right/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        ],
    )

    joint_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60', '--switch-timeout', '20'],
        output='screen',
    )
    position_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['forward_position_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60', '--switch-timeout', '20'],
        output='screen',
    )
    controller_node = Node(
        package='eltronico_climb', executable='climb_node', name='eltronico_climb', output='screen',
        parameters=[str(climb_share / 'config' / 'climb.yaml'), {'use_sim_time': True, 'stair_origin_x': stair_origin_x}],
    )

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resources)),
        gazebo,
        state_publisher,
        spawn,
        bridge,
        controller_node,
        # Diferir los spawners hasta que Gazebo haya insertado el robot.
        TimerAction(period=6.0, actions=[joint_spawner]),
        TimerAction(period=8.0, actions=[position_spawner]),
    ])
