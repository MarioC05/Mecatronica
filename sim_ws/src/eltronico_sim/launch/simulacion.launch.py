"""Simulación inicial: robot tumbado en la pose de andar, tubo y escalón, y el nodo de modos.
El modo se cambia en marcha con /ir/evento (mando IR real o teclas del panel_andar).
Los argumentos de escaleras_obstaculos.launch.py (robot_x, tubo_x, headless...) también valen aquí."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('eltronico_sim'))
    arg = LaunchConfiguration
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'escaleras_obstaculos.launch.py')),
        launch_arguments={'marcha': 'andar', 'modo_andar': 'pasos_adelante', 'esquivar': 'false',
                          'de_pie': arg('de_pie')}.items())
    modes = Node(package='eltronico_sim', executable='modos_sim', name='eltronico_modos', output='screen',
                 parameters=[{'use_sim_time': True, 'log_file': ParameterValue(arg('registro'), value_type=str),
                              'velocidad': arg('velocidad'), 'lado': arg('lado'),
                              'vueltas_rodeo': arg('vueltas_rodeo'), 'angulo_giro': arg('angulo_giro'),
                              'velocidad_subida': arg('velocidad_subida'), 'subida': arg('subida'),
                              'solo_aproximacion': arg('solo_aproximacion'),
                              'escalon_cm': arg('escalon_cm'),
                              'distancia_obstaculo': arg('distancia_obstaculo'),
                              'retroceder_hasta': arg('retroceder_hasta'),
                              'max_vueltas_atras': arg('max_vueltas_atras'),
                              'vueltas_rodeo_extra': arg('vueltas_rodeo_extra'),
                              'rodillas_atras': arg('rodillas_atras'), 'de_pie': arg('de_pie')}])
    cube = Node(package='eltronico_sim', executable='cubo_sim', name='eltronico_cubo', output='screen',
                parameters=[{'use_sim_time': True, 'paso_deg': arg('cubo_paso_deg'),
                             'registro': ParameterValue(arg('registro_cubo'), value_type=str)}])
    return LaunchDescription([
        DeclareLaunchArgument('velocidad_subida', default_value='40.0',
                              description='SUBIDA: velocidad máx. por articulación (°/s)'),
        DeclareLaunchArgument('velocidad', default_value='2.0'),
        DeclareLaunchArgument('solo_aproximacion', default_value='false'),
        DeclareLaunchArgument('escalon_cm', default_value='27.5',
                              description='ESCALON (7): se acerca hasta que el ultrasonido marque esto (cm); '
                                          'en Gazebo ve el 2.º escalón: 27,5 = retráctil tocando el 1.º'),
        DeclareLaunchArgument('subida', default_value='subida_escalon.json',
                              description='SUBIDA: checkpoints (data/ o ruta absoluta)'),
        DeclareLaunchArgument('de_pie', default_value='false',
                              description='true: de pie con todo a 0, a 8 cm del escalón (x=1,43 m si no se da robot_x)'),
        DeclareLaunchArgument('lado', default_value='izquierda', description='ESQUIVAR: izquierda, derecha, auto'),
        DeclareLaunchArgument('vueltas_rodeo', default_value='60', description='vueltas de lado, ya girado, al rodear'),
        DeclareLaunchArgument('angulo_giro', default_value='75.0', description='ESQUIVAR: cuánto gira (°) antes de rodear'),
        DeclareLaunchArgument('distancia_obstaculo', default_value='25.0',
                              description='ESQUIVAR: más cerca que esto (cm) al acercarse es obstáculo'),
        DeclareLaunchArgument('retroceder_hasta', default_value='20.0',
                              description='ESQUIVAR: si está más cerca (cm), retrocede hasta aquí antes de girar'),
        DeclareLaunchArgument('max_vueltas_atras', default_value='15', description='tope de vueltas atrás'),
        DeclareLaunchArgument('vueltas_rodeo_extra', default_value='15',
                              description='si al enderezar vuelve a ver el tubo, rodea estas vueltas más'),
        DeclareLaunchArgument('rodillas_atras', default_value='[2, 3]',
                              description='rodillas que pueden ir atrás; [3] = como el robot real (PCA2 no)'),
        DeclareLaunchArgument('registro', default_value='', description='archivo JSONL del estado'),
        DeclareLaunchArgument('registro_cubo', default_value='',
                              description='archivo JSONL de posturas y cajas (re-verificable con verificar_cubo)'),
        DeclareLaunchArgument('cubo_paso_deg', default_value='2.0',
                              description='evalúa el cubo cada vez que una articulación se mueve esto'),
        world,
        TimerAction(period=9.0, actions=[cube]),
        TimerAction(period=11.0, actions=[modes]),
    ])
