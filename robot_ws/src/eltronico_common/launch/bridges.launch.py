"""Bridges del modo examen: los puentes wifi de las apps de la tablet (19/12/2026).

  - panel_eltronico.apk -> puente_telemetria.py (puerto 8766): estado del robot y botones
    andar / obstaculo / subir / siguiente / parar (manda las órdenes al servidor por /robot/set).
  - mando_eltronico.apk -> puente_mando_wifi.py (puerto 8765): mando virtual; cada botón llega al
    lector IR como si fuera el mando de verdad (/ir/simular), así que 0/1/2 + PLAY funcionan igual.

Los scripts están en ~/ros2_ws del contenedor (no son de un paquete). examen.launch.py incluye este
archivo salvo con `bridges:=false`. Escuchan en todas las interfaces (0.0.0.0) para no depender de la IP.
Para añadir más bridges: otra entrada en PUENTES (o un Node en la lista que devuelve _bridges()).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

PUENTES = (
    # (script, puerto, nombre para el log)
    ('puente_telemetria.py', '8766', 'panel de la tablet (panel_eltronico.apk)'),
    ('puente_mando_wifi.py', '8765', 'mando wifi de la tablet (mando_eltronico.apk)'),
)


def _bridges(context):
    folder = os.path.expanduser(LaunchConfiguration('carpeta_puentes').perform(context))
    actions = []
    for script, port, title in PUENTES:
        path = os.path.join(folder, script)
        if not os.path.isfile(path):
            actions.append(LogInfo(msg=f'examen: no está {path}; sin {title}.'))
            continue
        actions.append(ExecuteProcess(cmd=['python3', path, '--bind', '0.0.0.0', '--port', port],
                                      cwd=folder, name=script.replace('.py', ''), output='screen',
                                      respawn=True, respawn_delay=3.0))
        actions.append(LogInfo(msg=f'examen: {title} en el puerto {port}.'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('carpeta_puentes', default_value='~/ros2_ws',
                              description='Carpeta con puente_telemetria.py y puente_mando_wifi.py'),
        OpaqueFunction(function=_bridges),
    ])
