"""Modo del gemelo, compartido por el panel, el gemelo y el mando (topic /gemelo/modo).
gemelo: Gazebo copia el robot real y los deslizadores mandan al robot real (si está armado).
simulacion: Gazebo copia los deslizadores y el robot real no recibe nada."""
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

MODE_TOPIC = '/gemelo/modo'
TWIN = 'gemelo'
SIMULATION = 'simulacion'
MODES = (TWIN, SIMULATION)

# Transient local: quien se conecte tarde recibe el último modo publicado.
MODE_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


def parse_mode(text):
    """Modo válido o None."""
    text = (text or '').strip().lower()
    return text if text in MODES else None
