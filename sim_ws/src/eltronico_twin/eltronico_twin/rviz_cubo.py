"""Marcadores de RViz para ver en tiempo real si Eltronico cabe en el cubo de 250 mm.

- Cubo de LADO_MM centrado sobre la caja actual: verde si cabe, rojo si no.
- Caja actual (azul) y envolvente de todo lo recorrido (naranja).
- Texto encima: medidas actuales, máximo recorrido y margen.
Marco 'gemelo/base' (el del robot_state_publisher de ver_gemelo.launch.py).
"""
import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

from .cubo import LADO_MM

EDGES = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
         (0, 4), (1, 5), (2, 6), (3, 7))
GREEN, RED, BLUE, ORANGE = (.1, .85, .2), (.95, .1, .1), (.2, .8, 1.0), (1.0, .6, .2)


def corners(low, high):
    x0, y0, z0 = low
    x1, y1, z1 = high
    return np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                     [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])


def box(low, high, marker_id, color, stamp, width=.0015, frame='gemelo/base', ns='envolvente'):
    marker = Marker()
    marker.header.frame_id = frame
    marker.header.stamp = stamp
    marker.ns, marker.id = ns, marker_id
    marker.type = Marker.LINE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = width
    marker.color.r, marker.color.g, marker.color.b = color
    marker.color.a = 1.0
    c = corners(low, high)
    marker.points = [Point(x=float(x), y=float(y), z=float(z)) for edge in EDGES for x, y, z in c[list(edge)]]
    return marker


def cube_markers(current_low, current_high, swept_low, swept_high, stamp, lado_mm=LADO_MM,
                 frame='gemelo/base'):
    """Marcadores en metros. Devuelve (lista, cabe_ahora, cabe_siempre)."""
    low, high = np.asarray(current_low), np.asarray(current_high)
    size = (high - low) * 1000
    swept = (np.asarray(swept_high) - np.asarray(swept_low)) * 1000
    fits_now = bool(np.all(size <= lado_mm + 1e-9))
    fits_always = bool(np.all(swept <= lado_mm + 1e-9))
    centre = (low + high) / 2
    half = lado_mm / 2000
    markers = [
        box(low, high, 0, BLUE, stamp, frame=frame),
        box(swept_low, swept_high, 1, ORANGE, stamp, frame=frame),
        box(centre - half, centre + half, 2, GREEN if fits_now else RED, stamp, width=.003,
            frame=frame, ns='cubo_250mm'),
    ]
    text = Marker()
    text.header.frame_id = frame
    text.header.stamp = stamp
    text.ns, text.id = 'cubo_250mm', 3
    text.type = Marker.TEXT_VIEW_FACING
    text.action = Marker.ADD
    text.pose.orientation.w = 1.0
    text.pose.position.x, text.pose.position.y = float(centre[0]), float(centre[1])
    text.pose.position.z = float(centre[2] + half + .03)
    text.scale.z = .014
    text.color.r, text.color.g, text.color.b = GREEN if fits_now else RED
    text.color.a = 1.0
    text.text = (f"{'CABE' if fits_now else 'NO CABE'}  {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm\n"
                 f"máx. recorrido {swept[0]:.0f} x {swept[1]:.0f} x {swept[2]:.0f} mm  "
                 f"({'siempre dentro' if fits_always else 'SALIÓ del cubo'}, margen "
                 f"{lado_mm - size.max():.1f} mm)")
    markers.append(text)
    return markers, fits_now, fits_always
