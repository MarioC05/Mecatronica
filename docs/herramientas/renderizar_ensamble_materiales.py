"""Renders del ensamble de Eltronico coloreados por material (ABS / PETG / comprado).

Uso (Python de FreeCAD; el snap no ve /tmp, se pasa el código en línea):
    freecad.cmd -c "$(cat docs/herramientas/renderizar_ensamble_materiales.py)"
Lee cad/ensamble/eltronico_patas.FCStd sin modificarlo y escribe en docs/figuras:
    eltronico-general.png, eltronico-lateral.png, eltronico-despiece.png,
    abs_cadera_engranaje.png

Materiales (confirmados por el equipo el 20/12/2026):
  ABS  : engranaje grande de la cadera, unido a la pierna (V50_HipServo*OutputLink),
         ejes y casquillos de las patas.
  PETG : todo lo demás impreso, incluidos el piñón del motor de cadera, el engranaje
         y el piñón de rodilla y los engranajes del apoyo delantero.
"""
import os, re
from pathlib import Path
import FreeCAD
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch

ENTREGA = Path(os.environ.get('ELTRONICO_ENTREGA',
               '/home/claudia-elez/Desktop/robot_mecatronica/Mecatronica_loca/entrega'))
FCSTD = ENTREGA / 'cad/ensamble/eltronico_patas.FCStd'
OUT = Path(os.environ.get('ELTRONICO_FIGURAS', str(ENTREGA / 'docs/figuras')))

COLOR = {'ABS': np.array([199, 119, 72]) / 255,
         'PETG': np.array([69, 151, 160]) / 255,
         'COMPRADO': np.array([150, 150, 150]) / 255}
LEYENDA = {'ABS': 'ABS', 'PETG': 'PETG', 'COMPRADO': 'Componente comprado'}

ABS = re.compile(r'^(V50_HipServo(Left|Right)OutputLink|(derecha|izquierda)_(eje|casquillo_interior|casquillo_exterior))$')
COMPRADO = re.compile(r'^(Hip(Left|Right)(Case|MountEars|Boss|Spline25T|CableExit)|(derecha|izquierda)_Knee.*'
                      r'|V50_(RaspberryPi|PiCamera|AdafruitPCA9685|PCA9685ServoPlug|MPU6050Board|Speaker1890|Pololu951)\w*'
                      r'|V50_FrontMicro(Case|Lid|Ear|Boss|Spline|HornHub|HornArm)\w*'
                      r'|Tornillo\w*|bateria\w*|bola_\d+|\w*tuerca\w*)$')


def material(nombre):
    if ABS.match(nombre):
        return 'ABS'
    if COMPRADO.match(nombre):
        return 'COMPRADO'
    return 'PETG'


def malla(shape, desplazamiento=(0, 0, 0), desviacion=0.25):
    verts, faces = shape.tessellate(desviacion)
    if not faces:
        return np.zeros((0, 3, 3))
    v = np.array([[p.x, p.y, p.z] for p in verts]) + np.array(desplazamiento)
    return v[np.asarray(faces)]


def subdividir(tri, lmax=6.0):
    """Parte en 4 los triángulos con aristas > lmax (mm) para que el orden por profundidad sea fiable."""
    salida = []
    for _ in range(8):
        if not len(tri):
            break
        largo = np.max(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2), axis=1)
        ok = largo <= lmax
        salida.append(tri[ok]); g = tri[~ok]
        if not len(g):
            tri = g; break
        a, b, c = g[:, 0], g[:, 1], g[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        tri = np.concatenate([np.stack(t, 1) for t in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
    salida.append(tri)
    return np.concatenate(salida)


def vista(direccion, arriba=(0, 0, 1)):
    d = np.array(direccion, float); d /= np.linalg.norm(d)          # hacia la cámara
    r = np.cross(arriba, d); r /= np.linalg.norm(r)
    u = np.cross(d, r)
    return d, r, u


def recortar_blanco(ruta, margen=12):
    """Quita el margen blanco sobrante (las figuras del LaTeX ya no necesitan trim)."""
    from PIL import Image
    img = Image.open(ruta).convert('RGB')
    m = np.asarray(img).min(axis=2) < 250
    ys, xs = np.nonzero(m)
    caja = (max(xs.min() - margen, 0), max(ys.min() - margen, 0),
            min(xs.max() + margen + 1, img.width), min(ys.max() + margen + 1, img.height))
    img.crop(caja).save(ruta)


def render(piezas, direccion, salida, tam=(11, 7.6), dpi=100, leyenda=True, borde=False, recorte=1.08):
    d, r, u = vista(direccion)
    luz = 0.55 * d + 0.35 * np.array([0, 0, 1.0]) + 0.25 * r
    luz /= np.linalg.norm(luz)
    tris, cols, usados = [], [], set()
    for tri, mat in piezas:
        if not len(tri):
            continue
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        l = np.linalg.norm(n, axis=1); ok = l > 1e-12
        tri, n = tri[ok], n[ok] / l[ok, None]
        delante = n @ d > -1e-3
        tri = subdividir(tri[delante])
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
        sombra = 0.42 + 0.58 * np.clip(n @ luz, 0, 1)
        tris.append(tri); cols.append(COLOR[mat][None, :] * sombra[:, None]); usados.add(mat)
    tri = np.concatenate(tris); col = np.concatenate(cols)
    orden = np.argsort(np.mean(tri @ d, axis=1))
    tri, col = tri[orden], col[orden]
    p2 = np.stack((tri @ r, tri @ u), axis=-1)
    fig, ax = plt.subplots(figsize=tam, dpi=dpi)
    ax.add_collection(PolyCollection(p2, facecolors=col, edgecolors=(col * 0.55 if borde else col),
                                     linewidths=(0.35 if borde else 0.15), antialiaseds=False))
    lo = p2.reshape(-1, 2).min(0); hi = p2.reshape(-1, 2).max(0); mid = (lo + hi) / 2
    aspect = tam[0] / tam[1]
    span = max(hi[0] - lo[0], (hi[1] - lo[1]) * aspect) * recorte
    ax.set_xlim(mid[0] - span / 2, mid[0] + span / 2)
    ax.set_ylim(mid[1] - span / aspect / 2, mid[1] + span / aspect / 2)
    ax.set_aspect('equal'); ax.axis('off'); fig.subplots_adjust(0, 0, 1, 1)
    if leyenda:
        orden_l = [m for m in ('ABS', 'PETG', 'COMPRADO') if m in usados]
        ax.legend(handles=[Patch(facecolor=COLOR[m], edgecolor='0.3', label=LEYENDA[m]) for m in orden_l],
                  loc='upper center', bbox_to_anchor=(0.5, 0.0), ncol=len(orden_l), frameon=False,
                  fontsize=17, handlelength=1.6, columnspacing=1.8)
    fig.savefig(OUT / salida, facecolor='white', bbox_inches='tight', pad_inches=0.1)
    plt.close(fig)
    recortar_blanco(OUT / salida)
    print('escrito', OUT / salida, len(tri), 'triangulos', flush=True)


doc = FreeCAD.openDocument(str(FCSTD))
objetos = [o for o in doc.Objects if o.TypeId == 'Part::Feature' and not o.Shape.isNull() and o.Shape.Volume > 1e-6]
mats = {o.Name: material(o.Name) for o in objetos}
for m in ('ABS', 'COMPRADO'):
    print(m, sorted(n for n, v in mats.items() if v == m), flush=True)

ISO = (-1.0, 1.25, 0.95)        # delante a la derecha, pata derecha (Y+) hacia la cámara
LATERAL = (-0.35, 1.0, 0.45)

conjunto = [(malla(o.Shape), mats[o.Name]) for o in objetos]
render(conjunto, ISO, 'eltronico-general.png')
render(conjunto, LATERAL, 'eltronico-lateral.png')

# Despiece: piezas de cada pata separadas hacia fuera (Y) según su capa en la articulación.
capas = {'V50_HipMotorPinion': 1, 'V50_HipServo': 2, 'pierna_superior': 3, 'pinon_motor': 4, 'tapa_pinon': 5,
         'casquillo_interior': 4, 'casquillo_exterior': 5, 'eje': 6, 'engranaje': 7, 'arandela_engranaje': 8,
         'retencion_eje': 9, 'pierna_inferior': 8, 'pie': 8, 'suela': 8, 'tuerca_tobillo': 8, 'Knee': 3}
def capa(nombre):
    if not re.match(r'^((derecha|izquierda)_|V50_HipMotorPinion|V50_HipServo\w*OutputLink)', nombre):
        return 0
    for k, c in sorted(capas.items(), key=lambda kv: -len(kv[0])):
        if k in nombre:
            return c
    return 0
despiece = []
for o in objetos:
    c = capa(o.Name)
    lado = np.sign(o.Shape.BoundBox.Center.y) if c else 0
    despiece.append((malla(o.Shape, (0, lado * 22 * c, 0)), mats[o.Name]))
render(despiece, ISO, 'eltronico-despiece.png')

# Piezas sueltas de la transmisión, vistas de frente (eje de giro Y).
# (el engranaje y el piñón de rodilla se recolorean a PETG desde los renders originales:
#  recolorear_piezas_petg.py)
o = doc.getObject('V50_HipServoRightOutputLink')
render([(malla(o.Shape, desviacion=0.03), 'ABS')], (0.25, 1.0, 0.35), 'abs_cadera_engranaje.png',
       tam=(6.16, 3.85), leyenda=False, recorte=1.25)
FreeCAD.closeDocument(doc.Name)
