# Copia literal de perro_in/eltronico_twin (commit 25fc91d) para el simulador: no editar aquí, recopiar.
"""Comprueba que Eltronico cabe en un cubo de 250 mm en todas las posturas registradas.

Cada postura (ángulos articulares del URDF) se guarda en un registro JSON Lines junto con
la caja que ocupa la geometría visual del CAD en el marco de la base. La cabecera lleva la
huella SHA-256 del URDF y de cada malla. Con ellas, cualquiera puede volver a calcular las
cajas desde las posturas y comprobar el resultado sin fiarse de lo escrito en el registro:

    ros2 run eltronico_twin verificar_cubo registro.jsonl --stl-peor peor/

Criterio: el tamaño de la caja alineada con los ejes de la base es <= 250 mm en X, Y y Z.
Es conservador: si cabe así, cabe en el cubo; una caja girada podría ser aún menor.
La base se toma fija; el suelo, los contactos y las holguras de montaje no entran.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .geometry import Bounds, Model, transform_points, write_stl

LADO_MM = 250.0
VERSION = 1
ARTICULACIONES = ('hip_left', 'knee_left', 'hip_right', 'knee_right', 'front_pitch')


def archivos_modelo(urdf):
    """URDF y mallas que usa la geometría visual, resueltos como en geometry.Model."""
    urdf = Path(urdf).resolve()
    files = [urdf]
    for mesh in ET.parse(urdf).getroot().iter('mesh'):
        name = mesh.attrib['filename']
        if name.startswith('package://eltronico/'):
            files.append(urdf.parent.parent / name.removeprefix('package://eltronico/'))
        else:
            files.append(urdf.parent / name)
    return sorted(set(files))


def huellas(urdf):
    base = Path(urdf).resolve().parent.parent
    out = {}
    for path in archivos_modelo(urdf):
        try:
            key = str(path.relative_to(base))
        except ValueError:
            key = str(path)
        out[key] = hashlib.sha256(path.read_bytes()).hexdigest()
    return out


def pose_rad(pose_deg):
    return {name: math.radians(value) for name, value in pose_deg.items()}


def caja_mm(model, pose_deg):
    """(mínimo, máximo, tamaño) en mm de la geometría completa en el marco de la base."""
    bounds = model.bounds(model.link_transforms(pose_rad(pose_deg)))
    low, high = bounds.low * 1000, bounds.high * 1000
    return low, high, high - low


def cabe(size_mm, lado_mm=LADO_MM):
    return bool(np.all(np.asarray(size_mm) <= lado_mm + 1e-9))


class Registro:
    """Escribe un registro reconstruible: una cabecera y una línea por postura."""

    def __init__(self, path, urdf, model=None, lado_mm=LADO_MM, origen=''):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.model = model or Model(urdf)
        self.lado = lado_mm
        self.n = 0
        self.peor = None
        self.maximo = np.zeros(3)
        self.fuera = 0
        self.file = self.path.open('w')
        self.escribir({'tipo': 'cabecera', 'version': VERSION, 'lado_mm': lado_mm, 'marco': 'base',
                       'unidades': {'pose_deg': 'grados (convenio URDF)', 'caja_mm': 'milímetros'},
                       'criterio': 'tamaño de la caja alineada con la base <= lado en X, Y y Z',
                       'urdf': str(Path(urdf).resolve()), 'sha256': huellas(urdf), 'origen': origen})

    def escribir(self, data):
        self.file.write(json.dumps(data, ensure_ascii=False) + '\n')

    def postura(self, t, pose_deg, **extra):
        pose_deg = {name: float(pose_deg.get(name, 0.0)) for name in ARTICULACIONES}
        low, high, size = caja_mm(self.model, pose_deg)
        ok = cabe(size, self.lado)
        record = {'tipo': 'postura', 'i': self.n, 't': round(float(t), 4),
                  'pose_deg': {k: round(v, 4) for k, v in pose_deg.items()},
                  'caja_mm': {'min': np.round(low, 3).tolist(), 'max': np.round(high, 3).tolist(),
                              'tam': np.round(size, 3).tolist()},
                  'cabe': ok, **extra}
        self.escribir(record)
        self.maximo = np.maximum(self.maximo, size)
        if self.peor is None or size.max() > self.peor[1]:
            self.peor = (self.n, float(size.max()))
        self.fuera += not ok
        self.n += 1
        return record

    def cerrar(self, **extra):
        resumen = {'tipo': 'resumen', 'posturas': self.n, 'tam_max_mm': np.round(self.maximo, 3).tolist(),
                   'posturas_fuera': self.fuera, 'cabe_siempre': self.n > 0 and self.fuera == 0,
                   'peor_postura': self.peor[0] if self.peor else None, **extra}
        self.escribir(resumen)
        self.file.close()
        return resumen


def leer(path):
    header, poses, summary = None, [], None
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        data = json.loads(line)
        if data['tipo'] == 'cabecera':
            header = data
        elif data['tipo'] == 'postura':
            poses.append(data)
        elif data['tipo'] == 'resumen':
            summary = data
    if header is None:
        raise ValueError('El registro no tiene cabecera.')
    return header, poses, summary


def verificar(path, urdf=None, tolerancia_mm=.01):
    """Recalcula cada caja desde la postura y la compara con la escrita y con el lado."""
    header, poses, summary = leer(path)
    urdf = Path(urdf or header['urdf'])
    actuales = huellas(urdf)
    distintas = sorted(k for k in set(actuales) | set(header['sha256'])
                       if actuales.get(k) != header['sha256'].get(k))
    model = Model(urdf)
    lado = header['lado_mm']
    maximo, peor, fuera, desacuerdo = np.zeros(3), None, [], 0.0
    for record in poses:
        low, high, size = caja_mm(model, record['pose_deg'])
        desacuerdo = max(desacuerdo, float(np.max(np.abs(size - record['caja_mm']['tam']))),
                         float(np.max(np.abs(low - record['caja_mm']['min']))))
        maximo = np.maximum(maximo, size)
        if peor is None or size.max() > peor[1]:
            peor = (record['i'], float(size.max()))
        if not cabe(size, lado):
            fuera.append(record['i'])
    return {'registro': str(path), 'posturas': len(poses), 'lado_mm': lado,
            'tam_max_mm': np.round(maximo, 3).tolist(), 'margen_min_mm': round(lado - float(maximo.max()), 3),
            'posturas_fuera': fuera, 'cabe_siempre': bool(poses) and not fuera,
            'peor_postura': peor[0] if peor else None,
            'desacuerdo_max_mm': round(desacuerdo, 4), 'reproduce_registro': desacuerdo <= tolerancia_mm,
            'modelo_igual': not distintas, 'archivos_distintos': distintas,
            'resumen_escrito': summary}


def exportar(path, indice, salida, urdf=None):
    """STL del robot en la postura `indice` y del cubo de lado colocado sobre su caja."""
    header, poses, _ = leer(path)
    record = next(r for r in poses if r['i'] == indice)
    model = Model(urdf or header['urdf'])
    transforms = model.link_transforms(pose_rad(record['pose_deg']))
    low = np.asarray(record['caja_mm']['min']) / 1000
    cube = Bounds(low, low + header['lado_mm'] / 1000)
    salida = Path(salida)
    salida.mkdir(parents=True, exist_ok=True)
    write_stl(salida / f'robot_{indice}.stl',
              (transform_points(mesh, transforms[name]) for name, mesh in model.meshes.items()))
    write_stl(salida / f'cubo_{indice}.stl', [cube.triangles()])
    (salida / f'postura_{indice}.json').write_text(json.dumps(record, indent=1, ensure_ascii=False))
    return salida


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('registro', type=Path)
    parser.add_argument('--urdf', type=Path, help='URDF con el que recalcular (por defecto el de la cabecera)')
    parser.add_argument('--stl-peor', type=Path, help='Exporta el robot y el cubo en la postura más grande')
    args = parser.parse_args()
    report = verificar(args.registro, args.urdf)
    if args.stl_peor and report['peor_postura'] is not None:
        report['stl'] = str(exportar(args.registro, report['peor_postura'], args.stl_peor, args.urdf))
    print(json.dumps(report, indent=1, ensure_ascii=False))
    return 0 if report['cabe_siempre'] and report['reproduce_registro'] and report['modelo_igual'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
