#!/usr/bin/env python3
"""Verifica el URDF de Eltronico contra el inventario exacto del ensamblaje CAD."""

import argparse
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent
URDF = BASE / 'eltronico.urdf'
MANIFIESTO = BASE / 'manifiesto_cad_completo.json'
JOINTS_ESPERADOS = {
    'hip_left', 'hip_right', 'knee_left', 'knee_right', 'front_pitch',
    'motor_hip_left', 'motor_hip_right', 'motor_knee_left', 'motor_knee_right',
    'caster_left_roll', 'caster_right_roll', 'pi_collision_guard_fixed'
}


def obtener_pivotes(robot):
    """Obtiene posiciones globales de los links para la postura inicial."""
    joints = {}
    for joint in robot.findall('joint'):
        padre = joint.find('parent').get('link')
        hijo = joint.find('child').get('link')
        origen = joint.find('origin')
        traslacion = tuple(float(n) for n in origen.get('xyz').split())
        rotacion = tuple(float(n) for n in origen.get('rpy', '0 0 0').split())
        assert all(abs(r) < 1e-9 for r in rotacion), f'Joint con rotación no contemplada: {joint.get("name")}'
        joints[hijo] = padre, traslacion

    pivotes = {'base': (0.0, 0.0, 0.0)}

    def pivote(link):
        if link not in pivotes:
            padre, t = joints[link]
            p = pivote(padre)
            pivotes[link] = tuple(a+b for a, b in zip(p, t))
        return pivotes[link]

    for link in robot.findall('link'):
        pivote(link.get('name'))

    return pivotes


def comprobar_archivos():
    """Comprueba las 101 piezas del CAD, rutas, posiciones y articulaciones."""
    # Evitar líneas gigantes de XML: algunos lectores URDF fallan en ellas.
    lineas = URDF.read_text(encoding='utf-8').splitlines()
    assert max(map(len, lineas)) < 512, 'URDF con líneas XML demasiado largas'
    robot = ET.parse(URDF).getroot()
    esperado = json.loads(MANIFIESTO.read_text(encoding='utf-8'))['piezas']
    assert len(esperado) == 101

    links = {link.get('name') for link in robot.findall('link')}
    joints = robot.findall('joint')
    articulaciones = {joint.get('name') for joint in joints}
    assert len(links) == 13, len(links)
    assert articulaciones == JOINTS_ESPERADOS, articulaciones ^ JOINTS_ESPERADOS

    pivotes = obtener_pivotes(robot)
    visuales = [(link.get('name'), vis) for link in robot.findall('link') for vis in link.findall('visual')]
    nombres = [vis.get('name') for _, vis in visuales]
    nombres_cad = {obj['nombre_CAD'] for obj in esperado}
    assert len(nombres) == 101, f'Deben ser 101 visuales, hay {len(nombres)}'
    assert len(set(nombres)) == len(nombres), 'Se han duplicado piezas'
    assert set(nombres) == nombres_cad, f'Faltan: {nombres_cad - set(nombres)}; sobran: {set(nombres) - nombres_cad}'

    piezas = {obj['nombre_CAD']: obj for obj in esperado}
    for linkname, visual in visuales:
        nombre = visual.get('name')
        item = piezas[nombre]
        assert item['link'] == linkname, f'Link equivocado: {nombre}'
        origin = visual.find('origin')
        xyz = [float(x) for x in origin.get('xyz').split()]
        assert all(abs(a+b)<1e-7 for a,b in zip(xyz, pivotes[linkname])), f'Origen equivocado: {nombre}'
        mesh = visual.find('geometry/mesh')
        assert mesh is not None, f'Falta geometría: {nombre}'
        assert mesh.get('filename') == item['malla'], nombre
        assert tuple(float(x) for x in mesh.get('scale').split()) == (.001, .001, .001), nombre
        ruta = BASE / mesh.get('filename')
        assert ruta.is_file(), f'Falta STL: {ruta}'
        with ruta.open('rb') as f:
            cabecera = f.read(84)
        assert len(cabecera) == 84, f'STL incompleto: {nombre}'
        (triangulos,) = struct.unpack('<I', cabecera[80:84])
        assert triangulos > 0 and ruta.stat().st_size == 84 + triangulos * 50, f'STL incorrecto: {nombre}'

    for nombre in ('llave_cadera_izquierda', 'llave_cadera_derecha',
                   'soporte_nuevo_izquierdo', 'soporte_nuevo_derecho',
                   'soporte_pi_bateria', 'bateria_lipo_1100'):
        assert nombre in nombres_cad, f'Falta componente importante: {nombre}'

    obsoletas = {'battery_tray_v25', 'battery_strap58_0', 'battery_strap96_0',
                 'pi_boss_1', 'pi_boss_2', 'pi_boss_3', 'pi_boss_4',
                 'soporte_servo_izquierdo', 'soporte_servo_derecho'}
    assert not (obsoletas & set(nombres)), 'Quedan visuales antiguos'

    print(f'Archivos OK: {len(links)} links, {len(joints)} articulaciones y {len(esperado)} piezas CAD.')
    print('Todas las mallas corresponden al CAD; no hay referencias visuales antiguas.')
    print('PiCaseLid permanece porque también aparece en el FreeCAD.')


def probar_pybullet():
    """Comprueba la carga en PyBullet y realiza un paso de simulación."""
    try:
        import pybullet as p
    except ImportError:
        print('PyBullet no está instalado aquí: la prueba de simulación queda pendiente.')
        return False

    client = p.connect(p.DIRECT)
    try:
        robot = p.loadURDF(str(URDF), useFixedBase=False,
                           flags=p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT,
                           physicsClientId=client)
        assert robot >= 0, 'Error cargando URDF'
        assert p.getNumJoints(robot, physicsClientId=client) == 12
        p.setGravity(0, 0, 0, physicsClientId=client)
        p.stepSimulation(physicsClientId=client)
        print('PyBullet OK: robot cargado y un paso de simulación ejecutado.')
        return True
    finally:
        p.disconnect(physicsClientId=client)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--solo-archivos', action='store_true', help='Validar sin PyBullet')
    args = parser.parse_args()
    comprobar_archivos()
    if not args.solo_archivos:
        probar_pybullet()


if __name__ == '__main__':
    main()
