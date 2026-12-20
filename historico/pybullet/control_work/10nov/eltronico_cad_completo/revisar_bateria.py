#!/usr/bin/env python3
"""Aísla batería, Raspberry, soporte y tapa sin alterar el URDF original.

Ejemplo (poner este script junto al URDF y sus mallas):
    python3 inspeccionar_lipo_pi.py --modo aislado
    python3 inspeccionar_lipo_pi.py --modo tapa
    python3 inspeccionar_lipo_pi.py --modo chasis
    python3 inspeccionar_lipo_pi.py --modo proxy
    python3 inspeccionar_lipo_pi.py --modo todo

También puede indicarse la ruta explícita al URDF con --urdf.
"""

import argparse
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET

LIPO = 'bateria_lipo_1100'
PI = 'V50_RaspberryPi4B_STEP_V23'
SOPORTE = 'soporte_pi_bateria'
TAPA = 'PiCaseLid'
CHASIS = 'chasis_r3'

COLORES = {
    LIPO: '0.92 0.24 0.18 1',
    PI: '0.13 0.70 0.30 1',
    SOPORTE: '0.70 0.70 0.73 1',
    TAPA: '0.28 0.48 0.94 0.65',
    CHASIS: '0.74 0.74 0.80 0.30',
}


def crear_urdf_inspeccion(origen, destino, modo):
    """Genera un URDF temporal con las piezas elegidas y colisión de la Pi en modo todo."""
    tree = ET.parse(origen)
    robot = tree.getroot()
    if modo == 'solo_pi':
        mostradas = {PI}
    elif modo == 'solo_lipo':
        mostradas = {LIPO}
    elif modo == 'solo_soporte':
        mostradas = {SOPORTE}
    else:
        mostradas = {LIPO, PI, SOPORTE}
    if modo in ('tapa', 'chasis', 'todo'):
        mostradas.add(TAPA)
    if modo == 'chasis':
        mostradas.add(CHASIS)

    encontradas = set()
    for link in robot.findall('link'):
        # En modo «todo» mantenemos únicamente la colisión real de la Raspberry.
        # En los demás modos se eliminan todas las colisiones.
        for colision in list(link.findall('collision')):
            conserva_proxy = (
                modo == 'todo'
                and link.get('name') == 'pi_collision_guard'
                and colision.get('name') == 'raspberry_pi4_collision_proxy'
            )
            if not conserva_proxy:
                link.remove(colision)

        for visual in list(link.findall('visual')):
            nombre = visual.get('name')
            if nombre not in mostradas:
                link.remove(visual)
                continue
            encontradas.add(nombre)
            material = visual.find('material')
            if material is None:
                material = ET.SubElement(visual, 'material', name=nombre + '_inspeccion')
            color = material.find('color')
            if color is None:
                color = ET.SubElement(material, 'color')
            color.set('rgba', COLORES[nombre])

        if modo in ('proxy', 'todo') and link.get('name') == 'pi_collision_guard':
            # Visualiza expresamente el volumen que el URDF original reserva a la Pi.
            # Solo con fines diagnósticos, NO modifica el modelo real.
            visual = ET.SubElement(link, 'visual', name='CAJA_COLISION_PI')
            ET.SubElement(visual, 'origin', xyz='0 0 0', rpy='0 0 0')
            geo = ET.SubElement(visual, 'geometry')
            ET.SubElement(geo, 'box', size='0.088 0.057 0.018')
            mat = ET.SubElement(visual, 'material', name='caja_proxy_inspeccion')
            ET.SubElement(mat, 'color', rgba='0.95 0.65 0.15 0.35')

    if encontradas != mostradas:
        raise ValueError('Piezas que no aparecen en el URDF: ' + ', '.join(sorted(mostradas-encontradas)))
    ET.indent(tree, space='  ')
    tree.write(destino, encoding='utf-8', xml_declaration=True)
    return encontradas


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=Path(__file__).resolve().parent / 'eltronico.urdf')
    parser.add_argument('--modo', choices=('solo_pi', 'solo_lipo', 'solo_soporte', 'aislado', 'tapa', 'chasis', 'proxy', 'todo'), default='aislado')
    args = parser.parse_args()
    urdf = args.urdf.resolve()
    if not urdf.is_file():
        parser.error(f'No existe el archivo: {urdf} (pon el script en la carpeta del robot o usa --urdf)')

    # Se crea junto al original para conservar las rutas relativas de las mallas.
    with tempfile.NamedTemporaryFile(dir=urdf.parent, prefix='_inspeccion_', suffix='.urdf') as temporal:
        piezas = crear_urdf_inspeccion(urdf, Path(temporal.name), args.modo)
        import pybullet as p
        conexion = p.connect(p.GUI)
        try:
            p.setGravity(0, 0, 0)
            p.loadURDF(temporal.name, useFixedBase=True)
            p.resetDebugVisualizerCamera(
                cameraDistance=0.31,
                cameraYaw=45,
                cameraPitch=-20,
                cameraTargetPosition=(-0.0575, 0.0, 0.221),
            )
            print('Modo:', args.modo)
            print('Piezas del CAD:', ', '.join(sorted(piezas)))
            if args.modo == 'todo':
                print('Conservada la colisión REAL de la Raspberry y superpuesta una caja naranja de diagnóstico.')
            else:
                print('Colisiones eliminadas SOLO en esta prueba.')
            print('El URDF original no se modifica.')
            print('Cierra la ventana de PyBullet o pulsa Ctrl+C para terminar.')
            while p.isConnected(conexion):
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        finally:
            if p.isConnected(conexion):
                p.disconnect(conexion)


if __name__ == '__main__':
    main()
