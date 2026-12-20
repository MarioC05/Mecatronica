from glob import glob

from setuptools import find_packages, setup

paquete = 'eltronico_common'

setup(
    name=paquete,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + paquete]),
        ('share/' + paquete, ['package.xml', 'LEEME.md']),
        ('share/' + paquete + '/launch', glob('launch/*.launch.py')),
        ('share/' + paquete + '/config', glob('config/*.yaml')),
        ('share/' + paquete + '/arranque', glob('config/arranque/*')),
    ],
    package_data={'eltronico_common': ['data/walk_cycle.json', 'data/walk_paired.json', 'data/walk_advance.json', 'data/imitacion.json', 'data/imitacion2.json', 'data/subida_escalon.json']},
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    description='Servidor de dispositivos y TUI remota de Eltronico para ROS 2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'servidor = eltronico_common.nodos:servidor',
            'tui = eltronico_common.nodos:tui',
            'posicion = eltronico_common.nodo_posicion:main',
            'examen = eltronico_common.examen:main',
        ],
    },
)
