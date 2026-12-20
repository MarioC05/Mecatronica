from glob import glob

from setuptools import find_packages, setup

package_name = 'eltronico_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['data/*.json']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LEEME.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    description='Sólo simulación de Eltronico (Gazebo): andar, esquivar y panel',
    license='MIT',
    entry_points={
        'console_scripts': [
            'esquivar = eltronico_sim.nodo_esquivar:main',
            'andar_sim = eltronico_sim.nodo_andar:main',
            'panel_andar = eltronico_sim.panel_andar:main',
            'modos_sim = eltronico_sim.nodo_modos:main',
            'cubo_sim = eltronico_sim.nodo_cubo:main',
            'verificar_cubo = eltronico_sim.cubo:main',
        ],
    },
)
