from glob import glob

from setuptools import find_packages, setup

package_name = 'eltronico_gemelo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LEEME.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/media', glob('media/*.jpeg')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    description='Gemelo digital de Eltronico en Gazebo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'servos_gazebo = eltronico_gemelo.servos_gazebo:main',
            'gemelo_gazebo = eltronico_gemelo.gemelo_gazebo:main',
            'calibrar_imu = eltronico_gemelo.calibrar_imu:main',
            'calibrar_desplazamiento = eltronico_gemelo.calibrar_desplazamiento:main',
            # mando_gemelo.launch.py los necesita; en el setup.py original no estaban declarados.
            'mando_gemelo = eltronico_gemelo.mando_gemelo:main',
            'panel_gemelo = eltronico_gemelo.panel_gemelo:main',
        ],
    },
)
