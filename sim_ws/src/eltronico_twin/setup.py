from setuptools import setup

package_name = 'eltronico_twin'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'LEEME.md']),
        ('share/' + package_name + '/config', ['config/referencia.json', 'config/gemelo.rviz']),
        ('share/' + package_name + '/launch', ['launch/ver_gemelo.launch.py']),
    ],
    install_requires=['setuptools', 'numpy'],
    entry_points={'console_scripts': ['gemelo = eltronico_twin.cli:main',
                                      'verificar_cubo = eltronico_twin.cubo:main',
                                      'simular_subida = eltronico_twin.subida:main',
                                      'imitar_bag = eltronico_twin.imitacion:main']},
)
