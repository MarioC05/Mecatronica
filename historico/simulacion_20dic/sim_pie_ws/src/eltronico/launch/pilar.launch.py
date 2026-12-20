from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package_share = Path(get_package_share_directory('eltronico'))
    main_launch = package_share / 'launch' / 'eltronico_launch.py'
    pillar_world = package_share / 'worlds' / 'pilar.world.sdf'

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(main_launch)),
            launch_arguments={'world': str(pillar_world)}.items(),
        ),
    ])
