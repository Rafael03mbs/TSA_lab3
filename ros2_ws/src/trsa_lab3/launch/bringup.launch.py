"""Lab 3 Bringup: reuses Lab 2 simulation, saved SLAM map + AMCL, optional EKF, and selectable Lab 3 Nav2 config."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    trsa_lab2_dir = Path(get_package_share_directory('trsa_lab2'))
    trsa_lab3_dir = Path(get_package_share_directory('trsa_lab3'))

    get = lambda k: LaunchConfiguration(k).perform(context)
    nav_profile = get('nav_profile').strip().lower()
    nav_params_override = get('nav_params_file').strip()
    map_path = get('map').strip()

    if not map_path:
        trsa_root = os.environ.get('TRSA_ROOT', str(Path.home() / 'TSA_Lab3'))
        map_path = str(Path(trsa_root) / 'data' / 'maps' / 'warehouse_map.yaml')

    if nav_params_override:
        nav_params = nav_params_override
    elif nav_profile in ('config_a', 'a', 'rpp', 'baseline'):
        nav_params = str(trsa_lab3_dir / 'config' / 'nav2_config_a.yaml')
    elif nav_profile in ('config_b', 'b', 'dwb', 'smac'):
        nav_params = str(trsa_lab3_dir / 'config' / 'nav2_config_b.yaml')
    else:
        raise ValueError(f"Unknown nav_profile '{nav_profile}'. Expected config_a or config_b.")

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(trsa_lab2_dir / 'launch' / 'bringup.launch.py')),
            launch_arguments={
                'mode': 'localization',
                'map': map_path,
                'use_ekf': get('use_ekf'),
                'odometry_source': get('odometry_source'),
                'navigation': 'true',
                'gui': get('gui'),
                'rviz': get('rviz'),
                'sensor_profile': get('sensor_profile'),
                'world': '1',
                'use_sim_time': 'true',
                'nav_params_file': nav_params,
            }.items(),
        )
    ]


def generate_launch_description():
    defaults = {
        'nav_profile': 'config_a',
        'nav_params_file': '',
        'map': '',
        'use_ekf': 'true',
        'odometry_source': 'ekf',
        'gui': 'true',
        'rviz': 'true',
        'sensor_profile': 'nominal',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
