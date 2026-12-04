"""Launch the C++ BehaviorTree.CPP mission runner for E1 (single_table) or E2/E3 (four_tables)."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    trsa_lab3_dir = Path(get_package_share_directory('trsa_lab3'))
    get = lambda k: LaunchConfiguration(k).perform(context)

    mission_mode = get('mission').strip().lower()
    bt_xml_override = get('bt_xml').strip()
    if bt_xml_override:
        bt_xml = bt_xml_override
    elif mission_mode in ('e1', 'single', 'single_table'):
        bt_xml = str(trsa_lab3_dir / 'behavior_trees' / 'mission_single_table.xml')
    elif mission_mode in ('e2', 'e3', 'four', 'four_tables'):
        bt_xml = str(trsa_lab3_dir / 'behavior_trees' / 'mission_four_tables.xml')
    else:
        raise ValueError(f"Unknown mission '{mission_mode}'. Expected e1/single_table or e2/four_tables.")

    mission_config = get('mission_config').strip() or str(trsa_lab3_dir / 'config' / 'mission.yaml')
    subtree_xml = str(trsa_lab3_dir / 'behavior_trees' / 'transfer_table_subtree.xml')
    nav_profile = get('nav_profile').strip().lower()
    nav_snapshot = str(
        trsa_lab3_dir / 'config' / (
            'nav2_config_b.yaml' if nav_profile in ('config_b', 'b', 'dwb', 'smac') else 'nav2_config_a.yaml'
        )
    )

    return [
        Node(
            package='trsa_lab3',
            executable='mission_runner',
            name='trsa_lab3_mission_runner',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'mission_config': mission_config,
                'bt_xml': bt_xml,
                'subtree_xml': subtree_xml,
                'run_dir': get('run_dir'),
                'nav_config_snapshot': nav_snapshot,
                'enable_groot2': get('enable_groot2').lower() in ('true', '1', 'yes'),
                'groot2_port': int(get('groot2_port')),
                'tick_rate_hz': float(get('tick_rate_hz')),
            }],
        )
    ]


def generate_launch_description():
    defaults = {
        'mission': 'four_tables',
        'bt_xml': '',
        'mission_config': '',
        'nav_profile': 'config_a',
        'run_dir': '',
        'enable_groot2': 'true',
        'groot2_port': '1667',
        'tick_rate_hz': '20.0',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=setup)]
    )
