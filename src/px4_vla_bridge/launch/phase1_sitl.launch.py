"""Launch the PX4 VLA Phase 1 bridge with the SITL profile."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    package_share = Path(
        get_package_share_directory('px4_vla_bridge')
    )
    config_file = package_share / 'config' / 'phase1_sitl.yaml'

    return LaunchDescription([
        Node(
            package='px4_vla_bridge',
            executable='phase1_bridge',
            name='px4_vla_phase1',
            output='screen',
            parameters=[str(config_file)],
        ),
    ])
