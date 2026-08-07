"""Launch the PX4 VLA Phase 1 bridge."""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory('px4_vla_bridge'))
    config_file = (
        package_share / 'config' / 'phase1_physical.yaml'
    )

    return LaunchDescription([
        Node(
            package='px4_vla_bridge',
            executable='phase1_bridge',
            name='px4_vla_phase1',
            output='screen',
            parameters=[str(config_file)],
        ),
    ])
