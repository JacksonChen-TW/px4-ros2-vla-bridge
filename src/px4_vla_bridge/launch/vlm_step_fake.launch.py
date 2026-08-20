"""Launch the VLM controller with the test-only fake PX4."""

from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Build the isolated Fake PX4 launch description."""

    package_share = Path(
        get_package_share_directory('px4_vla_bridge')
    )
    default_config = (
        package_share
        / 'config'
        / 'vlm_step_fake_px4.yaml'
    )

    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=str(default_config),
            description=(
                'Fake PX4 and VLM controller parameter file.'
            ),
        ),
        Node(
            package='px4_vla_bridge',
            executable='vlm_fake_px4',
            name='vlm_fake_px4',
            output='screen',
            emulate_tty=True,
            parameters=[config_file],
        ),
        Node(
            package='px4_vla_bridge',
            executable='vlm_step_controller',
            name='vlm_step_controller',
            output='screen',
            emulate_tty=True,
            parameters=[config_file],
        ),
    ])
