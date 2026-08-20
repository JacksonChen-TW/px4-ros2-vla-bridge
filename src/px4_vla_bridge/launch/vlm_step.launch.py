"""Launch the VLM step controller for a physical PX4."""

from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the physical VLM controller launch description."""

    package_share = Path(
        get_package_share_directory('px4_vla_bridge')
    )
    default_config = (
        package_share
        / 'config'
        / 'vlm_step_controller.yaml'
    )

    config_file = LaunchConfiguration('config_file')
    execution_enabled = LaunchConfiguration(
        'execution_enabled'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=str(default_config),
            description=(
                'VLM step controller parameter file.'
            ),
        ),
        DeclareLaunchArgument(
            'execution_enabled',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'Enable publication of commands to the '
                'configured PX4 topic prefix.'
            ),
        ),
        Node(
            package='px4_vla_bridge',
            executable='vlm_step_controller',
            name='vlm_step_controller',
            output='screen',
            emulate_tty=True,
            parameters=[
                config_file,
                {
                    'execution_enabled': ParameterValue(
                        execution_enabled,
                        value_type=bool,
                    ),
                },
            ],
        ),
    ])
