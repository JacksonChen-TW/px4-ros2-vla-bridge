from glob import glob
from setuptools import find_packages, setup

package_name = 'px4_vla_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/docs', glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='VLA Flight Control Team',
    maintainer_email='maintainer@example.com',
    description='Phase 1 PX4 Offboard bridge for the VLA validation platform.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'phase1_bridge = px4_vla_bridge.phase1_bridge:main',
            'legacy_telemetry = '
            'px4_vla_bridge.legacy_telemetry_node:main',
            'legacy_command = '
            'px4_vla_bridge.legacy_command_node:main',
            'bridge_mavlink = '
            'px4_vla_bridge.bridge_mavlink_node:main',
            'vlm_step_controller = '
            'px4_vla_bridge.vlm_step_controller:main',
            'vlm_fake_px4 = '
            'px4_vla_bridge.vlm_fake_px4_node:main',
        ],
    },
)
