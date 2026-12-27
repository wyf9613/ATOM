from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'atom_mobile_manip'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.py')),
        (f'share/{package_name}/config', glob('config/*.yaml') + glob('config/*.json')),
        (f'share/{package_name}/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ATOM Team',
    maintainer_email='atom@capstone.local',
    description='Sim-to-Real ROS 2 whole-robot mobile manipulation integration package.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'wrist_perception = atom_mobile_manip.wrist_perception_node:main',
            'arm_sim_bridge = atom_mobile_manip.arm_sim_bridge_node:main',
            'gripper_sim_bridge = atom_mobile_manip.gripper_sim_bridge_node:main',
            'manip_skill_server = atom_mobile_manip.manip_skill_server_node:main',
            'coordinator = atom_mobile_manip.coordinator_node:main',
        ],
    },
)
