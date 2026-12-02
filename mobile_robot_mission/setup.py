from glob import glob

from setuptools import setup

package_name = 'mobile_robot_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunYeoby',
    description='Mission layer: multi-step tasks (fetch tool)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mission_node = mobile_robot_mission.mission_node:main',
            'give_setup = mobile_robot_mission.give_setup:main',
            'reach_measure = mobile_robot_mission.reach_measure:main',
            'give_sweep = mobile_robot_mission.give_sweep:main',
            'pull_probe = mobile_robot_mission.pull_probe:main',
            'handover_recorder = mobile_robot_mission.handover_recorder:main',
            'event_console = mobile_robot_mission.event_console:main',
            'robot = mobile_robot_mission.robot_cli:main',
        ],
    },
)
