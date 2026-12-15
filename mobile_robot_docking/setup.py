from glob import glob

from setuptools import setup

package_name = 'mobile_robot_docking'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/data', glob('data/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunYeoby',
    description='Docking to stations with ceiling + near ArUco markers on Nav2 opennav_docking',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dock_assembly = mobile_robot_docking.dock_assembly:main',
            'dock_make_config = mobile_robot_docking.make_config:main',
            'dock_record_lane = mobile_robot_docking.dock_record_lane:main',
            'odom_tf_relay = mobile_robot_docking.odom_tf_relay:main',
        ],
    },
)
