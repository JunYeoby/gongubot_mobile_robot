from glob import glob

from setuptools import setup

package_name = 'mobile_robot_approach'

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
    description='Approach the person who raised a hand (camera bearing + lidar distance)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'approach_node = mobile_robot_approach.approach_node:main',
        ],
    },
)
