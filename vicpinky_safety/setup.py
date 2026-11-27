from glob import glob

from setuptools import setup

package_name = 'vicpinky_safety'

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
    description='Wheel command mux (priority, stop lock, arm lock)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cmd_vel_mux = vicpinky_safety.cmd_vel_mux:main',
        ],
    },
)
