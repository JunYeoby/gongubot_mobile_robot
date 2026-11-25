from glob import glob

from setuptools import setup

package_name = 'vicpinky_arm'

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
    description='OMX tray support motion (voice: 받쳐줘 / 됐어)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arm_bridge = vicpinky_arm.arm_bridge:main',
        ],
    },
)
