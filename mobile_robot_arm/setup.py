from glob import glob

from setuptools import setup

package_name = 'mobile_robot_arm'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.xml')),
        # arm_server.py 를 launch 에서 LeRobot venv 파이썬으로 실행하려고 share 에 같이 설치
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JunYeoby',
    description='OMX tray support motion (voice: 받쳐줘 / 됐어)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'arm_bridge = mobile_robot_arm.arm_bridge:main',
            'arm_torque = mobile_robot_arm.arm_torque:main',
            'arm_move = mobile_robot_arm.arm_move:main',
            'arm_node = mobile_robot_arm.arm_node:main',
        ],
    },
)
