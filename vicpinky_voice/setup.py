from glob import glob
from setuptools import setup

package_name = 'vicpinky_voice'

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
    description='Voice commands for Vic Pinky',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'stt_test = vicpinky_voice.stt_core:main',
            'stt_node = vicpinky_voice.stt_node:main',
            'tts_node = vicpinky_voice.tts_node:main',
            'command_node = vicpinky_voice.command_node:main',
        ],
    },
)
