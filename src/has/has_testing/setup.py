from setuptools import find_packages, setup

import os
from glob import glob

package_name = 'has_testing'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'command_traces'), glob('command_traces/*.csv')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='youth',
    maintainer_email='3376249171@qq.com',
    description='Testing and replay tools for HPS simulation.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'command_replay_node = has_testing.command_replay_node:main',
            'command_recorder_node = has_testing.command_recorder_node:main',
            'keyboard_control_node = has_testing.keyboard_control_node:main',
            'random_teleport_node = has_testing.random_teleport_node:main',
        ],
    },
)
