from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'autonomous_mapper'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rocky',
    maintainer_email='todo@todo.com',
    description='Autonomous mapping: global frontier and room-by-room exploration',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'exploration_server = autonomous_mapper.exploration_server:main',
            'map_transfer_server = autonomous_mapper.map_transfer_server:main',
            'mission_cli = autonomous_mapper.mission_cli:main',
        ],
    },
)
