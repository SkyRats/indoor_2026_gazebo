import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'indoor_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pc-03',
    maintainer_email='pc-03@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gate_mission = indoor_mission.gate_mission:main',
            'point_to_point_nav = indoor_mission.point_to_point_nav:main',
            'blue_gate_detector = indoor_mission.blue_gate_detector:main',
            'blue_gate_traverse = indoor_mission.blue_gate_traverse:main',
            'vision_pose_bridge = indoor_mission.vision_pose_bridge:main',
        ],
    },
)
