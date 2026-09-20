from pathlib import Path

from setuptools import find_packages, setup

PACKAGE = 'imav_autonomy'

#: Diretorios cujo conteudo vai inteiro para share/<pacote>/, preservando a
#: hierarquia. Um diretorio ausente daqui nao chega ao install/, e o launch
#: falha em runtime procurando um arquivo que so existe no src/.
SHARED = ['launch', 'rviz']


def data_files():
    files = [('share/ament_index/resource_index/packages', ['resource/' + PACKAGE]),
             ('share/' + PACKAGE, ['package.xml'])]
    for root in SHARED:
        for path in sorted(Path(root).rglob('*')):
            if not path.is_file() or '__pycache__' in path.parts:
                continue
            files.append(('share/' + PACKAGE + '/' + str(path.parent), [str(path)]))
    return files


setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=data_files(),
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='IMAV 2026',
    maintainer_email='imav@example.org',
    description='IMAV 2026 — ' + PACKAGE,
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'window_traverse = imav_autonomy.precision.window_traverse:main',
        'bar_cross = imav_autonomy.precision.bar_cross:main',
        'bar_under = imav_autonomy.precision.bar_under:main',
        'tube_pass = imav_autonomy.precision.tube_pass:main',
        'stereo_depth = imav_autonomy.perception.rgbd_nodes:stereo_main',
        'depth_scan = imav_autonomy.perception.depth_scan:main',
        'window_rgbd = imav_autonomy.perception.rgbd_nodes:window_main',
        'thermal_detector = imav_autonomy.perception.thermal_detector:main',
        'hotbox_release = imav_autonomy.mission.hotbox_release:main',
        'hotbox_seek = imav_autonomy.mission.hotbox_seek:main',
        'course_entry = imav_autonomy.mission.course_entry:main',
        'precision_land = imav_autonomy.mission.precision_land:main',
        'aruco_detector = imav_autonomy.perception.aruco_detector:main',
        'baby_detector = imav_autonomy.perception.baby_detector:main',
        'bright_opening_detector = imav_autonomy.perception.bright_opening_detector:main',
        'room_inspect = imav_autonomy.mission.room_inspect:main',
        'command_arbiter = imav_autonomy.command_arbiter:main',
        'safety_shield = imav_autonomy.safety_shield:main',
        'vehicle_command_bridge = imav_autonomy.vehicle_command_bridge:main',
        'health_supervisor = imav_autonomy.health_supervisor:main',
    ]},
)
