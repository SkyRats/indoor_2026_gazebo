from pathlib import Path

from setuptools import find_packages, setup

PACKAGE = 'imav_sim'

#: Diretorios cujo conteudo vai inteiro para share/<pacote>/, preservando a
#: hierarquia. Um diretorio ausente daqui nao chega ao install/, e o launch
#: falha em runtime procurando um arquivo que so existe no src/.
SHARED = ['worlds', 'models', 'templates', 'tools', 'config']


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
        'fault_injection = imav_sim.fault_injection:main',
        'build_sim_model = imav_sim.model_builder:main',
        'build_arena_model = imav_sim.arena_builder:main',
        'thermal_camera_sim = imav_sim.thermal_camera:main',
        'dark_room_camera_sim = imav_sim.dark_room_camera:main',
    ]},
)
