"""Contrato dos launch files, sem precisar de ROS de pe.

O que se verifica aqui e o que nao aparece num teste de integracao: quais
argumentos cada launch expoe (nenhum deles pode ser um ganho de algoritmo) e
quais nos ele inicia (para que nenhum no suba de dois lugares).
"""
import ast

import pytest

from conftest import ROOT

LAUNCHES = {p.name: p for p in (ROOT / 'src').rglob('*.launch.py')}

#: Argumentos de alto nivel permitidos no launch de topo. Qualquer coisa alem
#: disso vira chave de perfil, nao argumento.
TOP_LEVEL = {'profile', 'run_dir', 'gui', 'world', 'localization_mode',
             'mission', 'use_sim_time'}


def declared_arguments(path):
    tree = ast.parse(path.read_text())
    names = set()
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == 'DeclareLaunchArgument' and node.args):
            first = node.args[0]
            if isinstance(first, ast.Constant):
                names.add(first.value)
    return names


def started_executables(path):
    tree = ast.parse(path.read_text())
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) \
                and node.func.id == 'Node':
            for keyword in node.keywords:
                if keyword.arg == 'executable' and isinstance(keyword.value, ast.Constant):
                    names.add(keyword.value.value)
    return names


def test_every_expected_launch_file_exists():
    assert set(LAUNCHES) == {'sim.launch.py', 'smoke.launch.py', 'hardware.launch.py',
                             'localization.launch.py', 'cuvslam.launch.py',
                             'zed_sdk.launch.py', 'zed_sensors.launch.py',
                             'rtabmap_legacy.launch.py', 'rtabmap_mapping.launch.py',
                             'autonomy.launch.py', 'frames.launch.py'}


def test_top_level_launch_exposes_only_high_level_arguments():
    assert declared_arguments(LAUNCHES['sim.launch.py']) == TOP_LEVEL


def test_internal_launches_take_the_resolved_profile_and_nothing_tunable():
    for name in ('localization.launch.py', 'autonomy.launch.py', 'cuvslam.launch.py',
                 'zed_sdk.launch.py', 'rtabmap_legacy.launch.py',
                 'rtabmap_mapping.launch.py'):
        arguments = declared_arguments(LAUNCHES[name])
        assert 'profile_file' in arguments
        assert not arguments & {'max_speed', 'deceleration', 'radius', 'timeout'}


# frames.launch.py fica de fora: os floats dele sao geometria do drone, nao
# ajuste — e test_frames_match_model.py ja obriga que batam com o SDF.
@pytest.mark.parametrize('name', sorted(set(LAUNCHES) - {'frames.launch.py'}))
def test_no_launch_file_hardcodes_an_algorithm_default(name):
    """Um float solto num launch e um default concorrendo com o perfil."""
    tree = ast.parse(LAUNCHES[name].read_text())
    literals = [n.value for n in ast.walk(tree)
                if isinstance(n, ast.Constant) and isinstance(n.value, float)]
    assert literals == [], literals


def test_the_command_chain_starts_exactly_once():
    started = started_executables(LAUNCHES['autonomy.launch.py'])
    tree = ast.parse(LAUNCHES['autonomy.launch.py'].read_text())
    nodes = next(n for n in ast.walk(tree)
                 if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'NODES')
    assert [e.value for e in nodes.value.elts] == [
        'command_arbiter', 'safety_shield', 'vehicle_command_bridge', 'health_supervisor']
    assert not started - {'command_arbiter', 'safety_shield',
                          'vehicle_command_bridge', 'health_supervisor'}


def test_smoke_launch_reuses_sim_launch_instead_of_recomposing():
    text = LAUNCHES['smoke.launch.py'].read_text()
    assert 'sim.launch.py' in text
    assert started_executables(LAUNCHES['smoke.launch.py']) == {'smoke_check'}


def test_fault_injection_is_started_only_by_the_simulation_launch():
    starters = [name for name, path in LAUNCHES.items()
                if 'fault_injection' in started_executables(path)]
    assert starters == ['sim.launch.py']
