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
                             'autonomy.launch.py', 'frames.launch.py', 'perception.launch.py'}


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


#: A cadeia de comando. Quem esta aqui decide o que vai para o veiculo.
CHAIN = {'command_arbiter', 'safety_shield', 'vehicle_command_bridge', 'health_supervisor'}
#: Comportamentos: propoem em /autonomy/proposals/*, nunca comandam. Entrar
#: nesta lista e ato deliberado, para que um no de cadeia novo nao se esconda
#: como comportamento e escape das checagens acima.
BEHAVIOURS = {'window_traverse', 'hotbox_seek', 'course_entry', 'precision_land', 'bar_cross', 'bar_under', 'tube_pass',
              'room_inspect'}
# Atuador de missao: nao publica velocidade nem proposta; apenas guarda a
# chamada unica ao backend do servo/cone.
# Detectores da Missao 2 (ADR 0027): so observam, como o aruco_detector.
AUXILIARY = {'hotbox_release', 'aruco_detector', 'baby_detector', 'bright_opening_detector'}


def test_the_command_chain_starts_exactly_once():
    started = started_executables(LAUNCHES['autonomy.launch.py'])
    tree = ast.parse(LAUNCHES['autonomy.launch.py'].read_text())
    nodes = next(n for n in ast.walk(tree)
                 if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'NODES')
    assert [e.value for e in nodes.value.elts] == sorted(CHAIN, key=[
        'command_arbiter', 'safety_shield', 'vehicle_command_bridge',
        'health_supervisor'].index)
    assert not CHAIN & BEHAVIOURS
    assert not started - CHAIN - BEHAVIOURS - AUXILIARY


@pytest.mark.parametrize('name', sorted(BEHAVIOURS))
def test_a_behaviour_proposes_and_never_impersonates_the_chain(name):
    """Comportamento publica proposta. Se publicasse comando selecionado ou
    seguro, estaria pulando o arbitro e o escudo sem aparecer como cadeia."""
    source = next(ROOT.glob(f'src/imav_autonomy/imav_autonomy/**/{name}.py'))
    text = source.read_text()
    assert '/autonomy/proposals/' in text
    for forbidden in ('/ap/cmd_vel', '/autonomy/cmd_selected', '/autonomy/cmd_safe',
                      '/autonomy/state'):
        assert f"create_publisher(String, '{forbidden}'" not in text, forbidden


def test_only_one_behaviour_can_hold_the_vehicle_at_a_time():
    """Dois comportamentos publicam a mesma fonte `precision`, e o arbitro
    escolhe pelo carimbo mais novo — entao publicar juntos alternaria entre os
    dois a cada tick. O `bar_cross` espera calado ate ver o bastao, e a janela
    so cala com `handover`; sem esse par, a sequencia nao e determinada."""
    precision = ROOT/'src/imav_autonomy/imav_autonomy/precision'
    # O no e a politica pura sao dois arquivos desde a separacao node/policy;
    # o contrato (`handover`, calar com ENTREGUE) vive na politica.
    window = (precision/'window_traverse.py').read_text()+(precision/'window_traverse_policy.py').read_text()
    bar = (precision/'bar_cross.py').read_text()+(precision/'bar_cross_policy.py').read_text()
    assert "'/autonomy/proposals/precision'" in window
    assert "'/autonomy/proposals/precision'" in bar
    # A janela precisa saber calar, e o bastao precisa sair do status dela.
    assert 'handover' in window and "return None, 'ENTREGUE'" in window
    assert "'/autonomy/precision/status'" in bar and 'completed_stages' in bar
    # E o perfil que liga os dois tem de ligar os dois lados do bastao.
    import yaml
    profile = yaml.safe_load((ROOT/'src/imav_bringup/config/profiles'
                              /'sim_m1_gps_bar.yaml').read_text())
    assert profile['launch']['bar_cross'] is True
    assert profile['window_traverse']['handover'] is True


def test_smoke_launch_reuses_sim_launch_instead_of_recomposing():
    text = LAUNCHES['smoke.launch.py'].read_text()
    assert 'sim.launch.py' in text
    assert started_executables(LAUNCHES['smoke.launch.py']) == {'smoke_check'}


def test_fault_injection_is_started_only_by_the_simulation_launch():
    starters = [name for name, path in LAUNCHES.items()
                if 'fault_injection' in started_executables(path)]
    assert starters == ['sim.launch.py']
