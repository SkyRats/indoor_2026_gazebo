"""As invariantes do AGENTS.md, verificadas em vez de pedidas por escrito.

Estes testes existem porque a arquitetura anterior se desfez exatamente
assim: tres nos publicando comando, uma ponte subindo duas vezes e caminhos
de uma maquina so dentro do codigo versionado.
"""
import ast
import re
from pathlib import Path

import pytest

from conftest import ROOT

SRC = ROOT / 'src'
SOURCES = sorted(p for p in SRC.rglob('*.py') if '__pycache__' not in p.parts)
VERSIONED = SOURCES + sorted(SRC.rglob('*.yaml')) + sorted(SRC.rglob('*.sdf.in')) + \
    [ROOT / 'tools' / 'imav', ROOT / 'tools' / 'imav_cli.py']


def publishers_of(topic):
    """Arquivos que criam publisher para um topico, por AST e nao por grep."""
    found = []
    for path in SOURCES:
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if (isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Attribute)
                    and node.func.attr == 'create_publisher'):
                for argument in node.args:
                    if isinstance(argument, ast.Constant) and argument.value == topic:
                        found.append(path)
    return found


def test_only_the_vehicle_bridge_publishes_ap_cmd_vel():
    files = {p.name for p in publishers_of('/ap/cmd_vel')}
    assert files == {'runtime.py'}, files


def test_the_bridge_is_the_only_class_creating_that_publisher():
    tree = ast.parse((SRC / 'imav_autonomy/imav_autonomy/runtime.py').read_text())
    owners = set()
    for klass in (n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)):
        for node in ast.walk(klass):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == 'create_publisher'
                    and any(isinstance(a, ast.Constant) and a.value == '/ap/cmd_vel'
                            for a in node.args)):
                owners.add(klass.name)
    assert owners == {'VehicleCommandBridge'}


def test_only_one_launch_file_starts_the_external_nav_bridge():
    """O tutorial antigo mandava subir a ponte duas vezes; nao pode voltar."""
    starters = [p for p in SRC.rglob('*.launch.py')
                if "executable='external_nav_bridge'" in p.read_text()]
    assert [p.name for p in starters] == ['localization.launch.py']


def test_rtabmap_never_feeds_ardupilot_directly():
    bridge = (SRC/'imav_localization/imav_localization/external_nav_bridge.py').read_text()
    assert '/localization/odom' in bridge and 'rtabmap' not in bridge.lower()
    selector = (SRC/'imav_localization/launch/localization.launch.py').read_text()
    assert '/rtabmap/odom' not in selector


def test_only_adapter_publishes_canonical_odometry():
    assert {p.name for p in publishers_of('/localization/odom')} == {'odometry_adapter.py'}


def test_no_absolute_home_paths_in_versioned_files():
    pattern = re.compile(r'/home/[a-z0-9_-]+/', re.IGNORECASE)
    offenders = [f'{p.relative_to(ROOT)}: {pattern.search(p.read_text()).group()}'
                 for p in VERSIONED if pattern.search(p.read_text())]
    assert offenders == []


def test_bringup_contains_no_control_or_perception_logic():
    """Bringup so compoe. Um subscriber de sensor aqui seria algoritmo."""
    forbidden = ('LaserScan', 'Odometry', 'TwistStamped')
    for path in (SRC / 'imav_bringup').rglob('*.py'):
        if path.name in ('smoke_check.py',):        # o checador so observa
            continue
        text = path.read_text()
        assert not any(name in text for name in forbidden), path


def test_simulation_does_not_import_autonomy():
    for path in (SRC / 'imav_sim').rglob('*.py'):
        assert 'imav_autonomy' not in path.read_text(), path


def test_localization_does_not_depend_on_mission():
    for path in (SRC / 'imav_localization').rglob('*.py'):
        text = path.read_text()
        assert 'imav_autonomy' not in text and 'mission' not in text.lower(), path


@pytest.mark.parametrize('package', ['imav_bringup', 'imav_sim',
                                     'imav_localization', 'imav_autonomy'])
def test_every_entry_point_resolves_to_a_real_function(package):
    """Entry point apontando para modulo inexistente so falha em runtime."""
    text = (SRC / package / 'setup.py').read_text()
    for name, target in re.findall(r"'([\w_]+) = ([\w_.:]+)'", text):
        module, function = target.split(':')
        path = SRC / package / Path(*module.split('.')).with_suffix('.py')
        assert path.is_file(), f'{name}: {path} nao existe'
        tree = ast.parse(path.read_text())
        assert any(isinstance(n, ast.FunctionDef) and n.name == function
                   for n in tree.body), f'{name}: {target} nao define {function}'


def test_archive_is_out_of_the_colcon_build():
    assert (ROOT / 'archive' / 'legacy' / 'COLCON_IGNORE').is_file()


def test_no_active_copy_of_an_archived_node_remains():
    # __init__.py e setup.py sao esqueleto de pacote Python e existem em
    # qualquer arvore; o que nao pode e um NO viver arquivado e ativo ao
    # mesmo tempo, publicando os mesmos topicos de dois lugares.
    boilerplate = {'__init__.py', 'setup.py', 'conftest.py'}
    archived = {p.name for p in (ROOT / 'archive').rglob('*.py')
                if not p.name.endswith('.launch.py')} - boilerplate
    active = {p.name for p in SOURCES if not p.name.endswith('.launch.py')} - boilerplate
    assert not (archived & active), archived & active


def workspace_manifests():
    """Todo package.xml do workspace, com a marca de quem o colcon ignora."""
    import xml.etree.ElementTree as ET
    found = {}
    for manifest in ROOT.rglob('package.xml'):
        relative = manifest.relative_to(ROOT)
        if relative.parts[0] in ('build', 'install', 'log', '.git'):
            continue
        ignored = any((ROOT.joinpath(*relative.parts[:depth]) / 'COLCON_IGNORE').exists()
                      for depth in range(1, len(relative.parts)))
        name = ET.parse(manifest).getroot().findtext('name')
        found.setdefault(name, []).append((str(relative.parent), ignored))
    return found


def test_no_two_buildable_packages_share_a_name():
    """Nome repetido faz o colcon recusar o workspace INTEIRO, não só o pacote."""
    duplicated = {name: [p for p, ignored in paths if not ignored]
                  for name, paths in workspace_manifests().items()}
    offenders = {name: paths for name, paths in duplicated.items() if len(paths) > 1}
    assert offenders == {}, offenders


def test_the_vendored_package_is_the_one_that_builds():
    """ardupilot_msgs é vendor; uma cópia em src/ voltaria a ser editada à mão."""
    paths = {path: ignored for path, ignored in workspace_manifests()['ardupilot_msgs']}
    assert paths.get('vendor/ardupilot_msgs') is False
    assert all(ignored for path, ignored in paths.items() if path != 'vendor/ardupilot_msgs')


def literal_settings_keys(paths, holder):
    """Chaves lidas como `<holder>['nome']`, so as resolviveis estaticamente."""
    keys = set()
    for path in paths:
        for node in ast.walk(ast.parse(path.read_text())):
            if (isinstance(node, ast.Subscript) and isinstance(node.slice, ast.Constant)
                    and isinstance(node.slice.value, str)):
                target = node.value
                name = getattr(target, 'id', None) or getattr(target, 'attr', None)
                if name == holder:
                    keys.add(node.slice.value)
    return keys


def test_every_setting_the_detector_reads_is_declared_by_its_node():
    """Um parametro no schema e no perfil mas fora da lista do no vira
    KeyError em voo, e derruba a pilha inteira. Aconteceu com
    `opening_evidence_ratio`: os unitarios passavam porque chamam as funcoes
    com o perfil completo, e so o `self.cfg` do no e um subconjunto.
    """
    perception = ROOT/'src/imav_autonomy/imav_autonomy/perception'
    tree = ast.parse((perception/'rgbd_nodes.py').read_text())
    declared = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'settings':
            for group in node.args[1:]:
                declared.update(e.value for e in getattr(group, 'elts', [])
                                if isinstance(e, ast.Constant))
        # `settings()` so declara float e int. Parametro de texto ou booleano
        # — `bar_classes`, `bars_after_gate` — vai por `declare_parameter`, e
        # tambem e declaracao: o que o invariante protege e que nada lido saia
        # de fora do no, nao por qual das duas portas entrou.
        if (isinstance(node, ast.Call)
                and getattr(node.func, 'attr', '') == 'declare_parameter'
                and node.args and isinstance(node.args[0], ast.Constant)):
            declared.add(node.args[0].value)
    read = literal_settings_keys(sorted(perception.glob('*.py')), 'settings')
    assert not read-declared, sorted(read-declared)


@pytest.mark.parametrize('behaviour', ['window_traverse', 'bar_cross', 'bar_under', 'tube_pass'])
def test_every_setting_the_behaviour_reads_is_declared_by_its_node(behaviour):
    precision = ROOT/'src/imav_autonomy/imav_autonomy/precision'
    source = precision/f'{behaviour}.py'
    # A decisao que le `self.settings[...]` vive em `<behaviour>_policy.py`
    # (modulo puro, sem rclpy); a lista declarada continua no adaptador, que e
    # quem fala com o ROS. As duas precisam concordar.
    policy = precision/f'{behaviour}_policy.py'
    declared = set()
    for node in ast.walk(ast.parse(source.read_text())):
        if (isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == '__init__'
                and len(node.args) >= 2):
            declared.update(e.value for e in getattr(node.args[1], 'elts', [])
                            if isinstance(e, ast.Constant))
    assert declared, 'nao achei a lista de parametros do comportamento'
    read = literal_settings_keys([source, policy], 'settings')
    assert not read-declared, sorted(read-declared)
