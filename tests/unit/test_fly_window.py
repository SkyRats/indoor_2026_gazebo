"""Pure evaluator regressions; no ROS graph or flight is started here."""
import ast
import math

import pytest

from conftest import ROOT


def evaluator():
    tree = ast.parse((ROOT / 'tools/fly_window.py').read_text())
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == 'hover_passes')
    namespace = {'math': math}
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<evaluator>', 'exec'),
         namespace)
    return namespace['hover_passes']


def test_stationary_ground_samples_cannot_pass_takeoff():
    assert not evaluator()([.133266] * 1093, .133266, 1.6)


def test_sustained_requested_height_passes():
    assert evaluator()([1.70, 1.74] * 50, .133, 1.6)


def test_missing_partial_and_invalid_flight_evidence_fails():
    for heights in ([], [1.733] * 9, [.8] * 50,
                    [1.733] * 49 + [.133], [math.nan] * 50):
        assert not evaluator()(heights, .133, 1.6)


def test_evaluator_never_requests_motor_cut():
    tree = ast.parse((ROOT / 'tools/fly_window.py').read_text())
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            for keyword in node.keywords:
                assert not (keyword.arg == 'arm'
                            and isinstance(keyword.value, ast.Constant)
                            and keyword.value.value is False)


def pure(*names):
    """Carrega funcoes puras do avaliador sem subir ROS nem voar."""
    tree = ast.parse((ROOT / 'tools/fly_window.py').read_text())
    wanted = set(names) | {'stage_intervals'}
    body = [n for n in tree.body
            if (isinstance(n, ast.FunctionDef) and n.name in wanted)
            or (isinstance(n, ast.Assign)
                and getattr(n.targets[0], 'id', '') in ('WINDOW', 'CAMERA_FORWARD'))]
    namespace = {'math': math, 'np': __import__('numpy')}
    exec(compile(ast.Module(body=body, type_ignores=[]), '<evaluator>', 'exec'), namespace)
    return namespace


def test_lateral_budget_reads_the_envelope_from_vehicle_not_perception():
    """Ler do lugar errado levantava KeyError, que o except engolia como
    'erro' — e todo estagio alem do pairado reprovava sem dizer por que."""
    profile = {'perception': {'blue_aperture_width': .60},
               'vehicle': {'envelope_width': .333, 'clearance_margin': .05}}
    assert pure('budget')['budget'](profile) == pytest.approx(.0835)


def test_a_single_attempt_measures_every_stage_and_not_only_the_last():
    """Sem isto a tentativa unica prova que atravessou e perde os numeros que
    justificavam atravessar."""
    trace = ([{'wall': t/10, 'stage': 'align'} for t in range(0, 30)]
             + [{'wall': t/10, 'stage': 'approach'} for t in range(30, 60)]
             + [{'wall': t/10, 'stage': 'traverse'} for t in range(60, 90)])
    truth = [(t/10, .5, -.35, 1.60) for t in range(0, 90)]
    measured = pure('stage_measurements')['stage_measurements'](truth, trace, {})
    assert sorted(measured) == ['align', 'approach', 'traverse']
    assert all(m['samples'] > 5 for m in measured.values())


def test_settling_is_judged_at_the_end_of_a_stage_not_over_all_of_it():
    """O maximo ao longo de align inclui o desalinhamento inicial, que e o que
    o estagio existe para remover; julgar por ele reprovaria um alinhamento
    perfeito."""
    trace = [{'wall': t/10, 'stage': 'align'} for t in range(0, 40)]
    truth = [(t/10, .5, -.35+(.40 if t < 20 else .00), 1.60) for t in range(0, 40)]
    measured = pure('stage_measurements')['stage_measurements'](truth, trace, {})['align']
    assert measured['lateral_max_m'] == pytest.approx(.40)
    assert measured['lateral_settled_m'] == pytest.approx(.0, abs=1e-9)


def method(name):
    """Extrai um metodo do avaliador sem importar ROS."""
    tree = ast.parse((ROOT / 'tools/fly_window.py').read_text())
    klass = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Flight')
    function = next(n for n in klass.body if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = {'time': __import__('time'), 'math': math}
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<method>', 'exec'), namespace)
    return namespace[name]


def flight_stub(**changes):
    from types import SimpleNamespace
    base = {'status': [], 'truth': [(0., 0., 0., 1.6)], 'started': 0.,
            'last_beat': -math.inf, 'last_key': None}
    return SimpleNamespace(**{**base, **changes})


def test_heartbeat_reports_the_mission_stage_and_throttles_repeats(capsys):
    """O terminal ficava mudo do inicio ao relatorio: nao dava para separar
    'alinhando devagar' de 'parado esperando uma janela que nao aparece'."""
    beat = method('beat')
    fake = flight_stub(status=[{'stage': 'align', 'note': 'ALINHANDO', 'window': True,
                                'distance_m': 1.52, 'bearing_deg': [-0.4, 1.1],
                                'completed_stages': []}])
    beat(fake)
    first = capsys.readouterr().out
    assert 'align/ALINHANDO' in first and '1.52' in first
    beat(fake)
    assert capsys.readouterr().out == '', 'repetiu dentro de 1 s'


def test_heartbeat_never_hides_a_stage_change_behind_the_throttle(capsys):
    beat = method('beat')
    fake = flight_stub(status=[{'stage': 'align', 'note': 'SEGURANDO', 'window': True,
                                'distance_m': 1.5, 'bearing_deg': [0., 0.],
                                'completed_stages': ['align']}])
    beat(fake)
    capsys.readouterr()
    fake.status = [{'stage': 'approach', 'note': 'APROXIMANDO', 'window': True,
                    'distance_m': 1.1, 'bearing_deg': [0., 0.],
                    'completed_stages': ['align']}]
    beat(fake)
    assert 'approach/APROXIMANDO' in capsys.readouterr().out


def test_heartbeat_says_so_while_the_behaviour_is_still_silent(capsys):
    beat = method('beat')
    beat(flight_stub())
    assert 'aguardando o comportamento' in capsys.readouterr().out


def test_the_report_survives_numpy_scalars():
    """Uma travessia completa foi perdida porque `min(...) > WINDOW[0]` com
    WINDOW np.array devolve np.bool_, que o json recusa: o voo funcionou e o
    relatorio morreu ao ser escrito, levando junto o trace."""
    import json
    import numpy
    plain = pure('plain')['plain'] if 'plain' in pure('plain') else None
    tree = ast.parse((ROOT / 'tools/fly_window.py').read_text())
    window = next(n for n in tree.body if isinstance(n, ast.Assign)
                  and getattr(n.targets[0], 'id', '') == 'WINDOW')
    assert isinstance(window.value, ast.Tuple), 'WINDOW voltou a ser np.array'
    namespace = {'np': numpy}
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == 'plain')
    exec(compile(ast.Module(body=[function], type_ignores=[]), '<p>', 'exec'), namespace)
    payload = {'ok': numpy.bool_(True), 'n': numpy.float64(1.5), 'i': numpy.int64(3)}
    assert json.loads(json.dumps(payload, default=namespace['plain'])) == {
        'ok': True, 'n': 1.5, 'i': 3}


def test_a_terminal_stage_counts_as_reached_even_though_it_never_completes():
    """`completed_stages` registra o estagio que foi **deixado**, entao um
    estagio terminal nunca entra nela: de `done` nao se sai, e em `waiting`
    nada acontece.

    Esperar por `stage in completed_stages` com um desses e esperar para
    sempre. Custou um ensaio dado como timeout depois de o veiculo ter
    atravessado a janela, passado por cima da barra com 443 mm de folga,
    descido e pousado — o voo estava certo e a ferramenta reprovou.
    """
    import importlib.util
    spec = importlib.util.spec_from_file_location('fly_bar', ROOT/'tools/fly_bar.py')
    fly_bar = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fly_bar)

    concluido = [{'stage': 'done', 'completed_stages': ['approach', 'climb', 'over', 'descend']}]
    assert fly_bar.reached(concluido, 'done')
    assert fly_bar.reached([{'stage': 'waiting', 'completed_stages': []}], 'waiting')
    # Um estagio intermediario continua sendo cobrado pela lista.
    andando = [{'stage': 'climb', 'completed_stages': ['approach']}]
    assert fly_bar.reached(andando, 'approach')
    assert not fly_bar.reached(andando, 'over')
    # E desistir tambem encerra a espera, para o relatorio dizer por que.
    assert fly_bar.reached([{'stage': 'climb', 'completed_stages': [],
                             'abort': 'TETO_SEM_LIBERAR'}], 'done')


def test_the_verdict_uses_the_same_reached_rule_as_the_wait():
    """O mesmo erro foi cometido em dois lugares: a espera e o veredito.
    Corrigir so a espera fez o ensaio aguardar direito e reprovar no fim —
    um voo que atravessou a janela, passou por cima da barra com 461 mm de
    folga e pousou saiu como FAIL."""
    fonte = (ROOT/'tools/fly_bar.py').read_text()
    veredito = fonte[fonte.index('good = ('):fonte.index("report['verdict'] =")]
    assert 'reached(' in veredito
    assert "completed_stages" not in veredito, (
        'o veredito nao pode voltar a pedir estagio terminal na lista')


def test_the_return_to_entry_height_is_measured_before_landing():
    """A ultima amostra da verdade e de **depois do pouso**. Medido, uma
    missao que passou por cima da barra vermelha com 524 mm e por baixo das
    duas azuis com 30 e 86 mm foi reprovada porque a comparacao usava o
    veiculo ja no chao."""
    fonte = (ROOT/'tools/fly_bar.py').read_text()
    bloco = fonte[fonte.index("if good and bar_stage in ('descend', 'done'):"):
                  fonte.index("report['verdict'] =")]
    assert 'after[-1][3]' not in bloco, 'isso e o veiculo depois de pousar'
    assert "BLUE['planes_x'][1]" in bloco, 'a volta se mede depois das barras'
