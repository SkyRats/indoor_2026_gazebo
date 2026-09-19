"""Carrega, funde e valida perfis de configuracao.

Um perfil e a unica fonte de valor de parametro publico. Nao ha default no
codigo do no nem argumento de launch com valor de algoritmo: o launch le o
perfil, resolve tudo e passa adiante. Um valor que nao esta no schema nao pode
existir num perfil, e um valor do schema que falta no perfil e erro — as duas
direcoes, porque um perfil incompleto silenciosamente cairia num default
escondido.
"""
import copy
import math
from pathlib import Path

import yaml

#: Parametros que existiam antes da migracao e nao existem mais. O validador
#: reconhece o nome antigo so para dizer onde o valor foi parar.
#: Tabela legivel em docs/migration.md.
RENAMED = {
    'safety_shield.max_ttl': 'command_arbiter.max_ttl',
    # ADR 0020: o /scan deixou de vir de um LiDAR e passou a vir da estereo.
    'fault_injection.lidar_loss_start': 'fault_injection.scan_loss_start',
    'fault_injection.lidar_loss_duration': 'fault_injection.scan_loss_duration',
    'perception.lidar_max_age': 'perception.scan_max_age',
    'perception.lidar_plane_tolerance': 'perception.scan_plane_tolerance',
    'perception.lidar_line_tolerance': 'perception.scan_line_tolerance',
    'perception.lidar_min_points': 'perception.scan_min_points',
    'perception.lidar_min_span': 'perception.scan_min_span',
    'perception.lidar_max_disagreement_deg': 'perception.scan_max_disagreement_deg',
    'bar_cross.lidar_max_age': 'bar_cross.scan_max_age',
    'bar_under.lidar_max_age': 'bar_under.scan_max_age',
    'tube_pass.lidar_max_age': 'tube_pass.scan_max_age',
    # ADR 0022: as caixas ficam ao acaso num circulo de 3 m; a busca varre o
    # circulo em vez de visitar uma fileira de posicoes esperadas.
    'hotbox_seek.box_ahead_m': 'hotbox_seek.circle_ahead_m',
    'hotbox_seek.row_lateral_m': 'hotbox_seek.circle_lateral_m',
}
REMOVED = {
    'sensors.lidar_samples': 'o modelo nao tem LiDAR; o /scan sai da estereo (ADR 0020)',
    'sensors.lidar_hz': 'o /scan sai a taxa da profundidade, perception.max_rate (ADR 0020)',
    'sensors.lidar_min': 'o alcance do /scan e perception.min_depth (ADR 0020)',
    'sensors.lidar_max': 'o alcance do /scan e perception.max_depth (ADR 0020)',
    'sensors.lidar_noise': 'o ruido do /scan e o da estereo, nao um parametro (ADR 0020)',
    'vision_pose_bridge.max_age': 'virou external_nav_bridge.odom_timeout',
    'vision_pose_bridge.odom_topic': 'a ponte agora consome /localization/odom fixo',
    'stereo_odometry.odom_frame_id': 'backend RTAB-Map deixou o fluxo padrao',
    'stereo_odometry.frame_id': 'backend deve produzir odom -> base_link',
    'rtabmap.frame_id': 'RTAB-Map global consome o contrato canonico',
    'rtabmap.subscribe_stereo': 'virou rtabmap_mapping opcional',
    'hotbox_seek.box_spacing_m': 'nao ha fileira: a busca varre o circulo das caixas com hotbox_seek.sweep_spacing_m (ADR 0022)',
    'hotbox_seek.boxes': 'a varredura cobre o circulo inteiro, nao conta caixas (ADR 0022)',
}

TYPES = {'str': str, 'int': int, 'float': float, 'bool': bool}


class ProfileError(Exception):
    """Perfil invalido. A mensagem lista todos os problemas de uma vez."""


class _StrictLoader(yaml.SafeLoader):
    """SafeLoader que recusa chave repetida em vez de deixar a ultima vencer."""


def _no_duplicates(loader, node, deep=False):
    mapping = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in mapping:
            raise ProfileError(f'chave duplicada no YAML: {key!r}')
        mapping[key] = loader.construct_object(value_node, deep=deep)
    return mapping


_StrictLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _no_duplicates)


def read_yaml(path):
    with open(path) as handle:
        data = yaml.load(handle, Loader=_StrictLoader)
    if not isinstance(data, dict):
        raise ProfileError(f'{path}: esperado um mapeamento no topo')
    return data


def load_schema(config_dir):
    return read_yaml(Path(config_dir) / 'schema.yaml')


def available(config_dir):
    return sorted(p.stem for p in (Path(config_dir) / 'profiles').glob('*.yaml')
                  if p.stem != 'base')


def _read_chain(name, config_dir, seen=None):
    """Devolve a cadeia de heranca, da raiz ate o perfil pedido."""
    seen = seen or []
    if name in seen:
        raise ProfileError(f'heranca circular de perfil: {" -> ".join(seen + [name])}')
    path = Path(config_dir) / 'profiles' / f'{name}.yaml'
    if not path.is_file():
        raise ProfileError(f'perfil inexistente: {name} ({path})')
    data = read_yaml(path)
    parent = data.pop('extends', None)
    chain = _read_chain(parent, config_dir, seen + [name]) if parent else []
    return chain + [(name, data)]


def _merge(base, override):
    out = copy.deepcopy(base)
    for section, values in override.items():
        if isinstance(values, dict) and isinstance(out.get(section), dict):
            out[section].update(values)
        else:
            out[section] = values
    return out


def _applies(spec, target):
    return target in spec.get('targets', ['sim', 'hardware'])


def _section_applies(spec, target):
    return target in spec.get('_targets', ['sim', 'hardware'])


def _check_value(errors, path, spec, value):
    expected = TYPES.get(spec['type'])
    if expected is bool:
        if not isinstance(value, bool):
            errors.append(f'{path}: esperado bool, veio {type(value).__name__}')
            return
    elif expected is float:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f'{path}: esperado float, veio {type(value).__name__}')
            return
        value = float(value)
    elif expected is int:
        if isinstance(value, bool) or not isinstance(value, int):
            errors.append(f'{path}: esperado int, veio {type(value).__name__}')
            return
    elif not isinstance(value, str):
        errors.append(f'{path}: esperado str, veio {type(value).__name__}')
        return
    if expected in (int, float) and not math.isfinite(value):
        errors.append(f'{path}: valor nao finito')
        return
    if 'choices' in spec and value not in spec['choices']:
        errors.append(f'{path}: {value!r} fora de {spec["choices"]}')
    if 'min' in spec and value < spec['min']:
        errors.append(f'{path}: {value} abaixo do minimo {spec["min"]}')
    if 'max' in spec and value > spec['max']:
        errors.append(f'{path}: {value} acima do maximo {spec["max"]}')


def validate(profile, schema):
    """Devolve a lista de problemas; vazia quer dizer perfil valido."""
    errors = []
    target = profile.get('target')
    if target not in ('sim', 'hardware'):
        return [f'target: esperado "sim" ou "hardware", veio {target!r}']

    for section, values in profile.items():
        if section == 'target':
            continue
        if section not in schema:
            hints = [REMOVED.get(f'{section}.{key}') or RENAMED.get(f'{section}.{key}')
                     for key in values] if isinstance(values, dict) else []
            hints = [hint for hint in hints if hint]
            errors.append(f'{section}: secao desconhecida' +
                          (f' ({"; ".join(hints)})' if hints else ''))
            continue
        if not isinstance(values, dict):
            errors.append(f'{section}: esperado um mapeamento')
            continue
        specs = schema[section]
        if not _section_applies(specs, target):
            errors.append(f'{section}: nao se aplica a target={target}')
            continue
        for key, value in values.items():
            path = f'{section}.{key}'
            if key not in specs or key.startswith('_'):
                hint = RENAMED.get(path) or REMOVED.get(path)
                errors.append(f'{path}: parametro desconhecido' +
                              (f' ({hint})' if hint else ''))
                continue
            if not _applies(specs[key], target):
                errors.append(f'{path}: nao se aplica a target={target}')
                continue
            _check_value(errors, path, specs[key], value)

    for section, specs in schema.items():
        if not _section_applies(specs, target):
            continue
        if section not in profile:
            errors.append(f'{section}: secao obrigatoria ausente')
            continue
        for key, spec in specs.items():
            if key.startswith('_') or not _applies(spec, target):
                continue
            if key not in profile[section]:
                errors.append(f'{section}.{key}: parametro obrigatorio ausente')
    if not errors:
        if profile['launch']['localization_provider'] == 'sitl_gps':
            if target != 'sim' or profile['launch']['localization_mode'] != 'local':
                errors.append('sitl_gps permitido somente em simulacao local, nunca hardware/mapping')
        for section, pairs in [('sensors', [('range_min','range_max')]),
                               ('health_supervisor', [('degraded_covariance','max_covariance')])]:
            for low, high in pairs:
                if section in profile and profile[section][low] >= profile[section][high]:
                    errors.append(f'{section}.{low} deve ser menor que {high}')
        if profile['safety_shield']['radius'] < profile['vehicle']['envelope_width']/2:
            errors.append('safety_shield.radius menor que envelope/2')
        if profile['launch']['use_sim_time'] != (target == 'sim'):
            errors.append('use_sim_time deve corresponder ao target')
        # A cadeia da Missao 1 anda por bastao: cada comportamento so tem de
        # quem receber o veiculo se o anterior sobe e entrega (handover).
        launch = profile['launch']
        if launch['bar_under'] and not (launch['bar_cross'] and profile['bar_cross']['handover']):
            errors.append('launch.bar_under exige launch.bar_cross com bar_cross.handover: true')
        if launch['tube_pass'] and not (launch['bar_under'] and profile['bar_under']['handover']):
            errors.append('launch.tube_pass exige launch.bar_under com bar_under.handover: true')
        if launch['hotbox_release'] and not launch['thermal_detection']:
            errors.append('launch.hotbox_release exige launch.thermal_detection')
        if launch['precision_land'] and not (launch['course_entry'] and launch['hotbox_seek']
                                             and profile['hotbox_seek']['handover']):
            errors.append('launch.precision_land exige launch.course_entry, launch.hotbox_seek '
                          'e hotbox_seek.handover: true')
        if profile['hotbox_seek']['handover'] and not launch['precision_land']:
            errors.append('hotbox_seek.handover: true exige launch.precision_land: '
                          'sem sucessor o veiculo fica sem proposta depois do cone')
        if launch['hotbox_seek'] and not (launch['window_traverse']
                                          and launch['thermal_detection']
                                          and launch['hotbox_release']):
            errors.append('launch.hotbox_seek exige launch.window_traverse, '
                          'launch.thermal_detection e launch.hotbox_release')
        if profile['perception']['blue_h_min'] >= profile['perception']['blue_h_max']:
            errors.append('perception.blue_h_min deve ser menor que blue_h_max')
        if profile['perception']['min_depth'] >= profile['perception']['max_depth']:
            errors.append('perception.min_depth deve ser menor que max_depth')
        if not (profile['perception']['min_depth'] < profile['perception']['gate_depth']
                <= profile['perception']['max_depth']):
            errors.append('perception.gate_depth deve ficar entre min_depth e max_depth')
        if profile['perception']['red_h_low_max'] >= profile['perception']['red_h_high_min']:
            errors.append('perception.red_h_low_max deve ser menor que red_h_high_min')
        if profile['hotbox_release']['min_release_height'] >= \
                profile['hotbox_release']['max_release_height']:
            errors.append('hotbox_release.min_release_height deve ser menor que max_release_height')
        if target == 'sim':
            if profile['stereo_depth']['disparities'] % 16:
                errors.append('stereo_depth.disparities deve ser multiplo de 16')
            if profile['stereo_depth']['block_size'] % 2 != 1:
                errors.append('stereo_depth.block_size deve ser impar')
    return errors


def unknown_keys(profile, schema):
    """Chaves que o schema nao conhece, com a dica da tabela de migracao.

    Roda antes da poda por target: uma chave inventada tem de doer mesmo que
    a poda fosse remove-la em silencio depois.
    """
    errors = []
    for section, values in profile.items():
        if section == 'target':
            continue
        if section not in schema:
            hints = [REMOVED.get(f'{section}.{key}') or RENAMED.get(f'{section}.{key}')
                     for key in values] if isinstance(values, dict) else []
            hints = [hint for hint in hints if hint]
            errors.append(f'{section}: secao desconhecida' +
                          (f' ({"; ".join(hints)})' if hints else ''))
            continue
        if not isinstance(values, dict):
            continue
        for key in values:
            path = f'{section}.{key}'
            if key.startswith('_') or key not in schema[section]:
                hint = RENAMED.get(path) or REMOVED.get(path)
                errors.append(f'{path}: parametro desconhecido' +
                              (f' ({hint})' if hint else ''))
    return errors


def _prune(profile, schema, target):
    """Remove o que a heranca trouxe mas nao se aplica a este target."""
    out = {'target': target}
    for section, specs in schema.items():
        if not _section_applies(specs, target) or section not in profile:
            continue
        out[section] = {k: v for k, v in profile[section].items()
                        if k in specs and _applies(specs[k], target)}
    return out


def load(name, config_dir):
    """Resolve heranca, valida e devolve o perfil completo."""
    schema = load_schema(config_dir)
    chain = _read_chain(name, config_dir)
    target = chain[-1][1].get('target', chain[0][1].get('target'))

    own_errors = []
    for profile_name, data in chain:
        if profile_name != name:
            continue
        for section, values in data.items():
            if section == 'target' or not isinstance(values, dict):
                continue
            specs = schema.get(section, {})
            if section in schema and not _section_applies(specs, target):
                own_errors.append(
                    f'{name}: secao {section} nao se aplica a target={target}')
                continue
            for key in values:
                if key in specs and not _applies(specs[key], target):
                    own_errors.append(
                        f'{name}: {section}.{key} nao se aplica a target={target}')
    if own_errors:
        raise ProfileError(f'perfil {name} invalido:\n  ' + '\n  '.join(own_errors))

    merged = {}
    for _, data in chain:
        merged = _merge(merged, data)
    merged['target'] = target

    stray = unknown_keys(merged, schema)
    if stray:
        raise ProfileError(f'perfil {name} invalido:\n  ' + '\n  '.join(stray))
    resolved = _prune(merged, schema, target)

    errors = validate(resolved, schema)
    if errors:
        raise ProfileError(f'perfil {name} invalido:\n  ' + '\n  '.join(errors))
    return resolved


def ros_parameters(profile, schema, section):
    """Parametros ROS de uma secao, ja com o tipo que o rclpy espera."""
    specs = schema[section]
    if specs.get('_kind') != 'ros':
        raise ProfileError(f'{section} nao e uma secao de parametros ROS')
    out = {}
    for key, value in profile.get(section, {}).items():
        out[key] = float(value) if specs[key]['type'] == 'float' else value
    return out


def main():
    import argparse
    import json
    import sys
    parser = argparse.ArgumentParser(description='Valida e resolve perfis.')
    parser.add_argument('profile', nargs='?', help='nome do perfil')
    parser.add_argument('--config-dir', required=True)
    parser.add_argument('--list', action='store_true', help='lista os perfis')
    parser.add_argument('--all', action='store_true', help='valida todos os perfis')
    parser.add_argument('--out', help='grava o perfil resolvido neste arquivo')
    args = parser.parse_args()

    if args.list:
        print('\n'.join(available(args.config_dir)))
        return 0
    names = available(args.config_dir) if args.all else [args.profile]
    if names == [None]:
        parser.error('informe um perfil, --list ou --all')
    failures = 0
    for name in names:
        try:
            resolved = load(name, args.config_dir)
        except ProfileError as error:
            print(f'FAIL {name}: {error}', file=sys.stderr)
            failures += 1
            continue
        if args.all:
            print(f'ok   {name}')
        elif args.out:
            Path(args.out).write_text(yaml.safe_dump(resolved, sort_keys=True))
        else:
            print(json.dumps(resolved, indent=2, sort_keys=True))
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
