#!/usr/bin/env python3
"""Gera docs/configuration.md a partir do schema e dos perfis versionados.

A tabela de parametros e longa e muda junto com o codigo. Mantida a mao, ela
divergiria dos perfis em uma semana — e uma documentacao de parametro que
mente e pior que nenhuma. Aqui ela e derivada da mesma fonte que o launch le,
e tests/unit/test_configuration_doc.py falha se o arquivo estiver desatualizado.

Uso: python3 tools/make_configuration_doc.py [--check]
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'src' / 'imav_bringup' / 'config'
OUTPUT = ROOT / 'docs' / 'configuration.md'
sys.path.insert(0, str(ROOT / 'src' / 'imav_bringup'))

HEADER = """# Configuração

**Arquivo gerado.** Editar `tools/make_configuration_doc.py`, o
`config/schema.yaml` ou os perfis, e rodar:

    python3 tools/make_configuration_doc.py

Todo parâmetro público do projeto está aqui. Um valor que não aparece nesta
tabela não é configurável: ou é constante interna, ou não existe.

## Como a configuração é resolvida

Existe **uma** fonte de valor por parâmetro, e é o perfil:

    config/profiles/base.yaml        valores completos, todos os parâmetros
      └─ sim_cuvslam, sim_smoke, sim_precision, sim_mapping, sim_fidelity
         hardware_zed_vio, hardware_cuvslam, hardware_precision, hardware_bench
           └─ sim_faults  (herda de sim_precision)

Um perfil filho declara `extends:` e escreve **só o que muda**. O
`sim.launch.py` resolve a herança, valida contra o schema e grava o resultado
em `artifacts/runs/<id>/profile_resolved.yaml`. É esse arquivo — e não o perfil
do repositório — que diz o que aquela execução usou.

Não há default de algoritmo no código do nó nem em argumento de launch. Os nós
declaram os parâmetros como `read_only`: mudar um valor exige mudar o perfil,
que fica versionado e gravado no run.

## Validação

O carregador recusa, com erro e sem subir nada:

- parâmetro que o schema não conhece (com a dica da tabela de migração);
- valor fora da faixa `min`/`max` ou fora de `choices`;
- tipo errado (`int` onde se espera `float`, etc.);
- chave duplicada no YAML — o `yaml.safe_load` normal deixaria a última vencer;
- seção obrigatória ausente no perfil resolvido;
- seção de simulação num perfil `target: hardware`;
- herança circular.

Para validar todos de uma vez sem subir nada:

    ros2 run imav_bringup imav_profile --config-dir src/imav_bringup/config --all

## Argumentos de launch

`sim.launch.py` expõe só argumentos de alto nível, e todos os que sobrescrevem
o perfil ficam registrados em `artifacts/runs/<id>/overrides.json`:

| argumento | efeito |
|---|---|
| `profile` | qual perfil carregar |
| `run_dir` | onde gravar perfil resolvido, modelo gerado e logs |
| `gui` | sobrescreve `launch.gui` |
| `world` | sobrescreve `launch.world` |
| `localization_mode` | sobrescreve `launch.localization_mode` |
| `mission` | sobrescreve `launch.mission` |
| `use_sim_time` | sobrescreve `launch.use_sim_time` |

Qualquer outro valor é chave de perfil, por decisão de arquitetura
([ADR 0003](adr/0003-perfis-yaml-como-fonte-de-configuracao.md)).
"""


def main():
    from imav_bringup import profiles
    schema = profiles.load_schema(CONFIG)
    names = profiles.available(CONFIG)
    resolved = {name: profiles.load(name, CONFIG) for name in names}
    base = profiles.read_yaml(CONFIG / 'profiles' / 'base.yaml')

    lines = [HEADER, '## Parâmetros', '']
    for section, specs in schema.items():
        owner = specs.get('_owner', '—')
        kind = {'ros': 'parâmetro ROS', 'launch': 'lido pelo launch',
                'sdf': 'entra no SDF gerado'}.get(specs.get('_kind'), '—')
        targets = ', '.join(specs.get('_targets', ['sim', 'hardware']))
        lines += [f'### `{section}`', '',
                  f'Proprietário: `{owner}` · {kind} · aplica-se a: {targets}', '',
                  '| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |',
                  '|---|---|---|---|---|---|---|---|']
        for key, spec in specs.items():
            if key.startswith('_'):
                continue
            default = base.get(section, {}).get(key, '—')
            if 'choices' in spec:
                domain = ' \\| '.join(f'`{c}`' if c != '' else "`''`"
                                     for c in spec['choices'])
            elif 'min' in spec:
                domain = f'{spec["min"]} … {spec["max"]}'
            else:
                domain = '`true` \\| `false`' if spec['type'] == 'bool' else '—'
            changed = sorted(name for name, profile in resolved.items()
                             if section in profile
                             and profile[section].get(key) != default)
            lines.append(
                f'| `{section}.{key}` | {spec["unit"]} | {spec["meaning"]} | '
                f'`{default}` | {domain} | '
                f'{", ".join(f"`{c}`" for c in changed) or "—"} | '
                f'{spec["safety"]} | {spec["evidence"]} |')
        lines.append('')

    lines += ['## Perfis', '',
              '| perfil | alvo | herda de | para que serve |', '|---|---|---|---|']
    purpose = {
        'sim_cuvslam': 'cuVSLAM com estéreo retificada e IMU; perfil explícito de simulação',
        'sim_smoke': 'sensores mais leves; provider continua cuVSLAM',
        'sim_precision': 'referência de navegação fina: LiDAR a 0,25° e 20 Hz',
        'sim_mapping': 'grava banco RTAB-Map no diretório do run; nunca altera `maps/arena.db`',
        'sim_faults': 'degradação determinística sobre `sim_precision`',
        'sim_fidelity': 'ZED Mini em 1280×720 a 60 Hz; caro, para comparar odometria',
        'hardware_zed_vio': 'baseline ZED SDK VIO GEN_3',
        'hardware_cuvslam': 'candidato Isaac ROS release-3.2 para o benchmark',
        'hardware_precision': 'padrão provisório em ZED SDK até o benchmark promover cuVSLAM',
        'hardware_bench': 'bancada com o drone real usando o baseline ZED SDK',
        'sim_rtabmap_legacy': 'comparação temporária; fora do fluxo padrão',
        'sim_validation': 'integração isolada: portas e instância próprias, para rodar '
                          'junto de outra sessão sem disputar recurso',
    }
    for name in names:
        raw = profiles.read_yaml(CONFIG / 'profiles' / f'{name}.yaml')
        lines.append(f'| `{name}` | {resolved[name]["target"]} | '
                     f'`{raw.get("extends", "—")}` | {purpose.get(name, "—")} |')
    lines += ['', '## Migração de nomes', '',
              'Nome antigo usado num perfil produz erro citando o substituto.', '',
              '| nome antigo | situação |', '|---|---|']
    for old, new in sorted(profiles.RENAMED.items()):
        lines.append(f'| `{old}` | renomeado para `{new}` |')
    for old, why in sorted(profiles.REMOVED.items()):
        lines.append(f'| `{old}` | {why} |')
    lines.append('')

    text = '\n'.join(lines)
    if '--check' in sys.argv:
        current = OUTPUT.read_text() if OUTPUT.is_file() else ''
        if current != text:
            print('docs/configuration.md desatualizado; rode '
                  'python3 tools/make_configuration_doc.py', file=sys.stderr)
            return 1
        return 0
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(text)
    print(f'{OUTPUT}: {len(text.splitlines())} linhas')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
