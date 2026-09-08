# Auditoria antes da correção de odometria

Registro feito antes da reversão semântica seletiva solicitada em 6 de setembro
de 2026. Nenhuma restauração ampla do Git será usada.

## Estado do ambiente

- Host x86_64, Ubuntu 22.04.5, ROS 2 Humble e 16 GB de RAM.
- Não é uma Jetson; JetPack e `/proc/device-tree/model` não estão disponíveis.
- ZED SDK, `zed-ros2-wrapper` e Isaac ROS Visual SLAM não estão instalados.
- RTAB-Map ROS está instalado, mas isso não o torna a odometria final.
- O usuário informou que o hardware de voo é uma Jetson Orin Nano de 8 GB.
  A versão do JetPack não é observável neste host; `tools/imav doctor` deve
  registrá-la na Jetson e só aceitar cuVSLAM 3.2 com Humble + JetPack 6.1/6.2.
- `maps/arena.db` já estava modificado antes desta correção e será preservado.
- O arquivo local disponível é `Rulebook_IMAV2026_V3.pdf`; V4 e
  `graphify-out/` não estão presentes neste checkout.

## Mudanças válidas a preservar

- Separação em `imav_bringup`, `imav_sim`, `imav_localization`,
  `imav_autonomy`, `imav_gazebo_plugins` e `vendor/ardupilot_msgs`.
- `tools/imav`, execução registrada, encerramento por identidade do run,
  perfis YAML, schema, smoke test e documentação curta.
- Cadeia única de comando, sensores, mundos de precisão, fault injection,
  arquivo de versões e código experimental fora do build.
- Proteções já adicionadas contra mapa sobrescrito, dados não finitos, TTL
  perdido e processos órfãos.

## Mudanças relacionadas ao RTAB-Map a corrigir

- `localization.launch.py` inicia `rtabmap_odom/stereo_odometry` como produtor
  obrigatório de `/localization/odom`.
- `vision_pose_bridge` ainda tem nome e textos ligados à decisão anterior.
- Perfis não têm `localization_provider`; RTAB-Map aparece como requisito do
  quick start e da saúde do sistema.
- O launch de mapping mistura odometria local e SLAM global.
- Diagramas, inventário, troubleshooting, smoke test e testes estáticos ainda
  descrevem StereoOdometry como fonte de voo.

## Arquivos novos ainda não rastreados

No início desta correção, `git ls-files --others --exclude-standard` listou:

- `AGENTS.md`, `config/local.env.example`, `dependencies/*`;
- `docs/adr/*`, `docs/*.md`, `docs/archive/{README,audit_initial}.md`;
- os quatro novos pacotes Python em `src/`, seus launches, perfis, modelos e
  mundos gerados;
- `tests/*`, `tools/*` e `vendor/ardupilot_msgs/UPSTREAM.md`;
- `Rulebook_IMAV2026_V3.pdf`, que não será apagado nem sobrescrito;
- `config/local.env.sobrescrito-pelo-exemplo`, que não será alterado.

A listagem completa permanece recuperável pelo comando acima e no estado do
Git registrado nos artefatos da auditoria anterior.

## Classificação após a correção

| ocorrência | classificação | decisão |
|---|---|---|
| `rtabmap_mapping.launch.py`, schema e docs | permitido | mapping/loop closure consome `/localization/odom` |
| `rtabmap_legacy.launch.py`, perfil legacy e benchmark | legacy | comparação temporária, nunca perfil padrão |
| `/rtabmap/odom` no smoke | permitido | checagem explícita de ausência de publisher operacional |
| nomes antigos em `profiles.REMOVED`, migration e inventário | histórico | produzem erro de migração explicativo |
| `docs/archive/` e `archive/legacy/` | legacy | fora da documentação operacional e do build |
| `dependencies/versions.yaml` e `doctor` | permitido | RTAB-Map opcional, não requisito da VIO |

Não permanece dependência direta de `/rtabmap/odom` na composição, no adapter,
na ponte ExternalNav, na autonomia ou nos perfis padrão.
