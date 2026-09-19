# Migração da estrutura antiga

O que era `src/indoor_mission` + `scripts/` + `worlds/` + `models/` virou cinco
pacotes com dono definido. Este documento é o mapa: onde cada coisa foi parar,
e o que deixou de existir.

## Comandos

| antes | agora |
|---|---|
| cinco terminais (Gazebo, SITL, agente, localização, bridge, missão) | `./tools/imav sim` |
| `source scripts/setup_env.sh` | nada, para rodar a pilha; `./tools/imav shell` ou `source <(./tools/imav env)` para inspecionar na mão |
| `scripts/run_gazebo.sh` | `imav_bringup/sim.launch.py` |
| `scripts/run_sitl.sh` | idem (o SITL é composto pelo mesmo launch) |
| `python3 scripts/set_ekf_origin.py` | `ros2 run imav_bringup set_ekf_origin --instance N` |
| `ros2 launch indoor_mission vision_bridge.launch.py` | `external_nav_bridge`, incluído em `localization.launch.py` |
| `ros2 launch indoor_mission rtabmap_localization.launch.py` | removido do fluxo de voo; provider VIO selecionado por perfil |
| `ros2 launch indoor_mission rtabmap_mapping.launch.py` | `localization_mode: mapping`, consumidor de `/localization/odom` |
| `ros2 launch indoor_mission mission.launch.py` | não existe; ver "Comportamentos" |
| variáveis no `~/.bashrc` | `config/local.env` |

### O `.bashrc` pode ser limpo

A migração tirou do `.bashrc` tudo que era deste projeto:
`GAZEBO_MODEL_PATH`, `GAZEBO_PLUGIN_PATH`, `GAZEBO_RESOURCE_PATH`,
`ARDUPILOT_*`, `ROS_DOMAIN_ID` e o `source` do overlay. O `sim.launch.py`
monta as variáveis do Gazebo por execução, a partir do `config/local.env`, e
não depende de como o seu terminal estava configurado.

`tests/unit/test_architecture_invariants.py` falha se um caminho `/home/...`
voltar a aparecer em arquivo versionado.

## Arquivos

| antes | agora |
|---|---|
| `src/indoor_mission/indoor_mission/vision_pose_bridge.py` | `imav_localization/external_nav_bridge.py` |
| `src/ardupilot_msgs/` | `vendor/ardupilot_msgs/` |
| `worlds/`, `models/` | `src/imav_sim/{worlds,models}/` |
| `scripts/make_hall_textures.py` | `src/imav_sim/tools/` |
| `scripts/set_ekf_origin.py` | `src/imav_bringup/imav_bringup/` |
| `config/ek3_external_nav.parm` | `src/imav_bringup/config/ardupilot/` |
| `models/iris_with_depth_cam/` | **arquivado**; substituído pelo modelo gerado |
| `config/bad_tune.parm`, `config/joysticks/` | `archive/legacy/config/` |
| `TUTORIAL_LAUNCH.md`, `HISTORICO_SESSAO.md`, `NAVEGACAO_PONTO_A_PONTO.md` | `docs/archive/` |

## Comportamentos arquivados

`gate_mission`, `blue_gate_traverse`, `blue_gate_detector` e
`point_to_point_nav` estão em `archive/legacy/`, fora do build do colcon
([ADR 0006](adr/0006-tratamento-de-codigo-legacy.md)).

Nenhum deles foi apagado, e nenhum foi declarado morto. O motivo de saírem do
caminho ativo é único: **os três primeiros publicavam direto em `/ap/cmd_vel`**,
o que é exatamente a invariante que a nova arquitetura protege. Promover
qualquer um exige publicar proposta com TTL em `/autonomy/proposals/*` e ter
teste de comportamento.

O `iris_with_depth_cam` saiu por outro motivo: virou duplicata. O drone agora
é gerado por `imav_sim.model_builder` a partir do perfil, e uma cópia estática
divergiria dos parâmetros de sensor na primeira mudança.

## Tópicos

| antes | agora |
|---|---|
| `/rtabmap/odom` | removido do fluxo operacional; `/localization/odom` vem do adapter do provider selecionado |
| qualquer nó → `/ap/cmd_vel` | só `vehicle_command_bridge` |
| — | `/scan`, `/range/down` (sensores novos) |
| — | `/autonomy/proposals/*`, `/autonomy/cmd_selected`, `/autonomy/cmd_safe` |
| — | `/autonomy/state`, `/autonomy/health` |
| — | `/sim/raw/*` (só quando há injeção de falhas) |

`/ap/tf` continua com o mesmo significado e agora é produzido por
`external_nav_bridge`. A
diferença é que agora **um único launch** o sobe: o tutorial antigo mandava
rodar `vision_bridge.launch.py` separado, e o `mission.launch.py` subia o
mesmo nó de novo — duas instâncias publicando no mesmo `/ap/tf`.

## Parâmetros

Dezenas de parâmetros de comportamento saíram junto com os nós que os
declaravam (`dist_aproximacao`, `kp_lateral`, `hsv_low`, `goal_x`, `robot_radius`,
…). Eles não foram renomeados: **não existem**, porque o nó que os lia está
arquivado. Voltam junto com o comportamento, se ele for promovido.

Os que sobreviveram e mudaram de nome estão na tabela de migração em
[configuration.md](configuration.md#migração-de-nomes). Usar um nome antigo num
perfil produz erro citando o substituto, em vez de ser ignorado em silêncio.

Mudanças de valor que **não** são renomeação:

| parâmetro | antes | agora | porquê |
|---|---|---|---|
| limite de yaw | `0.35` fixo no código | `safety_shield.max_yaw_rate` | era constante escondida em dois nós |
| norma mínima do quaternion | `0.9` fixo no código | `external_nav_bridge.min_quaternion_norm` | é um limiar de rejeição, deve ser visível |
| covariância de perda | `9999.0` fixo no código | `external_nav_bridge.max_covariance` | idem |

## Parâmetros renomeados ou removidos (ADR 0022)

O validador de perfis reconhece o nome antigo só para apontar o novo
(`profiles.RENAMED` / `profiles.REMOVED`).

| antes | agora | porquê |
|---|---|---|
| `hotbox_seek.box_ahead_m` | `hotbox_seek.circle_ahead_m` | as caixas ficam ao acaso num círculo de 3 m; a busca varre o círculo |
| `hotbox_seek.row_lateral_m` | `hotbox_seek.circle_lateral_m` | idem |
| `hotbox_seek.box_spacing_m` | removido; `hotbox_seek.sweep_spacing_m` é o passo da varredura | não há fileira |
| `hotbox_seek.boxes` | removido | a varredura cobre o círculo inteiro, não conta caixas |

## O que ainda não migrou

- **Hardware VIO não foi executado nesta máquina.** `hardware.launch.py` e os
  perfis existem, mas JetPack, ZED SDK e Isaac ROS precisam ser verificados na
  Jetson antes de voo.
- **Missão.** `launch.mission` só aceita `none`.
- **`install/indoor_mission/`** continua no disco de builds antigos; não é
  usado por nada da estrutura nova.
