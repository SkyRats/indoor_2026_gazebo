# Inventário de código

Classificação de todo componente do repositório: o que está no fluxo padrão, o
que está arquivado e por quê.

A evidência veio de `setup.py`/`entry_points`, imports e AST, launch files,
testes, documentação e contratos de tópico — **não** de busca textual, que não
enxerga carregamento dinâmico do ROS nem plugin declarado em SDF.

Classificações: **ACTIVE** (fluxo padrão) · **EXPERIMENTAL** (útil, fora do
fluxo) · **LEGACY** (substituído, mantido) · **DEAD** (sem chamador, entry
point, launch, teste ou propósito) · **DUPLICATE** (responsabilidade já
atendida por outro).

## Componentes ativos

Todo item abaixo tem dono único, entry point ou launch que o inicia, e teste.

### `imav_bringup` — composição

| arquivo | executável | responsabilidade | inicia | publica | consome | testes |
|---|---|---|---|---|---|---|
| `launch/sim.launch.py` | — | única composição da simulação | `tools/imav sim` | — | — | `test_launch_files.py` |
| `launch/smoke.launch.py` | — | inclui `sim.launch.py` + verificação | `tools/imav test smoke` | — | — | `test_launch_files.py` |
| `launch/hardware.launch.py` | — | composição de hardware com contratos iguais à simulação | operador | — | — | `test_launch_files.py` |
| `imav_bringup/profiles.py` | `imav_profile` | carrega, funde e valida perfis | launch e CLI | — | — | `test_profiles.py` (13 casos) |
| `imav_bringup/wait_for.py` | `wait_for` | portão por condição observável | `sim.launch.py` | — | tópico pedido | via smoke |
| `imav_bringup/smoke_check.py` | `smoke_check` | saúde, unicidade de odometria/TF/bridges e relatório | `smoke.launch.py` | — | todos os tópicos obrigatórios | via smoke |
| `imav_bringup/set_ekf_origin.py` | `set_ekf_origin` | `SET_GPS_GLOBAL_ORIGIN` sem GPS | operador | MAVLink | MAVLink | — |
| `config/schema.yaml` | — | contrato de todo parâmetro público | `profiles.py` | — | — | `test_configuration_doc.py` |
| `config/profiles/*.yaml` | — | valores por cenário | `profiles.py` | — | — | `test_profiles.py` |
| `config/ardupilot/ek3_external_nav.parm` | — | EKF3 por visão, sem GPS | `sim.launch.py` | — | — | `test_frames_match_model.py` |

### `imav_sim` — simulação

| arquivo | executável | responsabilidade | inicia | publica | testes |
|---|---|---|---|---|---|
| `imav_sim/model_builder.py` | `build_sim_model` | gera o SDF do drone a partir do perfil | `sim.launch.py` | — | `test_model_builder.py` (9 casos) |
| `imav_sim/fault_injection.py` | `fault_injection` | degradação determinística antes do contrato canônico | `sim.launch.py`, só com falha no perfil | `/scan`, `/range/down`, `/localization/backend/odom`, olho direito | `test_safety_regressions.py` |
| `imav_sim/thermal_scene.py`, `thermal_camera.py` | `thermal_camera_sim` | backend radiométrico simulado; consome exclusivamente `/model_states` dentro do simulador | `sim.launch.py` | `/thermal/image_raw`, `/thermal/camera_info`, `/thermal/status` | `test_thermal_camera.py` |
| `templates/iris_imav.sdf.in` | — | drone: ZED estéreo, câmera inferior, rangefinder (sem LiDAR desde o ADR 0020) | `model_builder` | — | `test_model_builder.py`, `test_frames_match_model.py` |
| `worlds/*.world` | — | arena V3 + seis cenários de bancada | `sim.launch.py` | — | `test_worlds.py` (10 casos) |
| `models/imav2026_arena`, `indoor_hall`, `landing_platform`, `aruco_gate`, `imav_iris_small`, `payload_cone` | — | geometria da arena, do drone e da carga | worlds/model builder | — | `test_worlds.py`, `test_hotbox_release.py` |
| `imav_sim/arena_builder.py` + `config/imav2026_arena.yaml` | `build_arena_model` | gera a arena do Rulebook V5 a partir das cotas em mm; sorteia as caixas do hot spot por semente ([rulebook_v5_arena.md](rulebook_v5_arena.md)) | `sim.launch.py` (por execução) e manual (modelo versionado) | `<run_dir>/models/imav2026_arena/` | `test_arena_builder.py`, `test_arena_mission1.py` |
| `tools/make_precision_worlds.py` | — | gera os mundos de bancada | manual | — | `test_worlds.py` |
| `tools/make_hall_textures.py` | — | gera as texturas do hall | manual | — | — |

### `imav_localization` — localização

| arquivo | executável | responsabilidade | publica | consome | testes |
|---|---|---|---|---|---|
| `launch/localization.launch.py` | — | seleciona exatamente um backend | — | — | `test_architecture_invariants.py` |
| `launch/cuvslam.launch.py` | — | cuVSLAM 3.2 com estéreo e IMU | tópico interno | imagens, CameraInfo, IMU | contrato estático; hardware não executado |
| `launch/zed_sdk.launch.py` | — | fallback/baseline ZED SDK GEN_3 | odom nativa interna | ZED Mini | contrato estático; hardware não executado |
| `launch/zed_sensors.launch.py` | — | ZED como sensores, tracking desligado para cuVSLAM | imagens e IMU | hardware | contrato estático; hardware não executado |
| `launch/rtabmap_mapping.launch.py` | — | mapeamento/global opcional | `map -> odom` | `/localization/odom`, estéreo | `test_safety_regressions.py` |
| `launch/rtabmap_legacy.launch.py` | — | baseline temporária de benchmark | tópico interno | estéreo e IMU | `sim_rtabmap_legacy`; fora do padrão |
| `launch/frames.launch.py` | — | extrínsecas estáticas dos sensores | `/tf_static` | — | `test_frames_match_model.py` |
| `imav_localization/odometry_adapter.py` | `odometry_adapter` | único produtor canônico e de `odom -> base_link` | `/localization/odom`, `/localization/status`, `/tf` | tópico interno do backend | unitários + smoke |
| `imav_localization/external_nav_bridge.py` | `external_nav_bridge` | valida odometria e é o único produtor de `/ap/tf` | `/ap/tf`, diagnóstico | `/localization/odom`, `/localization/status` | `test_safety_regressions.py`, smoke |

### `imav_autonomy` — cadeia de comando

| arquivo | executável | responsabilidade | publica | consome | testes |
|---|---|---|---|---|---|
| `launch/autonomy.launch.py` | — | sobe a cadeia, uma vez | — | — | `test_launch_files.py` |
| `imav_autonomy/runtime.py` | — | adaptadores ROS dos quatro nós | — | — | `test_safety_regressions.py` |
| `command_arbiter.py` | `command_arbiter` | escolhe proposta por prioridade | `/autonomy/cmd_selected` | `/autonomy/proposals/*` | `test_command_contract.py` |
| `safety_shield.py` | `safety_shield` | veta por frenagem e limites | `/autonomy/cmd_safe` | `/autonomy/cmd_selected`, `/scan`, odometria | `test_braking_model.py` |
| `vehicle_command_bridge.py` | `vehicle_command_bridge` | **único** produtor de `/ap/cmd_vel` | `/ap/cmd_vel` | `/autonomy/cmd_safe` | `test_architecture_invariants.py` |
| `health_supervisor.py` | `health_supervisor` | estado do sistema | `/autonomy/state`, `/autonomy/health` | todos os obrigatórios | via smoke |
| `vehicle/contracts.py` | — | formato da proposta (JSON v1) | — | — | `test_command_contract.py` (13 casos) |
| `safety/braking_model.py` | — | distância de parada e folga | — | — | `test_braking_model.py` (7 casos) |
| `safety/temporal_obstacle_filter.py` | — | persistência de obstáculo fino | — | — | `test_temporal_filter.py` (5 casos) |
| `perception/stereo_geometry.py` | — | depth métrico do par estéreo simulado, com consistência L/R | — | — | `test_window_perception.py` |
| `precision/window_traverse.py` | `window_traverse` | **primeiro comportamento**: alinha pelo rumo na imagem e avanca; propoe, nao comanda | `/autonomy/proposals/precision`, `/autonomy/precision/status` | `/perception/passages`, `/autonomy/state` | `test_launch_files.py`, `test_safety_regressions.py`, voo medido |
| `precision/window_traverse_policy.py` | — | maquina de estados pura do `window_traverse` (estagios, dwell, commit, handover); sem rclpy, importada pelo no via mixin | — | — | `test_window_traverse_policy.py`, `test_window_traverse.py` (via `WindowTraverse`) |
| `precision/bar_cross.py` | `bar_cross` | segundo comportamento: sobe por cima da barra vermelha pilotado pelo LiDAR, com a camera so confirmando classe e topo; propoe, nao comanda | `/autonomy/proposals/precision`, `/autonomy/bar/status` | `/perception/bars`, `/autonomy/precision/status`, `/scan`, `/autonomy/state` | `test_bar_cross.py`, `test_bar_cross_policy.py` |
| `precision/bar_cross_policy.py` | — | maquina de estados pura do `bar_cross` (estagios, dwell, consenso 2-de-3 visual/lidar/odom, teto/timeout); sem rclpy, importada pelo no via mixin | — | — | `test_bar_cross_policy.py`, `test_bar_cross.py` (via `BarCross`) |
| `precision/bar_under.py` | `bar_under` | terceiro comportamento: passa por baixo das barras azuis — aproxima pela camera, desce ate odom+LiDAR liberarem, sobe de volta; bastao do `bar_cross`; ADR 0019 | `/autonomy/proposals/precision`, `/autonomy/under/status` | `/perception/bars`, `/autonomy/bar/status`, `/scan`, `/autonomy/state` | `test_bar_under_policy.py`, `test_mission1_handover.py` |
| `precision/tube_pass.py` | `tube_pass` | quarto comportamento: por cima da travessa do quadro de tubos, a esquerda, ao lado do poste de tras — o LiDAR reconhece o par de postes frontais e o de tras, a altura (0.76) vem da cota fixa do rulebook pelo rangefinder, a lateral vai em diagonal de 0.10 a 0.32 do centro; bastao do `bar_under`; rearma a janela; ADR 0019 rev. 4 | `/autonomy/proposals/precision`, `/autonomy/tubes/status` | `/autonomy/under/status`, `/scan`, `/range/down`, `/autonomy/state` | `test_tube_pass_policy.py`, `test_mission1_handover.py` |
| `precision/handover.py` | — | predicados de bastao entre os comportamentos da Missao 1; puro | — | — | `test_mission1_handover.py` |
| `perception/lidar_geometry.py` | — | reta do painel no scan 2D; a guinada que a camera de frente nao ve (ADR 0010) | — | — | `test_window_perception.py` |
| `perception/opening_geometry.py` | — | acha buracos na superficie proxima e rotula a borda por cor (ADR 0009) | — | — | `test_window_perception.py` |
| `perception/window_geometry.py` | — | moldura azul, pose IPPE verificada por depth, associação temporal | — | — | `test_window_perception.py` (8 casos) |
| `perception/depth_scan.py` | `depth_scan` | `/scan` a partir da faixa horizontal da profundidade (ADR 0020); sobe sempre | `/scan` (ou `/sim/raw/scan` com falhas), `/perception/scan/status` | `depth`, `camera_info`, `/tf` | `test_depth_scan.py` |
| `perception/rgbd_nodes.py` | `stereo_depth`, `window_rgbd` | adaptadores ROS da percepção; **não** publica comando | `/perception/depth/*`, `/perception/passages`, `/perception/markers`, `/perception/status` | `rgb`, `depth`, `camera_info`, `confidence`, `scan`, `/tf` | `test_window_perception.py`, run medido |
| `perception/thermal_detector.py` | `thermal_detector` | segmenta regiões quentes somente pela imagem radiométrica, sem importar estado do simulador | `/perception/hot_boxes`, `/perception/thermal/status` | `/thermal/image_raw` | `test_thermal_camera.py` |
| `mission/hotbox_release.py` | `hotbox_release` | guarda a ação discreta do cone: exige uma região quente centralizada, saúde e altura recentes antes de chamar o atuador; não publica movimento | `/autonomy/hotbox/status`, chamada `/payload/release` | `/perception/hot_boxes`, `/thermal/camera_info`, `/range/down`, `/autonomy/state`, `/payload/status` | `test_hotbox_release.py`, ensaio Gazebo |
| `mission/course_entry.py`, `course_entry_policy.py` | `course_entry` | leva o drone da decolagem lateral do Rulebook V5 até diante da janela 1, por odom, e cala (ADR 0022) | `/autonomy/proposals/precision`, `/autonomy/entry/status` | `/ap/status`, `/localization/odom` | `test_course_entry_policy.py` |
| `mission/precision_land.py`, `precision_land_policy.py` | `precision_land` | depois do cone solto, vai ao ArUco lateral mais próximo, centraliza pela câmera inferior descendo dentro de um cone, trava a posição em odom a 0,90 m e desce a 0,35 m; o LAND é de quem voa (ADR 0024); com `target: platform` o alvo é a plataforma móvel (id 1): volta voando de frente, altura pelo tamanho do marcador, velocidade do prato como *feed-forward*, previsão que inverte na ponta do curso, descida final em rampa e, se o prato arfa (modo 2), entrega do toque sincronizada com o prato nivelado — fase medida pela câmera em `mission/platform_tilt.py` (`test_platform_tilt.py`); o corte de motores é de quem voa (ADR 0025); com `platform_strategy: ambush` não persegue: espera parado num ponto do curso vendo o prato de cima e desce cronometrado para o centro dele chegar embaixo (ADR 0026, `test_precision_land_ambush.py`) | `/autonomy/proposals/precision`, `/autonomy/precision_land/status` | `/perception/aruco`, `/autonomy/hotbox_seek/status`, `/autonomy/entry/status`, `/range/down`, `/ap/status`, `/localization/odom` | `test_precision_land_policy.py` |
| `mission/room_inspect.py`, `room_inspect_policy.py` | `room_inspect` | Missão 2: leva o veículo até diante da parede da sala escura, **pede** a travessia do vão azul ao `window_traverse` (que entra como nas janelas do percurso), afasta-se 1 m da parede, gira 180° no lugar, alinha-se pela janela acesa e sai; acende e apaga os LEDs; contagem de bonecos pronta e desligada (`inspect`) (ADR 0027) | `/autonomy/proposals/precision`, `/autonomy/room_inspect/status`, `/room_light/command`, `/mission2/baby_count` | `/autonomy/precision/status`, `/perception/bright_openings`, `/perception/babies`, `/autonomy/entry/status`, `/range/down`, `/ap/status`, `/localization/odom` | `test_room_inspect_policy.py`, `test_mission1_handover.py` |
| `perception/bright_opening_detector.py`, `bright_opening.py` | `bright_opening_detector` | a janela da sala escura vista de DENTRO pela câmera frontal: o único retângulo claro; só observa | `/perception/bright_openings` | câmera esquerda da ZED | `test_bright_opening.py` |
| `perception/baby_detector.py`, `baby_detection.py` | `baby_detector` | bonecos da sala escura na câmera inferior (pele em YCrCb + tamanho físico), atrás de uma interface para um detector treinado; só observa | `/perception/babies`, `/perception/babies/debug` | câmera inferior, `/range/down` | `test_baby_detection.py` |
| `perception/aruco_detector.py`, `aruco_detection.py` | `aruco_detector` | marcadores ArUco 5×5 na câmera inferior; só observa | `/perception/aruco`, `/perception/aruco/status` | `/down_cam/image_raw`, `/down_cam/camera_info` | `test_precision_land_policy.py` |
| `mission/hotbox_seek.py`, `hotbox_seek_policy.py` | `hotbox_seek` | leva o drone da janela 2 à caixa quente: varre o círculo do hot spot em zigue-zague a 1,20 m lendo o detector e centraliza por servo visual; nunca solta (ADR 0022, que supera a visita do ADR 0021) | `/autonomy/proposals/precision`, `/autonomy/hotbox_seek/status` | `/autonomy/precision/status`, `/perception/hot_boxes`, `/autonomy/hotbox/status`, `/range/down`, `/thermal/camera_info`, `/ap/status`, `/localization/odom` | `test_hotbox_seek_policy.py` |
| `perception/arena_raycast.py` | — | geometria da arena por ray-casting 2D; o "esperado" contra o qual `tools/calibrate_scan.py` compara o `/scan` medido, em bancada | — | — | `test_scan_calibration.py` |
| `launch/perception.launch.py` | — | liga sim ou ZED ao mesmo detector | — | — | `test_launch_files.py` |
| `navigation/` | — | **vazio de propósito**; contrato no docstring | — | — | — |

### `imav_gazebo_plugins`

| arquivo | classificação | decisão |
|---|---|---|
| `src/moving_platform_plugin.cc` | ACTIVE | preservado como está; C++/`ament_cmake`, sem chamador textual — o contrato é o `<plugin>` do SDF da plataforma |
| `src/payload_release_plugin.cc` | ACTIVE | backend físico da soltura no Gazebo: `/payload/release` desprende a junta do cone na thread de física e `/payload/status` confirma o estado |

### `vendor/ardupilot_msgs`

Código externo copiado do ArduPilot no commit `cbe0c39d`. **Não se edita à
mão**; procedimento em `vendor/ardupilot_msgs/UPSTREAM.md`.

### Ferramentas de repositório

| arquivo | responsabilidade |
|---|---|
| `tools/imav` | carrega ambiente e delega; única entrada do projeto |
| `tools/imav_cli.py` | `doctor`, `build`, `sim`, `test`, `benchmark`, `status`, `logs`, `console`, `down`, `bootstrap` |
| `tools/make_configuration_doc.py` | gera `docs/configuration.md` do schema |
| `tools/vio_benchmark.py` | valida resultados comparáveis e aplica a regra de promoção; testado por `test_vio_benchmark.py` |
| `tools/measure_cuvslam.py` | mede cadência, sincronismo, tracking e erro relativo contra `/model_states`; experimento `sim_cuvslam_3cam` |
| `tools/measure_window.py` | erro de pose da janela contra a geometria do `imav2026_arena`; ground truth é entrada só do avaliador |
| `tools/capture_dataset.py` | posiciona o drone em varias poses e salva pares estereo para anotacao; teleporte de bancada, nao validacao de voo |
| `tools/label_dataset.py` | rotulador interativo das caixas do dataset; a projecao pre-preenche, a pessoa confere |
| `tools/evaluate_detector.py` | roda o detector sobre o dataset anotado e diz, por quadro, qual portao derrubou; laco de ajuste sem simulacao |
| `tools/calibrate_scan.py` | teleporta o drone em poses conhecidas e compara o `/scan` estereo medido contra o ray-casting esperado da arena (`perception/arena_raycast.py`); mede a qualidade da varredura parada, nao substitui numero de voo |
| `tools/fly_window.py` | ensaio de decolagem/pairado/pouso no SITL; exige saúde inicial, confirmação de voo e altura medida; nunca desarma por temporizador; regressões em `test_fly_window.py` |
| `tools/fly_hotbox.py` | ensaio isolado da Missão 3 (perfil `sim_m3_seek` + `imav2026_hotbox.world`): arma, decola, habilita `hotbox_seek` sem o bastão da janela 2 e mede onde o cone caiu pela verdade do Gazebo; reusa `Flight` de `fly_window.py` e `HOTBOX`/`CONE_LINK` de `fly_mission1.py` |
| `imav_localization/sitl_gps_reference.py` | referência de ensaio GPS a partir de pose/velocidade/fix AP; compensa o desvio de relógio AP↔`/clock` e publica-o em `/localization/backend/status`; entrada do único adapter; sem ground truth nem realimentação ExternalNav; ADR 0013 |

## Arquivados

Em `archive/legacy/`, com `COLCON_IGNORE` — fora do `src/` e fora do build.
Nenhum foi declarado DEAD: estar arquivado é sobre **contrato**, não sobre
qualidade. Critério e caminho de promoção em
[ADR 0006](adr/0006-tratamento-de-codigo-legacy.md).

| componente | classificação | por que saiu do fluxo | substituto |
|---|---|---|---|
| `indoor_mission/gate_mission.py` | EXPERIMENTAL | publicava direto em `/ap/cmd_vel` | proposta `precision` |
| `indoor_mission/blue_gate_traverse.py` | EXPERIMENTAL | idem | proposta `precision` |
| `indoor_mission/blue_gate_detector.py` | EXPERIMENTAL | dezenas de parâmetros sem procedência; percepção sem consumidor | `imav_autonomy/perception` (substituído, ADR 0008) |
| `indoor_mission/point_to_point_nav.py` | EXPERIMENTAL | publicava direto em `/ap/cmd_vel`; A* 2D não é a arquitetura final | `imav_autonomy/navigation` |
| `indoor_mission/mission.launch.py` | LEGACY | subia `vision_pose_bridge` uma segunda vez | `sim.launch.py` |
| `indoor_mission/vision_bridge.launch.py` | LEGACY | o outro lado da mesma duplicação | `localization.launch.py` |
| `indoor_mission/rtabmap_{mapping,localization}.launch.py` | LEGACY | RTAB-Map era produtor primário e podia alimentar `/ap/tf` | mapping global opcional; VIO local canônica |
| `indoor_mission/point_to_point_nav.launch.py` | LEGACY | segue o nó que arquivou | — |
| `indoor_mission/test/test_{copyright,flake8,pep257}.py` | LEGACY | lint do esqueleto `ament`, sem cobertura de comportamento | suíte em `tests/` |
| `indoor_mission/test/test_point_to_point_nav.py` | EXPERIMENTAL | testa o A* arquivado | — |
| `indoor_mission/config/aruco_tracker*.yaml` | LEGACY | configuração de nó que não existe mais | perfis |
| `models/iris_with_depth_cam/` | **DUPLICATE** | o drone passou a ser gerado por perfil; cópia estática divergiria | `templates/iris_imav.sdf.in` |
| `scripts/setup_env.sh` | LEGACY | configuração de ambiente no shell | `config/local.env` + `tools/imav` |
| `scripts/run_gazebo.sh`, `run_sitl.sh` | LEGACY | subiam um processo cada | `sim.launch.py` |
| `config/bad_tune.parm` | EXPERIMENTAL | perfil de drone mal calibrado, usado só pelo `run_sitl.sh` | — |
| `config/joysticks/taranis-opentx.yml` | LEGACY | configuração de MAVProxy, específica de operador | — |

## Removido

| componente | por que era seguro remover |
|---|---|
| `scripts/set_ekf_origin.py` | **promovido**, não apagado: virou `imav_bringup/set_ekf_origin.py` com a instância parametrizada. Manter as duas cópias violaria "nenhuma cópia ativa e outra arquivada", que é testado. |
| `*/__pycache__/*.pyc` | artefato de build versionado por engano |

Nada mais foi apagado. Um componente sem chamador **e** sem entry point **e**
sem launch **e** sem teste **e** sem propósito atual não foi encontrado: todo
código incerto tinha ao menos uma dessas âncoras, e por isso foi arquivado em
vez de removido.
