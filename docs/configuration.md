# Configuração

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

## Parâmetros

### `launch`

Proprietário: `imav_bringup/sim.launch.py` · lido pelo launch · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `launch.vio_observer` | - | com localization_provider sitl_gps, sobe tambem o cuVSLAM como observador em /localization/observer/odom (nao alimenta nada; serve para comparar VIO contra o GPS do SITL) | `False` | `true` \| `false` | — | nenhum no consome a saida; ligado custa ~75 % de um nucleo e disputa a GPU com o Gazebo | ADR 0013 (observador) e ADR 0028 (medicao de carga em 20/set/2026, run 20260920T121040) |
| `launch.window_traverse` | - | sobe o comportamento de travessia, que propoe movimento | `False` | `true` \| `false` | `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m1_traverse`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | primeiro no do repo que propoe comando; so em perfil de experimento | ADR 0011 |
| `launch.bar_cross` | - | sobe o comportamento que passa por cima da barra, depois da janela | `False` | `true` \| `false` | `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | primeiro no do repo que propoe movimento vertical; so em perfil de experimento | ADR 0015 para o envelope vertical, ADR 0016 para o que a camera mede |
| `launch.bar_under` | - | sobe o comportamento que passa por baixo das barras azuis, depois da barra vermelha | `False` | `true` \| `false` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | desce ate perto do piso; so em perfil de experimento e so com bar_cross entregando (handover) | ADR 0019 |
| `launch.tube_pass` | - | sobe o comportamento que atravessa o quadro de tubos por dentro, pelo vao que cabe o envelope | `False` | `true` \| `false` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | 33 mm de folga lateral por lado; so em perfil de experimento e so com bar_under entregando | ADR 0019 rev. 4; Fig. 13b do rulebook V4 |
| `launch.course_entry` | - | sobe o comportamento que leva o drone da plataforma de decolagem ate diante da janela 1, por odometria | `False` | `true` \| `false` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | propoe movimento lateral logo apos a decolagem; so em perfil de circuito, e quem voa precisa habilita-lo antes do window_traverse | ADR 0022; Rulebook V5 Fig. 7 (decolagem na passagem lateral) |
| `launch.precision_land` | - | sobe o detector de ArUco da camera inferior e o comportamento que pousa sobre um dos marcadores do fim das passagens laterais depois de o cone ser solto | `False` | `true` \| `false` | `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | propoe movimento e descida ate land_height; exige course_entry (pose de decolagem) e hotbox_seek com handover no mesmo perfil; o LAND final e de quem voa | ADR 0024 |
| `launch.hotbox_release` | - | habilita a guarda que libera o cone sobre uma unica regiao quente | `False` | `true` \| `false` | `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek` | aciona o atuador; somente perfil dedicado da Missao 3 pode habilitar | fluxo testado em test_hotbox_release.py; sem comando de voo |
| `launch.hotbox_seek` | - | sobe o comportamento que leva o drone da segunda janela ate a caixa quente e centraliza, pelo bastao do window_traverse | `False` | `true` \| `false` | `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | propoe movimento com base em servo visual; exige window_traverse, thermal_detection e hotbox_release no mesmo perfil | ADR 0021 |
| `launch.room_inspect` | - | sobe o detector de bonecos da camera inferior e o comportamento que entra na sala escura, acende os LEDs, conta os bonecos e sai (Missao 2) | `False` | `true` \| `false` | `sim_m2_room` | propoe movimento pela janela da sala por odometria | ADR 0027; Rulebook V5 4.4.3 |
| `launch.perception` | - | habilita prototipo de percepcao RGB-D sem comando de voo | `False` | `true` \| `false` | `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m1_perception`, `sim_m1_traverse`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek` | ainda nao autoriza travessia; aumenta carga de processamento | ADR 0008 |
| `launch.thermal_detection` | - | habilita a percepcao radiometrica de caixas quentes | `False` | `true` \| `false` | `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek` | aumenta carga e so deve subir quando existe camera termica no sistema | test_thermal_camera.py e perfil dedicado sim_m3_hotbox |
| `launch.world` | - | mundo Gazebo carregado pela execucao | `precision.world` | `precision.world` \| `thin_posts.world` \| `gate_600.world` \| `gate_400.world` \| `misaligned.world` \| `braking.world` \| `imav2026_indoor.world` \| `indoor_arena.world` \| `imav2026_hotbox.world` | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m1_perception`, `sim_m1_traverse`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek`, `sim_mapping` | mundo inexistente aborta o bringup antes de armar | arquivos em imav_sim/worlds |
| `launch.localization_mode` | - | odometria local somente ou RTAB-Map global consumindo a odometria canonica | `local` | `local` \| `mapping` | `sim_mapping` | mapping adiciona somente map -> odom; nunca muda a fonte enviada ao EKF3 | contrato de frames em docs/architecture.md |
| `launch.localization_provider` | - | unico produtor selecionado para a odometria local canonica | `cuvslam` | `cuvslam` \| `zed_sdk` \| `rtabmap_legacy` \| `sitl_gps` | `hardware_bench`, `hardware_precision`, `hardware_zed_vio`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek`, `sim_rtabmap_legacy` | dois providers simultaneos criariam pose e TF concorrentes | localization.launch.py seleciona exatamente um include |
| `launch.mission` | - | comportamento de missao a subir junto | `none` | `none` | — | nenhuma missao implementada nesta fase; qualquer outro valor e erro | docs/code_inventory.md — comportamentos antigos foram arquivados |
| `launch.gui` | - | sobe gzclient junto do gzserver | `False` | `true` \| `false` | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | sem efeito no voo; exige DISPLAY | gzclient presente em /usr/bin |
| `launch.use_sim_time` | - | nos usam /clock em vez do relogio de parede | `True` | `true` \| `false` | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | false na simulacao faz o ArduPilot descartar toda pose por idade | external_nav_bridge.py usa o relogio ROS para idade da pose |
| `launch.timeout` | s | teto de tempo do bringup e do smoke test | `240.0` | 10.0 … 900.0 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m1_perception`, `sim_m1_traverse`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek`, `sim_mapping`, `sim_precision`, `sim_rtabmap_legacy`, `sim_validation` | estouro encerra a execucao inteira com falha | partida observada de Gazebo + SITL; backend varia por perfil |
| `launch.instance` | - | instancia do SITL; soma 10*instance a todas as portas | `20` | 0 … 50 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_m3_hotbox`, `sim_validation` | colisao de instancia sequestra o FDM de outra execucao | AP_HAL_SITL/SITL_cmdline.cpp linhas 450-467 |
| `launch.dds_port` | - | porta UDP do MicroXRCEAgent e do parametro DDS_UDP_PORT | `2219` | 1024 … 65535 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_m3_hotbox`, `sim_validation` | porta ocupada deixa o AP_DDS mudo e nada chega em /ap/* | AP_DDS_Client.cpp AP_GROUPINFO("_UDP_PORT", ..., 2019) |
| `launch.gazebo_port` | - | porta do gzserver (GAZEBO_MASTER_URI) | `11565` | 1024 … 65535 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_m3_hotbox`, `sim_validation` | porta ocupada faz o gzserver morrer com "Address already in use" | gzserver default 11345; outra sessao pode estar de pe |
| `launch.speedup` | - | aceleracao do relogio do SITL | `1` | 1 … 10 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | acima de 1 o Gazebo perde o passo e a odometria visual degrada | sim_vehicle.py -S/--speedup |
| `launch.clock_hz` | Hz | taxa de publicacao de /clock pelo Gazebo | `50.0` | 20.0 … 1000.0 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | relogio lento gera stamps repetidos nos plugins e atraso nos watchdogs; as tolerancias de carimbo dos nos sao de 50 ms, entao o passo do relogio tem de ficar bem abaixo disso | 50 Hz (passo de 20 ms): cada no com use_sim_time acorda a cada /clock, e a 100 Hz isso era mais da metade dos ~180 despertares/s de cada no rclpy, 20-28 % de um nucleo por no ocioso (ADR 0028). As cameras publicam a <= 30 Hz e a cadeia de comando a 20 Hz |

### `vehicle`

Proprietário: `docs e testes de geometria` · lido pelo launch · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `vehicle.envelope_width` | m | maior largura do drone com helices (diametro do envelope no plano XY) | `0.333` | 0.1 … 1.5 | — | subestimar a largura declara segura uma passagem que raspa | rotores em (0.0609, 0.1031) com raio 0.0469 -> 2*(0.1197+0.0469) = 0.333 |
| `vehicle.envelope_height` | m | altura total do drone | `0.25` | 0.05 … 1.0 | — | usada na folga vertical de aberturas | 0.25 m: altura do drone real com o cone (equipe, 14/set/2026, ADR 0022); caixa de colisao do modelo 0.20 abaixo do base_link + helices em +0.023. Era 0.16 (caixa 0.1078) |
| `vehicle.clearance_margin` | m | margem por lado exigida alem do envelope para declarar passagem viavel | `0.05` | 0.0 … 0.5 | — | margem zero aceita passagem sem erro de navegacao; valor conservador | erro lateral do controle nao medido ainda; 0.05 e chute conservador |

### `bar_cross`

Proprietário: `imav_autonomy/precision/bar_cross.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `bar_cross.stop_stage` | - | ultimo estagio permitido - waiting, approach, climb, over, descend, done | `waiting` | — | `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | cada estagio so e liberado depois que o anterior produziu numero medido | escada do ADR 0012 |
| `bar_cross.handover` | - | ao terminar, calar em vez de propor zero, entregando o veiculo ao comportamento seguinte | `False` | `true` \| `false` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | com false o comportamento seguinte disputa o arbitro com um fluxo de zeros | mesmo mecanismo de window_traverse.handover; ADR 0019 |
| `bar_cross.standoff` | m | distancia camera-barra em que o veiculo para antes da manobra vertical | `0.6` | 0.4 … 3.0 | — | valor baixo poe o veto do escudo dentro da manobra | 0.60 m (arena cotada, ADR 0022): a janela 1 entrega a ~0.65 m da barra; acima dos 0.44 m de parada a 0.25 m/s com raio. Era 0.80 |
| `bar_cross.distance_tolerance` | m | erro de distancia aceito para dar a aproximacao por terminada | `0.1` | 0.02 … 0.5 | — | tolerancia larga inicia a manobra vertical fora do standoff | 0.10 m |
| `bar_cross.lateral_tolerance` | m | erro lateral (barra centrada no quadro) aceito para dar a aproximacao por terminada | `0.1` | 0.02 … 0.5 | — | fora do centro o corpo passa perto de um poste | 0.10 m: postes a 0.75 m do centro |
| `bar_cross.approach_speed` | m/s | teto da velocidade de aproximacao perto do standoff | `0.25` | 0.05 … 1.0 | — | velocidade alta faz a parada exigida ultrapassar o standoff e o escudo veta | 0.25 m/s |
| `bar_cross.cruise_speed` | m/s | teto da velocidade de aproximacao a mais de slow_distance do standoff | `0.5` | 0.05 … 1.0 | — | acima de max_speed do escudo a proposta e recusada inteira | 0.25 m/s (ADR 0022): a primeira azul esta a ~0.55 m quando a vermelha entrega; a 0.50 o veiculo chegou nela antes de o detector confirmar (run 20260914T221823). Era 0.50, como na janela |
| `bar_cross.slow_distance` | m | erro de distancia abaixo do qual o avanco satura em approach_speed | `0.5` | 0.1 … 3.0 | — | curta demais chega rapido e o escudo veta | 0.50 m, como na janela |
| `bar_cross.climb_speed` | m/s | teto da velocidade de subida | `0.3` | 0.05 … 1.0 | — | acima do max_climb_rate do escudo a proposta e recusada | 0.30 m/s |
| `bar_cross.descend_speed` | m/s | teto da velocidade de descida | `0.25` | 0.05 … 1.0 | — | descida rapida exige mais espaco medido pelo rangefinder | 0.25 m/s |
| `bar_cross.crossing_speed` | m/s | velocidade de avanco durante a passagem | `0.3` | 0.05 … 1.0 | — | deriva acumula com tempo; velocidade alta encurta a distancia de parada | 0.40 m/s |
| `bar_cross.search_distance` | m | avanco maximo procurando a barra antes de desistir | `0.2` | 0.2 … 6.0 | — | sem teto o comportamento anda ate o proximo obstaculo | 0.20 m (minimo): a janela entrega a ~0.65 m da barra; rastejar 0.5 m as cegas bateu nela (run 20260914T215206, ADR 0022) |
| `bar_cross.clear_dwell` | s | tempo que uma condicao precisa se manter antes de mudar de estagio | `0.5` | 0.0 … 5.0 | — | sem dwell uma leitura que pisca muda de estagio sozinha | 0.5 s |
| `bar_cross.vertical_clearance` | m | folga entre a altitude do centro e a borda medida da barra | `0.25` | 0.05 … 1.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | menor que meia altura do envelope o corpo toca a barra | 0.25 m no base; 0.15 m no circuito (meia altura 0.08) |
| `bar_cross.elevation_margin` | rad | elevacao minima da barra em relacao ao eixo optico para a camera afirmar acima/abaixo | `0.12` | 0.02 … 0.6 | — | margem pequena aceita ruido de um pixel como evidencia | 0.12 rad: 0.18 m a 1.5 m ou 0.10 m a 0.8 m; 1 px e 0.003 rad |
| `bar_cross.lateral_gain` | 1/s | ganho da correcao lateral sobre o deslocamento da barra no quadro | `0.8` | 0.1 … 3.0 | — | ganho alto oscila | 0.8 |
| `bar_cross.max_lateral_speed` | m/s | teto da correcao lateral | `0.25` | 0.05 … 1.0 | — | o escudo freia pelo corredor na direcao do comando | 0.25 m/s, como na janela |
| `bar_cross.corridor_radius` | m | meia-largura do corredor da varredura usado como veto | `0.23` | 0.1 … 1.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | menor que safety_shield.radius o comportamento declara livre o que o escudo veta | igual ao raio do escudo |
| `bar_cross.altitude_tolerance` | m | erro de altitude aceito para dar a volta a altura de entrada por terminada | `0.1` | 0.02 … 0.5 | — | tolerancia larga entrega o veiculo fora da altura do proximo comportamento | 0.10 m |
| `bar_cross.scan_max_age` | s | idade maxima da varredura para ela contar como veto | `0.45` | 0.02 … 1.0 | — | varredura velha carrega o obstaculo de onde o veiculo ja saiu | 0.45 s: a varredura sai a taxa da profundidade (8 Hz, ~110 ms de SGBM) desde o ADR 0020; com 0.30, 3% dos ticks paravam o veiculo (run 20260914T021720) |
| `bar_cross.detection_timeout` | s | idade maxima da ultima barra vista para ela contar | `0.6` | 0.1 … 5.0 | — | barra velha carrega uma cota que pode nao ser mais a desta barra | 0.6 s |
| `bar_cross.proposal_ttl` | s | validade da proposta publicada | `0.3` | 0.05 … 1.0 | — | TTL longo deixa comando vencido continuar valendo | 0.3 s |
| `bar_cross.stage_timeout` | s | tempo maximo em qualquer estagio antes de desistir | `30.0` | 5.0 … 300.0 | — | sem teto um estagio que nunca libera fica propondo para sempre | 30 s |
| `bar_cross.baton_timeout` | s | quanto tempo o bastao do comportamento anterior continua valendo | `2.0` | 0.5 … 10.0 | — | bastao eterno faria o comportamento assumir muito depois de o anterior ter entregue | 2 s |
| `bar_cross.bar_range_match` | m | diferenca maxima entre o alcance geometrico de uma barra e o corredor para dizer que e ela que fecha o caminho | `0.4` | 0.05 … 2.0 | — | larga demais atribui a barra o que fecha o corredor | 0.40 m |
| `bar_cross.over_distance` | m | avanco por cima, medido em odom, ate dar a passagem por feita | `0.85` | 0.5 … 5.0 | — | curto demais desce com a barra ainda embaixo | 0.85 m: 0.6 de standoff + 0.25 de corpo e folga (acima de standoff + raio do escudo), mais ~0.18 de embalo medido (run 20260914T221239); com 1.0 a entrega caia a 0.42 m da primeira azul, fora do campo da camera, que aproximou da segunda e bateu na primeira (ADR 0022). Era 1.2 com standoff 0.8 |
| `bar_cross.ceiling_margin` | m | margem abaixo de max_altitude em que a subida desiste | `0.15` | 0.0 … 1.0 | — | sem margem a subida encosta no teto do escudo | 0.15 m |
| `bar_cross.max_altitude` | m | teto da subida | `2.5` | 0.5 … 5.0 | — | igual ao teto do escudo, para a manobra desistir antes de ser vetada | 2.5 m |
| `bar_cross.bar_height_min` | m | altura minima do centro da barra acima do chao (rangefinder) para uma observacao contar como esta barra | `1.0` | 0.0 … 4.0 | — | sem a faixa, uma faixa azul do piso ou a travessa de uma moldura viram "a barra" (runs 20260913T070542/065718) | 1.0 m: alturas do rulebook 1.20/1.60/1.98 para a vermelha |
| `bar_cross.bar_height_max` | m | altura maxima do centro da barra acima do chao para uma observacao contar como esta barra | `2.2` | 0.0 … 4.0 | — | idem; a moldura da janela 2 tem a travessa de cima a 1.85 m | 2.2 m: idem |
| `bar_cross.exit_height` | m | altura acima do chao (rangefinder) a que o veiculo desce depois da barra, antes de entregar | `1.05` | 0.3 … 3.0 | — | alta demais a barra azul fica fora do quadro da camera frontal e a manobra seguinte nao a ve a tempo | 1.05 m (ADR 0022, azuis a 0.80): da entrega, ~0.6 m antes da primeira azul, ela fica a -23 graus e a segunda a -9, separadas no quadro; a 0.90 as duas caiam no horizonte da imagem e a da frente sumia (runs 20260914T224514 e 225226); a 1.00 a primeira ficava a -28, na borda (run 221823) |
| `bar_cross.exit_back_m` | m | recuo, por odom e ja em exit_height, depois da barra vermelha, antes de entregar | `0.0` | 0.0 … 1.0 | — | recuar demais volta ao painel da janela 1 (1,0 m atras da vermelha); de menos entrega perto demais da primeira azul e a camera nao a distingue da segunda | 0 (ADR 0022): o operador pediu so descer depois da vermelha, sem recuar (14/set). 0.40 foi ensaiado nos runs 20260914T230239 e 230922 (entrega a ~0.9 m da primeira azul) |

### `sensors`

Proprietário: `imav_sim/model_builder.py` · entra no SDF gerado · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `sensors.range_hz` | Hz | taxa do rangefinder inferior | `20.0` | 1.0 … 60.0 | — | taxa baixa atrasa a deteccao de degrau no piso | valor inicial de simulacao |
| `sensors.range_min` | m | alcance minimo do rangefinder | `0.03` | 0.01 … 1.0 | — | abaixo disso a altura fica indefinida perto do toque | valor inicial de simulacao |
| `sensors.range_max` | m | alcance maximo do rangefinder | `7.0` | 0.5 … 40.0 | — | saturacao acima do teto e reportada como max_range | valor inicial de simulacao |
| `sensors.range_noise` | m | desvio padrao do ruido do rangefinder | `0.005` | 0.0 … 0.5 | — | ruido subestimado torna a altura otimista | valor inicial de simulacao |
| `sensors.camera_width` | px | largura de cada camera do par estereo | `640` | 64 … 2048 | `sim_fidelity` | resolucao alta derruba o passo do Gazebo e a odometria trava | 1280x720 e um modo real da ZED Mini; 640x480 e o modo de desenvolvimento |
| `sensors.camera_height` | px | altura de cada camera do par estereo | `480` | 64 … 2048 | `sim_fidelity` | idem camera_width | idem camera_width |
| `sensors.camera_hz` | Hz | taxa do par estereo | `30.0` | 1.0 … 60.0 | `sim_fidelity`, `sim_smoke` | taxa alta com resolucao alta satura a CPU e o /clock atrasa | ZED Mini vai a 60 Hz em 1280x720 |
| `sensors.camera_fov` | rad | campo de visao horizontal de cada camera | `1.5708` | 0.5 … 2.6 | — | FOV incoerente com a real invalida a calibracao usada em bancada | 1.5708 rad (90 graus) e o valor herdado do modelo anterior; a ZED Mini real tem ~102 graus |
| `sensors.down_camera_width` | px | largura da camera inferior | `640` | 64 … 2048 | — | idem camera_width | mono para pouso de precisao |
| `sensors.down_camera_height` | px | altura da camera inferior | `480` | 64 … 2048 | — | idem camera_width | mono para pouso de precisao |
| `sensors.down_camera_hz` | Hz | taxa da camera inferior | `15.0` | 1.0 … 60.0 | `sim_cuvslam_3cam`, `sim_smoke` | idem camera_hz | mono para pouso de precisao |

### `thermal_camera_sim`

Proprietário: `imav_sim/thermal_camera.py` · parâmetro ROS · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `thermal_camera_sim.thermal_camera_width` | px | largura da imagem radiometrica da camera termica simulada | `32` | 32 … 1024 | — | resolucao muito baixa pode apagar uma caixa distante | 32 px, resolucao da camera termica real informada em 14/set/2026 (antes 256 do backend virtual sky_sim_2026) |
| `thermal_camera_sim.thermal_camera_height` | px | altura da imagem radiometrica da camera termica simulada | `32` | 24 … 1024 | — | resolucao muito baixa pode apagar uma caixa distante | 32 px, resolucao da camera termica real informada em 14/set/2026 (antes 192 do backend virtual sky_sim_2026) |
| `thermal_camera_sim.thermal_camera_hz` | Hz | taxa da camera termica simulada | `20.0` | 1.0 … 60.0 | — | taxa baixa aumenta a distancia voada entre observacoes | 20 Hz, valor do backend virtual usado pela equipe em sky_sim_2026 |
| `thermal_camera_sim.thermal_camera_fov` | rad | campo de visao horizontal da camera termica inferior | `0.977384` | 0.3 … 2.6 | — | FOV incorreto desloca e redimensiona a assinatura termica | 56 graus, valor do backend virtual usado pela equipe em sky_sim_2026 |

### `thermal_detection`

Proprietário: `imav_autonomy/perception/thermal_detector.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `thermal_detection.min_celsius` | degC | temperatura absoluta minima para uma regiao ser candidata quente | `40.0` | -40.0 … 500.0 | — | baixo demais confunde o ambiente com o alvo; alto demais perde o alvo | Rulebook V5: mancha quente da Missao 3 fica entre 50 e 80 degC; 50 era o proprio limite inferior da regra e o sensor termico 32x24 a ~1 m pode ler abaixo disso numa caixa de 50-55 degC. Baixado para 40 degC de margem; min_delta_celsius continua exigindo 15 degC acima do fundo do quadro. Na cena sintetica, 40 degC fica 25 degC abaixo da caixa quente e 13 degC acima das demais |
| `thermal_detection.min_delta_celsius` | degC | contraste minimo acima da mediana do quadro | `15.0` | 0.1 … 200.0 | — | contraste baixo aceita ruido; alto rejeita alvo quente sob fundo aquecido | 15 degC, configuracao do detector virtual da equipe em sky_sim_2026 |
| `thermal_detection.min_area_px` | px | area conexa minima de uma assinatura quente | `6` | 1 … 100000 | — | area pequena aceita pixel ruidoso; grande perde alvo distante | 6 px, configuracao do detector virtual da equipe em sky_sim_2026 |
| `thermal_detection.max_age` | s | idade maxima de uma imagem termica aceita pelo detector | `0.25` | 0.02 … 5.0 | — | imagem velha identifica onde a caixa estava no quadro anterior | cinco periodos da camera a 20 Hz |

### `hotbox_release`

Proprietário: `imav_autonomy/mission/hotbox_release.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `hotbox_release.drop_back_m` | m | distancia ATRAS (corpo) do ponto de queda do cone em relacao a camera termica; positivo porque runtime.Base so declara >= 0 | `0.0094` | 0.0 … 0.5 | — | errado desloca a queda pelo mesmo tanto; a tolerancia da guarda e de ~2.6 cm a 0.6 m | iris_imav.sdf.in: cone em x=0 e camera em x=0.0094 -> 0.0094 m atras |
| `hotbox_release.drop_right_m` | m | distancia a DIREITA (corpo) do ponto de queda do cone em relacao a camera termica; positivo porque runtime.Base so declara >= 0 | `0.13` | 0.0 … 0.5 | — | errado desloca a queda pelo mesmo tanto; com 0 o cone caiu 14 cm ao lado da caixa (run 20260914T163949) | iris_imav.sdf.in: cone em y=-0.075 e camera em y=+0.055 -> 0.130 m a direita; run 20260914T163949 mediu cone em y=-0.14 com o corpo em +0.03 |
| `hotbox_release.centre_tolerance_ratio` | quadro | erro maximo do centro termico como fracao de meio quadro | `0.08` | 0.01 … 0.5 | — | tolerancia larga solta fora da caixa; curta pode nunca liberar | 0.08 equivale a 10 px em 256 de largura e 8 px em 192 de altura |
| `hotbox_release.confirmation_time` | s | tempo continuo centralizado antes de acionar a soltura | `0.5` | 0.1 … 10.0 | — | tempo curto aceita passagem transitoria sobre o alvo | dez quadros da camera termica a 20 Hz |
| `hotbox_release.detection_timeout` | s | idade maxima da deteccao e da altura usadas para liberar | `0.3` | 0.05 … 2.0 | — | dado velho pode soltar depois que o drone saiu da caixa | seis quadros da camera termica a 20 Hz |
| `hotbox_release.min_release_height` | m | altura minima medida pelo rangefinder para liberar o cone | `0.5` | 0.1 … 5.0 | — | baixo demais deixa o cone sem tempo para se separar do berco | envelope inicial de simulacao; requer ensaio do servo e cone reais |
| `hotbox_release.max_release_height` | m | altura maxima medida pelo rangefinder para liberar o cone | `1.5` | 0.1 … 5.0 | — | alto demais aumenta deriva e energia do impacto | envelope inicial de simulacao; requer ensaio do servo e cone reais |

### `course_entry`

Proprietário: `imav_autonomy/mission/course_entry.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `course_entry.right_m` | m | deslocamento a DIREITA (corpo) da pose de decolagem ate a linha da janela a atravessar; positivo porque runtime.Base so declara >= 0 | `1.95` | 0.0 … 6.0 | — | errado deixa o veiculo fora do eixo e a janela 1 fora do quadro; a gaiola fica 4.6 m a direita da decolagem | Rulebook V5 Fig. 7: decolagem em Xf=1200, eixo do percurso em Xf=3500 -> 2.30 m; na arena montada (21/set/2026) o vao azul fica 0.35 m a ESQUERDA do eixo -> 1.95 m (era 2.65 com o vao a direita, como na figura); no eixo (2.30) o vao ficou na borda do quadro e a percepcao nao adquiriu (run 20260919T182344) |
| `course_entry.back_m` | m | recuo (corpo) em relacao a pose de decolagem, para o painel da janela 1 caber no quadro da camera frontal | `0.5` | 0.0 … 0.8 | — | a rede da gaiola fica 1.0 m atras da decolagem; 0.8 e o teto | 0.50 m: o painel 1 fica so 0.50 m a frente da decolagem (Rulebook V5); a 0.80 m o painel enche o quadro de 90 graus (run 20260919T182344); com 0.50 de recuo sao 1.00 m, e sobram ~0.33 m entre o corpo e a rede |
| `course_entry.speed` | m/s | teto do P de posicao no deslocamento ate o percurso | `0.3` | 0.05 … 1.0 | — | rapido demais ultrapassa o ponto e oscila diante do painel, a 0.8 m dele | 0.30 m/s, a mesma ordem das velocidades de aproximacao dos outros comportamentos do circuito |
| `course_entry.arrive_tolerance` | m | raio em odom dentro do qual o ponto diante da janela conta como alcancado | `0.08` | 0.02 … 0.5 | — | larga demais entrega o veiculo desalinhado ao window_traverse; estreita demais nunca chega por ruido de odom | 0.08 m, o mesmo usado nas posicoes por odom do hotbox_seek (ADR 0021) |
| `course_entry.settle_s` | s | tempo seguido dentro da tolerancia antes de entregar | `1.0` | 0.0 … 10.0 | — | curto demais entrega o veiculo ainda em movimento lateral | 1.0 s; sem medida de voo ainda |
| `course_entry.stage_timeout` | s | tempo maximo do deslocamento antes de abortar | `45.0` | 5.0 … 300.0 | — | aborto para o veiculo propondo zero; o circuito nao comeca | 2.3 m a 0.30 m/s sao ~10 s; 45 s cobre o escudo segurando o movimento |
| `course_entry.proposal_ttl` | s | validade de cada proposta publicada | `0.3` | 0.05 … 1.0 | — | comando vencido nao continua valendo (invariante 2) | 0.3 s, igual aos demais comportamentos |

### `precision_land`

Proprietário: `imav_autonomy/mission/precision_land.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `precision_land.target` | - | onde pousar - side_markers (os dois ArUcos fixos do fim das passagens) ou platform (a plataforma movel do rulebook, ArUco id 1) | `side_markers` | `side_markers` \| `platform` | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | platform exige voltar ~9 m ate o inicio da arena, virado de frente para o destino | Rulebook V5 4.3.3: 1 pt plataforma fixa, 1.5 transladando, 2 com pitch; ADR 0025 |
| `precision_land.platform_strategy` | - | como pousar na plataforma movel - follow (acompanha o prato na descida) ou ambush (espera parado num ponto do curso e desce cronometrado para o prato chegar embaixo) | `follow` | `follow` \| `ambush` | `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch_ambush` | ambush toca com 0.1 m/s de velocidade relativa e depende do rangefinder confirmar o prato embaixo; follow depende de prever o prato na descida cega | ADR 0025 (follow) e ADR 0026 (ambush) |
| `precision_land.ambush_height` | m | altura camera-marcador (pelo tamanho na imagem) em que a emboscada espera parada, ainda enquadrando o marcador | `1.2` | 0.9 … 2.5 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | baixa demais o marcador de 0.80 m sai do quadro de 90 graus antes da hora de largar a descida; alta demais alonga a descida cega | 1.20 m: ~1.0 m reais sobre o prato, quadro de +-1.0 m; o marcador (+-0.34 m) cabe ate 0.66 m do ponto de espera, 6.6 s antes de passar |
| `precision_land.marker_size_m` | m | lado do QUADRADO PRETO do marcador ArUco, que e o que o detector mede (nao o da placa com a margem branca); a altura camera-marcador sai do tamanho dele na imagem | `0.8` | 0.05 … 2.0 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | tamanho errado escala o erro em metros da centralizacao pelo mesmo fator | Rulebook V5: marcadores de 80 x 80 cm; nas texturas da arena o quadrado detectado e 0.799 do lado (0.639 m), medido em 20/set/2026. 0.80 infla alturas e distancias em 25 % - some ao centrar, mas atrasou em ~0.5 s a emboscada (runs 20260920T083202, 084226) |
| `precision_land.platform_ahead_m` | m | distancia a frente da pose de decolagem do centro do curso da plataforma movel | `0.0` | -5.0 … 20.0 | — | errado leva o veiculo a procurar a plataforma no lugar errado | arena gerada: plataforma em (0; -4.5) com a decolagem na origem (Fig. 7: 1300 mm da borda direita, 1000 mm da inferior) |
| `precision_land.platform_right_m` | m | distancia a DIREITA da pose de decolagem do centro do curso da plataforma | `4.5` | -10.0 … 10.0 | — | idem | 4.5 m: Xf 5700 contra Xf 1200 da decolagem |
| `precision_land.platform_marker_id` | - | id 5x5 do marcador da plataforma de pouso | `1.0` | 0 … 249 | — | id errado nunca e adquirido | Rulebook V5 Fig. 7: Aruco Id1 |
| `precision_land.platform_transit_height` | m | altura sobre o CHAO na volta ate a plataforma e na aquisicao | `2.0` | 0.8 … 3.0 | — | o prato fica 0.66 m acima do chao: baixo demais o marcador de 0.80 m nao cabe no quadro; o teto do escudo e 2.5 m | 2.0 m: 1.34 m sobre o prato, quadro de 2.7 x 2.0 m, cobre o curso de 1 m inteiro |
| `precision_land.platform_stroke_m` | m | curso pico-a-pico da plataforma, na lateral | `1.0` | 0.0 … 3.0 | — | curso errado compromete a descida perto de uma ponta, onde o prato inverte | Rulebook V5 Fig. 7: linear stroke 1 m |
| `precision_land.platform_speed_mps` | m/s | velocidade de translacao da plataforma; da camera aproveita-se so o SENTIDO do movimento | `0.1` | 0.0 … 1.0 | — | errada, a antecipacao erra pelo mesmo tanto durante a descida sem camera | Rulebook V5 4.2.2: translation at 0.1 m/s |
| `precision_land.commit_margin_m` | m | curso minimo a frente do prato, na direcao em que ele vai, para comprometer a descida sem camera | `0.35` | 0.0 … 1.5 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | pequeno demais: o prato inverte durante a descida cega e o toque cai fora do centro | 0.35 m: ~2.2 s de descida de 0.9 a 0.25 m a 0.3 m/s, a 0.1 m/s = 0.22 m, mais folga |
| `precision_land.lead_time_s` | s | quanto a frente do marcador o veiculo mira na descida final, em tempo de movimento do prato | `0.8` | 0.0 … 5.0 | — | grande demais pousa adiantado; zero pousa atrasado pelo tempo do LAND | 0.8 s: o LAND final de ~0.25 m leva ~1 s a velocidade de pouso do ArduPilot |
| `precision_land.tilt_observe_s` | s | quanto tempo o marcador da plataforma e observado antes de concluir que o prato NAO arfa (modo 0/1 do rulebook) | `3.0` | 1.0 … 20.0 | — | curto demais pode tomar por parado um prato que arfa, e o toque cai numa rampa | 3 s: em qualquer janela de 3 s um pitch de +-15 graus com periodo de 8 s excursiona >= 9 graus |
| `precision_land.tilt_span_deg` | graus | excursao pico a pico do pitch medido pela camera acima da qual o prato e tratado como arfando | `6.0` | 1.0 … 30.0 | — | alto demais ignora o pitch; baixo demais o ruido dos cantos vira pitch e o toque espera um nivel que nao existe | 6 graus: entre o ruido do modo 1 (~2-3 graus, com a inclinacao do proprio veiculo) e os >= 9 graus do modo 2 |
| `precision_land.touchdown_lead_s` | s | antecedencia com que a cadeia entrega (done) em relacao ao instante previsto de prato nivelado: corte de motores mais queda | `0.35` | 0.0 … 2.0 | — | errado em 0.3 s sao ~3.5 graus de prato no toque | 0.35 s: ~0.1 s de status + MAVLink + desarme, ~0.17 s de queda de 0.14 m, folga |
| `precision_land.markers_ahead_m` | m | distancia a frente da pose de decolagem (no rumo dela) ate a linha dos dois ArUcos do fim das passagens | `9.1` | 0.0 … 20.0 | — | errado leva o veiculo a procurar o marcador no lugar errado; a sala escura comeca 1.4 m depois | arena gerada do Rulebook V5: marcadores em x=9.10 com a decolagem na origem (arena_builder, side_markers) |
| `precision_land.left_marker_left_m` | m | deslocamento a esquerda da pose de decolagem do ArUco do fim da passagem esquerda | `0.0` | -10.0 … 10.0 | — | idem | 0.0: a passagem esquerda e a da decolagem (Xf=1200 nos dois) |
| `precision_land.right_marker_right_m` | m | deslocamento a DIREITA da pose de decolagem do ArUco do fim da passagem direita | `4.5` | -10.0 … 10.0 | — | idem | 4.5: passagem direita em Xf=5700, decolagem em Xf=1200 |
| `precision_land.left_marker_id` | - | id 5x5 do marcador da passagem esquerda (float porque runtime.Base declara tudo como DOUBLE) | `2.0` | 0 … 249 | — | id errado nunca e adquirido e o estagio estoura | imav2026_arena.yaml side_markers.left_id = 2 |
| `precision_land.right_marker_id` | - | id 5x5 do marcador da passagem direita | `3.0` | 0 … 249 | — | idem | imav2026_arena.yaml side_markers.right_id = 3 |
| `precision_land.transit_height` | m | altura pelo rangefinder no deslocamento ate o marcador e na aquisicao | `1.5` | 0.5 … 3.0 | — | baixo demais o marcador de 0.80 m nao cabe no quadro de 90 graus; alto demais perde resolucao e aproxima do teto de 2.5 m | 1.50 m: o quadro cobre 3.0 x 2.25 m de chao e o marcador vira ~170 px |
| `precision_land.transit_speed` | m/s | teto do P de posicao ate o marcador | `0.4` | 0.05 … 1.5 | — | rapido demais chega oscilando e atrasa a aquisicao | 0.40 m/s, a ordem das velocidades de cruzeiro do circuito |
| `precision_land.arrive_tolerance` | m | raio em odom em que o ponto esperado conta como alcancado | `0.15` | 0.02 … 1.0 | — | a camera cobre 3 m de chao: folgado nao custa a aquisicao | 0.15 m |
| `precision_land.centre_gain` | 1/s | ganho do P do erro no chao ate o centro do marcador | `0.8` | 0.1 … 3.0 | — | alto oscila sobre o marcador; baixo demora e estoura o estagio | 0.8, o mesmo do hotbox_seek |
| `precision_land.max_centre_speed` | m/s | teto da correcao horizontal na centralizacao e na descida travada | `0.25` | 0.05 … 1.0 | — | alto demais ultrapassa o alvo entre dois quadros a 15 Hz | 0.25 m/s |
| `precision_land.tolerance` | m | erro horizontal aceito para travar a posicao e, no minimo, para descer | `0.06` | 0.02 … 0.5 | — | e o erro de pouso que se aceita; o marcador tem 0.80 m | 0.06 m |
| `precision_land.cone` | - | abertura do cone de descida: desce enquanto o erro for menor que cone x altura (ou tolerance, o maior) | `0.1` | 0.0 … 1.0 | — | largo demais desce descentrado; estreito demais nunca desce | 0.10, o de outdoor_2026/shared/navigation/precision_landing.py |
| `precision_land.descent_speed` | m/s | velocidade de descida na centralizacao e na descida travada | `0.2` | 0.05 … 1.0 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | rapido demais chega em land_height sem corrigir | 0.20 m/s |
| `precision_land.commit_height` | m | altura em que a posicao do marcador e travada em odom e a camera deixa de ser exigida | `0.9` | 0.3 … 3.0 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | abaixo de ~0.8 m o marcador de 0.80 m nao cabe no quadro de 90 graus e a deteccao some | 0.90 m (iris_imav.sdf.in: camera de 90 graus) |
| `precision_land.land_height` | m | altura pelo rangefinder em que o comportamento para e espera o LAND de quem voa | `0.35` | 0.15 … 1.5 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | alto demais deixa o LAND derivar; baixo demais encosta no chao ainda comandando | 0.35 m |
| `precision_land.max_age` | s | idade maxima de uma deteccao do marcador aceita | `0.3` | 0.05 … 2.0 | — | dado velho centraliza onde o marcador estava | 0.30 s: quatro quadros da camera inferior a 15 Hz |
| `precision_land.lost_timeout` | s | tempo sem ver o marcador antes de voltar a procura-lo | `2.0` | 0.2 … 10.0 | — | curto demais abandona a centralizacao por uma piscada | 2.0 s |
| `precision_land.baton_timeout` | s | validade do bastao do hotbox_seek | `2.0` | 0.5 … 10.0 | — | como nos demais comportamentos | 2.0 s |
| `precision_land.stage_timeout` | s | tempo maximo de cada estagio antes de abortar | `90.0` | 5.0 … 300.0 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | aborto para o veiculo propondo zero; quem voa pousa no lugar | 90 s |
| `precision_land.proposal_ttl` | s | validade de cada proposta publicada | `0.3` | 0.05 … 1.0 | — | comando vencido nao continua valendo (invariante 2) | 0.3 s |

### `hotbox_seek`

Proprietário: `imav_autonomy/mission/hotbox_seek.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `hotbox_seek.drop_back_m` | m | distancia ATRAS (corpo) do ponto de queda do cone em relacao a camera termica; positivo porque runtime.Base so declara >= 0 | `0.0094` | 0.0 … 0.5 | — | errado desloca a queda pelo mesmo tanto; a tolerancia da guarda e de ~2.6 cm a 0.6 m | iris_imav.sdf.in: cone em x=0 e camera em x=0.0094 -> 0.0094 m atras |
| `hotbox_seek.drop_right_m` | m | distancia a DIREITA (corpo) do ponto de queda do cone em relacao a camera termica; positivo porque runtime.Base so declara >= 0 | `0.13` | 0.0 … 0.5 | — | errado desloca a queda pelo mesmo tanto; com 0 o cone caiu 14 cm ao lado da caixa (run 20260914T163949) | iris_imav.sdf.in: cone em y=-0.075 e camera em y=+0.055 -> 0.130 m a direita; run 20260914T163949 mediu cone em y=-0.14 com o corpo em +0.03 |
| `hotbox_seek.handover` | - | depois de `done`, cala em vez de propor zero, para o precision_land assumir na mesma fonte | `False` | `true` \| `false` | `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush` | true sem sucessor deixa o veiculo sem proposta depois do cone; so com launch.precision_land | ADR 0024 |
| `hotbox_seek.stop_stage` | - | ultimo estagio permitido - waiting, search, centre, done | `done` | — | — | cada estagio so e liberado depois que o anterior produziu numero medido; nenhum voo mediu esta manobra ainda | nenhum numero desta manobra vem de voo ainda (ADR 0021); waiting e o unico estagio com evidencia |
| `hotbox_seek.require_baton` | - | exige o bastao da segunda travessia da janela (window2_handover_complete) antes de sair de waiting | `True` | `true` \| `false` | `sim_m3_seek` | com false o comportamento comeca a buscar assim que habilitado, sem a Missao 1 ter fechado o circuito; so para ensaio isolado da Missao 3 (perfil sim_m3_seek), nunca no circuito completo | ensaio isolado da Missao 3, 14/set/2026: veiculo nasce depois da janela 2 (imav2026_hotbox.world) e precisa buscar sem o bastao |
| `hotbox_seek.search_height` | m | altura pelo rangefinder mantida na visita as caixas e na centralizacao | `1.2` | 0.1 … 3.0 | — | fora do envelope de soltura (hotbox_release.min/max_release_height) a guarda nunca libera, por mais centralizado que esteja; acima de ~0.7 m o quadro de 32x32 px passa a ver mais de uma caixa | 0.60 m: camera termica real de 32x32 px (14/set/2026); com FOV 0.977 rad o quadro cobre 0.64 m no chao, uma caixa inteira (0.40x0.28, ~20x14 px) e nada da vizinha (0.45 entre centros); dentro do envelope 0.50-1.50 (ADR 0021). Sem medida de voo ainda |
| `hotbox_seek.circle_ahead_m` | m | distancia a frente, a partir da pose do bastao da janela 2, do centro do circulo virtual onde as caixas sao colocadas | `0.8` | 0.0 … 5.0 | `sim_m3_seek` | errado em mais que o raio a varredura cobre chao vazio e a busca desiste sem calor | centro do circulo 1.5 m depois da janela 2 (desenho cotado da arena, 14/set/2026; x=9.7 no imav2026_arena/model.sdf, janela 2 em 8.2); o bastao chegava 0.6-0.8 m depois do plano da janela nos runs 20260914T161805 e 210015 -> 0.8 m |
| `hotbox_seek.circle_lateral_m` | m | deslocamento a esquerda (corpo) do centro do circulo em relacao a linha de cruzamento da janela 2 | `-0.35` | -2.0 … 2.0 | — | sinal trocado desloca a varredura 0.7 m para o lado errado e a borda do circulo daquele lado fica sem cobertura | arena montada em 21/set/2026: janela 2 azul em y=+0.35, circulo centrado em y=0 do mundo -> -0.35 (direita); com a azul em y=-0.35 (figura) era +0.35 e o veiculo cruzou a y=-0.44 no run 20260914T161805 |
| `hotbox_seek.circle_radius_m` | m | raio do circulo virtual dentro do qual as tres caixas sao colocadas ao acaso | `1.5` | 0.2 … 3.0 | — | menor que o real deixa a borda sem varrer; maior gasta tempo de missao e leva a varredura para perto da sala escura | diametro de 3 m (desenho cotado da arena, 14/set/2026: "3 boxes randomly placed within a 3 m virtual circle") |
| `hotbox_seek.sweep_edge_margin_m` | m | quanto cada faixa da varredura termina ANTES da borda do circulo das caixas | `0.3` | 0.0 … 1.5 | — | grande demais deixa de ver caixa encostada na borda; pequeno leva o veiculo para fora da area sem necessidade | 0.30: a caixa tem de caber inteira no circulo, entao o centro dela fica a no maximo raio-0.275 do eixo, e o quadro termico a 1.20 m ve 0.53 m para cada lado; a varredura fica em +-1.2 m (2.4 m no total). Antes cada faixa era esticada meio espacamento ALEM da corda (+-1.9 m) e o dono pediu para estreitar (19/set/2026: "uns 3 metros") |
| `hotbox_seek.sweep_spacing_m` | m | distancia entre faixas transversais da varredura do circulo; cada corda e esticada em meio espacamento para cobrir a borda | `0.8` | 0.1 … 2.0 | — | maior que a largura do quadro termico no chao (2*search_height*tan(fov/2)) deixa corredores sem cobertura entre faixas | 0.50 m: quadro de 0.64 m a 0.60 m de altura -> 0.14 m de sobreposicao; 6 faixas no circulo de 3 m, ~17 m de percurso |
| `hotbox_seek.visit_speed` | m/s | teto do P de posicao entre as pontas das faixas da varredura | `0.3` | 0.05 … 1.0 | — | rapido demais passa da posicao antes do detector confirmar 3 amostras seguidas | 0.30 m/s: quadro de 0.64 m fica 2 s sobre a caixa, contra 3 quadros a 20 Hz exigidos; a varredura de ~17 m cabe em ~60 s (era 0.20 na visita por fileira, ADR 0021) |
| `hotbox_seek.arrive_tolerance` | m | raio em odom dentro do qual a ponta de faixa conta como alcancada e o dwell comeca | `0.08` | 0.02 … 0.5 | — | larga demais le a caixa com metade dela fora do quadro; estreita demais nunca chega por ruido de odom | 0.08 m: quadro de 0.64 m contra caixa de 0.28 m de largura deixa 0.18 m por lado; a odometria do circuito deriva 10-20 cm ao longo do run (ADR 0019) |
| `hotbox_seek.dwell_s` | s | tempo parado em cada ponta de faixa lendo o detector antes de seguir para a proxima | `0.2` | 0.2 … 10.0 | — | curto demais nao da tempo de 3 amostras a 20 Hz depois de parar; longo demais gasta tempo de missao | 0.2 s: o streak em transito ja adquire a caixa; parado na ponta le 4 quadros a 20 Hz contra os 3 exigidos (era 1.0 s na visita por fileira) |
| `hotbox_seek.max_age` | s | idade maxima de uma deteccao de /perception/hot_boxes aceita | `0.3` | 0.02 … 2.0 | — | deteccao velha confirma a busca sobre onde a caixa estava, nao onde esta | cinco periodos e meio da camera termica a 20 Hz, mesma ordem de thermal_detection.max_age |
| `hotbox_seek.lost_timeout` | s | tempo sem deteccao unica fresca antes de voltar de centre para search | `2.0` | 0.1 … 10.0 | — | tempo curto demais volta a buscar por uma piscada isolada do detector; longo demais insiste centralizando as cegas | 2.0 s: quarenta periodos da camera termica a 20 Hz, folga generosa sem medida de voo (ADR 0021) |
| `hotbox_seek.centre_gain` | 1/s | ganho do P que fecha o erro de centralizacao (metros no chao) em velocidade do corpo | `0.8` | 0.1 … 5.0 | — | ganho alto oscila sobre o alvo; baixo demora a centralizar antes do timeout de estagio | 0.8, mesma ordem de lateral_gain em bar_cross/bar_under; sem medida de voo (ADR 0021) |
| `hotbox_seek.max_centre_speed` | m/s | teto de velocidade horizontal e vertical durante a centralizacao | `0.15` | 0.02 … 0.5 | — | rapido demais passa do centro da caixa a cada correcao | 0.15 m/s, mesma ordem de max_lateral_speed do window_traverse |
| `hotbox_seek.baton_timeout` | s | quanto tempo o bastao da segunda janela continua valendo sem status novo | `2.0` | 0.2 … 10.0 | — | mesma folga do baton_timeout dos outros comportamentos do circuito | 2.0 s, igual a bar_cross.baton_timeout e bar_under.baton_timeout |
| `hotbox_seek.stage_timeout` | s | teto de tempo em cada estagio antes de desistir por estouro | `120.0` | 5.0 … 120.0 | — | sem teto um estagio poderia travar a manobra indefinidamente sem dar a evidencia de que nao vai terminar | 120 s: varredura completa do circulo (~17 m a 0.30 m/s, ~60 s) mais faixas de tras e o ajuste de altura; era 60 s na visita por fileira |
| `hotbox_seek.proposal_ttl` | s | validade da proposta publicada | `0.3` | 0.05 … 1.0 | — | TTL longo deixa comando vencido continuar valendo | 0.3 s; o no propoe a 20 Hz, igual aos outros comportamentos do circuito |

### `fault_injection`

Proprietário: `imav_sim/fault_injection.py` · parâmetro ROS · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `fault_injection.seed` | - | semente de todo sorteio; mesmo seed reproduz a mesma falha | `2026` | 0 … 2147483647 | — | sem semente fixa um teste que falha nao se repete | random.Random(seed) no no |
| `fault_injection.latency` | s | atraso fixo aplicado a cada mensagem relayada | `0.0` | 0.0 … 2.0 | `sim_faults` | entra direto na distancia de frenagem | valor de experimento |
| `fault_injection.jitter` | s | atraso extra sorteado uniformemente em [0, jitter] | `0.0` | 0.0 … 2.0 | `sim_faults` | idem latency, com ordem de chegada variavel | valor de experimento |
| `fault_injection.dropout` | - | probabilidade de descartar cada mensagem | `0.0` | 0.0 … 1.0 | `sim_faults` | perda alta leva o supervisor a HOLD, que e o comportamento esperado | valor de experimento |
| `fault_injection.noise` | m | desvio padrao somado as distancias de /scan e rangefinder | `0.0` | 0.0 … 1.0 | `sim_faults` | ruido alto encurta falsamente a distancia livre | valor de experimento |
| `fault_injection.freeze_start` | s | instante, desde a primeira mensagem, em que o conteudo congela | `0.0` | 0.0 … 3600.0 | `sim_faults` | congelamento e mais perigoso que perda porque parece saudavel | valor de experimento |
| `fault_injection.freeze_duration` | s | duracao do congelamento; 0 desliga | `0.0` | 0.0 … 3600.0 | `sim_faults` | idem freeze_start | valor de experimento |
| `fault_injection.scan_loss_start` | s | instante em que /scan (a varredura derivada da estereo) para de sair | `0.0` | 0.0 … 3600.0 | `sim_faults` | sem /scan o supervisor deve ir para HOLD | valor de experimento |
| `fault_injection.scan_loss_duration` | s | duracao da perda de /scan; 0 desliga | `0.0` | 0.0 … 3600.0 | `sim_faults` | idem scan_loss_start | valor de experimento |
| `fault_injection.odom_loss_start` | s | instante em que /localization/odom para de sair | `0.0` | 0.0 … 3600.0 | `sim_faults` | sem odometria o EKF fica sem fonte de posicao | valor de experimento |
| `fault_injection.odom_loss_duration` | s | duracao da perda de odometria; 0 desliga | `0.0` | 0.0 … 3600.0 | `sim_faults` | idem odom_loss_start | valor de experimento |
| `fault_injection.stereo_offset` | s | atraso aplicado so a camera direita (dessincronizacao estereo) | `0.0` | 0.0 … 2.0 | `sim_faults` | par dessincronizado produz disparidade errada sem sinalizar erro | valor de experimento |

### `odometry_adapter`

Proprietário: `imav_localization/odometry_adapter.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `odometry_adapter.timeout` | s | tempo sem entrada antes de declarar tracking perdido | `1.0` | 0.1 … 10.0 | — | timeout longo mascara backend parado | maior que o periodo minimo de 10 Hz |
| `odometry_adapter.min_frequency` | Hz | frequencia minima aceita para odometria canonica | `10.0` | 1.0 … 200.0 | — | taxa baixa aumenta atraso do controle e do EKF3 | piso inicial de 10 Hz para bancada; medir no benchmark |
| `odometry_adapter.max_latency` | s | idade maxima da amostra produzida pelo backend | `0.2` | 0.01 … 2.0 | — | pose atrasada desloca a estimativa em movimento | limite inicial de 200 ms; benchmark deve reduzi-lo |
| `odometry_adapter.max_covariance` | m^2 | maior diagonal de covariancia aceita do backend | `1.0` | 0.001 … 100000.0 | — | impede que tracking perdido pareca odometria valida | limiar conservador inicial |

### `external_nav_bridge`

Proprietário: `imav_localization/external_nav_bridge.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `external_nav_bridge.odom_timeout` | s | silencio da odometria que dispara o aviso de fonte de posicao perdida | `1.0` | 0.1 … 30.0 | — | aviso tardio esconde que o EKF esta sem posicao | watchdog do no |
| `external_nav_bridge.min_frequency` | Hz | frequencia minima antes de encaminhar a pose ao AP_DDS | `10.0` | 1.0 … 200.0 | — | ExternalNav lento deixa o EKF3 trabalhar com pose velha | mesmo piso do odometry_adapter |
| `external_nav_bridge.min_quaternion_norm` | - | norma minima do quaternion para aceitar a pose | `0.9` | 0.5 … 1.0 | — | quaternion [0,0,0,0] latcha INTERNAL_ERROR no ArduPilot e ele recusa armar | quaternion.cpp:673 do ArduPilot; quaternion nulo impede armar |
| `external_nav_bridge.max_covariance` | m^2 | covariancia acima da qual a pose e descartada | `1.0` | 0.001 … 100000.0 | — | repassar pose ruim e pior que calar | limite inicial comum aos backends; benchmark deve calibrar |
| `external_nav_bridge.max_latency` | s | idade maxima da odometria enviada ao ArduPilot | `0.2` | 0.01 … 2.0 | — | pose atrasada gera erro proporcional a velocidade | limite inicial de 200 ms |
| `external_nav_bridge.max_translation_jump` | m | maior deslocamento aceito entre amostras consecutivas | `0.5` | 0.01 … 10.0 | — | rejeita reset e loop closure antes do EKF3 | 0.5 m por amostra excede o envelope operacional inicial |
| `external_nav_bridge.max_angular_jump` | rad | maior rotacao aceita entre amostras consecutivas | `0.8` | 0.01 … 3.141593 | — | rejeita salto de orientacao antes do EKF3 | 0.8 rad por amostra e limite inicial conservador |

### `cuvslam`

Proprietário: `imav_localization/cuvslam.launch.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `cuvslam.num_cameras` | camera | quantidade de imagens calibradas entregues ao cuVSLAM | `2` | 2 … 3 | `sim_cuvslam_3cam` | valor diferente das entradas conectadas impede tracking | dois para a referencia estereo; tres apenas no experimento com camera inferior |
| `cuvslam.min_num_images` | imagem | quantidade minima de imagens sincronizadas exigida por ciclo | `2` | 2 … 3 | `sim_cuvslam_3cam` | aceitar menos entradas muda a geometria usada entre ciclos | tres no benchmark principal prova participacao da camera inferior |
| `cuvslam.multicam_mode` | - | estrategia interna do cuVSLAM, 0 moderada, 1 desempenho, 2 precisao | `1` | 0 … 2 | — | modos mais caros podem reduzir a frequencia abaixo do limite de voo | modo 1 e o default instalado e preserva a referencia de duas cameras |
| `cuvslam.image_width` | px | largura esperada das imagens retificadas no driver ZED de hardware | `1280` | 64 … 2048 | `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m1_perception`, `sim_m1_traverse`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek`, `sim_mapping`, `sim_precision`, `sim_rtabmap_legacy`, `sim_smoke`, `sim_validation` | valor diferente da CameraInfo impede calibracao coerente | modo HD720 da ZED Mini |
| `cuvslam.image_height` | px | altura esperada das imagens retificadas no driver ZED de hardware | `720` | 64 … 2048 | `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m1_perception`, `sim_m1_traverse`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_hotbox`, `sim_m3_seek`, `sim_mapping`, `sim_precision`, `sim_rtabmap_legacy`, `sim_smoke`, `sim_validation` | valor diferente da CameraInfo impede calibracao coerente | modo HD720 da ZED Mini |
| `cuvslam.stereo_sync_tolerance_ms` | ms | diferenca maxima de timestamp entre imagens do par estereo | `5.0` | 0.1 … 50.0 | — | tolerancia larga associa imagens de instantes diferentes | sensores simulados compartilham o mesmo passo; 5 ms detecta regressao |
| `cuvslam.image_jitter_threshold_ms` | ms | intervalo maximo aceito entre pares estereo consecutivos | `50.0` | 1.0 … 200.0 | — | valor curto rejeita a cadencia normal; valor largo demora a detectar perda de quadros | camera a 30 Hz tem periodo de 33.3 ms; 50 ms admite jitter observado sem esconder a perda de dois quadros |

### `rtabmap_mapping`

Proprietário: `imav_localization/rtabmap_mapping.launch.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `rtabmap_mapping.approx_sync` | - | permite sincronizacao aproximada apenas no consumidor global | `False` | `true` \| `false` | — | nao altera a odometria local nem a pose enviada ao EKF3 | false na simulacao porque o par tem timestamps sincronizados |

### `command_arbiter`

Proprietário: `imav_autonomy/command_arbiter.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `command_arbiter.max_ttl` | s | TTL maximo aceito numa proposta; proposta mais longa e rejeitada | `0.3` | 0.01 … 5.0 | — | TTL longo mantem um comando vencido valendo | teto conservador ligado a 0.35 m/s e margem de 0.1 m |

### `safety_shield`

Proprietário: `imav_autonomy/safety_shield.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `safety_shield.timeout` | s | idade maxima de comando, /scan e odometria para deixar passar | `0.5` | 0.05 … 5.0 | — | timeout longo aplica comando sobre sensor velho | 0.5 s = 10 varreduras a 20 Hz |
| `safety_shield.max_speed` | m/s | teto de velocidade horizontal deixado passar | `0.7` | 0.05 … 3.0 | — | teto alto exige distancia de frenagem maior que o alcance do LiDAR | subiu de 0.35 para 0.70 por causa da travessia a 0.6 m/s. A frenagem continua sendo o limite real - pela abertura o LiDAR ve 3.196 m, e a parada so alcanca isso perto de 1.6 m/s. Nao e calibracao de hardware |
| `safety_shield.max_climb_rate` | m/s | teto de velocidade vertical deixado passar | `0.4` | 0.0 … 2.0 | — | subida sem limite esvazia a margem de frenagem vertical, que so tem rangefinder | 0.40 m/s sobe os 0.90 m entre a janela e o teto em 2.3 s, e para em 0.28 m com a frenagem do perfil |
| `safety_shield.max_altitude` | m | teto de altitude acima do ponto de decolagem | `2.5` | 0.5 … 6.0 | — | nada mede para cima; o teto e a unica protecao contra subir contra a estrutura | topo dos postes da barra no imav2026_arena e 2.00 m, entao a barra nao pode estar acima disso; 2.50 da 0.50 m de folga e fica bem abaixo dos 4 m da gaiola |
| `safety_shield.max_yaw_rate` | rad/s | teto de velocidade angular em yaw | `0.35` | 0.05 … 3.0 | — | yaw rapido borra a estereo e derruba o tracking | limite inicial de bancada; exige calibracao em voo |
| `safety_shield.deceleration` | m/s^2 | desaceleracao suposta no modelo de frenagem | `0.5` | 0.05 … 10.0 | — | superestimar frena tarde demais | valor conservador; nao medido em voo |
| `safety_shield.latency` | s | latencia suposta entre decidir e o motor responder | `0.2` | 0.0 … 2.0 | — | subestimar encurta a distancia de parada calculada | cadeia proposta->arbiter->shield->bridge->DDS nao medida ponta a ponta |
| `safety_shield.margin` | m | folga somada a distancia de parada | `0.1` | 0.0 … 2.0 | — | margem zero aceita parar encostado | valor conservador |
| `safety_shield.self_radius` | m | raio da propria fuselagem visto pela varredura: ecos mais perto que isto sao o veiculo, nao obstaculo | `0.2` | 0.05 … 0.5 | — | pequeno demais deixa o anel de ecos proprios dentro do corredor e o escudo veta tudo; grande demais esconde um obstaculo encostado, que a frenagem tambem nao evitaria | 0.20 m: em voo o anel de ecos proprios vai de 0.10 a 0.19 m (runs 20260913T073832 e 203850); e uma propriedade do veiculo, independente do raio do corredor |
| `safety_shield.radius` | m | raio do drone somado ao veto de obstaculo | `0.23` | 0.05 … 1.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | raio menor que o envelope aceita rota que raspa | envelope 0.333/2 = 0.167 mais 0.063 de folga |
| `safety_shield.persistence` | s | quanto tempo uma deteccao continua valendo sem novo eco | `0.5` | 0.05 … 10.0 | — | persistencia curta faz poste fino sumir num unico quadro sem retorno | 0.5 s = 10 varreduras a 20 Hz |

### `vehicle_command_bridge`

Proprietário: `imav_autonomy/vehicle_command_bridge.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `vehicle_command_bridge.invert_body_y` | - | compensa AP_DDS que entrega Y ROS diretamente a body_to_earth FRD | `False` | `true` \| `false` | `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m1_gps_hover`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | usar apenas com firmware conferido; sinal incorreto afasta do alvo | AP_DDS_ExternalControl.cpp no commit cbe0c39: vector x,y,-z antes de body_to_earth; ensaio GPS usa compensacao |
| `vehicle_command_bridge.timeout` | s | idade maxima do comando seguro aceito antes de zerar | `0.3` | 0.05 … 5.0 | — | unico ponto que fala com o ArduPilot; timeout longo prolonga comando morto | menor que safety_shield.timeout de proposito |
| `vehicle_command_bridge.max_speed` | m/s | teto final de velocidade horizontal, redundante com o do shield | `0.7` | 0.05 … 3.0 | — | ultima barreira antes do /ap/cmd_vel | igual a safety_shield.max_speed por decisao, nao por acaso; subiram juntos para 0.70 |
| `vehicle_command_bridge.max_climb_rate` | m/s | teto final de velocidade vertical, redundante com o do shield | `0.4` | 0.0 … 2.0 | — | ultima barreira; quem julga o que ha embaixo e acima e o shield | igual a safety_shield.max_climb_rate por decisao, nao por acaso |
| `vehicle_command_bridge.max_yaw_rate` | rad/s | teto final de yaw, redundante com o do shield | `0.35` | 0.05 … 3.0 | — | ultima barreira antes do /ap/cmd_vel | igual a safety_shield.max_yaw_rate |

### `perception`

Proprietário: `imav_autonomy/perception/rgbd_nodes.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `perception.max_rate` | Hz | taxa maxima de processamento RGB-D | `8.0` | 1 … 30 | — | carga adicional pode reduzir a odometria | 8 Hz limita carga; StereoSGBM bidirecional medido em cerca de 96 ms na RTX 3060 host CPU |
| `perception.min_depth` | m | menor distancia usada na estimativa | `0.3` | 0.1 … 2 | — | abaixo do alcance metrico rejeitar estimativa | 0.3 m e limite inicial do prototipo |
| `perception.max_depth` | m | maior distancia aceita para pose e depth | `12.0` | 2 … 20 | — | limita erro de estereo em objetos distantes | 12 m permite distinguir a janela distante da missao 2 |
| `perception.max_age` | s | idade maxima de imagem e depth | `0.25` | 0.05 … 1 | — | imagem atrasada desloca alvo em movimento | 250 ms inicial; verificar latencia medida |
| `perception.sync_tolerance` | s | diferenca maxima entre RGB e depth | `0.005` | 0.001 … 0.05 | — | associar quadros diferentes desloca bordas | 5 ms; simulacao publica stamps identicos |
| `perception.window_confirmation_time` | s | tempo minimo de observacoes geometricas consistentes antes de travar uma janela | `0.4` | 0.1 … 3.0 | — | valor curto permite que um unico falso positivo vire alvo imutavel | 0.40 s cobre pelo menos quatro observacoes no teto de 8 Hz; uma observacao nunca trava |
| `perception.window_side_support_min` | - | suporte minimo de painel exigido separadamente em cada lado da abertura | `0.55` | 0.1 … 1.0 | — | valor baixo deixa uma media global esconder um lado totalmente ausente | 0.55 exige maioria medida por lado sem exigir que a faixa externa inteira tenha retorno |
| `perception.window_size_tolerance` | - | erro relativo maximo da largura e altura medidas no plano contra a classe esperada | `0.2` | 0.02 … 0.5 | — | tolerancia larga aceita um retangulo do fundo com outra escala como janela da missao | 0.20 cobre a granularidade de depth do ADR 0008 sem reutilizar a escala do PnP |
| `perception.blue_frame_inner_width` | m | largura da borda interna pintada da janela azul, alvo do PnP | `0.57` | 0.1 … 2 | — | dimensao errada escala a pose PnP na direcao do raio | molduras blue do imav2026_arena, barras de 0.03 centradas na borda do vao; medido por test_window_perception |
| `perception.blue_aperture_width` | m | largura do vao passavel da janela azul, atras da moldura | `0.6` | 0.1 … 2 | — | usar a borda pintada como vao subestima a folga do envelope | rulebook V3 600 x 500 mm; painel OSB do imav2026_arena |
| `perception.blue_frame_inner_height` | m | altura da borda interna pintada da janela azul, alvo do PnP | `0.47` | 0.1 … 2 | — | dimensao errada escala a pose PnP na direcao do raio | molduras blue do imav2026_arena, barras de 0.03 centradas na borda do vao; medido por test_window_perception |
| `perception.blue_aperture_height` | m | altura do vao passavel da janela azul, atras da moldura | `0.5` | 0.1 … 2 | — | usar a borda pintada como vao subestima a folga do envelope | rulebook V3 600 x 500 mm; painel OSB do imav2026_arena |
| `perception.red_frame_inner_width` | m | largura da borda interna pintada da janela vermelha, alvo do PnP | `0.37` | 0.1 … 2 | — | dimensao errada escala a pose PnP na direcao do raio | molduras red do imav2026_arena, barras de 0.03 centradas na borda do vao; medido por test_window_perception |
| `perception.red_aperture_width` | m | largura do vao passavel da janela vermelha, atras da moldura | `0.4` | 0.1 … 2 | — | usar a borda pintada como vao subestima a folga do envelope | rulebook V3 400 x 400 mm; painel OSB do imav2026_arena |
| `perception.red_frame_inner_height` | m | altura da borda interna pintada da janela vermelha, alvo do PnP | `0.37` | 0.1 … 2 | — | dimensao errada escala a pose PnP na direcao do raio | molduras red do imav2026_arena, barras de 0.03 centradas na borda do vao; medido por test_window_perception |
| `perception.red_aperture_height` | m | altura do vao passavel da janela vermelha, atras da moldura | `0.4` | 0.1 … 2 | — | usar a borda pintada como vao subestima a folga do envelope | rulebook V3 400 x 400 mm; painel OSB do imav2026_arena |
| `perception.depth_tolerance` | m | residuo maximo de depth ao plano da janela | `0.15` | 0.01 … 0.5 | — | tolerancia alta associa fundo a moldura | 0.15 m inicial; comparar profundidade com PnP |
| `perception.gate_depth` | m | alcance util; alem disso o pixel conta como longe, nao como desconhecido | `5.0` | 1 … 20 | — | alcance alto traz o fundo para dentro do vao e apaga o degrau | 5 m isola a estrutura proxima; rever com o erro da ZED a distancia |
| `perception.surface_facing_min` | - | cosseno minimo entre a normal da superficie de suporte e o eixo optico | `0.5` | 0.1 … 1 | — | sem isto o plano dominante de longe e o chao, e tudo acima dele vira falso vao | medido no dataset - painel a 1.2 m da |nz| 1.00, chao a 2.0 m da 0.01. 0.5 aceita o painel ate 60 graus de obliquidade e recusa o chao com folga |
| `perception.behind_close_px` | px | fechamento morfologico na regiao atras do plano, antes de rotular | `1` | 1 … 41 | — | fechamento largo funde o vao com o que estiver perto dele e inventa abertura maior | medido no dataset: alem de 2 m a regiao atras fragmentava em 48 a 75 pedacos abaixo da area minima, com o vao inteiro valendo 7700 px |
| `perception.min_surface_area_px` | px2 | area minima de uma regiao proxima para ela servir de superficie de suporte | `8000` | 200 … 300000 | — | valor baixo trata respingo de ruido como painel e inventa vao atras dele | a busca parte da superficie e nao da regiao distante; 8000 px2 em 640x480 sao 2.6% da imagem, bem abaixo do painel visto a 4 m e bem acima de respingo |
| `perception.min_opening_area_px` | px2 | area minima da regiao longe para virar abertura candidata | `400` | 50 … 200000 | — | valor alto perde janela distante; baixo aceita buraco de ruido | 400 px2 em 640x480; escala com o quadrado da resolucao |
| `perception.opening_evidence_ratio` | - | fracao do vao que precisa ter leitura valida de profundidade | `0.3` | 0.05 … 1 | — | sem evidencia positiva de fundo, trecho sem textura cercado por superficie proxima vira janela inventada | ausencia de leitura nao e prova de vao (ADR 0008). O codigo tratava buraco sem retorno como degrau infinito e aceitava, o que produzia quadrado no fundo da cena com muita frequencia |
| `perception.dark_opening_ratio` | - | fracao de um vao SEM profundidade que precisa ser escura na imagem de cor para ele valer como vao de interior escuro (sala escura da Missao 2); so se aplica depois de o room_inspect pedir a travessia | `0.8` | 0.3 … 1 | — | baixa demais aceita trecho sem textura que nao e escuro; e a excecao ao ADR 0008, confinada a travessia da sala | 0.8; run 20260920T110132: o vao azul da sala nunca virou candidato porque o interior preto nao da profundidade a estereo |
| `perception.dark_opening_value` | - | brilho (maior dos tres canais, 0-255) abaixo do qual um pixel conta como escuro para dark_opening_ratio; nao e luminancia, porque a moldura azul tem luminancia ~29 | `40.0` | 1.0 … 200.0 | — | alta demais chama de escuro um painel apenas sombreado | 40: o interior da sala na camera frontal fica abaixo de 20; o OSB iluminado do hall, acima de 120 |
| `perception.opening_far_ratio` | - | fracao do buraco que precisa estar alem do alcance | `0.5` | 0.1 … 1 | — | valor baixo aceita recorte raso; alto perde vao com obstaculo atras | 0.5 tolera a barra vermelha vista atraves da janela, que ocupa poucos pixels |
| `perception.surround_ring_px` | px | largura do anel externo onde a superficie de suporte e testada | `25` | 3 … 120 | — | anel estreito nao ve o painel; largo invade outro objeto | medido em 640x480 a 1.6 m, erro de normal do plano por raio do anel - 15 px 4.05 deg, 25 px 2.84 deg, 40 px 4.64 deg, 60 px 4.76 deg. Acima de 25 o anel come a estrutura vizinha |
| `perception.surround_near_ratio` | - | fracao do anel que precisa estar dentro do alcance | `0.7` | 0.1 … 1 | — | valor baixo aceita barra, que nao tem superficie em volta | 0.7 rejeita barra e poste, aceita janela em painel |
| `perception.surround_plane_tolerance` | m | residuo maximo do ajuste de plano no anel de suporte | `0.08` | 0.01 … 1 | — | sem planaridade o suporte pode ser um amontoado de objetos | 0.08 m acomoda o ruido de estereo medido a 3 m |
| `perception.background_step_m` | m | degrau minimo entre o fundo do vao e a moldura | `0.5` | 0.05 … 5 | — | degrau pequeno aceita quadrado pintado em superficie plana | 0.5 m; abaixo disso o estereo simulado preenche o vao |
| `perception.border_colour_ratio` | - | fracao minima do anel fino com a cor vencedora, que ainda precisa dobrar a segunda | `0.15` | 0.05 … 1 | — | valor baixo classifica buraco sem pintura; alto perde janela distante, onde a tinta ocupa menos pixels | 0.15; a 2.4 m a barra de 30 mm ocupa 4 px num anel de 9 px |
| `perception.quad_match_px` | px | distancia maxima entre o centro do buraco de depth e o da cor | `30` | 5 … 300 | — | valor alto casa a abertura errada quando ha duas janelas juntas | 30 px em 640x480; as duas janelas da arena distam mais que isso |
| `perception.red_h_low_max` | HSV | limite superior do ramo baixo do vermelho, que envolve o zero | `8` | 0 … 40 | — | faixa larga engole o cobre da missao 4 | tinta vermelha em H=0, cobre em H=10.3; 8 exclui o cobre. Tapete e barra vermelha tambem estao em H=0 e so a geometria os separa |
| `perception.red_h_high_min` | HSV | limite inferior do ramo alto do vermelho | `170` | 140 … 179 | — | faixa larga engole magenta | 170 inicial; validar contra o tapete vermelho da arena |
| `perception.max_aspect_error` | - | erro relativo de proporcao aceito na pose ancorada no plano do painel | `0.1` | 0.01 … 1 | — | valor alto aceita plano errado; baixo devolve a pose ao IPPE, que erra a normal de frente | medido a 1.6 m - janela azul 0.047, vermelha 0.220. 0.10 aceita a azul e recusa a vermelha, cujo plano ainda nao serve |
| `perception.scan_max_age` | s | diferenca maxima entre o carimbo do scan e o da imagem | `0.3` | 0.02 … 1 | — | scan velho carrega a guinada de uma parede da qual o veiculo ja virou | 0.30 s; a varredura sai do mesmo quadro de profundidade, a 8 Hz, e pode chegar um quadro atrasada (ADR 0020) |
| `perception.scan_plane_tolerance` | m | distancia ao plano de visao para um eco contar como do painel | `0.25` | 0.05 … 1 | — | portao apertado descarta as pontas da parede, que sao o que carrega o angulo | o plano de visao erra ate 7 graus, o que desloca 0.12 m a 1 m de distancia; 0.25 cobre isso e o RANSAC rejeita o resto |
| `perception.scan_line_tolerance` | m | residuo maximo de um eco a reta ajustada | `0.03` | 0.005 … 0.2 | — | valor alto funde o painel com o que se ve pelo vao | medido com o LiDAR: ruido 0.01 m, 0.03 sao tres desvios. A varredura estereo e mais ruidosa e o valor precisa ser medido de novo (ADR 0020) |
| `perception.scan_min_points` | - | numero minimo de ecos na reta do painel | `20` | 5 … 500 | — | poucos ecos dao um angulo que parece preciso e nao e | medido com 69 ecos a 1.7 m, residuo 10.6 mm, erro 0.14 deg |
| `perception.scan_max_disagreement_deg` | deg | desalinhamento maximo entre a reta da varredura e o plano achado pela visao | `25.0` | 2 … 80 | — | sem este teste o RANSAC prefere a parede do corredor, longa e na direcao do olhar | o plano de visao erra ate 7 graus; 25 aceita o painel real e recusa a parede lateral, medida com 15 m de extensao contra 1.5 m do painel |
| `perception.scan_min_span` | m | extensao minima dos ecos ao longo da reta | `0.3` | 0.1 … 5 | — | a precisao angular e ruido dividido por extensao; trecho curto nao serve | 0.010 m / 0.30 m da 1.9 deg no pior caso, ainda melhor que os 16 deg do IPPE |
| `perception.max_reprojection_error` | px | erro RMS maximo de projecao dos cantos | `3.0` | 0.1 … 10 | — | erro alto aceita quadrilatero mal localizado | 3 px inicial em 640x480 |
| `perception.approach_distance` | m | distancia dos marcadores de entrada e saida ao centro | `0.6` | 0.2 … 2 | — | marcadores nao certificam corredor livre | 0.6 m para visualizacao; nao comanda voo |
| `perception.blue_h_min` | HSV | limite inferior de matiz azul no OpenCV | `90` | 0 … 179 | — | limiar incorreto mistura outras classes | 90 inicial; validar iluminacao |
| `perception.blue_h_max` | HSV | limite superior de matiz azul no OpenCV | `135` | 0 … 179 | — | limiar incorreto perde moldura | 135 inicial; validar iluminacao |
| `perception.saturation_min` | HSV | saturacao minima da moldura | `110` | 0 … 255 | — | valor baixo confunde madeira com tinta; alto perde moldura sombreada | fotos da arena montada (docs/REAL ARENA PHOTOS2.png, 21/set/2026): moldura azul S p25/p50 = 144/154, barra azul 126/135, barra vermelha 138/151, moldura vermelha 168/178; OSB real S~65 (matiz 24, fora das faixas). Com 160 a mascara cobria 29 % da moldura azul e 5 % da barra azul; com 110, 96 % e 94 %. O imav2026.material foi igualado a essas cores (ADR 0030); o papelao do simulador continua em S=124, matiz 17, fora das faixas |
| `perception.value_min` | HSV | brilho minimo da moldura | `40` | 0 … 255 | — | rejeicao excessiva perde alvo sombreado | 40 inicial |
| `perception.min_contour_area_px` | px2 | area minima do buraco para virar candidato | `100` | 20 … 20000 | — | valor alto descarta janela distante; baixo aceita ruido azul | 100 px2 em 640x480; escala com o quadrado da resolucao, revisar em 1280x720 da ZED |
| `perception.min_quad_side_px` | px | menor lado aceito no quadrilatero, contra quad degenerado | `8` | 3 … 200 | — | lado curto produz pose PnP instavel | 8 px em 640x480; escala linear com a resolucao |
| `perception.window_colour` | - | cor da abertura da primeira travessia: blue, red ou any | `blue` | — | — | a vermelha (400 x 400) deixa 33 mm por lado para o envelope de 0.333; a azul (600 x 500), 133 | V4 Tab. 2: 1 pt por janela vermelha, 0.5 pt por azul; ADR 0019 rev. 5 |
| `perception.window_colour_after_release` | - | cor da abertura procurada depois do bastao dos tubos (janela 2): blue, red ou any | `blue` | — | `sim_m1_gps_circuit` | mesma folga da chave anterior; o tube_pass entrega em frente ao vao pedido (tube_pass.recentre_offset; na arena montada em 21/set/2026 a vermelha esta em y = -0.35 e a azul em y = +0.35) | ADR 0019 rev. 5 |
| `perception.bar_classes` | - | cores de barra que o detector procura, separadas por virgula | `red` | — | `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | incluir uma cor sem manobra definida so cria chance de recusar a manobra errada | barra azul se passa por baixo e essa manobra nao existe; a travessa azul do portao ja fora tomada por barra em voo |
| `perception.bars_after_gate` | - | so procurar barra depois que a travessia do portao terminar | `False` | `true` \| `false` | `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | com true, um perfil sem o comportamento de portao nunca arma o detector de barra | medido em voo, o quadro passa de 44 ms para 81 ms com o detector de barra ligado |
| `perception.bar_min_area_px` | px2 | area minima de uma mancha de cor para ser examinada como barra | `300` | 50 … 200000 | — | valor baixo examina respingo de cor; alto perde barra distante | 300 px2 em 640x480; a barra de 60 mm a 2 m ocupa ~10 px de altura |
| `perception.bar_row_ratio` | - | fracao do pico do perfil por linha abaixo da qual o trecho da barra termina | `0.5` | 0.1 … 1 | — | valor baixo funde a barra com o carpete pelos postes que os ligam | 0.5; a linha da barra tem centenas de px e a do poste, dezenas |
| `perception.bar_min_thickness_px` | px | espessura minima da faixa para contar como barra | `3` | 1 … 100 | — | valor 1 aceita lasca de uma linha, que ganha a selecao pela mais alta | a barra de 60 mm a 5 m ocupa 3.8 px com fy=320 |
| `perception.bar_geom_max_thickness_px` | px | espessura maxima para publicar o alcance pela espessura sem alcance estereo | `96` | 8 … 200 | — | alto demais da alcance a qualquer mancha da cor; baixo demais deixa a barra de perto sem alcance | 96 px: 0.06 m a 0.20 m (ADR 0022: a janela 1 entrega a 0.35-0.45 m da vermelha, 50-60 px, e com 64 a barra rastreada ficava sem alcance nos runs 20260914T215206, 220852 e 222221); a vermelha a 0.8 m mede 25-43 px, o fantasma azul do run 20260913T075635 media 103 e continua fora |
| `perception.ground_search_top` | - | fracao da altura da imagem a partir da qual o chao e procurado | `0.5` | 0.1 … 0.95 | — | valor baixo mistura parede e obstaculo no ajuste do chao | 0.5; com a camera nivelada o chao fica na metade de baixo |
| `perception.ground_plane_tolerance` | m | distancia ao plano ajustado dentro da qual o pixel conta como chao | `0.1` | 0.01 … 1 | — | tolerancia larga apaga obstaculo baixo junto com o chao | 0.1 m; mesma ordem do residuo do carpete texturizado |
| `perception.ground_level_min` | - | cosseno minimo entre a normal do plano e a vertical para ser chao | `0.8` | 0.1 … 1 | — | valor baixo apaga painel frontal como se fosse chao | 0.8; o carpete da 1.00 e um painel frontal da 0.00 |
| `perception.ground_min_points` | px | pixels com retorno na metade de baixo para tentar ajustar o chao | `2000` | 100 … 200000 | — | ajuste com poucos pontos inventa um chao que nao foi medido | 2000 px em 640x480 |
| `perception.bar_coverage_ratio` | - | fracao da largura da faixa que precisa estar pintada para ser barra | `0.95` | 0.1 … 1 | — | valor baixo aceita o par de postes, que abrange a mesma largura | 0.95; medido, 0.08 no par de postes contra 1.00 na barra, varredura monotona ate 0.95 |
| `perception.bar_min_aspect` | - | razao comprimento/espessura minima da faixa para ser barra e nao poste | `6.0` | 1 … 100 | — | valor baixo aceita poste e mancha quadrada como barra | barra medida entre 12 e 18 a 0.4-1.3 m; poste fica abaixo de 1 |
| `perception.bar_min_span_px` | px | comprimento minimo da faixa na imagem | `60` | 10 … 2000 | — | valor baixo aceita fragmento de moldura como barra | 60 px; a barra de 1.5 m a 5 m ocupa 96 px em 640x480 |
| `perception.bar_depth_percentile` | % | percentil da profundidade dentro da faixa tomado como alcance da barra | `10.0` | 1 … 50 | — | percentil alto le o fundo que vaza entre os pixels da barra | p10 da 0.78/0.97/1.26 para 0.80/1.00/1.30; a mediana da 6.7 |
| `perception.bar_depth_evidence` | - | fracao da faixa com retorno para o alcance valer como medido | `0.25` | 0.05 … 1 | — | valor baixo publica alcance sustentado por ruido | 0.25; abaixo de 0.8 m a barra horizontal nao devolve retorno nenhum |
| `perception.bar_thickness_min_m` | m | menor diametro que a espessura e o alcance podem implicar juntos | `0.02` | 0.005 … 0.5 | — | valor alto recusa alcance bom de barra vista de viés, que encurta | 0.02 m; os quadros bons do dataset implicam 56 a 83 mm |
| `perception.bar_thickness_max_m` | m | maior diametro que a espessura e o alcance podem implicar juntos | `0.2` | 0.02 … 2 | — | valor alto deixa publicar alcance de fundo como se fosse da barra | 0.2 m; o alcance errado de 3.58 m a 0.60 m implicava 300 mm |
| `perception.bar_diameter_red` | m | diametro do tubo da barra vermelha, para o alcance pela espessura aparente | `0.06` | 0.01 … 0.3 | — | diametro errado escala o alcance geometrico e a cota do topo | 0.06 m: cilindro r=0.03 do asset (model.sdf); o rulebook fixa o tubo e so muda a altura |
| `perception.bar_diameter_blue` | m | diametro do tubo das barras azuis, para o alcance pela espessura aparente | `0.05` | 0.01 … 0.3 | — | diametro errado escala o alcance geometrico e a cota do fundo | 0.05 m: cilindros r=0.025 do asset (model.sdf) |
| `perception.bar_probe_px` | px | altura da faixa sondada acima e abaixo da barra | `40` | 4 … 400 | — | faixa curta cai dentro da propria barra; longa sai da cena | 40 px em 640x480 |
| `perception.bar_probe_evidence` | - | fracao da sonda com retorno para o fundo valer como conhecido | `0.3` | 0.05 … 1 | — | sonda sem retorno e condicao desconhecida, nao e espaco livre | 0.3; sonda fora da imagem devolve zero e cai neste portao |
| `perception.bar_standoff_m` | m | quanto o fundo acima e abaixo precisa estar alem da barra | `0.15` | 0.05 … 5 | — | valor baixo aceita moldura pintada em painel, que nao tem fundo atras | 0.15 (ADR 0022): azuis a 0.40 m vistas de cima a ~0.8 m tem o chao sondado so 0.3-0.5 m alem delas e com 0.5 a da frente era rejeitada (runs 20260914T221823 a 232351); moldura pintada (degrau 0) e carpete (degrau negativo) seguem fora. Antes 0.5, o mesmo degrau do background_step_m do detector de vao |
| `perception.bar_rim_overlap` | - | fracao da faixa sobre o anel de uma abertura a partir da qual ela e moldura, e nao barra | `0.05` | 0.05 … 1 | — | valor alto deixa a travessa de um portao virar obstaculo e abortar a travessia dele | 0.05; medido, derruba as travessas da janela azul de 24 para 2 sem custar nada a barra vermelha (93%) |
| `perception.bar_confirmation_time` | s | persistencia visual minima para uma faixa virar track confirmada de barra | `0.25` | 0.1 … 2.0 | — | valor curto aceita um respingo vermelho de um unico quadro como obstaculo da missao | 0.25 s corresponde a tres quadros no teto de 8 Hz e nao usa um frame isolado |
| `perception.bar_exit_margin_ratio` | - | faixa inferior da imagem na qual a barra precisa estar antes de uma saida visual ser possivel | `0.12` | 0.02 … 0.4 | — | margem grande chama desaparecimento no centro da imagem de saida pela borda | 0.12 reserva os ultimos 58 px em 480p para observar movimento coerente ate a borda |
| `perception.bar_missing_time` | s | ausencia minima depois da extrapolacao cruzar a borda para declarar CLEARED_VISUAL | `0.35` | 0.1 … 2.0 | — | valor curto libera por uma unica falha de segmentacao | 0.35 s exige tres quadros ausentes no teto de 8 Hz depois de uma track confirmada |
| `perception.border_band_px` | px | largura da faixa sobre a borda onde o depth e amostrado | `9` | 3 … 60 | — | faixa larga demais pega o fundo visto pelo vao e falsifica a verificacao | 9 px cobre a barra de 30 mm a 2.9 m em 640x480 (3.3 px); refazer a conta para a ZED |

### `stereo_depth`

Proprietário: `imav_autonomy/perception/stereo_geometry.py` · parâmetro ROS · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `stereo_depth.disparities` | px | numero de disparidades, multiplo de 16 | `96` | 16 … 256 | — | alcance de busca insuficiente invalida objetos proximos | 96 cobre baseline 63 mm e fx 320 px a 0.3 m |
| `stereo_depth.block_size` | px | janela impar do StereoSGBM | `5` | 3 … 15 | — | blocos grandes misturam borda e fundo | 5 inicial para imagens 640x480 |
| `stereo_depth.threads` | - | threads OpenCV para o StereoSGBM (cv2.setNumThreads) | `4` | 1 … 16 | — | mais threads que nucleos livres atrasa a profundidade em vez de acelerar; latencia acima de perception.max_age derruba medicoes | 195 ms/par com 1 thread, 640x480, 96 disparidades, 14/set/2026; 4 escolhido para 16 nucleos, sem medida ainda |

### `window_traverse`

Proprietário: `imav_autonomy/precision/window_traverse.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `window_traverse.align_distance` | m | distancia camera-painel para o ensaio de alinhamento | `1.0` | 0.8 … 3.0 | — | reserva distancia para corrigir sem entrar na moldura | 1.0 m (ADR 0022): a janela 2 fica 1,0 m depois do poste de tras do quadro de tubos; 1.5 m recuava 0.8 m para dentro do quadro. O plano de ensaios original pedia 1.5 |
| `window_traverse.distance_tolerance` | m | banda de parada em torno da distancia de ensaio | `0.08` | 0.01 … 0.2 | — | banda grande demais mascara erro longitudinal | 0.08 m inicial; deve ser confrontado com a verdade em voo |
| `window_traverse.vertical_tolerance` | m | erro vertical maximo para permitir avanco | `0.08` | 0.01 … 0.12 | — | altura fora da banda veta translacao frontal; nao ha comando vertical | 0.08 m menor que a meia folga vertical de 0.17 m do vao azul |
| `window_traverse.hold_duration` | s | permanencia continua no alinhamento antes de avancar | `3.0` | 1.0 … 20.0 | — | deteccao isolada nao libera passagem | 3 s correspondem a aproximadamente vinte deteccoes RGBD |
| `window_traverse.acquisition_range` | m | alcance maximo para adquirir janela nesta abordagem local | `4.0` | 1.0 … 6.0 | — | rejeita a janela identica distante da missao 2 | 4 m cobre o primeiro painel desde o ponto de partida da arena |
| `window_traverse.association_distance` | m | distancia maxima em odom da deteccao ao alvo adquirido | `0.4` | 0.05 … 0.5 | — | alvo perdido nao pode saltar para outra janela | 0.4 m e muito menor que a separacao dos paineis; valor inicial de ensaio |
| `window_traverse.handover` | - | ao chegar em done, calar em vez de propor zero, entregando o veiculo ao proximo comportamento | `False` | `true` \| `false` | `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | com false o no segura zero para sempre e nenhum comportamento seguinte consegue comandar | duas fontes precision sao escolhidas pelo carimbo mais novo, entao zeros alternariam com o comportamento seguinte |
| `window_traverse.stop_stage` | - | ultimo estagio permitido - hover, align, approach, traverse, done | `hover` | — | `sim_m1_align`, `sim_m1_approach`, `sim_m1_cross`, `sim_m1_gps_align`, `sim_m1_gps_bar`, `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m1_gps_full_attempt`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | cada estagio so e liberado depois que o anterior produziu numero medido | erro lateral de controle e deriva no trecho cego nunca foram medidos; hover e o unico estagio com evidencia |
| `window_traverse.align_gain` | 1/s | ganho de erro angular para velocidade lateral | `1.2` | 0.1 … 5 | — | ganho alto oscila perto do alvo, e o orcamento lateral e 133 mm | 1.2 da 0.21 m/s a 10 graus de erro, dentro do teto lateral |
| `window_traverse.lateral_tolerance` | m | deslocamento lateral aceito como alinhado | `0.05` | 0.005 … 0.5 | `sim_m1_gps_circuit`, `sim_m2_room` | tolerancia larga entra torto no vao; apertada demais nunca abre o portao de avanco | em metros para comparar direto com a folga de 133 mm por lado. O teto angular anterior de 0.02 rad valia 30 mm a 1.5 m, mais apertado que o ruido de rumo medido em voo (desvio 3.12 graus), e o avanco quase nunca era liberado |
| `window_traverse.coast_timeout` | s | quanto tempo seguir o alvo travado em odom sem deteccao nova | `1.5` | 0.0 … 5 | — | extrapolar demais comanda contra uma janela que pode ter sido mal localizada | voo medido teve 94 perdas de deteccao em 240 s, bloco visivel mediano de 0.35 s; 1.5 s cobre a piscada sem inventar trajetoria |
| `window_traverse.approach_speed` | m/s | velocidade de aproximacao a janela | `0.2` | 0.05 … 1 | — | a percepcao roda a 6.8 Hz; cada quadro percorrido gasta orcamento lateral | 0.20 m/s gasta 29 mm entre correcoes, 22% da folga de 133 mm |
| `window_traverse.crossing_speed` | m/s | velocidade da travessia, separada da aproximacao | `0.4` | 0.05 … 1.5 | — | rapido demais passa do que o LiDAR enxerga pela abertura; devagar demais acumula deriva no trecho cego | o trecho cego e 0.60 m, e deriva acumula com tempo e nao com distancia - 0.6 m/s cruza em 1.0 s contra 3.0 s a 0.2 m/s. Pela abertura o LiDAR devolve 3.196 m (barra vermelha), e a parada a 0.6 m/s mais o raio da 0.81 m |
| `window_traverse.max_vertical_speed` | m/s | teto da correcao vertical para centrar na janela | `0.25` | 0.05 … 1.0 | — | acima do max_climb_rate do escudo a proposta inteira e recusada, inclusive a correcao lateral | 0.25 m/s, abaixo do max_climb_rate de 0.40 do ADR 0015 |
| `window_traverse.max_lateral_speed` | m/s | teto das correcoes lateral e vertical | `0.15` | 0.05 … 1 | — | correcao rapida demais vira oscilacao dentro do vao | 0.15; com 0.25 e ganho 1.2 o alinhamento cruzou o zero 8 vezes em 495 amostras (run 20260914T025237) |
| `window_traverse.lateral_damping` | - | ganho amortecedor sobre a velocidade lateral e vertical medidas (odom), subtraido do termo proporcional | `0.8` | 0 … 5 | — | amortecimento alto atrasa a chegada ao alinhamento; sem ele a malha de velocidade do autopiloto, que atrasa, faz o proporcional puro cacar o alvo | 0.8; sem amortecimento o erro lateral teve desvio-padrao 26 mm, faixa -74..+31 mm e 8 cruzamentos de zero em 495 amostras (run 20260914T025237) |
| `window_traverse.vertical_bias_m` | m | quanto ACIMA do centro do vao a camera e mirada, para centrar o corpo e nao a camera | `0.0` | 0.0 … 0.15 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | o corpo com o cone fica quase todo abaixo da camera (+0.023 / -0.226 do base_link); alto demais troca a folga de baixo pela de cima | 0.03: com 0 a folga embaixo foi 0.074-0.083 m nos runs que passaram e 0.029 e 0.048 m nos dois que cairam ao sair da janela 1 (20260919T200808 e 211621), contra 0.135 m constantes em cima; com 0.03 ficam ~0.11 embaixo e ~0.105 em cima |
| `window_traverse.lateral_bias_m` | m | correcao a esquerda somada ao erro lateral medido pela camera (o comportamento centraliza a camera, nao o corpo) | `0.07` | 0.0 … 0.3 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m2_room`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | errado desloca o corpo pelo mesmo tanto dentro de um vao com 0.135 m de folga por lado; zero deixou o corpo 6-9 cm a direita e o run 20260914T164726 bateu na moldura da janela 2 | 0.07 m: camera 0.032 m a esquerda do base_link (TF) mais residuo medido; com o detector dizendo centrado a verdade deu o corpo a -0.06 (run 20260914T035040), -0.04/-0.09 (161805) e -0.08/-0.09 m (164726) do centro do vao |
| `window_traverse.standoff` | m | distancia onde a aproximacao para e a travessia comeca | `0.6` | 0.2 … 3 | — | parar tarde nao deixa quadro para corrigir antes de cegar | a deteccao morre por volta de 0.40 m; 0.60 deixa uma margem de quadros |
| `window_traverse.search_retreat_m` | m | quanto a busca rearmada (janela 2) recua por odom, sem deteccao e ja na cota da travessia anterior, para trazer o painel para o quadro | `0.4` | 0.0 … 1.5 | — | recuar demais volta para o poste de tras do quadro de tubos (1,0 m atras da janela 2, 0,35 m ao lado da linha da janela azul) | 0.40 m (ADR 0022): os tubos entregam a ~0.65 m do painel e dali a camera so ve a moldura (no_front_panel_candidate, run 20260914T234621); a ~1.0 m o painel de 1.5 m cabe no campo de 90 graus. Zero desliga |
| `window_traverse.blind_distance` | m | distancia de saida alem do centro da janela medida por odometria | `0.35` | 0.1 … 2 | — | avancar demais cego bate no painel do outro lado | 0.35 m (ADR 0022): a vermelha esta 1,0 m depois da janela; com 0.45 a entrega ficava a 0.54 m dela e a camera nao a achou (run 20260914T215206). Antes: 0.45 m alem do centro deixa o corpo inteiro fora do painel (meio drone 0.25 m) e entrega o bastao a 1.07 m da barra vermelha, no limite do setor util +-35 graus medido na bancada de 14/set (ADR 0020); 0.60 m terminou a travessia cega em plano+0.63 e, sem sucessor, o veiculo deslizou ate 3.36 m (run 20260914T035040.474507Z-sim-sim_m1_gps_full_attempt) |
| `window_traverse.detection_timeout` | s | idade maxima da ultima deteccao para ela ainda valer | `0.5` | 0.1 … 2 | — | agir sobre deteccao velha e agir sobre uma janela que se moveu no campo | 0.5 s sao mais de tres quadros a 6.8 Hz |
| `window_traverse.proposal_ttl` | s | validade da proposta publicada | `0.3` | 0.05 … 1 | — | TTL longo deixa comando vencido continuar valendo | 0.3 s; o no propoe a 20 Hz |
| `window_traverse.cruise_speed` | m/s | teto da velocidade de avanco enquanto o alvo esta a mais de slow_distance | `0.5` | 0.05 … 1.0 | — | acima de max_speed do escudo a proposta inteira e recusada; o escudo freia pelo corredor de qualquer forma | 0.50 m/s: a aproximacao de 2.5 m a 1.5 m levava ~30 s a 0.20 m/s; longe do painel nao ha folga em jogo |
| `window_traverse.slow_distance` | m | erro de distancia abaixo do qual o avanco satura em approach_speed em vez de cruise_speed | `0.5` | 0.1 … 3.0 | — | curta demais chega rapido perto do painel e a parada exigida pelo escudo veta o avanco | 0.50 m: a 0.5 m/s a parada com raio e 0.53 m; abaixo disso 0.20 m/s |

### `sitl_gps_reference`

Proprietário: `imav_localization/sitl_gps_reference.py` · parâmetro ROS · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `sitl_gps_reference.timeout` | s | idade maxima de pose velocidade e fix GPS do autopiloto | `0.5` | 0.1 … 2.0 | — | dados vencidos nao produzem referencia de voo | 0.5 s cobre o GPS SITL de 5 Hz |
| `sitl_gps_reference.angular_variance` | rad^2 | hipotese conservadora angular para o ensaio GPS sem covariancia EKF publicada | `0.01` | 0.001 … 1.0 | — | nao representa precisao medida nem autoriza travessia | 0.01 rad^2 equivale a desvio de 5.7 graus; ensaio SITL apenas |

### `health_supervisor`

Proprietário: `imav_autonomy/health_supervisor.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `health_supervisor.timeout` | s | silencio de um topico obrigatorio que leva a HOLD | `1.0` | 0.1 … 10.0 | — | timeout longo mantem NOMINAL com sensor morto | maior que o periodo do sensor mais lento do perfil |
| `health_supervisor.degraded_covariance` | m^2 | covariancia de odometria acima da qual o estado vira DEGRADED | `0.1` | 0.0001 … 10000.0 | — | limiar alto esconde odometria ruim | covariancia observada com tracking bom fica na casa de 1e-5 |
| `health_supervisor.max_covariance` | m^2 | covariancia acima da qual a odometria nem conta como recebida | `1.0` | 0.001 … 100000.0 | — | aceitar covariancia absurda e o mesmo que nao verificar | o RTAB-Map usa 9999 para sinalizar perda |

### `bar_under`

Proprietário: `imav_autonomy/precision/bar_under.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `bar_under.stop_stage` | - | ultimo estagio permitido - waiting, approach, descend, under, climb, done | `waiting` | — | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | cada estagio so e liberado depois que o anterior produziu numero medido | escada do ADR 0012 aplicada a passagem por baixo; ADR 0019 |
| `bar_under.handover` | - | ao terminar, calar em vez de propor zero, entregando ao comportamento seguinte | `False` | `true` \| `false` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | com false o tube_pass disputa o arbitro com um fluxo de zeros | mesmo mecanismo de window_traverse.handover; ADR 0019 |
| `bar_under.standoff` | m | distancia camera-barra em que o veiculo para antes da manobra vertical | `0.6` | 0.4 … 3.0 | — | valor baixo poe o veto do escudo dentro da manobra | 0.60 m (arena cotada, ADR 0022): a vermelha termina 0.6 m antes da primeira azul; acima dos 0.44 m de parada a 0.25 m/s com raio. Era 0.80 |
| `bar_under.distance_tolerance` | m | erro de distancia aceito para dar a aproximacao por terminada | `0.1` | 0.02 … 0.5 | — | tolerancia larga inicia a manobra vertical fora do standoff | 0.10 m |
| `bar_under.lateral_tolerance` | m | erro lateral (barra centrada no quadro) aceito para dar a aproximacao por terminada | `0.1` | 0.02 … 0.5 | — | fora do centro o corpo passa perto de um poste | 0.10 m: postes a 0.75 m do centro |
| `bar_under.approach_speed` | m/s | teto da velocidade de aproximacao perto do standoff | `0.25` | 0.05 … 1.0 | — | velocidade alta faz a parada exigida ultrapassar o standoff e o escudo veta | 0.25 m/s |
| `bar_under.cruise_speed` | m/s | teto da velocidade de aproximacao a mais de slow_distance do standoff | `0.25` | 0.05 … 1.0 | — | acima de max_speed do escudo a proposta e recusada inteira | 0.50 m/s, como na janela |
| `bar_under.slow_distance` | m | erro de distancia abaixo do qual o avanco satura em approach_speed | `0.5` | 0.1 … 3.0 | — | curta demais chega rapido e o escudo veta | 0.50 m, como na janela |
| `bar_under.climb_speed` | m/s | teto da velocidade de subida | `0.3` | 0.05 … 1.0 | — | acima do max_climb_rate do escudo a proposta e recusada | 0.30 m/s |
| `bar_under.descend_speed` | m/s | teto da velocidade de descida | `0.25` | 0.05 … 1.0 | — | descida rapida exige mais espaco medido pelo rangefinder | 0.25 m/s |
| `bar_under.crossing_speed` | m/s | velocidade de avanco durante a passagem | `0.3` | 0.05 … 1.0 | — | deriva acumula com tempo; velocidade alta encurta a distancia de parada | 0.40 m/s |
| `bar_under.search_distance` | m | avanco maximo procurando a barra antes de desistir | `2.0` | 0.2 … 6.0 | — | sem teto o comportamento anda ate o proximo obstaculo | ver perfil |
| `bar_under.clear_dwell` | s | tempo que uma condicao precisa se manter antes de mudar de estagio | `0.5` | 0.0 … 5.0 | — | sem dwell uma leitura que pisca muda de estagio sozinha | 0.5 s |
| `bar_under.vertical_clearance` | m | folga entre a altitude do centro e a borda medida da barra | `0.25` | 0.05 … 1.0 | — | menor que meia altura do envelope o corpo toca a barra | 0.25 m no base; 0.15 m no circuito (meia altura 0.08) |
| `bar_under.elevation_margin` | rad | elevacao minima da barra em relacao ao eixo optico para a camera afirmar acima/abaixo | `0.12` | 0.02 … 0.6 | — | margem pequena aceita ruido de um pixel como evidencia | 0.12 rad: 0.18 m a 1.5 m ou 0.10 m a 0.8 m; 1 px e 0.003 rad |
| `bar_under.lateral_gain` | 1/s | ganho da correcao lateral sobre o deslocamento da barra no quadro | `0.8` | 0.1 … 3.0 | — | ganho alto oscila | 0.8 |
| `bar_under.max_lateral_speed` | m/s | teto da correcao lateral | `0.25` | 0.05 … 1.0 | — | o escudo freia pelo corredor na direcao do comando | 0.25 m/s, como na janela |
| `bar_under.corridor_radius` | m | meia-largura do corredor da varredura usado como veto | `0.23` | 0.1 … 1.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | menor que safety_shield.radius o comportamento declara livre o que o escudo veta | igual ao raio do escudo |
| `bar_under.altitude_tolerance` | m | erro de altitude aceito para dar a volta a altura de entrada por terminada | `0.1` | 0.02 … 0.5 | — | tolerancia larga entrega o veiculo fora da altura do proximo comportamento | 0.10 m |
| `bar_under.scan_max_age` | s | idade maxima da varredura para ela contar como veto | `0.45` | 0.02 … 1.0 | — | varredura velha carrega o obstaculo de onde o veiculo ja saiu | 0.45 s: a varredura sai a taxa da profundidade (8 Hz, ~110 ms de SGBM) desde o ADR 0020; com 0.30, 3% dos ticks paravam o veiculo (run 20260914T021720) |
| `bar_under.detection_timeout` | s | idade maxima da ultima barra vista para ela contar | `0.6` | 0.1 … 5.0 | — | barra velha carrega uma cota que pode nao ser mais a desta barra | 0.6 s |
| `bar_under.proposal_ttl` | s | validade da proposta publicada | `0.3` | 0.05 … 1.0 | — | TTL longo deixa comando vencido continuar valendo | 0.3 s |
| `bar_under.stage_timeout` | s | tempo maximo em qualquer estagio antes de desistir | `30.0` | 5.0 … 300.0 | — | sem teto um estagio que nunca libera fica propondo para sempre | 30 s |
| `bar_under.baton_timeout` | s | quanto tempo o bastao do comportamento anterior continua valendo | `2.0` | 0.5 … 10.0 | — | bastao eterno faria o comportamento assumir muito depois de o anterior ter entregue | 2 s |
| `bar_under.bar_range_match` | m | diferenca maxima entre o alcance geometrico de uma barra e o corredor para dizer que e ela que fecha o caminho | `0.4` | 0.05 … 2.0 | — | larga demais atribui a barra o que fecha o corredor | 0.40 m |
| `bar_under.under_distance` | m | fallback: avanco por baixo, medido a partir da origem do estagio `under`, quando nenhuma estimativa da barra existe ao entrar nele (nem camera nem memoria em odom) — o caso comum fecha por `under_clearance`, relativo a barra | `2.2` | 0.5 … 5.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | curto demais sobe com a segunda barra azul ainda em cima; longo demais entra no standoff dos tubos | 2.20 m: do standoff (0.80 antes da primeira azul) ate 0.15 m alem da segunda, que fica 1.0 m atras da primeira na arena de 14/set/2026, mais meio corpo (era 1.50 com as barras a 0.30 m); so fallback desde a revisao 14/set (ADR 0019) |
| `bar_under.under_clearance` | m | folga horizontal alem da barra (medida ao entrar em `under`) que define onde a passagem por baixo termina: `under_end` = horizontal ate a barra (alcance*cos(elevacao) da ultima estimativa) + under_clearance | `1.6` | 0.1 … 2.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | curto demais sobe com a segunda barra azul ainda por cima; longo demais entra no standoff dos tubos | 1.60 m: 1.00 entre as barras (arena de 14/set/2026, ADR 0022) + 0.40 de corpo e folga + 0.20 do vies medido na estimativa por camera perto do min_depth. A medida do vies e da arena anterior (barras a 0.30, valor 0.90): no run 20260914T041759.702562Z-sim-sim_m1_gps_circuit_blue, ao entrar em `under` (x=4.77, 1a barra azul em x=5.35, 0.58 m reais) a estimativa deu alcance 0.456 m, elevacao 0.488 rad -> horizontal 0.40 m: vies de -0.18 m (camera 0.07 m a frente do base_link, raio da barra 0.025 m, e o resto e erro da estereo perto de min_depth 0.30 m). Com under_clearance 0.70 o under_end deu 1.10 e a subida comecou em x=5.80, so 0.15 m alem da 2a barra (x=5.65), corpo ainda embaixo dela; no run 20260914T025237.802894Z-sim-sim_m1_gps_circuit_blue (sem esse vies) a subida comecou 0.82 m alem da 2a barra e saiu limpa — 0.90 m preserva essa margem quando a estimativa vier enviesada |
| `bar_under.view_gain` | 1/s | ganho do servo de elevacao que mantem a barra no centro do quadro durante a aproximacao | `0.8` | 0.1 … 3.0 | — | ganho alto oscila em altitude; zero deixa a barra sair do quadro | 0.8 |
| `bar_under.bars_required` | - | quantas barras azuis distintas (posicoes em odom a mais de 0.3 m) precisam ter sido vistas nos ultimos 3 s antes de avancar ou descer para passar (float porque runtime.Base declara toda configuracao como DOUBLE) | `2.0` | 1 … 3 | — | menos que o real avanca contra a barra da frente seguindo a de tras; mais que o real nunca avanca e o estagio estoura | 2 (ADR 0022): duas azuis a 1,0 m; o tracker adquiria a de tras e o veiculo avancava contra a da frente (runs 20260914T221823 a 232351); pedido do operador em 14/set |
| `bar_under.min_height` | m | altura sobre o chao, pelo rangefinder, abaixo da qual a manobra desiste | `0.3` | 0.1 … 2.0 | — | piso em odom nao serve - a cota z do EKF-GPS chegou a 0.27 m da verdade; sem leitura recente do rangefinder a condicao e desconhecida e vale como piso | 0.30 m: passar sob a barra a 0.80 com folga de 0.15 poe o centro a ~0.55 m de altura; o escudo ja veta descida abaixo de parada+raio |
| `bar_under.bar_height_min` | m | altura minima do centro da barra acima do chao (rangefinder) para uma observacao contar como esta barra | `0.3` | 0.0 … 4.0 | — | sem a faixa, uma faixa azul do piso ou a travessa de uma moldura viram "a barra" (runs 20260913T070542/065718) | 0.3 m: alturas do rulebook 0.40/0.80/1.20 para as azuis |
| `bar_under.bar_height_max` | m | altura maxima do centro da barra acima do chao para uma observacao contar como esta barra | `1.4` | 0.0 … 4.0 | — | idem; a moldura da janela 2 tem a travessa de cima a 1.85 m | 1.4 m: idem; a travessa da moldura fica a 1.85 |

### `tube_pass`

Proprietário: `imav_autonomy/precision/tube_pass.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `tube_pass.stop_stage` | - | ultimo estagio permitido - waiting, approach, pass, done | `waiting` | — | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | cada estagio so e liberado depois que o anterior produziu numero medido | escada do ADR 0012 aplicada a passagem; ADR 0019 rev. 4 |
| `tube_pass.handover` | - | ao terminar, calar em vez de propor zero, entregando a janela rearmada | `False` | `true` \| `false` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | com false a janela seguinte disputa o arbitro com um fluxo de zeros | mesmo mecanismo de window_traverse.handover; ADR 0019 |
| `tube_pass.pass_side` | - | lado do poste de tras por onde se passa - left ou right; e para esse lado que entry_offset e exit_offset deslocam | `left` | `left` \| `right` | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | tem de ser o lado do ALTO da diagonal: a deriva lateral comeca com a cauda ainda sob ela e, para o lado do pe, o teto desce junto (a 0.38 m do eixo sobra ~0 m sobre o corpo a 0.85 m) | left e a Fig. 14b e todos os voos ate 20/set/2026; a arena montada em 21/set/2026 veio espelhada (diagonal nasce no poste esquerdo), e o perfil do circuito passa a right (ADR 0029) |
| `tube_pass.standoff` | m | distancia do plano frontal do quadro em que o veiculo alinha antes de atravessar | `0.8` | 0.4 … 3.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | valor baixo poe o veto do escudo dentro da manobra | 0.80 m (revisao 14/set, ADR 0020): a 0.6 m os postes ficam a +-40 graus, fora do setor util +-35 graus medido na bancada de 14/set (ADR 0020); a 0.8 m ficam a +-32 graus (pose de bancada x=6.0 casou os postes com rmse 11 mm, x=6.4 os perdeu). Continua acima dos 0.34 m que o escudo exige a 0.25 m/s |
| `tube_pass.distance_tolerance` | m | erro de distancia ao plano frontal aceito para dar o alinhamento por terminado | `0.08` | 0.02 … 0.5 | — | tolerancia larga muda o ponto de captura da linha de travessia | 0.08 m |
| `tube_pass.approach_speed` | m/s | teto da velocidade de aproximacao | `0.25` | 0.05 … 1.0 | — | velocidade alta faz a parada exigida ultrapassar o standoff e o escudo veta | 0.25 m/s |
| `tube_pass.approach_gain` | 1/s | ganho proporcional sobre o erro de distancia ao plano frontal | `0.6` | 0.1 … 3.0 | — | ganho alto oscila; baixo nunca chega na tolerancia | 0.6 |
| `tube_pass.lateral_speed` | m/s | teto da velocidade lateral ao alinhar e ao seguir a diagonal | `0.2` | 0.05 … 1.0 | — | o escudo freia pelo corredor na direcao do comando; lateral rapido exige mais espaco de lado | 0.20 m/s |
| `tube_pass.lateral_gain` | 1/s | ganho proporcional sobre o erro lateral | `1.2` | 0.1 … 3.0 | — | ganho alto oscila entre os postes; baixo nunca chega na tolerancia | 1.2 |
| `tube_pass.lateral_tolerance` | m | erro lateral aceito para dar o alinhamento na entrada por terminado | `0.05` | 0.01 … 0.2 | — | a entrada deixa 0.18 m do poste frontal; a saida 0.10 do de tras | 0.05 m |
| `tube_pass.crossing_speed` | m/s | velocidade de avanco dentro do quadro | `0.25` | 0.05 … 1.0 | — | deriva acumula com tempo; velocidade alta encurta a distancia de parada | 0.30 m/s |
| `tube_pass.entry_offset` | m | lateral, a esquerda do centro do quadro, em que o plano frontal e cruzado | `0.0` | 0.0 … 0.45 | — | acima de 0.16 o envelope (meio envelope 0.167) toca o poste frontal (borda interna a 0.325, postes a 0.75 m) | 0.0 m: centrado sobram 0.158 m por lado com os postes a 0.75 m (desenho da arena de 14/set/2026); com 0.10 sobravam 0.075 de um lado e o P lateral ja errou 6 cm (runs 20260913T204725 e 211251); o poste de tras ainda esta 1 m adiante e a deriva ate exit_offset cabe nos 0.6 m da janela de deriva |
| `tube_pass.exit_offset` | m | lateral, a esquerda do centro do quadro, ao chegar ao poste central de tras | `0.38` | 0.22 … 0.45 | — | abaixo de 0.22 o envelope toca o poste de tras (raio 0.05 + meio envelope 0.167) | 0.38 m: 0.16 m de folga do poste de tras, 6 cm dos quais o P lateral come chegando atrasado (runs 20260913T204725 e 211251); sob a diagonal no pior lado sobra 0.15 m a 0.76 de altura |
| `tube_pass.pass_distance` | m | avanco em linha por odom a partir do alinhamento | `2.1` | 0.5 … 5.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | curto demais entrega com o poste de tras ao lado do corpo | 2.10 m (revisao 14/set): 0.8 de standoff + 1.0 de profundidade do quadro + 0.3 de corpo e folga, acompanhando o standoff 0.80 |
| `tube_pass.pass_height` | m | altura acima do chao (rangefinder) em que a travessa e passada por cima | `0.85` | 0.3 … 2.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | abaixo de 0.64 o corpo (meio envelope 0.125) toca a travessa (0.461 + raio); acima de ~1.07 o topo toca a diagonal no centro do quadro (1.247, postes a 0.75 m) | 0.85 m (ADR 0022, corpo de 0.25): travessa 0.461 + raio 0.05 + meio corpo 0.125 + 0.21 de folga; era 0.76 com o corpo de 0.16. Fig. 13b do V4 (cota fixa da travessa) |
| `tube_pass.vertical_gain` | 1/s | ganho proporcional sobre o erro de altura | `0.8` | 0.1 … 3.0 | — | ganho alto oscila; baixo nunca chega na tolerancia | 0.8 |
| `tube_pass.vertical_speed` | m/s | teto da velocidade vertical | `0.25` | 0.05 … 0.5 | — | acima do teto do escudo a proposta e vetada inteira | 0.25 m/s |
| `tube_pass.vertical_tolerance` | m | erro de altura aceito para dar o alinhamento por terminado | `0.05` | 0.01 … 0.3 | — | a faixa livre acima da travessa tem 0.36 m para 0.16 de envelope | 0.05 m |
| `tube_pass.frame_width` | m | distancia lateral entre os dois postes frontais | `0.75` | 0.3 … 3.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | o par de postes e reconhecido por esta distancia; errar e nao achar o quadro | 0.75 m: desenho cotado da arena (14/set/2026, ADR 0022); a Fig. 13b do V4 dava 1.0 |
| `tube_pass.frame_depth` | m | distancia do plano frontal ao poste de tras | `1.0` | 0.2 … 3.0 | — | confirma o quadro e distribui a deriva lateral; nao decide sozinho | 1.0 m, Fig. 13b do V4 |
| `tube_pass.frame_tolerance` | m | tolerancia de posicao ao casar os ecos do LiDAR com o quadro | `0.15` | 0.02 … 0.5 | — | larga demais casa dois postes de janela como quadro | 0.15 m: os postes das janelas estao a 1.5 m, fora da tolerancia |
| `tube_pass.blocked_ahead` | m | corredor a frente abaixo do qual a travessia para (dwell) e desiste | `0.35` | 0.1 … 2.0 | — | os postes ficam fora do corredor na diagonal; so o que esta no caminho conta | 0.35 m |
| `tube_pass.search_distance` | m | avanco maximo procurando o quadro antes de desistir | `2.5` | 0.2 … 6.0 | — | sem teto o comportamento anda ate a janela seguinte | 2.5 m |
| `tube_pass.corridor_radius` | m | meia-largura do corredor do LiDAR que o comportamento le | `0.23` | 0.1 … 1.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | menor que safety_shield.radius o comportamento declara livre o que o escudo veta | igual ao raio do escudo; no circuito 0.17 (meio envelope) |
| `tube_pass.clear_dwell` | s | tempo parado exigido antes de trocar de estagio | `0.5` | 0.1 … 5.0 | — | sem dwell um quadro bom basta para avancar | 0.5 s |
| `tube_pass.scan_max_age` | s | idade maxima da varredura para o comportamento decidir | `0.45` | 0.05 … 1.0 | — | varredura velha nao e evidencia: o veiculo para | 0.15 s |
| `tube_pass.proposal_ttl` | s | validade da proposta | `0.3` | 0.05 … 0.3 | — | acima de command_arbiter.max_ttl a proposta e recusada | 0.3 s |
| `tube_pass.stage_timeout` | s | tempo maximo em um estagio antes de desistir | `30.0` | 5.0 … 120.0 | — | sem teto uma condicao impossivel deixa o veiculo pairando para sempre | 30 s |
| `tube_pass.baton_timeout` | s | validade do bastao do bar_under | `2.0` | 0.5 … 10.0 | — | bastao velho e um comportamento que terminou ha muito tempo | 2.0 s |
| `tube_pass.recentre_tolerance` | m | desvio maximo aceito, em relacao a linha central do quadro (gravada ao entrar em `pass`), para dar o estagio `recentre` por terminado | `0.05` | 0.02 … 0.3 | — | larga demais entrega a janela seguinte com o desvio de exit_offset ainda por corrigir; curta demais nunca fecha e o estagio estoura por tempo | 0.05 m: mesma ordem de grandeza de lateral_tolerance e distance_tolerance deste comportamento; run 20260914T041759 mostrou a travessia entregando ~0.42 m fora do eixo (exit_offset 0.38 mais deriva), o suficiente para tirar a janela 2 do corredor da varredura |
| `tube_pass.recentre_offset` | m | linha, a esquerda do eixo do quadro (negativo = direita), em que `recentre` entrega: a linha do vao da janela 2 | `0.0` | -1.0 … 1.0 | `sim_m1_gps_circuit`, `sim_m1_gps_circuit_blue`, `sim_m3_circuit`, `sim_m3_circuit_land`, `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush`, `sim_m3_circuit_platform_pitch`, `sim_m3_circuit_platform_pitch_ambush`, `sim_m3_seek` | errada, a janela 2 (1,0 m depois do poste de tras, ADR 0022) fica fora do campo da camera e o window_traverse nunca a adquire | arena montada em 21/set/2026: janela 2 azul em y=+0.35 e vermelha em y=-0.35 do mundo (a figura punha o contrario), quadro de tubos centrado em y=0 (imav2026_arena/model.sdf): +0.35 no perfil azul, -0.35 no vermelho, 0 na base |
| `tube_pass.exit_height` | m | altura pelo rangefinder em que `recentre` entrega o veiculo a janela 2 | `1.55` | 0.5 … 2.5 | — | baixa demais deixa o centro da janela 2 (1.6 m) fora do campo vertical da camera a 0.7 m; alta demais tira o vao do quadro pelo outro lado | 1.55 m: quase o centro da janela 2 (1.6); com 1.40 o alinhamento fechou 0.12 m baixo e o corpo de 0.25 m rocou a soleira (run 20260914T233938, cruzou a 1.48); a pass_height (0.76) ficava 50 graus acima do eixo optico, fora dos ~37 graus de meio campo vertical |

### `sim_arena`

Proprietário: `imav_bringup/sim.launch.py` · lido pelo launch · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `sim_arena.landing_platform_mode` | - | modo da plataforma de pouso movel - 0 parada, 1 transladando a 0.1 m/s, 2 transladando com pitch de 15 graus | `2` | 0 … 2 | `sim_m3_circuit_platform`, `sim_m3_circuit_platform_ambush` | so simulacao; muda quanto vale o pouso (1 / 1.5 / 2 pt) e quao dificil ele e | Rulebook V5 4.2.2; models/landing_platform (plugin MovingPlatformPlugin) |
| `sim_arena.hotbox_seed` | - | semente da amostragem das posicoes das hotboxes dentro do circulo do hot spot | `0` | 0 … 2147483647 | — | sem efeito de voo; muda so onde as tres caixas (e qual delas e a quente) saem nesta execucao | imav_sim.arena_builder.sample_hotboxes; 0 sorteia uma semente nova a cada execucao e grava em <run_dir>/models/imav2026_arena/hotboxes.json |

### `baby_detector`

Proprietário: `imav_autonomy/perception/baby_detector.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `baby_detector.image_topic` | - | topico de imagem lido - a camera inferior crua ou, na sala escura simulada, a mesma camera com a iluminacao refeita | `/down_cam/image_raw` | `/down_cam/image_raw` \| `/down_cam/dark/image_raw` | `sim_m2_room` | topico errado ve a cena sem a iluminacao do LED refeita (simulacao) ou nunca publica (topico inexistente); o detector fica sem quadro | dark_room_camera_sim republica /down_cam/image_raw como /down_cam/dark/image_raw com a escuridao da sala e o LED simulados |
| `baby_detector.max_rate` | Hz | teto da taxa de deteccao | `10.0` | 1.0 … 20.0 | — | taxa alta demais soma carga de CPU sem ganho, pois o bastao de confirmacao (room_inspect.confirm_frames) ja precisa de varios quadros seguidos | mesma ordem de down_camera_hz (15 Hz) |
| `baby_detector.min_luma` | - | luma (Y de YCrCb) minimo da mascara de pele - descarta o que o LED do drone nao ilumina | `60.0` | 0.0 … 255.0 | — | baixo demais aceita pele no escuro fora do feixe do LED (ruido); alto demais perde boneco na borda do feixe | baby_detection.py, skin_mask; sala so fica iluminada pelo feixe do LED simulado (dark_room_scene.py) |
| `baby_detector.cr_min` | - | limite inferior do canal Cr (YCrCb) da mascara de pele | `138.0` | 0.0 … 255.0 | — | faixa estreita demais perde tom de pele sob o LED; larga demais aceita madeira clara (OSB) como pele | baby_detection.py, skin_mask - faixa classica de deteccao de pele em YCrCb |
| `baby_detector.cr_max` | - | limite superior do canal Cr (YCrCb) da mascara de pele | `180.0` | 0.0 … 255.0 | — | idem cr_min | idem cr_min |
| `baby_detector.cb_min` | - | limite inferior do canal Cb (YCrCb) da mascara de pele | `85.0` | 0.0 … 255.0 | — | idem cr_min | idem cr_min |
| `baby_detector.cb_max` | - | limite superior do canal Cb (YCrCb) da mascara de pele | `128.0` | 0.0 … 255.0 | — | idem cr_min | idem cr_min |
| `baby_detector.thin_m` | m | abertura morfologica da mascara - tira o que e fino demais para ser membro (frisos de madeira do mesmo tom) | `0.03` | 0.0 … 0.2 | — | curto demais deixa friso de OSB contar como perna; longo demais apaga braco/perna finos do proprio boneco | baby_detection.py, _kernel/detect_babies (abertura MORPH_OPEN) |
| `baby_detector.merge_m` | m | dilatacao da mascara - funde cabeca, bracos e pernas do MESMO boneco (separados pelo tronco vestido) num componente so | `0.08` | 0.0 … 0.5 | — | curto demais conta um boneco como varios (superconta); longo demais funde dois bonecos proximos num so (subconta) | baby_detection.py, detect_babies (dilatacao antes de connectedComponentsWithStats) |
| `baby_detector.min_skin_m2` | m^2 | area minima de pele conectada de um componente para contar como boneco | `0.008` | 0.0 … 1.0 | — | baixo demais conta ruido isolado como boneco; alto demais perde boneco parcialmente coberto pela roupa | baby_detection.py, detect_babies |
| `baby_detector.max_skin_m2` | m^2 | area maxima de pele conectada de um componente para contar como boneco | `0.12` | 0.0 … 1.0 | — | baixo demais perde boneco grande; alto demais aceita um painel largo de OSB como boneco | baby_detection.py, detect_babies |
| `baby_detector.max_extent_m` | m | maior lado do retangulo do componente (menos a dilatacao de merge_m) aceito como um boneco | `0.9` | 0.0 … 2.0 | — | curto demais rejeita boneco deitado (~0.45 m); longo demais aceita uma tira comprida de madeira como boneco | baby_detection.py, detect_babies; boneco deitado tem ~0.45 m de comprimento (arena_builder._baby) |
| `baby_detector.min_height` | m | altura minima pelo rangefinder para uma deteccao ser aceita | `0.5` | 0.1 … 5.0 | — | baixo demais aceita altura perto do choque, onde a camera nao enquadra a sala inteira | baby_detector.py, on_image - mesma logica de min_height/max_height do aruco_detector |
| `baby_detector.max_height` | m | altura maxima pelo rangefinder para uma deteccao ser aceita | `3.0` | 0.1 … 5.0 | — | alto demais aceita altura em que o boneco (~0.45 m) vira poucos pixels e a mascara de pele se perde no ruido | baby_detector.py, on_image; sala tem teto a 2.5 m (dark_room) |

### `dark_room_camera_sim`

Proprietário: `imav_sim/dark_room_camera.py` · parâmetro ROS · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `dark_room_camera_sim.dark_gain` | - | ganho de luz ambiente residual dentro da sala com o LED apagado (a que entra pelas janelas) | `0.03` | 0.0 … 1.0 | — | alto demais a sala nunca fica escura o bastante e o detector enxerga sem o LED, o que o rulebook nao permite | dark_room_scene.py, relight - docstring do modulo |
| `dark_room_camera_sim.led_gain` | - | ganho do feixe do LED no eixo optico, normalizado em reference_height | `1.0` | 0.0 … 5.0 | — | baixo demais o boneco sob o LED continua escuro demais para a mascara de pele; alto demais estoura o quadro em branco | dark_room_scene.py, beam/relight - docstring do modulo |
| `dark_room_camera_sim.reference_height` | m | altura sobre o piso em que o ganho do LED no eixo vale exatamente led_gain | `1.5` | 0.3 … 3.0 | — | errada desloca o ganho medido em toda a faixa de voo da Missao 2 pelo mesmo fator ao quadrado | dark_room_scene.py, beam - normalizado por (cosine*reference_height/height_m)^2 |
| `dark_room_camera_sim.beam_half_angle_deg` | graus | meio-angulo do feixe do LED - o angulo em que a intensidade cai a metade (cos^n = 0.5) | `50.0` | 1.0 … 89.0 | — | estreito demais so ilumina o centro do quadro e as bordas ficam pretas mesmo com boneco ali; largo demais nao distingue LED de luz ambiente | dark_room_scene.py, beam_exponent - definicao usual de feixe de LED |
| `dark_room_camera_sim.noise_sigma` | - | desvio padrao do ruido gaussiano do sensor somado a cada pixel | `2.0` | 0.0 … 50.0 | — | baixo demais a imagem simulada fica limpa demais e a mascara de pele fica otimista; alto demais degrada a mascara mesmo sob o LED | dark_room_scene.py, relight |

### `room_inspect`

Proprietário: `imav_autonomy/mission/room_inspect.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `room_inspect.window_ahead_m` | m | plano da parede da frente da sala escura, metros a frente da pose de decolagem | `10.5` | 0.0 … 20.0 | — | errado leva o veiculo a procurar a janela da sala no lugar errado | arena gerada (docs/rulebook_v5_arena.md): sala em x 10.5..13.0, y -1.3..1.2; vao azul 0.60 x 0.50 m centrado em y 0.45, z 1.50 |
| `room_inspect.window_left_m` | m | centro do vao AZUL da parede da sala, a esquerda da pose de decolagem | `0.45` | -5.0 … 5.0 | — | errado deixa o vao fora do quadro da camera frontal na aproximacao | arena gerada (docs/rulebook_v5_arena.md): sala em x 10.5..13.0, y -1.3..1.2; vao azul 0.60 x 0.50 m centrado em y 0.45, z 1.50 |
| `room_inspect.window_height` | m | altura do centro do vao azul da sala | `1.5` | 0.5 … 2.5 | — | errada a travessia cruza fora do vao, contra a parede | arena gerada (docs/rulebook_v5_arena.md): sala em x 10.5..13.0, y -1.3..1.2; vao azul 0.60 x 0.50 m centrado em y 0.45, z 1.50 |
| `room_inspect.vertical_bias_m` | m | quanto acima de window_height o veiculo CHEGA diante da parede da sala; quem centra no vao e o window_traverse, e a saida repete a altura em que ele entrou | `0.0` | -0.3 … 0.3 | — | longe da altura do vao, o window_traverse gasta tempo em ALTURA_FORA antes de alinhar | 0.0: o window_traverse cruzou o vao da sala com o base_link a 1.505 m (run 20260920T111709) |
| `room_inspect.inspect` | - | 1 = la dentro visita os pontos de vista e conta os bonecos; 0 = so entra, gira e sai | `0.0` | 0.0 … 1.0 | — | ligado alonga o tempo no escuro, onde o VIO nao tem o que rastrear | decisao da equipe em 20/set/2026: primeiro entrar e sair; a contagem depois |
| `room_inspect.camera_left_m` | m | quanto a camera frontal (esquerda da ZED) fica a esquerda do centro do corpo | `0.0315` | -0.2 … 0.2 | — | errado desloca o corpo desse tanto em relacao ao meio do vao na saida | iris_imav.sdf.in: sensor zed_mini_left em y = +0.0315; ZED Mini real: meia base de 63 mm |
| `room_inspect.opening_width_m` | m | largura do vao azul da sala; da a distancia ate ele pelo tamanho aparente, por dentro | `0.6` | 0.3 … 1.5 | — | errada escala o erro lateral e a distancia que falta para sair | arena gerada e perception.blue_aperture_width: 0.60 m |
| `room_inspect.realign_tolerance_m` | m | erro lateral ao meio do vao claro abaixo do qual o veiculo esta alinhado para sair | `0.03` | 0.005 … 0.2 | — | a folga lateral do corpo no vao azul e 0.13 m de cada lado | 0.03 m |
| `room_inspect.realign_settle_s` | s | tempo seguido alinhado com o vao claro antes de sair | `0.7` | 0.1 … 10.0 | — | curto demais sai numa passagem, nao num equilibrio | 0.7 s |
| `room_inspect.realign_timeout_s` | s | sem ver o vao claro por este tempo, sai pela linha da entrada (odometria) | `8.0` | 1.0 … 60.0 | — | longo demais deixa o veiculo parado no escuro, onde o VIO deriva | 8 s |
| `room_inspect.bright_max_age` | s | idade maxima de uma vista do vao claro para valer | `0.6` | 0.1 … 3.0 | — | vista velha corrige para onde a janela estava | 0.6 s |
| `room_inspect.standoff_m` | m | distancia do plano da parede em que o veiculo se alinha antes de atravessar | `1.2` | 0.2 … 3.0 | — | curto demais alinha ja dentro da moldura; longo demais alonga a aproximacao sem necessidade | mesma ordem do standoff dos demais comportamentos do circuito (bar_cross, bar_under) |
| `room_inspect.inside_m` | m | quanto alem do plano da parede a travessia da janela termina | `1.0` | 0.2 … 2.5 | — | curto demais entrega o veiculo ainda na moldura; longo demais aproxima da parede do fundo (2.5 m de profundidade) | sala tem 2.5 m de profundidade em x (dark_room, size_mm 2500) |
| `room_inspect.room_centre_ahead_m` | m | centro geometrico da sala em x, metros a frente da pose de decolagem | `11.75` | 0.0 … 20.0 | — | errado desloca os quatro pontos de vista da varredura para fora da sala | arena gerada: sala em x 10.5..13.0 -> centro 11.75 |
| `room_inspect.room_centre_left_m` | m | centro geometrico da sala em y, a esquerda da pose de decolagem | `-0.05` | -5.0 … 5.0 | — | idem room_centre_ahead_m | arena gerada: sala em y -1.3..1.2 -> centro -0.05 |
| `room_inspect.survey_height` | m | altura pelo rangefinder mantida durante a varredura dos quatro pontos de vista | `1.7` | 0.3 … 2.3 | — | baixo demais o quadro da camera inferior nao cobre a sala inteira; alto demais aproxima do teto (2.5 m) e do sensor termico da Missao 3 | quadro da camera inferior precisa cobrir bonecos de ~0.45 m espalhados pela sala de 2.5 x 2.5 m |
| `room_inspect.survey_offset_m` | m | deslocamento do centro da sala de cada um dos quatro pontos de vista da varredura (centro +- offset em x e em y) | `0.4` | 0.0 … 1.2 | — | curto demais deixa os cantos da sala fora do quadro em todos os quatro pontos; longo demais aproxima da parede | sala de 2.5 x 2.5 m; quatro pontos cobrem os quatro quadrantes |
| `room_inspect.dwell_s` | s | tempo parado em cada ponto de vista lendo o detector antes de seguir para o proximo | `3.0` | 0.5 … 15.0 | — | curto demais nao acumula confirm_frames antes de mudar de ponto; longo demais gasta tempo de missao | mesma ordem de hotbox_seek.dwell_s, ajustado ao confirm_frames desta missao |
| `room_inspect.transit_speed` | m/s | teto do P de posicao no deslocamento ate a janela e entre os pontos de vista | `0.4` | 0.05 … 1.0 | — | rapido demais chega oscilando e atrasa a aquisicao dos bonecos | mesma ordem das velocidades de cruzeiro do circuito (course_entry.speed, hotbox_seek.visit_speed) |
| `room_inspect.cross_speed` | m/s | velocidade de avanco durante a travessia cega da janela da sala | `0.25` | 0.05 … 1.0 | — | rapido demais ultrapassa inside_m antes de o escudo poder vetar a tempo | mesma ordem de bar_cross.crossing_speed |
| `room_inspect.arrive_tolerance` | m | raio em odom dentro do qual um ponto (alinhamento, travessia, vista) conta como alcancado | `0.08` | 0.02 … 0.5 | — | larga demais entrega o veiculo desalinhado; estreita demais nunca chega por ruido de odom | 0.08 m, mesma ordem de course_entry.arrive_tolerance |
| `room_inspect.height_tolerance` | m | erro de altura aceito para dar uma mudanca de altura por terminada | `0.07` | 0.02 … 0.5 | — | larga demais entrega o veiculo fora da altura de varredura esperada | mesma ordem de window_traverse.vertical_tolerance |
| `room_inspect.yaw_tolerance` | rad | erro de guinada aceito para dar o alinhamento com a janela por terminado | `0.1` | 0.02 … 0.5 | — | larga demais atravessa a janela torto, raspando a moldura | 0.10 rad (~5.7 graus): folga pequena, sem medida de voo desta manobra ainda |
| `room_inspect.confirm_frames` | quadros | quantidade de quadros seguidos com deteccao antes de um boneco contar (float porque runtime.Base so declara DOUBLE) | `5.0` | 1.0 … 30.0 | — | baixo demais conta ruido de um quadro como boneco; alto demais perde boneco visto so de relance num ponto de vista | 5 quadros a max_rate do baby_detector: mesma ordem do confirmation_time de hotbox_release em periodos de camera |
| `room_inspect.merge_m` | m | distancia abaixo da qual duas deteccoes contam como o MESMO boneco | `0.45` | 0.05 … 1.0 | — | contar de mais vale ZERO no rulebook (regra da Missao 2); contar de menos so perde proporcionalmente - por isso o vies e para mesclar | boneco deitado tem ~0.45 m; 0.45 funde deteccoes do mesmo boneco vistas de pontos de vista vizinhos sem fundir dois bonecos distintos (min_gap da amostragem e baby_length + min_gap) |
| `room_inspect.max_age` | s | idade maxima de uma deteccao de /perception/babies aceita | `1.5` | 0.05 … 2.0 | — | deteccao velha conta um boneco onde ele nao esta mais, ou perde um boneco novo | mesma ordem de hotbox_seek.max_age, camera inferior a 10 Hz (baby_detector.max_rate) |
| `room_inspect.stage_timeout` | s | tempo maximo em qualquer estagio antes de desistir | `90.0` | 5.0 … 300.0 | — | sem teto um estagio que nunca libera fica propondo para sempre | 90 s, mesma ordem de precision_land.stage_timeout: entrada, quatro pontos de vista com dwell e saida cabem nessa janela |
| `room_inspect.proposal_ttl` | s | validade da proposta publicada | `0.3` | 0.05 … 1.0 | — | TTL longo deixa comando vencido continuar valendo | 0.3 s |

### `bright_opening_detector`

Proprietário: `imav_autonomy/perception/bright_opening_detector.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `bright_opening_detector.max_rate` | Hz | taxa maxima de quadros da camera frontal processados | `10.0` | 1.0 … 60.0 | — | alta demais disputa CPU com a percepcao de janelas | 10 Hz |
| `bright_opening_detector.bright_value` | - | brilho (maior dos tres canais, 0-255) a partir do qual um pixel e claro: o hall visto pelo vao, de dentro da sala escura | `90.0` | 10.0 … 250.0 | — | baixo demais a parede interna iluminada pelos proprios LEDs vira janela; alto demais um hall pouco iluminado nao aparece | 90: no simulador o interior fica abaixo de 20 e o hall acima de 120; conferir na sala real com os LEDs acesos |
| `bright_opening_detector.min_area_px` | px | area minima de um retangulo claro | `1500.0` | 50.0 … 100000.0 | — | pequena demais aceita frestas e reflexos | 1500 px: o vao azul a 2.5 m ocupa ~77 x 64 px |
| `bright_opening_detector.min_fill_ratio` | - | fracao minima da caixa envolvente que o componente claro preenche (retangulo cheio) | `0.75` | 0.3 … 1.0 | — | baixa demais aceita formas que nao sao a janela | 0.75 |

## Perfis

| perfil | alvo | herda de | para que serve |
|---|---|---|---|
| `hardware_bench` | hardware | `base` | bancada com o drone real usando o baseline ZED SDK |
| `hardware_cuvslam` | hardware | `base` | candidato Isaac ROS release-3.2 para o benchmark |
| `hardware_precision` | hardware | `hardware_zed_vio` | padrão provisório em ZED SDK até o benchmark promover cuVSLAM |
| `hardware_zed_vio` | hardware | `base` | baseline ZED SDK VIO GEN_3 |
| `sim_cuvslam` | sim | `sim_precision` | cuVSLAM com estéreo retificada e IMU; perfil explícito de simulação |
| `sim_cuvslam_3cam` | sim | `sim_cuvslam` | — |
| `sim_faults` | sim | `sim_precision` | degradação determinística sobre `sim_precision` |
| `sim_fidelity` | sim | `sim_precision` | ZED Mini em 1280×720 a 60 Hz; caro, para comparar odometria |
| `sim_m1_align` | sim | `sim_m1_traverse` | — |
| `sim_m1_approach` | sim | `sim_m1_traverse` | — |
| `sim_m1_cross` | sim | `sim_m1_traverse` | — |
| `sim_m1_gps_align` | sim | `sim_m1_gps_hover` | — |
| `sim_m1_gps_bar` | sim | `sim_m1_gps_full_attempt` | — |
| `sim_m1_gps_circuit` | sim | `sim_m1_gps_bar` | — |
| `sim_m1_gps_circuit_blue` | sim | `sim_m1_gps_circuit` | — |
| `sim_m1_gps_full_attempt` | sim | `sim_m1_gps_hover` | — |
| `sim_m1_gps_hover` | sim | `sim_m1_traverse` | — |
| `sim_m1_perception` | sim | `sim_cuvslam` | — |
| `sim_m1_traverse` | sim | `sim_m1_perception` | — |
| `sim_m2_room` | sim | `sim_m1_gps_hover` | — |
| `sim_m3_circuit` | sim | `sim_m1_gps_circuit_blue` | — |
| `sim_m3_circuit_land` | sim | `sim_m3_circuit` | — |
| `sim_m3_circuit_platform` | sim | `sim_m3_circuit_land` | — |
| `sim_m3_circuit_platform_ambush` | sim | `sim_m3_circuit_platform` | — |
| `sim_m3_circuit_platform_pitch` | sim | `sim_m3_circuit_platform` | — |
| `sim_m3_circuit_platform_pitch_ambush` | sim | `sim_m3_circuit_platform_ambush` | — |
| `sim_m3_hotbox` | sim | `sim_m1_perception` | — |
| `sim_m3_seek` | sim | `sim_m3_circuit` | — |
| `sim_mapping` | sim | `base` | grava banco RTAB-Map no diretório do run; nunca altera `maps/arena.db` |
| `sim_precision` | sim | `base` | referência de navegação fina: LiDAR a 0,25° e 20 Hz |
| `sim_rtabmap_legacy` | sim | `sim_precision` | comparação temporária; fora do fluxo padrão |
| `sim_smoke` | sim | `base` | sensores mais leves; provider continua cuVSLAM |
| `sim_validation` | sim | `sim_precision` | integração isolada: portas e instância próprias, para rodar junto de outra sessão sem disputar recurso |

## Migração de nomes

Nome antigo usado num perfil produz erro citando o substituto.

| nome antigo | situação |
|---|---|
| `bar_cross.lidar_max_age` | renomeado para `bar_cross.scan_max_age` |
| `bar_under.lidar_max_age` | renomeado para `bar_under.scan_max_age` |
| `fault_injection.lidar_loss_duration` | renomeado para `fault_injection.scan_loss_duration` |
| `fault_injection.lidar_loss_start` | renomeado para `fault_injection.scan_loss_start` |
| `hotbox_seek.box_ahead_m` | renomeado para `hotbox_seek.circle_ahead_m` |
| `hotbox_seek.row_lateral_m` | renomeado para `hotbox_seek.circle_lateral_m` |
| `perception.lidar_line_tolerance` | renomeado para `perception.scan_line_tolerance` |
| `perception.lidar_max_age` | renomeado para `perception.scan_max_age` |
| `perception.lidar_max_disagreement_deg` | renomeado para `perception.scan_max_disagreement_deg` |
| `perception.lidar_min_points` | renomeado para `perception.scan_min_points` |
| `perception.lidar_min_span` | renomeado para `perception.scan_min_span` |
| `perception.lidar_plane_tolerance` | renomeado para `perception.scan_plane_tolerance` |
| `safety_shield.max_ttl` | renomeado para `command_arbiter.max_ttl` |
| `tube_pass.lidar_max_age` | renomeado para `tube_pass.scan_max_age` |
| `hotbox_seek.box_spacing_m` | nao ha fileira: a busca varre o circulo das caixas com hotbox_seek.sweep_spacing_m (ADR 0022) |
| `hotbox_seek.boxes` | a varredura cobre o circulo inteiro, nao conta caixas (ADR 0022) |
| `rtabmap.frame_id` | RTAB-Map global consome o contrato canonico |
| `rtabmap.subscribe_stereo` | virou rtabmap_mapping opcional |
| `sensors.lidar_hz` | o /scan sai a taxa da profundidade, perception.max_rate (ADR 0020) |
| `sensors.lidar_max` | o alcance do /scan e perception.max_depth (ADR 0020) |
| `sensors.lidar_min` | o alcance do /scan e perception.min_depth (ADR 0020) |
| `sensors.lidar_noise` | o ruido do /scan e o da estereo, nao um parametro (ADR 0020) |
| `sensors.lidar_samples` | o modelo nao tem LiDAR; o /scan sai da estereo (ADR 0020) |
| `stereo_odometry.frame_id` | backend deve produzir odom -> base_link |
| `stereo_odometry.odom_frame_id` | backend RTAB-Map deixou o fluxo padrao |
| `vision_pose_bridge.max_age` | virou external_nav_bridge.odom_timeout |
| `vision_pose_bridge.odom_topic` | a ponte agora consome /localization/odom fixo |
