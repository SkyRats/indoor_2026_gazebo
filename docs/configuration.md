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
| `launch.world` | - | mundo Gazebo carregado pela execucao | `precision.world` | `precision.world` \| `thin_posts.world` \| `gate_600.world` \| `gate_400.world` \| `misaligned.world` \| `braking.world` \| `imav2026_indoor.world` \| `indoor_arena.world` | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_mapping` | mundo inexistente aborta o bringup antes de armar | arquivos em imav_sim/worlds |
| `launch.localization_mode` | - | odometria local somente ou RTAB-Map global consumindo a odometria canonica | `local` | `local` \| `mapping` | `sim_mapping` | mapping adiciona somente map -> odom; nunca muda a fonte enviada ao EKF3 | contrato de frames em docs/architecture.md |
| `launch.localization_provider` | - | unico produtor selecionado para a odometria local canonica | `cuvslam` | `cuvslam` \| `zed_sdk` \| `rtabmap_legacy` | `hardware_bench`, `hardware_precision`, `hardware_zed_vio`, `sim_rtabmap_legacy` | dois providers simultaneos criariam pose e TF concorrentes | localization.launch.py seleciona exatamente um include |
| `launch.mission` | - | comportamento de missao a subir junto | `none` | `none` | — | nenhuma missao implementada nesta fase; qualquer outro valor e erro | docs/code_inventory.md — comportamentos antigos foram arquivados |
| `launch.gui` | - | sobe gzclient junto do gzserver | `False` | `true` \| `false` | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | sem efeito no voo; exige DISPLAY | gzclient presente em /usr/bin |
| `launch.use_sim_time` | - | nos usam /clock em vez do relogio de parede | `True` | `true` \| `false` | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | false na simulacao faz o ArduPilot descartar toda pose por idade | external_nav_bridge.py usa o relogio ROS para idade da pose |
| `launch.timeout` | s | teto de tempo do bringup e do smoke test | `240.0` | 10.0 … 900.0 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_mapping`, `sim_precision`, `sim_rtabmap_legacy`, `sim_validation` | estouro encerra a execucao inteira com falha | partida observada de Gazebo + SITL; backend varia por perfil |
| `launch.instance` | - | instancia do SITL; soma 10*instance a todas as portas | `20` | 0 … 50 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_validation` | colisao de instancia sequestra o FDM de outra execucao | AP_HAL_SITL/SITL_cmdline.cpp linhas 450-467 |
| `launch.dds_port` | - | porta UDP do MicroXRCEAgent e do parametro DDS_UDP_PORT | `2219` | 1024 … 65535 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_validation` | porta ocupada deixa o AP_DDS mudo e nada chega em /ap/* | AP_DDS_Client.cpp AP_GROUPINFO("_UDP_PORT", ..., 2019) |
| `launch.gazebo_port` | - | porta do gzserver (GAZEBO_MASTER_URI) | `11565` | 1024 … 65535 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio`, `sim_validation` | porta ocupada faz o gzserver morrer com "Address already in use" | gzserver default 11345; outra sessao pode estar de pe |
| `launch.speedup` | - | aceleracao do relogio do SITL | `1` | 1 … 10 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | acima de 1 o Gazebo perde o passo e a odometria visual degrada | sim_vehicle.py -S/--speedup |
| `launch.clock_hz` | Hz | taxa de publicacao de /clock pelo Gazebo | `100.0` | 60.0 … 1000.0 | `hardware_bench`, `hardware_cuvslam`, `hardware_precision`, `hardware_zed_vio` | relogio lento gera stamps repetidos nos plugins e atraso nos watchdogs | 100 Hz supera as taxas de cameras e de comandos; default do Gazebo observado insuficiente |

### `vehicle`

Proprietário: `docs e testes de geometria` · lido pelo launch · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `vehicle.envelope_width` | m | maior largura do drone com helices (diametro do envelope no plano XY) | `0.333` | 0.1 … 1.5 | — | subestimar a largura declara segura uma passagem que raspa | rotores em (0.0609, 0.1031) com raio 0.0469 -> 2*(0.1197+0.0469) = 0.333 |
| `vehicle.envelope_height` | m | altura total do drone | `0.16` | 0.05 … 1.0 | — | usada na folga vertical de aberturas | caixa de colisao 0.1078 + helices em +0.023 -> 0.16 com folga |
| `vehicle.clearance_margin` | m | margem por lado exigida alem do envelope para declarar passagem viavel | `0.05` | 0.0 … 0.5 | — | margem zero aceita passagem sem erro de navegacao; valor conservador | erro lateral do controle nao medido ainda; 0.05 e chute conservador |

### `sensors`

Proprietário: `imav_sim/model_builder.py` · entra no SDF gerado · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `sensors.lidar_samples` | - | raios por volta de 360 graus (resolucao = 360/(samples-1)) | `721` | 181 … 2881 | `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_precision`, `sim_rtabmap_legacy`, `sim_smoke`, `sim_validation` | poucos raios deixam poste fino passar entre dois raios a distancia | 1441 -> 0.25 graus; a 3 m o passo entre raios e 13 mm, menor que o poste de 50 mm |
| `sensors.lidar_hz` | Hz | taxa de varredura | `15.0` | 1.0 … 40.0 | `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_precision`, `sim_rtabmap_legacy`, `sim_smoke`, `sim_validation` | taxa baixa aumenta a distancia percorrida entre deteccoes | 15-20 Hz e a faixa dos LiDAR 2D de baixo custo |
| `sensors.lidar_min` | m | alcance minimo do LiDAR | `0.1` | 0.02 … 1.0 | — | leitura abaixo do minimo e invalida e o safety_shield zera o comando | feixe montado 7 mm acima do disco das helices, entao nao ha eco proprio |
| `sensors.lidar_max` | m | alcance maximo | `12.0` | 1.0 … 40.0 | — | alcance curto encurta a distancia de frenagem disponivel | 12 m cobre os 14 m da arena com folga |
| `sensors.lidar_noise` | m | desvio padrao do ruido gaussiano por raio | `0.01` | 0.0 … 0.2 | — | ruido subestimado torna o filtro temporal otimista | valor inicial de simulacao, nao medida de sensor real |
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

### `fault_injection`

Proprietário: `imav_sim/fault_injection.py` · parâmetro ROS · aplica-se a: sim

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `fault_injection.seed` | - | semente de todo sorteio; mesmo seed reproduz a mesma falha | `2026` | 0 … 2147483647 | — | sem semente fixa um teste que falha nao se repete | random.Random(seed) no no |
| `fault_injection.latency` | s | atraso fixo aplicado a cada mensagem relayada | `0.0` | 0.0 … 2.0 | `sim_faults` | entra direto na distancia de frenagem | valor de experimento |
| `fault_injection.jitter` | s | atraso extra sorteado uniformemente em [0, jitter] | `0.0` | 0.0 … 2.0 | `sim_faults` | idem latency, com ordem de chegada variavel | valor de experimento |
| `fault_injection.dropout` | - | probabilidade de descartar cada mensagem | `0.0` | 0.0 … 1.0 | `sim_faults` | perda alta leva o supervisor a HOLD, que e o comportamento esperado | valor de experimento |
| `fault_injection.noise` | m | desvio padrao somado as distancias de LiDAR e rangefinder | `0.0` | 0.0 … 1.0 | `sim_faults` | ruido alto encurta falsamente a distancia livre | valor de experimento |
| `fault_injection.freeze_start` | s | instante, desde a primeira mensagem, em que o conteudo congela | `0.0` | 0.0 … 3600.0 | `sim_faults` | congelamento e mais perigoso que perda porque parece saudavel | valor de experimento |
| `fault_injection.freeze_duration` | s | duracao do congelamento; 0 desliga | `0.0` | 0.0 … 3600.0 | `sim_faults` | idem freeze_start | valor de experimento |
| `fault_injection.lidar_loss_start` | s | instante em que /scan para de sair | `0.0` | 0.0 … 3600.0 | `sim_faults` | sem /scan o supervisor deve ir para HOLD | valor de experimento |
| `fault_injection.lidar_loss_duration` | s | duracao da perda de LiDAR; 0 desliga | `0.0` | 0.0 … 3600.0 | `sim_faults` | idem lidar_loss_start | valor de experimento |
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
| `cuvslam.image_width` | px | largura esperada das imagens retificadas no driver ZED de hardware | `1280` | 64 … 2048 | `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_mapping`, `sim_precision`, `sim_rtabmap_legacy`, `sim_smoke`, `sim_validation` | valor diferente da CameraInfo impede calibracao coerente | modo HD720 da ZED Mini |
| `cuvslam.image_height` | px | altura esperada das imagens retificadas no driver ZED de hardware | `720` | 64 … 2048 | `sim_cuvslam`, `sim_cuvslam_3cam`, `sim_faults`, `sim_fidelity`, `sim_mapping`, `sim_precision`, `sim_rtabmap_legacy`, `sim_smoke`, `sim_validation` | valor diferente da CameraInfo impede calibracao coerente | modo HD720 da ZED Mini |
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
| `safety_shield.max_speed` | m/s | teto de velocidade horizontal deixado passar | `0.35` | 0.05 … 3.0 | — | teto alto exige distancia de frenagem maior que o alcance do LiDAR | limite inicial de bancada; exige calibracao em voo |
| `safety_shield.max_yaw_rate` | rad/s | teto de velocidade angular em yaw | `0.35` | 0.05 … 3.0 | — | yaw rapido borra a estereo e derruba o tracking | limite inicial de bancada; exige calibracao em voo |
| `safety_shield.deceleration` | m/s^2 | desaceleracao suposta no modelo de frenagem | `0.5` | 0.05 … 10.0 | — | superestimar frena tarde demais | valor conservador; nao medido em voo |
| `safety_shield.latency` | s | latencia suposta entre decidir e o motor responder | `0.2` | 0.0 … 2.0 | — | subestimar encurta a distancia de parada calculada | cadeia proposta->arbiter->shield->bridge->DDS nao medida ponta a ponta |
| `safety_shield.margin` | m | folga somada a distancia de parada | `0.1` | 0.0 … 2.0 | — | margem zero aceita parar encostado | valor conservador |
| `safety_shield.radius` | m | raio do drone somado ao veto de obstaculo | `0.23` | 0.05 … 1.0 | — | raio menor que o envelope aceita rota que raspa | envelope 0.333/2 = 0.167 mais 0.063 de folga |
| `safety_shield.persistence` | s | quanto tempo uma deteccao continua valendo sem novo eco | `0.5` | 0.05 … 10.0 | — | persistencia curta faz poste fino sumir num unico quadro sem retorno | 0.5 s = 10 varreduras a 20 Hz |

### `vehicle_command_bridge`

Proprietário: `imav_autonomy/vehicle_command_bridge.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `vehicle_command_bridge.timeout` | s | idade maxima do comando seguro aceito antes de zerar | `0.3` | 0.05 … 5.0 | — | unico ponto que fala com o ArduPilot; timeout longo prolonga comando morto | menor que safety_shield.timeout de proposito |
| `vehicle_command_bridge.max_speed` | m/s | teto final de velocidade horizontal, redundante com o do shield | `0.35` | 0.05 … 3.0 | — | ultima barreira antes do /ap/cmd_vel | igual a safety_shield.max_speed por decisao, nao por acaso |
| `vehicle_command_bridge.max_yaw_rate` | rad/s | teto final de yaw, redundante com o do shield | `0.35` | 0.05 … 3.0 | — | ultima barreira antes do /ap/cmd_vel | igual a safety_shield.max_yaw_rate |

### `health_supervisor`

Proprietário: `imav_autonomy/health_supervisor.py` · parâmetro ROS · aplica-se a: sim, hardware

| parâmetro | unidade | significado | padrão | faixa | perfis que mudam | impacto de segurança | evidência |
|---|---|---|---|---|---|---|---|
| `health_supervisor.timeout` | s | silencio de um topico obrigatorio que leva a HOLD | `1.0` | 0.1 … 10.0 | — | timeout longo mantem NOMINAL com sensor morto | maior que o periodo do sensor mais lento do perfil |
| `health_supervisor.degraded_covariance` | m^2 | covariancia de odometria acima da qual o estado vira DEGRADED | `0.1` | 0.0001 … 10000.0 | — | limiar alto esconde odometria ruim | covariancia observada com tracking bom fica na casa de 1e-5 |
| `health_supervisor.max_covariance` | m^2 | covariancia acima da qual a odometria nem conta como recebida | `1.0` | 0.001 … 100000.0 | — | aceitar covariancia absurda e o mesmo que nao verificar | o RTAB-Map usa 9999 para sinalizar perda |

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
| `sim_mapping` | sim | `base` | grava banco RTAB-Map no diretório do run; nunca altera `maps/arena.db` |
| `sim_precision` | sim | `base` | referência de navegação fina: LiDAR a 0,25° e 20 Hz |
| `sim_rtabmap_legacy` | sim | `sim_precision` | comparação temporária; fora do fluxo padrão |
| `sim_smoke` | sim | `base` | sensores mais leves; provider continua cuVSLAM |
| `sim_validation` | sim | `sim_precision` | integração isolada: portas e instância próprias, para rodar junto de outra sessão sem disputar recurso |

## Migração de nomes

Nome antigo usado num perfil produz erro citando o substituto.

| nome antigo | situação |
|---|---|
| `safety_shield.max_ttl` | renomeado para `command_arbiter.max_ttl` |
| `rtabmap.frame_id` | RTAB-Map global consome o contrato canonico |
| `rtabmap.subscribe_stereo` | virou rtabmap_mapping opcional |
| `stereo_odometry.frame_id` | backend deve produzir odom -> base_link |
| `stereo_odometry.odom_frame_id` | backend RTAB-Map deixou o fluxo padrao |
| `vision_pose_bridge.max_age` | virou external_nav_bridge.odom_timeout |
| `vision_pose_bridge.odom_topic` | a ponte agora consome /localization/odom fixo |
