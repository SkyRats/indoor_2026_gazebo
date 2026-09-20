# Arquitetura

## Pacotes e dependências

```text
src/
├── imav_bringup/         composição, perfis e health checks
├── imav_sim/             worlds, modelos, sensores e fault injection
├── imav_gazebo_plugins/  plugin C++ da plataforma móvel
├── imav_localization/    backends VIO, contrato canônico e ExternalNav
└── imav_autonomy/        perception/navigation/precision/safety/mission/vehicle
vendor/ardupilot_msgs/    código copiado do upstream
archive/legacy/           fora do build por COLCON_IGNORE
```

```mermaid
graph TD
  B[imav_bringup] --> S[imav_sim]
  B --> L[imav_localization]
  B --> A[imav_autonomy]
  B --> G[imav_gazebo_plugins]
  L --> M[vendor/ardupilot_msgs]
  A --> M
```

`imav_sim` não depende de autonomia; `imav_localization` não depende de
missão; bringup compõe e não contém algoritmo. Simulação e hardware usam os
mesmos tópicos a partir dos produtores de sensor.

## Odometria local e localização global

```mermaid
flowchart LR
  stereo[estéreo retificada] --> selector{provider do perfil}
  imu[IMU sincronizada] --> selector
  selector -->|cuvslam| cu[Isaac ROS cuVSLAM 3.2]
  selector -->|zed_sdk| zed[ZED SDK VIO GEN_3]
  selector -->|rtabmap_legacy| legacy[StereoOdometry legacy]
  cu --> internal[/localization/backend/odom]
  zed --> internal
  legacy --> internal
  internal --> adapter[odometry_adapter]
  adapter --> odom[/localization/odom]
  adapter --> status[/localization/status]
  adapter --> tf[odom → base_link]
  odom --> ext[external_nav_bridge]
  status --> ext
  ext --> aptf[/ap/tf]
  aptf --> ekf[ArduPilot EKF3 ExternalNav]
  odom --> map[RTAB-Map opcional]
  perception[percepção] --> map
  map --> global[map → odom / planejamento global]
```

`localization.launch.py` seleciona exatamente um produtor interno. Somente
`odometry_adapter` publica `/localization/odom` e `odom -> base_link`.
`external_nav_bridge` conhece apenas a interface canônica. Ele rejeita
timestamp velho ou regressivo, frames errados, tracking inválido, taxa baixa,
saltos, covariância e latência fora dos limites antes de publicar `/ap/tf`.

`odom -> base_link` é contínua e alimenta controle, frenagem e EKF3.
`map -> odom` pode corrigir o mapa global. Loop closure nunca altera diretamente
a pose enviada ao autopiloto e nunca há dois TFs para a mesma relação.

### Política de backend

| papel | provider | situação |
|---|---|---|
| baseline inicial de hardware | ZED SDK `GEN_3` | padrão em `hardware_precision` até benchmark |
| candidato principal do benchmark | cuVSLAM / Isaac ROS release-3.2 | Orin Nano 8 GB, Humble, JetPack 6.1/6.2 |
| comparação temporária | RTAB-Map StereoOdometry | perfil legacy, fora do quick start |
| global opcional | RTAB-Map SLAM | consome `/localization/odom` |

A promoção de cuVSLAM depende do benchmark conjunto descrito em
[vio_benchmark.md](vio_benchmark.md), incluindo depth, percepção, varredura
derivada da depth, segurança e logging. Modernidade do backend não é evidência.

## Frames e sensores

```text
map --correção global opcional--> odom --VIO contínua--> base_link
                                                       ├─ zed/câmeras ópticas
                                                       ├─ imu_link
                                                       ├─ range_down_link
                                                       ├─ down_cam_link
                                                       └─ thermal_cam_link
```

Na simulação, os olhos têm frames ópticos distintos, baseline de `0,063 m`,
CameraInfo própria e stamps do mesmo passo do Gazebo. `/imu/data` usa
`imu_link`; `frames.launch.py` registra a extrínseca câmera–IMU. Não existe
câmera depth perfeita baseada em z-buffer.

| tópico | tipo | produtor único / consumidor principal |
|---|---|---|
| `/localization/odom` | `nav_msgs/Odometry` | `odometry_adapter` / controle e bridge |
| `/localization/status` | `std_msgs/String` JSON | adapter / bridge e supervisor |
| `/localization/external_nav_status` | `std_msgs/String` JSON | bridge / supervisor |
| `/ap/tf` | `tf2_msgs/TFMessage` | `external_nav_bridge` / AP_DDS |
| `/perception/depth/image` | `sensor_msgs/Image` 32FC1 | `stereo_depth` (sim) ou ZED / `depth_scan`, `window_rgbd` |
| `/scan` | `sensor_msgs/LaserScan` em `base_link` | `depth_scan` (faixa da profundidade, ADR 0020) ou fault injection / safety |
| `/range/down` | `sensor_msgs/Range` | sensor ou fault injection / supervisor |
| `/thermal/image_raw` | `sensor_msgs/Image` 32FC1 Celsius | câmera térmica real ou `thermal_camera_sim` / `thermal_detector` |
| `/perception/hot_boxes` | `std_msgs/String` JSON | `thermal_detector` / guarda de soltura da Missão 3 |
| `/payload/release` | `std_srvs/Trigger` | guarda de soltura / backend de servo ou plugin Gazebo |
| `/payload/status` | `std_msgs/String` JSON | backend do atuador / guarda de soltura |
| `/perception/passages` | `std_msgs/String` JSON | `window_rgbd` / observações geométricas brutas e avaliadores |
| `/perception/window_track` | `std_msgs/String` JSON | `window_rgbd` / `window_traverse` |
| `/perception/bars` | `std_msgs/String` JSON | `window_rgbd` / `bar_cross` |
| `/ap/cmd_vel` | `geometry_msgs/TwistStamped` | somente `vehicle_command_bridge` |

A janela usa aquisição geométrica global, tracking de moldura na ROI do marco
travado e, depois do commit, progresso por odometria. A barra separa detecção
visual de medida métrica e clearance exige consenso 2-de-3. Estados, handover
e limites estão centralizados no
[ADR 0018](adr/0018-aquisicao-tracking-e-clearance-visual.md).

## Fluxo de comando

```text
proposal {source, stamp, TTL, priority, frame, mode}
  → command_arbiter
  → /autonomy/cmd_selected
  → safety_shield
  → /autonomy/cmd_safe
  → vehicle_command_bridge
  → /ap/cmd_vel
```

Prioridade: `emergency > recovery > precision > navigation > legacy`.
Comando vencido vira zero. A frenagem usa
`d_stop = v × latency + v²/(2 × deceleration) + margin`, em SI, e o filtro
temporal da varredura mantém uma detecção fina para que um frame sem eco não
libere a trajetória. A varredura cobre só o campo de visão da câmera e não
mede superfície sem textura ([ADR 0020](adr/0020-varredura-pela-profundidade-estereo.md)).

## Inicialização

```mermaid
sequenceDiagram
  participant C as tools/imav
  participant B as sim.launch.py
  participant G as Gazebo
  participant D as MicroXRCEAgent
  participant P as ArduPilot SITL
  participant L as localization.launch.py
  participant A as autonomia
  C->>B: perfil + run_dir
  B->>B: resolve e registra configuração
  par processos básicos
    B->>G: gzserver
    B->>D: agente DDS
  end
  B->>B: aguarda /clock
  B->>P: inicia SITL
  B->>L: seleciona um provider + adapter + bridge
  B->>A: arbiter + shield + supervisor + vehicle bridge
  B->>B: aguarda /ap/status
```

Falha de processo crítico encerra o run. `HOLD` é o estado para condição
desconhecida; failsafe do autopiloto leva a `EMERGENCY`.

## Simulação e hardware

Exceção de ensaio: `sitl_gps` usa a pose filtrada do AP como referência
canônica. Com `launch.vio_observer: true` sobe também o cuVSLAM como observador em
`/localization/observer/odom` (desligado por padrão: nenhum nó o consome e custa
~75 % de um núcleo, [ADR 0028](adr/0028-carga-da-pilha-medida-e-reduzida.md)). Não inicia a ponte
ExternalNav e é proibido em hardware. Ver [ADR 0013](adr/0013-gps-sitl-para-isolar-o-voo.md).

| | simulação | hardware |
|---|---|---|
| sensores | Gazebo | ZED Mini e drivers reais |
| câmera térmica | backend radiométrico 32FC1; verdade do mundo confinada ao `imav_sim` | driver radiométrico publica o mesmo 32FC1 |
| soltura | junta física destacável e gravidade | backend de servo implementa `/payload/release` e `/payload/status` |
| autopiloto | SITL | controlador real via AP_DDS |
| relógio | `/clock` | relógio do sistema |
| localização | `sim_cuvslam` | `hardware_zed_vio` ou `hardware_cuvslam` |
| consumidores | contratos canônicos | os mesmos contratos |

O hardware informado é uma Jetson Orin Nano 8 GB. A versão de JetPack deve ser
registrada por `tools/imav doctor` e por `metadata.json`; cuVSLAM 3.2 só é
aceito com ROS 2 Humble e JetPack 6.1/6.2. Esta máquina de desenvolvimento é
x86_64 e não valida a execução na Jetson.
