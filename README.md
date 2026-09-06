# indoor_2026_gazebo

Simulação da **competição indoor da IMAV 2026** (INSA Strasbourg) em Gazebo
Classic 11 + ArduPilot SITL + ROS 2 Humble, com localização visual por SLAM
para voo autônomo **sem GPS**.

![Planta da arena](arena_layout.png)

## O que tem aqui

| pasta | conteúdo |
|---|---|
| `worlds/imav2026_indoor.world` | arena oficial IMAV 2026 (14 × 7 × 4 m) |
| `worlds/indoor_arena.world` | arena de treino simples (portal vermelho/azul) |
| `models/imav2026_arena/` | obstáculos das 4 missões + plataforma de decolagem |
| `models/landing_platform/` | plataforma de pouso **móvel** (curso 1 m + pitch ±15°) |
| `models/indoor_hall/` | hall 24 × 15 × 5,5 m em volta da arena, com textura pro SLAM |
| `models/iris_with_depth_cam/` | Iris + ZED Mini **estéreo** (par 63 mm) + câmera de pouso |
| `models/aruco_gate/` | portal de treino |
| `config/` | parâmetros do EKF3 (GPS / visão) e perfil de drone mal calibrado |
| `src/indoor_mission/` | pacote ROS 2 da missão (comunicação 100 % DDS) |
| `src/ardupilot_msgs/` | tipos ROS 2 do `AP_DDS` (cópia do ArduPilot) |
| `src/imav_gazebo_plugins/` | plugins do Gazebo (aciona a plataforma móvel) |
| `scripts/setup_env.sh` | ambiente (paths do Gazebo, ROS, DDS) — **source antes de tudo** |
| `scripts/run_sitl.sh` | sobe o SITL com os parâmetros e flags certos |
| `scripts/make_hall_textures.py` | gera as texturas não-repetitivas das paredes do hall |

## Antes de rodar

Este repo tem só a simulação — ele **depende de duas ferramentas DDS que
precisam ser compiladas do zero** (as versões de apt/snap estão desalinhadas
com o ArduPilot e não funcionam):

| ferramenta | papel | origem e versão testada |
|---|---|---|
| `microxrceddsgen` | build: gera o código DDS ao compilar o ArduPilot | fork da **ArduPilot** (não o da eProsima), tag **`v4.7.2`** |
| `MicroXRCEAgent` | runtime: ponte SITL ↔ ROS 2 | **eProsima**, tag **`v2.4.3`** (não o snap) |

O passo a passo das duas está na **seção 2** do tutorial. Depois disso, o
ArduPilot precisa ser recompilado com `./waf configure --board sitl
--enable-DDS && ./waf copter`.

O resto da montagem (Ubuntu 22.04 + ROS 2 Humble + **Gazebo Classic 11**,
ArduPilot `master` @ `cbe0c39d5` / `ArduCopter V4.8.0-dev`, e as variáveis de
ambiente do `.bashrc`) está fixado com commit e versão na
**[seção 2.1 do tutorial](TUTORIAL_LAUNCH.md#21-ambiente-de-referência-versões-exatas)** —
é por onde começar numa máquina nova.

Depois de instaladas, **todo terminal precisa do ambiente**:

```bash
source scripts/setup_env.sh
```

Isso põe os modelos, mundos e plugins deste repo nos caminhos do Gazebo. Sem
isso o mundo sobe sem a arena, sem o hall e sem o drone. O script avisa,
nomeando o que falta, em vez de falhar em silêncio.

**[TUTORIAL_LAUNCH.md](TUTORIAL_LAUNCH.md)** tem o passo a passo completo de
como subir tudo, mais uma seção de troubleshooting com os problemas reais que
já apareceram (versão do agente DDS, QoS, lifecycle node do ArUco, parâmetros
do ArduPilot renomeados, etc.).

## Arquitetura

```
Gazebo (ZED Mini estéreo) ► RTAB-Map (SLAM)  ──►  /ap/tf  ──►  ArduPilot
                                                                  │ (EKF3 ExternalNav,
                                                                  │  sem GPS)
                                                                  ▼
        gate_mission  ◄── /ap/pose/filtered, /ap/status ──  Micro XRCE-DDS
              └────────────────► /ap/cmd_vel ──────────────────►
```

- **Sem MAVROS**: tudo via DDS nativo do ArduPilot (`AP_DDS`).
- **Sem GPS**: a pose do SLAM entra como `ExternalNav` no EKF3 — a mesma
  configuração que roda no drone real com a ZED Mini.
- **Mapear antes, localizar depois**: o RTAB-Map roda em modo *mapping* na
  vistoria da arena e em modo *localization* no dia da prova.

## Estado

- [x] Arena oficial modelada a partir do Rulebook V3
- [x] SLAM **estéreo** alimentando o EKF3 sem GPS, via DDS — profundidade por
      disparidade, não pelo z-buffer
- [x] Câmera dedicada olhando pra baixo, para o pouso de precisão
- [x] Detecção ArUco (5×5 na arena oficial, 4×4 no portal de treino)
- [ ] Lógica das 4 missões oficiais (M1 percurso, M2 sala escura,
      M3 hot spot, M4 turbina) — ver seção 6 do tutorial
- [x] Plataforma de pouso móvel — curso de 1 m a 0,1 m/s + pitch ±15°,
      acionada por juntas com PID (o prato empurra o drone de verdade)
- [x] Hall em volta da arena — paredes com textura única (não tilada, pra não
      criar loop closure ambíguo) e sala escura de fato escura
- [ ] Bebês da M2, caixa quente da M3

## Créditos

O desenho da arena e a textura do piso são derivados do rulebook oficial,
reproduzidos para fins de simulação conforme a nota de copyright do documento:

> Kiefer, R., Pavot, T. (Ed) (2026). *"IMAV 2026 Competition Rules for Indoor
> and Outdoor Competitions"*. 17th International Micro Air Vehicle Conference
> and Competition. INSA Strasbourg, Strasbourg, France. September, 2026.
