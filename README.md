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
| `models/imav2026_arena/` | obstáculos das 4 missões + plataformas ArUco |
| `models/iris_with_depth_cam/` | quadricóptero Iris + câmera RGB-D (ZED Mini simulada) |
| `models/aruco_gate/` | portal de treino |
| `config/` | parâmetros do EKF3 (GPS / visão) e perfil de drone mal calibrado |
| `src/indoor_mission/` | pacote ROS 2 da missão (comunicação 100 % DDS) |
| `src/ardupilot_msgs/` | tipos ROS 2 do `AP_DDS` (cópia do ArduPilot) |

## Antes de rodar

Este repo tem só a simulação — ele **depende de duas ferramentas DDS que
precisam ser compiladas do zero** (as versões de apt/snap estão desalinhadas
com o ArduPilot e não funcionam):

| ferramenta | papel | origem |
|---|---|---|
| `microxrceddsgen` | build: gera o código DDS ao compilar o ArduPilot | fork da **ArduPilot** (não o da eProsima) |
| `MicroXRCEAgent` | runtime: ponte SITL ↔ ROS 2 | eProsima, tag **v2.4.3** (não o snap) |

O passo a passo das duas está na **seção 2** do tutorial. Depois disso, o
ArduPilot precisa ser recompilado com `./waf configure --board sitl
--enable-DDS && ./waf copter`.

**[TUTORIAL_LAUNCH.md](TUTORIAL_LAUNCH.md)** tem o passo a passo completo de
como subir tudo, mais uma seção de troubleshooting com os problemas reais que
já apareceram (versão do agente DDS, QoS, lifecycle node do ArUco, parâmetros
do ArduPilot renomeados, etc.).

## Arquitetura

```
Gazebo (câmera RGB-D)  ──►  RTAB-Map (SLAM)  ──►  /ap/tf  ──►  ArduPilot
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
- [x] SLAM RGB-D alimentando o EKF3 sem GPS, via DDS
- [x] Detecção ArUco (5×5 na arena oficial, 4×4 no portal de treino)
- [ ] Lógica das 4 missões oficiais (M1 percurso, M2 sala escura,
      M3 hot spot, M4 turbina) — ver seção 6 do tutorial
- [ ] Bebês da M2, caixa quente da M3, plataforma de pouso móvel da M4

## Créditos

O desenho da arena e a textura do piso são derivados do rulebook oficial,
reproduzidos para fins de simulação conforme a nota de copyright do documento:

> Kiefer, R., Pavot, T. (Ed) (2026). *"IMAV 2026 Competition Rules for Indoor
> and Outdoor Competitions"*. 17th International Micro Air Vehicle Conference
> and Competition. INSA Strasbourg, Strasbourg, France. September, 2026.
