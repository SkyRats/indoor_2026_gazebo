# ADR 0007 — Odometria local é independente da localização global

**Status:** aceito · **Substitui:** RTAB-Map como odometria primária

## Problema

Loop closure corrige o mapa com saltos válidos globalmente, mas esses saltos
não são uma fonte segura para o EKF3 nem para controle de precisão. O backend
anterior também vazava `/rtabmap/odom` para a ponte do autopiloto.

## Decisão

`localization.launch.py` seleciona um backend e o esconde atrás de
`/localization/backend/odom`. Somente `odometry_adapter` publica
`/localization/odom` e `odom -> base_link`; somente `external_nav_bridge`
publica `/ap/tf`.

ZED SDK VIO `GEN_3` é o baseline de hardware. cuVSLAM release-3.2 é o candidato
de benchmark na Orin Nano 8 GB com Humble e JetPack 6.1/6.2. RTAB-Map fica como
consumidor global ou baseline legacy.

## Consequências

- `map -> odom` pode corrigir o planejamento sem saltar a pose do EKF3.
- ZED positional tracking fica desligado quando cuVSLAM usa os sensores ZED.
- `hardware_precision` só muda para cuVSLAM com a evidência definida em
  `docs/vio_benchmark.md`.
- Hardware e simulação mantêm os mesmos contratos ROS.
