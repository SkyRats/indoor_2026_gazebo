# IMAV 2026 — navegação indoor

Fundação ROS 2 para o drone IMAV 2026: ArduPilot/AP_DDS, Gazebo Classic,
localização visual inercial, sensores de precisão e uma cadeia única de
comando. Missão final, planejador 3D e percepção neural continuam fora desta
fase.

## Requisitos

Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, ArduPilot SITL com AP_DDS e
MicroXRCEAgent. As versões estão em
[dependencies/versions.yaml](dependencies/versions.yaml); a instalação única
está em [docs/setup.md](docs/setup.md). O wrapper carrega `config/local.env`,
sem configuração do projeto no `.bashrc`.

## Uso

```bash
./tools/imav doctor --profile sim_cuvslam
./tools/imav build
./tools/imav sim --profile sim_cuvslam
```

O smoke test é objetivo: código `0` passou, `1` falhou e `2` ficou incompleto
por falta de dependência ou evidência.

```bash
./tools/imav test smoke --profile sim_cuvslam
```

Cada execução grava perfil resolvido, versões, hardware detectado, logs e
resultado em `artifacts/runs/<id>/`. `Ctrl-C` e `./tools/imav down` encerram
somente os processos registrados para aquele run.

## Localização

O contrato de voo não depende do backend:

```text
estéreo retificada + IMU → backend único → /localization/odom
→ odom -> base_link → external_nav_bridge → /ap/tf → EKF3 ExternalNav
```

- `hardware_zed_vio`: baseline ZED SDK VIO com `GEN_3`;
- `hardware_cuvslam`: candidato de benchmark, Isaac ROS release-3.2;
- `sim_cuvslam`: candidato cuVSLAM na simulação;
- `hardware_precision`: permanece em ZED SDK até o benchmark completo promover
  cuVSLAM.

RTAB-Map só faz mapeamento, loop closure e localização global, ou serve de
baseline legacy. Correções `map -> odom` nunca entram diretamente no EKF3.
O perfil `sim_cuvslam` passou no smoke test completo nesta máquina x86_64 com
Isaac ROS 3.2. Isso valida a integração simulada, não o desempenho na Jetson ou
o backend ZED SDK.

## Pacotes

| pacote | responsabilidade |
|---|---|
| `imav_bringup` | composição, perfis e health checks |
| `imav_sim` | mundos, modelos, sensores e falhas |
| `imav_localization` | backends, odometria canônica, frames e ExternalNav |
| `imav_autonomy` | arbitragem, segurança, supervisor e ponte de comando |
| `imav_gazebo_plugins` | plugin C++ da plataforma móvel |

O único caminho de comando é
`propostas → command_arbiter → safety_shield → vehicle_command_bridge → /ap/cmd_vel`.
Somente `vehicle_command_bridge` publica no tópico do autopiloto.

Documentos: [arquitetura](docs/architecture.md),
[runbook](docs/runbook.md), [configuração](docs/configuration.md),
[tutorial hardware real](docs/tutorial_hardware_real.md),
[benchmark VIO](docs/vio_benchmark.md),
[evidência de validação](docs/validation.md),
[troubleshooting](docs/troubleshooting.md),
[inventário](docs/code_inventory.md) e [ADRs](docs/adr/).
