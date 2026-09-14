# Tutorial — migrar da simulação para hardware real

Este guia cobre a passagem da pilha atual para voo real com **Pixhawk/AP_DDS**,
**Jetson Orin Nano**, **ZED Mini** e **rangefinder**.

> Contrato mantido: da `localization/odom` para frente, simulação e hardware
> usam os mesmos tópicos e a mesma cadeia de comando (ver
> [architecture.md](architecture.md) e [ADR 0005](adr/0005-separacao-simulacao-hardware.md)).

## 1) O que instalar (uma vez por máquina)

Siga [setup.md](setup.md). Para hardware, os pontos obrigatórios são:

- ROS 2 Humble;
- `zed_wrapper` (ZED SDK 5.2.x + wrapper v5.2.2 pinado);
- AP_DDS ativo no autopiloto (Pixhawk) e bridge para `/ap/*`;
- Isaac ROS release-3.2 **apenas** se for usar `hardware_cuvslam`.

Valide antes de voar:

```bash
./tools/imav doctor --profile hardware_precision
./tools/imav doctor --profile hardware_zed_vio
./tools/imav doctor --profile hardware_cuvslam
```

## 2) O que muda da simulação para o hardware

### Nós que **sobem** em hardware (`hardware.launch.py`)

- `imav_localization/localization.launch.py`
  - provider `zed_sdk`: `zed_camera.launch.py` (wrapper), `odometry_adapter`,
    `external_nav_bridge`, `frames.launch.py`.
  - provider `cuvslam`: `zed_sensors.launch.py` (wrapper sem tracking),
    `cuvslam_container`, `odometry_adapter`, `external_nav_bridge`,
    `frames.launch.py`.
- `imav_autonomy/autonomy.launch.py`
  - sempre: `command_arbiter`, `safety_shield`, `vehicle_command_bridge`,
    `health_supervisor`, `depth_scan`;
  - opcionais por perfil: `window_rgbd`, `window_traverse`, `bar_cross`,
    `bar_under`, `tube_pass`, `thermal_detector`, `hotbox_release`.

### Nós que **não sobem** em hardware (ficam só na simulação)

- `gzserver` / `gzclient`;
- `ardupilot_sitl`;
- `micro_xrce_agent` local do `sim.launch.py`;
- `imav_sim/fault_injection`;
- `imav_sim/thermal_camera_sim`;
- `sitl_gps_reference` (perfil `sitl_gps`, proibido em hardware).

## 3) Como subir a pilha no hardware

1. Compile:

   ```bash
   ./tools/imav build
   ```

2. Carregue o ambiente do workspace:

   ```bash
   source <(./tools/imav env)
   ```

3. Suba o bringup de hardware (escolha um perfil):

   ```bash
   ros2 launch imav_bringup hardware.launch.py profile:=hardware_precision
   # ou: profile:=hardware_zed_vio
   # ou: profile:=hardware_cuvslam
   ```

## 4) Verificar tópicos publicados (inventário completo + críticos)

Com a pilha de pé:

```bash
RUN_ID="$(date -u +%Y%m%dT%H%M%SZ)-hardware-topics"
OUT_DIR="artifacts/runs/${RUN_ID}"
mkdir -p "${OUT_DIR}"
ros2 topic list | sort | tee "${OUT_DIR}/topics_all.txt"
```

Isso gera o inventário completo de tópicos publicados/visíveis no run.

Depois valide os tópicos críticos do contrato:

```bash
ros2 topic info -v /localization/odom
ros2 topic info -v /localization/status
ros2 topic info -v /localization/external_nav_status
ros2 topic info -v /ap/tf
ros2 topic info -v /scan
ros2 topic info -v /range/down
ros2 topic info -v /ap/status
ros2 topic info -v /ap/cmd_vel
ros2 topic echo /autonomy/state --once
```

Esperado:

- `/ap/cmd_vel`: **1 publisher** (`vehicle_command_bridge`);
- `/localization/odom`: **1 publisher** (`odometry_adapter`);
- `/ap/tf`: **1 publisher** (`external_nav_bridge`) nos perfis que não são
  `sitl_gps`;
- `/autonomy/state`: `NOMINAL` para liberar saída de `HOLD`.

## 5) Checklist rápido de transferência sim → real

- [ ] `target: hardware` em perfil versionado (`hardware_precision`,
      `hardware_zed_vio` ou `hardware_cuvslam`);
- [ ] sem Gazebo/SITL/fault injection no launch;
- [ ] ZED publicando imagem, depth e IMU sem stale;
- [ ] `/localization/status` com `tracking_state=TRACKING`;
- [ ] `/localization/external_nav_status` em `NOMINAL`;
- [ ] `/ap/status` chegando contínuo;
- [ ] `/range/down` ativo;
- [ ] `/scan` ativo;
- [ ] `/ap/cmd_vel` com publisher único;
- [ ] evidência do run salva em `artifacts/runs/<id>/`.
