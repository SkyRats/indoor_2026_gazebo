# Problemas conhecidos

Cada item abaixo foi observado nesta máquina, com o sintoma exato que apareceu.

## O SITL sobe e não sai do lugar

**Sintoma:** `/tmp/ArduCopter.log` para em `Waiting for connection ....`,
nenhum tópico `/ap/*` real aparece (só os que este repositório publica), e o
smoke test falha em `sitl` e `ap_status`.

**Causa:** a `SERIAL0` do SITL é `tcp:0:wait` por padrão — o binário bloqueia
até um GCS conectar. Com `--no-mavproxy` ninguém conecta, e ele espera para
sempre.

**Solução:** já aplicada. O `sim.launch.py` passa `--udp`, que troca a
`SERIAL0` por `udpclient` (`sim_vehicle.py:1068`) e deixa o boot seguir. Se
você chamar o `sim_vehicle.py` à mão sem MAVProxy, precisa do mesmo.

## Nenhuma mensagem em `/clock`, mas o Gazebo está publicando

**Causa:** o `gazebo_ros` publica `/clock` com `ClockQoS` — *best effort*,
profundidade 1. Um subscriber `reliable` **não casa** e recebe zero mensagem,
sem erro nenhum.

**Solução:** assinar `/clock` com `BEST_EFFORT`. O mesmo vale para os tópicos
`/ap/*` do AP_DDS.

## `sim_vehicle.py: error: option -S: invalid integer value: '1.0'`

O `-S/--speedup` só aceita inteiro. Por isso `launch.speedup` é `int` no
schema, e um perfil com `1.0` é recusado na validação, antes de subir nada.

## Sobra um `arducopter` depois de encerrar

**Causa:** com `DISPLAY` definido, o `run_in_terminal_window.sh` do ArduPilot
abre um `xterm`, e o `arducopter` vira filho **do xterm**, num grupo de
processos diferente. `killpg` no grupo do run não o alcança.

**Solução:** já aplicada. O `sim.launch.py` roda o SITL com `DISPLAY` vazio,
que faz o script cair no ramo de subshell comum — o processo fica dentro do
grupo do run. O `imav down` confere e reclama se algo sobrar.

## `smoke_check` falha em `cameras`

Sem `DISPLAY`, o Gazebo Classic não tem contexto GL e as câmeras não
renderizam. O rangefinder é sensor de raio, de CPU, e continua funcionando —
por isso o smoke pode passar em `rangefinder` e falhar em `cameras` e `scan` no
mesmo run.

Rode com o `DISPLAY` de um X ativo, ou instale `xvfb`. O `doctor` avisa antes.

## Gazebo morre com `Address already in use`

Outra sessão do Gazebo está usando a porta. Este projeto usa
`launch.gazebo_port` (11565 por padrão) justamente para não brigar com uma
sessão manual em 11345. O `doctor` checa se a porta do perfil está livre.
Se precisar de duas execuções ao mesmo tempo, mude `gazebo_port`, `dds_port` e
`instance` num perfil — as três, porque o SITL soma `10 × instance` a todas as
suas portas.

## O supervisor fica em `HOLD` e nada se move

Por projeto: condição desconhecida é insegura, e todo nó da cadeia nasce em
`HOLD`. Para saber **o que** falta:

    ros2 topic echo /autonomy/health --once

O JSON traz `missing` (tópicos obrigatórios silenciosos), `tf`,
`command_publishers` e `duplicates`. O supervisor também repete o motivo no
log a cada 5 s enquanto não está `NOMINAL`. O `smoke_check` inclui esse mesmo
JSON no detalhe da falha.

## `PreArm: Need Position Estimate` / `AHRS: waiting for home`

Sem GPS o EKF3 não tem origem. Ver
[runbook.md](runbook.md#armar-e-voar-sem-gps): `set_ekf_origin` depois que o
`/ap/tf` já está publicando.

## `PreArm: Rangefinder 1: No Data`

O tópico ROS `/range/down` não alimenta automaticamente o EKF3. Na versão de
`ardupilot_gazebo` pinada, o bloco que encaminharia um `RaySensor` ao FDM está
desativado no plugin. Usar `RNGFND1_TYPE=100` deixa o backend SITL sem amostras.

O perfil de simulação segue `Tools/autotest/default_params/gazebo-iris.parm` do
ArduPilot: rangefinder analógico (`RNGFND1_TYPE=1`, pino 0) com
`SIM_SONAR_SCALE` e `RNGFND1_SCALING` iguais. Reinicie toda a execução depois de
alterar esses parâmetros; `RNGFND1_TYPE` não muda de backend sem reboot. O
`/range/down` geométrico continua separado e é usado pelo safety shield.

## `The stereo baseline (0.000000) should be positive`

Aparece se o par estéreo virar um `multicamera`: o `gazebo_ros` aplica o
`hack_baseline` às duas câmeras e o `Tx` dos dois lados fica igual. Qualquer
backend estéreo recebe então CameraInfo com baseline zero.

O modelo usa dois `<sensor>` separados de propósito, e só o direito leva
`hack_baseline`. O comentário no `templates/iris_imav.sdf.in` explica.

## `INTERNAL_ERROR(flow_of_control)` em `quaternion.cpp:673`

Um backend pode sinalizar perda de tracking com pose zerada, quaternion
`[0,0,0,0]` ou covariância extrema. Repassar isso cru derruba o
ArduPilot, e **o erro fica latchado**: ele recusa armar até o SITL reiniciar.

O `odometry_adapter` e o `external_nav_bridge` descartam a amostra e publicam
o motivo. O supervisor entra em `DEGRADED` ou `HOLD`; pose inválida não chega
ao EKF3.

## `provider cuvslam ausente`

Esta máquina não tem Isaac ROS release-3.2. O smoke grava `INCOMPLETE` e código
2; isso não é uma falha do Gazebo nem uma validação da VIO. Instale a release
3.2 apenas em ROS 2 Humble com JetPack 6.1/6.2 e repita `doctor`.

## ZED e cuVSLAM publicam odometria ao mesmo tempo

Isso é erro de composição. Use um perfil só. Em `hardware_cuvslam`, o launch
`zed_sensors.launch.py` define `pos_tracking_enabled: false`; o wrapper fornece
somente imagens, CameraInfo e IMU ao cuVSLAM. Em `hardware_zed_vio`, apenas a
odometria GEN_3 é conectada ao adapter. O smoke deve encontrar exatamente um
publisher em `/localization/odom`.

## O ArduPilot descarta todas as poses e não diz nada

`use_sim_time` incoerente. Carimbar com `now()` de parede (~1,79e9 s) junto de
dados em tempo de simulação (~85 s) faz o ArduPilot achar tudo velho demais.
Todo nó da pilha recebe `use_sim_time` do perfil por isso.

## `colcon build` reclama de `ardupilot_msgs` já existir num underlay

O `install/` do próprio workspace estava sourceado. O `./tools/imav build` já
roda sem o overlay por isso. Se aparecer, é sinal de que alguém chamou o
`colcon` direto depois de um `source install/setup.bash`.

## Sobras da estrutura antiga

`install/indoor_mission/` continua no disco de builds anteriores. Não é usado
por nada da estrutura nova e some num `rm -rf build install && ./tools/imav
build` — **desde que nenhuma sessão antiga esteja rodando com ele carregado**.
## cuVSLAM se perde depois de encostar em um obstáculo

Uma colisão pode retirar textura útil das câmeras frontais e introduzir uma
rotação ou aceleração brusca. No run
`20260909T001508.681796Z-sim-sim_cuvslam`, um contato controlado fez o cuVSLAM
alternar entre poses separadas por 1,04 m, 1,78 m, 2,62 m e 1,61 m, apesar de o
backend ainda declarar `TRACKING`. O `external_nav_bridge` rejeitou os saltos,
entrou em `HOLD` e interrompeu `/ap/tf`; portanto o salto nasceu na odometria
visual e não no EKF3.

Consulte simultaneamente:

```bash
ros2 topic echo /localization/status
ros2 topic echo /localization/external_nav_status
ros2 topic echo /autonomy/health
```

Não aumente `max_translation_jump` para esconder o problema. A correção deve
vir de prevenção de colisão, melhor cobertura visual, calibração e benchmark
da terceira câmera. Depois de uma perda com salto de referência, mantenha
`HOLD`; retomar ExternalNav exige uma política explícita de reinicialização do
EKF3 e não uma aceitação automática da nova pose.

Na mesma sonda, o perfil de três câmeras não apresentou salto durante os 50
segundos observados e permaneceu `NOMINAL`. É evidência inicial favorável à
câmera inferior, ainda insuficiente para afirmar que toda colisão será
recuperada.
