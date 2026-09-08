# Tutorial de Launch — IMAV 2026 Indoor (ArduPilot + Gazebo + SLAM + DDS)

Guia passo a passo pra subir a simulação completa da **arena oficial da IMAV
2026** (14 × 7 × 4 m, lobby do INSA Strasbourg — Rulebook V3): Gazebo, SITL
do ArduPilot, localização por SLAM (RTAB-Map) e o nó de missão.

A arena de treino antiga (portal vermelho/azul) continua disponível como
alternativa — todo comando abaixo indica como alternar entre as duas.

A missão fala com o ArduPilot **100% via DDS nativo (`AP_DDS`, tópicos
`/ap/...`) — não usa MAVROS**. O MAVProxy do `sim_vehicle.py` continua útil
só pra comandos manuais (arm/mode/takeoff) e leitura de log durante o teste.

Cada bloco abaixo é **um terminal separado**. Todos já carregam o ambiente
certo automaticamente (`.bashrc` cuida do ROS 2, do workspace e do Gazebo) —
não precisa dar `source` manual em nada. Numa máquina nova, esse bloco do
`.bashrc` está em **2.8**; as versões exatas de tudo, em **2.1**.

---

## 1. Visão geral da pasta

```
indoor_2026_gazebo/
├── arena_layout.png            # planta baixa da arena IMAV com todas as cotas
├── config/
│   ├── ek3_external_nav.parm   # config do EKF3 (GPS de teste OU visão real)
│   └── bad_tune.parm           # perfil de drone mal calibrado (opcional)
├── models/
│   ├── imav2026_arena/         # ARENA OFICIAL: obstáculos M1-M4 + plat. de decolagem
│   ├── landing_platform/       # plataforma de pouso MÓVEL (modelo à parte, ver 6.1)
│   ├── indoor_hall/            # hall 24x15x5,5 m em volta da arena (textura pro SLAM)
│   ├── aruco_gate/             # portal de treino (vermelho maior / azul menor)
│   └── iris_with_depth_cam/    # iris + ZED Mini ESTÉREO + câmera de pouso (ver 6.3)
├── worlds/
│   ├── imav2026_indoor.world   # ARENA OFICIAL IMAV 2026 (14x7x4 m, rulebook V3)
│   └── indoor_arena.world      # arena de treino simples (portal vermelho/azul)
├── maps/                       # bancos de dados do RTAB-Map (gerados na vistoria)
├── scripts/
│   └── make_hall_textures.py   # gera as texturas não-repetitivas do hall (ver 6.2)
└── src/
    ├── indoor_mission/         # pacote ROS 2 com o nó de missão (DDS puro)
    │   ├── launch/             # mission / rtabmap_mapping / rtabmap_localization
    │   └── config/             # aruco_tracker{,_imav,_landing}.yaml
    ├── imav_gazebo_plugins/    # MovingPlatformPlugin (aciona a plataforma móvel)
    └── ardupilot_msgs/         # tipos ROS 2 do AP_DDS (Status, ArmMotors, ModeSwitch...)
```

> O nome `iris_with_depth_cam` ficou histórico: o modelo **não** usa mais um
> sensor `depth` do Gazebo, e sim um par estéreo + uma câmera de pouso.
> O porquê está em **6.3**.

**Layout da arena oficial** (detalhe em `arena_layout.png`):
origem `(0,0,0)` = plataforma de decolagem (ArUco id 0), percurso em **+X**.

| x (m) | o que tem lá |
|---|---|
| 0.0  | plataforma de decolagem (ArUco id 0) — o drone nasce aqui |
| 0.0, y=+1.8 | plataforma de pouso 80×80 cm (ArUco id 1), h = 0.6 m |
| 2.5  | **M1-A** painel de janelas (azul 600×500, vermelha 400×400) |
| 4.0  | **M1-B** barra vermelha — passar por **cima** (h = 1.60) |
| 5.5  | **M1-C** barras azuis — passar por **baixo** (h = 0.80) |
| 7.0  | **M1-D** obstáculo de tubos PVC 100 mm |
| 8.5  | **M3** três caixas do hot spot (396×278×132 mm) |
| 10.0–12.5, y<-1 | **M2** sala escura 2.5 m cubo (janelas azul/vermelha) |
| 11.6–12.4, y≈+1.5 | **M4** turbina: anel de cobre + ArUco 4/5/6 + painel/pá |

---

## 2. Instalação do zero, numa máquina nova

Esta seção é o que o colega precisa pra reproduzir a montagem **exatamente**
como está aqui. Todas as versões abaixo são as que estão rodando nesta
máquina — não são "a mais nova disponível", são as que foram testadas juntas.

### 2.1 Ambiente de referência (versões exatas)

| componente | versão usada aqui | como conferir na sua máquina |
|---|---|---|
| Ubuntu | **22.04.5 LTS** (jammy) | `lsb_release -d` |
| ROS 2 | **Humble Hawksbill** | `echo $ROS_DISTRO` |
| Gazebo **Classic** | **11.10.2** (`libgazebo11` 11.10.2+dfsg-1) | `gazebo --version` |
| Python | 3.10.12 | `python3 --version` |
| OpenJDK | 11.0.32 | `java -version` |
| **ArduPilot (SITL)** | branch `master`, commit **`cbe0c39d5`** (24/08/2026) — `ArduCopter V4.8.0-dev` | ver 2.3 |
| `ardupilot_gazebo` | `khancyr/ardupilot_gazebo`, `master` @ **`a28cab40`** | ver 2.7 |
| **`microxrceddsgen`** | fork **ArduPilot**, tag **`v4.7.2`** @ `4bc7ec2c` | ver 2.4 |
| **`MicroXRCEAgent`** | **eProsima `v2.4.3`** @ `73622810` | ver 2.6 |
| `Micro-XRCE-DDS-Client` | submódulo do ArduPilot @ `97175304` | não se instala à parte |
| `ros-humble-rtabmap-launch` | 0.23.7-1jammy | `apt policy ros-humble-rtabmap-launch` |
| `ros-humble-aruco-opencv` | 2.4.2-1jammy | `apt policy ros-humble-aruco-opencv` |
| `ros-humble-gazebo-ros-pkgs` | 3.9.0-1jammy | `apt policy ros-humble-gazebo-ros-pkgs` |

Dois pontos que costumam confundir:

- **Gazebo Classic 11, não Ignition/`gz-sim`.** O mundo, os modelos e o
  `libArduPilotPlugin.so` são todos do Classic. Se você instalar `gz garden`
  ou `gz harmonic`, nada aqui carrega.
- **Não existe "release" do SITL.** O SITL é o próprio ArduPilot compilado
  com `--board sitl`; a "versão" é o commit do repositório. Por isso o commit
  está fixado na tabela: `git describe` no commit acima dá
  `ArduPilot-4.6.0-beta1-8161-gcbe0c39d5d` (o nome da tag base engana — o
  firmware é o `4.8.0-dev`, como diz o `ArduCopter/version.h`).

### 2.2 Pacotes de sistema

```bash
sudo apt-get update
sudo apt-get install -y \
    gazebo libgazebo-dev \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-rtabmap-launch ros-humble-rtabmap-slam \
    ros-humble-rtabmap-odom ros-humble-rtabmap-sync \
    ros-humble-rtabmap-util ros-humble-rtabmap-viz \
    ros-humble-aruco-opencv \
    ros-humble-rqt-image-view \
    openjdk-11-jdk cmake build-essential git
```

(assumindo o ROS 2 Humble já instalado pelo procedimento padrão do
`docs.ros.org`.) Todos os `rtabmap-*` aqui estão em **0.23.7-1jammy** — o
metapacote `ros-humble-rtabmap-ros` puxa o mesmo conjunto, se preferir.

### 2.3 ArduPilot — o SITL

```bash
cd ~
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout cbe0c39d5d955d5507b40dce432d52fffe7180b8   # commit testado aqui
git submodule update --init --recursive
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
```

Confira que bateu:

```bash
git log -1 --format=%h              # cbe0c39d5
grep THISFIRMWARE ArduCopter/version.h   # ArduCopter V4.8.0-dev
```

> Se quiser usar o `master` do dia em vez do commit fixado, tudo bem — mas
> aí *não* é a mesma montagem, e o `AP_DDS` é justamente a parte que mais
> muda. Quando algo não bater com este tutorial, volte pro commit acima
> antes de investigar.

**Ainda não compile.** O DDS precisa do gerador do passo seguinte.

### 2.4 `microxrceddsgen` — o gerador (build-time)

Sem ele, `./waf configure --enable-DDS` falha com
`Checking for program 'microxrceddsgen' : not found`.

**Use o fork da ArduPilot, não o da eProsima.** O upstream não tem a flag
`-default-container-prealloc-size` que o build do ArduPilot passa, e o build
quebra com `Unknown argument`.

```bash
cd ~
git clone --recurse-submodules https://github.com/ArduPilot/Micro-XRCE-DDS-Gen.git
cd Micro-XRCE-DDS-Gen
git checkout v4.7.2          # tag testada aqui (commit 4bc7ec2c)
git submodule update --init --recursive
./gradlew assemble
chmod +x scripts/microxrceddsgen
```

Coloque no PATH (o bloco completo do `.bashrc` está em **2.8**):

```bash
export PATH="$HOME/Micro-XRCE-DDS-Gen/scripts:$PATH"
which microxrceddsgen        # deve achar
```

> `microxrceddsgen -version` imprime `null` — o fork não preenche esse campo.
> Pra saber que versão você tem, use `git describe --tags` dentro de
> `~/Micro-XRCE-DDS-Gen` (deve dar `v4.7.2`).

### 2.5 Compilar o ArduPilot com DDS

Só depois que o gerador está no PATH:

```bash
cd ~/ardupilot
./waf configure --board sitl --enable-DDS
./waf copter
```

Confirme na saída do `configure`:
```
Enabled DDS                              : yes
Checking for program 'microxrceddsgen'   : /home/<user>/Micro-XRCE-DDS-Gen/scripts/microxrceddsgen
```

> **Atenção:** o `sim_vehicle.py` **reconfigura e recompila sozinho** a cada
> execução. Se você rodar ele uma única vez **sem** `--enable-DDS`, o DDS é
> desligado pela metade e o build quebra no link
> (`undefined reference to AP_DDS_Client::start()`). Use a flag em **todo**
> comando `sim_vehicle.py`/`waf`. Se acontecer, veja o troubleshooting.

O cliente XRCE-DDS que vai embarcado no SITL é o submódulo
`modules/Micro-XRCE-DDS-Client` (aqui: `97175304`) — ele vem junto com o
`--recurse-submodules`, não se clona nem se instala à parte. É a versão
**dele** que precisa casar com a do agente do passo 2.6.

### 2.6 `MicroXRCEAgent` — o agente (runtime)

São **duas ferramentas diferentes**, fáceis de confundir:

| ferramenta | quando é usada | de onde vem |
|---|---|---|
| `microxrceddsgen` | **build**: gera o código DDS ao compilar o ArduPilot | fork da **ArduPilot**, tag `v4.7.2` |
| `MicroXRCEAgent` | **runtime**: ponte entre o SITL e o ROS 2 | **eProsima**, tag `v2.4.3` |

**Não use o pacote do snap** (`micro-xrce-dds-agent`) — está numa versão
desalinhada com o cliente embarcado no ArduPilot e entra num loop de
criar/destruir sessão sem nunca conectar (`AP: DDS: Creation Requests
failed, retrying`). Compile do zero, tag `v2.4.3`:

```bash
cd ~
git clone --recursive https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
git checkout v2.4.3          # commit 73622810
git submodule update --init --recursive
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install
sudo ldconfig
```

Isso instala o binário `MicroXRCEAgent` (**sem hífen**, diferente do snap)
em `/usr/local/bin`. O build baixa e compila o Fast-DDS junto — leva alguns
minutos.

### 2.7 `ardupilot_gazebo` — os modelos do Iris

O modelo `iris_with_depth_cam` deste repo **inclui** o
`model://iris_with_standoffs`, que vem deste repositório:

```bash
cd ~
git clone https://github.com/khancyr/ardupilot_gazebo.git
cd ardupilot_gazebo
git checkout a28cab40f939a42d4845390ed5ace6d36618385c   # master testado aqui
```

Duas ressalvas que valem mais que o clone em si:

1. **O README dele diz "Deprecated"** e aponta pro
   `ArduPilot/ardupilot_gazebo`. Aqui ele é usado **só pelos modelos**
   (`models/iris_with_standoffs`) — por isso a versão exata dele importa
   pouco, e por isso não é preciso compilá-lo.
2. **O `libArduPilotPlugin.so` que roda de verdade é o do pacote do Ubuntu**,
   em `/usr/lib/x86_64-linux-gnu/gazebo-11/plugins/`, que já entra no
   `GAZEBO_PLUGIN_PATH` pelo `/usr/share/gazebo/setup.sh`. O `build/` desse
   clone **não** está no path e não é usado. Se você compilá-lo e colocá-lo
   no path, passa a rodar outro plugin — não faça isso sem motivo.

O plugin conversa com o SITL por UDP em `127.0.0.1:9002/9003` (declarado no
`models/iris_with_depth_cam/model.sdf`); o DDS é outro canal, UDP `2019`.

### 2.8 Variáveis de ambiente (o bloco do `.bashrc`)

Este é o bloco que faz "tudo funcionar sozinho em qualquer terminal" — sem
ele o Gazebo não acha os modelos e o `ros2 launch` não acha o pacote.
Cole no fim do `~/.bashrc` (o `~` já resolve pro seu usuário; só ajuste os
caminhos se você clonou os repos fora do `$HOME`):

```bash
source /opt/ros/humble/setup.bash
source ~/indoor_2026_gazebo/install/setup.bash
source ~/ardupilot/Tools/completion/completion.bash
source /usr/share/gazebo/setup.sh

export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:~/ardupilot_gazebo/models:~/indoor_2026_gazebo/models:${GAZEBO_MODEL_PATH}
export GAZEBO_RESOURCE_PATH=~/ardupilot_gazebo/worlds:~/indoor_2026_gazebo/worlds:${GAZEBO_RESOURCE_PATH}
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:${GAZEBO_PLUGIN_PATH}

export PATH="$HOME/Micro-XRCE-DDS-Gen/scripts:$PATH"

# Todo terminal no mesmo domínio DDS (senão nós de terminais diferentes
# não se enxergam) e no mesmo RMW (o default do Humble, Fast-DDS).
export ROS_DOMAIN_ID=0
unset RMW_IMPLEMENTATION
```

- `GAZEBO_MODEL_PATH` precisa dos **dois** caminhos: `ardupilot_gazebo/models`
  (Iris) e `indoor_2026_gazebo/models` (arena, hall, plataforma).
- `GAZEBO_PLUGIN_PATH` com `/opt/ros/humble/lib` é o que faz o
  `libgazebo_ros_camera.so` das câmeras carregar. O
  `MovingPlatformPlugin` entra pelo env-hook do próprio pacote quando você
  sourceia o `install/setup.bash` — por isso a ordem importa: **primeiro** o
  `source`, depois os `export`.

### 2.9 Build do workspace

```bash
cd ~
git clone <url-deste-repo> indoor_2026_gazebo
cd indoor_2026_gazebo

# tipos ROS 2 do AP_DDS: não vêm no apt, saem de dentro do ArduPilot
cp -r ~/ardupilot/Tools/ros2/ardupilot_msgs src/

colcon build --symlink-install
source install/setup.bash
```

Confira o mínimo antes de seguir pro launch:

```bash
ros2 pkg list | grep -E 'indoor_mission|ardupilot_msgs|imav_gazebo_plugins'
ros2 interface show ardupilot_msgs/srv/ModeSwitch
gazebo --verbose ~/indoor_2026_gazebo/worlds/imav2026_indoor.world  # tem que abrir sem "Unable to find uri"
```

---

## 3. Sequência de launch (missão completa)

> **Em todo terminal, antes de qualquer coisa:**
> ```bash
> cd ~/indoor_2026_gazebo && source scripts/setup_env.sh
> ```
> Ele resolve a raiz do repo sozinho e monta `GAZEBO_MODEL_PATH`,
> `GAZEBO_RESOURCE_PATH`, `GAZEBO_PLUGIN_PATH`, o ROS e o `ROS_DOMAIN_ID`.
> Se o ArduPilot, o `ardupilot_gazebo` ou o `MicroXRCEAgent` não estiverem no
> lugar esperado, ele diz qual falta. Os caminhos são configuráveis por
> `ARDUPILOT_DIR` e `ARDUPILOT_GAZEBO_DIR`.

### Terminal 1 — Gazebo (arena oficial)

```bash
gazebo --verbose ~/indoor_2026_gazebo/worlds/imav2026_indoor.world
```

O drone nasce na plataforma de decolagem, em `(0,0,0)`, olhando para +X.

<details>
<summary>alternativa: arena de treino (portal vermelho/azul)</summary>

```bash
gazebo --verbose ~/indoor_2026_gazebo/worlds/indoor_arena.world
```
Se usar essa, passe `arena:=training` no Terminal 5 (senão o detector
ArUco fica no dicionário errado).
</details>

### Terminal 2 — SITL do ArduPilot (com DDS)

```bash
~/indoor_2026_gazebo/scripts/run_sitl.sh        # ou --bad-tune
```

Equivale a:

```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris -w --console --enable-DDS \
  --add-param-file=$HOME/indoor_2026_gazebo/config/ek3_external_nav.parm
```

- A flag `-w` limpa os parâmetros antes de carregar o arquivo — evita resíduo
  de testes anteriores. Use sempre que estiver depurando algo estranho.
- `--enable-DDS` é **obrigatório em todo comando** `sim_vehicle.py`/`waf`
  daqui pra frente — se faltar uma vez, o build fica inconsistente (veja
  troubleshooting).
- `ek3_external_nav.parm` tem **dois blocos**: um pra teste com GPS (ativo
  por padrão) e outro pra navegação por visão/SLAM (comentado). Pra missão de
  verdade sem GPS, comente o bloco GPS e descomente o bloco de visão.

Espere aparecer `pre-arm good` no console antes de tentar armar.

### Terminal 3 — Agente DDS

```bash
MicroXRCEAgent udp4 -p 2019
```

Confirma que conectou: o terminal deve mostrar `participant created` e ficar
estável (sem repetir criar/destruir sessão). Confira também:
```bash
ros2 topic list | grep /ap/
```

### Terminal 4 — RTAB-Map (SLAM estéreo)

Só necessário se estiver usando o bloco de **visão** no `ek3_external_nav.parm`
(pode pular se estiver testando só com GPS).

Os dois launches já vão configurados pro **par estéreo** da ZED Mini
(`/zed_mini/left|right/...`, `stereo:=true`, `approx_sync:=false`) e com
`use_sim_time:=true` — não chame o `rtabmap.launch.py` direto sem isso, veja
o troubleshooting.

```bash
# na vistoria da arena (constrói o mapa do zero):
ros2 launch indoor_mission rtabmap_mapping.launch.py

# no dia da missão (carrega o mapa já feito e só localiza):
ros2 launch indoor_mission rtabmap_localization.launch.py
```

> **`rtabmap_mapping.launch.py` APAGA o mapa existente.** Ele sobe com
> `--delete_db_on_start`, então `maps/arena.db` volta do zero a cada
> execução — é o certo pra uma vistoria nova, e é perda de trabalho se você
> só queria voar em cima do mapa que já tinha. Pra isso use o
> `rtabmap_localization.launch.py`, que abre o mesmo arquivo em modo
> somente-localização. Se o mapa for valioso, copie antes
> (`cp maps/arena.db maps/arena_$(date +%F).db`).
>
> O `.db` também só fica completo quando o nó **encerra direito**
> (`Ctrl-C` no terminal do launch). Matar o processo, ou olhar o tamanho do
> arquivo com o mapeamento ainda rodando, dá um banco pela metade.

### Terminal 4b — ponte de localização (SLAM → ArduPilot)

```bash
ros2 launch indoor_mission vision_bridge.launch.py
```

**Sem GPS, este é o único caminho pelo qual o EKF3 recebe posição.** Ele lê
`/rtabmap/odom` e publica `odom→base_link` em `/ap/tf`, que o `AP_DDS` do
ArduPilot consome como VisualOdom.

Este terminal precisa subir **antes do arme** e ficar de pé o **voo inteiro**
— inclusive com o piloto no manual, porque o EKF depende dele do mesmo jeito.
Se cair em voo, o EKF perde a posição. Por isso o nó sobe com `respawn`: se
morrer, o launch o levanta em 1 s sem ninguém no teclado.

Confira que está entregando:

```bash
ros2 topic hz /ap/tf        # deve acompanhar a taxa do /rtabmap/odom
```

Se a odometria secar (RTAB-Map perdeu tracking), o nó **para de publicar** de
propósito — repetir pose velha enganaria o EKF — e grita no log:
`sem odometria há Xs — o EKF está SEM fonte de posição`.

> Isto só tem efeito com o ArduPilot em modo visão: `VISO_TYPE 1` e
> `EK3_SRC1_* = 6` (ExternalNav). Com o `ek3_external_nav.parm` no bloco GPS,
> o EKF ignora o `/ap/tf` e esta ponte não serve pra nada.

### Terminal 5 — Missão

```bash
# arena oficial IMAV (ArUco 5x5) — padrão:
ros2 launch indoor_mission mission.launch.py

# arena de treino (ArUco 4x4):
ros2 launch indoor_mission mission.launch.py arena:=training
```

Sobe o detector ArUco (`aruco_tracker_autostart`, já no dicionário certo pra
arena escolhida), a ponte SLAM→ArduPilot (`vision_pose_bridge`, publica
`/ap/tf`) e o nó de missão (`gate_mission`). Ele só começa a mandar comando
de velocidade depois que o drone estiver **armado e em GUIDED** — não
compete com comandos manuais.

> **Estado do nó de missão:** o `gate_mission.py` foi escrito para o portal
> vermelho/azul de treino (achar o marcador → travar o alvo → atravessar).
> Ele **roda** na arena oficial, mas o alvo que ele calcula não corresponde
> a nenhuma das 4 missões da IMAV — a lógica de cada missão oficial ainda
> precisa ser escrita. Veja a seção 6.

---

## 4. Decolando

### Opção A — console do MAVProxy (Terminal 2)

```
mode GUIDED
arm throttle
takeoff 1.5
```

Se o `arm throttle` falhar, o console imprime o motivo (`PreArm: ...` /
`Arm: ...`) — veja a seção de troubleshooting antes de tentar de novo.

### Opção B — direto via serviço ROS 2 (DDS), sem console

```bash
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch "{mode: 4}"
ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors "{arm: True}"
ros2 service call /ap/experimental/takeoff ardupilot_msgs/srv/Takeoff "{alt: 1.5}"
```
(`mode: 4` = GUIDED no ArduCopter)

---

## 5. Como a missão fala com o ArduPilot (referência de tópicos)

| Uso | Tópico/Serviço DDS | Tipo |
|---|---|---|
| Injetar odometria do SLAM (localização, sem GPS) | `/ap/tf` (`frame_id="odom"`, `child_frame_id="base_link"`) | `tf2_msgs/TFMessage` |
| ↑ de onde ela vem: saída do RTAB-Map que o `vision_pose_bridge` lê | `/rtabmap/odom` | `nav_msgs/Odometry` |
| Marcadores vistos pela câmera frontal (não é DDS, é ROS puro) | `/aruco_detections` | `aruco_opencv_msgs/ArucoDetection` |
| Ler pose atual filtrada (fusão do EKF) | `/ap/pose/filtered` | `geometry_msgs/PoseStamped` |
| Ler armado / modo de voo | `/ap/status` | `ardupilot_msgs/msg/Status` |
| Comandar velocidade (frame do mundo ENU) | `/ap/cmd_vel` (`frame_id="map"`) | `geometry_msgs/TwistStamped` |
| Armar/desarmar | `/ap/arm_motors` | `ardupilot_msgs/srv/ArmMotors` |
| Trocar modo de voo | `/ap/mode_switch` | `ardupilot_msgs/srv/ModeSwitch` |
| Decolar | `/ap/experimental/takeoff` | `ardupilot_msgs/srv/Takeoff` |

Importante: **o DDS do ArduPilot não tem setpoint de posição** (diferente do
`/mavros/setpoint_position/local` do MAVROS) — só velocidade via `/ap/cmd_vel`.
Por isso o `gate_mission.py` usa um controlador proporcional simples
(erro de posição × ganho, limitado a uma velocidade máxima) em vez de mandar
a posição alvo direto.

---

## 6. Arena oficial IMAV 2026 — o que está fiel e o que falta

`worlds/imav2026_indoor.world` reproduz a secao 4 do Rulebook V3. A arena
esta repartida em tres modelos, por motivos que valem saber: os obstaculos
ficam em `models/imav2026_arena/` (`<static>`, tudo num link so), a
plataforma de pouso em `models/landing_platform/` (precisa de junta que se
mexe, e por isso **nao** pode morar num modelo estatico — ver 6.1), e o
predio em volta em `models/indoor_hall/` (ver 6.2).

**Fiel ao rulebook** (cotas tiradas direto das figuras):
- arena 14 x 7 m, gaiola de 4 m de altura
- piso vermelho + 3 faixas de textura floral de 0.6 m (a textura foi
  extraida da propria Fig.8 do PDF)
- M1: painel com janela azul 600x500 e vermelha 400x400 a 1.20 m de altura;
  barra vermelha (por cima, 1.20/1.60/1.98 — usa 1.60); barras azuis (por
  baixo, 0.40/0.80/1.20 — usa 0.80); tubos PVC 100 mm em quadro 1 x 2 m
- M2: sala escura 2.5 m cubo com as duas janelas (azul 600x500, verm. 400x400)
- M3: tres caixas 396 x 278 x 132 mm
- M4: painel da turbina 2.5 m, pa de 900 mm com 3 alvos de cobre de 80 mm,
  suporte do anel com ArUco id 4/5/6 e anel de cobre a 0.5 m
- plataformas com ArUco **5x5** id 0 (decolagem, em `imav2026_arena`) e
  id 1 (pouso, 80 x 80 cm, no modelo `landing_platform` — ver 6.1)

**Interpretado** (facil de ajustar no `model.sdf`):
- o espacamento longitudinal entre os obstaculos da M1 saiu da leitura da
  vista superior (Fig.7); as cotas de cada obstaculo em si sao fieis
- posicao exata da sala escura / turbina dentro do quadrante superior

**Ainda NAO modelado:**
- os bebes dentro da sala escura (M2) — precisam de modelos/texturas
- o hot spot termico dentro de uma das caixas (M3) — nao ha sensor termico
  simulado; daria pra marcar a caixa "quente" visualmente

(A plataforma de pouso movel *ja* esta modelada e animada — era o terceiro
item desta lista ate a versao anterior deste tutorial. Ver **6.1**.)

### Marcadores ArUco

O rulebook usa marcadores **5x5** (`DICT_5X5_50`, gerados em
chev.me/arucogen). Já está tudo configurado:

| instância | dicionário | arquivo de config | como sobe |
|---|---|---|---|
| frontal, arena IMAV (oficial) | `5X5_50` | `config/aruco_tracker_imav.yaml` | `mission.launch.py` (padrão) |
| frontal, portal de treino | `4X4_50` | `config/aruco_tracker.yaml` | `mission.launch.py arena:=training` |
| câmera de pouso (pra baixo) | `5X5_50` | `config/aruco_tracker_landing.yaml` | **na mão**, em `/landing` — ver 6.3 |

**Limitação conhecida:** `marker_size` do `aruco_opencv` é um valor único e
global — não dá pra ter tamanhos diferentes na mesma instância. A config da
IMAV está em `0.8 m` (as plataformas, que são o alvo de navegação
principal). Os marcadores do anel da turbina (0.1 m) vão ter a pose
estimada errada nessa config; pra usá-los, suba uma segunda instância do
`aruco_tracker` com `marker_size: 0.1` num namespace próprio — o detector da
câmera de pouso (**6.3**) é exatamente esse padrão, só que com `0.8`.

### O que ainda falta pra rodar as missões oficiais

A arena está pronta, mas a **lógica das 4 missões da IMAV ainda não foi
escrita**. O `gate_mission.py` atual resolve o portal de treino, não as
missões oficiais. O que cada missão vai exigir:

| missão | o que falta implementar | falta no mundo? |
|---|---|---|
| M1 percurso | sequência de waypoints pelas 4 janelas/barras/tubos | — (arena pronta) |
| M2 sala escura | entrar pela janela, contar bebês, exibir número | **sim**: modelos dos bebês |
| M3 hot spot | detectar caixa quente, soltar o cone, piscar LED | **sim**: marcar a caixa quente + mecanismo de solta |
| M4 turbina | pegar o anel, encostar nos discos de cobre | — (plataforma móvel pronta, ver 6.1) |


### 6.1 Plataforma de pouso móvel

Vive em `models/landing_platform/` como modelo próprio — ela **não** pode
morar dentro de `imav2026_arena`, que é `<static>` e por isso não admite
junta que se mexe.

Duas juntas, acionadas pelo `MovingPlatformPlugin`
(`src/imav_gazebo_plugins/`) via PID do `JointController`:

| junta | tipo | movimento |
|---|---|---|
| `slide` | prismática, eixo Y | curso de 1 m a 0,1 m/s (onda triangular) |
| `pitch` | revoluta, eixo X | ±15°, período de 8 s |

O acionamento é por **torque de junta**, não por teleporte de pose — o prato
empurra o drone pelo contato, que é o que torna o pouso de precisão um teste
honesto. Um `<actor>` com waypoints, a alternativa tentadora, não serviria:
atores não têm colisão e o drone atravessaria a plataforma.

Os três modos do rulebook (p.14) saem do `<mode>` do plugin, dentro de
`models/landing_platform/model.sdf`:

```xml
<plugin name="moving_platform" filename="libMovingPlatformPlugin.so">
  <mode>2</mode>   <!-- 0 parada | 1 só transladando | 2 transladando + pitch -->
  <stroke>1.0</stroke>
  <speed>0.1</speed>
  <pitch_amplitude>0.2618</pitch_amplitude>  <!-- rad; 0.1745 = 10° -->
  <pitch_period>8.0</pitch_period>
</plugin>
```

> O rulebook se contradiz na inclinação: a Fig.7 anota `Pitch ±15°` e o texto
> da p.14 lista o modo 3 como `10° pitch`. O padrão aqui segue a Fig.7.

Para conferir que está se mexendo, sem precisar olhar:

```bash
gz model -m landing_platform -i | grep -A2 'landing_platform::slide'
```



### 6.2 Hall em volta da arena e a sala escura

`models/indoor_hall/` fecha a arena num volume de 24 × 15 × 5,5 m. Não é
enfeite: sem GPS a pose vem do SLAM visual, e voando só dentro da gaiola boa
parte do campo de visão da ZED Mini aponta pro vazio.

As texturas saem de `scripts/make_hall_textures.py` e são **uma imagem única
por parede, sem tiling**. Isso é deliberado — as texturas prontas do Gazebo
(`bricks.png`, `paintedWall.jpg`) são todas tileáveis, e parede repetida é o
pior caso pro RTAB-Map: todo trecho parece igual e o loop closure fecha no
lugar errado. Cada parede tem paleta própria pela mesma razão, pra também
desambiguar a orientação. Pra regerar:

```bash
python3 scripts/make_hall_textures.py
```

**Por que a sala escura precisou de forro.** O `<ambient>` da cena em Ogre é
global e não é ocluído por geometria: mesmo fechada, a sala recebia os
`0.55` do mundo pelas faces internas de OSB e ficava clara. Como o termo
ambiente é `ambiente_da_cena × ambiente_do_material`, as faces internas
ganharam um forro `IMAV/DarkInterior` (`ambient 0.02`), o que dá ~`0.011` —
medido em 8/255 dentro da sala — sem precisar escurecer o resto da arena. As
faces externas continuam OSB. A faixa das janelas ficou sem forro, que é por
onde a luz deve entrar.

Com o teto fechado a luz direcional não entra mais, então a iluminação útil
vem de quatro pontuais no teto, declaradas no próprio world.



### 6.3 Câmeras do drone

Três streams, de dois sensores distintos:

| feed | tópico | uso |
|---|---|---|
| ZED Mini esquerda | `/zed_mini/left/image_raw` | SLAM estéreo + ArUco frontal |
| ZED Mini direita | `/zed_mini/right/image_raw` | SLAM estéreo |
| câmera de pouso | `/down_cam/image_raw` | precision landing (olha pra baixo) |

Para ver qualquer uma:

```bash
ros2 run rqt_image_view rqt_image_view /down_cam/image_raw
```

**Por que estéreo e não `type="depth"`.** Um sensor `depth` do Gazebo tira a
profundidade do z-buffer: exata até o plano de corte e indiferente à textura
da cena. Isso é otimista demais frente à ZED Mini real. Com um par estéreo
quem calcula a profundidade é o RTAB-Map, por disparidade, e os defeitos
reais aparecem — erro que cresce com a distância, buraco em superfície sem
textura, oclusão vista por só uma das lentes.

**Duas armadilhas que custaram caro aqui**, para quem for mexer:

1. *Dois `<sensor>` separados, não um `type="multicamera"`.* O multicamera é
   mais elegante, mas só aceita um plugin, e este `gazebo_ros` aplica o
   `<hack_baseline>` às **duas** câmeras. O `P` da esquerda saía com
   `Tx = -fx·b` em vez de 0, e como o RTAB-Map tira a baseline da *diferença*
   entre os lados, dava `(-20.16) - (-20.16) = 0` e o `stereo_odometry`
   morria em `The stereo baseline (0.000000) should be positive`.

2. *O `<pose>` de um link é relativo ao frame do MODELO, não ao `base_link`.*
   O `iris_with_standoffs` incluído já vem com `<pose>0 0 0.194923</pose>`,
   então um link de câmera escrito com `z = 0.02` acaba a 2 cm do **chão**.
   Era onde a ZED Mini estava. Todo z das câmeras soma esse offset.

O detector ArUco do pouso sobe em namespace próprio, apontando pra câmera de
baixo:

```bash
ros2 run aruco_opencv aruco_tracker_autostart --ros-args \
  -r __ns:=/landing \
  --params-file $(ros2 pkg prefix indoor_mission)/share/indoor_mission/config/aruco_tracker_landing.yaml
```


---

## 7. Troubleshooting (problemas reais que já enfrentamos)

**`Package 'indoor_mission' not found`**
Esqueceu de sourcear o workspace nesse terminal. Já devia estar automático
via `.bashrc`; se não estiver, rode `source ~/indoor_2026_gazebo/install/setup.bash`.

**Nó roda num terminal mas some no `ros2 node list` de outro**
`ROS_DOMAIN_ID` ou `RMW_IMPLEMENTATION` diferentes entre terminais. O
`.bashrc` já fixa `ROS_DOMAIN_ID=0` em todo terminal novo — feche e reabra
os terminais se isso acontecer.

**`aruco_tracker` roda mas `/aruco_detections` nunca tem publisher / marcador nunca é detectado**
`aruco_tracker` é um *lifecycle node* do ROS 2 — se subir com o executável
`aruco_tracker` puro, ele fica parado em `unconfigured` e nunca processa
imagem. O `mission.launch.py` já usa `aruco_tracker_autostart` (se
auto-ativa). Confirme com `ros2 node info /aruco_tracker` que ele tem
`get_state`/`change_state` (é lifecycle) e cheque se `/aruco_detections` tem
publisher: `ros2 topic info /aruco_detections`.

**`rtabmap: Did not receive data since 5 seconds`**
Quase sempre é **relógio**, não tópico: os stamps das imagens vêm do relógio
da *simulação* e, sem `use_sim_time`, os nós do RTAB-Map rodam no relógio de
parede e descartam todo frame como velho demais. Os dois launches já sobem
com `'use_sim_time': 'true'` — se você chamar o `rtabmap.launch.py` na mão,
passe também.

Se não for isso, confira os tópicos (`ros2 topic list | grep -E 'zed_mini|down_cam'`).
Os nomes atuais, com o par estéreo, são:

| feed | tópico |
|---|---|
| esquerda | `/zed_mini/left/image_raw` + `/zed_mini/left/camera_info` |
| direita | `/zed_mini/right/image_raw` + `/zed_mini/right/camera_info` |
| câmera de pouso | `/down_cam/image_raw` + `/down_cam/camera_info` |

(saem do `<ros><namespace>` + `<camera_name>` de cada `<sensor>` no
`model.sdf` — a forma com `<argument>remap</argument>`, que aparece em
tutorial antigo, **não funciona** nesta versão do `gazebo_ros`.)

**`stereo_odometry`: `The stereo baseline (0.000000) should be positive`**
O `P` da câmera esquerda saiu com `Tx = -fx·b` em vez de `0`. É o sintoma de
ter juntado os dois olhos num único `<sensor type="multicamera">`: esse
`gazebo_ros` aplica o `<hack_baseline>` às **duas** câmeras, e o RTAB-Map,
que tira a baseline da diferença entre os lados, acha `0`. A solução é a que
está no `model.sdf`: **dois `<sensor>` separados**, com `<hack_baseline>` só
no direito — detalhe em **6.3**.

**`rtabmap_viz` crasha (`InvalidParameterTypeException` / `wait_for_transform`)**
Bug conhecido do `rtabmap_launch` nessa combinação de versões. Os launches
já rodam com `rtabmap_viz:=false` por padrão — não afeta a missão.

**`PreArm: AHRS: EK3 sources require VisualOdom`**
`VISO_TYPE` precisa estar em `1` (MAVLink) pro backend de VisualOdom existir
— mesmo usando DDS, é esse backend interno que recebe os dados (via `/ap/tf`
ou via MAVLink, tanto faz). Muda no console (`param set VISO_TYPE 1`) e dá
`reboot` — mudança de `_TYPE` só aplica depois de reiniciar.

**`PreArm: VisOdom: not healthy`**
Confirme que `vision_pose_bridge` está rodando (`ros2 node list`) e que
`/ap/tf` está publicando (`ros2 topic hz /ap/tf`). Sem RTAB-Map rodando, não
tem dado nenhum pra alimentar isso.

**`PreArm: VisOdom: not healthy` mesmo com GPS configurado como fonte**
Se `VISO_TYPE` for diferente de `0`, o ArduPilot exige VisOdom saudável pra
armar **em qualquer modo**, mesmo que a fonte ativa (`EK3_SRC1_POSXY`) seja
GPS. Pra testar só com GPS, desliga o VisOdom: `param set VISO_TYPE 0`.

**`param set GPS_TYPE ...` → `Unable to find parameter`**
Nas versões recentes do ArduPilot (4.8.0-dev+) o parâmetro foi renomeado
pra `GPS1_TYPE` (suporte a múltiplos GPS). Use esse nome.

**`Arm: Throttle too high`**
O canal de throttle (RC3) precisa estar no mínimo (~1000) no momento de
armar. Se você mexeu com `rc 3 <valor>` antes, roda `rc 3 1000` (espera 1-2s
pra propagar) antes do `arm throttle`. Depois de testar, libera o override
com `rc all 0`.

**Arma, aceita `takeoff`, mas desarma sozinho ~10s depois sem subir**
Timeout de segurança do ArduPilot (armado no chão sem decolar de verdade).
Geralmente indica que o controlador de posição não está conseguindo comandar
subida — confira se não tem um override de RC grudado (`rc all 0`) e se a
fonte de posição (`EK3_SRC1_POSXY`) está realmente saudável no momento do
arm (`param show` dos parâmetros relevantes).

**Estado bagunçado depois de muitos `param set` manuais**
Reinicie o SITL do zero com `-w` (wipe) carregando só o `ek3_external_nav.parm`
— elimina qualquer resíduo de mudanças ao vivo anteriores.

**Build do SITL falha linkando: `undefined reference to AP_DDS_Client::start()`**
Inconsistência de build incremental — o `sim_vehicle.py` reconfigura sozinho
toda vez que roda, e se ele for chamado **sem** `--enable-DDS` em algum
momento, desliga o DDS de novo só pela metade. Sempre inclua a flag em
**todo** comando `sim_vehicle.py`/`waf`. Se acontecer, limpe e recompile do
zero:
```bash
cd ~/ardupilot
rm -rf build/sitl
./waf configure --board sitl --enable-DDS
./waf copter
```

**Build falha com `'mavlink_param_set_t' does not name a type`**
Cache de geração de headers do MAVLink ficou inconsistente (`./waf clean`
sozinho não resolve, nem apagar só a pasta `generated/` do DDS). Solução que
funcionou: apagar `build/sitl` inteiro e reconfigurar/recompilar do zero
(mesmos comandos do item acima).

**DDS: `AP: DDS: Creation Requests failed, retrying` em loop, agente mostra
`create_client` → `establish_session` → `delete_client` se repetindo**
Incompatibilidade de versão entre o cliente DDS embarcado no ArduPilot e o
agente. O agente do **snap** fica desalinhado — use o binário compilado do
zero na tag `v2.4.3` — ver **seção 2.6**.

**`microxrceddsgen`: `Unknown argument -default-container-prealloc-size`**
Você clonou o `Micro-XRCE-DDS-Gen` da eProsima (oficial) em vez do fork da
**ArduPilot**, que tem essa flag customizada. Use
`https://github.com/ArduPilot/Micro-XRCE-DDS-Gen` (tag `v4.7.2`) — ver **seção 2.4**.

**`Unknown package 'ardupilot_msgs'` ao usar `ros2 interface show` / no `gate_mission.py`**
Esse pacote ROS 2 (tipos `Status`, `ArmMotors`, `ModeSwitch`...) não vem
pronto — precisa copiar de dentro do ArduPilot e buildar:
```bash
cp -r ~/ardupilot/Tools/ros2/ardupilot_msgs ~/indoor_2026_gazebo/src/
cd ~/indoor_2026_gazebo && colcon build --symlink-install --packages-select ardupilot_msgs
# o plugin da plataforma móvel também precisa estar compilado:
colcon build --packages-select imav_gazebo_plugins
```
(já foi feito nessa máquina, só precisa refazer numa instalação nova.)

---

## 8. Monitorando pelo lado do ROS (sem depender do console do MAVProxy)

Útil pra depurar sem precisar copiar texto do console:

```bash
# armado / modo atual / failsafes
ros2 topic echo /ap/status

# pose filtrada (o que o EKF acha que é a posição atual)
ros2 topic echo /ap/pose/filtered

# a odometria do SLAM está mesmo chegando no ArduPilot?
ros2 topic hz /ap/tf

# comando de velocidade que a missão está mandando
ros2 topic echo /ap/cmd_vel
```
