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
não precisa dar `source` manual em nada.

---

## 1. Visão geral da pasta

```
indoor_2026_gazebo/
├── arena_layout.png            # planta baixa da arena IMAV com todas as cotas
├── config/
│   ├── ek3_external_nav.parm   # config do EKF3 (GPS de teste OU visão real)
│   └── bad_tune.parm           # perfil de drone mal calibrado (opcional)
├── models/
│   ├── imav2026_arena/         # ARENA OFICIAL: obstáculos M1-M4 + plataformas
│   ├── aruco_gate/             # portal de treino (vermelho maior / azul menor)
│   └── iris_with_depth_cam/    # drone iris + câmera de profundidade (ZED Mini simulada)
├── worlds/
│   ├── imav2026_indoor.world   # ARENA OFICIAL IMAV 2026 (14x7x4 m, rulebook V3)
│   └── indoor_arena.world      # arena de treino simples (portal vermelho/azul)
├── maps/                       # bancos de dados do RTAB-Map (gerados na vistoria)
└── src/
    ├── indoor_mission/         # pacote ROS 2 com o nó de missão (DDS puro)
    └── ardupilot_msgs/         # tipos ROS 2 do AP_DDS (Status, ArmMotors, ModeSwitch...)
```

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

## 2. Instalação do stack DDS (uma vez só)

São **duas ferramentas diferentes**, fáceis de confundir — e ambas precisaram
ser compiladas do zero porque as versões prontas (apt/snap) estão
desalinhadas com o ArduPilot:

| ferramenta | quando é usada | de onde vem |
|---|---|---|
| `microxrceddsgen` | **build**: gera o código DDS ao compilar o ArduPilot | fork da **ArduPilot** |
| `MicroXRCEAgent` | **runtime**: ponte entre o SITL e o ROS 2 | eProsima, tag **v2.4.3** |

### 2.1 `microxrceddsgen` — gerador (build-time)

Sem ele, `./waf configure --enable-DDS` falha com
`Checking for program 'microxrceddsgen' : not found`.

**Use o fork da ArduPilot, não o da eProsima.** O upstream não tem a flag
`-default-container-prealloc-size` que o build do ArduPilot passa, e o build
quebra com `Unknown argument`.

```bash
sudo apt-get install -y openjdk-11-jdk    # o gerador é Java

cd ~
git clone --recurse-submodules https://github.com/ArduPilot/Micro-XRCE-DDS-Gen.git
cd Micro-XRCE-DDS-Gen
./gradlew assemble
chmod +x scripts/microxrceddsgen
```

Coloque no PATH (já está no `.bashrc` desta máquina):

```bash
echo 'export PATH="$HOME/Micro-XRCE-DDS-Gen/scripts:$PATH"' >> ~/.bashrc
source ~/.bashrc
which microxrceddsgen        # deve achar
```

### 2.2 Recompilar o ArduPilot com DDS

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

### 2.3 `MicroXRCEAgent` — agente (runtime)

**Não use o pacote do snap** (`micro-xrce-dds-agent`) — está numa versão
desalinhada com o cliente embarcado no ArduPilot e entra num loop de
criar/destruir sessão sem nunca conectar (`AP: DDS: Creation Requests
failed, retrying`). Compile do zero, tag `v2.4.3`:

```bash
cd ~
git clone --recursive https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
git checkout v2.4.3
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install
sudo ldconfig
```

Isso instala o binário `MicroXRCEAgent` (**sem hífen**, diferente do snap)
em `/usr/local/bin`. O build baixa e compila o Fast-DDS junto — leva alguns
minutos.

---

## 3. Sequência de launch (missão completa)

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

### Terminal 4 — RTAB-Map (SLAM)

Só necessário se estiver usando o bloco de **visão** no `ek3_external_nav.parm`
(pode pular se estiver testando só com GPS).

```bash
# na vistoria da arena (constrói o mapa do zero):
ros2 launch indoor_mission rtabmap_mapping.launch.py

# no dia da missão (carrega o mapa já feito e só localiza):
ros2 launch indoor_mission rtabmap_localization.launch.py
```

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

`worlds/imav2026_indoor.world` + `models/imav2026_arena/` reproduzem a
secao 4 do Rulebook V3.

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
- plataformas com ArUco **5x5** id 0 (decolagem) e id 1 (pouso, 80 x 80 cm)

**Interpretado** (facil de ajustar no `model.sdf`):
- o espacamento longitudinal entre os obstaculos da M1 saiu da leitura da
  vista superior (Fig.7); as cotas de cada obstaculo em si sao fieis
- posicao exata da sala escura / turbina dentro do quadrante superior

**Ainda NAO modelado:**
- os bebes dentro da sala escura (M2) — precisam de modelos/texturas
- a plataforma de pouso movel (transla 1 m a 0.1 m/s e inclina ±15°) —
  esta fixa; precisaria de um plugin de junta pra animar
- o hot spot termico dentro de uma das caixas (M3) — nao ha sensor termico
  simulado; daria pra marcar a caixa "quente" visualmente

### Marcadores ArUco

O rulebook usa marcadores **5x5** (`DICT_5X5_50`, gerados em
chev.me/arucogen). Já está tudo configurado:

| arena | dicionário | arquivo de config | como usar |
|---|---|---|---|
| IMAV 2026 (oficial) | `5X5_50` | `config/aruco_tracker_imav.yaml` | padrão |
| portal de treino | `4X4_50` | `config/aruco_tracker.yaml` | `arena:=training` |

**Limitação conhecida:** `marker_size` do `aruco_opencv` é um valor único e
global — não dá pra ter tamanhos diferentes na mesma instância. A config da
IMAV está em `0.8 m` (as plataformas, que são o alvo de navegação
principal). Os marcadores do anel da turbina (0.1 m) vão ter a pose
estimada errada nessa config; pra usá-los, suba uma segunda instância do
`aruco_tracker` com `marker_size: 0.1` num namespace próprio.

### O que ainda falta pra rodar as missões oficiais

A arena está pronta, mas a **lógica das 4 missões da IMAV ainda não foi
escrita**. O `gate_mission.py` atual resolve o portal de treino, não as
missões oficiais. O que cada missão vai exigir:

| missão | o que falta implementar | falta no mundo? |
|---|---|---|
| M1 percurso | sequência de waypoints pelas 4 janelas/barras/tubos | — (arena pronta) |
| M2 sala escura | entrar pela janela, contar bebês, exibir número | **sim**: modelos dos bebês |
| M3 hot spot | detectar caixa quente, soltar o cone, piscar LED | **sim**: marcar a caixa quente + mecanismo de solta |
| M4 turbina | pegar o anel, encostar nos discos de cobre | **sim**: plataforma de pouso móvel (transla 1 m a 0.1 m/s, inclina ±15°) |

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

**`rtabmap: Did not receive data`**
Confira se os tópicos da câmera realmente batem com o que o Gazebo publica
(`ros2 topic list | grep zed_mini`). Os remaps `<argument>` do plugin da
câmera no `model.sdf` **não funcionam** nessa versão do `gazebo_ros` — os
tópicos reais são `/zed_mini/zed_mini/image_raw` (sem `rgb/`) e
`/zed_mini/zed_mini/camera_info` (sem `rgb/`), não os nomes "bonitos".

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
zero na tag `v2.4.3` — ver **seção 2.3**.

**`microxrceddsgen`: `Unknown argument -default-container-prealloc-size`**
Você clonou o `Micro-XRCE-DDS-Gen` da eProsima (oficial) em vez do fork da
**ArduPilot**, que tem essa flag customizada. Use
`https://github.com/ArduPilot/Micro-XRCE-DDS-Gen` (branch `master`) — ver **seção 2.1**.

**`Unknown package 'ardupilot_msgs'` ao usar `ros2 interface show` / no `gate_mission.py`**
Esse pacote ROS 2 (tipos `Status`, `ArmMotors`, `ModeSwitch`...) não vem
pronto — precisa copiar de dentro do ArduPilot e buildar:
```bash
cp -r ~/ardupilot/Tools/ros2/ardupilot_msgs ~/indoor_2026_gazebo/src/
cd ~/indoor_2026_gazebo && colcon build --symlink-install --packages-select ardupilot_msgs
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
