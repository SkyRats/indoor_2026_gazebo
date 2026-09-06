# Histórico de sessão — 03, 04 e 05 set 2026

Handoff para quem continuar. Registra **o que foi feito, por quê, o que foi
medido e o que ainda não foi validado**. A ênfase está nas causas-raiz: vários
problemas desta sessão eram falhas silenciosas cujo sintoma apontava para o
lugar errado.

Estado do repo ao fim da sessão: parte do trabalho já está commitada
(`5a97125`, `7e43e38`, `7de5969`); **nada da sessão de 05/set foi commitado** —
está tudo no working tree.

> **Leia a §0 antes de qualquer coisa.** Ela contém a medição que responde a
> pergunta central do projeto, e ela invalida a suposição sobre a qual várias
> decisões anteriores foram tomadas.

---

## 0. O achado principal (05/set): a odometria visual não sustenta voo

Isto foi **medido**, não inferido. `/rtabmap/odom` comparado contra a verdade do
Gazebo (`/model_states`), com o drone decolando em GUIDED para 1,2 m:

| t (s) | verdade (x, y, z) | odometria | erro |
|---|---|---|---|
| 0 – 17 | parado | parado | **0,00 m** por 17 s |
| 17,6 | (0,01, 0,00, **0,19**) | (0,00, −0,01, 0,03) | 0,16 m |
| 18,6 | (0,03, 0,03, **1,23**) | (0,00, **−0,63**, **0,07**) | **1,33 m** |
| 19,6 | (0,04, 0,46, **2,01**) | (−0,28, −1,41, 0,05) | 2,73 m |
| 20,7 | (0,37, 2,54, **3,33**) | (−2,08, −2,63, 0,30) | 6,47 m |
| 21,7 | (2,40, 6,36, **4,51**) | (−5,83, −3,91, 2,21) | **13,36 m** |
| 22,7 | (5,82, 7,35, 4,86) | perdida, `cov = 1,00e+04` | — |
| 23,7 | (7,79, 7,37, **0,12**) | perdida | ← caiu |

**A odometria é excelente parada e cega em movimento.** Zero de erro por 17 s no
chão; 1,33 m de erro no primeiro segundo de subida.

O modo de falha é específico: **ela não observa deslocamento vertical**. Ficou
entre 0,05 e 0,30 m enquanto o drone subia a 4,5 m — subestimou 17× — e o pouco
que estimou virou movimento lateral inventado (−0,63 m para o lado enquanto
subia 1,23 m).

### Por que isso derrubou o drone

O `.parm` estava com `EK3_SRC1_POSZ 6` (visão). O EKF acreditou que o drone
estava a 7 cm quando estava a 1,23 m, e continuou mandando subir. O drone foi de
1,2 m para 4,9 m, derivou 10 m na horizontal, perdeu o rastreio de vez e caiu.
**Erro de projeto de quem escreveu o `.parm`: entregou a altitude a um sinal que
nunca havia sido medido em movimento.**

### Causa provável (hipótese, não medida)

É geométrico. Decolando, o par estéreo olha para a parede do hall a 5–7 m. Com
baseline de 63 mm, isso dá 2–4 px de disparidade, e translação a essa distância
quase não gera paralaxe — translação fica indistinguível de rotação. É
consistente com o sinal observado (lateral inventado durante subida pura).

**Não confunda isto com "perdeu tracking".** São dois modos distintos, ambos já
vistos:
1. **perdido** — `cov = 1e4`, odometria congelada em (0,0,0). A ponte já rejeita
   (§3);
2. **divergido e confiante** — odometria errada com covariância baixa. **Não há
   defesa para este.** Foi visto em (−6,9, −3,6, +5,36) com `cov 8,3e−06`
   enquanto a verdade era (+11,5, +7,4, +0,11).

### O que foi feito a respeito

Tirar o Z da visão e pôr num telêmetro apontado para baixo — que é o que drone
indoor real usa, e resolve o efeito solo do baro:

```
EK3_SRC1_POSZ  2      # RangeFinder (era 6 = visão)
EK3_SRC1_VELZ  0      # sem fonte dedicada; o EKF integra o acelerômetro
RNGFND1_TYPE   100    # backend SITL
RNGFND1_ORIENT 25     # ROTATION_PITCH_270 = para baixo
WPNAV_SPEED_UP 50     # subida a 50 cm/s em vez de 250
```

`RNGFND1_TYPE` exige **reboot do SITL** para valer.

### O que continua SEM PROVA — a próxima pergunta

**`EK3_SRC1_POSXY 6` (XY pela visão) nunca foi validado em movimento.** A queda
foi puxada pelo Z; os números horizontais depois de t=20 s são consequência da
subida descontrolada, não medição limpa.

Sequência recomendada, **um passo por vez**, medindo com
`scratchpad/mede_odom.py` em paralelo:

1. decolar e **pairar** a 1,2 m → o XY segura?
2. **translação lenta** de 2 m para a frente → segura em movimento?
3. só então a travessia do vão azul

Fechar a malha antes de medir causou **três batidas** nesta sessão. É o erro
recorrente do projeto.

---

## 1. Como subir o stack

A **ordem importa**: cada passo depende do anterior estar de pé.

```bash
# em TODO terminal, antes de tudo
cd ~/indoor_2026_gazebo && source scripts/setup_env.sh

# 1  Gazebo — TEM que ser pelo script (ver §4.1)
scripts/run_gazebo.sh

# 2  agente DDS (porta 2019; é o default do AP_DDS_Client.cpp)
MicroXRCEAgent udp4 -p 2019

# 3  RTAB-Map — produz /rtabmap/odom
ros2 launch indoor_mission rtabmap_localization.launch.py   # contra o mapa da vistoria
#   ou, para construir mapa novo:
ros2 launch indoor_mission rtabmap_mapping.launch.py

# 4  ponte /rtabmap/odom -> /ap/tf
ros2 launch indoor_mission vision_bridge.launch.py

# 5  SITL
scripts/run_sitl.sh

# 6  origem do EKF — SEM ISTO NÃO ARMA (ver abaixo)
python3 scripts/set_ekf_origin.py

# 7  detector do vão azul
ros2 run indoor_mission blue_gate_detector --ros-args -p use_sim_time:=true

# 8  decolar em GUIDED e SÓ ENTÃO
ros2 run indoor_mission blue_gate_traverse --ros-args -p use_sim_time:=true
```

O passo 8 depende do 7 e de estar acima de 0.80 m: o nó de travessia só engata
nessa altura.

### O passo 6 é obrigatório e não é óbvio

Sem GPS o EKF3 **não tem origem global**. A odometria visual dá posição
*relativa*, então ela sozinha não resolve: o ArduPilot fica preso em
`AHRS: waiting for home` e recusa armar com `PreArm: Need Position Estimate`,
por melhor que a visão esteja. `SET_GPS_GLOBAL_ORIGIN` fixa um lat/lon
arbitrário (o script usa a origem padrão do SITL) só para as conversões de
coordenada terem referência.

O script **lê a origem de volta** para confirmar. Sem essa leitura não dá para
distinguir "aceitou" de "ignorou calado" — e o ArduPilot ignora silenciosamente
se o EKF ainda não inicializou. Rode-o só depois que `/ap/tf` estiver
publicando.

### Como falar MAVLink com o SITL

Use **`tcp:127.0.0.1:5762`**, não UDP.

O `sim_vehicle.py` sobe o MAVProxy com um único `--out 127.0.0.1:14550`, e esse
normalmente já está tomado pelo QGroundControl. **O 14551 não existe** — um
`udpin` ali fica bloqueado para sempre esperando um heartbeat que nunca vem
(foi exatamente o que aconteceu com a primeira versão do `set_ekf_origin.py`).
O SITL escuta em `tcp` 5760 (MAVProxy), **5762 e 5763**, e as duas últimas ficam
livres justamente para clientes extras.

---

## 2. O que foi construído

### 2.1 Arena (commitado em `5a97125`)

- **Textura das faixas florais.** Estava esticada como raia: o `.material` usava
  `scale 0.25 0.25`, que dá 4 repetições em cada eixo de um box de 9.5 × 0.6 m
  (2.4 m por tile no comprimento contra 15 cm na largura). Corrigido para
  `scale 1.0 0.0625` = 1 repetição na largura, 16 no comprimento. O eixo V é o
  comprimento — determinado empiricamente, não por dedução.
- **`flower_wallpaper.png` refeito** (449×326 → 223×223): tinha o rótulo "B" do
  rulebook embutido no canto e não era *seamless* (descontinuidade de borda 58.8
  e 74.1 contra 10.3 entre colunas realmente vizinhas). Agora 14.3 / 10.6.
- **Espelhamento da metade final da arena.** A sala escura e a turbina estavam
  trocadas de lado. Confirmado medindo a Fig.7 do rulebook em pixel: a sala OSB
  2500×2500 está centrada em **Y = +2238 mm**, e o repo a tinha em Y negativo.
  47 poses espelhadas (sala, turbina, discos de cobre, poste do anel, ArUcos
  4/5/6). Onde havia rotação em torno de X (pá a 45°, escora) o roll também foi
  invertido. Resultado: sala em +2250 contra os +2238 medidos — 12 mm.
  - **Pendência:** a turbina ficou em Y = −1.5 m, mas a figura mede **−1883 mm**,
    e a largura do painel na figura é 1244 mm contra 1.7 m no modelo.
- **Sala escura de fato escura.** O `<ambient>` da cena em Ogre é global e não é
  ocluído por geometria: fechada, a sala recebia os 0.55 do mundo pelas faces
  internas de OSB. Como o termo ambiente é `ambiente_da_cena × ambiente_do_material`,
  as faces internas ganharam forro `IMAV/DarkInterior` (`ambient 0.02`). Medido
  de dentro: **8/255, uniforme**. A faixa das janelas ficou sem forro de propósito.

### 2.2 Hall (commitado em `5a97125`)

`models/indoor_hall/` — volume fechado de 24 × 15 × 5.5 m em volta da arena,
~5 m de folga da gaiola.

Decisão de projeto: as texturas do Gazebo (`bricks.png`, `paintedWall.jpg`) são
todas **tileáveis**, e parede tilada é o pior caso para SLAM visual — todo trecho
parece igual e o RTAB-Map fecha loop no lugar errado. Por isso
`scripts/make_hall_textures.py` gera **uma imagem única por parede**, sem
repetição, paleta própria por parede (desambigua orientação) e grão fino em toda
superfície (alimenta o detector de features longe dos objetos). JPEG q92: 1.7 MB
contra 5.1 MB em PNG.

O teto fechado bloqueia a luz direcional, então o mundo ganhou 4 luminárias
pontuais. O `hall_floor` do mundo perdeu o `<visual>` (quem desenha o piso é o
`indoor_hall`), para não haver z-fighting.

### 2.3 Plataforma de pouso móvel (commitado em `5a97125`)

`models/landing_platform/` + `src/imav_gazebo_plugins/` (pacote ament_cmake novo).

Teve que sair de dentro de `imav2026_arena`, que é `<static>` — modelo estático
não admite junta que se mexe. Duas juntas acionadas por
`JointController::SetPositionTarget` com PID:

| junta | tipo | movimento |
|---|---|---|
| `slide` | prismática, eixo Y | curso 1 m a 0.1 m/s, onda triangular |
| `pitch` | revoluta, eixo X | ±15°, período 8 s |

Acionamento por **torque**, não teleporte de pose: o prato empurra o drone pelo
contato. Um `<actor>` com waypoints não serviria — atores não têm colisão e o
drone atravessaria.

Medido: curso **0.987 m** (alvo 1.000; os 13 mm são atraso de PID nos vértices da
onda) e pitch **−15.00 / +14.99°**.

> Divergência do rulebook: Fig.7 anota `Pitch ±15°`, texto da p.14 diz `10° pitch`.
> O padrão segue a Fig.7; `<pitch_amplitude>0.1745</pitch_amplitude>` troca para 10°.

### 2.4 Câmeras: estéreo de verdade + câmera de pouso

`models/iris_with_depth_cam/model.sdf`. O `<sensor type="depth">` virou **par
estéreo** (baseline 63 mm) mais uma câmera mono olhando para baixo.

Tópicos: `/zed_mini/{left,right}/{image_raw,camera_info}` e `/down_cam/image_raw`.

**Duas armadilhas que custaram caro** (registradas em comentário no modelo):

1. **Dois `<sensor>` separados, não um `type="multicamera"`.** O multicamera é
   mais elegante mas só aceita um plugin, e este `gazebo_ros` aplica o
   `<hack_baseline>` às **duas** câmeras. O `P` da esquerda saía com `Tx = -fx·b`
   em vez de 0, e como o RTAB-Map tira a baseline da *diferença* entre os lados,
   dava `(-20.16) - (-20.16) = 0` e o `stereo_odometry` morria em
   `The stereo baseline (0.000000) should be positive`. Com dois sensores, só a
   direita leva `hack_baseline`. Verificado: `left Tx=0`, `right Tx=-20.1599`
   → baseline 0.0630 m.
2. **O `<pose>` de um link é relativo ao frame do MODELO, não ao `base_link`.**
   O `iris_with_standoffs` incluído vem com `<pose>0 0 0.194923</pose>`, então
   um link de câmera escrito com `z = 0.02` acaba **a 2 cm do chão**. Era onde a
   ZED Mini estava, e é o que cortava a metade inferior da imagem em cor de fundo.

Sincronismo medido: os quatro tópicos (2 imagens + 2 camera_info) casam com
sincronizador **exato**, 0 ns de diferença — daí `approx_sync: false` nas launches.

Odometria estéreo saudável: **816–822 inliers** por frame, `/rtabmap/odom` a 21 Hz.

### 2.5 Drone de 30 cm — `models/imav_iris_small/`

**Por quê:** o `iris_with_standoffs` tem rotores em y = ±0.22 com hélice de raio
0.10 → **0.64 m de largura com colisão real**. A abertura azul tem **0.60 m**.
O Iris não passa, sobra −2 cm por lado.

**Estratégia que funcionou** (depois que a primeira falhou — ver §4.4): copiar o
Iris e escalar **só a geometria**, mantendo massa, damping, multiplier e LiftDrag
intactos, porque é essa cadeia que faz ele voar. Fator 0.4688 = 0.30 / 0.64.

| | Iris | agora |
|---|---|---|
| rotores | (±0.13, ±0.22) | (±0.061, ±0.103) |
| hélice (colisão) | r 0.10 | r 0.047 |
| colisão do corpo | 0.47 × 0.47 × 0.23 | 0.220 × 0.220 × 0.108 |
| malha do corpo | escala 1 | escala 0.469 |
| inércia | 0.008 / 0.015 / 0.017 | 0.0038 / 0.0070 / 0.0080 |
| standoffs | 4 barras | removidas |

A **inércia escala pelo mesmo fator do braço**, e isso não é detalhe: encurtar o
braço pela metade corta o torque de rolagem pela metade; com a inércia do Iris
intacta os PIDs padrão divergem (`Crash: Disarming: AngErr=118>30` na subida).
Escalando os dois juntos, a dinâmica rotacional fica idêntica à do Iris.

Envelope: corpo 0.22 m, hélices 0.30 m → **15 cm de folga por lado** no vão azul.

Autocontido: as malhas apontam para a cópia local, sem depender de
`~/ardupilot_gazebo`.

**Hover medido:** altitude 1.16 m com **1 mm** de desvio, throttle 34%,
atitude ±0.03°.

> **Ressalva honesta:** isto é "um Iris que parece pequeno", não um quad de 30 cm
> fiel. Massa 1.5 kg (o drone real da equipe tem 2 kg) e área de pá de uma hélice
> de 10". Serve para lógica de missão; **não** serve para estudo de dinâmica.
> Ele estabiliza em 1.16 m com 1.50 m comandado porque `MOT_THST_HOVER` está em
> 0.39 e o real é 0.34 — o ArduPilot aprende isso voando.

### 2.6 Detector do vão azul — `blue_gate_detector.py`

Publica `/gate/blue/pose` (PoseStamped no frame **óptico** da câmera: x direita,
y baixo, z frente) e `/gate/blue/debug`.

**Ideia:** o rulebook pinta as molduras de azul (600×500) e vermelho (400×400) de
propósito — a moldura colorida **é** o marcador semântico da prova. Como o tamanho
físico é conhecido, `solvePnP` sobre os 4 cantos devolve a pose 6-DOF, igual a um
ArUco. É isto que substitui coordenada hardcodada.

**Validado contra a pose 6-DOF real do Gazebo, 50 amostras:**

| eixo | erro |
|---|---|
| x (lateral) | **+0.015 m** |
| y (vertical) | **−0.003 m** |
| z (distância) | −0.070 m |

Três problemas resolvidos no caminho, todos registrados em comentário no código:

1. **O painel azul da turbina aparece através do vão** e fundia com a moldura na
   máscara HSV. Confirmado pela geometria: o raio que passa pelo centro do vão
   cai em y = −1.63 a 12 m, dentro do painel. Proporção não separa (1.23 contra
   1.25) e tom de azul também não (0.06/0.12/0.85 contra 0.11/0.11/0.78).
2. **Profundidade tem que classificar o BLOB, não mascarar pixel a pixel.**
   Mascarar por pixel comia a barra fina esquerda da moldura (visível no debug) e
   deslocava o centroide em **+0.17 m**. O percentil 10 da profundidade dentro do
   blob preserva a geometria e ainda rejeita a turbina.
3. **Escolhe o vão MAIS PRÓXIMO, não o de maior área** — a arena tem dois vãos
   azuis idênticos (janela da M1 em x=2.48 e entrada da sala escura em x=9.97);
   visto de ângulo, o distante pode render blob maior.

Só detecta **acima de `alt_minima`** (0.80 m): no chão a câmera vê a cena de
esguelha e trava em azul que não é o vão da vez. Abaixo disso publica só o debug,
com o aviso sobreposto.

### 2.7 Travessia do vão — `blue_gate_traverse.py`

Máquina de estados: `BUSCA → ALINHA → PASSA → LIMPA → FIM`.

O trecho `LIMPA` é às cegas por odometria, de propósito: a ~0.6 m uma moldura de
0.63 m já não cabe num FOV de 90°, então o vão sai do campo de visão antes de
ser atravessado.

**Por que isto não é trabalho do A\*** do `point_to_point_nav.py`: aquele planeja
num `OccupancyGrid` **2D**, e o vão está a **1.60 m de altura**. No grid o painel
é só obstáculo, e o A\* contorna o painel inteiro em vez de passar pelo buraco.
Atravessar abertura é comportamento próprio, não problema de caminho livre.

**Convenções, que é onde se erra sinal:** `/gate/blue/pose` vem no frame óptico;
`/ap/cmd_vel` vai em **ENU do mundo** (`frame_id 'map'`), não no corpo — por isso
o nó precisa do yaw de `/ap/pose/filtered` para girar o erro da câmera.

Trava de alvo: depois de engatar, detecção que salte mais de 1 m é ignorada e
logada — senão o drone muda de rumo em pleno voo se o detector piscar para o
outro vão azul.

### 2.8 Infra trazida para o repo

- **`scripts/setup_env.sh`** — as 9 linhas que só existiam no `~/.bashrc` de uma
  máquina. Descobre a raiz do repo sozinho, aceita `ARDUPILOT_DIR` /
  `ARDUPILOT_GAZEBO_DIR`, deduplica os paths e **avisa nomeando o que falta** em
  vez de falhar calado. Testado com `env -i`, sem `.bashrc` nem profile.
- **`scripts/run_gazebo.sh`** — ver §4.1, é obrigatório.
- **`scripts/run_sitl.sh`** — encapsula `--enable-DDS`, `-w` e `--add-param-file`;
  avisa se Gazebo ou agente DDS não estiverem de pé.
- **`src/indoor_mission/launch/vision_bridge.launch.py`** — sobe a ponte de
  localização sozinha, com `respawn=True`. Testado matando o processo: nasce
  outro em segundos.

---

## 3. Correções no `vision_pose_bridge.py`

Sem GPS este nó é a **única** fonte de posição do EKF3, e tinha dois defeitos de
falha silenciosa:

1. **Timestamp.** Carimbava com `self.get_clock().now()` em vez de repassar
   `msg.header.stamp`. Isso manda tempo de parede junto de dado em tempo de
   simulação, e o ArduPilot descarta tudo calado.
2. **Sem visibilidade quando a odometria seca.** Se o RTAB-Map perde tracking, a
   ponte para de publicar — comportamento certo (repetir pose velha enganaria o
   EKF), mas invisível. Agora tem watchdog, que ignora o salto de relógio da
   partida para não dar alarme falso.

A `mission.launch.py` também ganhou `respawn` e `use_sim_time` — antes subia a
ponte sem nenhum dos dois.

---

## 4. Bugs de causa-raiz não óbvia (leia antes de depurar)

### 4.1 `/clock` — o mundo nunca publicava tempo de simulação

**Sintoma:** o nó de travessia ficava parado sem erro nenhum; o RTAB-Map parava
de emitir odometria.

**Causa:** sem `libgazebo_ros_init.so`, `/clock` tem 0 publishers. Todo nó com
`use_sim_time:=true` fica com relógio congelado e **nenhum timer dispara**.
A falha é enganosa porque nós que só reagem a callback de subscrição continuam
funcionando — parece que tudo está no ar.

**Não dá para resolver dentro do `.world`:** o Gazebo recusa com
`World is attempting to load a plugin, but detected an incorrect plugin type`.
É system plugin, só entra por linha de comando. Daí o `scripts/run_gazebo.sh`.

### 4.2 Publicar `cmd_vel` zerado CANCELA a decolagem

**Sintoma:** `NAV_TAKEOFF` aceito, drone não sai do chão, desarma em 10 s sem
mensagem.

**Causa:** em GUIDED, velocidade zero **não é neutro** — é comando ativo que troca
o sub-modo do ArduCopter de *TakeOff* para *Velocity*. O `blue_gate_traverse`
publicava zeros a 20 Hz enquanto o drone "não estava pronto", achando que estava
sendo conservador, e cancelava a própria decolagem que esperava.

**Regra:** quando não está no comando, **não publique**. Silêncio, não zero.

### 4.3 `use_sim_time` faltando nas launches do RTAB-Map

Bug **pré-existente**: os nós rodavam no relógio de parede contra stamps de
simulação e descartavam todo frame (`Did not receive data since 5 seconds`).
Corrigido em `7de5969`.

### 4.4 Redimensionar do zero não funciona; escalar funciona

A primeira tentativa de drone de 30 cm foi um modelo escrito à mão com tudo
"corretamente" redimensionado. Cada parâmetro ajustado abriu um problema novo:

| sintoma | causa |
|---|---|
| `Accels inconsistent` | contato do pé rígido demais (`contact_surface_layer 0` no mundo + `kp` default). Média já era 9.809: era **ruído**, não viés. Desvio 0.798 → 0.004 com `kp 1e5 / kd 50` |
| `Gyros inconsistent` | inércia de rotor 9× menor que a do Iris com o mesmo damping: junta numericamente rígida, ressoando. 1.80/4.35 → 0.100/0.114 °/s |
| sem empuxo a 96% de throttle | `damping 0.004 × 2100 rad/s = 8.4 N·m` contra `cmd_max 2.5`: controlador satura em 625 rad/s, sobram 44% do peso |
| `Crash: AngErr=118>30` | braço encurtado pela metade sem escalar a inércia |

O modelo escrito à mão foi **descartado**. Lição: preservar a cadeia calibrada.

### 4.5 Não existe modelo pronto de ~30 cm

Procurado localmente e na internet:
[ArduPilot/SITL_Models](https://github.com/ArduPilot/SITL_Models) (só VTOL, rover,
barco, e é para Gazebo Sim, não Classic),
[ArduPilot/ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo) e
[khancyr/ardupilot_gazebo](https://github.com/khancyr/ardupilot_gazebo) (só Iris +
Zephyr), [ethz-asl/rotors_simulator](https://github.com/ethz-asl/rotors_simulator)
(AscTec Hummingbird ~34 cm, tamanho certo mas cadeia de plugin própria — adaptar é
o mesmo trabalho, partindo de parâmetros a re-derivar).

---

## 5. O que está validado e o que não está

| item | estado |
|---|---|
| textura das faixas, sala escura, hall | ✅ medido |
| espelhamento da arena | ✅ 12 mm contra a Fig.7 |
| plataforma móvel | ✅ curso 0.987 m, pitch ±15.00° |
| estéreo (baseline, sincronismo) | ✅ medido |
| drone de 30 cm | ✅ hover com 1 mm de desvio |
| detector do vão | ✅ 1.5 cm lateral contra a verdade do Gazebo |
| **travessia do vão (com GPS)** | ✅ **passou a 6 cm do centro** |
| arme e decolagem **sem GPS**, só visão | ✅ conseguido em 05/set |
| IMU chegando ao RTAB-Map | ✅ corrigido e medido (§8) |
| **odometria visual em movimento** | ❌ **falha; ver §0** |
| **XY pela visão em movimento** | ❌ **nunca medido isolado** |
| `setup_env.sh` | ✅ testado em shell limpo |
| `vision_bridge.launch.py` respawn | ✅ testado matando o processo |

### A travessia funcionou — com GPS

Passou em y = −0.41 contra o centro em −0.35: **6 cm de erro**. Isso valida
percepção + controle. **Não valida localização**: naquele voo a posição vinha do
GPS.

### O arme sem GPS funcionou

Em 05/set, com `EK3_SRC1_* = 6` e `GPS1_TYPE 0`, o EKF fechou solução completa
pela visão, com o drone parado:

```
EKF flags = 0x33f
  ATIVO : ATTITUDE, VELOCITY_HORIZ, VELOCITY_VERT, POS_HORIZ_REL,
          POS_HORIZ_ABS, POS_VERT_ABS, PRED_POS_HORIZ_REL, PRED_POS_HORIZ_ABS
  FALTA : POS_VERT_AGL   (é o rangefinder, estava desligado de propósito)
  variâncias: pos_horiz 0.007  pos_vert 0.000  vel 0.002  compass 0.007
  LOCAL_POSITION_NED: (-0.06, -0.01, +0.01) m
```

Zero mensagens de pré-arme. Armou e decolou. **O que falhou foi o voo, não o
arme** — ver §0.

---

## 6. Pendências

### 6.1 O `.parm` está em modo VISÃO (mudou em 05/set)

`config/ek3_external_nav.parm`, estado atual:

```
VISO_TYPE         1      # MAVLink — é o backend que o AP_DDS alimenta
VISO_POS_X/Y/Z    0.0703 / 0 / -0.0094    # offset da câmera, MEDIDO
VISO_DELAY_MS     50
EK3_SRC1_POSXY    6      # ExternalNav  <- NÃO VALIDADO EM MOVIMENTO (§0)
EK3_SRC1_VELXY    6
EK3_SRC1_POSZ     2      # RangeFinder  <- era 6; ver §0 para o porquê
EK3_SRC1_VELZ     0
EK3_SRC1_YAW      6      # ExternalNav
GPS1_TYPE         0      # é drone indoor
RNGFND1_TYPE      100    # telêmetro simulado, apontado para baixo
WPNAV_SPEED_UP    50     # subida lenta
```

O bloco GPS continua **comentado no arquivo** como andaime de teste. Ele é útil
para isolar percepção/controle de localização — foi assim que a travessia foi
validada. **Não é a entrega**: o drone é indoor e não voa com GPS.

**Armadilha ao usar o andaime GPS:** `VISO_TYPE` tem que ir para **0**, não 1.
Ver §10.1 — com 1 o ArduPilot processa a odometria mesmo navegando por GPS, e
um quaternion inválido derruba o firmware com erro latchado.

Sobre `EK3_SRC1_YAW`: 6 usa o yaw do RTAB-Map, que pode derivar. A alternativa é
1 (bússola), mas **misturar bússola com posição de visão só funciona se o frame
da visão estiver alinhado ao NED** — senão o EKF briga entre as duas referências
e o resultado é pior que qualquer uma sozinha. Por isso está em 6: tudo no mesmo
frame.

### 6.2 `maps/arena.db` — resolvido, mas leia a armadilha

**Está íntegro:** 7 049 216 bytes, idêntico ao commitado.

A armadilha original: `rtabmap_mapping.launch.py` roda com
`--delete_db_on_start` e **destruía o mapa versionado toda vez que subia**
(7 049 216 → 1 867 776 bytes). Aconteceu **duas vezes**.

**Corrigido**: a launch de mapeamento agora grava em
`maps/mapping_session.db`. Promover para o mapa oficial é manual e deliberado:

```bash
cp maps/mapping_session.db maps/arena.db
```

`rtabmap_localization.launch.py` continua **abrindo** `maps/arena.db` (é o mapa
da vistoria) — ela aparece como modificada no `git status` só porque o SQLite
toca o arquivo ao abrir. Confira o tamanho antes de assumir dano.

Se precisar restaurar: `git checkout -- maps/arena.db` **com a launch parada**;
com o banco aberto ela sobrescreve ao sair.

### 6.3 Parâmetros de SLAM medidos e não gravados

Medido com o drone parado, contra os postes da barra vermelha em (4.0, ±0.75):

| configuração | alcance da nuvem | pontos |
|---|---|---|
| padrão (`StereoBM`, blockSize 15, decimation 4) | 2.07 m | 1259 |
| `Stereo/DenseStrategy 1` (SGBM) | 3.60 m | 1839 |
| + `StereoSGBM/BlockSize 7` + `Grid/DepthDecimation 2` | 3.80 m | 3657 |

Nenhuma foi gravada nas launches. Contexto que importa: **a incerteza de
profundidade domina o tamanho do voxel** além de ~2.5 m —

| distância | incerteza | voxel 5 cm | voxel 2 cm |
|---|---|---|---|
| 2 m | 5 cm | 5 | 2 |
| 4 m | **20 cm** | 5 | 2 |
| 5 m | **31 cm** | 5 | 2 |

Baixar `Grid/CellSize` custa memória cúbica e não compra nada. **Resolução importa
para detectar, não para manter distância** — a inflação do planejador (~0.6 m) já
domina. E `Grid/RangeMax = 5.0` descarta pontos além de 5 m; subir para 8 m traz
lixo (±79 cm de incerteza).

Um teste isolando os postes morfologicamente mostrou que o estéreo **enxerga**
geometria fina (90.1% de disparidade válida nos postes, contra 50.8% no tapete
vermelho liso, que é o que realmente falha por falta de textura).

### 6.4 Menores

- Turbina em Y = −1.5 contra −1.883 medidos na Fig.7; painel 1.7 m contra 1.244 m.
- `Rulebook_IMAV2026_V3.pdf` untracked. É **necessário** (resolveu o espelhamento
  e as cotas) mas tem copyright do INSA Strasbourg — decisão de versionar o
  documento inteiro, só as páginas 13–15, ou registrar o link, fica em aberto.
- `iris_demo` no mundo envolve um `<include>` de um modelo já chamado `iris_demo`,
  gerando nomes duplicados nos tópicos (`/gazebo/default/iris_demo/iris_demo/...`).
  Cosmético.
- Sem lógica de missão: nada sabe qual é o "próximo vão". A trava de alvo vale
  dentro de uma travessia; começar o voo perto da sala escura faria o drone
  atravessar aquele vão.

---

## 7. Arquitetura de desvio de obstáculo (discutida, não implementada)

A armadilha que define o desenho: **os "obstáculos" da M1 não são obstáculos, são
passagens**. Um planejador de desvio genérico contorna o painel — voo limpo, zero
ponto. O sistema precisa de dois modos:

| | o que fazer | exemplos |
|---|---|---|
| espaço livre | desviar | postes da gaiola, paredes, sala escura, painel da turbina |
| passagem | atravessar por vão específico | janela (x=2.5), barras, tubos, fachada (x=10) |

E a separação que tira o hardcode: **a sequência de objetivos é semântica** (vem
do rulebook, é a definição da missão, pode ser declarativa) e **a geometria vem de
percepção** a cada voo.

Camadas: missão → detector de vãos (cor + estéreo) → A\*/JPS no octomap →
camada reativa na disparidade crua → `/ap/cmd_vel`.

Armadilhas específicas desta arena, em ordem de probabilidade de morder:

1. **A sala escura mata o SLAM** — 8/255 de propósito; estéreo lá dentro não
   produz nada. Precisa de luz embarcada ou dead-reckoning com orçamento curto.
2. Rotação rápida — resolve com IMU (ver §8).
3. Superfície sem textura (OSB, tapete) — buracos no mapa.
4. FOV de 90° só para frente: voando de lado, os postes ficam fora de vista.
5. A plataforma de pouso se move — vira rastro borrado no octomap.

Evitar **Nav2**: assume costmap 2D, e aqui é preciso mudar de altitude para passar
num vão a 1.60 m. Adaptar sai mais caro que escrever o A\* em 3D.

---

## 8. IMU no RTAB-Map — resolvido em 05/set, com uma pegadinha

**Estado: funcionando.** Mas a correção tem duas partes, e a segunda é o tipo de
bug que não aparece em lugar nenhum.

### Parte 1 — publicar a IMU (feito)

O `rtabmap` já assinava `/imu/data` e ninguém publicava. Adicionado em
`models/imav_iris_small/model.sdf`:

```xml
<plugin name="imu_ros" filename="libgazebo_ros_imu_sensor.so">
  <ros><namespace>/</namespace><remapping>~/out:=/imu/data</remapping></ros>
  <frame_name>base_link</frame_name>
  <initial_orientation_as_reference>false</initial_orientation_as_reference>
</plugin>
```

### Parte 2 — o frame escopado (a pegadinha)

Publicar não bastou. O `<frame_name>base_link</frame_name>` **não é respeitado**:
o sensor vive no modelo **aninhado** `imav_iris_small`, e o Gazebo escopa o
nome. O tópico sai com:

```
frame_id = iris_demo::iris::base_link
```

Esse frame **não existe na árvore de tf**. O RTAB-Map falha o `lookupTransform`
e **descarta a IMU inteira**, reclamando a 1 Hz:

```
MsgConversion.cpp:2026::getTransform() (getting transform "zed_mini_link" ->
"iris_demo::iris::base_link") ... source_frame does not exist
```

**Por que passou despercebido:** é um WARN, não um ERROR, e o pipeline continua
rodando — só que puramente visual. O palpite inercial que existia justamente
para evitar a divergência **nunca chegou a ser usado**. As câmeras escapam do
escopo por estarem no modelo *externo*, e saem como `zed_mini_link` limpo — por
isso só a IMU reclamava.

**Correção**: um `static_transform_publisher` nas duas launches do RTAB-Map,
fechando a árvore. O offset foi **medido em `/link_states`**, não deduzido do
SDF (aquele aninhamento de `<pose>` já pôs a ZED a 2 cm do chão uma vez):

```python
arguments=['--x', '-0.0703', '--y', '0', '--z', '-0.0094',
           '--roll', '0', '--pitch', '0', '--yaw', '0',
           '--frame-id', 'zed_mini_link',
           '--child-frame-id', 'iris_demo::iris::base_link']
```

### Ganho medido (drone parado)

| | antes | depois |
|---|---|---|
| warning de tf | 31 em 35 s | 0 |
| `no odometry is provided` | sim | 0 |
| qualidade da odometria | 126–412 | **649–656** |
| desvio padrão | 0,025 m | **0,0005 m** |

Desvio 50× menor. **Ressalva: medido parado.** Não impediu a falha em movimento
da §0 — o ganho é real, mas não resolve o problema de fundo.

### O erro que estava escondido atrás do warning

No mesmo log aparecia, e é pior que o warning:

```
Rtabmap.cpp:1411 ... no odometry is provided. Image 0 is ignored!
```

**Nenhum mapa estava sendo construído** — toda imagem descartada. Uma sessão que
"salvou 32 MB" tinha salvo só o que existia antes da odometria morrer.

### Sobre trocar de algoritmo

O RTAB-Map suporta VIO via `Odom/Strategy` (6=OKVIS, 8=MSCKF, 9=VINS-Fusion,
10=OpenVINS), mas **o binário do apt não tem nenhum linkado** — `ldd` não acha
uma única lib de VIO. Exigiria recompilar do fonte.

Dado o resultado da §0, **isto agora é uma opção séria**, e não mais uma
otimização prematura: a odometria estéreo pura falhou de forma medida e
reprodutível em movimento.

FastSLAM (perguntado): não. Resolve SLAM 2D a laser com incerteza multimodal —
problema que não se tem — e não faz 6-DOF visual-inercial.

---

## 9. Notas de ambiente

- ArduPilot em `master`, commit `cbe0c39d5d` (24/08/2026), `ArduCopter V4.8.0-dev`,
  **8161 commits** depois da tag 4.6.0-beta1. É ponta de desenvolvimento.
  Houve um episódio de takeoff aceito e inerte (`DAlt` e `ThO` em 0) que **nunca
  foi explicado**; suspeita de regressão do master, teste em branch estável nunca
  chegou a rodar. Se reaparecer sem a causa de §4.2, é a primeira pista.
- Gazebo Classic 11.10.2, ROS 2 Humble, X11 em `:0`.
- RTF ~0.72–1.00 dependendo da carga.
- `ARMING_CHECK` foi desligado em algum momento para contornar pré-arme.
  **Religar** — mascara problema real e não ajudou em nada. Em 05/set a leitura
  do parâmetro não retornou dentro da janela de consulta; **não foi confirmado**.
  Verifique antes de confiar em qualquer pré-arme que passe.
- **Parâmetro só vale depois de carregado.** Editar o `.parm` não muda o SITL
  rodando. Em 05/set o SITL ainda reportava `EK3_SRC1_POSZ = 6` e
  `RNGFND1_TYPE = 0` depois do arquivo já estar corrigido. Confira ao vivo:

  ```python
  m = mavutil.mavlink_connection('tcp:127.0.0.1:5762')
  m.mav.param_request_read_send(m.target_system, m.target_component, b'EK3_SRC1_POSZ', -1)
  ```

  Compare também a hora de início do processo com a mtime do `.parm`:

  ```bash
  ps -o lstart= -p $(pgrep -f 'bin/arducopte[r]' | head -1)
  stat -c %y config/ek3_external_nav.parm
  ```

---

## 10. Bugs de 05/set (causa-raiz não óbvia)

### 10.1 `VISO_TYPE 0` NÃO protege contra quaternion inválido

Sintoma, que reaparecia mesmo com a odometria desabilitada:

```
AP: PreArm: Internal errors 0x100000 l:673 flow_of_ctrl
Got COMMAND_ACK: COMPONENT_ARM_DISARM: FAILED
```

A leitura natural — "está processando visão, desabilita a visão" — **está
errada**. Olhe a ordem em `AP_DDS_External_Odom.cpp`:

```cpp
auto *visual_odom = AP::visualodom();
if (visual_odom == nullptr) return;        // só checa PONTEIRO, não VISO_TYPE
...
convert_transform(...);
ap_rotation.normalize();                   // <- quaternion.cpp:673, o INTERNAL_ERROR
...
visual_odom->handle_pose_estimate(...);    // só AQUI o VISO_TYPE importaria
```

Um quaternion `[0,0,0,0]` tem norma zero, a divisão estoura e dispara
`INTERNAL_ERROR(flow_of_control)`. O próprio código do ArduPilot admite o buraco:
`// TODO what if the quaternion is NaN?`.

**Consequências práticas:**
- enquanto qualquer coisa publicar quaternion inválido em `/ap/tf`, o firmware
  quebra — com ou sem odometria habilitada;
- o erro é **latchado**: uma vez disparado, permanece até **reiniciar o SITL**.
  Consertar a origem não limpa o erro; o drone continua recusando armar;
- a defesa está na ponte (§3), que rejeita norma < 0.9 e `covariance[0] >= 9999`.

### 10.2 Processo velho rodando código velho

A ponte estava no ar **desde o dia anterior** (04/set 21:20), enquanto a correção
de quaternion nulo era de 05/set 18:47. O arquivo estava corrigido; o processo
não. Despejava 25,9 Hz de quaternions inválidos.

**Como detectar** — compare a hora de início do processo com a mtime do arquivo:

```bash
ps -o lstart= -p $(pgrep -f 'vision_pose_brid[g]e' | head -1)
stat -c %y src/indoor_mission/indoor_mission/vision_pose_bridge.py
```

### 10.3 Nós duplicados são comuns aqui e passam despercebidos

Já aconteceu com `vision_pose_bridge` (dois `ros2 launch`, `/ap/tf` a 26,9 Hz em
vez de 12,8) e com `blue_gate_detector` (duas instâncias publicando em
`/gate/blue/pose`). `ros2 node list` mostra o nome **duas vezes** — é fácil não
notar. Confira sempre:

```bash
ros2 node list | sort | uniq -d
ps -eo pid=,lstart=,args= | grep '[b]lue_gate_detector'
```

Um `ros2 launch` com respawn **recria o filho** se você matar só o filho — mate o
pai.

### 10.4 `pkill -f` casa com o próprio shell

`pkill -9 -f 'indoor_mission/vision_pose_bridge'` **matou a própria sessão bash**
que o executava, porque o padrão aparece na linha de comando dela. Isso truncou o
comando no meio e escondeu o resultado.

Use **PID explícito**. Para inspeção, quebre o padrão: `'[b]lue_gate_detector'`,
`'rtabma[p]'`. Note que um `echo` contendo a palavra também casa.

### 10.5 RC via USB — pendência não resolvida

Rádio OpenTX/FrSky Taranis conectado por USB, reconhecido pelo MAVProxy depois de
criar `config/joysticks/taranis-opentx.yml` (também copiado para
`~/.mavproxy/joysticks/`, que tem precedência). O `taranis.yml` que vem no pacote
casa `'FrSky FrSky Taranis*'` e o dispositivo é `'OpenTX FrSky Taranis Joystick'`.

**O mapeamento de eixos está errado.** Medido: `ch1` varreu 1005→1999 enquanto
`ch3` ficou colado em 1505 — o throttle **não está no eixo 2**, para onde o YAML
aponta. Um arme observado foi falso positivo: os canais tinham caído para os
defaults sem joystick (`1500/1500/1000/1500`), que por coincidência são a posição
de arme.

Para descobrir os eixos: `scratchpad/acha_eixos.py`. **Ele precisa rodar no
terminal do usuário** — ele pede que se mexa um manche por vez, e se rodar em
background ninguém vê o pedido (uma tentativa mediu 0.00 em todos os eixos por
isso).

Cuidado adicional: overrides de RC deixados por scripts MAVLink de teste
bloqueiam a entrada do joystick.

---

## 11. Arquivos criados/alterados em 05/set (nada commitado)

**Novos:**

| arquivo | o que faz |
|---|---|
| `scripts/set_ekf_origin.py` | `SET_GPS_GLOBAL_ORIGIN` + confirmação. Obrigatório sem GPS (§1) |

**Alterados:**

| arquivo | mudança |
|---|---|
| `config/ek3_external_nav.parm` | GPS → visão; `POSZ` para telêmetro; subida lenta (§6.1) |
| `src/indoor_mission/launch/rtabmap_mapping.launch.py` | `static_transform_publisher` da IMU (§8) |
| `src/indoor_mission/launch/rtabmap_localization.launch.py` | idem |

**Ferramentas no scratchpad** (fora do repo; vale trazer as úteis):
`mede_odom.py` (odometria × verdade do Gazebo — **é a ferramenta central**,
produziu a §0), `acha_eixos.py`, `rc_ao_vivo.py`, `checa_rc.py`, `xwd2png.py`.

`maps/mapping_session.db` foi apagado a pedido, para mapear do zero.

---

## 12. Próximo passo concreto

O SITL precisa ser reiniciado (`RNGFND1_TYPE` exige reboot):

```bash
scripts/run_sitl.sh
python3 scripts/set_ekf_origin.py
```

Depois, **um passo por vez, medindo com `mede_odom.py` em paralelo**:

1. pairar a 1,2 m → o XY da visão segura?
2. translação lenta de 2 m → segura em movimento?
3. só então a travessia

Se o passo 1 ou 2 falhar como na §0, as saídas em ordem de custo são: baixar mais
a velocidade; aproximar o voo das paredes (mais paralaxe); aumentar a baseline do
estéreo no modelo; usar a câmera de baixo para fluxo óptico; recompilar o
RTAB-Map com VIO (§8).

**Não pule a medição.** Fechar a malha antes de medir causou três batidas.
