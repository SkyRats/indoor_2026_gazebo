# Runbook

Os comandos do dia a dia. Instalação inicial: [setup.md](setup.md).
Migração do que roda na simulação para o voo real: [tutorial_hardware_real.md](tutorial_hardware_real.md).

Tudo passa por `./tools/imav`. Ele carrega `config/local.env`, o ROS e o
overlay antes de qualquer coisa, então **não é preciso `source` nenhum** nem
abrir vários terminais.

## Ciclo normal

    ./tools/imav doctor --profile sim_cuvslam # ambiente e backend sadios?
    ./tools/imav build                         # colcon build --symlink-install
    ./tools/imav sim --profile sim_cuvslam     # sobe a pilha inteira

`Ctrl-C` no `sim` derruba Gazebo, SITL, agente DDS, localização e autonomia, em
ordem. Não sobra processo órfão — e processo de outra sessão sua na mesma
máquina não é tocado ([ADR 0004](adr/0004-ros-launch-como-supervisor.md)).

## Verificar automaticamente

    ./tools/imav test smoke --profile sim_cuvslam # integração: sobe, verifica, derruba
    ./tools/imav test unit       # lógica pura, segundos, sem ROS de pé

Códigos de saída do smoke: `0` tudo passou, `1` alguma checagem falhou,
`2` incompleto (alguma checagem foi pulada). **`2` não é sucesso**: significa
que faltou evidência, e está descrito em `smoke_report.json`.

O que ele verifica: `/clock` avançando · Gazebo com o mundo carregado · SITL ·
sessão DDS · `/ap/status` · as três câmeras · `/scan` · `/range/down` ·
odometria finita, recente e na frequência mínima · tracking válido · exatamente
1 publisher em `/localization/odom` · uma autoridade `odom→base_link` · uma
`external_nav_bridge` e um publisher `/ap/tf` · supervisor em `NOMINAL` ·
exatamente 1 publisher em `/ap/cmd_vel` · nenhuma dependência de
`/rtabmap/odom` · nenhum nó com nome repetido ·
nenhum processo sobrando do run.

## Enquanto roda

### Conferir odometria a 30 Hz

Use o checkout que contém `tools/imav` e `src/imav_localization`, compile nele
e execute os comandos de medição no mesmo diretório. A branch `main` legacy
não contém a pilha cuVSLAM; um `install/` deixado após trocar de branch pode
apontar para fontes que já não existem. Um worktree separado permite manter
o build cuVSLAM junto das fontes correspondentes.

    ./tools/imav build
    ./tools/imav sim --profile sim_cuvslam

Em outro terminal, nesse mesmo checkout:

    ./tools/imav benchmark cuvslam --duration 60

O perfil já configura o par frontal a 30 Hz. O benchmark usa essa taxa como
alvo e mede `/localization/backend/odom`, `/localization/odom` e `/ap/tf`,
além das câmeras. O relatório exige pelo menos 95% da taxa configurada tanto
em tempo simulado quanto em tempo real, cobre a janela inteira e rejeita
carimbos repetidos ou regressivos. Também registra os intervalos p95 e máximo:
uma média perto de 30 Hz não garante ausência de pausas.

Com `DISPLAY` válido, o servidor usa aceleração gráfica mesmo com `gui: false`.
Verifique o renderer com `glxinfo -B`; o fallback por software pode reduzir
muito a cadência das câmeras.

### Medir a percepção RGB-D da janela

Com um run do perfil `sim_m1_perception` de pé:

    source <(./tools/imav env)
    python3 tools/measure_window.py --run-dir "$IMAV_RUN_DIR" --duration 30

O avaliador lê a verdade do `imav2026_arena` e compara com
`/perception/passages`; o detector nunca recebe ground truth. Escreve
`perception/report.json` e `perception/window_debug.png` no run. Exige câmera
parada: `LinkStates` não tem carimbo, então movimento invalida a comparação, e
o relatório reprova se a câmera derivar mais de 1 cm ou 1°.

Para ver a geometria em 3D:

    rviz2 -d install/imav_autonomy/share/imav_autonomy/rviz/mission1.rviz

A imagem com a caixa do que foi detectado sai em `/perception/debug/image`, e
ela é **BEST_EFFORT e só publica com assinante compatível**. Um `ros2 topic
echo` sem o flag pede RELIABLE, não casa, não conta como assinante — e o
tópico parece morto:

    ros2 topic echo /perception/debug/image --qos-reliability best_effort --no-arr
    rqt_image_view /perception/debug/image

`/perception/status` traz `debug_subscribers` para distinguir "ninguém está
ouvindo" de "o detector parou".

Para separar a observação bruta do alvo que o voo realmente fixou:

    ros2 topic echo /perception/passages --no-arr
    ros2 topic echo /perception/window_track --no-arr

No segundo tópico, confirmar a sequência `ACQUIRING → GEOMETRY_LOCKED →
FRAME_TRACKED`; em `ODOM_COAST`, `measurement_stamp` deve permanecer inalterado.
Depois do lock, `target_id` não pode mudar. A ROI, lados vistos, idades,
incerteza e última rejeição também aparecem no status e na imagem de debug.

Durante o ensaio da barra, acompanhar separadamente o tracker e o consenso:

    ros2 topic echo /perception/bars --no-arr
    ros2 topic echo /autonomy/bar/status --no-arr

`BAR_VISUAL_ONLY` é uma detecção sem alcance, não espaço livre.
`CLEARED_VISUAL` só é uma das três evidências; `clearance_reason` registra o
par do consenso 2-de-3 ou a contradição que manteve `climb`.

Números medidos, resíduo conhecido e custo na odometria em
[mission1_perception.md](mission1_perception.md).

### Ensaios de voo da janela — quatro estágios

Para isolar a VIO e usar GPS no controle, selecionar `sim_m1_gps_hover`
(decolagem/pairado) ou `sim_m1_gps_align` (alinhamento). A referência canônica vem
do AP; para ter o cuVSLAM como observador em `/localization/observer/odom`, ligar
`launch.vio_observer` no perfil (ADR 0028: desligado por padrão, pelo custo).
Não executar `set_ekf_origin` nesses perfis: aguardar o fix GPS e a origem
automática. `VISO_TYPE=0`, a ponte ExternalNav ausente e `BRD_RTC_TYPES=0` ficam
registrados no `sitl.parm`. Não são perfis de competição ou hardware.

Usar um domínio DDS exclusivo também no terminal do avaliador. O domínio 42
foi encontrado compartilhado com `zed_ap_bridge` externo durante este ensaio.
O wrapper agora respeita `ROS_DOMAIN_ID` explícito em vez de sobrescrevê-lo
com o `local.env`:

    ROS_DOMAIN_ID=74 ./tools/imav sim --profile sim_m1_gps_hover

Em outro terminal:

    export ROS_DOMAIN_ID=74
    source <(./tools/imav env)
    python3 tools/fly_window.py --run-dir "$IMAV_RUN_DIR" --altitude 1.37 --settle 12 --observe 20 --land 45

Conferir que o domínio está livre antes de reutilizar esse número. O avaliador
recusa múltiplos produtores de `/ap/status` ou `/ap/cmd_vel`, e exige zero
publishers de `/ap/tf` no perfil GPS. `ROS_LOCALHOST_ONLY=1` não funcionou com
a descoberta do Micro-XRCE-Agent nesta instalação; não presumir isolamento
por localhost sem verificar a comunicação.

O relógio do AP_DDS deriva do `/clock` do Gazebo (~0,4 ms por segundo de
run, [ADR 0013](adr/0013-gps-sitl-para-isolar-o-voo.md)). O
`sitl_gps_reference` compensa o desvio medido; para vê-lo:

    ros2 topic echo /localization/backend/status

`clock_offset_s` é o desvio estimado e `latency_s` a idade real da amostra
depois da compensação. Se `/localization/status` cair para `LOST` com
"backend odometry unavailable or stale" e o `window_rgbd` ficar em
`WAITING_TF` num run longo, é este o primeiro lugar a olhar.

O plano e os limites estão no [ADR 0012](adr/0012-voo-de-janela-em-estagios-medidos.md).
Cada tentativa exige uma simulação nova: depois da primeira proposta a cadeia
mantém o fluxo de comandos, inclusive zeros, e não serve para outra decolagem
na mesma sessão. Nunca iniciar a travessia para testar se o estágio anterior
"talvez já esteja bom".

| perfil | resultado a medir |
|---|---|
| `sim_m1_traverse` (`stop_stage: hover`) | decolagem, altura e excursão lateral no pairado |
| `sim_m1_align` | alinhamento e permanência a 1,5 m da câmera ao painel |
| `sim_m1_approach` | aproximação e permanência a 0,6 m; deriva transversal |
| `sim_m1_cross` | veículo inteiro além do plano; distância medida por odometria |

Depois de subir o perfil, carregar o ambiente e confirmar a origem do EKF:

    source <(./tools/imav env)
    ros2 run imav_bringup set_ekf_origin --instance 20
    python3 tools/fly_window.py --run-dir "$IMAV_RUN_DIR" --settle 12 --observe 20 --land 45

Nos estágios seguintes, acrescentar `--previous-report <run-anterior>/flight/report.json`.
O relatório deve aprovar exatamente a etapa anterior. O script recusa sobrescrever
uma tentativa e salva `flight/report.json` e `flight/trace.json`.

`report.json` traz `chain_delivery`: por elo (`proposta` → `selecionado` →
`seguro` → `ap`), quantas mensagens houve, a fração que era o envelope de
parada (`emergencia`), a fração com velocidade horizontal (`em_movimento`) e a
idade do carimbo no relógio da simulação. É a primeira leitura quando o
veículo "anda devagar": se `proposta.em_movimento` está alto e
`ap.em_movimento` baixo, algum elo está engolindo o comando — foi assim que o
eco da própria fuselagem no LiDAR apareceu (ADR 0014, revisão de 13/set). O
rastro elo a elo fica em `trace.json` (`chain_io`).
`chain_delivery.escudo.motivos_de_veto` vem de `/autonomy/shield/status`: a
razão de cada veto do escudo (`corredor`, `vertical`, `scan_velho`, ...).

### Dataset de barras: iterar no detector sem voar

Cada voo custa quatro minutos e responde "não achou"; o dataset responde
**por quê**, em segundos. Com uma sim de pé (o drone pode estar pousado — o
capturador teleporta o modelo):

    source <(./tools/imav env)
    python3 tools/capture_dataset.py --out artifacts/datasets/travessa_tubos \
        --target travessa_tubos --preset desafiador --heights 0.2,0.4,0.6
    python3 tools/label_dataset.py --dataset artifacts/datasets/travessa_tubos   # conferir as caixas
    python3 tools/evaluate_detector.py --dataset artifacts/datasets/travessa_tubos \
        --detector bars --profile sim_m1_gps_circuit

Alvos: `barra_vermelha`, `barra_azul_1`, `barra_azul_2`, `travessa_tubos`,
`tubos`, `janela_azul`. O preset `desafiador` cobre o que derrubou voos:
0,5–1,8 m, câmera acima e abaixo do alvo, ±0,3 m fora do eixo, guinada de
12°. O avaliador imprime, por quadro, o portão que rejeitou e o número que o
fez; `--set chave=valor` varre um limiar sem editar perfil. Medido em
13/set: a travessa do quadro de tubos (tubo vermelho sobre tapete vermelho)
sai em 1 de 66 quadros — por isso o `tube_pass` mede o quadro pelo LiDAR
(ADR 0019, rev. 4).

Por decisão explícita do operador, uma tentativa ponta a ponta pode usar
`sim_m1_gps_full_attempt` e `--attempt-all`. Isso dispensa somente os relatórios
anteriores; a máquina de estados ainda exige alinhamento e aproximação antes
da travessia, e todos os vetos de saúde, percepção, altura e LiDAR continuam:

    ROS_DOMAIN_ID=75 ./tools/imav sim --profile sim_m1_gps_full_attempt
    export ROS_DOMAIN_ID=75
    source <(./tools/imav env)
    python3 tools/fly_window.py --run-dir "$IMAV_RUN_DIR" --attempt-all \
      --altitude 1.37 --settle 12 --observe 10 --experiment-timeout 240 --land 45

### Calibrar a varredura estéreo contra a geometria (bancada)

Desde que o LiDAR queimou (ADR 0020) ninguém tinha medido se o `/scan`
derivado da profundidade se parece com a geometria real. Com uma sim
**própria** de bancada de pé — nunca uma pilha em que alguém esteja voando:
teleporte corrompe o EKF:

    ./tools/imav sim --profile sim_m1_perception --gui true &
    source <(./tools/imav env)
    python3 tools/calibrate_scan.py \
        --out artifacts/scan_calibration/"$(date -u +%Y%m%dT%H%M%S.%NZ)"-bancada \
        --profile sim_m1_perception \
        --poses "0.08,-0.35,1.60,0.0;1.28,-0.35,1.60,0.0;2.70,0.0,1.6,0.0"

`--poses` aceita `"x,y,z,yaw_deg;..."` e tem um default de seis poses da
Missão 1 (ver `DEFAULT_POSES` em `tools/calibrate_scan.py`, cada uma comentada
com a geometria de onde veio); só passar `--poses` para substituir. `--profile
sim_m1_perception` decide o mundo (arena + `indoor_hall` ao redor, via
`launch.world` do perfil) e `vehicle.envelope_height`, a faixa de altura do
ray-casting — usar outro perfil sem `perception: true` não publica `/scan`.

Por pose, `DIR/calibration.json` traz quantas primitivas do mundo entraram na
faixa de altura (por modelo), erro casado (médio/rmse/p95) por faixa de
distância, contagem de eco falso/borda casada (efeito de grade, não eco
inventado)/perdido/tendência distante, e a lista **completa** de raios
perdidos com ângulo e esperado — o que deixa claro, por exemplo, quando os
perdidos de uma pose são exatamente a barra vermelha vista de frente, não
ruído espalhado. `DIR/pose_NNNN.png` desenha esperado (cinza), medido (azul),
eco falso (vermelho), perdido (laranja) e borda casada (dourado) em planta.

Isto é bancada: teleporta o modelo, não voa. Número que justifique
comportamento de voo continua tendo que vir de voo. Números já medidos com
ela em [validation.md](validation.md) e a referência normativa em
[ADR 0020](adr/0020-varredura-pela-profundidade-estereo.md).

### Circuito completo da Missão 1

O perfil `sim_m1_gps_circuit` encadeia os quatro comportamentos por bastão
([ADR 0019](adr/0019-circuito-da-missao-1-por-bastoes.md)): janela azul →
por cima da barra vermelha → por baixo das barras azuis → contorna o quadro
de tubos → segunda janela azul (x = 9,5). Cada um cala ao terminar
(`handover`) e o seguinte só assume quando lê no status que o anterior
terminou de fato.

    ROS_DOMAIN_ID=75 ./tools/imav sim --profile sim_m1_gps_circuit
    export ROS_DOMAIN_ID=75
    source <(./tools/imav env)
    python3 tools/fly_mission1.py --run-dir "$IMAV_RUN_DIR" --altitude 1.37 --settle 12

Sem o LiDAR ([ADR 0020](adr/0020-varredura-pela-profundidade-estereo.md))
a segunda janela vermelha de 400 mm fica fora do alcance da varredura
estéreo; `sim_m1_gps_circuit_blue` faz o mesmo circuito terminando pela
janela azul de 600 mm.

Para acompanhar cada elo:

    ros2 topic echo /autonomy/bar/status --no-arr      # barra vermelha
    ros2 topic echo /autonomy/under/status --no-arr    # barras azuis
    ros2 topic echo /autonomy/tubes/status --no-arr    # tubos
    ros2 topic echo /autonomy/precision/status --no-arr # janela (crossings, rearmed)

O relatório traz uma seção por obstáculo, medida na verdade do Gazebo:
`red_bar` (folga no plano x = 2,5), `blue_bars` (folga sob 0,775 m),
`tubes` (margem lateral em x = 6,2) e `window_2` (travessia do vão em
x = 9,48). PASS exige as quatro margens positivas, nenhum aborto,
`crossings == 2` e pouso confirmado.

Durante o ensaio o avaliador imprime uma linha por segundo com o estágio
atual, e imediatamente a cada mudança de estágio:

    [  42.7s] approach/APROXIMANDO janela=sim d=0.94m rumo=-0.3,+0.8deg z=1.61m feito=align

`janela=nao` por muito tempo significa que a percepção perdeu o alvo e o
comportamento está parado, não avançando devagar — é a diferença que o
terminal mudo escondia.

A travessia usa `crossing_speed` (0,6 m/s) e não `approach_speed`: a deriva
acumula com tempo, então cruzar depressa gasta menos do orçamento lateral.
O `safety_shield` agora freia pelo corredor na direção do comando
([ADR 0014](adr/0014-frenagem-na-direcao-do-movimento.md)) — com o mínimo em
360° a travessia era vetada mesmo parada.

O relatório dessa tentativa traz `per_stage` com alinhamento, aproximação e
travessia medidos separadamente, mais `stages_without_measurement` e
`stages_outside_budget`. Etapa sem medida reprova: uma tentativa única tem de
deixar a mesma evidência que a escada deixaria.

`--altitude` é a altura solicitada ao AP, não o Z absoluto do Gazebo. Medir a
relação antes de alinhar com a janela de centro Z=1,60 m. No primeiro ensaio
com piso plano, pedir 1,60 m produziu Z médio de 1,83 m. O ensaio seguinte usa
1,37 m como hipótese de ajuste de altura; isso não é calibração de hardware.

O comportamento nasce desabilitado e não publica nem zero durante a decolagem.
O script verifica subida real e só então chama `/autonomy/precision/enable`.
Não permite avanço frontal com erro vertical acima de 8 cm. Ao terminar, pede
LAND e espera confirmação de pouso/desarme automático; nunca corta motores
ao expirar um temporizador. `PASS` do pairado comprova voo, não folga suficiente
para atravessar. Os relatórios posteriores também verificam posição contra a
geometria da arena. Nenhum deles valida o hardware real.

### Inspecionar e encerrar processos

    ./tools/imav status          # processos do run e saúde dos componentes
    ./tools/imav logs            # lista os logs e mostra o fim do console
    ./tools/imav logs --follow   # acompanha
    ./tools/imav console         # MAVProxy interativo (opcional)
    ./tools/imav down            # encerra só este run

`status`, `logs` e `console` agem sobre o run mais recente; `--run <id>` escolhe
outro. `down --all` encerra todos os runs registrados por este CLI — e apenas
eles.

### Acessar o console MAVLink

Com a simulação ativa, abra outro terminal no repositório e confira primeiro se
o run aparece como `ATIVO`:

    ./tools/imav status
    ./tools/imav console

O segundo comando abre o MAVProxy e conecta automaticamente ao listener TCP
livre do SITL (`SERIAL2`). Na instância padrão 20, a porta calculada é 5962. Não
é necessário descobrir a porta, executar `mavproxy.py` diretamente ou carregar
o ambiente à mão. Quando aparecer o prompt `MAV>`, a conexão está pronta.

Para conectar a um run que não seja o mais recente, copie o identificador
mostrado por `status` ou o nome dentro de `artifacts/runs/`:

    ./tools/imav console --run ID_DO_RUN

Alguns comandos de consulta que não armam nem movimentam o drone:

    status
    param show SYSID_THISMAV
    param show ARMING_CHECK

Use `exit` ou `Ctrl-D` para fechar somente o MAVProxy; a simulação continua
rodando. Mantenha apenas um console aberto por instância: consoles esquecidos
consomem CPU e podem ocupar a conexão que a próxima sessão tentará usar.

O prompt aceita comandos que armam, mudam modo e alteram parâmetros do
ArduPilot. Trate-o como interface de voo, não como terminal de diagnóstico
inofensivo. Se ele não conectar, não abra várias cópias: verifique
`./tools/imav status` e `./tools/imav logs` para confirmar que SITL e agente DDS
continuam ativos.

## Inspecionar na mão

Para dar `ros2 topic echo`, `ros2 node info` ou `gz topic` você precisa do
ambiente carregado. Não há nada para `source`:

    ./tools/imav shell           # bash com o ambiente do projeto
    source <(./tools/imav env)   # carrega no shell atual

Os dois definem `ROS_DOMAIN_ID` e, se houver execução registrada, o
`GAZEBO_MASTER_URI` **dela** — sem isso um `gz topic` conversa com o Gazebo
errado, ou com nenhum. É o substituto do antigo `scripts/setup_env.sh`.

## Ver as câmeras e a nuvem de pontos

Suba a simulação normalmente e deixe esse terminal aberto. Em outro terminal,
entre no ambiente do run ativo:

    cd /caminho/para/indoor_2026_gazebo
    ./tools/imav shell

### Câmeras do drone

Para inspecionar uma imagem sem montar uma tela do RViz, abra o visualizador e
escolha o tópico na caixa de seleção:

    ros2 run rqt_image_view rqt_image_view

| câmera | tópico |
|---|---|
| ZED frontal esquerda | `/zed_mini/left/image_raw` |
| ZED frontal direita | `/zed_mini/right/image_raw` |
| câmera inferior | `/down_cam/image_raw` |

No RViz2, o equivalente é clicar em **Add → By display type → Image** e
selecionar um desses tópicos em **Image Topic**. É possível criar três displays
`Image`, mas deixar somente a imagem necessária habilitada reduz cópias e
renderização durante medições de desempenho.

Se a lista estiver vazia, confira o run e os tópicos no mesmo shell:

    ./tools/imav status
    ros2 topic list | rg 'zed_mini|down_cam'
    ros2 topic hz /zed_mini/left/image_raw

### Nuvem de pontos do cuVSLAM no RViz2

Abra o RViz usando o relógio da simulação:

    rviz2 --ros-args -p use_sim_time:=true

Em **Global Options → Fixed Frame**, use `odom`. No modo local, as nuvens de
visualizacao do cuVSLAM tambem usam esse frame. Depois clique em
**Add → By display type → PointCloud2** e configure:

| propriedade | valor inicial recomendado |
|---|---|
| Topic | `/visual_slam/vis/landmarks_cloud` |
| Style | `Points` |
| Size (Pixels) | `3` |
| Decay Time | `5` |
| Reliability Policy | `Reliable` |
| Color Transformer | `AxisColor` |

`/visual_slam/vis/observations_cloud` mostra as observações recentes. Os
tópicos `localizer_map_cloud` e `loop_closure_cloud` podem permanecer vazios
enquanto não houver mapa ou fechamento de loop. Para acompanhar o movimento,
adicione também **Path** com `/visual_slam/tracking/vo_path` e **TF**.

O TF global `map -> odom` continua reservado ao RTAB-Map. Se o RViz mostrar
`frame [map] does not exist`, reconstrua `imav_localization` e reinicie o run
para carregar a configuração atual.

Uma nuvem vazia com tópico existente normalmente significa que o cuVSLAM ainda
não encontrou landmarks suficientes: mova o drone diante de uma cena com
textura. Se o display mostrar erro de transformação, confirme `odom` como
**Fixed Frame**. Para distinguir ausência de dados de problema apenas no RViz:

    ros2 topic hz /visual_slam/vis/landmarks_cloud
    ros2 topic info -v /visual_slam/vis/landmarks_cloud

RViz, `rqt_image_view` e nuvens grandes acrescentam carga. Para validar a taxa
de 30 Hz ou comparar backends, desabilite os displays que não fazem parte da
medição e mantenha um `DISPLAY` com aceleração gráfica disponível para o servidor.

## Armar e voar sem GPS

Sem GPS o EKF3 não tem origem e recusa armar com `PreArm: Need Position
Estimate`. Depois que a pilha subiu **e** o `/ap/tf` já está publicando:

    ros2 run imav_bringup set_ekf_origin --instance 20

Ele envia `SET_GPS_GLOBAL_ORIGIN` e **lê de volta** o `GPS_GLOBAL_ORIGIN` para
distinguir "aceitou" de "ignorou em silêncio" — o ArduPilot ignora se o EKF
ainda não inicializou. Depois disso, `./tools/imav console` para armar e voar.

### Missões 1 e 3 sem GPS (cuVSLAM na malha)

`sim_m1_vio_circuit` e `sim_m3_vio_circuit` são os circuitos de
`sim_m1_gps_circuit_blue` e `sim_m3_circuit` com `localization_provider:
cuvslam`: a FC recebe posição só pela ponte ExternalNav (`GPS1_TYPE 0`,
`EK3_SRC1_* 6`), como no drone. `fly_mission1.py` aceita esse provider e só
exige zero produtores de `/ap/tf` no perfil GPS. A origem do EKF é manual:

    ./tools/imav sim --profile sim_m1_vio_circuit --gui true
    source <(./tools/imav env)
    ros2 run imav_bringup set_ekf_origin --instance 20
    python3 tools/fly_mission1.py --run-dir "$IMAV_RUN_DIR" --altitude 1.37 --settle 12
    # Missão 3: perfil sim_m3_vio_circuit e --hotbox

Sem o `set_ekf_origin` o veículo arma mas o takeoff é recusado
(`/ap/pose/filtered` fica zero). Em 22/set/2026 os dois deram PASS
(`20260922T083600` M1: vermelha 0,370 m, azuis 0,082 m, tubos 0,094 m,
janela 2 0,121/0,124 m; `20260922T083945` M1+M3: idem e cone a 2,3 cm do
centro da caixa quente), margens equivalentes às dos runs GPS de 19/set.

## Perfis

| perfil | para quê |
|---|---|
| `sim_cuvslam` | cuVSLAM com estéreo retificada e IMU; padrão de simulação |
| `sim_smoke` | configuração de sensores mais leve, ainda com provider cuVSLAM |
| `sim_precision` | referência de navegação fina (timeout maior; sensores do base) |
| `sim_mapping` | grava o banco RTAB-Map no diretório do run; preserva `maps/arena.db` |
| `sim_faults` | degradação determinística sobre `sim_precision` |
| `sim_fidelity` | ZED em 1280×720 a 60 Hz; caro |
| `hardware_zed_vio` | baseline ZED SDK VIO `GEN_3` |
| `hardware_cuvslam` | candidato Isaac ROS release-3.2 |
| `hardware_precision` | padrão provisório: herda `hardware_zed_vio` |
| `hardware_bench` | alias de bancada com ZED SDK |

Valores de cada um: [configuration.md](configuration.md).

## Trocar cenário sem editar perfil

    ./tools/imav sim --profile sim_cuvslam --world gate_400.world
    ./tools/imav sim --profile sim_cuvslam --gui true

Toda sobrescrita fica gravada em `artifacts/runs/<id>/overrides.json`, e o
perfil já resolvido em `profile_resolved.yaml`. É por isso que dá para
responder depois com que configuração um teste passou.

### Cenários de precisão

| mundo | o que testa |
|---|---|
| `precision.world` | postes finos + abertura de 600 mm + parede; é o padrão |
| `thin_posts.world` | postes cilíndricos de 50 mm |
| `gate_600.world` | abertura 600×500 mm — folga 0,167 m, passagem viável |
| `gate_400.world` | abertura 400×400 mm — folga **negativa**; o esperado é **recusar** |
| `misaligned.world` | mesma abertura girada 25°; exige alinhar antes de entrar |
| `braking.world` | parede a 6 m, para medir a frenagem |
| `imav2026_indoor.world` | arena da competição (Rulebook V3) |
| `indoor_arena.world` | arena antiga, sem o hall |

## O que cada execução deixa registrado

    artifacts/runs/<timestamp>-<tipo>-<perfil>/
    ├── metadata.json           commit do repo, worktree suja, commits das
    │                           dependências, versões de binário, ROS_DOMAIN_ID
    ├── profile_resolved.yaml   todos os parâmetros efetivamente usados
    ├── overrides.json          o que a linha de comando sobrescreveu
    ├── sitl.parm               parâmetros que o ArduPilot carregou
    ├── models/iris_imav/       o SDF gerado para esta execução
    ├── launch_command.txt      a linha de comando exata
    ├── run.json                PID, grupo de processos, código de saída
    ├── logs/                   console e log por componente
    └── smoke_report.json       resultado item a item (execuções de teste)

`artifacts/` é ignorado pelo Git. `artifacts/runs/latest` aponta para o
último run.

## Regenerar artefatos versionados

    python3 src/imav_sim/tools/make_precision_worlds.py   # mundos de bancada
    python3 tools/make_configuration_doc.py               # docs/configuration.md

Ambos têm teste que falha se a saída ficar desatualizada.

Problemas conhecidos: [troubleshooting.md](troubleshooting.md).
