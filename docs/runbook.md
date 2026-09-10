# Runbook

Os comandos do dia a dia. Instalação inicial: [setup.md](setup.md).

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
medição e mantenha a GUI do Gazebo aberta para preservar a aceleração gráfica.

## Armar e voar sem GPS

Sem GPS o EKF3 não tem origem e recusa armar com `PreArm: Need Position
Estimate`. Depois que a pilha subiu **e** o `/ap/tf` já está publicando:

    ros2 run imav_bringup set_ekf_origin --instance 20

Ele envia `SET_GPS_GLOBAL_ORIGIN` e **lê de volta** o `GPS_GLOBAL_ORIGIN` para
distinguir "aceitou" de "ignorou em silêncio" — o ArduPilot ignora se o EKF
ainda não inicializou. Depois disso, `./tools/imav console` para armar e voar.

## Perfis

| perfil | para quê |
|---|---|
| `sim_cuvslam` | cuVSLAM com estéreo retificada e IMU; padrão de simulação |
| `sim_smoke` | configuração de sensores mais leve, ainda com provider cuVSLAM |
| `sim_precision` | referência de navegação fina (LiDAR 0,25°, 20 Hz) |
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
