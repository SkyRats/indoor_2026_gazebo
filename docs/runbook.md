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

`status` e `logs` agem sobre o run mais recente; `--run <id>` escolhe outro.
`down --all` encerra todos os runs registrados por este CLI — e apenas eles.

## Inspecionar na mão

Para dar `ros2 topic echo`, `ros2 node info` ou `gz topic` você precisa do
ambiente carregado. Não há nada para `source`:

    ./tools/imav shell           # bash com o ambiente do projeto
    source <(./tools/imav env)   # carrega no shell atual

Os dois definem `ROS_DOMAIN_ID` e, se houver execução registrada, o
`GAZEBO_MASTER_URI` **dela** — sem isso um `gz topic` conversa com o Gazebo
errado, ou com nenhum. É o substituto do antigo `scripts/setup_env.sh`.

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
