# Instalação

Feita **uma vez** por máquina. O dia a dia está em [runbook.md](runbook.md).

## O que precisa existir antes

| item | versão fixada | como confirmar |
|---|---|---|
| Ubuntu | 22.04 | `lsb_release -d` |
| ROS 2 | Humble | `ls /opt/ros/humble` |
| Gazebo Classic | 11 | `gzserver --version` |
| Isaac ROS Visual SLAM + Image Proc | release-3.2, somente perfil cuVSLAM | `ros2 pkg prefix isaac_ros_visual_slam && ros2 pkg prefix isaac_ros_image_proc` |
| ZED SDK + wrapper | SDK 5.2.x + wrapper v5.2.2, somente hardware | `ros2 pkg prefix zed_wrapper` |
| RTAB-Map ROS | opcional para mapping/baseline legacy | `ros2 pkg prefix rtabmap_slam` |
| MicroXRCEAgent | binário no PATH ou apontado por `MICROXRCEAGENT_BIN` | `MicroXRCEAgent -h` |

As versões exatas conferidas nesta máquina estão em
[`dependencies/versions.yaml`](../dependencies/versions.yaml).

## 1. Dependências externas

ArduPilot, ardupilot_gazebo, Micro-XRCE-DDS-Gen, Micro-XRCE-DDS-Agent,
Isaac ROS e zed-ros2-wrapper **não
moram neste repositório** ([ADR 0001](adr/0001-dependencias-externas-fora-do-repo.md)).
Ficam num diretório à parte, com os commits fixados em
[`dependencies/imav.repos`](../dependencies/imav.repos).

Se você ainda não tem nenhum deles:

    ./tools/imav bootstrap

Isso clona o que **falta** em `${IMAV_DEPS_ROOT:-~/imav2026_deps}` e faz
`git switch --detach` no commit fixado. Uma árvore que já existe é deixada
intacta — o comando nunca move, apaga nem troca o branch de nada seu.

**Antes de compilar, confira se já não está pronto:**

    ./tools/imav doctor --profile sim_cuvslam

Se ele já diz `binário arducopter compilado` e `libArduPilotPlugin.so
compilado`, **pule esta seção** — uma instalação anterior sua já serve, e
recompilar leva dezenas de minutos à toa.

A compilação continua manual, porque é onde as escolhas locais entram. As
variáveis abaixo **não existem num shell comum** — quem as carrega é o
`./tools/imav`. Carregue-as antes, ou troque por caminhos explícitos:

    source <(./tools/imav env)      # define ARDUPILOT_DIR e companhia

    # ArduPilot SITL
    cd "${ARDUPILOT_DIR:?rode antes: source <(./tools/imav env)}" \
      && ./waf configure --board sitl --enable-DDS && ./waf copter

    # plugin do Gazebo
    cd "${ARDUPILOT_GAZEBO_DIR:?rode antes: source <(./tools/imav env)}" \
      && mkdir -p build && cd build && cmake .. && make -j4

    # agente DDS
    cd "${IMAV_DEPS_ROOT:-$HOME/imav2026_deps}/Micro-XRCE-DDS-Agent" \
      && mkdir -p build && cd build \
      && cmake .. && make && sudo make install && sudo ldconfig

O `:?` não é enfeite. Sem o `source`, a variável fica vazia e o shell **não
avisa**: `cd "$VAZIA"` não sai do lugar e `cd $VAZIA` vai para o `$HOME`. Nos
dois casos o build roda no diretório errado e a mensagem de erro fala de
`CMakeLists.txt` ou de `./waf`, nunca da variável. Com `:?`, o shell aborta
dizendo o que fazer.

### Duas árvores do ArduPilot

O `bootstrap` clona em `$IMAV_DEPS_ROOT`, mas o que a pilha usa é o que estiver
em `ARDUPILOT_DIR`. Se você já tinha ArduPilot em `~/ardupilot`, as duas árvores
passam a existir e **só a do `local.env` é usada** — compilar a outra não tem
efeito nenhum. O `doctor` avisa quando isso acontece.

## 2. Apontar o projeto para elas

    cp -n config/local.env.example config/local.env
    ${EDITOR:-nano} config/local.env

O `-n` é deliberado: sem ele, repetir a linha depois de já ter configurado
apaga o que você ajustou e faz a pilha apontar para árvores não compiladas. E
`${EDITOR:-nano}` porque com `$EDITOR` vazio o shell tenta *executar* o arquivo
e responde `Permission denied` — sem dizer que a cópia já aconteceu.

`config/local.env` **não é versionado** e é o único lugar com caminho de
máquina. Se você já tinha ArduPilot em `~/ardupilot`, aponte para lá — não é
preciso mover nada.

| variável | para quê |
|---|---|
| `ARDUPILOT_DIR` | `Tools/autotest/sim_vehicle.py` e o binário SITL |
| `ARDUPILOT_GAZEBO_DIR` | `build/libArduPilotPlugin.so` e os modelos |
| `MICROXRCEDDSGEN_DIR` | só para regerar as mensagens do AP_DDS |
| `MICROXRCEAGENT_BIN` | binário do agente |
| `ROS_DISTRO` | `humble` |
| `ROS_DOMAIN_ID` | isola esta pilha de outra sessão ROS na mesma rede |
| `DISPLAY` | opcional; **as câmeras do Gazebo só renderizam com um X ativo** |

**Nada disso vai para o `~/.bashrc`.** O `./tools/imav` carrega o
`config/local.env`, o ROS e o overlay do workspace sozinho. Se você tem
sobras de configuração deste projeto no `.bashrc` de antes da migração, pode
tirar — ver [migration.md](migration.md).

## 3. Compilar e conferir

    ./tools/imav build
    ./tools/imav doctor --profile sim_cuvslam

O `doctor` verifica binários, caminhos, commits das dependências contra o
`versions.yaml`, provider selecionado, mapa, workspace compilado, validade de
todos os perfis e se as portas do perfil estão livres. Ele separa impeditivo
de aviso: sem `DISPLAY`, por exemplo, ele avisa que a checagem de câmeras do
smoke test vai falhar, mas não bloqueia.

## 4. Verificar de ponta a ponta

    ./tools/imav test smoke --profile sim_cuvslam

Sobe Gazebo, SITL, agente DDS, localização e a cadeia de comando sem
interface, verifica cada componente, derrota tudo e devolve código de saída.
O relatório fica em `artifacts/runs/<id>/smoke_report.json`.

## Jetson e VIO

O hardware informado é uma Jetson Orin Nano 8 GB. Na própria Jetson, rode:

```bash
./tools/imav doctor --profile hardware_zed_vio
./tools/imav doctor --profile hardware_cuvslam
```

O comando registra modelo, RAM, JetPack/L4T, ZED SDK e wrapper. O perfil
`hardware_cuvslam` exige ROS 2 Humble e aceita somente L4T 36.4/36.5, que
correspondem a JetPack 6.1/6.2. Não instale releases para Jazzy/JetPack 7.
`hardware_zed_vio` usa `GEN_3`; quando `hardware_cuvslam` está ativo, o wrapper
ZED publica imagens e IMU com positional tracking desabilitado.

Isaac ROS tem várias dependências CUDA/NITROS. O `bootstrap` registra o pin,
mas só clona os repositórios opcionais com `bootstrap --with-vio` e não tenta
instalar essa pilha pesada automaticamente. Siga a documentação
oficial da release-3.2 e confirme depois com `doctor`.

## Atualizar uma dependência

1. mudar o commit em `dependencies/versions.yaml` **e** em `dependencies/imav.repos`;
2. no diretório da dependência, `git fetch && git switch --detach <commit>`, e recompilar;
3. `./tools/imav doctor` — ele compara o commit real com o fixado;
4. `./tools/imav test smoke` antes de considerar a atualização boa.

Para `vendor/ardupilot_msgs` o procedimento é outro, e está em
[`vendor/ardupilot_msgs/UPSTREAM.md`](../vendor/ardupilot_msgs/UPSTREAM.md).
Aquele diretório é cópia de upstream e **não se edita à mão**.
