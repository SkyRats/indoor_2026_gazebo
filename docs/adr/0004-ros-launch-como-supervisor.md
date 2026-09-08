# ADR 0004 — ROS launch é o supervisor de processos

**Status:** aceito · **Contexto:** fundação IMAV 2026

## Problema

Subir o sistema exigia cinco terminais. Derrubar exigia `pkill`, que numa
máquina compartilhada mata a sessão de outra pessoa. Sincronização era `sleep`
— lento quando dava certo, e falho na máquina carregada.

## Decisão

`imav_bringup/sim.launch.py` é o único dono da composição, e `./tools/imav sim`
é um invólucro dele.

**Sequenciamento por condição observável, não por tempo.** Os portões são nós
`wait_for` que esperam um tópico aparecer e saem com código de saída; o
`OnProcessExit` decide seguir em frente ou derrubar a pilha. O SITL só começa
quando `/clock` existe, porque antes disso o plugin do Gazebo não tem com quem
falar.

**Morte de processo crítico derruba tudo.** Gazebo ou agente DDS que terminam
emitem `Shutdown`. Um Gazebo vivo com SITL morto parece saudável e é pior que
nada de pé.

**Encerramento por grupo de processos.** Cada execução roda no próprio grupo,
registrado em `run.json`. `Ctrl-C` e `imav down` sinalizam **só esse grupo**,
escalando `SIGINT` → `SIGTERM` → `SIGKILL`, e conferem que não sobrou nada.
Não há `pkill` em lugar nenhum do CLI.

## Detalhe que custou caro

O SITL é iniciado com `DISPLAY` vazio de propósito. Com `DISPLAY`, o
`run_in_terminal_window.sh` do ArduPilot abre um `xterm` e o `arducopter` vira
filho **do xterm**, num grupo diferente — sobreviveria ao encerramento.

## Consequências

- Um comando sobe tudo; `Ctrl-C` derruba tudo.
- Execuções paralelas são possíveis mudando `instance`, `dds_port` e
  `gazebo_port` — as três, porque o SITL soma `10 × instance` às suas portas.
- Uma sessão manual de outra pessoa na mesma máquina não é afetada.
