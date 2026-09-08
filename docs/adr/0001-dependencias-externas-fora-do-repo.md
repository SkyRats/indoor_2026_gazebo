# ADR 0001 — Dependências externas ficam fora do repositório

**Status:** aceito · **Contexto:** fundação IMAV 2026

## Problema

ArduPilot, `ardupilot_gazebo`, Micro-XRCE-DDS-Gen e Micro-XRCE-DDS-Agent estavam
em pastas diferentes do `$HOME`, e o caminho de cada uma dependia de como o
terminal do operador estava configurado. Uma sessão que funcionava e outra que
não, na mesma máquina, com a mesma árvore de código.

## Decisão

Elas continuam fora deste repositório. O que entra aqui é:

- `dependencies/versions.yaml` e `dependencies/imav.repos` — repositório, commit
  e finalidade de cada uma;
- `config/local.env` — onde estão nesta máquina, **não versionado**;
- `config/local.env.example` — o modelo, versionado.

`./tools/imav bootstrap` clona o que falta em `$IMAV_DEPS_ROOT` no commit
fixado com `git switch --detach`, e **não toca em árvore existente**. `./tools/imav doctor` compara o
commit real com o fixado e avisa quando divergem.

## Por que não vendorizar

O ArduPilot sozinho tem submódulos e um sistema de build próprio; copiá-lo para
cá multiplicaria o tamanho do repositório e criaria um fork que ninguém
manteria. O que se quer é reprodutibilidade — e um commit fixado com verificação
automática dá isso sem o fork.

## Consequências

- Instalação exige um passo de compilação manual das dependências
  ([setup.md](../setup.md)).
- Uma instalação pré-existente continua valendo: basta apontar o `local.env`.
- Nenhuma configuração deste projeto precisa ir para o `~/.bashrc`.

**Exceção:** `vendor/ardupilot_msgs` **é** copiado, porque é gerado a partir do
ArduPilot e precisa estar disponível no `colcon build`. Tratado como upstream,
com procedimento próprio em `vendor/ardupilot_msgs/UPSTREAM.md`.
