#!/usr/bin/env bash
# Sobe o Gazebo com a arena, publicando /clock para o ROS.
#
#   scripts/run_gazebo.sh                 # arena oficial IMAV 2026
#   scripts/run_gazebo.sh training        # arena de treino (portal vermelho/azul)
#
# POR QUE ESTE SCRIPT EXISTE, E NAO SO `gazebo world.world`:
#
# O `-s libgazebo_ros_init.so` publica o topico /clock (tempo de simulacao).
# Sem ele, TODO no rodando com use_sim_time:=true fica com o relogio congelado
# e NENHUM TIMER DISPARA. A falha e silenciosa e enganosa: nos que so reagem a
# callback de subscricao continuam funcionando normalmente, entao parece que
# tudo esta no ar. Foi assim que o no de travessia ficou parado sem erro
# nenhum (o tick() nunca rodava) e o RTAB-Map parou de emitir odometria.
#
# Ele NAO pode entrar como <plugin> no world.sdf: o Gazebo recusa com
# "World is attempting to load a plugin, but detected an incorrect plugin
# type" — e um system plugin, so entra por linha de comando.
set -euo pipefail

RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MUNDO="${RAIZ}/worlds/imav2026_indoor.world"
if [ "${1:-}" = "training" ]; then
  MUNDO="${RAIZ}/worlds/indoor_arena.world"
  shift
fi
[ -f "${MUNDO}" ] || { echo "mundo nao encontrado: ${MUNDO}" >&2; exit 1; }

# libgazebo_ros_factory.so tambem entra: permite spawnar modelos via servico
# ROS, util para colocar alvos de missao sem reiniciar a simulacao.
# NOTA sobre o /clock: sai a 10 Hz de tempo de simulacao (com RTF<1, ~7 Hz de
# relogio de parede). Com sensores a 30 Hz a imagem cai entre dois ticks e o
# RTAB-Map reporta "delay" NEGATIVO — o stamp fica a frente do relogio do no.
# Subir isso NAO da pela linha de comando: o Gazebo trata o argumento extra
# como arquivo de log ("Invalid logfile [publish_rate:=250.0]"), e passar antes
# do mundo colide com o -p de pause do proprio Gazebo. O plugin tambem le o
# parametro so na partida, entao `ros2 param set /gazebo publish_rate` nao
# adianta. Se um dia isso precisar mesmo subir, o caminho e a launch do
# gazebo_ros (gzserver.launch.py) em vez do binario cru.
exec gazebo --verbose \
  -s libgazebo_ros_init.so \
  -s libgazebo_ros_factory.so \
  "${MUNDO}" "$@"
