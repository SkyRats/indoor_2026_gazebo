#!/usr/bin/env bash
# Sobe o SITL do ArduCopter ligado ao Gazebo, com os parametros deste repo.
#
#   scripts/run_sitl.sh              # perfil normal
#   scripts/run_sitl.sh --bad-tune   # perfil de drone mal calibrado
#
# Precisa de um terminal interativo: o MAVProxy sai na hora se nao tiver TTY.
#
# Por que existe: o comando tem tres detalhes que, esquecidos, custam tempo —
# o --enable-DDS (sem ele o build do ArduPilot fica inconsistente e quebra no
# link), o -w (limpa parametros antigos antes de carregar o arquivo) e o
# --add-param-file. Ver secao 3 do TUTORIAL_LAUNCH.md.
set -euo pipefail

RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${ARDUPILOT_DIR:=$HOME/ardupilot}"

PARM="${RAIZ}/config/ek3_external_nav.parm"
if [ "${1:-}" = "--bad-tune" ]; then
  PARM="${RAIZ}/config/bad_tune.parm"
  shift
fi

[ -d "${ARDUPILOT_DIR}" ] || { echo "ArduPilot nao encontrado em ${ARDUPILOT_DIR}" >&2; exit 1; }
[ -f "${PARM}" ] || { echo "arquivo de parametros nao encontrado: ${PARM}" >&2; exit 1; }

if ! pgrep -x gzserver >/dev/null 2>&1; then
  echo "aviso: gzserver nao esta rodando — suba o Gazebo antes (Terminal 1)" >&2
fi
if ! pgrep -x MicroXRCEAgent >/dev/null 2>&1; then
  echo "aviso: MicroXRCEAgent nao esta rodando — o DDS nao vai conectar" >&2
fi

cd "${ARDUPILOT_DIR}"
exec Tools/autotest/sim_vehicle.py \
  -v ArduCopter \
  -f gazebo-iris \
  -w \
  --console \
  --enable-DDS \
  --add-param-file="${PARM}" \
  "$@"
