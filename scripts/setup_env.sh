# Ambiente do indoor_2026_gazebo. Use com "source", nao execute.
#
#   source scripts/setup_env.sh
#
# Isto existe porque, ate agora, essas variaveis viviam so no ~/.bashrc de uma
# maquina: quem clonasse o repo do zero subia o Gazebo sem achar os modelos, as
# texturas nem os plugins, e sem mensagem util. Aqui elas ficam versionadas.
#
# Dependencias externas (ArduPilot, ardupilot_gazebo, Micro-XRCE-DDS) continuam
# fora do repo de proposito — sao arvores grandes de terceiros. O caminho delas
# e configuravel; a instalacao esta na secao 2 do TUTORIAL_LAUNCH.md.
#
#   ARDUPILOT_DIR         padrao ~/ardupilot
#   ARDUPILOT_GAZEBO_DIR  padrao ~/ardupilot_gazebo
#   MICROXRCEDDSGEN_DIR   padrao ~/Micro-XRCE-DDS-Gen
#   ROS_DISTRO            padrao humble

# raiz do repo a partir do proprio script, seja qual for o diretorio atual
if [ -n "${BASH_SOURCE[0]}" ]; then
  _IND_SCRIPT="${BASH_SOURCE[0]}"
else
  _IND_SCRIPT="$0"
fi
if [ "${_IND_SCRIPT}" = "$0" ] && [ "${0##*/}" = "setup_env.sh" ]; then
  echo "setup_env.sh precisa ser 'source'ado, nao executado:" >&2
  echo "  source scripts/setup_env.sh" >&2
  exit 1
fi
IND_ROOT="$(cd "$(dirname "${_IND_SCRIPT}")/.." && pwd)"
unset _IND_SCRIPT

: "${ROS_DISTRO:=humble}"
: "${ARDUPILOT_DIR:=$HOME/ardupilot}"
: "${ARDUPILOT_GAZEBO_DIR:=$HOME/ardupilot_gazebo}"
: "${MICROXRCEDDSGEN_DIR:=$HOME/Micro-XRCE-DDS-Gen}"

_ind_aviso() { echo "  [setup_env] aviso: $*" >&2; }

# remove entradas vazias e repetidas de uma lista separada por ":" — o
# setup.sh do Gazebo ja define as variaveis, e concatenar cegamente deixa
# duplicata e um ":" solto no fim
_ind_limpa() {
  echo "$1" | tr ':' '\n' | awk 'NF && !vistos[$0]++' | paste -sd:
}

# ---- ROS 2 ----
if [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
else
  _ind_aviso "ROS 2 ${ROS_DISTRO} nao encontrado em /opt/ros/${ROS_DISTRO}"
fi

# ---- workspace deste repo (so existe depois do colcon build) ----
if [ -f "${IND_ROOT}/install/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "${IND_ROOT}/install/setup.bash"
else
  _ind_aviso "install/ ausente — rode 'colcon build' na raiz do repo"
fi

# ---- Gazebo Classic ----
if [ -f /usr/share/gazebo/setup.sh ]; then
  # shellcheck disable=SC1091
  source /usr/share/gazebo/setup.sh
else
  _ind_aviso "Gazebo Classic nao encontrado (/usr/share/gazebo/setup.sh)"
fi

# Modelos: os do proprio repo, os do ardupilot_gazebo (iris_with_standoffs) e
# os que vem com o Gazebo. Sem o do repo, o mundo nao acha a arena, o hall nem
# a plataforma de pouso.
export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:${ARDUPILOT_GAZEBO_DIR}/models:${IND_ROOT}/models${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
export GAZEBO_RESOURCE_PATH="${ARDUPILOT_GAZEBO_DIR}/worlds:${IND_ROOT}/worlds${GAZEBO_RESOURCE_PATH:+:${GAZEBO_RESOURCE_PATH}}"
# /opt/ros/*/lib traz os plugins do gazebo_ros (camera etc.). O plugin da
# plataforma movel entra sozinho pelo env-hook do imav_gazebo_plugins, ja
# carregado pelo install/setup.bash acima.
export GAZEBO_PLUGIN_PATH="/opt/ros/${ROS_DISTRO}/lib${GAZEBO_PLUGIN_PATH:+:${GAZEBO_PLUGIN_PATH}}"

GAZEBO_MODEL_PATH="$(_ind_limpa "${GAZEBO_MODEL_PATH}")"
GAZEBO_RESOURCE_PATH="$(_ind_limpa "${GAZEBO_RESOURCE_PATH}")"
GAZEBO_PLUGIN_PATH="$(_ind_limpa "${GAZEBO_PLUGIN_PATH}")"
export GAZEBO_MODEL_PATH GAZEBO_RESOURCE_PATH GAZEBO_PLUGIN_PATH

# ---- Micro XRCE-DDS (gerador, usado ao compilar o ArduPilot com --enable-DDS) ----
if [ -d "${MICROXRCEDDSGEN_DIR}/scripts" ]; then
  export PATH="${MICROXRCEDDSGEN_DIR}/scripts:${PATH}"
else
  _ind_aviso "microxrceddsgen nao encontrado em ${MICROXRCEDDSGEN_DIR} (veja secao 2.2 do tutorial)"
fi

# ---- ROS 2 domain: precisa ser igual em TODO terminal, senao os nos nao se veem ----
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# ---- checagens que costumam morder ----
[ -d "${ARDUPILOT_DIR}" ] || _ind_aviso "ArduPilot nao encontrado em ${ARDUPILOT_DIR}"
[ -d "${ARDUPILOT_GAZEBO_DIR}/models/iris_with_standoffs" ] || \
  _ind_aviso "ardupilot_gazebo sem iris_with_standoffs em ${ARDUPILOT_GAZEBO_DIR} — o drone nao vai carregar"
command -v MicroXRCEAgent >/dev/null 2>&1 || \
  _ind_aviso "MicroXRCEAgent nao esta no PATH (veja secao 2.3 do tutorial)"

unset -f _ind_aviso _ind_limpa
export INDOOR_2026_ROOT="${IND_ROOT}"
