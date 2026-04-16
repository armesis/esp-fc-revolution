#!/usr/bin/env bash
set -euo pipefail

ORIG_ARGS=("$@")

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/build"
LOG_DIR="${ROOT_DIR}/sim/logs"

WORLD_FILE="sim/model/my_world.sdf"
MODE="qgc"
DO_BUILD=1
CLEAN_OLD=1
GZ_GUI=0

FC_HOST="127.0.0.1"
FC_PORT="14560"
BRIDGE_LOCAL_PORT="14540"
QGC_HOST="127.0.0.1"
QGC_PORT="14660"

RC_THROTTLE="1200"
AUTO_ARM_AFTER="4"

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --mode <qgc|autoarm>      qgc: bridge uses --no-rc (default)
                            autoarm: bridge sends RC and auto-arms
  --world <path>            world file relative to repo root (default: ${WORLD_FILE})
  --fc-port <port>          SITL UDP bind port for MAVLink (default: ${FC_PORT})
  --bridge-port <port>      bridge local UDP port (default: ${BRIDGE_LOCAL_PORT})
  --qgc-port <port>         QGC UDP listen/bind port (default: ${QGC_PORT})
  --fc-host <ip>            SITL host for bridge output (default: ${FC_HOST})
  --rc-throttle <us>        autoarm mode throttle (default: ${RC_THROTTLE})
  --auto-arm-after <sec>    autoarm delay (default: ${AUTO_ARM_AFTER})
  --no-build                skip CMake build
  --no-clean                do not kill old gz/sitl/bridge processes
  --gui                     launch Gazebo with GUI (default: headless server)
  --help

Examples:
  $(basename "$0")
  $(basename "$0") --mode autoarm --rc-throttle 1300 --auto-arm-after 5
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      MODE="${2:-}"; shift 2 ;;
    --world)
      WORLD_FILE="${2:-}"; shift 2 ;;
    --fc-port)
      FC_PORT="${2:-}"; shift 2 ;;
    --bridge-port)
      BRIDGE_LOCAL_PORT="${2:-}"; shift 2 ;;
    --qgc-port)
      QGC_PORT="${2:-}"; shift 2 ;;
    --fc-host)
      FC_HOST="${2:-}"; shift 2 ;;
    --rc-throttle)
      RC_THROTTLE="${2:-}"; shift 2 ;;
    --auto-arm-after)
      AUTO_ARM_AFTER="${2:-}"; shift 2 ;;
    --no-build)
      DO_BUILD=0; shift ;;
    --no-clean)
      CLEAN_OLD=0; shift ;;
    --gui)
      GZ_GUI=1; shift ;;
    --help|-h)
      usage; exit 0 ;;
    *)
      echo "Unknown option: $1" >&2
      usage
      exit 1 ;;
  esac
done

if [[ "${MODE}" != "qgc" && "${MODE}" != "autoarm" ]]; then
  echo "Invalid --mode: ${MODE}. Expected qgc or autoarm." >&2
  exit 1
fi

if [[ ! -f "${ROOT_DIR}/${WORLD_FILE}" ]]; then
  echo "World file not found: ${ROOT_DIR}/${WORLD_FILE}" >&2
  exit 1
fi

if ! command -v gz >/dev/null 2>&1; then
  echo "'gz' not found in PATH." >&2
  exit 1
fi

if [[ ${DO_BUILD} -eq 1 ]]; then
  if ! command -v cmake >/dev/null 2>&1; then
    echo "'cmake' not found in PATH." >&2
    exit 1
  fi
fi

if [[ ${CLEAN_OLD} -eq 1 ]]; then
  pkill -f '/build/espfc_sitl' || true
  pkill -f '/build/espfc_gz_bridge' || true
  pkill -f 'gz sim' || true
  sleep 0.5
fi

if [[ ${DO_BUILD} -eq 1 ]]; then
  if [[ ! -f "${BUILD_DIR}/CMakeCache.txt" ]]; then
    cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release
  fi
  cmake --build "${BUILD_DIR}" -j
fi

if [[ ! -x "${BUILD_DIR}/espfc_sitl" || ! -x "${BUILD_DIR}/espfc_gz_bridge" ]]; then
  echo "Missing executables in ${BUILD_DIR}. Build first or remove --no-build." >&2
  exit 1
fi

mkdir -p "${LOG_DIR}"
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_LOG_DIR="${LOG_DIR}/${STAMP}"
mkdir -p "${RUN_LOG_DIR}"

if [[ -n "${GZ_SIM_RESOURCE_PATH:-}" ]]; then
  export GZ_SIM_RESOURCE_PATH="${ROOT_DIR}/sim:${GZ_SIM_RESOURCE_PATH}"
else
  export GZ_SIM_RESOURCE_PATH="${ROOT_DIR}/sim"
fi

echo "Launching with mode=${MODE}"
echo "  world: ${WORLD_FILE}"
echo "  gazebo: $(if [[ ${GZ_GUI} -eq 1 ]]; then echo 'GUI'; else echo 'headless (use --gui for 3D view)'; fi)"
echo "  MAVLink UDP: bridge ${BRIDGE_LOCAL_PORT} -> ${FC_HOST}:${FC_PORT}"
echo "  MAVLink UDP: SITL tx -> QGC ${QGC_HOST}:${QGC_PORT}"
echo "  logs: ${RUN_LOG_DIR}"

ESPFC_SITL_UDP_BIND="${FC_PORT}" \
ESPFC_SITL_UDP_REMOTE_HOST="${QGC_HOST}" \
ESPFC_SITL_UDP_REMOTE_PORT="${QGC_PORT}" \
"${BUILD_DIR}/espfc_sitl" \
  >"${RUN_LOG_DIR}/sitl.log" 2>&1 &
SITL_PID=$!

sleep 0.5
if ! kill -0 "${SITL_PID}" >/dev/null 2>&1; then
  echo "espfc_sitl failed to start. See ${RUN_LOG_DIR}/sitl.log" >&2
  exit 1
fi

BRIDGE_ARGS=(
  --fc-host "${FC_HOST}"
  --fc-port "${FC_PORT}"
  --local-port "${BRIDGE_LOCAL_PORT}"
)
if [[ "${MODE}" == "qgc" ]]; then
  BRIDGE_ARGS+=(--no-rc)
else
  BRIDGE_ARGS+=(--rc-throttle "${RC_THROTTLE}" --auto-arm-after "${AUTO_ARM_AFTER}")
fi

"${BUILD_DIR}/espfc_gz_bridge" "${BRIDGE_ARGS[@]}" \
  >"${RUN_LOG_DIR}/bridge.log" 2>&1 &
BRIDGE_PID=$!

sleep 0.5
if ! kill -0 "${BRIDGE_PID}" >/dev/null 2>&1; then
  echo "espfc_gz_bridge failed to start. See ${RUN_LOG_DIR}/bridge.log" >&2
  kill "${SITL_PID}" >/dev/null 2>&1 || true
  exit 1
fi

GZ_ARGS=(-r "${WORLD_FILE}")
if [[ ${GZ_GUI} -eq 0 ]]; then
  GZ_ARGS+=(-s)    # server-only: physics without GUI (avoids rendering crashes)
fi

(
  cd "${ROOT_DIR}"
  gz sim "${GZ_ARGS[@]}" >"${RUN_LOG_DIR}/gazebo.log" 2>&1
) &
GZ_PID=$!

sleep 1
if ! kill -0 "${GZ_PID}" >/dev/null 2>&1; then
  echo "gz sim failed to start. See ${RUN_LOG_DIR}/gazebo.log" >&2
  kill "${BRIDGE_PID}" >/dev/null 2>&1 || true
  kill "${SITL_PID}" >/dev/null 2>&1 || true
  exit 1
fi

cleanup() {
  kill "${GZ_PID}" >/dev/null 2>&1 || true
  kill "${BRIDGE_PID}" >/dev/null 2>&1 || true
  kill "${SITL_PID}" >/dev/null 2>&1 || true
  wait "${GZ_PID}" >/dev/null 2>&1 || true
  wait "${BRIDGE_PID}" >/dev/null 2>&1 || true
  wait "${SITL_PID}" >/dev/null 2>&1 || true
}
trap cleanup INT TERM EXIT

echo
echo "Started:"
echo "  SITL   pid=${SITL_PID}"
echo "  Bridge pid=${BRIDGE_PID}"
echo "  Gazebo pid=${GZ_PID}"
echo
echo "QGC:"
echo "  Configure UDP link listen/bind port ${QGC_PORT}."
echo "  SITL listens on ${FC_PORT}; QGC should not bind ${FC_PORT}."
if [[ "${MODE}" == "qgc" ]]; then
  echo "  Bridge RC is disabled (--no-rc), so QGC/joystick owns control input."
else
  echo "  Bridge RC auto-arm is active."
fi
echo
echo "Live logs:"
echo "  tail -f ${RUN_LOG_DIR}/sitl.log ${RUN_LOG_DIR}/bridge.log ${RUN_LOG_DIR}/gazebo.log"
echo
echo "Press Ctrl+C to stop all, or Ctrl+R to restart."

while true; do
  if ! read -r -s -n 1 -t 1 key; then
    # if read fails with EOF/error (exit code <= 128, typical timeout is >128)
    if [[ $? -le 128 ]]; then
      sleep 1
    fi
  else
    if [[ "$key" == $'\x12' ]]; then
      echo
      echo "Restarting..."
      cleanup
      trap - INT TERM EXIT
      exec "$0" "${ORIG_ARGS[@]}"
    fi
  fi
  if ! kill -0 "${GZ_PID}" 2>/dev/null; then
    break
  fi
done

wait "${GZ_PID}" || true
