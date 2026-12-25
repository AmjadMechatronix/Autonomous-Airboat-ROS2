#!/usr/bin/env bash
set -euo pipefail

MODE="unidir"   # AIR 40A is forward-only
GZ_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      if [[ $# -lt 2 ]]; then
        echo "[ERROR] --mode requires an argument: bidir or unidir" >&2
        exit 1
      fi
      MODE="$2"
      shift 2
      ;;
    --gazebo)
      GZ_ARGS=(--model JSON)   # physics from Gazebo (ardupilot_gazebo)
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [--mode unidir|bidir] [--gazebo]"
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      echo "Usage: $0 [--mode bidir|unidir]" >&2
      exit 1
      ;;
  esac
done

if [[ "$MODE" != "bidir" && "$MODE" != "unidir" ]]; then
  echo "[ERROR] Invalid mode '$MODE'. Choose 'bidir' or 'unidir'." >&2
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
PARM_FILE="$REPO_ROOT/config/airboat_${MODE}.parm"

if [[ ! -f "$PARM_FILE" ]]; then
  echo "[ERROR] Parameter file not found: $PARM_FILE" >&2
  exit 1
fi

if [[ ! -d "$HOME/ardupilot/Rover" ]]; then
  echo "[ERROR] $HOME/ardupilot/Rover not found. Run scripts/01_setup_ubuntu_stack.sh first." >&2
  exit 1
fi

echo "[INFO] Starting ArduPilot Rover/Boat SITL (mode=$MODE)"
echo "[INFO] Parameter file: $PARM_FILE"
echo "[INFO] MAVLink outputs: udp:127.0.0.1:14550 (GCS/MAVProxy), udp:127.0.0.1:14540 (MAVROS2)"

export PATH="$HOME/.local/bin:$HOME/ardupilot/Tools/autotest:$PATH"
cd "$HOME/ardupilot/Rover"
exec "$HOME/ardupilot/Tools/autotest/sim_vehicle.py" \
  -v Rover \
  -f rover-skid \
  ${GZ_ARGS[@]+"${GZ_ARGS[@]}"} \
  --add-param-file="$PARM_FILE" \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14540 \
  --console \
  --map
