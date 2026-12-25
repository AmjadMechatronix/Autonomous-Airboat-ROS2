#!/usr/bin/env bash
set -euo pipefail

# Autonomous Airboat - Fast Multi-Mode Stack Launcher
# Modes:
#   --sitl-only      (default) Launch ArduPilot SITL only (fastest Phase 1 test)
#   --sim-gui        Launch Gazebo Harmonic GUI + airboat + bridge + air_thrust_node
#   --sim-headless   Launch Gazebo Harmonic server-only (5-10x faster in VirtualBox)

RUN_MODE="sitl-only"
ESC_MODE="unidir"
MODEL="airboat"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sitl-only)
      RUN_MODE="sitl-only"
      shift
      ;;
    --sim-gui)
      RUN_MODE="sim-gui"
      shift
      ;;
    --sim-headless)
      RUN_MODE="sim-headless"
      shift
      ;;
    --mode)
      if [[ $# -lt 2 ]]; then
        echo "[ERROR] --mode requires an argument: unidir or bidir" >&2
        exit 1
      fi
      ESC_MODE="$2"
      shift 2
      ;;
    --model)
      if [[ $# -lt 2 ]]; then
        echo "[ERROR] --model requires an argument: airboat|airboat_bidir|airboat_lidar|airboat_bidir_lidar" >&2
        exit 1
      fi
      MODEL="$2"
      shift 2
      ;;
    -h|--help)
      echo "Usage: $0 [--sitl-only|--sim-gui|--sim-headless] [--mode unidir|bidir] [--model airboat|airboat_bidir|airboat_lidar|airboat_bidir_lidar]"
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      echo "Usage: $0 [--sitl-only|--sim-gui|--sim-headless] [--mode unidir|bidir] [--model airboat|airboat_bidir|airboat_lidar|airboat_bidir_lidar]" >&2
      exit 1
      ;;
  esac
done

if [[ "$ESC_MODE" != "unidir" && "$ESC_MODE" != "bidir" ]]; then
  echo "[ERROR] Invalid --mode '$ESC_MODE'. Choose 'unidir' or 'bidir'." >&2
  exit 1
fi

case "$MODEL" in
  airboat|airboat_bidir|airboat_lidar|airboat_bidir_lidar) ;;
  *)
    echo "[ERROR] Invalid --model '$MODEL'." >&2
    exit 1
    ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ "$RUN_MODE" == "sitl-only" ]]; then
  echo "[INFO] Launching Phase 1 ArduPilot SITL only (mode=$ESC_MODE)..."
  exec bash "$SCRIPT_DIR/02_run_sitl_phase1.sh" --mode "$ESC_MODE"
fi

# ROS 2 + Gazebo Harmonic modes
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERROR] /opt/ros/humble/setup.bash not found." >&2
  exit 1
fi
if [[ ! -f "$HOME/airboat_ws/install/setup.bash" ]]; then
  echo "[ERROR] $HOME/airboat_ws/install/setup.bash not found. Run scripts/08_install_gz_harmonic_and_ros.sh first." >&2
  exit 1
fi

export GZ_VERSION=harmonic
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
# shellcheck source=/dev/null
source "$HOME/airboat_ws/install/setup.bash"

export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:$REPO_ROOT/ros2_ws/src/airboat_description/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

if [[ "$RUN_MODE" == "sim-gui" ]]; then
  echo "[INFO] Launching Gazebo Harmonic GUI (model=$MODEL)..."
  exec ros2 launch airboat_sim sim.launch.py model:="$MODEL"
fi

# --sim-headless: Gazebo server-only + spawn + ros_gz_bridge + air_thrust_node
SIM_SHARE="$(ros2 pkg prefix airboat_sim)/share/airboat_sim"
DESC_SHARE="$(ros2 pkg prefix airboat_description)/share/airboat_description"
WORLD_FILE="$SIM_SHARE/worlds/hodeidah_winter.sdf"
MODEL_SDF="$DESC_SHARE/models/$MODEL/model.sdf"
BRIDGE_CFG="$SIM_SHARE/config/ros_gz_bridge.yaml"

if [[ ! -f "$WORLD_FILE" || ! -f "$MODEL_SDF" || ! -f "$BRIDGE_CFG" ]]; then
  echo "[ERROR] Missing simulation files under $SIM_SHARE or $DESC_SHARE." >&2
  exit 1
fi

PIDS=()
cleanup() {
  echo ""
  echo "[INFO] Stopping headless Gazebo Harmonic stack..."
  for p in "${PIDS[@]}"; do
    kill -INT -- "-$p" 2>/dev/null || true
  done
  sleep 2
  for p in "${PIDS[@]}"; do
    kill -KILL -- "-$p" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

echo "[INFO] Starting Gazebo Harmonic server-only (headless, model=$MODEL)..."
echo "[INFO] World: $WORLD_FILE"
setsid gz sim -s -r "$WORLD_FILE" &
PIDS+=($!)
sleep 4

echo "[INFO] Spawning model '$MODEL' at z=-0.0445 m..."
ros2 run ros_gz_sim create -file "$MODEL_SDF" -name airboat -z -0.0445

echo "[INFO] Starting ros_gz_bridge parameter_bridge..."
setsid ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$BRIDGE_CFG" &
PIDS+=($!)

echo "[INFO] Starting air_thrust_node.py..."
setsid ros2 run airboat_sim air_thrust_node.py --ros-args -p use_sim_time:=true &
PIDS+=($!)

echo "[READY] Headless simulation running. Press Ctrl+C to stop."
wait
