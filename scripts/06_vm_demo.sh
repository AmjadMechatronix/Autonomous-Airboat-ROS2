#!/usr/bin/env bash
# Build into ~/airboat_ws and run the closed-loop demo with what the VM already has
# (ROS 2 Humble + Gazebo Classic 11). Installs nothing. Usage: 06_vm_demo.sh [seconds] [--headless]
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SECONDS_TO_RUN="${1:-150}"
WS="$HOME/airboat_ws"
source /opt/ros/humble/setup.bash
mkdir -p "$WS" "$REPO/logs"
cd "$WS" || exit 1
colcon build --base-paths "$REPO/ros2_ws/src" \
  --packages-select airboat_description airboat_sim airboat_control airboat_navigation || exit 1
source "$WS/install/setup.bash"

RESULT="$REPO/logs/vm_demo_result.txt"
: > "$RESULT"
PIDS=()
# Each program runs in its own process group (setsid) so that children die with it.
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null; done; sleep 4
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
}
trap cleanup EXIT

# leftovers of an earlier run of THIS demo only
OURS='airboat_control/(control_node|sim3dof_node)\.py|airboat_navigation/navigator_node\.py|demo_classic\.world'
pkill -INT -f "$OURS" 2>/dev/null && sleep 4
pkill -KILL -f "$OURS" 2>/dev/null
if pgrep -x gzserver >/dev/null; then
  echo "[ERROR] another Gazebo server is running; close it first:"; pgrep -af 'gzserver|gzclient'; exit 1
fi

WORLD="$REPO/ros2_ws/src/airboat_sim/worlds/demo_classic.world"
GZ=gazebo; [[ "${2:-}" == "--headless" ]] && GZ=gzserver
setsid "$GZ" --verbose "$WORLD" -s libgazebo_ros_init.so -s libgazebo_ros_factory.so > "$REPO/logs/vm_gazebo.log" 2>&1 &
PIDS+=($!)
sleep 12

setsid ros2 run airboat_control control_node.py > "$REPO/logs/vm_control.log" 2>&1 &
PIDS+=($!)
setsid ros2 run airboat_navigation navigator_node.py --ros-args -p output:=pid \
  -p odom_topic:=/model/airboat/odometry \
  -p waypoints:="[40.0, 0.0, 40.0, 40.0, 0.0, 40.0]" > "$REPO/logs/vm_navigator.log" 2>&1 &
PIDS+=($!)
setsid ros2 run airboat_control sim3dof_node.py --ros-args -p result_file:="$RESULT" > "$REPO/logs/vm_sim.log" 2>&1 &
PIDS+=($!)

sleep "$SECONDS_TO_RUN"
ros2 topic list --no-daemon --spin-time 3 > "$REPO/logs/vm_topics.txt" 2>&1
command -v import >/dev/null && [[ -n "${DISPLAY:-}" ]] && timeout 10 import -window root "$REPO/logs/vm_screen.png"
cat "$RESULT"
