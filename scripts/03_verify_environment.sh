#!/usr/bin/env bash
set -u

PASS_COUNT=0
FAIL_COUNT=0

check_pass() {
  echo "[PASS] $1"
  PASS_COUNT=$((PASS_COUNT + 1))
}

check_fail() {
  echo "[FAIL] $1"
  FAIL_COUNT=$((FAIL_COUNT + 1))
}

# Load ROS 2 Humble if available
if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
fi

echo "=== Autonomous Airboat Environment Verification ==="

# 1) Ubuntu 22.04
if [[ -f /etc/os-release ]] && grep -q 'VERSION_CODENAME=jammy' /etc/os-release; then
  check_pass "Ubuntu 22.04 (jammy)"
else
  check_fail "Ubuntu 22.04 (jammy) not detected"
fi

# 2) NVIDIA / WSL2 GPU
if [[ -e /dev/dxg ]]; then
  if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi --query-gpu=name --format=csv,noheader >/dev/null 2>&1; then
    GPU_NAME="$(nvidia-smi --query-gpu=name --format=csv,noheader | head -n1)"
    check_pass "WSL2 GPU (/dev/dxg) + nvidia-smi ($GPU_NAME)"
  else
    check_fail "WSL2 /dev/dxg exists, but nvidia-smi failed"
  fi
elif command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi --query-gpu=name --format=csv,noheader >/dev/null 2>&1; then
  GPU_NAME="$(nvidia-smi --query-gpu=name --format=csv,noheader | head -n1)"
  check_pass "NVIDIA GPU via nvidia-smi ($GPU_NAME)"
else
  check_fail "Neither /dev/dxg nor working nvidia-smi detected"
fi

# 3) ROS 2 Humble CLI
if command -v ros2 >/dev/null 2>&1 && ros2 --help >/dev/null 2>&1; then
  check_pass "ROS 2 Humble CLI (DISTRO=${ROS_DISTRO:-unset})"
else
  check_fail "ros2 CLI not available or failed"
fi

# 4) Gazebo Harmonic (v8)
if command -v gz >/dev/null 2>&1; then
  GZ_VER="$(gz sim --version 2>&1 | head -n1)"
  if echo "$GZ_VER" | grep -qE "8\.|Harmonic"; then
    check_pass "Gazebo Sim Harmonic ($GZ_VER)"
  else
    check_fail "Gazebo Sim found, but version is not Harmonic/v8: $GZ_VER"
  fi
else
  check_fail "gz command not found"
fi

# 5) ros_gz_bridge
if command -v ros2 >/dev/null 2>&1 && ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1; then
  check_pass "ROS 2 package ros_gz_bridge ($(ros2 pkg prefix ros_gz_bridge))"
else
  check_fail "ROS 2 package ros_gz_bridge not found"
fi

# 6) mavros
if command -v ros2 >/dev/null 2>&1 && ros2 pkg prefix mavros >/dev/null 2>&1; then
  check_pass "ROS 2 package mavros ($(ros2 pkg prefix mavros))"
else
  check_fail "ROS 2 package mavros not found"
fi

# 7) ardupilot_gazebo plugin
if [[ -f "$HOME/ardupilot_gazebo/build/libArduPilotPlugin.so" ]]; then
  check_pass "ardupilot_gazebo plugin ($HOME/ardupilot_gazebo/build/libArduPilotPlugin.so)"
else
  check_fail "Missing $HOME/ardupilot_gazebo/build/libArduPilotPlugin.so"
fi

# 8) ArduPilot Rover SITL binary
if [[ -x "$HOME/ardupilot/build/sitl/bin/ardurover" ]]; then
  check_pass "ArduPilot Rover SITL binary ($HOME/ardupilot/build/sitl/bin/ardurover)"
else
  check_fail "Missing executable $HOME/ardupilot/build/sitl/bin/ardurover"
fi

# 9) Python ultralytics + cv2 + torch.cuda.is_available()
if python3 - <<'PY'
import sys
import cv2
import ultralytics
import torch
cuda_ok = torch.cuda.is_available()
print(f"cv2={cv2.__version__}, ultralytics={ultralytics.__version__}, torch={torch.__version__}, cuda_available={cuda_ok}")
sys.exit(0)
PY
then
  check_pass "Python CV/YOLO imports (cv2 + ultralytics + torch)"
else
  check_fail "Python CV/YOLO imports failed (cv2 / ultralytics / torch)"
fi

echo "----------------------------------------------------"
echo "Summary: PASS=$PASS_COUNT, FAIL=$FAIL_COUNT"
if [[ "$FAIL_COUNT" -gt 0 ]]; then
  exit 1
fi
