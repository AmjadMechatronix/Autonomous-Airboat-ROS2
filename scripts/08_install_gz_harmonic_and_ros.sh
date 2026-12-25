#!/usr/bin/env bash
set -euo pipefail

# Autonomous Airboat - Fast Gazebo Harmonic + MAVROS2 + ardupilot_gazebo Installer
# NOTE: Never installs ros-humble-ros-gz or ros-humble-desktop-full (Fortress conflict).

REPLACE_GZ11=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --replace-gazebo11)
      REPLACE_GZ11=1
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [--replace-gazebo11]"
      echo "  --replace-gazebo11   Remove Gazebo Classic 11 and TurtleBot3 Gazebo packages before installing gz-harmonic."
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      echo "Usage: $0 [--replace-gazebo11]" >&2
      exit 1
      ;;
  esac
done

if [[ ${EUID} -eq 0 ]]; then
  echo "[ERROR] Do not run this script as root. Run as your normal Ubuntu user." >&2
  exit 1
fi

if [[ ! -f /etc/os-release ]]; then
  echo "[ERROR] /etc/os-release not found." >&2
  exit 1
fi
# shellcheck source=/dev/null
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_CODENAME:-}" != "jammy" ]]; then
  echo "[ERROR] Expected Ubuntu 22.04 (jammy), got: ${ID:-unknown} ${VERSION_CODENAME:-unknown}" >&2
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

echo "============================================================"
echo " Fast Gazebo Harmonic + MAVROS2 + ardupilot_gazebo Installer"
echo "============================================================"

# 1) Detect Gazebo Classic 11 conflict (/usr/bin/gz)
HAS_GZ11=0
if dpkg -l 2>/dev/null | grep -qE '^ii\s+(gazebo|libgazebo11|gazebo-common|ros-humble-gazebo-ros-pkgs)\b'; then
  HAS_GZ11=1
fi

if [[ $HAS_GZ11 -eq 1 && $REPLACE_GZ11 -eq 0 ]]; then
  echo ""
  echo "[STOP] Gazebo Classic 11 packages were detected on this system!" >&2
  echo "       Gazebo Classic 11 conflicts with gz-harmonic on /usr/bin/gz." >&2
  echo ""
  echo "Recommended before proceeding:"
  echo "  1) In VirtualBox, take a Snapshot of this VM to preserve older TurtleBot3/Gazebo11 projects."
  echo "  2) Re-run with:"
  echo "       bash $SCRIPT_DIR/08_install_gz_harmonic_and_ros.sh --replace-gazebo11"
  exit 2
fi

if [[ $HAS_GZ11 -eq 1 && $REPLACE_GZ11 -eq 1 ]]; then
  echo "[STEP 1/6] Removing Gazebo Classic 11 & TurtleBot3 Gazebo packages..."
  sudo DEBIAN_FRONTEND=noninteractive apt-get remove -y \
    'gazebo*' \
    'libgazebo*' \
    'ros-humble-gazebo-*' \
    ros-humble-turtlebot3-gazebo \
    ros-humble-turtlebot3-manipulation-gazebo || true
  sudo DEBIAN_FRONTEND=noninteractive apt-get autoremove -y
else
  echo "[STEP 1/6] No Gazebo Classic 11 conflict detected."
fi

# 2) Configure OSRF Gazebo apt repository
echo "[STEP 2/6] Configuring OSRF Gazebo Harmonic repository..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y curl gnupg lsb-release
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable ${VERSION_CODENAME} main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null

# 3) Install Gazebo Harmonic + required ROS 2 Humble packages (NO Fortress packages)
echo "[STEP 3/6] Installing gz-harmonic, ros-humble-ros-gzharmonic, MAVROS2, vision_msgs, robot_localization..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  gz-harmonic \
  libgz-sim8-dev \
  ros-humble-ros-gzharmonic \
  ros-humble-mavros \
  ros-humble-mavros-extras \
  ros-humble-vision-msgs \
  ros-humble-robot-localization \
  rapidjson-dev \
  libgstreamer1.0-dev \
  libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad \
  gstreamer1.0-libav \
  gstreamer1.0-gl \
  cmake

echo "[STEP 3/6] Installing MAVROS GeographicLib datasets..."
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh

# 4) Clone & build ardupilot_gazebo plugin for Harmonic
if [[ ! -d "$HOME/ardupilot_gazebo" ]]; then
  echo "[STEP 4/6] Shallow-cloning ardupilot_gazebo (--depth 1)..."
  git clone --depth 1 https://github.com/ArduPilot/ardupilot_gazebo.git "$HOME/ardupilot_gazebo"
else
  echo "[INFO] $HOME/ardupilot_gazebo already exists; skipping clone."
fi

echo "[STEP 4/6] Building ardupilot_gazebo for GZ_VERSION=harmonic..."
export GZ_VERSION=harmonic
(
  cd "$HOME/ardupilot_gazebo"
  mkdir -p build
  cd build
  GZ_VERSION=harmonic cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
  make -j"$(nproc)"
)

# 5) Fast symlink build of project ROS 2 workspace
echo "[STEP 5/6] Building ROS 2 workspace in $HOME/airboat_ws (--symlink-install)..."
mkdir -p "$HOME/airboat_ws"
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
(
  cd "$HOME/airboat_ws"
  colcon build --symlink-install --base-paths "$REPO_ROOT/ros2_ws/src"
)

# 6) Idempotently update ~/.bashrc
echo "[STEP 6/6] Updating ~/.bashrc environment block..."
BASHRC="$HOME/.bashrc"
START_MARK="# >>> airboat-env >>>"
END_MARK="# <<< airboat-env <<<"

if [[ -f "$BASHRC" ]]; then
  python3 - "$BASHRC" "$START_MARK" "$END_MARK" <<'PY'
import sys, pathlib
p = pathlib.Path(sys.argv[1])
start, end = sys.argv[2], sys.argv[3]
text = p.read_text(encoding="utf-8")
while start in text and end in text:
    s = text.index(start)
    e = text.index(end, s) + len(end)
    if e < len(text) and text[e:e+1] == "\n":
        e += 1
    text = text[:s] + text[e:]
p.write_text(text, encoding="utf-8")
PY
fi

cat >> "$BASHRC" <<EOF
# >>> airboat-env >>>
export GZ_VERSION=harmonic
source /opt/ros/humble/setup.bash
if [ -f "\$HOME/airboat_ws/install/setup.bash" ]; then
  source "\$HOME/airboat_ws/install/setup.bash"
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="\$HOME/ardupilot_gazebo/build\${GZ_SIM_SYSTEM_PLUGIN_PATH:+:\$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="\$HOME/ardupilot_gazebo/models:\$HOME/ardupilot_gazebo/worlds:$REPO_ROOT/ros2_ws/src/airboat_description/models\${GZ_SIM_RESOURCE_PATH:+:\$GZ_SIM_RESOURCE_PATH}"
# <<< airboat-env <<<
EOF

echo ""
echo "[DONE] Gazebo Harmonic + MAVROS2 + ardupilot_gazebo + airboat_ws ready!"
echo "Next steps:"
echo "  source ~/.bashrc"
echo "  bash $SCRIPT_DIR/10_run_fast_stack.sh --sim-headless"
