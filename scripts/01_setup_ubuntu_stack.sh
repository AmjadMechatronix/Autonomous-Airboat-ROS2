#!/usr/bin/env bash
set -euo pipefail

echo "============================================================"
echo " Autonomous Airboat - Ubuntu 22.04 Stack Installer"
echo " ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL + YOLO"
echo "============================================================"

# 1) Verify Ubuntu 22.04 (jammy)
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
echo "[OK] Detected Ubuntu 22.04 (${VERSION_CODENAME})"

# Check WSL2 / GPU status (informational)
if [[ -e /dev/dxg ]]; then
  echo "[INFO] WSL2 GPU device /dev/dxg detected."
else
  echo "[INFO] /dev/dxg not present (native Ubuntu or GPU passthrough disabled)."
fi
if command -v nvidia-smi >/dev/null 2>&1; then
  echo "[INFO] nvidia-smi output:"
  nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader || true
else
  echo "[INFO] nvidia-smi not found inside Ubuntu yet."
fi

# 2) Base dependencies
echo "[STEP] Installing base system dependencies..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  git \
  curl \
  gnupg \
  lsb-release \
  software-properties-common \
  build-essential \
  cmake \
  python3-pip \
  python3-venv \
  mesa-utils \
  rapidjson-dev \
  libopencv-dev \
  libgstreamer1.0-dev \
  libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad \
  gstreamer1.0-libav \
  gstreamer1.0-gl

# 3) Configure ROS 2 Humble apt repository
echo "[STEP] Configuring ROS 2 Humble repository..."
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${VERSION_CODENAME} main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null

# NOTE: Do NOT install ros-humble-desktop-full or ros-humble-ros-gz to avoid Gazebo Fortress conflicts.
echo "[STEP] Installing ROS 2 Humble desktop + MAVROS + CV packages..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-humble-mavros \
  ros-humble-mavros-extras \
  ros-humble-cv-bridge \
  ros-humble-vision-msgs \
  ros-humble-robot-localization

echo "[STEP] Installing MAVROS GeographicLib datasets..."
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh

# 4) Configure OSRF Gazebo apt repository and install Harmonic
echo "[STEP] Configuring OSRF Gazebo Harmonic repository..."
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable ${VERSION_CODENAME} main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null

echo "[STEP] Installing Gazebo Harmonic + ros-humble-ros-gzharmonic..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  gz-harmonic \
  libgz-sim8-dev \
  ros-humble-ros-gzharmonic

export GZ_VERSION=harmonic

# 5) Clone and build ArduPilot Rover SITL
if [[ ! -d "$HOME/ardupilot" ]]; then
  echo "[STEP] Cloning ArduPilot into $HOME/ardupilot..."
  git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git "$HOME/ardupilot"
else
  echo "[INFO] $HOME/ardupilot already exists; skipping clone."
fi

echo "[STEP] Running ArduPilot prerequisite installer..."
(
  cd "$HOME/ardupilot"
  # Ensure submodules are initialized if repo existed partially
  git submodule update --init --recursive
  Tools/environment_install/install-prereqs-ubuntu.sh -y
)

echo "[STEP] Building ArduPilot Rover SITL..."
(
  cd "$HOME/ardupilot"
  ./waf configure --board sitl
  ./waf rover
)

# 6) Clone and build ardupilot_gazebo plugin for Gazebo Harmonic
if [[ ! -d "$HOME/ardupilot_gazebo" ]]; then
  echo "[STEP] Cloning ardupilot_gazebo into $HOME/ardupilot_gazebo..."
  git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$HOME/ardupilot_gazebo"
else
  echo "[INFO] $HOME/ardupilot_gazebo already exists; skipping clone."
fi

echo "[STEP] Building ardupilot_gazebo for GZ_VERSION=harmonic..."
(
  cd "$HOME/ardupilot_gazebo"
  mkdir -p build
  cd build
  GZ_VERSION=harmonic cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
  make -j"$(nproc)"
)

# 7) Python CV / AI / MAVLink dependencies
echo "[STEP] Installing Python packages (ultralytics, opencv-python, pymavlink, MAVProxy)..."
pip3 install --user --upgrade ultralytics opencv-python pymavlink MAVProxy

# 8) Idempotently update ~/.bashrc
BASHRC="$HOME/.bashrc"
START_MARK="# >>> airboat-env >>>"
END_MARK="# <<< airboat-env <<<"

if [[ -f "$BASHRC" ]]; then
  # Remove previous managed block if present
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

cat >> "$BASHRC" <<'EOF'
# >>> airboat-env >>>
export GZ_VERSION=harmonic
source /opt/ros/humble/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export PATH="$HOME/.local/bin:$HOME/ardupilot/Tools/autotest:$PATH"
# <<< airboat-env <<<
EOF

echo ""
echo "[DONE] Installation completed!"
echo "Next steps:"
echo "  1) source ~/.bashrc"
echo "  2) bash scripts/03_verify_environment.sh"
echo "  3) bash scripts/02_run_sitl_phase1.sh --mode unidir"
