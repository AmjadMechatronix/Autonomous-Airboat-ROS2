#!/usr/bin/env bash
set -euo pipefail

# Autonomous Airboat - Fast ArduPilot Rover/Boat SITL Installer (Ubuntu 22.04)
# Speed optimizations:
#   - Installs ONLY x86_64 SITL dependencies (skips ~600 MB gcc-arm-none-eabi STM32 toolchain).
#   - Shallow-clones ArduPilot Rover-4.5 (--depth 1) + shallow submodules.
#   - Enables ccache and builds with all CPU cores (-j$(nproc)).
#   - Pins empy==3.3.4 to prevent empy 4.x waf build failures.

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

echo "============================================================"
echo " Fast ArduPilot Rover/Boat SITL Installer (Ubuntu 22.04)"
echo " Skipping STM32 ARM toolchain for faster SITL setup"
echo "============================================================"

# 1) Install minimal x86_64 SITL build dependencies
echo "[STEP 1/4] Installing minimal SITL apt dependencies..."
sudo apt-get update
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  git \
  build-essential \
  g++ \
  ccache \
  gawk \
  python3-dev \
  python3-pip \
  python3-matplotlib \
  python3-lxml \
  python3-opencv \
  python3-wxgtk4.0 \
  python3-pexpect \
  python3-serial

# 2) Install pinned Python SITL & MAVLink dependencies
echo "[STEP 2/4] Installing pinned Python packages (empy==3.3.4, MAVProxy, pymavlink)..."
pip3 install --user --upgrade \
  "empy==3.3.4" \
  pexpect \
  future \
  pymavlink \
  MAVProxy \
  pyserial \
  intelhex

# 3) Shallow-clone ArduPilot Rover-4.5 (or initialize submodules if present)
if [[ ! -d "$HOME/ardupilot" ]]; then
  echo "[STEP 3/4] Shallow-cloning ArduPilot (Rover-4.5, --depth 1)..."
  git clone --depth 1 --branch Rover-4.5 https://github.com/ArduPilot/ardupilot.git "$HOME/ardupilot"
else
  echo "[INFO] $HOME/ardupilot already exists; skipping clone."
fi

echo "[STEP 3/4] Updating git submodules (--depth 1)..."
(
  cd "$HOME/ardupilot"
  git submodule update --init --recursive --depth 1
)

# 4) Build Rover SITL with ccache and all CPU cores
echo "[STEP 4/4] Building ArduPilot Rover SITL with ccache (-j$(nproc))..."
export PATH="/usr/lib/ccache:$HOME/.local/bin:$PATH"
(
  cd "$HOME/ardupilot"
  ./waf configure --board sitl
  ./waf rover -j"$(nproc)"
)

# Idempotently update ~/.bashrc
BASHRC="$HOME/.bashrc"
START_MARK="# >>> airboat-ardupilot >>>"
END_MARK="# <<< airboat-ardupilot <<<"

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

cat >> "$BASHRC" <<'EOF'
# >>> airboat-ardupilot >>>
export PATH="/usr/lib/ccache:$HOME/.local/bin:$HOME/ardupilot/Tools/autotest:$PATH"
# <<< airboat-ardupilot <<<
EOF

echo ""
echo "[DONE] ArduPilot Rover/Boat SITL built successfully!"
echo "Binary: $HOME/ardupilot/build/sitl/bin/ardurover"
echo ""
echo "Next steps:"
echo "  source ~/.bashrc"
echo "  bash /mnt/boat/scripts/02_run_sitl_phase1.sh --mode unidir"
