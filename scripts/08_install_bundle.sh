#!/usr/bin/env bash
# Offline install from the bundle made by 07_make_bundle.sh. Run as a normal user.
# Usage: bash install.sh            (inside the extracted bundle)
#        bash 08_install_bundle.sh ~/airboat_bundle/bundle
set -euo pipefail
B="$(cd "${1:-$(dirname "${BASH_SOURCE[0]}")}" && pwd)"
[[ $EUID -ne 0 ]] || { echo "[ERROR] run as your normal user, not with sudo" >&2; exit 1; }
[[ -f "$B/debs/Packages" ]] || { echo "[ERROR] $B is not a bundle" >&2; exit 1; }
grep -q 'VERSION_CODENAME=jammy' /etc/os-release || { echo "[ERROR] Ubuntu 22.04 required" >&2; exit 1; }

echo "=== 1/5 system packages (offline) ==="
A="$(mktemp -d)"; mkdir -p "$A"/lists/partial "$A"/empty
echo "deb [trusted=yes] file:$B/debs ./" > "$A/sources.list"
OPTS=(-o Dir::State::Lists="$A/lists" -o Dir::Etc::SourceList="$A/sources.list" -o Dir::Etc::SourceParts="$A/empty")
sudo apt-get "${OPTS[@]}" update
mapfile -t PKGS < "$B/packages.txt"
sudo apt-get "${OPTS[@]}" install "${PKGS[@]}"   # asks before installing or removing

echo "=== 2/5 GeographicLib datasets ==="
sudo mkdir -p /usr/share/GeographicLib
for f in "$B"/geographiclib/*.tar.bz2; do sudo tar -C /usr/share/GeographicLib -xjf "$f"; done

echo "=== 3/5 Python packages (--user) ==="
mapfile -t PYPKGS < "$B/python-packages.txt"
python3 -m pip install --user --no-index --find-links "$B/pip" -c "$B/constraints.txt" torch torchvision "${PYPKGS[@]}"

echo "=== 4/5 ArduPilot Rover SITL ==="
[[ -d "$HOME/ardupilot" ]] || tar -C "$HOME" -xzf "$B/src/ardupilot.tar.gz"
[[ -d "$HOME/ardupilot_gazebo" ]] || tar -C "$HOME" -xzf "$B/src/ardupilot_gazebo.tar.gz"
export PATH="$HOME/.local/bin:$PATH"
( cd "$HOME/ardupilot" && ./waf configure --board sitl && ./waf rover )

echo "=== 5/5 ardupilot_gazebo plugin ==="
( mkdir -p "$HOME/ardupilot_gazebo/build" && cd "$HOME/ardupilot_gazebo/build" \
    && GZ_VERSION=harmonic cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo && make -j"$(nproc)" )

mkdir -p "$HOME/airboat_weights" && cp "$B"/weights/*.pt "$HOME/airboat_weights/"
[[ -d "$HOME/airboat" || ! -d "$B/project" ]] || cp -r "$B/project" "$HOME/airboat"
if ! grep -q '>>> airboat-env >>>' "$HOME/.bashrc"; then
  cat >> "$HOME/.bashrc" <<'EOF'
# >>> airboat-env >>>
export GZ_VERSION=harmonic
source /opt/ros/humble/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export PATH="$HOME/.local/bin:$HOME/ardupilot/Tools/autotest:$PATH"
# <<< airboat-env <<<
EOF
fi
rm -rf "$A"
echo "[DONE] open a new terminal. Project copy: ~/airboat"
