#!/usr/bin/env bash
# Collect everything needed for an OFFLINE install on Ubuntu 22.04 x86_64.
# No root, installs nothing. Output: <project>/airboat_offline_bundle.tar
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
W="$HOME/airboat_bundle"          # staging on the VM disk
B="$W/bundle"
A="$W/apt"
mkdir -p "$B"/{debs,pip,src,geographiclib,weights,project} "$A"/{lists/partial,cache/archives/partial,sources.list.d}
FAILED=()
step() { echo; echo "=== $* ==="; }

PKGS=(gz-harmonic libgz-sim8-dev ros-humble-ros-gzharmonic ros-humble-desktop ros-humble-mavros
  ros-humble-mavros-extras ros-humble-vision-msgs ros-humble-cv-bridge ros-humble-gazebo-msgs
  python3-colcon-common-extensions python3-pip python3-dev python3-venv python3-setuptools python3-wheel
  python3-serial git build-essential cmake ccache g++ gawk rapidjson-dev libopencv-dev
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad gstreamer1.0-libav
  gstreamer1.0-gl geographiclib-tools)
printf '%s\n' "${PKGS[@]}" > "$B/packages.txt"

step "apt indexes (private copy, system untouched)"
curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o "$A/osrf.gpg" || exit 1
cp /etc/apt/sources.list "$A/sources.list"
cp /etc/apt/sources.list.d/*.list "$A/sources.list.d/" 2>/dev/null
rm -f "$A"/sources.list.d/*gazebo*
echo "deb [arch=amd64 signed-by=$A/osrf.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
  > "$A/sources.list.d/osrf.list"
OPTS=(-o Dir::State::Lists="$A/lists" -o Dir::Cache="$A/cache" -o Dir::Etc::SourceList="$A/sources.list"
  -o Dir::Etc::SourceParts="$A/sources.list.d" -o Debug::NoLocking=1)
apt-get "${OPTS[@]}" update || exit 1

step "what installing would REMOVE from this VM"
apt-get "${OPTS[@]}" -s install "${PKGS[@]}" > "$W/simulate.txt" 2>&1
{ echo "exit=$?"; grep -E '^Remv |^E:|unmet|Conflicts' "$W/simulate.txt"; echo "removals: $(grep -c '^Remv ' "$W/simulate.txt")"; } \
  | tee "$REPO/logs/vm_conflicts.txt"

step "download packages"
if zcat /var/log/installer/initial-status.gz > "$A/status" 2>/dev/null && [[ -s "$A/status" ]]; then
  echo "baseline: fresh Ubuntu install of this VM" | tee "$B/baseline.txt"
else
  : > "$A/status"
  echo "baseline: empty (full dependency closure)" | tee "$B/baseline.txt"
fi
apt-get "${OPTS[@]}" -o Dir::State::status="$A/status" install --download-only -y "${PKGS[@]}" || FAILED+=(debs)
cp -u "$A"/cache/archives/*.deb "$B/debs/"
python3 - "$B/debs" <<'PY' || FAILED+=(deb-index)
import hashlib, pathlib, subprocess, sys
root = pathlib.Path(sys.argv[1])
with open(root / "Packages", "w") as out:
    for deb in sorted(root.glob("*.deb")):
        control = subprocess.check_output(["dpkg-deb", "-f", str(deb)], text=True).strip()
        digest = hashlib.sha256(deb.read_bytes()).hexdigest()
        out.write(f"{control}\nFilename: ./{deb.name}\nSize: {deb.stat().st_size}\nSHA256: {digest}\n\n")
PY

step "Python wheels (CPU torch: the VM has no CUDA GPU)"
WHL="$(ls /usr/share/python-wheels/pip-*.whl 2>/dev/null | head -n1)"
if [[ -z "$WHL" ]]; then
  mkdir -p "$W/pipx"; for d in "$B"/debs/python3-pip-whl_*.deb; do dpkg-deb -x "$d" "$W/pipx"; done
  WHL="$(ls "$W"/pipx/usr/share/python-wheels/pip-*.whl 2>/dev/null | head -n1)"
fi
PIP=(python3 "$WHL/pip")
"${PIP[@]}" download -d "$B/pip" torch torchvision --index-url https://download.pytorch.org/whl/cpu || FAILED+=(torch)
{ echo "numpy<2"; echo "opencv-python<4.11"
  for f in "$B"/pip/torch-*.whl "$B"/pip/torchvision-*.whl; do
    n="$(basename "$f")"; n="${n//%2B/+}"; echo "${n%%-*}==$(echo "$n" | cut -d- -f2)"
  done; } > "$B/constraints.txt"
PYPKGS=(ultralytics pymavlink MAVProxy "empy==3.3.4" pexpect future lxml pyserial intelhex dronecan packaging setuptools wheel)
printf '%s\n' "${PYPKGS[@]}" > "$B/python-packages.txt"
"${PIP[@]}" download -d "$B/pip" -c "$B/constraints.txt" --find-links "$B/pip" "${PYPKGS[@]}" || FAILED+=(wheels)

step "ArduPilot (latest stable Rover tag) and ardupilot_gazebo"
TAG="$(git ls-remote --tags https://github.com/ArduPilot/ardupilot.git 'Rover-*' \
  | grep -oE 'Rover-4\.[0-9]+\.[0-9]+$' | sort -V | tail -n1)"
echo "$TAG" | tee "$B/ardupilot.tag"
[[ -d "$W/ardupilot" ]] || git clone --depth 1 --branch "$TAG" --recurse-submodules --shallow-submodules \
  https://github.com/ArduPilot/ardupilot.git "$W/ardupilot" || FAILED+=(ardupilot)
[[ -d "$W/ardupilot_gazebo" ]] || git clone --depth 1 https://github.com/ArduPilot/ardupilot_gazebo.git \
  "$W/ardupilot_gazebo" || FAILED+=(ardupilot_gazebo)
tar -C "$W" -czf "$B/src/ardupilot.tar.gz" ardupilot || FAILED+=(tar-ardupilot)
tar -C "$W" -czf "$B/src/ardupilot_gazebo.tar.gz" ardupilot_gazebo || FAILED+=(tar-plugin)

step "GeographicLib datasets and YOLO weights"
for p in geoids-distrib/egm96-5 gravity-distrib/egm96 magnetic-distrib/emm2015; do
  curl -fsSL "https://downloads.sourceforge.net/project/geographiclib/$p.tar.bz2" \
    -o "$B/geographiclib/$(basename "$p").tar.bz2" || FAILED+=("$p")
done
curl -fsSL https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n.pt -o "$B/weights/yolo26n.pt" || FAILED+=(yolo26n)
curl -fsSL https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt -o "$B/weights/yolo11n.pt" || FAILED+=(yolo11n)

step "project files (code only: no PDFs, CAD or backups)"
( cd "$REPO" && tar -cf - --exclude=__pycache__ ros2_ws/src scripts config calculations tests jetson docs README.md \
    EXECUTION_MASTER_PLAN.md ) | tar -C "$B/project" -xf -
cp "$REPO/scripts/08_install_bundle.sh" "$B/install.sh"
cat > "$B/README.txt" <<'EOF'
Offline installer: Ubuntu 22.04 (x86_64) Desktop, about 15 GB free disk.
  tar -xf airboat_offline_bundle.tar
  bash bundle/install.sh
Run as a normal user; it asks for the sudo password. No internet needed.
EOF

step "pack"
if (( ${#FAILED[@]} )); then
  echo "[FAILED] ${FAILED[*]}"; echo "Bundle NOT packed. Fix and run again (downloads are kept)."; exit 1
fi
du -sh "$B"/*
tar -C "$W" -cf "$REPO/airboat_offline_bundle.tar" bundle && ls -lh "$REPO/airboat_offline_bundle.tar"
echo "[DONE]"
