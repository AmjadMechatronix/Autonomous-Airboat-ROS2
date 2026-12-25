#!/usr/bin/env bash
# Read-only inventory of the Ubuntu VM. Installs nothing. Writes logs/vm_report.txt in the project.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$REPO/logs"
OUT="$REPO/logs/vm_report.txt"
{
  echo "== os ==";      grep -E 'PRETTY_NAME|CODENAME' /etc/os-release; uname -r
  echo "== disk ==";    df -h / "$HOME"
  echo "== ros ==";     ls /opt/ros 2>/dev/null
  echo "== packages =="
  dpkg-query -W -f='${Package} ${Version}\n' 'gz-*' 'ignition-*' 'ros-*-ros-gz*' 'ros-*-mavros*' \
    'ros-*-vision-msgs' 'ros-*-cv-bridge' 'ros-*-desktop*' 2>/dev/null
  echo "== gz ==";      command -v gz ign; timeout 20 gz sim --version 2>&1 | head -n 3
  echo "== ardupilot =="
  ls -d "$HOME/ardupilot" "$HOME/ardupilot_gazebo" 2>/dev/null
  ls "$HOME/ardupilot/build/sitl/bin/ardurover" "$HOME/ardupilot_gazebo/build/libArduPilotPlugin.so" 2>/dev/null
  echo "== python =="
  python3 --version
  for m in cv2 ultralytics torch pymavlink; do
    python3 -c "import $m; print('$m', getattr($m, '__version__', 'ok'))" 2>/dev/null || echo "$m missing"
  done
  echo "== gpu ==";     command -v glxinfo >/dev/null && glxinfo -B | grep -E 'renderer|OpenGL version'
} > "$OUT" 2>&1
cat "$OUT"
echo "[DONE] report written to $OUT"
