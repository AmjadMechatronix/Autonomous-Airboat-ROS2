#!/usr/bin/env bash
# Run INSIDE the VM, as your normal user (not root). Stop it with Ctrl+C.
# Executes each new script placed in <project>/vm_jobs/*.sh by the assistant on the
# Windows side, shows its name here and saves the output next to it as .log.
set -u
if [[ $EUID -eq 0 ]]; then echo "[ERROR] do not run as root" >&2; exit 1; fi
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
JOBS="$REPO/vm_jobs"
mkdir -p "$JOBS"

bash "$REPO/scripts/04_vm_check.sh"
echo "[agent] waiting for jobs in $JOBS (Ctrl+C to stop)"
while true; do
  date +%s > "$JOBS/heartbeat"
  for job in "$JOBS"/*.sh; do
    [[ -e "$job" && ! -e "${job%.sh}.log" ]] || continue
    echo "[agent] running $(basename "$job")"
    timeout 1800 bash "$job" < /dev/null > "${job%.sh}.log" 2>&1
    echo "exit=$?" >> "${job%.sh}.log"
    echo "[agent] finished $(basename "$job")"
  done
  sleep 3
done
