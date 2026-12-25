#!/usr/bin/env bash
# Live view of the bundle download. Read-only. Ctrl+C closes it (the download continues).
W="$HOME/airboat_bundle"
APT_TOTAL_MB=938
mb() { du -sm "$1" 2>/dev/null | cut -f1; }
prev=""
while true; do
  apt=$(mb "$W/apt/cache/archives"); apt=${apt:-0}
  pip=$(mb "$W/bundle/pip"); ap=$(mb "$W/ardupilot"); ag=$(mb "$W/ardupilot_gazebo")
  extra=$(mb "$W/bundle/geographiclib"); wt=$(mb "$W/bundle/weights")
  now=$(du -sk "$W" 2>/dev/null | cut -f1)
  rate=""; [[ -n "$prev" ]] && rate="$(( (now - prev) / 10 )) KB/s"
  prev=$now
  clear
  echo "== airboat bundle download  $(date +%T) =="
  printf 'apt packages     %5s / %s MB  (%s%%)\n' "$apt" "$APT_TOTAL_MB" "$(( apt * 100 / APT_TOTAL_MB > 100 ? 100 : apt * 100 / APT_TOTAL_MB ))"
  printf 'python wheels    %5s MB\n' "${pip:-0}"
  printf 'ardupilot        %5s MB\n' "${ap:-0}"
  printf 'ardupilot_gazebo %5s MB\n' "${ag:-0}"
  printf 'geographiclib    %5s MB\n' "${extra:-0}"
  printf 'yolo weights     %5s MB\n' "${wt:-0}"
  echo "speed (disk growth): ${rate:-measuring...}"
  echo "stage: $(grep '^===' /mnt/boat/logs/bundle.log | tail -n1)"
  grep -qE '^\[DONE\]' /mnt/boat/logs/bundle.log && { echo "FINISHED"; break; }
  grep -qE '^\[FAILED|^Bundle NOT' /mnt/boat/logs/bundle.log && { echo "FAILED - tell the assistant"; break; }
  sleep 10
done
