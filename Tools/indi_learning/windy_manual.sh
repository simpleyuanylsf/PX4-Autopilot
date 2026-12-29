#!/usr/bin/env bash
set -eu
cd "$HOME/PX4-Autopilot"
logs=build/px4_sitl_default/rootfs/log
archive() {
  if [[ -d "$logs" ]]; then
    dest=$(mktemp -d "$HOME/px4-indi-runs/manual_backup/session-XXXXXXXX")
    cp -a "$logs" "$dest/"
    echo "Saved $dest/log"
  fi
}
mkdir -p "$HOME/px4-indi-runs/manual_backup"
if pgrep -x px4 >/dev/null; then echo "PX4 already running"; exit 1; fi
archive
if [[ ${1:-} == --backup-only ]]; then exit 0; fi
trap archive EXIT
PX4_GZ_WORLD=windy make px4_sitl gz_x500
