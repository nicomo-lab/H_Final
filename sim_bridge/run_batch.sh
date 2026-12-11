#!/bin/bash
# Interleaved simulated drives of several settings, then a comparison table.
# Usage (WSL): bash sim_bridge/run_batch.sh <rounds> "label:VAR=value VAR=value" ...
#   e.g. bash sim_bridge/run_batch.sh 3 "base:" "flip0:LANE_BOUNDARY_SIDE_FLIP=0"
# LANE_BIN=... in a setting selects another binary from sim_bridge/build.
here="$(cd "$(dirname "$0")" && pwd)"
rounds="$1"; shift
stamp=$(date +%H%M)
folders=()
for i in $(seq "$rounds"); do
  for spec in "$@"; do
    label="${spec%%:*}"; vars="${spec#*:}"
    env $vars SIM_LABEL="$label" bash "$here/run_sim_drive.sh" 80 30 > /dev/null 2>&1
    folders+=("$(ls -td "$HOME"/simrun/*_"$label" | head -1)")
  done
  echo "round $i done $(date +%T)"
done
PYTHONDONTWRITEBYTECODE=1 "${SIM_PYTHON:-$HOME/raspbot_sim_venv/bin/python}" "$here/compare_runs.py" "${folders[@]}" \
  | tee "$HOME/simrun/batch_${stamp}.txt"
