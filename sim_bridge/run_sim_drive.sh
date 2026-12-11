#!/bin/bash
# One simulated drive: start the simulator, run lane_drive_sim with the Lane Drive launch
# settings, wait for both, then summarise. Usage (WSL):
#   bash sim_bridge/run_sim_drive.sh [base_pwm=80] [seconds=30] [extra sim.py args...]
# Extra LANE_* variables can be set in the environment and are passed through.
set -u
here="$(cd "$(dirname "$0")" && pwd)"
sim_dir="${SIM_DIR:-/mnt/c/Users/user/Desktop/raspbot_sim_only}"
py="${SIM_PYTHON:-$HOME/raspbot_sim_venv/bin/python}"
pwm="${1:-80}"; seconds="${2:-30}"; shift 2 2>/dev/null || shift $#
bin="${LANE_BIN:-$here/build/lane_drive_sim}"   # another build, e.g. build/lane_drive_sim_ffaim
out="$HOME/simrun/$(date +%Y%m%d_%H%M%S)_${SIM_LABEL:-run}"
mkdir -p "$out"
sim_seconds=$((seconds+12))

(cd "$sim_dir" && MUJOCO_GL=egl PYTHONDONTWRITEBYTECODE=1 "$py" sim.py --headless \
    --seconds "$sim_seconds" --camera-effects off "$@" --output "$out/sim.csv") > "$out/sim.log" 2>&1 &
sim_pid=$!
for _ in $(seq 100); do grep -q "endpoint" "$out/sim.log" 2>/dev/null && break; sleep .1; done

export LANE_ROUTE="${LANE_ROUTE:-outer}" LANE_GAIN_MIN="${LANE_GAIN_MIN:-130}"
export LANE_RECORD_PREFIX="$out/lane_run"
echo "binary: $bin" > "$out/binary.txt"
(cd "$out" && "$bin" 4 "$pwm" "$seconds") > "$out/lane_drive.out" 2>&1
echo "lane_drive_sim exit=$?" >> "$out/lane_drive.out"
wait "$sim_pid"
env | grep -E '^(LANE_|SIM_FRAME_DELAY_MS=)' | sort > "$out/env.txt"
echo "run folder: $out"
PYTHONDONTWRITEBYTECODE=1 "$py" "$here/analyze_sim_run.py" "$sim_dir" "$out" | tee "$out/summary.txt"
