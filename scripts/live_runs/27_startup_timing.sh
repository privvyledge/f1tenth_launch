#!/usr/bin/env bash
# 27_startup_timing.sh <runname> [extra bringup args...]  -- OPERATOR runs this, inside the
# container, from a terminal with a working display (agent SSH launches kill the RealSense).
#
# One COLD bring-up, timed: when each key topic and TF edge first appears, plus
# the launch log's error/warning lines. Use it to test whether the start-up delays
# are still needed, one delay per series, e.g.:
#   ./27_startup_timing.sh base_1                                  # current delays
#   ./27_startup_timing.sh cam0_1 camera_launch_delay:=0.0
#   ./27_startup_timing.sh loc0_1 localization_launch_delay:=0.0
# Other delays: laserscan_launch_delay (2), navigation_launch_delay (15),
# mapping_launch_delay (15, slam:=True only), initialpose_seed_delay (20).
# A delay can go when 3 of 3 cold launches without it show no new failure.
#
# Preconditions: no other stack running on this ROS domain; car parked on the
# parking spot (the 20 s seed assumes it). Env: DUR (default 240 s) is how long
# the probe waits before giving up; the launch is stopped afterwards either way.
set -o pipefail   # NOT set -u: /opt/ros/humble/setup.bash reads an unbound variable

NAME="${1:?usage: 27_startup_timing.sh <runname> [extra bringup args...]}"
shift
DUR="${DUR:-240}"

# shellcheck disable=SC1091
source "$(dirname "$(readlink -f "$0")")/00_env.sh"
setup_ros
OUT="${SSD_ROOT}/startup_timing/$(date +%Y%m%d)/${NAME}"
[[ -e "$OUT" ]] && die "$OUT exists; pick a new run name"
mkdir -p "$OUT"

if pgrep -f 'ros2 launch' >/dev/null; then
  die "a ros2 launch is already running; this must be a cold launch"
fi

T0=$(date +%s.%N)
python3 "$LIVE_RUNS_DIR/startup_timing_probe.py" --t0 "$T0" --timeout "$DUR" \
  --out "$OUT/timing.csv" > "$OUT/probe.log" 2>&1 &
PROBE=$!

ROS_LOG_DIR="$OUT/roslogs" setsid ros2 launch f1tenth_launch bringup.launch.py "$@" \
  > "$OUT/launch_stdout.log" 2>&1 &
LAUNCH=$!
printf '%s\n' "t0=$T0" "args=$*" "launch_pid=$LAUNCH" > "$OUT/run.txt"
info "launch pid $LAUNCH, probe pid $PROBE; waiting up to ${DUR}s for every topic"

trap 'stop_launch_tree "$LAUNCH" 30; kill -INT "$PROBE" 2>/dev/null' INT TERM
wait "$PROBE"
stop_launch_tree "$LAUNCH" 30
trap - INT TERM

banner "$NAME: first appearance (s after launch)"
sed -n '1,/^wrote/p' "$OUT/probe.log" | grep -v '^wrote'

banner "$NAME: launch log"
LOG="$OUT/launch_stdout.log"
printf '  %-40s %s\n' "ERROR lines" "$(grep -c '\[ERROR\]' "$LOG" || true)"
printf '  %-40s %s\n' "WARN lines" "$(grep -c '\[WARN\]' "$LOG" || true)"
for pat in 'No RealSense devices' 'failed to set power state' 'Failed to meet update rate' \
           'extrapolation' 'Lookup would require' 'process has died' 'Failed to'; do
  printf '  %-40s %s\n' "$pat" "$(grep -c "$pat" "$LOG" || true)"
done
grep -m1 'seeding initialpose' "$LOG" | sed 's/^/  seed: /'
if dmesg >/dev/null 2>&1; then
  dmesg -T | grep -i -E 'usb .*(disconnect|new .*device|reset)' | tail -20 > "$OUT/dmesg_usb.txt"
  printf '  %-40s %s (see dmesg_usb.txt; includes events before this run)\n' \
    "kernel USB events (last 20)" "$(wc -l < "$OUT/dmesg_usb.txt")"
else
  warn "dmesg not readable here; check USB re-enumeration on the host: journalctl -k --since '-10 min'"
fi
info "results in $OUT"
