# stage_1121.sh -- bring a humble-devel-09042026 container to git HEAD as of 2026-11-21.
# Supersedes stage_0904.sh, whose tree is commit e33e5bc. Only f1tenth_launch changes:
# f1tenth_system (7d5c398) and imu_pipeline (58d227e) are already current in the image,
# so neither is rebuilt.
#
# The tarball is `git archive` of the installed paths (CMakeLists.txt config data launch
# package.xml rviz scripts urdf) minus data/calibration/ and data/maps/rtabmap/ -- the
# same recipe that reproduces the 0904 tarball's file list exactly.
#
# What changes on the car, relative to the 0904 image:
#   * THE ONE BEHAVIOURAL CHANGE: data/maps/20260805/rtabmap_2d_final.yaml free_thresh
#     0.25 -> 0.196 (bug-295). map_server now serves unknown cells as unknown instead of
#     free. Nav2 planning is unaffected (track_unknown_space: false); AMCL's likelihood
#     field only reads occupied cells. What it changes is AMCL global localization and
#     every viewer. Step 4 applies the same value to the SSD copy that 71_mpc_stack.sh
#     loads (--map /mnt/shared_dir/maps/...), so the two copies do not disagree.
#   * Rerun live view (launch/visualization/rerun_bridge.launch.py + two configs).
#     Standalone; nothing in bringup or teleop references it.
#   * scripts/analysis: bench_servo_sweep.py returns to centre on Ctrl-C (bug-297);
#     fit_actuators.py plotting split into plot_actuators.py, stale steering baseline fixed.
#   * Two retired handoff notes deleted (tar cannot delete; step 1 does).
#
# THIS STAGE IS MEANT TO BE COMMITTED TO AN IMAGE. Verify BEFORE `docker commit`:
#   1. bash /mnt/shared_dir/stage_1121.sh          (inside the container; ends "staged (1121).")
#   2. Acceptance, car PARKED AT THE PARKING SPOT, cold launch:
#        ./71_mpc_stack.sh --map /mnt/shared_dir/maps/20260805/rtabmap_2d_final.yaml --domain 42
#      -> "stack healthy"; ~20 s later map->base_link within ~1 cm / 0.3 deg of
#      (0.445, -0.575, -84.5 deg). /map should read 27059 unknown / 23944 free / 1732
#      occupied (was 0 unknown). AMCL is motion-gated, so roll the car ~0.5 m and back
#      and check amcl_pose republishes and tracks -- that is the part bug-295 left untested.
#   3. Host: docker commit -m "stage_1121: free_thresh 0.196, rerun view, bench sweep fix; git HEAD 2026-11-21" \
#        <container> privvyledge/f1tenth:humble-devel-11212026
#      then point IMAGE= in ~/bolus_ws/f1tenth_launch.sh at it (keep 09042026 as the
#      commented fallback). Check the Docker Hub token before any push; it expired once.
#
# NO NETWORK (bug-263). NOT set -u: /opt/ros/humble/setup.bash reads an unbound var (bug-250).
# The verify block uses cnt()/has(), never a bare `grep -c` (see stage_0904.sh).
set -eo pipefail

cnt() { local pat="$1"; shift; grep -c "$pat" "$@" 2>/dev/null || true; }
has() { grep -o "$1" "$2" 2>/dev/null | head -1 || true; }

TGZ=/mnt/shared_dir/f1tenth_stage_20261121.tgz
SSD_MAP=/mnt/shared_dir/maps/20260805/rtabmap_2d_final.yaml
W=/workspaces/f1tenth
S=$W/src/f1tenth_launch
I=$W/install/f1tenth_launch/share/f1tenth_launch

echo "=== 1. package tarball (carries data/maps/20260805 -- do NOT copy over it) ==="
cd $S && tar xzf $TGZ
rm -f $S/scripts/live_runs/NEXT_CHAT_EKF_MAP_SEED.md $S/scripts/live_runs/NEXT_CHAT_PROMPT.md

echo "=== 2. (no imu_pipeline step: 58d227e is already in the image) ==="

echo "=== 3. build ==="
source /opt/ros/humble/setup.bash
cd $W
colcon build --symlink-install --packages-select f1tenth_launch \
  --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -4

echo "=== 4. SSD map copy -> free_thresh 0.196 (backup kept; idempotent) ==="
if grep -q "^free_thresh: 0.25" $SSD_MAP; then
  cp -n $SSD_MAP $SSD_MAP.bak_free_thresh_0.25
  sed -i 's/^free_thresh: 0.25$/free_thresh: 0.196/' $SSD_MAP
  echo "  updated $SSD_MAP (backup: $SSD_MAP.bak_free_thresh_0.25)"
else
  echo "  already: $(grep '^free_thresh' $SSD_MAP)"
fi

echo "=== 5. verify (config/launch from the INSTALLED tree; scripts/ is not installed, so from src) ==="
echo "--- carried from 0904 ---"
echo -n "  amcl seed yaw      : "; { v=$(has "yaw: -1.4748" $I/config/localization/localizer_amcl.yaml); echo "${v:-MISSING}"; }
echo -n "  bug-248 constant_dt: "; { v=$(has "imu_filter_constant_dt': '0.005'" $I/launch/sensors/realsense_d435i.launch.py); echo "${v:-MISSING}"; }
echo -n "  bug-244 imu1 accel : "; { v=$(has "ax, ay, az DISABLED" $I/config/localization/ekf_odom.yaml); echo "${v:-MISSING}"; }
echo -n "  max_steering       : "; { v=$(has "max_steering', default=0.314" $I/launch/bringup.launch.py); echo "${v:-MISSING}"; }
echo -n "  nav2 steer limit   : "; { v=$(has "max_steering_angle': 0.314" $I/launch/vehicle/vehicle.launch.py); echo "${v:-MISSING}"; }
echo -n "  container executor : "; { v=$(has "container_multi_threaded', default='False'" $I/launch/bringup.launch.py); echo "${v:-MISSING}"; }
echo -n "  movement_time_allow: "; { v=$(has "movement_time_allowance: 10.0" $I/config/nav2_params.yaml); echo "${v:-MISSING}"; }
echo -n "  bug-260 tmr gate   : "; { v=$(has "IfCondition(launch_localization_string)" $I/launch/teleop.launch.py); echo "${v:-MISSING}"; }
echo -n "  installed maps     : "; ls $I/data/maps/20260805/ | tr "\n" " "; echo
echo -n "  bug-266 cloud rgb  : "; { v=$(grep -a -m1 "^FIELDS" $I/data/maps/20260805/cloud_voxel_0p05.pcd || true); echo "${v:-MISSING}"; }
echo -n "  velox1 DDS profile : "; { v=$(has "static|lo|velox1" $S/scripts/live_runs/00_env.sh); echo "${v:-MISSING}"; }
echo -n "  display check fn   : "; { v=$(has "^require_gl_display()" $S/scripts/live_runs/00_env.sh); echo "${v:-MISSING}"; }
echo -n "  71_ extra args     : "; cnt "EXTRA_LAUNCH_ARGS" $S/scripts/live_runs/71_mpc_stack.sh
echo -n "  71_ executable     : "; test -x $S/scripts/live_runs/71_mpc_stack.sh && echo executable || echo "NOT EXECUTABLE"
echo "--- new in 1121 ---"
echo -n "  bug-295 installed  : "; { v=$(has "^free_thresh: 0.196" $I/data/maps/20260805/rtabmap_2d_final.yaml); echo "${v:-MISSING}"; }
echo -n "  bug-295 SSD copy   : "; { v=$(has "^free_thresh: 0.196" $SSD_MAP); echo "${v:-MISSING}"; }
echo -n "  rerun launch       : "; test -f $I/launch/visualization/rerun_bridge.launch.py && echo installed || echo MISSING
echo -n "  rerun config       : "; test -f $I/config/visualization/rerun_bridge.yaml && echo installed || echo MISSING
echo -n "  bug-297 sweep fix  : "; cnt "SignalHandlerOptions.NO" $S/scripts/analysis/bench_servo_sweep.py
echo -n "  plot_actuators.py  : "; test -f $S/scripts/analysis/plot_actuators.py && echo present || echo MISSING
echo -n "  fit steer baseline : "; { v=$(has "CFG_STEER_GAIN = -1.1448" $S/scripts/analysis/fit_actuators.py); echo "${v:-MISSING}"; }
echo -n "  retired notes gone : "; test ! -e $S/scripts/live_runs/NEXT_CHAT_PROMPT.md && test ! -e $S/scripts/live_runs/NEXT_CHAT_EKF_MAP_SEED.md && echo deleted || echo "STILL PRESENT"
echo "staged (1121)."
