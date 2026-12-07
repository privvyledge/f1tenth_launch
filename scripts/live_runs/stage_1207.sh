# stage_1207.sh -- bring a humble-devel-11232026 container to the git commit in the tarball.
# Supersedes stage_1121.sh. NEVER run stage_1121.sh on 11232026: its tarball carries the
# old lidar `frequency: 12.0` and silently reverts bug-302.
#
# The 11232026 image is the 1121 stage (4f4986e) plus ydlidar_X4.yaml only. Only
# f1tenth_launch changes here; f1tenth_system and imu_pipeline are unchanged. The VESC
# driver's tachometer-odometry build is NOT in this tarball: the vesc session stages it
# separately (default odom_speed_source:=erpm leaves odometry unchanged).
#
# Build the tarball on the workstation from a COMMITTED tree (git archive reads HEAD, so
# uncommitted edits are not in it), then copy it to gosling1:/mnt/f1tenth_ssd/shared_dir/:
#   cd <repo>; C=$(git rev-parse --short HEAD); T=$(mktemp -d)
#   git archive --format=tar -o $T/stage.tar HEAD -- CMakeLists.txt config data launch \
#     package.xml rviz scripts urdf ':(exclude)data/calibration' ':(exclude)data/maps/rtabmap'
#   echo $C > $T/.stage_commit; tar --append -f $T/stage.tar -C $T .stage_commit
#   gzip -c $T/stage.tar > f1tenth_stage_20261207.tgz; md5sum f1tenth_stage_20261207.tgz
#
# What changes on the car, relative to 11232026:
#   * AMCL/ekf_map parking-spot seed x/y (0.445, -0.575) -> (0.437, -0.537), yaw unchanged
#     at -1.4748 (c028f03, bug-299). Parked map->base_link should land on the new value.
#   * vesc_odom twist covariance vy 0.1 -> 0.01 (2a0f38d). Changes odometry/local; this is
#     why the stage must land BEFORE the B3 mapping drive.
#   * localizer_pf.yaml brought in line with the newer particle_filter node (a136c44).
#     particle_filter is off by default; with the image's older node the new keys are unused.
#   * bringup: localization/mapping/navigation_launch_delay arguments, same defaults (bd66bfb).
#   * scripts: 27_startup_timing.sh + startup_timing_probe.py (launch-delay test),
#     still_stop_fits.py / heading_from_scan.py (survey-fit protocol), survey_fit_protocol_v1.yaml,
#     topic_sets.sh (+joy in mapping/sysid), analysis/sign_check.py and the bench-sweep tools.
#
# Verify BEFORE `docker commit`:
#   1. bash /mnt/shared_dir/stage_1207.sh        (inside the container; ends "staged (1207).")
#      Every verify line must show a value, never MISSING.
#   2. Acceptance, car PARKED AT THE PARKING SPOT, cold launch with the usual command.
#      After the "[localization] seeding initialpose with (+0.437, -0.537, -84.50 deg)" line
#      and ~5 s more, map->base_link within ~1 cm / 0.3 deg of that pose; `ros2 bag info`
#      or a 30 s echo shows visual_slam/tracking/odometry at ~30 Hz BY MESSAGE COUNT.
#   3. Host: docker commit -m "stage_1207: AMCL seed, vy cov, launch delay args; f1tenth_launch <commit>" \
#        <container> privvyledge/f1tenth:humble-devel-<MMDD>2026
#      then point IMAGE= in ~/bolus_ws/f1tenth_launch.sh at it, keeping 11232026 as the
#      commented fallback and a dated .bak of the script.
#
# NO NETWORK (bug-263). NOT set -u: /opt/ros/humble/setup.bash reads an unbound var (bug-250).
# The verify block uses cnt()/has(), never a bare `grep -c` (see stage_0904.sh).
set -eo pipefail

cnt() { local pat="$1"; shift; grep -c "$pat" "$@" 2>/dev/null || true; }
has() { grep -o "$1" "$2" 2>/dev/null | head -1 || true; }

TGZ=/mnt/shared_dir/f1tenth_stage_20261207.tgz
W=/workspaces/f1tenth
S=$W/src/f1tenth_launch
I=$W/install/f1tenth_launch/share/f1tenth_launch

echo "=== 1. package tarball (carries data/maps/20260805 -- do NOT copy maps over it) ==="
test -f $TGZ || { echo "missing $TGZ"; exit 1; }
md5sum $TGZ
cd $S && tar xzf $TGZ
echo "  tarball commit: $(cat $S/.stage_commit 2>/dev/null || echo UNKNOWN)"

echo "=== 2. build ==="
source /opt/ros/humble/setup.bash
cd $W
colcon build --symlink-install --packages-select f1tenth_launch \
  --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -4

echo "=== 3. verify (config/launch from the INSTALLED tree; scripts/ is not installed, so from src) ==="
echo "--- carried from 11232026 ---"
echo -n "  bug-302 lidar freq : "; { v=$(has "frequency: 8.0" $I/config/sensors/ydlidar_X4.yaml); echo "${v:-MISSING}"; }
echo -n "  bug-295 free_thresh: "; { v=$(has "^free_thresh: 0.196" $I/data/maps/20260805/rtabmap_2d_final.yaml); echo "${v:-MISSING}"; }
echo -n "  amcl seed yaw      : "; { v=$(has "yaw: -1.4748" $I/config/localization/localizer_amcl.yaml); echo "${v:-MISSING}"; }
echo -n "  bug-248 constant_dt: "; { v=$(has "imu_filter_constant_dt': '0.005'" $I/launch/sensors/realsense_d435i.launch.py); echo "${v:-MISSING}"; }
echo -n "  bug-244 imu1 accel : "; { v=$(has "ax, ay, az DISABLED" $I/config/localization/ekf_odom.yaml); echo "${v:-MISSING}"; }
echo -n "  max_steering       : "; { v=$(has "max_steering', default=0.314" $I/launch/bringup.launch.py); echo "${v:-MISSING}"; }
echo -n "  container executor : "; { v=$(has "container_multi_threaded', default='False'" $I/launch/bringup.launch.py); echo "${v:-MISSING}"; }
echo -n "  bug-266 cloud rgb  : "; { v=$(grep -a -m1 "^FIELDS" $I/data/maps/20260805/cloud_voxel_0p05.pcd || true); echo "${v:-MISSING}"; }
echo "--- new in 1207 ---"
echo -n "  amcl seed x        : "; { v=$(has "x: 0.437" $I/config/localization/localizer_amcl.yaml); echo "${v:-MISSING}"; }
echo -n "  amcl seed y        : "; { v=$(has "y: -0.537" $I/config/localization/localizer_amcl.yaml); echo "${v:-MISSING}"; }
echo -n "  vesc vy covariance : "; { v=$(has "odom_twist_covariance_diagonal: \[0.01, 0.01," $I/config/vehicle/vesc.yaml); echo "${v:-MISSING}"; }
echo -n "  pf pose topic      : "; { v=$(has "pf/pose" $I/config/localization/localizer_pf.yaml); echo "${v:-MISSING}"; }
echo -n "  launch delay args  : "; cnt "_launch_delay = LaunchConfiguration" $I/launch/bringup.launch.py
echo -n "  27_ executable     : "; test -x $S/scripts/live_runs/27_startup_timing.sh && echo executable || echo "NOT EXECUTABLE"
echo -n "  timing probe       : "; test -f $S/scripts/live_runs/startup_timing_probe.py && echo present || echo MISSING
echo -n "  survey protocol    : "; test -f $S/scripts/live_runs/survey_fit_protocol_v1.yaml && echo present || echo MISSING
echo -n "  still_stop_fits    : "; { v=$(has "protocol" $S/scripts/live_runs/still_stop_fits.py); echo "${v:-MISSING}"; }
echo -n "  sign_check.py      : "; test -f $S/scripts/analysis/sign_check.py && echo present || echo MISSING
echo -n "  joy in topic sets  : "; { v=$(has "TOPICS_JOY" $S/scripts/live_runs/topic_sets.sh); echo "${v:-MISSING}"; }
echo "staged (1207)."
