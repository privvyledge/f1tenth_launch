#!/usr/bin/env bash
# topic_sets.sh — the single source of truth for which topics each phase
# records and verifies. Sourced after 00_env.sh (needs $NS / ns_topic).
#
# Every name here was traced to the launch file that publishes it, not to
# documentation. Key derivations:
#   lidar/*        ydlidar.launch.py pushes namespace 'lidar' (not a remap)
#   vehicle/*      vehicle.launch.py pushes namespace 'vehicle'
#   odometry/local ekf_odom.launch.py remaps odometry/filtered -> odometry/local
#   odometry/global ekf_map.launch.py  remaps odometry/filtered -> odometry/global
#   ackermann chain  teleop|drive|estop|safety -> ackermann_drive
#                    -> vehicle/ackermann_cmd -> vehicle/commands/*

# --------------------------------------------------------------- helpers ----
# _ns expands a list of relative topics into absolute namespaced ones.
_ns() { local t; for t in "$@"; do printf '/%s/%s\n' "$NS" "${t#/}"; done; }

# ------------------------------------------------------------------- TF ----
TOPICS_TF=$(_ns tf tf_static)

# --------------------------------------------------------------- LiDAR ----
TOPICS_LIDAR=$(_ns \
  lidar/scan \
  lidar/scan_filtered)

# -------------------------------------------------------------- camera ----
# Raw streams only. The colored pointcloud is opt-in (TOPICS_CAMERA_CLOUD)
# because publish_realsense_pointcloud defaults False and the cloud is by far
# the largest topic on the vehicle.
TOPICS_CAMERA=$(_ns \
  camera/color/image_raw \
  camera/color/camera_info \
  camera/aligned_depth_to_color/image_raw \
  camera/aligned_depth_to_color/camera_info \
  camera/infra1/image_rect_raw \
  camera/infra1/camera_info \
  camera/infra2/image_rect_raw \
  camera/infra2/camera_info \
  camera/imu \
  camera/imu/filtered)

TOPICS_CAMERA_CLOUD=$(_ns camera/depth/color/points)

# With SPLITTER=True the emitter flashes frame by frame and the realsense splitter
# publishes the emitter-on depth registered to colour (dense, 30 Hz) and the
# emitter-off IR pair VSLAM uses. The raw 60 Hz streams then alternate dense and
# sparse frames, so an offline RGB-D map needs the splitter's depth instead.
TOPICS_CAMERA_SPLITTER=$(_ns \
  camera/realsense_splitter_node/output/depth_registered \
  camera/realsense_splitter_node/output/depth_registered/camera_info \
  camera/realsense_splitter_node/output/infra_1 \
  camera/realsense_splitter_node/output/infra_2)

# The camera IMU alone, without a single image stream. Recording the D435i's
# image topics costs ~125 MB/s and, measured on armA_loop_212826 (2026-09-01),
# starves librealsense's USB thread: the infra1/infra2 pair stopped 4.9 s after
# the recorder opened and resumed 1.1 s after it closed, taking Isaac VSLAM with
# it (107 frames over 214 s against the EKF's 6415). Colour and depth were
# unaffected, so the failure is silent unless the IR counts are checked. A bag
# that only needs the IMU must not pay that price.
TOPICS_CAMERA_IMU=$(_ns \
  camera/imu \
  camera/imu/filtered)

# Everything a consumer needs to re-derive geometry offline: the unaligned
# depth stream (aligned_depth_to_color is resampled into the colour intrinsics
# and loses the native depth FOV), and the latched inter-stream extrinsics the
# RealSense driver publishes once at startup. Only worth recording for the
# detection dataset; the phase bags don't need them.
TOPICS_CAMERA_CALIB=$(_ns \
  camera/depth/image_rect_raw \
  camera/depth/camera_info \
  camera/extrinsics/depth_to_color \
  camera/extrinsics/depth_to_infra1 \
  camera/extrinsics/depth_to_infra2)

# Latched URDF. Lets a downstream repo rebuild the full kinematic chain (and
# every camera_link -> optical_frame hop) without this package checked out.
TOPICS_DESCRIPTION=$(_ns robot_description)

# ------------------------------------------------------- vehicle / VESC ----
# `vehicle/sensors/imu/data` was listed here until 2026-08-05 and does not
# exist: there is no filter node for the VESC IMU (the only IMU filter running
# is realsense_imu_filter, which serves the camera). The VESC driver publishes
# three streams instead, all at ~97 Hz — the native VescImuStamped form, the
# sensor_msgs/Imu view of it, and the magnetometer, which was being dropped.
# Verified against a live driver, not against the launch file.
TOPICS_VEHICLE=$(_ns \
  vehicle/sensors/imu \
  vehicle/sensors/imu/raw \
  vehicle/sensors/imu/mag \
  vehicle/sensors/core \
  vehicle/vesc_odom)

# The full actuation chain, in order. Recording all four links is what lets you
# prove after the fact where a command was dropped.
TOPICS_ACTUATOR=$(_ns \
  teleop \
  drive \
  estop \
  safety \
  ackermann_drive \
  vehicle/ackermann_cmd \
  vehicle/commands/motor/speed \
  vehicle/commands/servo/position \
  cmd_vel)

# --------------------------------------------------------------- joystick ----
# The operator's button presses, on the bag's own clock: a survey-fit drive labels
# each sticker placement with them (still_stop_fits.py --protocol).
TOPICS_JOY=$(_ns joy)

# ------------------------------------------------------------ odometry ----
TOPICS_ODOM_LOCAL=$(_ns \
  odometry/local \
  odom/rf2o)

TOPICS_ODOM_VSLAM=$(_ns \
  visual_slam/tracking/odometry \
  visual_slam/vis/slam_odometry)

# ------------------------------------------------- global localization ----
# The set specifically called out for verification after mapping.
TOPICS_GLOBAL_LOC=$(_ns \
  map \
  amcl_pose \
  particle_cloud \
  odometry/global \
  initialpose)

# ---------------------------------------------------------------- nav2 ----
TOPICS_NAV2=$(_ns \
  plan \
  local_plan \
  global_costmap/costmap \
  local_costmap/costmap \
  goal_pose \
  cmd_vel_nav \
  cmd_vel_smoothed)

# --------------------------------------------------------------- SLAM ----
TOPICS_SLAM_2D=$(_ns \
  map \
  slam_toolbox/graph_visualization)

# No rtabmap/ prefix: the node runs as __ns:=/<ns> __node:=rtabmap, and relative
# topic names resolve against the namespace rather than the node name, so these
# publish on /<ns>/grid_prob_map etc. Verified against a live offline pass.
TOPICS_RTABMAP=$(_ns \
  grid_map \
  grid_prob_map \
  cloud_map \
  mapData \
  localization_pose)

# ------------------------------------------------------------ bundles ----
# set_for <phase> — echoes the newline-separated topic list for a phase.
set_for() {
  case "$1" in
    sensors)
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_CAMERA" \
                    "$TOPICS_VEHICLE" "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL" ;;
    sensors_cloud)
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_CAMERA" \
                    "$TOPICS_CAMERA_CLOUD" "$TOPICS_VEHICLE" \
                    "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL" ;;
    detection)
      # Perception-only dataset for the downstream detection/segmentation
      # repos. Deliberately omits TOPICS_VEHICLE and TOPICS_ACTUATOR: this set
      # is recorded with the VESC disconnected, so those topics never appear
      # and listing them would only manufacture preflight failures. VSLAM odom
      # is included only on the GPU path, where it actually publishes.
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_CAMERA" \
                    "$TOPICS_CAMERA_CLOUD" "$TOPICS_CAMERA_CALIB" \
                    "$TOPICS_DESCRIPTION" "$TOPICS_ODOM_LOCAL"
      if [[ "${USE_GPU,,}" == "true" ]]; then
        printf '%s\n' "$TOPICS_ODOM_VSLAM"
      fi
      # Added only when the VESC is actually connected and the vehicle stack is
      # launched. TOPICS_ACTUATOR stays out either way: with the command_gate
      # disabled nothing publishes a drive command, so those topics would be
      # silent by construction.
      if [[ "${DETECTION_WITH_VEHICLE:-false}" == "true" ]]; then
        printf '%s\n' "$TOPICS_VEHICLE"
      fi
      ;;
    mapping)
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_CAMERA" \
                    "$TOPICS_VEHICLE" "$TOPICS_ACTUATOR" \
                    "$TOPICS_ODOM_LOCAL" "$TOPICS_ODOM_VSLAM" "$TOPICS_JOY"
      if [[ "${SPLITTER,,}" == "true" ]]; then
        printf '%s\n' "$TOPICS_CAMERA_SPLITTER"
      fi
      ;;
    drive)
      # The multi-bag driven-session set (25_drive_session.sh): offline mapping
      # AND trajectory-tracking runs are recorded with one identical set, so the
      # bags are interchangeable downstream and only the name differs.
      #
      # Superset of `mapping`, plus everything a repo that does NOT have
      # f1tenth_launch checked out needs to reconstruct geometry on its own:
      # the colored pointcloud, the native (unaligned) depth stream, the
      # inter-stream extrinsics, and the latched URDF. Global-localization
      # topics are deliberately absent — no map exists yet, so amcl_pose /
      # odometry/global would be empty by construction and would only
      # manufacture preflight failures.
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_CAMERA" \
                    "$TOPICS_CAMERA_CLOUD" "$TOPICS_CAMERA_CALIB" \
                    "$TOPICS_DESCRIPTION" "$TOPICS_VEHICLE" \
                    "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL"
      if [[ "${USE_GPU,,}" == "true" ]]; then
        printf '%s\n' "$TOPICS_ODOM_VSLAM"
      fi
      ;;
    localization)
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_VEHICLE" \
                    "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL" \
                    "$TOPICS_ODOM_VSLAM" "$TOPICS_GLOBAL_LOC" ;;
    nav2)
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_VEHICLE" \
                    "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL" \
                    "$TOPICS_GLOBAL_LOC" "$TOPICS_NAV2" ;;
    sysid)
      # Actuator identification and fusion checks on a driven bag: everything
      # fit_actuators.py scores against (gyro-z, sensors/core, servo/position,
      # the ackermann chain) plus the three odometry sources needed to attribute
      # a heading change, plus the camera IMU for the remove_imu_bias question.
      # No image streams at all -- see TOPICS_CAMERA_IMU for why that matters.
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_VEHICLE" \
                    "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL" \
                    "$TOPICS_CAMERA_IMU" "$TOPICS_JOY"
      if [[ "${USE_GPU,,}" == "true" ]]; then
        printf '%s\n' "$TOPICS_ODOM_VSLAM"
      fi
      ;;
    mpc)
      # VSLAM odometry is included so a heading question asked of this bag can
      # be answered. odom/rf2o and odometry/local are not independent -- rf2o is
      # fused into the EKF -- so without a third source a heading change cannot
      # be attributed to rf2o rather than to the fusion. Only publishes on the
      # GPU path, same guard as the other sets.
      printf '%s\n' "$TOPICS_TF" "$TOPICS_LIDAR" "$TOPICS_VEHICLE" \
                    "$TOPICS_ACTUATOR" "$TOPICS_ODOM_LOCAL" \
                    "$TOPICS_GLOBAL_LOC"
      if [[ "${USE_GPU,,}" == "true" ]]; then
        printf '%s\n' "$TOPICS_ODOM_VSLAM"
      fi
      ;;
    *) err "unknown topic set: $1"; return 1 ;;
  esac
}

# set_array <phase> — populates the global array TOPIC_LIST, blank lines
# stripped, for passing to `ros2 bag record`.
set_array() {
  mapfile -t TOPIC_LIST < <(set_for "$1" | sed '/^[[:space:]]*$/d')
}

# ------------------------------------------ expected minimum rates (Hz) ----
# Used by 10_preflight.sh and the in-run monitors. Values are conservative
# floors observed on the Jetson Orin, not nominal spec rates: the YDLidar X4 is
# configured for 12 Hz but delivers ~8 Hz under USB/CPU load, and the RealSense
# colour stream runs ~36 Hz against a nominal 30.
declare -A MIN_RATE=(
  ["lidar/scan"]=5
  ["lidar/scan_filtered"]=5
  ["camera/color/image_raw"]=10
  ["camera/aligned_depth_to_color/image_raw"]=10
  ["camera/infra1/image_rect_raw"]=10
  ["camera/infra2/image_rect_raw"]=10
  ["camera/depth/image_rect_raw"]=10
  ["camera/depth/color/points"]=5
  ["camera/imu/filtered"]=50
  ["vehicle/sensors/imu"]=50
  ["vehicle/sensors/imu/raw"]=50
  ["vehicle/sensors/imu/mag"]=50
  ["vehicle/sensors/core"]=20
  ["vehicle/vesc_odom"]=20
  ["odometry/local"]=20
  ["odom/rf2o"]=5
  ["visual_slam/tracking/odometry"]=15
  ["ackermann_drive"]=20
  ["vehicle/ackermann_cmd"]=20
  ["amcl_pose"]=0.5
  ["particle_cloud"]=0.5
  ["odometry/global"]=5
)
