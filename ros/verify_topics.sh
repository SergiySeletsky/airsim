#!/usr/bin/env bash
# Verify the ProjectAirSim ROS 2 bridge is publishing the sensor topics the VIO
# lane needs. Run in a ROS-sourced shell while the sim + bridge are up.
set -o pipefail
source /opt/ros/lyrical/setup.bash
source /home/serhiiseletskyi/ProjectAirSim/ros/install/setup.bash 2>/dev/null

echo "=== all topics ==="
ros2 topic list -t

echo; echo "=== required-for-VIO checks ==="
need_hz(){ # topic label
  local hz; hz=$(timeout 8 ros2 topic hz "$1" 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
  [ -n "$hz" ] && echo "  OK   $2  ($1 @ ${hz} Hz)" || echo "  MISS $2  ($1 — no messages)"
}
need_once(){ timeout 6 ros2 topic echo "$1" --once >/dev/null 2>&1 && echo "  OK   $2  ($1)" || echo "  MISS $2  ($1)"; }

# Discover the exact names (they vary by scene/vehicle); grep the live list.
IMU=$(ros2 topic list 2>/dev/null | grep -iE 'imu' | head -1)
CAM=$(ros2 topic list 2>/dev/null | grep -iE 'downcamera.*(image|scene)|camera.*image' | grep -iv depth | head -1)
GT=$(ros2 topic list 2>/dev/null | grep -iE 'actual_pose|ground_truth' | head -1)

need_hz "${IMU:-/nonexistent-imu}" "IMU (for VIO)"
need_hz "${CAM:-/nonexistent-cam}" "camera image (for VIO)"
need_once "${GT:-/nonexistent-gt}" "ground-truth pose (evo reference)"
need_once /clock "sim /clock"
echo
echo "IMU=$IMU"
echo "CAM=$CAM"
echo "GT=$GT"
echo "(feed CAM->cam0 and IMU->imu0 in the OpenVINS config; record GT + /ov_msckf/odomimu for evo)"
