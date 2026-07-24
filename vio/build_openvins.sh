#!/usr/bin/env bash
# Build OpenVINS natively on ROS 2 Lyrical (Ubuntu 26.04) against system Ceres 2.2.
# Uses a Ceres-2.2-compatible fork because mainline OpenVINS breaks on Ceres >=2.1
# (LocalParameterization removed). Do NOT run OpenVINS's install_external_deps.sh.
set -eo pipefail   # NOT -u: ROS setup.bash references unset AMENT_TRACE_SETUP_FILES
source /opt/ros/lyrical/setup.bash
OV_WS=${OV_WS:-/home/serhiiseletskyi/ov_ws}
cd "$OV_WS"

colcon build --packages-select ov_core ov_init ov_msckf \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_ROS=ON
echo "=== build result ==="
source install/setup.bash && ros2 pkg executables ov_msckf
