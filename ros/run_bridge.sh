#!/usr/bin/env bash
# Run the ProjectAirSim ROS 2 bridge against an already-running sim.
# The sim must be reachable at 127.0.0.1:8989/8990 (start it first with
# `labctl up --mode sitl-live` or sitl-batch --client none) or the node exits.
# Only ONE client may connect to the sim at a time — don't also run a mission
# Python client against the same sim while the bridge is up.
set -o pipefail
source /opt/ros/lyrical/setup.bash
source /home/serhiiseletskyi/ProjectAirSim/ros/install/setup.bash

SCENE=${SCENE:-scene_drone_sensors.jsonc}
SIM_CONFIG=${SIM_CONFIG:-/home/serhiiseletskyi/ProjectAirSim/client/python/example_user_scripts/sim_config}
VEHICLE=${VEHICLE:-Drone1}

exec ros2 run projectairsim_ros2_cpp projectairsim_ros2_cpp_node --ros-args \
  -p scene_config:="$SCENE" \
  -p sim_config_path:="$SIM_CONFIG" \
  -p vehicle_name:="$VEHICLE" \
  -p publish_tf:=true
