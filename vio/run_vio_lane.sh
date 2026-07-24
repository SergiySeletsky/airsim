#!/usr/bin/env bash
# End-to-end VIO lane (host-native, no containers):
#   sim (Blocks headless) -> ProjectAirSim ROS 2 bridge (sensors + flight services)
#   -> OpenVINS ov_msckf (mono) -> fly a VIO-friendly box via bridge services
#   -> record GT + estimate -> evo ATE/RPE.
# The bridge is the sim's single client AND commands the drone over ROS, so no
# PX4 and no client conflict. Run from a plain shell (it sources ROS itself).
set -o pipefail   # not -u (ROS setup.bash)

OV_CONFIG=${OV_CONFIG:-/home/serhiiseletskyi/ov_ws/src/open_vins_ros2_jazzy/config/projectairsim/estimator_config.yaml}
CAM_CHAIN=$(dirname "$OV_CONFIG")/kalibr_imucam_chain.yaml
ENVDIR=${ENVDIR:-/srv/lab/envs/blocks-ue5.2}
SCENE=${SCENE:-scene_basic_drone.jsonc}
SIM_CONFIG=/home/serhiiseletskyi/ProjectAirSim/client/python/example_user_scripts/sim_config
VENV=/home/serhiiseletskyi/airsim-venv
OUT=${OUT:-/srv/lab/runs/vio-$(date +%Y%m%d-%H%M%S)}; mkdir -p "$OUT"
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json

cleanup(){ pkill -f ov_msckf 2>/dev/null; pkill -f projectairsim_ros2_cpp_node 2>/dev/null; pkill -f Blocks-Linux 2>/dev/null; pkill -f 'ros2 bag' 2>/dev/null; }
trap cleanup EXIT
cleanup; sleep 2

source /opt/ros/lyrical/setup.bash
source /home/serhiiseletskyi/ProjectAirSim/ros/install/setup.bash
source /home/serhiiseletskyi/ov_ws/install/setup.bash

echo "[1/6] sim headless..."
( cd "$ENVDIR" && ./*.sh -RenderOffScreen -log ) >"$OUT/sim.log" 2>&1 &
for i in $(seq 1 60); do ss -tln | grep -qE ':8989\b' && break; sleep 2; done
ss -tln | grep -qE ':8989\b' || { echo "sim FAIL"; exit 1; }

echo "[2/6] bridge (sensors + flight services)..."
ros2 run projectairsim_ros2_cpp projectairsim_ros2_cpp_node --ros-args \
  -p scene_config:="$SCENE" -p sim_config_path:="$SIM_CONFIG" \
  -p vehicle_name:=Drone1 -p publish_tf:=true >"$OUT/bridge.log" 2>&1 &
# wait for the vehicle's topics to appear
for i in $(seq 1 40); do ros2 topic list 2>/dev/null | grep -qiE 'imu' && break; sleep 2; done

CAM=$(ros2 topic list 2>/dev/null | grep -iE 'downcamera.*(scene|image)' | grep -iv 'depth\|info' | head -1)
IMU=$(ros2 topic list 2>/dev/null | grep -iE '/imu$|imu_kinematics|/imu\b' | head -1)
echo "  CAM=$CAM"; echo "  IMU=$IMU"
[ -n "$CAM" ] && [ -n "$IMU" ] || { echo "bridge topics missing"; ros2 topic list; exit 1; }

# bind discovered topics into the OpenVINS config
sed -i "s#^\(\s*rostopic:\s*\).*#\1$CAM#" "$CAM_CHAIN"
sed -i "s#^\(topic_imu:\s*\).*#\1\"$IMU\"#" "$OV_CONFIG"

echo "[3/6] OpenVINS ov_msckf (mono)..."
ros2 launch ov_msckf subscribe.launch.py config_path:="$OV_CONFIG" \
  use_stereo:=false max_cameras:=1 rviz_enable:=false >"$OUT/openvins.log" 2>&1 &
sleep 8

echo "[4/6] record + fly VIO box via bridge services..."
GT=$(ros2 topic list 2>/dev/null | grep -iE 'actual_pose' | head -1)
ros2 bag record -o "$OUT/bag" "$GT" /ov_msckf/odomimu >"$OUT/bag.log" 2>&1 &
sleep 2
svc(){ timeout 60 ros2 service call "$1" "$2" "$3" >/dev/null 2>&1 && echo "  ok $1"; }
TK=$(ros2 service list 2>/dev/null | grep -iE 'Takeoff$' | head -1)
MV=$(ros2 service list 2>/dev/null | grep -iE 'MoveToPosition$' | head -1)
LD=$(ros2 service list 2>/dev/null | grep -iE 'Land$' | head -1)
svc "$TK" projectairsim_ros2_cpp/srv/Takeoff '{wait_on_last_task: true}'
# lawnmower box (lateral translation over textured ground = good mono-VIO observability)
for wp in "8 0 -6" "8 8 -6" "0 8 -6" "0 0 -6" "8 0 -8" "0 0 -6"; do
  read -r X Y Z <<<"$wp"
  svc "$MV" projectairsim_ros2_cpp/srv/MoveToPosition "{x: $X, y: $Y, z: $Z, velocity: 2.0, timeout_sec: 20, drive_train_type: 0, yaw_is_rate: false, yaw: 0, lookahead: -1, adaptive_lookahead: 0, wait_on_last_task: true}"
done
svc "$LD" projectairsim_ros2_cpp/srv/Land '{wait_on_last_task: true}'

echo "[5/6] stop recording + evaluate with evo..."
pkill -f 'ros2 bag'; sleep 3
source "$VENV/bin/activate"
cd "$OUT"
evo_traj bag2 bag "$GT" /ov_msckf/odomimu --save_as_tum >/dev/null 2>&1
GT_TUM=$(ls *actual_pose*.tum 2>/dev/null | head -1); EST_TUM=$(ls *odomimu*.tum 2>/dev/null | head -1)
if [ -n "$GT_TUM" ] && [ -n "$EST_TUM" ]; then
  evo_ape tum "$GT_TUM" "$EST_TUM" -a -r trans_part --t_max_diff 0.02 --save_results ape.zip >ape.txt 2>&1
  evo_rpe tum "$GT_TUM" "$EST_TUM" -a -r trans_part --delta 1 --delta_unit m --t_max_diff 0.02 --save_results rpe.zip >rpe.txt 2>&1
  ATE=$(unzip -p ape.zip stats.json 2>/dev/null | python3 -c "import sys,json;print(round(json.load(sys.stdin)['rmse'],4))" 2>/dev/null)
  RPE=$(unzip -p rpe.zip stats.json 2>/dev/null | python3 -c "import sys,json;print(round(json.load(sys.stdin)['rmse'],4))" 2>/dev/null)
  echo "{\"ate_rmse_m\": ${ATE:-null}, \"rpe_rmse_m\": ${RPE:-null}}" | tee metrics.json
else
  echo "NO VIO ESTIMATE — check $OUT/openvins.log (init/convergence)"; tail -15 "$OUT/openvins.log"
fi
echo "[6/6] done. artifacts in $OUT"
