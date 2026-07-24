#!/usr/bin/env bash
# End-to-end VIO lane via the PYTHON bridge (the C++ bridge hangs at LoadScene).
# sim + PX4 + py-bridge(sensors+flight) + OpenVINS mono -> record -> evo ATE/RPE.
# All components run as systemd --user units so a kill can't orphan them.
set -o pipefail
export XDG_RUNTIME_DIR=/run/user/1000
export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
OUT=${OUT:-/srv/lab/runs/vio-$(date +%Y%m%d-%H%M%S)}; mkdir -p "$OUT"
PB=/home/serhiiseletskyi/PX4-Autopilot/build/px4_sitl_default
OVCFG=/home/serhiiseletskyi/ov_ws/src/open_vins_ros2_jazzy/config/projectairsim/estimator_config.yaml
CAMT=/ProjectAirsim/Drone1/DownCamera/scene_camera
CHASET=/ProjectAirsim/Drone1/Chase/scene_camera
IMUT=/ProjectAirsim/Drone1/imu
GTT=/ProjectAirsim/Drone1/actual_pose
ODOM=/odomimu                    # OpenVINS publishes the estimate here (relative "odomimu")
VENV=/home/serhiiseletskyi/airsim-vio-venv
ENVNAME=${ENVNAME:-neighborhood} # realistic textured world so downward VIO can track features
ENVDIR=/srv/lab/envs/$ENVNAME
LAUNCHER=$(basename "$(ls "$ENVDIR"/*.sh 2>/dev/null | head -1)")

WINDOWED=${WINDOWED:-1}          # 1 = visible viewport, 0 = headless
VIEWER=${VIEWER:-1}              # 1 = pop up rqt camera-stream window
XAUTH=${XAUTHORITY:-/run/user/1000/.mutter-Xwaylandauth.A7ZQS3}
say(){ echo "[vio] $*"; }
stop_all(){ systemctl --user stop vio-px4 vio-pybridge vio-openvins vio-bag >/dev/null 2>&1;
            for p in $(pgrep -f 'Blocks-Linux-Shipping|px4_sitl_default/bin/px4|py_bridge.py|run_subscribe_msckf|ros2 bag|rqt_image_view'); do kill -9 "$p" 2>/dev/null; done; }
trap stop_all EXIT
stop_all; sleep 3

# bind topics into OpenVINS config (OpenVINS reads cam from imucam chain, IMU from imu chain)
sed -i "s#^\(\s*rostopic:\s*\).*#\1$CAMT#" "$(dirname "$OVCFG")/kalibr_imucam_chain.yaml"
sed -i "s#^\(\s*rostopic:\s*\).*#\1$IMUT#" "$(dirname "$OVCFG")/kalibr_imu_chain.yaml"

if [ "$WINDOWED" = 1 ]; then
  say "[1/6] sim: $ENVNAME WINDOWED (PRIME offload for hybrid GPU)..."
  env DISPLAY=:0 XAUTHORITY="$XAUTH" __NV_PRIME_RENDER_OFFLOAD=1 __VK_LAYER_NV_optimus=NVIDIA_only __GLX_VENDOR_LIBRARY_NAME=nvidia \
    bash -c "cd '$ENVDIR' && exec ./$LAUNCHER -windowed -ResX=1280 -ResY=720 -log" > "$OUT/sim.log" 2>&1 &
else
  say "[1/6] sim: $ENVNAME (headless)..."
  systemd-run --user --unit=vio-sim --collect --setenv=VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
    --working-directory="$ENVDIR" -- bash -c "exec ./$LAUNCHER -RenderOffScreen -log" >/dev/null 2>&1
fi
for i in $(seq 1 60); do ss -tln|grep -qE ':8989\b' && break; sleep 2; done
ss -tln|grep -qE ':8989\b' || { say "sim FAIL"; exit 1; }
sleep 6

say "[2/6] PX4..."
for i in $(seq 1 20); do ss -tan|grep -qE ':4560\b' || break; sleep 2; done
rm -rf "$OUT/px4rundir"; mkdir -p "$OUT/px4rundir"
systemd-run --user --unit=vio-px4 --collect --setenv=PX4_SIM_MODEL=iris --working-directory="$OUT/px4rundir" \
  -- bash -c "exec '$PB/bin/px4' -d '$PB/etc' -s etc/init.d-posix/rcS -t /home/serhiiseletskyi/PX4-Autopilot/test_data" >/dev/null 2>&1
for i in $(seq 1 30); do journalctl --user -u vio-px4 --no-pager 2>/dev/null | grep -q 'Waiting for simulator' && break; sleep 2; done

say "[3/6] python bridge (sensors + flight)..."
systemd-run --user --unit=vio-pybridge --collect \
  -- bash -c "source /opt/ros/lyrical/setup.bash; cd /home/serhiiseletskyi/ProjectAirSim/client/python/example_user_scripts; exec $VENV/bin/python /home/serhiiseletskyi/airsim-ci/vio/py_bridge.py" >/dev/null 2>&1
source /opt/ros/lyrical/setup.bash
for i in $(seq 1 40); do ros2 topic list 2>/dev/null | grep -q "$IMUT" && break; sleep 2; done
ros2 topic list 2>/dev/null | grep -q "$IMUT" || { say "bridge topics missing"; journalctl --user -u vio-pybridge --no-pager|tail -15; exit 1; }
CAMHZ=$(timeout 8 ros2 topic hz "$CAMT" 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
IMUHZ=$(timeout 8 ros2 topic hz "$IMUT" 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
say "    topics up: cam@${CAMHZ:-?}Hz imu@${IMUHZ:-?}Hz"

if [ "$VIEWER" = 1 ]; then
  say "    opening live render windows: Chase (3D external view) + DownCamera (VIO input)..."
  for i in $(seq 1 20); do ros2 topic list 2>/dev/null | grep -q "$CHASET" && break; sleep 1; done
  env DISPLAY=:0 XAUTHORITY="$XAUTH" bash -c "source /opt/ros/lyrical/setup.bash; exec ros2 run rqt_image_view rqt_image_view $CHASET" >/dev/null 2>&1 &
  env DISPLAY=:0 XAUTHORITY="$XAUTH" bash -c "source /opt/ros/lyrical/setup.bash; exec ros2 run rqt_image_view rqt_image_view $CAMT" >/dev/null 2>&1 &
fi

say "[4/6] OpenVINS + record..."
# run the estimator executable directly (the subscribe.launch.py needs ov_repub, which we didn't build)
systemd-run --user --unit=vio-openvins --collect \
  -- bash -c "source /opt/ros/lyrical/setup.bash; source /home/serhiiseletskyi/ov_ws/install/setup.bash; exec ros2 run ov_msckf run_subscribe_msckf --ros-args -p config_path:=$OVCFG -p use_stereo:=false -p max_cameras:=1 -p verbosity:=INFO" >/dev/null 2>&1
sleep 6
# record GT + estimate for evo, AND both camera streams for the video
# (Lyrical requires --topics; topics are no longer positional args)
systemd-run --user --unit=vio-bag --collect \
  -- bash -c "source /opt/ros/lyrical/setup.bash; cd $OUT; exec ros2 bag record --topics $GTT $ODOM $CAMT $CHASET -o bag" >/dev/null 2>&1

say "[5/6] flying (bridge drives it); waiting for FLIGHT DONE..."
for i in $(seq 1 150); do journalctl --user -u vio-pybridge --no-pager 2>/dev/null | grep -q 'FLIGHT DONE' && { say "    flight complete"; break; }; sleep 2; done
sleep 3
systemctl --user stop vio-bag >/dev/null 2>&1; sleep 2

say "[6/6] evaluate with evo..."
journalctl --user -u vio-openvins --no-pager > "$OUT/openvins.log" 2>&1
journalctl --user -u vio-pybridge --no-pager > "$OUT/bridge.log" 2>&1
source /home/serhiiseletskyi/airsim-venv/bin/activate
cd "$OUT"
evo_traj bag2 bag "$GTT" "$ODOM" --save_as_tum >/dev/null 2>&1
GT_TUM=$(ls *actual_pose*.tum 2>/dev/null|head -1); EST_TUM=$(ls *odomimu*.tum 2>/dev/null|head -1)
if [ -n "$GT_TUM" ] && [ -n "$EST_TUM" ]; then
  evo_ape tum "$GT_TUM" "$EST_TUM" -a -r trans_part --t_max_diff 0.05 --save_results ape.zip >ape.txt 2>&1
  evo_rpe tum "$GT_TUM" "$EST_TUM" -a -r trans_part --delta 1 --delta_unit m --t_max_diff 0.05 --save_results rpe.zip >rpe.txt 2>&1
  ATE=$(unzip -p ape.zip stats.json 2>/dev/null|python3 -c "import sys,json;print(round(json.load(sys.stdin)['rmse'],4))" 2>/dev/null)
  RPE=$(unzip -p rpe.zip stats.json 2>/dev/null|python3 -c "import sys,json;print(round(json.load(sys.stdin)['rmse'],4))" 2>/dev/null)
  echo "{\"ate_rmse_m\": ${ATE:-null}, \"rpe_rmse_m\": ${RPE:-null}, \"dir\": \"$OUT\"}" | tee metrics.json
  say "RESULT: ATE=${ATE} m  RPE=${RPE} m/m"
else
  say "NO VIO ESTIMATE — OpenVINS didn't output odometry"; echo "--- openvins tail ---"; tail -20 "$OUT/openvins.log"
fi
say "artifacts: $OUT"
