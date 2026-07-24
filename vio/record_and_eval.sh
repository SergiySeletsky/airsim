#!/usr/bin/env bash
# VIO evaluation: record GT + VIO-estimate trajectories from ROS 2, convert to
# TUM, and compute evo ATE/RPE. Assumes:
#   - the ProjectAirSim sim + PX4 + ROS 2 bridge are already up and publishing
#   - OpenVINS (ov_msckf) is running in mono mode, publishing /ov_msckf/odomimu
# Ground truth = the bridge's actual_pose (PoseStamped). Estimate = VIO odometry.
#
# Run the ROS parts from a ROS-sourced shell; evo runs from the py3.12 venv.
set -uo pipefail

DUR=${DUR:-60}                                   # seconds to record
OUTDIR=${OUTDIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/results/$(date +%Y%m%d-%H%M%S)}
GT_TOPIC=${GT_TOPIC:-/ProjectAirsim/Drone1/actual_pose}
EST_TOPIC=${EST_TOPIC:-/ov_msckf/odomimu}
VENV=${VENV:-/home/serhiiseletskyi/airsim-venv}
T_MAX_DIFF=${T_MAX_DIFF:-0.02}                   # matches the sim's 50 Hz /clock

mkdir -p "$OUTDIR"; cd "$OUTDIR"

echo "[vio-eval] recording ${DUR}s: GT=$GT_TOPIC EST=$EST_TOPIC"
ros2 bag record -o vio_eval "$GT_TOPIC" "$EST_TOPIC" &
BAGPID=$!
sleep "$DUR"
kill -INT "$BAGPID" 2>/dev/null; wait "$BAGPID" 2>/dev/null

echo "[vio-eval] converting to TUM + evaluating (evo in venv)"
source "$VENV/bin/activate"

# bag2 → two TUM files (evo names them after the topics, slashes→underscores)
evo_traj bag2 vio_eval "$GT_TOPIC" "$EST_TOPIC" --save_as_tum
GT_TUM=$(ls *actual_pose*.tum 2>/dev/null | head -1)
EST_TUM=$(ls *odomimu*.tum 2>/dev/null | head -1)
[ -n "$GT_TUM" ] && [ -n "$EST_TUM" ] || { echo "[vio-eval] FAIL: missing TUM export (VIO likely not publishing)"; exit 1; }

# ATE — SE3 Umeyama align, NO scale correction (VIO is metric)
evo_ape tum "$GT_TUM" "$EST_TUM" -va --align -r trans_part \
  --t_max_diff "$T_MAX_DIFF" --save_results ape_result.zip
# RPE — local drift per 1 m
evo_rpe tum "$GT_TUM" "$EST_TUM" -va --align -r trans_part \
  --delta 1 --delta_unit m --t_max_diff "$T_MAX_DIFF" --save_results rpe_result.zip

ATE=$(unzip -p ape_result.zip stats.json | python3 -c "import sys,json;print(json.load(sys.stdin)['rmse'])")
RPE=$(unzip -p rpe_result.zip stats.json | python3 -c "import sys,json;print(json.load(sys.stdin)['rmse'])")
echo "{\"ate_rmse_m\": $ATE, \"rpe_rmse_m\": $RPE, \"dir\": \"$OUTDIR\"}" | tee metrics.json
echo "[vio-eval] ATE RMSE=${ATE} m   RPE RMSE=${RPE} m/m"
echo "[vio-eval] results in $OUTDIR"
