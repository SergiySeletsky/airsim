#!/usr/bin/env bash
# Launch the FULL simulation in a visible 3D window and fly the drone, so the
# user can watch. Windowed present on this hybrid GPU needs the PRIME vars and
# must NOT pin VK_ICD. Leaves sim+PX4+bridge running after the flight.
set -o pipefail
export XDG_RUNTIME_DIR=/run/user/1000
ENVNAME=${ENVNAME:-neighborhood}
ENVDIR=/srv/lab/envs/$ENVNAME
LAUNCHER=$(basename "$(ls "$ENVDIR"/*.sh 2>/dev/null | head -1)")
XAUTH=${XAUTHORITY:-/run/user/1000/.mutter-Xwaylandauth.A7ZQS3}
PB=/home/serhiiseletskyi/PX4-Autopilot/build/px4_sitl_default
VENV=/home/serhiiseletskyi/airsim-vio-venv
say(){ echo "[visual] $*"; }

for p in $(pgrep -f 'Blocks-Linux-Shipping|AirSimNH|DynamicCity|LandscapeMountains|px4_sitl_default/bin/px4|py_bridge.py|run_subscribe_msckf'); do kill -9 "$p" 2>/dev/null; done
systemctl --user stop vio-sim vio-px4 vio-pybridge vio-openvins vio-bag 2>/dev/null
sleep 3

say "[1/3] launching $ENVNAME in a WINDOWED 3D viewport (watch your screen)..."
env DISPLAY=:0 XAUTHORITY="$XAUTH" __NV_PRIME_RENDER_OFFLOAD=1 __VK_LAYER_NV_optimus=NVIDIA_only __GLX_VENDOR_LIBRARY_NAME=nvidia \
  bash -c "cd '$ENVDIR' && exec ./$LAUNCHER -windowed -ResX=1600 -ResY=900 -log" > /tmp/visual_sim.log 2>&1 &
for i in $(seq 1 60); do ss -tln|grep -qE ':8989\b' && break; sleep 2; done
if ! ss -tln|grep -qE ':8989\b'; then say "sim FAILED to open ports"; tail -6 /tmp/visual_sim.log; exit 1; fi
sleep 5
if grep -q 'DEVICE_LOST\|Signal 11' /tmp/visual_sim.log; then say "sim CRASHED (Vulkan device-lost)"; exit 2; fi
say "      window up (1600x900)"

say "[2/3] starting PX4..."
for i in $(seq 1 15); do ss -tan|grep -qE ':4560\b' || break; sleep 1; done
rm -rf /tmp/visual_px4; mkdir -p /tmp/visual_px4
systemd-run --user --unit=vio-px4 --collect --setenv=PX4_SIM_MODEL=iris --working-directory=/tmp/visual_px4 \
  -- bash -c "exec '$PB/bin/px4' -d '$PB/etc' -s etc/init.d-posix/rcS -t /home/serhiiseletskyi/PX4-Autopilot/test_data" >/dev/null 2>&1
for i in $(seq 1 25); do journalctl --user -u vio-px4 --no-pager 2>/dev/null | grep -q 'Waiting for simulator' && break; sleep 2; done

say "[3/3] connecting bridge — the drone will arm and fly a box over the world..."
systemd-run --user --unit=vio-pybridge --collect \
  -- bash -c "source /opt/ros/lyrical/setup.bash; cd /home/serhiiseletskyi/ProjectAirSim/client/python/example_user_scripts; exec $VENV/bin/python /home/serhiiseletskyi/airsim-ci/vio/py_bridge.py" >/dev/null 2>&1

for i in $(seq 1 120); do
  grep -q 'DEVICE_LOST\|Signal 11' /tmp/visual_sim.log && { say "sim crashed mid-flight (device-lost)"; exit 2; }
  journalctl --user -u vio-pybridge --no-pager 2>/dev/null | grep -q 'FLIGHT DONE' && { say "flight complete — window stays up to explore"; exit 0; }
  journalctl --user -u vio-pybridge --no-pager 2>/dev/null | grep -q 'arm failed' && { say "arm failed (lockstep race) — window is up but drone idle; rerun to retry"; exit 3; }
  sleep 2
done
say "still flying / arming — window is up"
