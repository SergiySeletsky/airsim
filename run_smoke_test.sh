#!/usr/bin/env bash
# PX4-SITL-lockstep arm/takeoff/land smoke test — FULLY HOST-NATIVE, no containers.
#   sim:    prebuilt Blocks binary, headless on the host GPU
#   PX4:    v1.12.3 SITL native binary on the host
#   client: projectairsim in the host venv
# Everything is torn down and restarted per run — a PX4 v1.12.3 SITL instance
# never accepts a second simulator connection, so fresh processes are mandatory.
set -uo pipefail

BLOCKS_DIR=${BLOCKS_DIR:-$HOME/ProjectAirSimBinaries/Blocks/Blocks-Linux-UE5.2-PAS_v0.2.0}
PX4_SRC=${PX4_SRC:-$HOME/PX4-Autopilot}
PX4_BUILD=$PX4_SRC/build/px4_sitl_default
VENV=${VENV:-$HOME/airsim-venv}
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
CONFIG_DIR=${CONFIG_DIR:-$HOME/ProjectAirSim/client/python/example_user_scripts}
LOG_DIR=${LOG_DIR:-$SCRIPT_DIR/logs}
PX4_RUNDIR=${PX4_RUNDIR:-$SCRIPT_DIR/px4-rundir}

mkdir -p "$LOG_DIR"
STAMP=$(date +%Y%m%d-%H%M%S)
SIM_PID=""; PX4_PID=""

cleanup() {
  [ -n "$PX4_PID" ] && kill "$PX4_PID" 2>/dev/null
  [ -n "$SIM_PID" ] && kill "$SIM_PID" 2>/dev/null
  pkill -f Blocks-Linux 2>/dev/null
  pkill -f 'px4_sitl_default/bin/px4' 2>/dev/null
}
trap cleanup EXIT
cleanup
sleep 2

echo "[1/4] Starting Blocks headless on host GPU..."
( cd "$BLOCKS_DIR" && exec ./Blocks.sh -RenderOffScreen -log ) \
  > "$LOG_DIR/blocks-$STAMP.log" 2>&1 &
SIM_PID=$!
for i in $(seq 1 90); do ss -tln 2>/dev/null | grep -qE ':8989\b' && break; sleep 2; done
ss -tln | grep -qE ':8989\b' || { echo "FAIL: sim never opened 8989"; exit 1; }
echo "      sim up on 8989/8990"

# tcp/4560 must be fully clear (incl. TIME_WAIT from a previous run) or the sim's
# px4-api bind fails silently at scene load and every service call throws.
for i in $(seq 1 45); do ss -tan 2>/dev/null | grep -qE ':4560\b' || break; sleep 2; done
ss -tan | grep -qE ':4560\b' && { echo "FAIL: tcp/4560 still occupied"; exit 1; }

echo "[2/4] Starting PX4 SITL v1.12.3 native (host)..."
rm -rf "$PX4_RUNDIR"; mkdir -p "$PX4_RUNDIR"
( cd "$PX4_RUNDIR" && exec env PX4_SIM_MODEL=iris \
    "$PX4_BUILD/bin/px4" -d "$PX4_BUILD/etc" \
    -s etc/init.d-posix/rcS -t "$PX4_SRC/test_data" ) \
  > "$LOG_DIR/px4-$STAMP.log" 2>&1 &
PX4_PID=$!
for i in $(seq 1 30); do
  grep -q 'Waiting for simulator' "$LOG_DIR/px4-$STAMP.log" 2>/dev/null && break
  kill -0 "$PX4_PID" 2>/dev/null || { echo "FAIL: PX4 exited early"; tail -15 "$LOG_DIR/px4-$STAMP.log"; exit 1; }
  sleep 2
done
grep -q 'Waiting for simulator' "$LOG_DIR/px4-$STAMP.log" \
  || { echo "FAIL: PX4 never reached simulator wait"; tail -15 "$LOG_DIR/px4-$STAMP.log"; exit 1; }
echo "      PX4 listening on tcp/4560"

echo "[3/4] Running smoke test..."
( cd "$CONFIG_DIR" && timeout 300 "$VENV/bin/python" "$SCRIPT_DIR/smoke_test_px4.py" ) \
  2>&1 | tee "$LOG_DIR/smoke-$STAMP.log"
RESULT=${PIPESTATUS[0]}

echo "[4/4] Teardown."
if [ "$RESULT" -eq 0 ]; then echo "SMOKE TEST: PASS"; else echo "SMOKE TEST: FAIL (exit $RESULT)"; fi
exit "$RESULT"
