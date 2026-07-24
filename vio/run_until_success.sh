#!/usr/bin/env bash
# Retry the VIO lane until it succeeds (arm + flight + OpenVINS odometry captured).
# The sim<->PX4 lockstep sync is an intermittent performance race on this box, so a
# fresh attempt usually works. Headless + no viewer to minimize load during the run.
set -o pipefail
export XDG_RUNTIME_DIR=/run/user/1000
N=${N:-5}
LOG=/home/serhiiseletskyi/airsim-ci/logs
for a in $(seq 1 "$N"); do
  echo "===== VIO attempt $a/$N ($(date +%H:%M:%S)) ====="
  WINDOWED=0 VIEWER=0 ENVNAME="${ENVNAME:-neighborhood}" \
    bash /home/serhiiseletskyi/airsim-ci/vio/run_vio_py.sh > "$LOG/vio-attempt-$a.log" 2>&1
  if grep -q '\[vio\] RESULT:' "$LOG/vio-attempt-$a.log"; then
    R=$(grep 'artifacts:' "$LOG/vio-attempt-$a.log" | awk '{print $NF}')
    echo "SUCCESS on attempt $a"; grep '\[vio\] RESULT:' "$LOG/vio-attempt-$a.log"; echo "run dir: $R"
    echo "$R" > /tmp/vio_success_dir.txt
    exit 0
  fi
  # classify the failure
  if journalctl --user -u vio-pybridge --no-pager 2>/dev/null | tail -20 | grep -q 'enable_api_control failed'; then
    echo "attempt $a: arm failed (lockstep sync) — retrying"
  else
    echo "attempt $a: no VIO estimate — retrying"
  fi
done
echo "FAILED after $N attempts"; exit 1
