#!/bin/bash
# Run one isolated scenario; each invocation starts a fresh simulator.
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
SCENARIO="${1:-none}"
case "$SCENARIO" in none|box|wall) ;; *) echo 'Usage: bash accept_lab.sh [none|box|wall]' >&2; exit 2;; esac
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=digua_warehouse_sim_84
export DIGUA_SIM_PROFILE=lab-fast DIGUA_SIM_OBSTACLE="$SCENARIO"
export DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2
set +u
source /opt/ros/humble/setup.bash
source "$REPO/install/local_setup.bash"
set -u
RUNTIME="/tmp/digua-warehouse-sim"
mkdir -p "$RUNTIME"
exec 9>"$RUNTIME/acceptance.lock"
flock -n 9 || { echo 'Another acceptance run is active' >&2; exit 1; }
XVFB_PID=''
SIM_PID=''
cleanup() {
    if [ -n "$SIM_PID" ]; then
        kill -INT -- "-$SIM_PID" 2>/dev/null || true
        wait "$SIM_PID" 2>/dev/null || true
    fi
    if [ -n "$XVFB_PID" ]; then kill "$XVFB_PID" 2>/dev/null || true; fi
}
trap cleanup EXIT
if ! xdpyinfo -display :99 >/dev/null 2>&1; then
    Xvfb :99 -screen 0 1280x800x24 -ac -noreset -nolisten tcp >"$RUNTIME/accept-xvfb.log" 2>&1 &
    XVFB_PID=$!
    for attempt in {1..30}; do
        xdpyinfo -display :99 >/dev/null 2>&1 && break
        sleep .2
    done
fi
xdpyinfo -display :99 >/dev/null
python3 "$HERE/prepare.py" "$REPO/maps/real/labmap.yaml" "$RUNTIME"
python3 "$HERE/fast_lab.py" "$RUNTIME"
setsid ros2 launch "$HERE/run.launch.py" rviz:=false >"$RUNTIME/accept-$SCENARIO.log" 2>&1 &
SIM_PID=$!
sleep 10
kill -0 "$SIM_PID"
TEST=test_fast_lab.py
if [ "$SCENARIO" = wall ]; then TEST=test_blocked_lab.py; fi
REPORT=/tmp/codex-fast-lab-report.json
if [ "$SCENARIO" = wall ]; then REPORT=/tmp/codex-blocked-lab-report.json; fi
rm -f -- "$REPORT" "$RUNTIME/accept-$SCENARIO.json"
RESULT=0
python3 "$HERE/$TEST" || RESULT=$?
if [ -f "$REPORT" ]; then
    cp "$REPORT" "$RUNTIME/accept-$SCENARIO.json"
    echo "Report: $RUNTIME/accept-$SCENARIO.json"
fi
exit "$RESULT"
