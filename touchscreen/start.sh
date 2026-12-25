#!/bin/bash
set -e
PANEL_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export DISPLAY=:0
export XAUTHORITY=/var/run/lightdm/root/:0
export QT_XCB_GL_INTEGRATION=none QT_OPENGL=software
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
source "$PANEL_DIR/../scripts/setup_env.bash"
for attempt in $(seq 1 60); do
    if xset q >/dev/null 2>&1; then
        exec python3 "$PANEL_DIR/lab_panel.py"
    fi
    sleep 1
done
echo 'Physical HDMI desktop :0 is not ready' >&2
exit 1
