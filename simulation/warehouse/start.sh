#!/bin/bash
set -e
SIM_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SIM_DIR/../.." && pwd)"
MAP_FILE="${1:-$REPO_DIR/maps/real/map_20261016_154335.yaml}"
export ROS_DOMAIN_ID=84
export ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=digua_warehouse_sim_84
bash "$SIM_DIR/desktop.sh"
export DISPLAY=:99
export QT_X11_NO_MITSHM=1
export QT_XCB_GL_INTEGRATION=xcb_glx
export QT_OPENGL=software
export LIBGL_DRI3_DISABLE=1
# Keep the RDK vendor EGL libraries out of the desktop simulator process.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
export LD_LIBRARY_PATH="/usr/lib/$(uname -m)-linux-gnu"
export LIBGL_ALWAYS_SOFTWARE=1
unset MESA_LOADER_DRIVER_OVERRIDE
export GALLIUM_DRIVER=llvmpipe
# Avoid software rendering filling every CPU core on the robot computer.
export LP_NUM_THREADS=2
export __GLX_VENDOR_LIBRARY_NAME=mesa
source /opt/ros/humble/setup.bash
if [ "${DIGUA_SIM_ORIGINAL_NAV:-0}" = 1 ] || [ "${DIGUA_SIM_PROFILE:-normal}" = lab-fast ]; then
    source "$REPO_DIR/install/local_setup.bash"
fi
python3 "$SIM_DIR/prepare.py" "$MAP_FILE" /tmp/digua-warehouse-sim
if [ "${DIGUA_SIM_PROFILE:-normal}" = lab-fast ]; then
    python3 "$SIM_DIR/fast_lab.py" /tmp/digua-warehouse-sim
fi
exec ros2 launch "$SIM_DIR/run.launch.py" "${@:2}"
