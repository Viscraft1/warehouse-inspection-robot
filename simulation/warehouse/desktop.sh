#!/bin/bash
set -e
RUNTIME=/tmp/digua-warehouse-sim
mkdir -p "$RUNTIME"
VNC_AUTH_FILE="$HOME/.vnc/warehouse_sim.pass"
if ! test -r "$VNC_AUTH_FILE"; then
    VNC_AUTH_FILE=/etc/.vnc/passwd
fi
if ! DISPLAY=:99 xdpyinfo >/dev/null 2>&1; then
    nohup Xvfb :99 -screen 0 1280x800x24 -ac -noreset -nolisten tcp > "$RUNTIME/desktop.log" 2>&1 < /dev/null &
    echo "$!" > "$RUNTIME/xvfb.pid"
    for attempt in {1..20}; do
        if DISPLAY=:99 xdpyinfo >/dev/null 2>&1; then break; fi
        sleep 0.2
    done
fi
DISPLAY=:99 xdpyinfo >/dev/null
if ! pgrep -f 'xfwm4 --compositor=off' >/dev/null; then
    nohup env DISPLAY=:99 dbus-run-session -- xfwm4 --compositor=off > "$RUNTIME/window-manager.log" 2>&1 < /dev/null &
fi
if ! pgrep -f 'x11vnc -display :99.*-rfbport 5901' >/dev/null; then
    test -r "$VNC_AUTH_FILE"
    nohup x11vnc -display :99 -rfbauth "$VNC_AUTH_FILE" -rfbport 5901 -forever -shared -noxdamage -loop > "$RUNTIME/vnc.log" 2>&1 < /dev/null &
    echo "$!" > "$RUNTIME/vnc.pid"
fi
echo "Simulation desktop: VNC port 5901 (authentication file: $VNC_AUTH_FILE)"
