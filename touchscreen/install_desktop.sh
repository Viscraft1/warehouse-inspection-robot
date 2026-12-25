#!/bin/bash
set -euo pipefail
PANEL_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [ "$(id -u)" != 0 ]; then
    echo 'Run this installer as root.' >&2
    exit 1
fi
# Reuse the X5 image's existing sunrise sudo permission; do not broaden sudoers.
runuser -u sunrise -- sudo -n -l /usr/bin/systemctl start digua-touchscreen.service >/dev/null
desktop_file=/home/sunrise/Desktop/打开巡检面板.desktop
install -d -o sunrise -g sunrise /home/sunrise/Desktop /home/sunrise/.local/share/applications
install -m 755 -o sunrise -g sunrise "$PANEL_DIR/digua-touchscreen.desktop" "$desktop_file"
install -m 644 -o sunrise -g sunrise "$PANEL_DIR/digua-touchscreen.desktop" \
    /home/sunrise/.local/share/applications/digua-touchscreen.desktop
desktop_env=(env DISPLAY=:0 XAUTHORITY=/home/sunrise/.Xauthority
    XDG_RUNTIME_DIR=/run/user/1000 DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus)
# XFCE 4.16 trusts executable launchers; this image has no GVfs metadata backend.
runuser -u sunrise -- "${desktop_env[@]}" xfconf-query -c xfce4-desktop \
    -p /desktop-icons/single-click --create --type bool --set true
echo 'Desktop launcher installed: 打开巡检面板 (single tap, no automatic robot motion)'
