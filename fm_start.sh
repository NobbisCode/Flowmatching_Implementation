#!/usr/bin/env bash
# Roboter-Software mit unserer SLAM-Config starten (auf dem Roboter, statt scoutlaunch / fmlaunch):
# Motoren, Lidar, Odometrie und SLAM mit config/slam_fast_karte5s.yaml.
# Bricht ab, wenn die Roboter-Software oder ein SLAM schon läuft, denn zwei SLAMs stören sich gegenseitig.
#
#   ./fm_start.sh                              # Standard
#   ./fm_start.sh config/slam_fast.yaml        # andere SLAM-Config
#
# Ctrl+C beendet alles. Jeder Start beginnt mit einer neuen Karte, RViz danach neu öffnen.
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$(realpath -m "${1:-$REPO/config/slam_fast_karte5s.yaml}")"
if [ ! -f "$CONFIG" ]; then
    echo "SLAM-Config nicht gefunden: $CONFIG" >&2
    exit 1
fi

# 1) auf diesem Rechner
LAEUFT="$(pgrep -af '/ros2 launch scoutmini_launch|/async_slam_toolbox_node|/rplidar_node|/scout_base_node' || true)"
if [ -n "$LAEUFT" ]; then
    echo "Abbruch: Die Roboter-Software läuft schon (PID, Programm):" >&2
    cut -c1-110 <<<"$LAEUFT" >&2
    echo "Erst dort mit Ctrl+C beenden. Gehört sie jemand anderem, vorher fragen." >&2
    exit 1
fi

source /opt/ros/lyrical/setup.bash
source "$HOME/scout_ws/install/setup.bash"

# 2) auf anderen Rechnern im Netz
echo "==> Prüfe, ob im Netz schon ein SLAM läuft ..."
NODES="$(timeout 20 ros2 node list --no-daemon --spin-time 4 2>/dev/null || true)"
if grep -qx /slam_toolbox <<<"$NODES"; then
    echo "Abbruch: Auf einem anderen Rechner im Netz läuft schon ein SLAM (/slam_toolbox)." >&2
    exit 1
fi

echo "==> Starte mit SLAM-Config $CONFIG"
exec ros2 launch scoutmini_launch scoutmini.launch.py slam_params:="$CONFIG"
