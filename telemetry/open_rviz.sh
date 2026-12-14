#!/usr/bin/env bash
# Telemetrie auf dem Entwicklungs-PC (WSL): RViz (Karte, Lidar, Roboter),
# Geschwindigkeitsplot (v und w aus /odom: letzte 10 s und gesamter Verlauf) und
# Zielauswahl fürs Flow-Matching-Netz (Klick auf die Karte, bestätigen -> /fm_goal).
#
# Voraussetzung: DDS vom Roboter kommt in WSL an (Firewall-Freigabe, SYSTEM.md 5.2).
# Auf dem Roboter muss scoutlaunch laufen.
#
#   telemetry/open_rviz.sh            # RViz + Geschwindigkeitsplot
#   telemetry/open_rviz.sh --no-plot  # ohne Geschwindigkeitsplot
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"

set +u
source /opt/ros/lyrical/setup.bash
set -u
# WSLg: Qt würde Wayland nehmen, RViz (Ogre) braucht aber X11, sonst Absturz
export QT_QPA_PLATFORM=xcb

echo "==> Prüfe, ob die Roboter-Topics per DDS sichtbar sind ..."
TOPICS=$(timeout 15 ros2 topic list --no-daemon 2>/dev/null || true)
if ! grep -qx /scan <<<"$TOPICS"; then
    cat >&2 <<'MSG'
/scan ist nicht sichtbar: DDS vom Roboter kommt nicht in WSL an.
  - Läuft scoutlaunch auf dem Roboter?
  - Ist die WSL-Firewall für ROS 2 freigegeben? (SYSTEM.md, Abschnitt 5.2)
  - Im WLAN hilft oft: export ROS_STATIC_PEERS=192.168.2.90
MSG
    exit 1
fi

echo "==> Starte RViz ..."
rviz2 -d "$HERE/scout.rviz" >/tmp/rviz_scout.log 2>&1 &

if [[ "${1:-}" != "--no-plot" ]]; then
    echo "==> Starte Geschwindigkeitsplot ..."
    python3 "$HERE/speed_plot.py" >/tmp/speed_plot_scout.log 2>&1 &
fi
echo "==> Starte Zielauswahl (Fenster 'FM-Ziel') ..."
python3 "$HERE/goal_picker.py" >/tmp/goal_picker_scout.log 2>&1 &
echo "Logs: /tmp/rviz_scout.log, /tmp/speed_plot_scout.log, /tmp/goal_picker_scout.log"
