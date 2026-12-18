#!/usr/bin/env bash
# Telemetrie auf dem Entwicklungs-PC (WSL): ein Fenster, RViz.
#   - Karte (blass), Lidar (rot), Roboter, Fahrspur, FM-Pfade
#   - Ziel-Dashboard (telemetry/fm_dashboard.py) läuft im Hintergrund mit:
#     p + Klick auf die Karte -> Popup "Als Ziel setzen" / "Punkt verwerfen"; Klick auf das blaue Ziel löscht es
#   - GO/STOP für den Regler: Knopf oben in der Werkzeugleiste (Taste g), Plugin telemetry/fm_rviz_tools
#   - Karte neu: Knopf daneben (Taste k), nach Rückfrage STOP, Ziel löschen, slam_toolbox zurücksetzen
#
# Sicherheit: Wird RViz geschlossen (oder hier Ctrl+C), beendet das Skript das Dashboard. Das nimmt das Ziel
# zurück, und der Roboter rechnet keine neuen Pfade mehr.
#
# Voraussetzung: DDS vom Roboter kommt in WSL an (Firewall-Freigabe, SYSTEM.md 5.2).
# Auf dem Roboter muss scoutlaunch laufen.
#
#   telemetry/open_rviz.sh           # RViz + Dashboard
#   telemetry/open_rviz.sh --plot    # zusätzlich der alte Geschwindigkeitsplot mit Verlauf (eigenes Fenster)
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"

set +u
source /opt/ros/lyrical/setup.bash
set -u
# WSLg: Qt würde Wayland nehmen, RViz (Ogre) braucht aber X11, sonst Absturz
export QT_QPA_PLATFORM=xcb
# WSL (mirrored): über 127.0.0.1 kommen UDP-Pakete nur bis ~1400 Byte an. Fast DDS schickt zwischen Prozessen
# auf dem PC aber größere, dann finden sich RViz und Dashboard nicht. Abhilfe: UDP nur über die echte
# Netzwerkkarte (da kommen alle Größen an), lokal zusätzlich Shared Memory.
# Details: docs/wsl_loopback_dds_2026-12-14.md
PC_IP=$(ip -4 route get 192.168.2.90 2>/dev/null | sed -n 's/.* src \([0-9.]*\).*/\1/p')
if [[ -n "$PC_IP" ]]; then
    export FASTDDS_DEFAULT_PROFILES_FILE=/tmp/fastdds_no_loopback_$USER.xml
    sed "s/@PC_IP@/$PC_IP/" "$HERE/fastdds_no_loopback.xml" > "$FASTDDS_DEFAULT_PROFILES_FILE"
    echo "==> Fast DDS: UDP nur über $PC_IP (nicht 127.0.0.1), lokal Shared Memory"
else
    echo "WARNUNG: keine Route zum Roboter, Fast DDS bleibt bei der Standardkonfiguration" >&2
fi

# GO/STOP-Knopf in der Werkzeugleiste: RViz-Plugin telemetry/fm_rviz_tools (C++), gebaut nach ~/.cache.
# colcon baut nur neu, wenn sich etwas geändert hat (erstes Mal rund 2 min). Schlägt der Build fehl, startet RViz
# trotzdem, nur ohne Knopf.
FM_TOOLS=$HOME/.cache/fm_rviz_tools
echo "==> Baue GO/STOP-Knopf (fm_rviz_tools) ..."
mkdir -p "$FM_TOOLS"
if (cd "$FM_TOOLS" && colcon build --base-paths "$HERE/fm_rviz_tools" --build-base "$FM_TOOLS/build" --install-base "$FM_TOOLS/install" \
    >/tmp/fm_rviz_tools_build.log 2>&1); then
    set +u; source "$FM_TOOLS/install/setup.bash"; set -u
else
    echo "WARNUNG: GO/STOP-Knopf nicht gebaut, siehe /tmp/fm_rviz_tools_build.log" >&2
fi

echo "==> Prüfe, ob die Roboter-Topics per DDS sichtbar sind ..."
# Bei schwankendem WLAN findet eine kurze Suche den Roboter oft nicht: 5 s suchen, bis zu 3 Versuche
for versuch in 1 2 3; do
    TOPICS=$(timeout 20 ros2 topic list --no-daemon --spin-time 5 2>/dev/null || true)
    grep -qx /scan <<<"$TOPICS" && break
    echo "    Versuch $versuch: /scan noch nicht gefunden"
done
if ! grep -qx /scan <<<"$TOPICS"; then
    cat >&2 <<'MSG'
/scan ist nicht sichtbar: DDS vom Roboter kommt nicht in WSL an.
  - Läuft scoutlaunch auf dem Roboter?
  - Ist die WSL-Firewall für ROS 2 freigegeben? (SYSTEM.md, Abschnitt 5.2)
  - Im WLAN hilft oft: export ROS_STATIC_PEERS=192.168.2.90
MSG
    exit 1
fi

PIDS=()
cleanup() {
    # Dashboard (und Plot) mit SIGINT beenden: das Dashboard sendet dann "kein Ziel"
    for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
    wait "${PIDS[@]}" 2>/dev/null || true
    echo "==> Telemetrie beendet, Ziel zurückgenommen."
}
trap cleanup EXIT
trap 'exit 130' INT TERM

echo "==> Starte Dashboard (ohne Fenster) ..."
python3 "$HERE/fm_dashboard.py" >/tmp/fm_dashboard.log 2>&1 &
PIDS+=($!)

if [[ "${1:-}" == "--plot" ]]; then
    echo "==> Starte Geschwindigkeitsplot ..."
    python3 "$HERE/speed_plot.py" >/tmp/speed_plot_scout.log 2>&1 &
    PIDS+=($!)
fi

echo "==> Starte RViz. Schließen von RViz beendet alles. Logs: /tmp/rviz_scout.log, /tmp/fm_dashboard.log"
rviz2 -d "$HERE/scout.rviz" >/tmp/rviz_scout.log 2>&1 || true
