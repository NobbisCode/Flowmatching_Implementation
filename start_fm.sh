#!/usr/bin/env bash
# Ein Befehl für alles, auf dem PC (WSL): Roboter-Software, Flow-Matching-Netz, Regler und RViz starten.
# Der Roboter fährt erst nach GO in RViz (Knopf „Regler aus (GO)“ oben in der Werkzeugleiste), und nur, wenn an der
# Fernsteuerung SWB oben steht (Befehle vom Rechner). Am Ziel schaltet sich der Regler selbst aus.
#
#   start_fm            # starten (10 Pfade). Was auf dem Roboter schon läuft, wird weiterbenutzt
#   start_fm --k 1      # Optionen gehen an fm_paths.sh, gelten nur, wenn das Netz neu gestartet wird
#   start_fm status     # zeigen, was auf dem Roboter läuft
#   start_fm stop       # beenden, was start_fm auf dem Roboter gestartet hat
#
# RViz schließen beendet nur die Anzeige (Ziel wird zurückgenommen). Der Roboter läuft weiter, bis "start_fm stop".
# Logs auf dem Roboter: ~/scoutlaunch.log, ~/fm_pfade.log, ~/fm_regler.log
set -eo pipefail
REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
# Ziel: FM_ROBOT, sonst der Host "robot" aus ~/.ssh/config, sonst die feste Adresse
ROBOT="${FM_ROBOT:-robot}"
if [ "$ROBOT" = robot ] && [ "$(ssh -G robot 2>/dev/null | awk '$1 == "hostname" {print $2}')" = robot ]; then
    ROBOT="ccps@192.168.2.90"
fi

AKTION=start
case "${1:-}" in start|stop|status) AKTION="$1"; shift ;; esac
[ $# -eq 0 ] && set -- --k 10

if [ "$AKTION" = start ] && pgrep -f "rviz2 -d .*scout\.rviz|fm_dashboard\.py" >/dev/null; then
    echo "Abbruch: RViz oder das Ziel-Dashboard läuft auf diesem PC schon. Erst schließen, sonst kommt jede Abfrage doppelt." >&2
    exit 1
fi

echo "==> Verbinde mit dem Roboter ($ROBOT) ... (ohne SSH-Schlüssel jetzt das Roboter-Passwort eingeben)"
ssh -o ConnectTimeout=10 "$ROBOT" "bash -s -- $AKTION $(printf '%q ' "$@")" <<'ROBOTER'
AKTION="$1"; shift
REPO="$HOME/fm_ws/src/Flowmatching_Implementation"
SW_PID="$HOME/fmlaunch.pid"; NETZ_PID="$HOME/fm_pfade.pid"; REGLER_PID="$HOME/fm_regler.pid"
software() { pgrep -f '/ros2 launch scoutmini_launch|/async_slam_toolbox_node'; }
netz() { pgrep -f 'python collector/fm_pfade_node\.py'; }
regler() { pgrep -f 'python3 FM_Controller/pure_pursuit\.py'; }
unser() { # $1 PID-Datei, $2 Muster: gibt die PID aus, wenn sie noch zu unserem Programm gehört
    local p; p="$(cat "$1" 2>/dev/null)" || return 1
    [ -n "$p" ] && ps -p "$p" -o args= | grep -q -- "$2" && echo "$p"; }
beenden() { # PIDs: erst freundlich, nach 10 s hart
    kill "$@" 2>/dev/null
    for _ in $(seq 10); do kill -0 "$@" 2>/dev/null || return 0; sleep 1; done
    kill -KILL "$@" 2>/dev/null; return 0; }
config() { local c; c="$(pgrep -af '/ros2 launch scoutmini_launch' | grep -o 'slam_params:=[^ ]*' | head -1)"; echo "${c:-Original (slam_toolbox.yaml)}"; }

case "$AKTION" in
status)
    if software >/dev/null; then echo "Roboter-Software: läuft, SLAM-Config $(config)"; else echo "Roboter-Software: aus"; fi
    if netz >/dev/null; then echo "Netz: läuft ($(ps -p "$(netz | head -1)" -o args= | sed 's/.*fm_pfade_node.py *//'))"; else echo "Netz: aus"; fi
    if regler >/dev/null; then echo "Regler: läuft"; else echo "Regler: aus"; fi
    ;;
stop)
    # Regler zuerst: er sendet beim Beenden (SIGTERM) Stillstand
    if p="$(unser "$REGLER_PID" pure_pursuit)"; then beenden "$p"; echo "Regler beendet"
    elif regler >/dev/null; then echo "Regler läuft, wurde aber nicht von start_fm gestartet: bleibt an"; else echo "Regler war schon aus"; fi
    if p="$(unser "$NETZ_PID" fm_pfade_node)"; then beenden "$p"; echo "Netz beendet"
    elif netz >/dev/null; then echo "Netz läuft, wurde aber nicht von start_fm gestartet: bleibt an"; else echo "Netz war schon aus"; fi
    if p="$(unser "$SW_PID" scoutmini.launch.py)"; then
        # der Launch lässt seine Nodes beim Beenden zum Teil übrig, deshalb alle mitnehmen
        beenden $(pgrep -P "$p") "$p"; echo "Roboter-Software beendet"
    elif software >/dev/null; then echo "Roboter-Software läuft, wurde aber nicht von start_fm gestartet: bleibt an"; else echo "Roboter-Software war schon aus"; fi
    # der Treiber lässt den Lidar-Motor sonst weiterdrehen
    software >/dev/null || python3 "$REPO/collector/lidar_aus.py" 2>&1
    ;;
start)
    cd "$REPO" || exit 1
    if software >/dev/null; then
        echo "Roboter-Software läuft schon, wird weiterbenutzt. SLAM-Config: $(config)"
    else
        echo "Starte Roboter-Software (Motoren, Lidar, SLAM), dauert rund 20 s ..."
        setsid nohup ./fm_start.sh > "$HOME/scoutlaunch.log" 2>&1 < /dev/null &
        p=$!; echo "$p" > "$SW_PID"
        for _ in $(seq 45); do
            grep -q "Registering sensor" "$HOME/scoutlaunch.log" && break
            kill -0 "$p" 2>/dev/null || break
            sleep 1
        done
        if ! grep -q "Registering sensor" "$HOME/scoutlaunch.log"; then
            echo "FEHLER: Roboter-Software ist nicht hochgekommen. Letzte Zeilen:"; tail -8 "$HOME/scoutlaunch.log"; exit 1
        fi
        echo "Roboter-Software läuft"
    fi
    if netz >/dev/null; then
        echo "Netz läuft schon, wird weiterbenutzt ($(ps -p "$(netz | head -1)" -o args= | sed 's/.*fm_pfade_node.py *//'))"
    else
        echo "Starte Netz ($*) ..."
        setsid nohup ./fm_paths.sh "$@" > "$HOME/fm_pfade.log" 2>&1 < /dev/null &
        p=$!; echo "$p" > "$NETZ_PID"
        for _ in $(seq 30); do grep -q "Sendet Pfade" "$HOME/fm_pfade.log" && break; kill -0 "$p" 2>/dev/null || break; sleep 1; done
        if ! grep -q "Sendet Pfade" "$HOME/fm_pfade.log"; then
            echo "FEHLER: Netz ist nicht hochgekommen. Letzte Zeilen:"; tail -8 "$HOME/fm_pfade.log"; exit 1
        fi
        echo "Netz läuft"
    fi
    if regler >/dev/null; then
        echo "Regler läuft schon, wird weiterbenutzt"
    else
        echo "Starte Regler (fährt erst nach GO in RViz) ..."
        setsid nohup bash -c 'source /opt/ros/lyrical/setup.bash && exec python3 FM_Controller/pure_pursuit.py' \
            > "$HOME/fm_regler.log" 2>&1 < /dev/null &
        p=$!; echo "$p" > "$REGLER_PID"
        for _ in $(seq 15); do grep -q "Waiting for a nav_msgs/Path" "$HOME/fm_regler.log" && break; kill -0 "$p" 2>/dev/null || break; sleep 1; done
        if ! grep -q "Waiting for a nav_msgs/Path" "$HOME/fm_regler.log"; then
            echo "FEHLER: Regler ist nicht hochgekommen. Letzte Zeilen:"; tail -8 "$HOME/fm_regler.log"; exit 1
        fi
        echo "Regler läuft"
    fi
    ;;
esac
ROBOTER

[ "$AKTION" = start ] || exit 0
echo "==> Öffne RViz. Ziel setzen: p drücken, auf die Karte klicken, \"Als Ziel setzen\""
"$REPO/telemetry/open_rviz.sh"
echo "==> RViz ist zu. Der Roboter läuft weiter. Beenden mit: start_fm stop"
