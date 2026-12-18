#!/usr/bin/env bash
# FM-Pfade starten (auf dem Roboter, während fmlaunch läuft):
# Lidar + Ziel (/fm_goal) -> Flow-Matching-Netz -> Pfade auf /fm_paths (RViz "FM-Pfade"). Fährt NICHT.
#
#   ./fm_paths.sh                                  # Modell 08, 1 Pfad,  Ziel per Klick in RViz
#   ./fm_paths.sh --k 16                           # 16 Pfade (Streuung des Modells sehen)
#   ./fm_paths.sh --seed -1                        # bei jedem Scan neues Rauschen (Standard: fester Seed 0)
#   ./fm_paths.sh --goal 1.5 0.0                   # festes Ziel im Fahrzeugframe (x vorne, y links)
#   ./fm_paths.sh --model FMModell/dummy_untrained # anderes Modell
#   ./fm_paths.sh --k 10 --auswahl zufall          # andere Auswahlregel, Standard kollisionsfrei (FM_Auswahl_V5/README.md)
#
# Alle Argumente gehen unverändert an collector/fm_pfade_node.py. Ctrl+C beendet.
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_PY="${FM_VENV_PY:-$HOME/fm_ws/venv/bin/python}"

source /opt/ros/lyrical/setup.bash
if [ ! -x "$VENV_PY" ]; then
    echo "Python mit torch nicht gefunden: $VENV_PY (anderes mit FM_VENV_PY=/pfad/python setzen)" >&2
    exit 1
fi
cd "$REPO"
exec "$VENV_PY" collector/fm_pfade_node.py "$@"
