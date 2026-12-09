# Flowmatching

Flow-Matching-basierte Pfadplanung für den AgileX Scout Mini (ROS 2 lyrical).

Wie Roboter, Sensoren, ROS und PC zusammenspielen, steht in [SYSTEM.md](SYSTEM.md).

## Inhalt

| Pfad | Inhalt |
|---|---|
| `scripts/scout_control.py` | Roboter per Tastatur oder mit festem Befehl fahren (`/cmd_vel`) |
| `scripts/pure_pursuit.py` | Pfadfolger: folgt Pfaden auf `/fm_path` oder eingebauten Testpfaden |
| `scripts/bag_to_npz.py` | LaserScans aus einer rosbag als NumPy-Datei (`.npz`) exportieren |
| `scripts/mpc_simulation.py` | MPC-Pfadfolgeregler mit Simulation und Bedienoberfläche (ohne ROS) |
| `scripts/mpc_robot_run.py` | MPC-Regler aus `mpc_simulation.py` auf dem echten Roboter, direkt über CAN (pyagxrobots, ohne ROS) |
| `scripts/mpc_ros_run.py` | MPC-Regler aus `mpc_simulation.py` über ROS (`/odom` rein, `/cmd_vel` raus) |
| `scripts/mpc_run.py` | Eigenständiger MPC-ROS-Node mit eigenem Regler (`/odom`, `/cmd_vel`) |
| `logs/` | CSV-Logs von Testfahrten (MPC-Trockentest, Pure-Pursuit-Lauf) |
| `data/` | Aufgezeichnete rosbags (MCAP), beschrieben in `data/README.md` |

## Wo das Repo liegt

| Rechner | Pfad |
|---|---|
| Entwicklungs-PC (WSL) | `~/Flowmatching/src/Flowmatching_Implementation` |
| Roboter `scoutmini` | `~/fm_ws/src/Flowmatching_Implementation` |

Auf dem Roboter aktualisieren:

```bash
cd ~/fm_ws/src/Flowmatching_Implementation && git pull
```

## Skripte starten (auf dem Roboter, während `scoutlaunch` läuft)

```bash
cd ~/fm_ws/src/Flowmatching_Implementation
python3 scripts/scout_control.py                # Tastatursteuerung
python3 scripts/pure_pursuit.py --test circle   # Testpfad abfahren
```
