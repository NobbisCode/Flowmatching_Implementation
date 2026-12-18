# Flowmatching

Flow-Matching-basierte Pfadplanung für den AgileX Scout Mini (ROS 2 lyrical).

Wie Roboter, Sensoren, ROS und PC zusammenspielen, steht in [SYSTEM.md](SYSTEM.md).

**Kurze Bedienanleitung (starten, fahren, anhalten): [BEDIENUNG.md](BEDIENUNG.md)**

## Schnellstart: FM-Pfade live in RViz

Der Roboter fährt erst nach **GO** in RViz (Knopf oben in der Werkzeugleiste) und nur mit SWB oben an der
Fernsteuerung, siehe [BEDIENUNG.md](BEDIENUNG.md).

**Kurz, ein Befehl auf dem PC (WSL):**

```bash
start_fm            # Roboter-Software, Netz (10 Pfade), Regler und RViz starten. Was schon läuft, wird weiterbenutzt
start_fm status     # zeigen, was auf dem Roboter läuft
start_fm stop       # beenden, was start_fm auf dem Roboter gestartet hat, und den Lidar-Motor ausschalten
```

RViz schließen beendet nur die Anzeige, der Roboter läuft weiter.

- **Ohne Einrichtung** geht auch `./start_fm.sh` im Repo-Ordner. Es fragt bei jedem Aufruf nach dem Roboter-Passwort (Benutzer
  `ccps`). Beim allerersten Verbinden fragt SSH, ob es dem Roboter vertrauen soll: `yes` eingeben.
- **Damit `start_fm` in jedem Ordner geht**, einmalig im Repo-Ordner, danach ein neues Terminal öffnen:
  `mkdir -p ~/.local/bin && ln -s "$PWD/start_fm.sh" ~/.local/bin/start_fm`
- **Ohne Passwort (optional):** einmalig `[ -f ~/.ssh/id_ed25519 ] || ssh-keygen -t ed25519`, dann `ssh-copy-id ccps@192.168.2.90`.
- Andere Roboter-Adresse: `FM_ROBOT=ccps@<adresse> start_fm`.
- Dreht das Lidar nach Ctrl+C bei `fmlaunch` oder `scoutlaunch` weiter: `start_fm stop` schaltet nur noch den Motor ab
  (`collector/lidar_aus.py`).
- Alle nutzen auf dem Roboter denselben Benutzer: `start_fm stop` beendet auch, was andere mit `start_fm` gestartet haben.

**Oder einzeln von Hand, in drei Terminals:**

| # | Wo | Befehl | Was passiert |
|---|---|---|---|
| 1 | Roboter (SSH) | `fmlaunch` | Roboter-Software: Motoren, Lidar, Odometrie, SLAM (mit `config/slam_fast.yaml`) |
| 2 | Roboter (SSH) | `cd ~/fm_ws/src/Flowmatching_Implementation && ./fm_paths.sh` | Lidar + Ziel → Modell `10_mix_v3b_512x4` → 1 Pfad (mit `--k 10` mehrere) auf `/fm_paths` |
| 3 | PC (WSL, im Repo-Ordner) | `telemetry/open_rviz.sh` | RViz + Ziel-Fenster. Mit **Publish Point** (`p`) ein Ziel auf die Karte klicken |

- `fmlaunch` ist ein Alias in `~/.bashrc` auf dem Roboter: `scoutlaunch` mit `slam_params:=…/config/slam_fast.yaml`.
  Ohne Alias geht auch `scoutlaunch`.
- Alternative: `./fm_start.sh` im Repo-Ordner startet statt `fmlaunch` mit `config/slam_fast_karte5s.yaml` (wie `slam_fast.yaml`,
  Karte nur alle 5 s gezeichnet, damit die Position bei langen Fahrten nicht nachhängt). Es bricht ab, wenn die
  Roboter-Software oder ein SLAM schon läuft. Andere Config: `./fm_start.sh config/slam_fast.yaml`.
  Von Hand geht es auch mit
  `scoutlaunch slam_params:=$HOME/fm_ws/src/Flowmatching_Implementation/config/slam_fast_karte5s.yaml`
- Jeder Start beginnt mit einer neuen Karte. RViz danach schließen und neu öffnen.
- `./fm_paths.sh` sourct ROS und startet `collector/fm_pfade_node.py` mit dem Python aus `~/fm_ws/venv` (dort ist
  torch installiert). Optionen: `--k 10` (mehrere Pfade, Standard 1), `--seed -1` (neues Rauschen je Scan, Standard fester Seed 0), `--goal 1.5 0.0` (festes Ziel ohne RViz),
  `--model FMModell/<ordner>`, `--immer` (bei jedem Scan neu rechnen), `--auswahl <name>` (Regel aus `FM_Auswahl_V5/`, Standard `kollisionsfrei`).
- Neue Pfade werden nur berechnet, wenn sich Ziel, Roboterposition, Tempo oder Lidar geändert haben. Im Stand bleiben sie
  stehen. Schwellen stehen oben in `collector/fm_pfade_node.py`, die Gründe im Log.
- Nur **eine** Instanz von `fmlaunch` starten, sonst laufen zwei SLAM-Knoten und die Karte flackert.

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
| `collector/fm_collect.py` | Sammelt `/scan`, `/odom` und das Ziel (`/fm_goal` per TF in den Fahrzeugframe, oder fest mit `--goal`) und bereitet sie als Eingang fürs Flow-Matching-Netz auf (`.npz` in `logs/`, `--watch` = Dauer-Modus) |
| `fm_paths.sh` | Startet `collector/fm_pfade_node.py` auf dem Roboter (ROS sourcen, venv-Python). Siehe Schnellstart |
| `collector/fm_pfade_node.py` | Collector-Paket → Netz (Standard: Modell 10) → K Pfade (Standard 1, `--k`) als Linien auf `/fm_paths` (RViz-Anzeige „FM-Pfade“). Sendet kein `/cmd_vel` |
| `collector/fm_netz_test.py` | Gibt Collector-Pakete live ans Netz, zieht K Wege und misst die Rechenzeit (im venv `~/fm_ws/venv` starten) |
| `FM_Auswahl_V5/` | Wählt aus den K Pfaden einen aus, eine Datei pro Regel (Standard `kollisionsfrei`: nur Kollisionsprüfung mit dem Roboter-Rechteck + 5 cm, nächster Endpunkt zum Ziel; `v5` mit Sicht und Bewertung; `zufall` zum Vergleich). Eigene Regel einbauen: `FM_Auswahl_V5/README.md` |
| `FM_Controller/` | Regler, der den gewählten Pfad abfahren soll. Startpunkt: Kopie von `scripts/pure_pursuit.py`, fährt den gewählten Pfad von `/fm_path`, nur nach GO in RViz (`FM_Controller/README.md`) |
| `FMModell/` | Trainiertes Modell `10_mix_v3b_512x4` (Standard; `model.py` lädt es nur mit torch), das Vorgängermodell `08_mix_v2_512x4` (mit `--model FMModell/08_mix_v2_512x4`) und das untrainierte Platzhalter-Netz `dummy_untrained` |
| `telemetry/` | Live-Ansicht auf dem PC: RViz-Konfiguration, Ziel-Dashboard (`fm_dashboard.py`), Geschwindigkeitsplot (`speed_plot.py`) und Startskript |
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

## Telemetrie (RViz)

Auf dem PC (WSL), während `scoutlaunch` auf dem Roboter läuft:

```bash
telemetry/open_rviz.sh            # RViz (Karte, Lidar rot, Roboter, Fahrspur, FM-Pfade) + Ziel-Dashboard
telemetry/open_rviz.sh --plot     # zusätzlich der Geschwindigkeitsplot (eigenes Fenster)
```

Einziges Fenster ist RViz. Im Hintergrund läuft `telemetry/fm_dashboard.py` (Ziel setzen, siehe unten). Die
Karte ist blass (Deckkraft 0,3), weil das Flow-Matching-Netz sie nicht nutzt, nur das Lidar.

Der Geschwindigkeitsplot (`--plot`) zeigt v und ω zweimal: oben die letzten 10 s, unten den gesamten Verlauf
seit Start. Im Fenster: `r` = Reset, `s` = Gesamtverlauf als CSV und PNG nach `logs/` speichern. Einzeln
starten: `python3 telemetry/speed_plot.py [--window 20]`.

**WSL:** `open_rviz.sh` setzt ein Fast-DDS-Profil (`telemetry/fastdds_no_loopback.xml`), das UDP nur über die
Netzwerkkarte schickt. Über `127.0.0.1` verliert WSL große UDP-Pakete, dann finden sich RViz und Dashboard nicht.
Details und Befehle für eigene Terminals: `docs/wsl_loopback_dds_2026-12-14.md`.

### Ziel fürs Flow-Matching-Netz per Klick setzen

1. In RViz das Werkzeug **Publish Point** wählen (Taste `p`) und auf die Karte klicken. Der Punkt erscheint
   gelb, und neben der Maus öffnet sich ein kleines Popup.
2. Im Popup **Als Ziel setzen** (Enter) oder **Punkt verwerfen** (Esc). Das Ziel wird hellblau und geht als
   `geometry_msgs/PointStamped` im Frame `map` auf **`/fm_goal`**. Ein weiterer Klick, solange das Popup offen
   ist, verschiebt den Kandidaten.
3. **Ziel löschen:** auf den blauen Punkt klicken (nach `p` ist automatisch wieder „Interact“ aktiv) oder mit
   `p` direkt auf den Punkt. Ein Klick mit `p` auf den gelben Punkt verwirft den Kandidaten.

Der Collector (`collector/fm_collect.py`) übernimmt `/fm_goal` und rechnet es bei jedem Scan per TF in den
Fahrzeugframe um. `collector/fm_pfade_node.py` auf dem Roboter zeichnet daraus die Pfade (`/fm_paths`).

**Sicherheit: RViz zu = Flow Matching hält an.** Das Dashboard sendet das aktive Ziel 5-mal pro Sekunde
(Herzschlag, best effort). Der Collector verwirft das Ziel, wenn länger als 1 s nichts ankommt (Dashboard
abgestürzt, PC hängt, WLAN weg). Wird RViz geschlossen, beendet `open_rviz.sh` das Dashboard, das dabei „kein
Ziel“ sendet; dann stoppt es sofort. Ohne gültiges Ziel entstehen keine Pakete und keine Pfade, und die Pfade
verschwinden aus RViz. Details: `docs/sicherheit_ziel_herzschlag_2026-12-14.md`.

Voraussetzung: Die ROS-2-Topics des Roboters kommen in WSL an. Dafür muss einmalig die
WSL-Firewall freigegeben werden, siehe [SYSTEM.md](SYSTEM.md), Abschnitt 5.2.

