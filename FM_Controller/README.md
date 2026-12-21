# FM_Controller: Regler, der den gewählten FM-Pfad abfährt

Ausgangspunkt (18.12.2026): `pure_pursuit.py`, Kopie von `scripts/pure_pursuit.py` (Stand 09.12.2026, Commit `38ec5e5`).
Das Original in `scripts/` bleibt, wie es ist. Weiterentwickelt wird hier; dazugekommen sind GO/STOP und das
Anhalten ohne neuen Pfad (unten).

## Was die Kopie heute kann

- Eingang: Pfad als `nav_msgs/Path` auf `/fm_path` (Frame aus `header.frame_id`, leer = `odom`) und `/odom`
- Ausgang: `/cmd_vel` (v, ω); der abgefahrene Pfad zur Anzeige auf `/pp_path`
- Pure Pursuit mit Vorausschau 0,4 m, v 0,05–0,3 m/s, ω bis 1,0 rad/s, langsamer in Kurven mit Radius unter 0,5 m
  und ab 0,5 m vor dem Pfadende,
  Halt am Ende (Toleranz 0,1 m), Stopp bei Odometrie älter als 0,5 s, Regeltakt 20 Hz
- Testpfade ohne Planer: `--test line | circle | scurve | sharp_right`; `--log lauf.csv` schreibt jeden Schritt mit
- Strg+C hält den Roboter immer an

Start auf dem Roboter (neben `fmlaunch`):

    python3 FM_Controller/pure_pursuit.py --test line

## Mit dem FM-Planer fahren (seit 18.12.2026)

- Der FM-Node sendet bei jedem Scan den gewählten Pfad als `nav_msgs/Path` auf `/fm_path` (Frame `odom`), ohne
  gewählten Pfad oder ohne Ziel einen leeren Pfad.
- **GO/STOP in RViz:** Knopf oben in der Werkzeugleiste neben Publish Point (Taste g): rot „Regler aus (GO)“ =
  Regler steht, Klick gibt ihn frei; grün „Regler an (STOP)“ = Regler fährt, Klick hält ihn an; grau „Regler aus
  (kein Dashboard)“ = keine Freigabe möglich.
- **Ziel erreicht:** Ist das Ziel näher als 0,20 m an der Fahrzeugmitte (`ZIEL_ERREICHT` in `collector/fm_pfade_node.py`),
  sendet der FM-Node einen leeren Pfad und `/fm_goal_reached`; das Dashboard schaltet den Regler aus (Knopf wird rot). RViz-Plugin `telemetry/fm_rviz_tools`
  (C++), `telemetry/open_rviz.sh` baut es beim Start nach `~/.cache/fm_rviz_tools`. Der Knopf sendet nur den Wunsch
  auf `/fm_enable_request`. Das Dashboard (`telemetry/fm_dashboard.py`, startet mit `telemetry/open_rviz.sh`) sendet die
  Freigabe alle 0,2 s auf `/fm_enable`. Startzustand ist immer STOP.
- Der Regler fährt nur, wenn alles frisch ist, sonst sendet er einmal Stillstand:

  | hält an, wenn … | im Test bis v = 0 |
  |---|---|
  | STOP gedrückt | nächster Regeltakt nach Ankunft (≤ 50 ms + WLAN; im Test mit 0,2-s-Takt 310 ms) |
  | 0,5 s kein `/fm_enable` (Dashboard/RViz zu, WLAN weg) | 458 ms |
  | 0,5 s kein neuer Pfad (FM-Node weg) | ~0,5 s |
  | leerer Pfad (kein Ziel, kein Pfad frei) | 184 ms |
  | Odometrie älter als 0,5 s | (wie bisher) |

  Ohne GO sendet der Regler nichts auf `/cmd_vel` (stört die Fernsteuerung nicht).
- `--no-enable` schaltet die Freigabe ab (altes Verhalten, z. B. `--test line` ohne Dashboard).

Ablauf:

| # | Wo | Befehl |
|---|---|---|
Am einfachsten auf dem PC: `start_fm` startet Roboter-Software, Netz, Regler und RViz; `start_fm stop` beendet alles
(Regler zuerst, er sendet dabei Stillstand); Regler-Log auf dem Roboter: `~/fm_regler.log`. An der Fernsteuerung muss
SWB oben stehen (Befehle vom Rechner, `control_mode` 1), in der Mitte fährt nur die Fernsteuerung.

Von Hand:

| # | Wo | Befehl |
|---|---|---|
| 1 | Roboter | `fmlaunch` |
| 2 | Roboter | `./fm_paths.sh --k 10` |
| 3 | Roboter | `source /opt/ros/lyrical/setup.bash && python3 FM_Controller/pure_pursuit.py` |
| 4 | PC | `telemetry/open_rviz.sh`, Ziel setzen, dann GO |

## Noch offen

- Das Geschwindigkeitsprofil der [Pfadauswahl](../FM_Auswahl_V5/README.md) dient der Bewertung. Pure Pursuit berechnet die Geschwindigkeit selbst.
- Grenzen aus dem Fahrtest (langsame Stufe, `docs/fahrtest_maximalwerte_kurvenradius_2026-12-17.md`) sind noch nicht
  eingetragen; der Regler fährt höchstens 0,3 m/s und nur vorwärts (Ziel hinten: erst auf der Stelle drehen).
