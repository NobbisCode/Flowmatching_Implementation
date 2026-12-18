# FM_Controller: Regler, der den gewählten FM-Pfad abfährt

Ausgangspunkt (18.12.2026): `pure_pursuit.py`, unveränderte Kopie von `scripts/pure_pursuit.py` (Stand 09.12.2026,
Commit `38ec5e5`). Das Original in `scripts/` bleibt, wie es ist. Weiterentwickelt wird hier.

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

## Noch nicht angeschlossen

- Der FM-Node (`collector/fm_pfade_node.py`) sendet den gewählten Pfad bisher nur als Marker auf `/fm_paths`, nicht als
  `nav_msgs/Path` auf `/fm_path`. Der Regler bekommt also noch keine FM-Pfade.
- Die Tempogrenze `v_grenze` der Auswahl (`FM_Auswahl_V5/kollisionsfrei.py`) wird noch nicht genutzt.
- Grenzen aus dem Fahrtest (langsame Stufe, `docs/fahrtest_maximalwerte_kurvenradius_2026-12-17.md`) sind noch nicht
  eingetragen.
