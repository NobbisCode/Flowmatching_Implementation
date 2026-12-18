# Stand FM-Planer und Regler (18.12.2026)

Zusammenfassung der Arbeit vom 18.12.2026. Letzter Commit des Tages: `2fe17e2` (auch auf dem Roboter in `~/fm_ws`).

## Was sich geändert hat

| Bereich | Stand | Details |
|---|---|---|
| Netz | Modell `10_mix_v3b_512x4` ist Standard, 08 bleibt zum Vergleich | `docs/modellwechsel_08_auf_10_2026-12-18.md` |
| Auswahl | `kollisionsfrei` ist Standard: Rechteck 548 × 480 mm + 5 cm, nur die Prüfstrecke max(0,5 m, v · 0,3 s + Bremsweg) muss frei sein, Endpunkt am nächsten zum Ziel gewinnt; Tempogrenze `v_grenze` aus dem Abstand zur späteren Kollision (nur Anzeige, roter Punkt in RViz) | `docs/auswahl_kollisionsfrei_2026-12-18.md` |
| Regler | `FM_Controller/pure_pursuit.py` (Kopie aus `scripts/`), fährt den gewählten Pfad von `/fm_path`, nur mit GO; hält an ohne GO (0,5 s), ohne neuen Pfad (0,5 s), bei leerem Pfad, bei alter Odometrie | `FM_Controller/README.md` |
| RViz | Knöpfe oben in der Werkzeugleiste (Plugin `telemetry/fm_rviz_tools`): „Regler aus (GO)“ rot / „Regler an (STOP)“ grün, Taste g; „Karte neu“ (Rückfrage, STOP, Ziel löschen, slam_toolbox-Reset), Taste k | `telemetry/fm_dashboard.py` |
| Ziel erreicht | näher als 0,20 m: leerer Pfad, Regler aus, Knopf rot | `collector/fm_pfade_node.py` (`ZIEL_ERREICHT`) |
| Start | `start_fm` startet Roboter-Software, Netz, Regler und RViz; `start_fm stop` beendet den Regler zuerst (sendet Stillstand) | `start_fm.sh` |

## Getestet

Nur auf dem PC (eigene ROS-Domain 87, simulierte Odometrie) bzw. offline:
Abschaltfälle des Reglers, GO/STOP-Weg über das Dashboard, „Karte neu“ (ein Reset nach 0,5 s, auf dem Roboter gegen
einen Ersatz-Dienst), Ziel erreicht, RViz mit beiden Knöpfen ohne Absturz.

**Noch nicht auf dem Roboter:** `start_fm` mit Regler, Knöpfe im echten RViz, Räder drehen nach GO, Anhalten am Ziel.

## Gefunden beim Robotertest

Die Räder drehten sich nach GO nicht: Die Fahrbasis stand im Fernsteuerungs-Modus (`/scout_status` `control_mode` 3,
`/rc_status` `swb` 1 = Mitte), dann ignoriert sie `/cmd_vel`. Laut AgileX-Handbuch: SWB oben = Befehle vom Rechner
(`control_mode` 1), SWB Mitte = Fernsteuerung (zum Eingreifen). Der Treiber schaltet nur beim Start von `scoutlaunch`
einmal auf Rechner-Modus; bleibt `control_mode` nach dem Umschalten 0, Roboter-Software mit SWB oben neu starten.

## Nächste Schritte

1. Aufgebockt: SWB oben, `control_mode` 1 prüfen, GO, Räder drehen; dann SWB Mitte während der Fahrt (Übernahme prüfen).
2. Falls die Räder ruckeln: Regler mit `--rate 50` (AgileX-SDK verlangt ≥ 50 Hz).
3. Regler: `v_grenze` nutzen, gemessene Grenzen der langsamen Stufe eintragen, rückwärts fahren; Drehprüfung am Start in
   `kollisionsfrei` an die Drehung des Reglers angleichen.
4. Offen geparkt: Anteil kollidierender Pfade als Unsicherheit; Bewertung V5 mit Modell 10 wiederholen.
