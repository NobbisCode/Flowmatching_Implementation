# Demo: Pfade vom Netz in RViz anzeigen

**Datum:** 14.12.2026 · **Skript:** `collector/fm_pfade_node.py` · **Modell:** `FMModell/dummy_untrained`
(untrainiert) · **Ort:** Node auf dem Roboter `scoutmini`, Anzeige in RViz auf dem PC

## Ergebnis in Kürze

Die ganze Kette läuft: Ziel per Klick in RViz → Roboter rechnet es in den Fahrzeugframe um → Paket → Netz zieht
10 Pfade → Pfade erscheinen als blaue Linien auf der Karte. Pro Scan dauert das Netz etwa 10 bis 11 ms. Der
Roboter fährt dabei nicht, der Node sendet nichts auf `/cmd_vel`.

Die Pfade sind Unsinn, weil das Netz untrainiert ist. Gezeigt wird nur, dass die Daten richtig fließen.

## Datenfluss

```
PC:      RViz "Publish Point" ─► goal_picker.py ─► /fm_goal (Frame map, transient local)
                                                       │
Roboter: /scan + /odom + TF map→base_link + /fm_goal ─► Collector (fm_collect.py): Ziel umrechnen, Paket bauen
           (lidar [720], cond [4]) ─► fm_pfade_node.py: Netz, 10 Pfade ─► /fm_paths (MarkerArray, Frame base_link)
                                                                       │
PC:      RViz-Anzeige "FM-Pfade" ◄─────────────────────────────────────┘
```

- **Ziel:** kommt in Kartenkoordinaten und wird bei jedem Scan mit der neuesten TF nach `base_link` umgerechnet.
  Es bleibt so fest an seinem Ort, auch wenn der Roboter fährt. Die Umrechnung macht der Collector
  (`Collector.goal_vehicle()`, seit dem Umbau am selben Tag). Der Pfade-Node macht nur noch Netz und Anzeige.
- **Pfade:** werden im Frame `base_link` mit dem Zeitstempel des Scans gesendet. RViz setzt sie an die Stelle, an
  der der Roboter beim Scan stand. Sie verschwinden nach 1 s, wenn keine neuen kommen.
- **Zusätzlich:** Eine blaue Scheibe zeigt das Ziel so, wie das Netz es sieht. Sie sollte auf dem grünen Zielmarker
  liegen.

## Beobachtet

| Größe | Wert |
|---|---|
| Ziel (map) | (+2,06; −1,02) m |
| Ziel im Fahrzeugframe | (+1,52; −0,91) m |
| Pakete mit Pfaden | 45 in 5 s (≈ 9 pro Sekunde, jeder Scan) |
| Netz, 10 Pfade | Ø 10,0 bis 10,9 ms |
| Pfade (Stichprobe) | x 0,00 … 1,52 m, y −1,89 … 1,09 m, Frame `base_link` |

## Starten

```bash
# Roboter (scoutlaunch läuft):
source /opt/ros/lyrical/setup.bash
~/fm_ws/venv/bin/python collector/fm_pfade_node.py            # optional --k 10 --model FMModell/<ordner>

# PC:
telemetry/open_rviz.sh      # RViz mit Anzeige "FM-Pfade" + Fenster FM-Ziel
```

## Offen

- Echtes Modell statt Dummy einsetzen (Netzcode fehlt noch).
- Einen Pfad aus den 10 auswählen (z. B. Kollisionscheck gegen den Scan) und an den Pfadfolger geben.
