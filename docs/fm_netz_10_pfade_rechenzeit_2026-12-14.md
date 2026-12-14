# Netz-Test: 10 Pfade aus einem Collector-Paket ziehen

**Datum:** 14.12.2026 · **Skript:** `collector/fm_netz_test.py` · **Modell:** `FMModell/dummy_untrained`
(untrainiert) · **Ort:** auf dem Roboter `scoutmini` (Intel Core i5-1240P), PyTorch 2.15 CPU im venv `~/fm_ws/venv`

## Ergebnis in Kürze

Das Paket aus dem Collector passt ohne Umbau ins Netz. Das Netz liefert bei jedem Paket 10 Wege im Format
[10, 20, 2]. **10 Wege zu ziehen dauert etwa 10 ms**, etwa 1 ms pro Weg. Das ist rund ein Zehntel der Zeit
zwischen zwei Scans. Jeder Scan bekommt seine Wege, bevor der nächste kommt.

Wichtig: Das Netz ist ein **untrainierter Platzhalter** mit derselben Größe wie das echte Modell
`08_mix_v2_512x4`. Die Zeiten sind deshalb aussagekräftig, die Wege selbst nicht.

## Warum ein Dummy

`FMModell/08_mix_v2_512x4/model.pt` enthält nur die Gewichte, nicht den Netzcode. Der Code (`Flow_Matching/Model.py`,
`Train.py`) ist auch im öffentlichen Trainings-Repo nicht enthalten. Bis er da ist, steht ein untrainiertes Netz mit
identischem Aufbau an seiner Stelle: 1.151.464 Parameter, gleiche Schichtnamen, alle Gewichtsformen gleich (auf dem
Roboter gegen `model.pt` geprüft). Details: `FMModell/dummy_untrained/README.md`.

## Aufbau

- **Roboter:** stand still, `scoutlaunch` lief (`scout_base_node`, `rplidar_node`, `slam_toolbox`), CPU-Last gering
- **Ablauf je Scan:** Paket bauen wie `fm_collect.py` → `lidar` [720] und `cond` [4] ans Netz → 10 Wege ziehen
  (20 Euler-Schritte, alle 10 Wege gemeinsam als ein Batch)
- **Umfang:** je 50 Pakete, Ziel (2,0; 0,0) m
- **Befehl:**
  ```bash
  source /opt/ros/lyrical/setup.bash
  ~/fm_ws/venv/bin/python collector/fm_netz_test.py --goal 2.0 0.0 --k 10 --n 50 [--threads 1]
  ```

## Rechenzeiten (50 Pakete, K = 10)

| Schritt | 12 Torch-Threads (Standard) | 1 Torch-Thread |
|---|---|---|
| Paket bauen | Ø 0,4 ms | Ø 0,4 ms |
| Netz: 10 Wege ziehen | Ø 10,0 ms (6,9 … 14,7 ms) | Ø 12,7 ms (10,3 … 15,8 ms) |
| davon pro Weg | Ø 1,0 ms | Ø 1,3 ms |
| Paket + Netz | Ø 10,4 ms, max 15,1 ms | Ø 13,0 ms, max 16,3 ms |
| Erster Aufruf (Aufwärmen) | 8 ms | 9 ms |

## Raten und Verzögerung bis zu fertigen Wegen

| Größe | 12 Threads | 1 Thread |
|---|---|---|
| Lidar-Scans pro Sekunde | 8,9 | 8,7 |
| Wege-Pakete pro Sekunde | 8,9 | 8,7 |
| Scan kam schon während des Rechnens | 0 Mal | 0 Mal |
| Scan-Alter, wenn die Wege fertig sind | Ø 124 ms (117 … 133 ms) | Ø 128 ms (122 … 134 ms) |

## Einordnung

- **Die Kette läuft:** `/scan` + `/odom` → Paket → Netz → 10 Wege, bei jedem Scan, ohne einen auszulassen.
- **Das Netz bremst nicht.** Mit etwa 10 ms ist es gegenüber den rund 115 ms zwischen zwei Scans klein. Der Takt
  wird vom Lidar bestimmt, nicht vom Netz.
- **Der größte Teil der Verzögerung kommt weiter vom Lidar.** Von den etwa 125 ms Scan-Alter entfallen etwa
  115 ms auf die Lidar-Umdrehung (siehe `collector_livetest_raten_verzoegerungen_2026-12-14.md`), nur etwa 10 ms auf
  Paket und Netz.
- **Mit einem Thread** ist das Netz nur etwa 25 % langsamer. Ein einzelner Kern reicht also, die übrigen bleiben
  für SLAM und die anderen Nodes frei.
- **Lidar-Rate schwankt:** Heute früh waren es 7,8 Hz, in diesem Test 8,7 bis 8,9 Hz. Die Ursache ist noch offen.

## Wie viele Netzauswertungen passen zwischen zwei Scans?

Abgeleitet aus den Messungen oben, nicht separat gemessen. Zeit zwischen zwei Scans: 112 ms bei 8,9 Hz,
128 ms bei 7,8 Hz.

| Einheit | Dauer | pro Scan, im Mittel | pro Scan, mit Reserve (Max-Zeit) |
|---|---|---|---|
| 1× `ziehen` mit K = 10 (20 Euler-Schritte) | Ø 10 ms, max 15 ms | 11 bis 12 | etwa 7 |
| entspricht Wegen | – | 110 bis 120 | etwa 70 |
| einzelner Netzdurchlauf (1 Euler-Schritt, Batch 10) | Ø 0,5 ms | etwa 220 | etwa 150 |

Hinweise:
- Die 1 ms pro Weg gilt nur im Batch. Ein einzelner Weg allein (K = 1) kostet mehr als 1 ms, weil der feste
  Aufwand pro Schritt dann nicht geteilt wird. Größere Batches (z. B. K = 50 in einem Aufruf) dürften pro Weg
  noch günstiger sein. Beides ist nicht gemessen.
- Der Roboter war kaum ausgelastet. Für den Betrieb mit Regler und SLAM unter Last ist der Wert mit Reserve
  realistischer.

## Offen

- Den echten Netzcode einbinden und die Messung mit `08_mix_v2_512x4` wiederholen. Gleiche Größe, also ähnliche
  Zeiten erwartet.
- Der Roboter stand still, und auf der CPU lief nur `scoutlaunch`. Unter mehr Last, etwa mit Regler und Kamera,
  erneut messen.
- Noch keine Auswahl eines Weges aus den 10 und keine Weitergabe an den Pfadfolger.
