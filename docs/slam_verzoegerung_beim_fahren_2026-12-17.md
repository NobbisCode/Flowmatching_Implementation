# Anzeige bleibt beim Fahren stehen: SLAM kommt nicht hinterher

**Datum:** 17.12.2026 · **Aufbau:** `fmlaunch` (SLAM mit `config/slam_fast.yaml`) und
`fm_paths.sh --k 10` (Modell `08_mix_v2_512x4`) auf dem Roboter, RViz auf dem PC, Fahrt per Fernsteuerung

## Ergebnis in Kürze

Beim Fahren liefert das SLAM die Lage `map → odom` mit bis zu 4,5 s altem Zeitstempel. RViz kann Lidar und Odometrie
dann nicht einzeichnen, verwirft sie und zeigt keine Live-Daten. Das WLAN ist nicht die Ursache: Die Verspätung
entsteht schon auf dem Roboter. Mit den SLAM-Originalwerten und frischer Karte tritt sie nicht auf. Wahrscheinlicher
Auslöser ist das Neuzeichnen der Karte, das mit jedem gespeicherten Scan länger dauert.

## Messung

Gleichzeitig auf Roboter und PC, rein lesend. „Alter“ = Empfangszeit minus Zeitstempel, relativ zum kleinsten Wert
der Messung (dadurch fällt der Uhrenversatz Roboter/PC von rund 21 s heraus).

| Größe | Stand (60 s) | mit Fahrt (240 s, 27 % in Bewegung) |
|---|---|---|
| `map → odom` auf dem Roboter, 95 % / max | 113 / 124 ms | **1580 / 4515 ms** |
| `map → odom` auf dem PC, 95 % / max | 117 / 131 ms | 1599 / 4524 ms |
| `odom → base_link` auf dem Roboter, max | 4 ms | 4 ms |
| `/scan` auf dem PC, max | 23 ms | 123 ms |
| Ping PC → Roboter, max | 19 ms | 117 ms, kein Verlust |

Geschwindigkeit in der Fahrt: v −0,62 … 0,58 m/s, ω −0,95 … 0,81 rad/s. slam_toolbox lag im Mittel bei 86 % eines Kerns.

## Rechenzeit im SLAM und wahrscheinliche Ursache

CPU-Zeit je Thread, geteilt durch die Zahl der Updates bzw. Karten (Mittelwerte, abgeleitet):

| Aufgabe | slam_fast, 1510 Scans (nach 53 min) | Original, 207 Scans (nach 9 min) |
|---|---|---|
| Scan einordnen (ein Update) | ca. 25 ms | ca. 45 ms |
| ganze Karte neu zeichnen | ca. 250 ms | ca. 45 ms |
| Abstand der Karten (Soll 200 ms) | 277 ms | 200 ms |

Die Karte wird jedes Mal aus allen gespeicherten Scans neu gezeichnet, rund 0,2 ms pro Scan. Ab etwa 1000 Scans dauert
das länger als `map_update_interval` (0,2 s in beiden Configs), der Thread läuft dann ohne Pause. Vermutlich müssen neue
Scans darauf warten (gemeinsame Sperre); das ist nicht direkt nachgewiesen.

`slam_fast.yaml` speichert mehr Scans als das Original und kommt deshalb früher an diese Grenze:

| Parameter | Original | slam_fast |
|---|---|---|
| `minimum_travel_distance` | 0,2 m | 0,05 m |
| `minimum_travel_heading` | 0,2 rad | 0,05 rad |
| `minimum_time_interval` | 0,5 s | 0,1 s |
| `check_min_dist_and_heading_precisely` | false | true |

## Folge für die Pfade (vor der Änderung)

`Collector.goal_vehicle()` fragte die neueste *gemeinsame* TF `map → base_link` ab. Hängt `map → odom` zurück, war das
die Roboterlage von vor bis zu 4,5 s. Das Netz bekam beim Fahren also ein falsch umgerechnetes Ziel zum aktuellen
Scan.

## Änderung am Collector

`goal_vehicle()` rechnet jetzt: letzte SLAM-Korrektur `map → odom` plus Odometrie zum Scan. In der ersten Fassung wurde die
Korrektur höchstens alle 2 s erneuert, seit der zweiten bei jedem Scan. Auf dem Roboter aufgespielt.

## Messung 1: Collector mit 2-s-Pause, SLAM mit slam_fast

360 s auf dem Roboter, 3248 Pakete, SLAM weiter mit `slam_fast.yaml`. Fehler = Abstand des umgerechneten Ziels zu dem
Wert, der sich mit der nachträglich bekannten SLAM-Lage zum Scan-Zeitpunkt ergibt. „Alt“ wurde parallel mitgerechnet.

| Zielfehler | alt | neu |
|---|---|---|
| Fahrt (551 Pakete): Median | 13,7 cm | 6,1 cm |
| Fahrt: 95 % / max | 98 / 268 cm | 50 / 91 cm |
| Fahrt: Anteil über 30 cm | 37,0 % | 12,5 % |
| Stand (2697 Pakete): 95 % / max | 3,2 / 76 cm | 8,0 / 34 cm |

Der Fehler ist beim Fahren etwa halbiert, aber nicht weg. Im Stand ist der 95-%-Wert etwas schlechter, vermutlich weil
die alte Korrektur nach dem Anhalten noch bis zu 2 s gilt. Die Referenz ist das SLAM selbst, keine unabhängige Messung.

## Messung 2: Collector ohne Pause, SLAM mit Originalwerten

420 s, 47 % in Bewegung, 3385 Pakete, frisch gestartete Karte. Nur vorübergehend per `scoutlaunch`, keine Config geändert.

| Größe | Messung 1 (slam_fast) | Messung 2 (Original) |
|---|---|---|
| Zielfehler Fahrt, neu: Median / 95 % / max | 6,1 / 50 / 91 cm | 0,2 / 5,5 / 67 cm |
| Zielfehler Fahrt, alte Umrechnung: Median / 95 % / max | 13,7 / 98 / 268 cm | 5,6 / 17 / 73 cm |
| Zielfehler Stand, neu: 95 % / max | 8,0 / 34 cm | 0,0 / 5,0 cm |
| Alter `map → odom` in Fahrt, max | nicht gemessen (4,4 s in der Messung davor) | 0,04 s |
| von RViz verworfene Nachrichten | nicht gezählt (rund 60 in der Messung davor) | 0 |

Die Fahrten waren nicht identisch, und die Karte war in Messung 2 noch klein. Im Lauf mit Originalwerten kam pro
Sekunde Fahrt etwa ein Scan dazu; die Grenze von rund 1000 Scans wäre also nach grob 15 bis 20 min reiner Fahrzeit
erreicht (hochgerechnet).

## Nachtrag: Mit den Originalwerten verdreht sich die Karte beim Drehen auf der Stelle

Beobachtet am 17.12. mit `scoutlaunch` (Original), ein einziges SLAM im Netz:

| Größe | Wert |
|---|---|
| Drehung laut Odometrie seit dem Start | −334° (kaum Strecke, rund 0,4 m vom Start) |
| gespeicherte Scans | 3 |
| Verdrehung Scan gegen Karte | −26,8°, Position passt (3 cm) |

Bei einem Abgleich alle 0,2 rad wären rund 29 Scans zu erwarten. Reines Drehen löst im Original also offenbar keinen
Abgleich aus. Wahrscheinlicher Grund ist `check_min_dist_and_heading_precisely: false`; in `slam_fast.yaml` und
`slam_fast_karte5s.yaml` steht es auf `true`, dort kamen beim Drehen laufend Updates. Ohne Abgleich bleibt der Drehfehler
der Odometrie stehen (8 % von 334° sind 27°, passend zum Fahrtest mit rund 10 % auf der Stelle).

## Nächste Schritte

1. `config/slam_fast_karte5s.yaml` (häufiger Abgleich, Karte alle 5 s) auf einer langen Fahrt testen.
2. Danach absprechen, ob die Werte in `slam_fast.yaml` übernommen werden.
