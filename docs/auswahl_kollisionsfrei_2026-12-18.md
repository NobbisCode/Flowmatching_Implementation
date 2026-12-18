# Neue Auswahlregel „kollisionsfrei“ (18.12.2026)

**Datei:** `FM_Auswahl_V5/kollisionsfrei.py` · **Start:** `./fm_paths.sh --k 10 --auswahl kollisionsfrei`
(oder `start_fm --k 10 --auswahl kollisionsfrei`). Seit 18.12.2026 Standard (vorher `v5`).

## Regel

1. Lidar-Punkte im Roboterumriss entfernen (wie `v5.py`).
2. Jeder Pfad, ab (0, 0), ist frei, wenn sein kleinster Abstand zu allen Lidar-Punkten größer als 0,472 m ist.
   Das ist dieselbe Kollisionsprüfung wie in V5 (`points_distance` aus `fm_auswahl/pruefung.py`).
3. Unter den freien Pfaden gewinnt der, dessen Endpunkt dem Ziel am nächsten liegt. Ist keiner frei: kein Pfad (`None`).

Weggelassen gegenüber V5: Sicht-Prüfung (`UNKNOWN`), Stopp-Veto, Lückenprüfung, gewichtete Bewertung.

## Offline-Vergleich

Aufnahme `data/lidar_processed_driving` (27.11.2026, Labor), jeder 40. Scan, Modell `10_mix_v3b_512x4`, K = 10,
künstliche Ziele in 1,5 m Abstand alle 30°. Ziele, an denen weniger als 0,6 m Platz ist, sind weggelassen.
„Freie Sicht“: die gerade Linie zum Ziel hat mehr als 0,5 m Platz; „um die Ecke“: sie ist blockiert.

| | Fälle | kein Pfad V5 | kein Pfad kollisionsfrei |
|---|---|---|---|
| freie Sicht | 23 | 52 % | 0 % |
| um die Ecke | 78 | 92 % | 77 % |

Alle gewählten Pfade halten die 0,472 m ein (kleinster Abstand 0,48 m). Rest zum Ziel im Median 0,01 m.

## Grenzen

- In 21 % der Scans dieser Aufnahme ist schon am Start ein Lidar-Punkt näher als 0,472 m. Dann ist jeder Pfad gesperrt,
  auch einer, der vom Hindernis wegführt. Das gilt für V5 und die neue Regel gleich.
- „Um die Ecke“ führen die meisten der 10 Vorschläge des Netzes durch das Hindernis. Das kann keine Auswahl beheben.
- Ohne Sicht-Prüfung zählen Bereiche, die der Lidar nicht sieht, als frei.
- Nur eine Aufnahme, künstliche Ziele, nicht live auf dem Roboter getestet.

## Nachtrag: Rechteck statt Kreis (18.12.2026, später)

Der Kreis mit 0,472 m war für den Roboter (548 × 480 mm laut Datenblatt, mit Rädern; halbe Diagonale 0,364 m) zu streng:
zur Seite 23 cm Puffer, 94 cm nötige Durchfahrtsbreite. Neue Prüfung in `kollisionsfrei.py`:

- Rechteck 548 × 480 mm plus `RAND` = 5 cm rundum, zeigt in Fahrtrichtung (rückwärts wie vorwärts). Je gerades Stück
  ist die überstrichene Fläche ein verlängertes Rechteck, das ist exakt.
- Richtungswechsel (am Start und an Knicks) als Drehen auf der Stelle, Zwischenlagen alle 15° (Lücke an den Ecken < 4 mm).
- Pfadpunkte weniger als 2 cm vom vorigen werden übersprungen: Am Pfadende zittert das Netz im Millimeterbereich in
  wechselnde Richtungen, das wären sonst Drehungen, die es nicht gibt.
- Lidar-Punkte im Umriss 548 × 480 mm (ohne Rand) gelten als Treffer am eigenen Aufbau und werden entfernt
  (vorher 612 × 580 mm). `v5.py` nutzt weiter 612 × 580 mm.
- Durchfahrt nötig: 58 cm (Roboter 48 cm + 2 × 5 cm).

Gleicher Offline-Vergleich wie oben:

| | Kreis 0,472 m | Rechteck + 5 cm |
|---|---|---|
| Start schon gesperrt (28 Scans) | 6 | 1 |
| um die Ecke: kein Pfad | 77 % | 50 % |
| um die Ecke: freie Pfade im Schnitt | 14 % | 31 % |
| freie Sicht: kein Pfad | 0 % | 0 % |

Synthetische Tests: Durchfahrt 60 cm frei, 56 cm gesperrt; Drehen neben einem Punkt 30 cm seitlich gesperrt, geradeaus
daran vorbei frei. Rechenzeit auf dem Roboter für K = 10: 1,3 ms (Median).

## Nachtrag 2: nur der Anfang des Pfads wird geprüft

Beim Fahren plant der Node fast bei jedem Scan neu (etwa alle 130 ms). Auslöser in `neu_noetig` (`collector/fm_pfade_node.py`),
jeweils gegenüber der letzten Berechnung: > 3 cm gefahren oder > 2° gedreht, Ziel > 3 cm verschoben, v > 0,05 m/s oder
ω > 0,1 rad/s geändert, oder mindestens 4 benachbarte Lidar-Sektoren (1°) um > 15 cm geändert (bis 3 m) in 2 Scans nacheinander.

Deshalb muss ein Pfad nur auf der Prüfstrecke frei sein:

    Prüfstrecke = max(0,5 m, v · 0,3 s + v² / (2 · 3,4 m/s²))

0,3 s bis zur nächsten Planung (Scan beim Packen ~130 ms alt, Netz, ein Scan-Takt), 3,4 m/s² Bremsen aus dem Fahrtest.
Bis 0,8 m/s gelten 0,5 m, bei 1,42 m/s 0,72 m. Unter den dort freien Pfaden gewinnt der mit dem Endpunkt am nächsten
zum Ziel. `waehle.frei_bis` sagt, nach wie viel Metern der gewählte Pfad kollidieren würde (`inf` = ganz frei); gezählt
ab dem Anfang des betroffenen Pfadstücks, also eher zu früh. Ein Regler kann das später zum Abbremsen nutzen; der Node
schreibt es vorerst nur ins Log.

Offline (gleiche Aufnahme, mit gemessenem v):

| | ganzer Pfad | Prüfstrecke |
|---|---|---|
| um die Ecke: kein Pfad | 50 % | 40 % |
| um die Ecke: Pfade frei (im Schnitt) | 31 % | 43 % |
| freie Sicht: kein Pfad | 0 % | 0 % |

Von den gewählten Pfaden sind 76 % ganz frei, die übrigen würden im Median nach 0,60 m kollidieren.
Tests: Wand quer in 1,0 m, 1,5 m geradeaus: im Stand gewählt (Kollision nach 0,68 m), bei 1,42 m/s gesperrt.

## Nachtrag 3: Tempogrenze aus dem Abstand zur Kollision (nur Anzeige)

Aus `frei_bis` des gewählten Pfads berechnet `kollisionsfrei.py` das höchste Tempo, bei dem der Roboter noch 10 cm
(`RESERVE`) vor der Kollisionsstelle anhalten kann:

    v · 0,3 s + v² / (2 · 3,4 m/s²) = frei_bis − 0,10 m   →   v_grenze = 3,4 · (√(0,3² + 2 · (frei_bis − 0,10) / 3,4) − 0,3)

| frei_bis | 0,3 m | 0,5 m | 0,68 m | 1,0 m | 2,0 m | ganz frei |
|---|---|---|---|---|---|---|
| v_grenze | 0,53 m/s | 0,92 m/s | 1,21 m/s | 1,66 m/s | 2,72 m/s | keine |

Ein Zähler über mehrere Planungen ist nicht nötig: Kommt der Roboter einer Engstelle näher, sinkt `frei_bis` bei jeder
Neuplanung und damit die Grenze. Ein Ziel hinter einer Wand begrenzt erst, wenn die Wand nahe ist.

Anzeige: im Log (`…, Kollision nach 0.68 m, v_grenze 1.20 m/s`) und in RViz auf `/fm_paths`, Namespace `fm_kollision`:
roter Punkt an der Kollisionsstelle des gewählten Pfads, darüber `v <= … m/s`. Wirkt nicht aufs Fahren (es gibt noch keinen
Regler im Node). Später zu prüfen: Glättung (sofort bremsen, langsam schneller werden) und die Reserve.
