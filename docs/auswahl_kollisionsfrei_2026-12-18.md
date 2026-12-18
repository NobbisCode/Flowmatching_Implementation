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
