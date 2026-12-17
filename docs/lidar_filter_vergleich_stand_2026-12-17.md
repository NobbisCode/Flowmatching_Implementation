# Lidar-Filter im Vergleich (Roboter steht)

**Datum:** 17.12.2026 · **Daten:** 280 Scans live vom stehenden Roboter, ein Standort · **Netz:** `08_mix_v2_512x4`,
10 Pfade, fester Seed 0, 6 Testziele

## Ergebnis in Kürze

Ausreißer sind im Stand selten (rund 2 Einzelpunkte pro Scan), und ein Filter beruhigt die Pfade kaum. Der Filter ist
deshalb zurückgestellt. Beim Fahren wurde noch nicht gemessen.

## Messung

Sprung = Abstand zwischen den Endpunkten desselben Pfads in zwei aufeinanderfolgenden Scans.

| Variante | entfernte Punkte pro Scan (von rund 1370) | Sprung Median | Sprung 95 % | Sprung max |
|---|---|---|---|---|
| ohne Filter | 0 | 1,3 cm | 5,3 cm | 17,8 cm |
| Einzelpunkte entfernen | 2,2 | 1,2 cm | 4,7 cm | 20,3 cm |
| Punkt in mindestens 2 von 3 Scans | 1,6 | 1,2 cm | 4,8 cm | 18,1 cm |
| Punkt in 3 von 3 Scans | 4,4 | 1,2 cm | 4,5 cm | 18,1 cm |
| Einzelpunkte + 2 von 3 | 3,1 | 1,2 cm | 4,6 cm | 18,2 cm |
| Einzelpunkte + 2 von 3 + Median | 3,1 | 1,2 cm | 4,5 cm | 18,1 cm |

## Falls doch gefiltert wird

- Alte Scans vorher per Odometrie in den aktuellen Fahrzeugframe umrechnen, sonst löscht der Filter beim Fahren echte
  Hindernisse.
- Ein gelöschter Punkt bedeutet für das Netz „frei“. Höchstens „2 von 3“ verlangen, dünne Hindernisse prüfen.

## Anzeige

`fm_pfade_node.py` sendet zusätzlich gelbe Punkte (Namespace `fm_lidar_netz` auf `/fm_paths`): der Netz-Eingang (auch ohne Ziel), ein
Punkt pro 1°-Sektor mit Echo, in der Sektormitte.
