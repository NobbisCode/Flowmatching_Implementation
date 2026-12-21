# 10_mix_v3b_512x4

Offener Raum + T-Engstelle + Kisten + Kisten im Weg / Taschen, mit den gemessenen Fahrzeuggrenzen des Roboters.
Nach dem ersten Robotertest gebaut (siehe Abschnitte 14 und 15 in [../../EXPERIMENTE.md](../../EXPERIMENTE.md)).
Aktuell empfohlenes Modell.

Gegenüber 08 behebt es drei Probleme, die auf dem Roboter aufgefallen sind:
- **Ziel seitlich oder hinten:** Das Netz plant jetzt direkt zum Ziel, auch wenn es mehr als 45° neben oder hinter dem Roboter liegt.
- **Wenden auf der Stelle:** Wege aus dem Stand dürfen mit einem Knick beginnen; das Netz nutzt das.
- **Kiste genau zwischen Roboter und Ziel:** Das Netz weicht aus, auch bei Fahrt bis 1,43 m/s.

## Training

- Lauf: `Flow_Matching/Runs/2026-12-17_21-52-47` (Original), trainiert am 2026-12-17 21:52:47
- Netz: Hauptnetz 512 × 4, LiDAR-Encoder 720 → 256 → 128, Zeit-Einbettung 64; **1.151.464 Parameter**
- Epochen 1000, Batch 256, Lernrate 0.001 (cosine), Weight Decay 0.0001, Gradient Clip 1.0
- Startverteilung x0: noise, σ = 0.25 (skaliert); Links/rechts-Spiegeln: ja; Maske im Loss: nein
- Gewichtetes Ziehen der Samples: ja; Validierung: 20 % der Szenen (Seed 0)
- Normierung der Geschwindigkeit fest auf v / 0,8 und ω / 1,5 (`v_norm`, `omega_norm`), also gleiche Eingänge wie 08
- Dauer 28 min auf cuda; Loss am Ende: Train 0.0029, Val 0.0037
- Config: [../../configs/gross_512x4_v3.json](../../configs/gross_512x4_v3.json)

## Daten

Alle mit Experte v2 (Gedächtnis, Festhalten an der Route, Stopp-Label, Pendelfilter), Seed 0, und den gemessenen
Fahrzeuggrenzen: v_max 1,43 m/s, Anfahren 2,6 m/s², Bremsen 3,4 m/s², ω_max 1,0 rad/s, Querbeschleunigung 1,0 m/s².
Startgeschwindigkeit jeder Fahrt zufällig 0–1,43 m/s.

- `offener_raum_v3b_2000`: 2000 Szenen offener Raum 5,4 × 5,5 m, 1–2 Kisten auf der Linie Start–Ziel, 0–2 freie Kisten (configs/offener_raum_v3b.json)
- `engstelle_v3b_3000`: 3000 Szenen T-Engstelle (configs/engstelle_v3b.json)
- `engstelle_kisten_v3b_500`: 500 Szenen T-Engstelle mit 1–3 Zusatzkisten (configs/engstelle_kisten_v3b.json)
- `engstelle_wegkisten_v3b_1000`: 1000 Szenen Kisten im Weg / Taschen (configs/engstelle_wegkisten_v3b.json)
- Zusammen: 5194 Trainings- und 1299 Validierungsszenen, 79.485 / 19.838 Samples

Neu gegenüber 08:
- `turn_prob`: zusätzliche Posen im Stand mit zufälliger Richtung (offener Raum 50 %, sonst 20 %), die Hälfte mit ω0 ≠ 0.
  Lehrt Wenden und Ziele hinter dem Roboter.
- `label_blocked`: Ist beim Fahren kein Weg aus v0 heraus fahrbar, werden trotzdem die Ausweichwege gespeichert, die nur
  mit Abbremsen fahrbar sind. Lehrt „schnell, Hindernis direkt voraus“.

## Ergebnisse

**Simulation** (offener Raum, Eurokiste, `sim_tests.py`; 08 → 10):

| Test | 08 | 10 |
|---|---|---|
| Drehtest frei, Ziel 91–180° hinten: Fortschritt zum Ziel je Wegmeter | 0,16–0,41 | 1,00 |
| Drehtest mit Kiste seitlich: Kollision | 12–28 % | 0 % |
| Kiste mittig, aus dem Stand: Wege in die Kiste | 45 % | 5 % |
| Kiste mittig, v0 = 0,6–1,43 m/s: Wege in die Kiste | 61–69 % | 2–6 % |

**Testsets** mit Seed 12345 (fremde Szenen), K = 16. Kollision ungekürzt / gekürzt wie die Expertenlabels (verrauschter Scan):

| Testset / Klasse | 08 | 10 |
|---|---|---|
| T-Engstelle | 2,1 / 0,8 % | 3,0 / 1,1 % |
| L-Engstelle | 2,5 / 1,1 % | 3,4 / 1,5 % |
| Kisten | 2,8 / 1,0 % | 4,4 / 1,9 % |
| Kiste im Weg (Experte v1) | 11,2 / 4,7 % | 15,1 / 6,3 % |
| v2: Kiste im Weg | 6,1 / 2,4 % | 9,1 / 3,8 % |
| v2: Tasche einseitig | 4,1 / 1,0 % | 5,5 / 1,8 % |
| v2: Tasche zu | 2,4 / 1,0 % | 3,6 / 1,2 % |
| offener Raum | 6,6 / 1,9 % | 3,1 / 1,1 % |

Stopp erkannt (Tasche zu): 75 % (08: 89 %).

Auf den alten Engstellen-Testsets ist 08 etwas besser. Die alten Labels stammen aber noch vom alten, trägen
Fahrzeugmodell (0,8 m/s, Bremsen 0,8 m/s²). Im offenen Raum und bei allen drei Roboterproblemen ist 10 deutlich besser.

Ein- und Ausgänge, Laden und Ziehen: siehe [../README.md](../README.md).
