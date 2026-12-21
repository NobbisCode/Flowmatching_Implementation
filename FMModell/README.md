# Trainierte Modelle (Flow Matching, Engstelle)

Jeder Ordner enthält ein trainiertes Netz:

| Datei | Inhalt |
|---|---|
| `model.pt` | Gewichte + Config (PyTorch, `torch.load(..., weights_only=True)`) |
| `config.json` | alle Trainingseinstellungen (`Flow_Matching/Config.py`) |
| `history.json` | Loss je Epoche, Zwischenauswertungen, Datensatzgrößen |
| `README.md` | wie trainiert, mit welchen Daten, Ergebnisse |

## Übersicht

| Ordner | Netz | Parameter | Trainingsdaten | Kollision* |
|---|---|---|---|---|
| [01_engstelle300_64x2](01_engstelle300_64x2) | 64 × 2 | 36.104 | 300 Szenen T | 44,6 % (Val) |
| [02_engstelle300_128x2](02_engstelle300_128x2) | 128 × 2 | 87.016 | 300 Szenen T | 27,1 % (Val) |
| [03_engstelle300_256x3](03_engstelle300_256x3) | 256 × 3 | 299.176 | 300 Szenen T | 13,8 % (Val) |
| [04_engstelle300_512x4](04_engstelle300_512x4) | 512 × 4 | 1.151.464 | 300 Szenen T | 6,2 % (Test T) |
| [05_engstelle1000_512x4](05_engstelle1000_512x4) | 512 × 4 | 1.151.464 | 1000 Szenen T | 3,2 % (Test T) |
| [06_engstelle3000_512x4](06_engstelle3000_512x4) | 512 × 4 | 1.151.464 | 3000 Szenen T | 2,7 % (Test T) |
| [07_mix_v1_512x4](07_mix_v1_512x4) | 512 × 4 | 1.151.464 | 3000 T + 500 zufällige Kisten + 1000 Kisten im Weg (Experte v1) | 2,4 % (Test T) |
| [08_mix_v2_512x4](08_mix_v2_512x4) | 512 × 4 | 1.151.464 | 3000 T + 500 zufällige Kisten + 1000 Kisten im Weg / Taschen (Experte v2) | 2,1 % (Test T) |
| [10_mix_v3b_512x4](10_mix_v3b_512x4) | 512 × 4 | 1.151.464 | 2000 offener Raum + 3000 T + 500 Kisten + 1000 Kisten im Weg / Taschen (Experte v2, gemessene Fahrzeuggrenzen, Wenden aus dem Stand) | 3,0 % (Test T) |

\* Anteil der gezogenen Wege, bei denen der Fahrzeugkreis (r = 0,3 m) ein Hindernis berührt. „Val“ = Validierungsszenen des
300er-Datensatzes; „Test T“ = eigenes Testset `engstelle_test_seed12345` (100 fremde Szenen). Ergebnisse je Szenenklasse
(Kisten im Weg, Taschen, Stopp) stehen in den README-Dateien von 06–08.

**Empfehlung:** `10_mix_v3b_512x4` (Standard seit 18.12.2026). Es plant auch zu Zielen seitlich/hinter dem Roboter, wendet aus dem Stand und weicht einer Kiste direkt zwischen Roboter und Ziel aus. Auf den alten Engstellen-Testsets ist `08_mix_v2_512x4` etwas besser (Labels noch vom alten, trägen Fahrzeugmodell); 08 bleibt zum Vergleich im Ordner. Details: [10_mix_v3b_512x4/README.md](10_mix_v3b_512x4/README.md).

## Was das Netz macht

Flow Matching: Das Netz `v_θ(x_t, t, c)` sagt eine Geschwindigkeit voraus, die ein Rauschen `x_0` in `n_steps = 20`
Euler-Schritten in einen Weg `x_1` überführt:

```
x_0 ~ N(0, σ²),  σ = 0,25          (40 Zahlen, skaliert)
für i = 0 … 19:  t = i / 20;  x ← x + (1/20) · v_θ(x, t, c)
Weg = x · traj_scale (= 2 m)
```

Jedes Ziehen liefert einen anderen plausiblen Weg (z. B. links oder rechts um ein Hindernis). Üblich: K = 8–16 Wege
ziehen und einen auswählen.

## Eingänge (Bedingung c)

Alle Größen im **Fahrzeugframe**: Ursprung = Fahrzeugmitte (base_link), x nach vorne, y nach links.

| Eingang | Rohform | Aufbereitung fürs Netz |
|---|---|---|
| LiDAR-Scan | 1450 Abstände in m, Strahl i zeigt nach i · 360° / 1450 (0 = vorne, gegen den Uhrzeigersinn), `inf` = kein Echo; Sensor 0,074 m vor der Fahrzeugmitte | `lidar_bins` Sektoren (360, bei 01–03: 180). Pro Sektor 2 Werte: `min(0,15 m / r_min, 1)` (nah = 1, fern → 0; ohne Echo zählt r = 12 m) und der Anteil Strahlen mit Echo. Ergibt 720 (bzw. 360) Zahlen, zuerst alle Abstandswerte, dann alle Echo-Anteile |
| Ziel | (x, y) in m | geteilt durch `goal_scale` = 4 m |
| Geschwindigkeit | v0 in m/s, ω0 in rad/s | v0 / 0,8, ω0 / 1,5 |

Die Funktion `lidar_features` in `Flow_Matching/Data.py` macht die LiDAR-Aufbereitung. Das Beispielskript zeigt den ganzen Weg
vom rohen Scan zum Ergebnis.

Hinweise zum Scan:
- **Training:** Die Scans im Training stammen aus einer Simulation des echten Sensors (RPLIDAR A2M12 auf dem Scout Mini),
  mit Messrauschen, Ausfällen an Kanten und auf Flächen und den vom Roboter verdeckten Sektoren 152–155° und 165–169°.
- **Strahlen 0 und 1449:** sind im Training immer `inf`.

## Ausgang

40 Zahlen = 20 Wegpunkte (x1, y1, x2, y2, …), mal 2 m → Meter im Fahrzeugframe. Der Startpunkt (0, 0) ist nicht enthalten.

- **Abstand:** Die Punkte folgen im Abstand von etwa 0,1 m, der Weg ist also höchstens 2 m lang.
- **Ende:** Der Weg endet früher, wenn das Ziel erreicht ist oder der Fahrzeugkreis den gesehenen Freiraum verlässt
  (Sichtgrenze). Die restlichen Punkte liegen dann gesammelt auf dem letzten Punkt.
- **Stehen bleiben:** nur bei Modell 08. Alle Punkte liegen nahe (0, 0), im Test als „alle Punkte innerhalb von 0,15 m“
  gewertet. Der Experte gibt das aus, wenn es keinen Weg zum Ziel gibt.
- **Ungeglättet:** Die Wege sind ungeglättet (A*-Experte auf 0,1-m-Raster, mit Abstandskosten). Die Geschwindigkeit ist nicht
  Teil der Ausgabe.

## Laden und Ziehen

```bash
cd src/Training_Set_Generation
python Flow_Matching/Modelle/beispiel_ziehen.py Flow_Matching/Modelle/08_mix_v2_512x4
```

```python
from Flow_Matching.Train import load_run
model, cfg, history = load_run("Flow_Matching/Modelle/08_mix_v2_512x4", "cpu")
# ziehen(...) aus beispiel_ziehen.py: Scan [1450], Ziel (x, y), v0, ω0 -> [K, 20, 2] in m
```

Zum Laden wird der Code in `src/Training_Set_Generation/Flow_Matching/` gebraucht (`Config.py`, `Model.py`, `Train.py`, `Data.py`).

## Grenzen

- Trainiert nur auf der Engstelle (Gang durch eine Kistenwand mit Querwand dahinter, Raum 5,4 × 5,5 m) und ihren Varianten.
  Andere Umgebungen sind ungetestet.
- **Häufigster Fehler:** Das Netz fährt über die Stelle hinaus, an der der Expertenweg endet (Sichtgrenze), zum Beispiel in
  eine Kiste, die gerade noch sichtbar ist. Ein Kollisionscheck der gezogenen Wege gegen den Scan vermeidet das meist:
  Bei Modell 08 und K = 8 kollidieren je nach Testset an höchstens 2 % der Posen alle Wege.
- Das Netz hat kein Gedächtnis. Es sieht nur den aktuellen Scan.
