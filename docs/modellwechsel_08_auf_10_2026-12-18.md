# Modellwechsel 08 → 10 (`10_mix_v3b_512x4`)

**Datum:** 18.12.2026 · **Quelle:** PoserClaus/flow-matching-path-planner, Branch `dataset-realistic-lidar-parcours`,
Commit `66e1e59`, `src/Training_Set_Generation/Flow_Matching/Modelle/10_mix_v3b_512x4`

## Was geändert wurde

- `FMModell/10_mix_v3b_512x4/` neu: `model.pt`, `config.json`, `history.json` und `README.md` aus dem Trainings-Repo,
  `model.py` als Kopie des Adapters von 08 (gleicher Netzaufbau)
- Standardmodell in `collector/fm_collect.py` (`DEFAULT_MODEL`) auf 10 umgestellt. Damit nutzen `fm_paths.sh`,
  `fm_pfade_node.py` und `fm_netz_test.py` ohne `--model` automatisch das neue Netz
- 08 bleibt im Ordner, zurück mit `--model FMModell/08_mix_v2_512x4`
- Hilfetexte, `README.md` und `FMModell/README.md` angepasst

## Prüfung der Kompatibilität

Eingänge und Netz sind gleich wie bei 08, deshalb musste an der Aufbereitung nichts geändert werden:

| | 08 | 10 |
|---|---|---|
| Parameter | 1.151.464 | 1.151.464 |
| Lidar | 1450 Strahlen, max. 12 m → 360 Sektoren, `inverse` | gleich |
| Ziel | x / 4 m, y / 4 m | gleich |
| Geschwindigkeit | v / 0,8, ω / 1,5 (aus dem Datensatz) | v / 0,8, ω / 1,5 (fest: `v_norm`, `omega_norm`) |
| Ausgang | 20 Punkte × 2 m, 20 Euler-Schritte, σ = 0,25 | gleich |

`cartesian_range` steht neu in der Config, gilt aber nur für die Lidar-Kodierung `cartesian` und wird hier nicht benutzt.

## Kurztest (PC, CPU, leerer Scan, Stand, K = 10, Seed 0)

Mittlerer Endpunkt der 10 Wege im Fahrzeugframe:

| Ziel | 08 | 10 |
|---|---|---|
| vorne (2, 0) | (0,37, 0,02) | (1,40, −0,08) |
| hinten (−2, 0,3) | (−0,67, 0,18) | (−0,56, 0,63) |
| links (0, 2) | (−0,22, 0,58) | (0,25, 1,52) |

Laden mit `strict` klappt, Rechenzeit gleich (~0,1–0,2 s für K = 10 auf dem PC). Der leere Scan ist kein Trainingsfall.
Der Test zeigt also nur, dass das Netz lädt und Richtung Ziel plant, nicht, wie gut es fährt.

## Offen

- Auf dem Roboter noch nicht getestet. Laut Modell-README ist 10 auf den alten Engstellen-Testsets etwas schlechter
  als 08 (z. B. T-Engstelle 3,0 statt 2,1 % Kollision) und erkennt die geschlossene Tasche seltener (75 statt 89 %).
  Bei Ziel seitlich/hinten, beim Wenden und bei einer Kiste direkt vor dem Ziel ist es deutlich besser.
