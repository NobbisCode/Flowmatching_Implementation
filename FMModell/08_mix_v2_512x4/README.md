# 08_mix_v2_512x4

T + zufällige Kisten + Kisten im Weg / Taschen (Experte v2). Aktuell bestes Modell.

## Training

- Lauf: `Flow_Matching/Runs/2026-12-09_00-42-42` (Original), trainiert am 2026-12-09 00:42:42
- Netz: Hauptnetz 512 × 4, LiDAR-Encoder 720 → 256 → 128, Zeit-Einbettung 64; **1.151.464 Parameter**
- Epochen 1000, Batch 256, Lernrate 0.001 (cosine), Weight Decay 0.0001, Gradient Clip 1.0
- Startverteilung x0: noise, σ = 0.25 (skaliert); Links/rechts-Spiegeln: ja; Maske im Loss: nein
- Gewichtetes Ziehen der Samples: ja; Validierung: 20 % der Szenen (Seed 0)
- Dauer 12 min auf cuda; Loss am Ende: Train 0.0022, Val 0.0033

## Daten

- `engstelle_3000`: 3000 Szenen T-Engstelle (configs/engstelle.json, Seed 0; enthält die 1000er)
- `engstelle_kisten_500`: 500 Szenen T-Engstelle mit 1-3 zufällig verteilten Zusatzkisten (configs/engstelle_kisten.json, Seed 0)
- `engstelle_wegkisten_v2_1000`: 1000 Szenen: Kisten im Weg (70 %), Tasche einseitig (15 %), Tasche zu (15 %); Experte v2 mit Gedächtnis, Festhalten an der Route, Stopp-Label und Pendelfilter (configs/engstelle_wegkisten_v2.json, Seed 0)
- Zusammen: 3598 Trainings- und 899 Validierungsszenen, 36750 / 9275 Samples (ein Sample = Pose + Scan + ein Expertenweg)

## Ergebnisse


Kollision pro Sample (K = 16), Testsets mit Seed 12345 (fremde Szenen):

| Testset / Klasse | Kollision | alle 8 von 8 kollidieren | minADE | Stopp erkannt |
|---|---|---|---|---|
| T-Engstelle | 2,1 % | 0,1 % | 1,4 cm | – |
| Kiste im Weg (Experte v1) | 11,2 % | 1,8 % | 4,7 cm | – |
| v2: Kiste im Weg | 6,1 % | 0,9 % | 2,6 cm | – |
| v2: Tasche einseitig | 4,1 % | 0,0 % | 3,6 cm | – |
| v2: Tasche zu | 2,4 % | 0,0 % | 2,4 cm | 89 % |

Ein- und Ausgänge, Laden und Ziehen: siehe [../README.md](../README.md).

## Auf dem Roboter benutzen

`model.py` in diesem Ordner lädt `model.pt` ohne den Trainingscode (nur torch), mit derselben Schnittstelle wie
`dummy_untrained`:

```bash
~/fm_ws/venv/bin/python collector/fm_pfade_node.py --model FMModell/08_mix_v2_512x4 --k 10
```

Der Netzaufbau ist aus `Flow_Matching/Model.py` / `Train.py` (Branch `dataset-realistic-lidar-parcours` im
Trainings-Repo) übernommen. Geprüft am 16.12.2026: gleiche Eingaben und gleicher Seed ergeben exakt dieselben
Wege wie `load_run` + `sample` des Trainingscodes (Abweichung 0), und `lidar_features` im Collector stimmt exakt
mit dem Training überein.
