# dummy_untrained

**Untrainiertes Platzhalter-Netz.** Die Gewichte sind zufällig (Seed 0), die gezogenen Wege sind also Unsinn.
Es dient nur dazu, die Kette Collector → Netz → Wege aufzubauen und die Rechenzeit zu messen, solange der Netzcode
des Trainings (`Flow_Matching/Model.py`, `Train.py`) fehlt.

## Gleich wie das echte Modell

- **Eingang:** `lidar` [720] und `cond` [4], genau wie `collector/fm_collect.py` sie im Paket liefert
- **Ausgang:** [K, 20, 2] Wegpunkte in m im Fahrzeugframe
- **Ziehen:** Rauschen mit σ = 0,25, 20 Euler-Schritte, mal 2 m (`config.json`, aus `08_mix_v2_512x4` übernommen)
- **Größe:** 1.151.464 Parameter. Schichtnamen und alle Gewichtsformen stimmen mit `08_mix_v2_512x4/model.pt`
  überein (am 14.12.2026 auf dem Roboter geprüft):
  ```
  lidar_enc: Linear(720→256) · SiLU · Linear(256→128) · SiLU
  time_mlp:  Linear(64→64) · SiLU          (Zeit t vorher als Sinus/Cosinus mit 64 Werten)
  trunk:     [x_t 40 | Lidar 128 | Zeit 64 | cond 4] → 4× (Linear 512 · SiLU) → Linear(512→40)
  ```

## Geraten, nicht bekannt

Aktivierung (SiLU), Zeit-Einbettung und Reihenfolge der Eingänge im Trunk stehen nicht in `model.pt`. Für die
Rechenzeit spielt das keine Rolle, für ein echtes Ergebnis schon. Deshalb die echten Gewichte **nicht** einfach in
diese Struktur laden, sondern den echten Netzcode abwarten.

## Schnittstelle

```python
model, cfg = load_model("FMModell/dummy_untrained")
wege = ziehen(model, cfg, paket["lidar"], paket["cond"], k=10, seed=0)   # [10, 20, 2] in m
```

Ein echtes Modell braucht später eine `model.py` mit denselben zwei Funktionen. Dann reicht beim Test
`--model FMModell/<ordner>`.
