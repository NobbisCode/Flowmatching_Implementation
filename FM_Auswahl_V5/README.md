# Auswahl: welcher der K vorgeschlagenen Pfade wird genommen?

Eine Datei pro Regel:

| Regel | Was sie tut |
|---|---|
| `zufall` | Platzhalter, wählt zufällig |
| `kollisionsfrei` (Standard) | Nur Kollisionsprüfung: der Roboter als Rechteck 548 × 480 mm (Datenblatt, mit Rädern) plus 5 cm Rand fährt den Pfad in Fahrtrichtung ab, Drehen auf der Stelle an Knicks mitgeprüft. Geprüft wird nur die Prüfstrecke max(0,5 m, v · 0,3 s + Bremsweg bei 3,4 m/s²), weil der Node beim Fahren etwa alle 130 ms neu plant. Unter den dort freien Pfaden der, dessen Endpunkt dem Ziel am nächsten kommt. Wo der gewählte Pfad später kollidiert, steht in `waehle.frei_bis`, daraus `waehle.v_grenze` (Tempo, bei dem er noch 10 cm davor anhält; RViz: roter Punkt mit Text). Log: `frei 7/10 auf 0.50 m (3 ganz), Rest zum Ziel …, Kollision nach 0.68 m, v_grenze 1.20 m/s` |
| `v5` | Wirft Pfade mit Kollision oder durch nicht einsehbare Bereiche raus und bewertet den Rest (Zielfortschritt, Abstand, Glattheit, Anfangsrichtung). Kern in `fm_auswahl/pruefung.py`, `v5.py` ist nur der Anschluss |

Statusworte von `v5` im Log: `OK`, `COLLISION` (näher als 0,472 m an einem Lidar-Punkt, ab Fahrzeugmitte), `UNKNOWN` (nicht
einsehbar), `GAP` (Sprung im Pfad), `STOP` (Pfad oder Ziel näher als 0,15 m, sperrt alle Pfade).

## An V5 weiterarbeiten

Änderungen an der Logik in `fm_auswahl/pruefung.py` machen. Der Node lädt diese Datei direkt, nichts muss kopiert werden.
Solange `Config()`, `scan_cloud(...)` und `select(...)` gleich aufgerufen werden, muss `v5.py` nicht angepasst werden.

`fm_auswahl/integration.py`, `start.sh` und `tests/check.py` passen nur zum Node vor dem 17.12.2026 und laufen mit dem heutigen
nicht. Gestartet wird mit `start_fm`. Standard ist seit 18.12.2026 `kollisionsfrei`, V5 mit `--auswahl v5`.

## Eigene Regel einbauen

1. Datei anlegen, z. B. `FM_Auswahl_V5/meine_regel.py`, mit dieser Funktion:

   ```python
   def waehle(wege, paket):
       return 0        # Nummer des gewählten Pfads, 0 bis K-1. None = kein Pfad ist geeignet
   ```

2. Auf dem Roboter starten mit `./fm_paths.sh --k 10 --auswahl meine_regel`, oder vom PC mit
   `start_fm --k 10 --auswahl meine_regel` (vorher `start_fm stop`, sonst läuft das alte Netz weiter).
3. Soll sie immer gelten: `STANDARD_AUSWAHL` in `collector/fm_pfade_node.py` ändern.

## Was die Funktion bekommt

Sie wird jedes Mal aufgerufen, wenn das Netz neue Pfade vorschlägt (beim Fahren bis zu rund 9-mal pro Sekunde), im Stand also
nicht. Dazwischen bleibt die letzte Auswahl stehen.

| Eingang | Inhalt |
|---|---|
| `wege` | `[K, 20, 2]`, x (vorne) und y (links) in m im Fahrzeugframe `base_link`. Der Roboter steht bei (0, 0), dieser Startpunkt ist nicht enthalten |
| `paket["goal"]` | Ziel `[2]` in m im Fahrzeugframe |
| `paket["ranges_grid"]` | Lidar-Scan in m, Aufbau siehe `scan_to_grid` in `collector/fm_collect.py` |
| `paket["lidar"]` | Lidar, wie ihn das Netz sieht. `netz_punkte(...)` in `collector/fm_pfade_node.py` macht daraus Punkte in m |
| `paket["v"]`, `paket["w"]` | Tempo in m/s und Drehung in rad/s |
| `paket["odom_pose"]` | Roboterlage `[x, y, yaw]` im Frame `odom`, z. B. um mit dem zuletzt gewählten Pfad zu vergleichen |

`wege` und `paket` nicht verändern. Optional: ein Text in `waehle.info` erscheint im Log hinter der Nummer des Pfads. Ebenfalls optional: `waehle.kollision_xy` (Punkt `[2]` im Fahrzeugframe, wo der gewählte Pfad kollidieren würde, sonst `None`) und `waehle.v_grenze` (m/s); der Node zeigt sie in RViz als roten Punkt mit Tempogrenze (Namespace `fm_kollision`). Zwischenwerte (z. B. die letzte Auswahl) kann sich die Datei in einer globalen
Variable merken. Wirft die Funktion einen Fehler oder gibt sie eine ungültige Nummer zurück, steht das im Log, und es
wird kein Pfad ausgewählt.

In RViz ist der gewählte Pfad dick und deckend, die anderen sind dünn und blass. Der Roboter fährt den Pfad nicht.
