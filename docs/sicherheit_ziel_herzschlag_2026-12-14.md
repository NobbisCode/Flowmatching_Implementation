# Sicherheit: Flow Matching hält an, wenn das Zielfenster weg ist

**Datum:** 14.12.2026 · **Dateien:** `telemetry/goal_picker.py`, `collector/fm_collect.py`,
`collector/fm_pfade_node.py` · **Ort:** Zielfenster auf dem PC, Pfade-Node auf dem Roboter `scoutmini`

## Ergebnis in Kürze

Ohne laufendes Zielfenster rechnet der Roboter keine neuen Pfade. Beim normalen Schließen stoppt er sofort, bei
einem Absturz des Fensters, einem hängenden PC oder einem WLAN-Abriss nach 1 s. Gibt man danach ein neues Ziel,
läuft er weiter.

## Warum zwei Mechanismen

Eine Abmeldung beim Schließen allein reicht nicht: Stürzt das Fenster ab, hängt der PC oder reißt das WLAN ab,
kommt keine Abmeldung mehr an, und der Roboter würde mit dem alten Ziel weiterrechnen. Deshalb gibt es zusätzlich
einen Herzschlag, dessen Ausbleiben ebenfalls stoppt.

| Mechanismus | Auslöser | Reaktion |
|---|---|---|
| **Herzschlag** | Fenster sendet das aktive Ziel alle 0,2 s auf `/fm_goal` | Kommt auf dem Roboter länger als 1 s (`GOAL_TIMEOUT`) nichts, gilt das Ziel als abgelaufen |
| **Zurücknehmen** | Fenster wird normal geschlossen (X, Ctrl+C) und sendet „kein Ziel“ (Punkt = NaN, 5-mal) | Ziel sofort ungültig |

Ohne gültiges Ziel liefert `Collector.package_for_scan()` kein Paket. Der Pfade-Node zieht dann keine Pfade und
sendet einmal `DELETEALL`, damit die alten Linien sofort aus RViz verschwinden. Die Zeit wird mit der Empfangszeit
auf dem Roboter gemessen (`time.monotonic()`), deshalb müssen die Uhren von PC und Roboter nicht übereinstimmen.
Mit `--goal X Y` (festes Ziel für Tests) gilt der Mechanismus nicht.

## Problem beim ersten Versuch: WLAN-Lücken

Zuerst lief `/fm_goal` als „reliable“. Auf dem Roboter kamen im Mittel 4 Nachrichten pro Sekunde an, aber mit
Lücken bis **1,34 s**. Bei „reliable“ wartet DDS auf verlorene Pakete, bevor es neuere ausliefert, und so stauen
sich die Nachrichten. Das Ziel lief dadurch fälschlich ab.

Abhilfe: Der Herzschlag läuft jetzt als **best effort**, ein verlorenes Paket wird einfach durch das nächste
ersetzt. Messung über 20 s auf dem Roboter:

| QoS | Rate | Median-Abstand | 99 % unter | größte Lücke | Lücken > 1 s |
|---|---|---|---|---|---|
| reliable (vorher, ~6 s) | 4,1 Hz | – | – | 1344 ms | ja |
| best effort (jetzt, 20 s) | 4,3 Hz | 238 ms | 605 ms | 614 ms | 0 |

Der Timeout bleibt bei 1 s. Ein Fehlalarm würde die Pfade nur kurz pausieren, liegt also auf der sicheren Seite.

## Test (live, Roboter stand still)

Das Fenster wurde auf dem PC durch ein Skript mit derselben Logik ersetzt (Klick und Bestätigen simuliert). „Absturz“
= Prozess hart beendet, ohne Aufräumen. Uhren PC/Roboter weichen 0,01 s ab.

| Fall | Ereignis (PC) | Reaktion (Roboter) | Verzögerung |
|---|---|---|---|
| Ziel setzen | 898,29 | Ziel übernommen 898,38, Pfade ab 898,49 | 0,2 s |
| **Absturz** des Fensters | 902,30 | „Ziel abgelaufen“, keine Pfade 903,23 | **0,9 s** |
| neues Ziel | 909,99 | Ziel übernommen 909,99 | < 0,1 s |
| **normales Schließen** | 913,99 | „Ziel zurückgenommen“ 913,99 | **< 0,1 s** |
| neues Ziel | 920,40 | Ziel übernommen 920,49 | 0,1 s |
| **Absturz** | ≈ 924,4 | „Ziel abgelaufen“ 925,50 | ≈ 1 s |

(Zeiten: Unix-Sekunden 1797242xxx, gekürzt.) Zwischen den Fällen meldete der Node fortlaufend
„Kein Paket, keine Pfade: Ziel abgelaufen (seit … s kein /fm_goal)“.

Beim ersten Versuch stürzte der Node ab, weil ROS lyrical `get_logger().warn()` nicht mehr kennt (jetzt
`warning()`). Auch dabei entstanden keine Pfade mehr, ein Absturz ist aber nicht das gewollte Verhalten.

## Grenzen

- Geprüft ist, dass keine **Pfade** mehr entstehen. Einen Fahrbefehl gibt es noch nicht. Wenn später ein
  Pfadfolger dazukommt, braucht er eine eigene Absicherung: Ohne neue Pfade muss er anhalten.
- Ob die Linien in RViz sofort verschwinden (`DELETEALL`), wurde nur im Code geprüft, nicht in RViz beobachtet.
- Bis zu 1 s Reaktionszeit beim Absturz des Fensters oder WLAN-Abriss.
