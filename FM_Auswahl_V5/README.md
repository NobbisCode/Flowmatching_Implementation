# Pfadauswahl für den Scout Mini

[pfadauswahl.py](pfadauswahl.py) bewertet die vom Flow-Matching-Modell erzeugten Pfade und wählt den zulässigen Pfad mit den niedrigsten Kosten. Alle Befehle im Projektverzeichnis ausführen.

## Offline testen

Die [Modultests](test_pfadauswahl.py) benötigen Python und NumPy.

```bash
python -m unittest FM_Auswahl_V5.test_pfadauswahl
```

Für die [Simulation](../scripts/test_fm_offline.py) zusätzlich PyTorch und Matplotlib installieren. Modell 10 erzeugt für den LiDAR-Scan 380 aus [example.npz](example.npz) neue Pfade aus dem Stand. Ein anderer Startwert (`--seed`) liefert eine neue Stichprobe. Mit `--save` wird die Grafik als Datei gespeichert.

```bash
python scripts/test_fm_offline.py --k 16 --seed 0
python scripts/test_fm_offline.py --experimental --k 16 --seed 0
python scripts/test_fm_offline.py --experimental --diagnose --k 16 --seed 0
python scripts/test_fm_offline.py --k 32 --seed 42 --goal 1.5 0 --save pfadauswahl.png
```

Die Grafik zeigt die Pfadauswahl, die geschätzte Längsgeschwindigkeit v(t) und die Winkelgeschwindigkeit ω(t) des gewählten Pfades. Die roten Linien markieren ±0,95 rad/s. Positive Werte entsprechen einer Linksdrehung. Die Kurven sind Modellwerte, keine gemessenen Motorbefehle.

Mit `--diagnose` erscheint zusätzlich die mittlere Gierbeschleunigung je Abschnitt. Nur das experimentelle Profil begrenzt sie auf ±2,4 rad/s². Die Berechnung dieser Grenze ist unabhängig von der Anzeige. Die blaue Standardkurve kann sie überschreiten.

## ROS 2 unter Linux

Den Planer starten, das Ziel in RViz setzen und die Motorfreigabe zur Prüfung ausgeschaltet lassen.

```bash
bash fm_paths.sh --k 16
```

Der vorhandene Loader erwartet dieses Verzeichnis. Das Modul arbeitet unabhängig von V5. Standard ist pfadauswahl. Der Knoten transformiert den Pfad nach odom und veröffentlicht ihn auf /fm_path für Pure Pursuit. Ohne geeigneten Kandidaten sendet er einen leeren Pfad. **Das Geschwindigkeitsprofil dient der Bewertung.** Die Path-Nachricht enthält keine Geschwindigkeiten. Pure Pursuit berechnet seine Stellgrößen selbst.

## Schnittstelle und Diagnose

waehle(wege, paket) erhält K × N × 2 Punkte in Metern (x vorwärts, y links), goal im selben Bezugssystem, ranges_grid über 360° (1450 Strahlen ab +x gegen den Uhrzeigersinn, inf ohne Echo) und v in m/s (offline standardmäßig 0). Rückgabe ist der nullbasierte Index oder None. waehle.info, waehle.rows[i] und waehle.profile (s, xy, kappa, v, t, omega, alpha in SI) werden bei jedem Aufruf ersetzt.

- INVALID_INPUT, INVALID_SCAN, INVALID und EMPTY kennzeichnen unbrauchbare oder fehlende Daten.
- GAP bedeutet Länge außerhalb 0,05–15 m oder Sprung über 0,50 m. NO_PROGRESS verlangt einen Start nach vorne und geringeren Zielabstand am Ende. REVERSAL bedeutet Richtungswechsel über 90°. Für die Dynamik werden letzte Punkte innerhalb von 4 cm um den Endpunkt zusammengefasst.
- COLLISION meldet ein LiDAR-Echo auf oder innerhalb der überstrichenen Sicherheitskontur. Der Laser sitzt 74 mm vor der Fahrzeugmitte. Echos strikt innerhalb des 612 × 580 mm großen Fahrzeugs werden ignoriert.
- UNKNOWN bedeutet zu geringe Sichtabdeckung. Auf den Rändern der überstrichenen Rechtecke liegen Prüfpunkte im Abstand von höchstens 5 cm. Außerhalb der Startkontur vergleicht der Algorithmus sie mit dem weitesten Echo im jeweiligen 5°-Sektor. Leere Sektoren bleiben unbekannt. Die Näherung kann Verdeckungen übersehen oder freie Flächen ohne Echo sperren.
- SPEED bedeutet, dass die Anfangsgeschwindigkeit die Hüllkurve überschreitet. Schon kleine Überschreitungen zählen. Zuerst v und Reglerparameter prüfen. Es gibt keinen Rückgriff auf abgelehnte Pfade.

## Fahrzeugkontur und Anzeige in RViz

Das Fahrzeugrechteck erhält an jeder Seite 5 cm Zuschlag. Damit beträgt die Sicherheitskontur 71,2 × 68,0 cm. Bei gerader Fahrt wächst das Rechteck in Fahrtrichtung um die Segmentlänge. Die gesamte Strecke zwischen den Stützstellen wird geprüft. Der letzte Abschnitt erhält zusätzlich den maximalen Abstand der zusammengefassten Endpunkte zum Zielpunkt des Pfades.

Die Anfangsrichtung entspricht der x-Achse des Roboters. An jedem Knick modelliert die Prüfung eine Drehung um den Fahrzeugmittelpunkt zur nächsten Segmentrichtung. Für Winkelintervalle bis 3° wird das Rechteck in der Mittelstellung um die maximale Eckverschiebung erweitert. So sind auch Zwischenstellungen abgedeckt. Das Modell bildet keine tatsächliche Pure-Pursuit-Fahrt mit Schlupf und Regelfehlern ab.

In RViz zeigt die grüne Kontur die Startpose der letzten Planung. Der gewählte Pfad ist kräftig blau, weitere zulässige Pfade sind blassblau, ausgeschlossene Pfade rot. Rote Kugeln markieren pro Kollisionspfad ein Echo mit der tiefsten Überdeckung. Der Restabstand im Protokoll gilt für den gewählten Pfad nach Abzug der Sicherheitsmarge.

Vor der Fahrt bei deaktiviertem Regler prüfen, ob Kontur, Echos und Fahrzeugposition zusammenpassen. Bei mehrfach vorhandenen Steuerungs- oder Lokalisierungsknoten zuerst die Quellen klären.

## Modell und Bewertung

```text
q = |kappa| [1/m]
v_wheel = (970 / (735 / 1.42)) / (1 + 0.96 q / 2)
v_cap = min(0.30, v_wheel, 0.95/q, sqrt(0.60/q)) [m/s]
v_next² <= v² + 2 a ds
dt = 2 ds / (v + v_next)
J = 3 e + 0.30 L + 0.10 T + 0.15 A + 0.04 / (g + 0.05)
```

735 U/min bei 1,42 m/s liefern den Umrechnungsfaktor für die gemessene Drehzahl. 970 U/min sind der beobachtete Spitzenwert in der langsamen Stufe. Die wirksame Spurweite von 0,96 m und die Gierratengrenze von 0,95 rad/s beruhen auf Odometrie. Der LiDAR ergibt etwa 1,1 m Kurvenradius gegenüber 1,5 m laut Odometrie. Wegen variablem Schlupf entfällt ein fester Korrekturfaktor. Die Diagramme zeigen Plateaus bei ±0,1 und ±0,4 m/s sowie ±0,3 und ±0,4 rad/s. Ein lateraler Messwert von null schließt Schlupf nicht aus. Robot rover enthält den Treiber und das LiDAR-PDF. Die Fahrzeugmaße stammen aus dem Projekt.

Zur Dreipunktkrümmung kommt anfangs 2y/(x²+y²) bei etwa 0,40 m Vorschau. Auf Geraden entfallen die durch q geteilten Grenzen. Die Obergrenze von 0,30 m/s entspricht Pure Pursuit und dominiert meist die Radgrenze. Rückwärtspass vom Stillstand am Ende mit 1 m/s² Bremsverzögerung, dann Vorwärtspass mit 0,8 m/s² Beschleunigung. Diese Werte und 0,60 m/s² Querbeschleunigung sind zu prüfende Annahmen. Gemessen wurden längs etwa 2,6 m/s² beim Anfahren und 3,4 m/s² beim Bremsen.

Kleinstes J gewinnt. e ist der restliche Zielabstand, L die Länge, T die Dauer, A die Summe absoluter Richtungsänderungen in Radiant und g die kleinste Restfreiheit in Metern. Die Gewichte sind empirisch. Bei den zehn gespeicherten Pfaden aus example.npz sind alle zehn zulässig. Index 9 gewinnt. Der frühere Kreis ließ zwei Pfade zu und wählte Index 8. Das Offline-Skript erzeugt neue Pfade aus demselben Scan.

Vor der Fahrt TF, Abdeckung, Neuberechnungsrate und Halt bei leerem Pfad prüfen. Der Knoten kann zwischen Berechnungen alte Pfade erneut senden. Latenz, bewegliche Hindernisse, Gierbeschleunigung und reale Regelfehler fehlen im Standardprofil. Zuerst Aufzeichnungen testen, danach auf freier Fläche mit verfügbarem Not-Aus prüfen.

## Offline-Vergleich mit Messdaten

`python scripts/test_fm_offline.py --experimental --k 16 --seed 0` bewertet dieselben Pfade zweimal und zeigt beide Profile des experimentell gewählten Pfades. Das Modell vom 17. Dezember nutzt Odometriewerte der langsamen Stufe, 1,42 m/s, 0,95 rad/s, 2,6 m/s² beim Anfahren und 3,4 m/s² beim Loslassen. Die Radformel bleibt gleich. Die angenommene Querbeschleunigungsgrenze entfällt mangels Messung. Die Raddrehzahl begrenzt bei diesen gerundeten Werten nur nahe 0,67 m⁻¹. Das experimentelle Profil begrenzt den Segmentmittelwert |Δ(vκ)/Δt| auf 2,4 rad/s², den unteren Messwert beim Einlenken (2,4 bis 3,0). Nach lokalen Geschwindigkeitsreduktionen werden die Längsbeschränkungen erneut geprüft. SPEED meldet auch einen unzulässigen Startwert oder fehlende Konvergenz nach 100 Durchläufen. alpha enthält einen Wert je Intervall. Anfangsgierrate laut Modell ist v₀κ₀. Spitzen zwischen Stützstellen, Schlupf und reale Regelung bleiben zu prüfen. Das ROS-Profil bleibt unverändert.

## Quellen und Messdaten

- R. C. Coulter (1992), [Implementation of the Pure Pursuit Path Tracking Algorithm, CMU-RI-TR-92-01](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm), Pure Pursuit.
- TUM FTM, [trajectory_planning_helpers, calc_vel_profile](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/README.md), forward/backward solver.
- SLAMTEC, LD310 RPLIDAR A2M12 v1.1, Robot rover.zip (360°, 12 m), [v1.0 online](https://wiki.slamtec.com/download/attachments/83066883/LD310_SLAMTEC_rplidar_datasheet_A2M12_v1.0_en.pdf).
- Geschwindigkeitsgrenzen.zip → Geschwindigkeitsgrenzen.md (17.12.2026), Scout_Mini_Messdiagramme.zip (9 PNG).
- [Collector](../collector/fm_collect.py), [ROS 2](../collector/fm_pfade_node.py), [Pure Pursuit](../FM_Controller/pure_pursuit.py), Scout Mini / TF (V5, 612 × 580 mm, +74 mm), [example.npz](example.npz).
