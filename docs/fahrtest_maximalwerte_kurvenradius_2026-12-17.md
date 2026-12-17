# Fahrtest: Höchstgeschwindigkeit, Kurvenradius und Raddrehzahlen

**Datum:** 17.12.2026 · **Fahrt:** per Fernsteuerung, Knüppel am Anschlag (±95), **langsame Geschwindigkeitsstufe** · **Aufzeichnung:** 109 s, auf dem
Roboter in `~/fm_tests/fahrtest_20261217_102850` (`/odom`, `/scout_status`, `/rc_status`, `/scan`, `/tf`)

## Ergebnis in Kürze

- Vollgas geradeaus 1,42 m/s, beim vollen Einlenken wird der Roboter kaum langsamer.
- Echter Kurvenradius bei Vollgas und vollem Einschlag: **rund 1,1 m**. Die Odometrie ergibt fälschlich 1,5 m.
- Die Odometrie misst die Drehung zu klein: in der schnellen Kurve um rund 25 %, auf der Stelle um rund 10 %.
- Geradeaus sind die Räder nicht am Limit (735 U/min, in der Kurve außen 970 U/min).

## Messwerte in den eingeschwungenen Phasen

Lidar = Bewegung aus aufeinanderfolgenden Scans (ICP), Median je Phase.

| Phase | v Odom | ω Odom | R Odom | v Lidar | ω Lidar | R Lidar | Räder außen / innen |
|---|---|---|---|---|---|---|---|
| geradeaus vor (2×) | 1,42 | 0 | – | 1,43 | 0 | – | 735 / 735 |
| geradeaus zurück (2×) | −1,43 | 0 | – | −1,48 | 0 | – | 737 / 737 |
| Kurve rechts (2×) | 1,42 | −0,95 | 1,48 m | 1,36 | −1,25 | 1,11 m | 969 / 495 |
| Kurve links (1×) | 1,42 | 0,96 | 1,48 m | 1,43 | 1,30 | 1,12 m | 970 / 496 |
| Drehen links | 0 | 0,95 | – | 0 | 1,06 | – | 236 / 236 |
| Drehen rechts | 0 | −0,94 | – | 0 | −1,03 | – | 233 / 233 |

v in m/s, ω in rad/s, Räder in U/min (Betrag). In den Kurven bewegt sich die Fahrzeugmitte zusätzlich mit rund 0,3 m/s seitlich
(Rutschen). R Lidar enthält diesen Anteil. Geschätzte Unsicherheit der Lidar-Werte: einige Prozent (Verzerrung im Scan).

## Gegenprobe

Scan im Stand vor dem Manöver gegen Scan im Stand danach, also ohne Bewegungsverzerrung. Enthält auch das Ein- und
Auslenken:

| Manöver | Drehung Odometrie | Drehung Scanvergleich | Faktor |
|---|---|---|---|
| Vollgas, Kurve rechts | −72,0° | −92,7° | 1,29 |
| Vollgas, Kurve links | 70,8° | 92,3° | 1,30 |
| Vollgas, Kurve rechts | −65,4° | −81,1° | 1,24 |

## Beschleunigung (Odometrie)

| Größe | Wert |
|---|---|
| Anfahren | rund 2,6 m/s² |
| Bremsen durch Loslassen | rund 3,4 m/s² |
| Einlenken | rund 2,4 bis 3,0 rad/s² |

## Einordnung

- Gefahren wurde in der langsamen Stufe. Sie begrenzt, nicht der Motor (Ströme zu 99 % unter rund 1 A). Der Regler wird
  zunächst auf diese Stufe ausgelegt.
- Fahren und Drehen werden getrennt begrenzt und dann addiert: außen v + ω·b/2, innen v − ω·b/2. Mit v = 1,42 m/s,
  ω = 0,955 rad/s (Odometrie) und der wirksamen Spurweite b ≈ 0,96 m (aus den Raddrehzahlen) ergibt das 970 und
  495 U/min, wie gemessen. Deshalb drehen die äußeren Räder in der Kurve schneller als bei Vollgas geradeaus.
- Ob die langsame Stufe auch Befehle über `/cmd_vel` begrenzt, ist nicht geprüft.
- Der Drehfehler der Odometrie hängt vom Manöver ab (1,1 auf der Stelle, 1,25 bis 1,3 in der schnellen Kurve). Ein fester
  Korrekturfaktor passt deshalb nicht für alle Fahrten.
- Er ist ein plausibler Grund dafür, dass das SLAM mit seltenem Abgleich die Position verloren hat.
- Nur ein Untergrund, 3 Vollgas-Kurven.
