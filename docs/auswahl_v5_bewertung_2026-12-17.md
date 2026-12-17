# Wie sinnvoll sind die Regeln der Auswahl V5? (17.12.2026)

Geprüft: `FM_Auswahl_V5/fm_auswahl/pruefung.py` (Radius 0,472 m, unverändert) mit 10 Pfaden des Modells 08 auf aufgezeichneten Scans.
Lidar-Punkte im Roboterumriss sind entfernt. Künstliche Ziele in 1,5 m Abstand, am Zielpunkt selbst ist Platz:

- **Freie Sicht:** Die gerade Linie zum Ziel hat überall mehr als 0,5 m Platz.
- **Um die Ecke:** Die gerade Linie ist blockiert. Ob es einen Umweg gibt, ist nicht geprüft.

## Ergebnis

| | Fahrtest, freie Sicht | Fahrtest, um die Ecke | November, freie Sicht | November, um die Ecke |
|---|---|---|---|---|
| Fälle | 71 | 26 | 24 | 26 |
| kein Pfad gewählt | 13 % | 92 % | 42 % | 92 % |
| Pfade mit Kollision | 13 % | 77 % | 38 % | 89 % |
| davon auch mit Rechteck-Umriss + 5 cm blockiert | 97 % | 94 % | 74 % | 87 % |
| Unterschied der zwei verschiedensten Pfade (Median) | 0,11 m | 0,23 m | 0,16 m | 0,19 m |

Einfluss der Bewertung (Spannweite der gewichteten Kosten zwischen den zulässigen Pfaden, Median, freie Sicht):

| Regel | Gewicht | Fahrtest | November |
|---|---|---|---|
| Zielfortschritt | 45 % | 0,008 | 0,009 |
| Abstand | 30 % | 0,038 | 0,049 |
| Glattheit | 15 % | 0,084 | 0,077 |
| Anfangsrichtung | 10 % | 0,015 | 0,017 |

Wechsel von Scan zu Scan (Fahrtest, freie Sicht): in 46 % der Fälle eine andere Nummer, der Pfad verschiebt sich dabei im
Median aber nur um 4 cm (90 %: höchstens 22 cm). In 96 % dieser Fälle wäre der alte Pfad noch zulässig gewesen.

## Bewertung der Regeln

- **Kollision: sinnvoll.** Fast alle abgelehnten Pfade führen wirklich zu nah an Hindernisse. Einzelne Messpunkte sind
  selten schuld (höchstens 4 %). Der Kreis braucht rund 94 cm Durchfahrtsbreite. Er gilt auch am Startpunkt: Ist etwas
  näher als 47 cm, sind alle Pfade gesperrt, auch die davon weg.
- **Sicht: richtige Idee, zu streng.** Ein einziger nicht einsehbarer Punkt am Rand sperrt den ganzen Pfad, oft schon auf den
  ersten 10 bis 40 cm neben dem Roboter.
- **Bewertung: Gewichte wirken anders als gedacht.** Glattheit entscheidet am meisten, Zielfortschritt fast nichts. 10 cm mehr
  Abstand zählen so viel wie 53 cm mehr Fortschritt.
- **Stopp-Veto:** Ein einziger Stopp-Pfad sperrt alle. Kam in diesen Daten nur einmal vor.
- **Fehlt:** Festhalten am bisherigen Pfad.

## Größte Grenze: die Vorschläge des Netzes

Ist der gerade Weg blockiert, führen die meisten der 10 Pfade durch das Hindernis, und sie sind einander ähnlich. Daran
kann keine Auswahl etwas ändern. Zu prüfen: mehr Pfade (z. B. `--k 50`) oder mehr Streuung.

## Grenzen dieser Prüfung

Wenige Fälle, nur zwei Aufnahmen, künstliche Ziele, kein Live-Test beim Fahren.
