"""Auswahl „kollisionsfrei“: nimmt den Pfad, der laut Lidar kollisionsfrei ist und dem Ziel am nächsten kommt.

Kollisionsprüfung mit dem Rechteck des Roboters statt mit einem Kreis:
  - Umriss 548 x 480 mm (Datenblatt, mit Rädern), rundum RAND = 5 cm dazu
  - Das Rechteck fährt den Pfad ab (0, 0) ab und zeigt dabei in Fahrtrichtung (Tangente des Pfads). Rückwärts zählt
    wie vorwärts, das Rechteck ist symmetrisch. Je gerades Stück ist die überstrichene Fläche ein verlängertes Rechteck.
  - Pfadpunkte, die weniger als MIN_STUECK = 2 cm vom vorigen entfernt sind, werden übersprungen. Am Pfadende zittert
    das Netz im Millimeterbereich; das wären sonst Drehungen auf der Stelle, die es nicht gibt (Fehler < 2 cm < RAND)
  - Ändert sich die Richtung (am Start gegenüber der jetzigen Ausrichtung oder an einem Knick), wird das Drehen auf der
    Stelle in Schritten von höchstens DREH_SCHRITT = 15° mitgeprüft (Fehler an den Ecken < 4 mm)
  - Kollision: ein Lidar-Punkt liegt in einem der Rechtecke
Unter den freien Pfaden gewinnt der, dessen Endpunkt dem Ziel am nächsten liegt.

Keine Sichtprüfung, kein Stopp-Veto, keine Gewichte (anders als V5).
Lidar-Punkte im Roboterumriss (548 x 480 mm, ohne Rand) werden vorher entfernt: das sind Treffer am eigenen Aufbau.
Schnittstelle: README.md in diesem Ordner.
"""

import numpy as np

HALB_LAENGE, HALB_BREITE = 0.548 / 2, 0.480 / 2     # m, Scout Mini mit Rädern (Datenblatt)
RAND = 0.05                 # m, Sicherheitsabstand rundum
DREH_SCHRITT = np.radians(15.0)    # Lücke zwischen zwei Drehschritten an den Ecken < 4 mm, weit unter RAND
MIN_STUECK = 0.02           # m, Pfadpunkte näher am vorigen werden übersprungen (Zittern am Pfadende, < RAND)
LASER = (0.074, 0.0)        # m: Lidar im Fahrzeugframe (wie in v5.py)
MAX_RANGE = 12.0            # m


def lidar_punkte(ranges_grid):
    """Scan auf dem Trainingsraster -> Punkte [N, 2] in m im Fahrzeugframe, ohne Punkte im Roboter."""
    r = np.asarray(ranges_grid, dtype=float)
    a = np.arange(len(r)) * (2 * np.pi / len(r))
    treffer = np.isfinite(r) & (r > 0) & (r <= MAX_RANGE)
    xy = np.column_stack([LASER[0] + r[treffer] * np.cos(a[treffer]), LASER[1] + r[treffer] * np.sin(a[treffer])])
    im_roboter = (np.abs(xy[:, 0]) < HALB_LAENGE) & (np.abs(xy[:, 1]) < HALB_BREITE)
    return xy[~im_roboter]


def rechtecke(weg):
    """Pfad [20, 2] -> Rechtecke [R, 5] (Mitte x, Mitte y, Richtung, halbe Länge, halbe Breite), zusammen genau die
    Fläche, die der Roboter (mit RAND) überstreicht, ab (0, 0) mit Richtung 0.
    Gerades Stück: der Roboter zeigt in Fahrtrichtung, die überstrichene Fläche ist also ein um die Stücklänge
    verlängertes Rechteck. Richtungswechsel: Drehen auf der Stelle, Zwischenlagen in Schritten von DREH_SCHRITT."""
    hl, hb = HALB_LAENGE + RAND, HALB_BREITE + RAND
    p = [np.zeros(2)]
    for q in np.asarray(weg, float):
        if np.hypot(*(q - p[-1])) >= MIN_STUECK:
            p.append(q)
    p = np.array(p)
    if len(p) < 2:
        return np.array([[0.0, 0.0, 0.0, hl, hb]])
    d = np.diff(p, axis=0)
    laenge = np.hypot(d[:, 0], d[:, 1])
    a = p[:-1]
    # Richtung je Stück; vorwärts und rückwärts gleich (Periode pi), jeweils die nächste zur vorigen Richtung
    yaw = np.unwrap(np.r_[0.0, np.arctan2(d[:, 1], d[:, 0])], period=np.pi)
    m = a + d / 2
    out = [np.array([[0.0, 0.0, 0.0, hl, hb]]),
           np.column_stack([m, yaw[1:], hl + laenge / 2, np.full(len(m), hb)])]
    # Zwischenlagen nur bei Drehungen über DREH_SCHRITT (Anfangs- und Endlage sind schon Rechtecke)
    dreh = np.diff(yaw)
    for k in np.flatnonzero(np.abs(dreh) > DREH_SCHRITT):
        n = int(np.ceil(abs(dreh[k]) / DREH_SCHRITT))
        w = yaw[k] + dreh[k] * np.arange(1, n) / n
        out.append(np.column_stack([np.full((n - 1, 2), a[k]), w, np.full(n - 1, hl), np.full(n - 1, hb)]))
    return np.concatenate(out)


def frei_maske(wege, punkte):
    """[K] bool: True, wenn kein Lidar-Punkt in der Fläche liegt, die der Roboter (mit RAND) entlang des Pfads
    überstreicht. Alle Rechtecke aller Pfade in einer Rechnung."""
    if not len(punkte):
        return np.ones(len(wege), bool)
    r = [rechtecke(w) for w in wege]
    anfang = np.cumsum([0] + [len(x) for x in r[:-1]])
    r = np.concatenate(r).astype(np.float32)
    # nur Punkte, die überhaupt erreichbar sind
    reichweite = np.hypot(HALB_LAENGE + RAND, HALB_BREITE + RAND)
    lo, hi = r[:, :2].min(0) - reichweite, r[:, :2].max(0) + reichweite
    q = punkte[np.all((punkte >= lo) & (punkte <= hi), axis=1)].astype(np.float32)
    if not len(q):
        return np.ones(len(wege), bool)
    dx = q[None, :, 0] - r[:, None, 0]
    dy = q[None, :, 1] - r[:, None, 1]
    c, s = np.cos(r[:, 2])[:, None], np.sin(r[:, 2])[:, None]
    innen = (np.abs(dx * c + dy * s) < r[:, 3:4]) & (np.abs(dy * c - dx * s) < r[:, 4:5])
    return ~np.logical_or.reduceat(innen.any(axis=1), anfang)


def ist_frei(weg, punkte):
    """Ein Pfad: True, wenn frei (siehe frei_maske)."""
    return bool(frei_maske([weg], punkte)[0])


def waehle(wege, paket):
    """Nummer des freien Pfads mit dem kleinsten Restabstand zum Ziel, oder None, wenn keiner frei ist."""
    punkte = lidar_punkte(paket["ranges_grid"])
    frei = np.flatnonzero(frei_maske(wege, punkte))
    if not len(frei):
        waehle.info = f"frei 0/{len(wege)}"
        return None
    rest = np.linalg.norm(np.asarray(wege)[frei, -1] - np.asarray(paket["goal"], float), axis=1)
    i = int(frei[np.argmin(rest)])
    waehle.info = f"frei {len(frei)}/{len(wege)}, Rest zum Ziel {rest.min():.2f} m"
    return i


waehle.info = ""
