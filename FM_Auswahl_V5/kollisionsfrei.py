"""Auswahl „kollisionsfrei“: nimmt den Pfad, der laut Lidar kollisionsfrei ist und dem Ziel am nächsten kommt.

Lockerer als V5. Die einzige Prüfung ist dieselbe Kollisionsprüfung wie in V5 (Kreis mit Radius 0,472 m um die
Fahrzeugmitte, entlang des ganzen Pfads ab (0, 0), gegen alle Lidar-Punkte, `points_distance` aus fm_auswahl/pruefung.py).
Weggelassen gegenüber V5:
  - Sicht (UNKNOWN): Bereiche, die der Lidar nicht sieht, sperren den Pfad nicht mehr
  - Stopp-Veto: ein kurzer Pfad sperrt nicht mehr alle anderen
  - Bewertung mit vier Gewichten: unter den freien Pfaden zählt nur, wie nah der Endpunkt dem Ziel kommt

Wie in v5.py werden Lidar-Punkte im Roboterumriss vorher entfernt.
Schnittstelle: README.md in diesem Ordner.
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "fm_auswahl"))
from pruefung import points_distance

RADIUS = 0.472              # m ab Fahrzeugmitte, wie Config().radius in pruefung.py (V5)
LASER = (0.074, 0.0)        # m: Lidar im Fahrzeugframe (wie in v5.py)
MAX_RANGE = 12.0            # m
HALB_LAENGE, HALB_BREITE = 0.306, 0.290     # m, halber Umriss des Scout Mini (612 x 580 mm)


def lidar_punkte(ranges_grid):
    """Scan auf dem Trainingsraster -> Punkte [N, 2] in m im Fahrzeugframe, ohne Punkte im Roboter."""
    r = np.asarray(ranges_grid, dtype=float)
    a = np.arange(len(r)) * (2 * np.pi / len(r))
    treffer = np.isfinite(r) & (r > 0) & (r <= MAX_RANGE)
    xy = np.column_stack([LASER[0] + r[treffer] * np.cos(a[treffer]), LASER[1] + r[treffer] * np.sin(a[treffer])])
    im_roboter = (np.abs(xy[:, 0]) < HALB_LAENGE) & (np.abs(xy[:, 1]) < HALB_BREITE)
    return xy[~im_roboter]


def abstaende(wege, punkte):
    """Kleinster Abstand jedes Pfads (ab (0, 0)) zu den Lidar-Punkten, [K] in m. Ohne Punkte: inf."""
    if not len(punkte):
        return np.full(len(wege), np.inf)
    return np.array([points_distance(np.vstack(([0.0, 0.0], np.asarray(w, float))), punkte) for w in wege])


def waehle(wege, paket):
    """Nummer des freien Pfads mit dem kleinsten Restabstand zum Ziel, oder None, wenn keiner frei ist."""
    d = abstaende(wege, lidar_punkte(paket["ranges_grid"]))
    frei = np.flatnonzero(d > RADIUS)
    nah = float(d.min()) if len(d) else float("nan")
    if not len(frei):
        waehle.info = f"frei 0/{len(wege)}, kleinster Abstand {nah:.2f} m"
        return None
    rest = np.linalg.norm(np.asarray(wege)[frei, -1] - np.asarray(paket["goal"], float), axis=1)
    i = int(frei[np.argmin(rest)])
    waehle.info = f"frei {len(frei)}/{len(wege)}, Abstand {d[i]:.2f} m, Rest zum Ziel {rest.min():.2f} m"
    return i


waehle.info = ""
