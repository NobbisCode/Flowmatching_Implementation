"""FM-Auswahl V5: Kollision, Sicht und Bewertung nach auswahl/v5/pruefung.py (dort unverändert übernommen).

Diese Datei schließt sie nur an unsere Schnittstelle an (auswahl/README.md) und entfernt vorher Lidar-Punkte, die im
Roboter selbst liegen. Im Fahrtest vom 17.12.2026 gab es die in 15 % der Scans, und jeder davon sperrt alle Pfade.
"""

import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "v5"))
from pruefung import Config, scan_cloud, select

CONFIG = Config()           # Radius 0,472 m ab Fahrzeugmitte, siehe pruefung.py
LASER = (0.074, 0.0, 0.0)   # m, rad: Lidar im Fahrzeugframe (TF base_link -> laser_frame, wie LIDAR_X im Node)
MAX_RANGE = 12.0            # m
HALB_LAENGE, HALB_BREITE = 0.306, 0.290     # m, halber Umriss des Scout Mini (612 x 580 mm)


def waehle(wege, paket):
    """Nummer des besten Pfads oder None. waehle.info sagt danach, wie viele Pfade warum ausgeschieden sind."""
    waehle.info = ""
    r = np.array(paket["ranges_grid"], dtype=float)         # Strahl i bei i * 2 pi / N, kein Echo = inf
    schritt = 2 * np.pi / len(r)
    a = np.arange(len(r)) * schritt + LASER[2]
    weit = np.where(np.isfinite(r), r, 1e3)
    im_roboter = (np.abs(LASER[0] + weit * np.cos(a)) < HALB_LAENGE) & (np.abs(LASER[1] + weit * np.sin(a)) < HALB_BREITE)
    r[im_roboter] = np.inf
    punkte, sicht = scan_cloud(r, 0.0, schritt, 0.0, MAX_RANGE, LASER)
    nummer, zeilen = select(wege, paket["goal"], punkte, CONFIG, sicht)
    waehle.info = ", ".join(f"{status} {n}" for status, n in Counter(z["status"] for z in zeilen).most_common())
    return nummer
