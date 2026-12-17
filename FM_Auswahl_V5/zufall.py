"""Platzhalter: wählt zufällig einen der vorgeschlagenen Pfade. Schnittstelle siehe README.md in diesem Ordner."""

import numpy as np

rng = np.random.default_rng()


def waehle(wege, paket):
    """wege: [K, 20, 2] in m im Fahrzeugframe. Rückgabe: Nummer des gewählten Pfads (0 bis K-1)."""
    return int(rng.integers(len(wege)))
