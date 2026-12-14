"""
beispiel_ziehen.py — ein gespeichertes Modell laden und aus einem rohen LiDAR-Scan Wege ziehen.

Aufruf (aus src/Training_Set_Generation):
    python Flow_Matching/Modelle/beispiel_ziehen.py Flow_Matching/Modelle/08_mix_v2_512x4

Ohne echten Scan wird ein künstlicher Scan benutzt: ein Gang nach vorne, 1 m breit.
"""

import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))      # src/Training_Set_Generation

from Flow_Matching.Data import lidar_features          # noqa: E402
from Flow_Matching.Train import load_run, sample       # noqa: E402

N_BEAMS, MAX_RANGE, MIN_RANGE = 1450, 12.0, 0.15        # RPLIDAR A2M12 wie im Datensatz
V_MAX, OMEGA_MAX = 0.8, 1.5                             # Normierung von v0 / omega0 im Training


def ziehen(model, cfg, scan, goal_xy, v0=0.0, omega0=0.0, k=8, seed=0):
    """scan: [1450] Abstände in m, Strahl i zeigt nach i * 360° / 1450 (gegen den Uhrzeigersinn, 0 = vorne),
             inf = kein Echo.
    goal_xy: Ziel (x, y) in m im Fahrzeugframe (x vorne, y links).
    Rückgabe: [k, 20, 2] Wegpunkte in m im Fahrzeugframe, Abstand ca. 0,1 m, Start (0, 0) nicht enthalten."""
    lidar = lidar_features(np.asarray(scan, dtype=np.float64)[None], cfg, MAX_RANGE, MIN_RANGE)
    cond = []
    if cfg.use_goal:
        cond += [goal_xy[0] / cfg.goal_scale, goal_xy[1] / cfg.goal_scale]
    if cfg.use_speed:
        cond += [v0 / V_MAX, omega0 / OMEGA_MAX]
    lid = torch.from_numpy(np.repeat(lidar, k, 0))
    cnd = torch.tensor([cond] * k, dtype=torch.float32)
    g = torch.Generator().manual_seed(seed)
    with torch.no_grad():
        x = sample(model, lid, cnd, cfg.ode_steps, g)
    return x.numpy().reshape(k, 20, 2) * cfg.traj_scale


def kuenstlicher_gang(breite=1.0):
    """Scan in einem geraden Gang nach vorne (Wände bei y = +- breite/2), Sensor 0,074 m vor der Achse."""
    a = np.arange(N_BEAMS) * 2 * np.pi / N_BEAMS
    s = np.abs(np.sin(a))
    r = np.where(s > 1e-6, (breite / 2) / np.maximum(s, 1e-6), np.inf)
    return np.where(r < MAX_RANGE, r, np.inf)


if __name__ == "__main__":
    run = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "08_mix_v2_512x4")
    model, cfg, _ = load_run(run, "cpu")
    wege = ziehen(model, cfg, kuenstlicher_gang(1.0), goal_xy=(3.0, 0.0), v0=0.3)
    for i, w in enumerate(wege):
        ende = w[-1]
        print(f"Weg {i}: erster Punkt ({w[0, 0]:.2f}, {w[0, 1]:.2f}) m, letzter ({ende[0]:.2f}, {ende[1]:.2f}) m, "
              f"stehen bleiben: {'ja' if np.abs(w).max() < 0.15 else 'nein'}")
