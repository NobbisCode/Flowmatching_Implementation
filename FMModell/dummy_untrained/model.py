"""Untrainiertes Dummy-Netz mit derselben Schnittstelle wie das echte Flow-Matching-Netz.

Platzhalter, bis der Netzcode des Trainings (Flow_Matching/Model.py, Train.py) da ist. Die Gewichte sind zufällig
(fester Seed), die Wege sind also Unsinn. Aufbau und Größe entsprechen dem, was sich aus model.pt von
08_mix_v2_512x4 ablesen lässt, deshalb sind die gemessenen Rechenzeiten realistisch.

Schnittstelle (bleibt beim Tausch gegen das echte Modell gleich):
    model, cfg = load_model(modellordner)
    wege = ziehen(model, cfg, lidar, cond, k=10, seed=0)   # [k, 20, 2] in m, Fahrzeugframe

    lidar [720]  aufbereiteter Scan, wie ihn collector/fm_collect.py baut (Paket["lidar"])
    cond  [4]    Ziel x / 4 m, Ziel y / 4 m, v / 0,8 m/s, omega / 1,5 rad/s (Paket["cond"])
"""

import json
import math
import os

import torch
from torch import nn


class DummyFlowNet(nn.Module):
    """v_θ(x_t, t, lidar, cond) -> Geschwindigkeit [40]. Aufbau wie 08_mix_v2_512x4 (1,15 Mio. Parameter)."""

    def __init__(self, cfg):
        super().__init__()
        n_lidar = 2 * cfg["lidar_bins"]                         # 720
        n_cond = 2 * cfg["use_goal"] + 2 * cfg["use_speed"]     # 4
        self.time_emb = cfg["time_emb"]                         # 64
        self.lidar_enc = nn.Sequential(
            nn.Linear(n_lidar, cfg["lidar_hidden"]), nn.SiLU(),
            nn.Linear(cfg["lidar_hidden"], cfg["lidar_features"]), nn.SiLU())
        self.time_mlp = nn.Sequential(nn.Linear(self.time_emb, self.time_emb), nn.SiLU())
        layers, n_in = [], 40 + cfg["lidar_features"] + self.time_emb + n_cond
        for _ in range(cfg["n_layers"]):
            layers += [nn.Linear(n_in, cfg["hidden"]), nn.SiLU()]
            n_in = cfg["hidden"]
        layers.append(nn.Linear(n_in, 40))
        self.trunk = nn.Sequential(*layers)

    def embed_time(self, t):
        half = self.time_emb // 2
        freq = torch.exp(-math.log(1000.0) * torch.arange(half, dtype=torch.float32) / half)
        a = t[:, None] * freq[None] * 1000.0
        return torch.cat([torch.sin(a), torch.cos(a)], dim=1)

    def forward(self, x, t, lidar, cond):
        h = torch.cat([x, self.lidar_enc(lidar), self.time_mlp(self.embed_time(t)), cond], dim=1)
        return self.trunk(h)


def load_model(model_dir, device="cpu"):
    with open(os.path.join(model_dir, "config.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    torch.manual_seed(cfg["seed"])
    model = DummyFlowNet(cfg).to(device).eval()
    return model, cfg


@torch.no_grad()
def ziehen(model, cfg, lidar, cond, k=10, seed=0):
    """k Wege ziehen: Rauschen x_0 ~ N(0, σ²) in ode_steps Euler-Schritten nach x_1 bringen, mal traj_scale."""
    g = torch.Generator().manual_seed(seed)
    lid = torch.as_tensor(lidar, dtype=torch.float32)[None].expand(k, -1)
    cnd = torch.as_tensor(cond, dtype=torch.float32)[None].expand(k, -1)
    x = torch.randn(k, 40, generator=g) * cfg["source_sigma"]
    n = cfg["ode_steps"]
    for i in range(n):
        t = torch.full((k,), i / n)
        x = x + model(x, t, lid, cnd) / n
    return (x * cfg["traj_scale"]).reshape(k, 20, 2).numpy()
