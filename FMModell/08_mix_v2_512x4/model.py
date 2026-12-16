"""Adapter für das trainierte Netz 08_mix_v2_512x4: model.pt laden und Wege ziehen.

Der Netzaufbau ist 1:1 aus dem Trainingscode übernommen (Repo PoserClaus/flow-matching-path-planner, Branch
dataset-realistic-lidar-parcours, src/Training_Set_Generation/Flow_Matching/Model.py und Train.py: FlowMLP,
time_embedding, source_sample, sample). Er braucht nur torch, nicht den restlichen Trainingscode.

Wichtig gegenüber dem Dummy: Reihenfolge der Eingänge im Trunk ist [x_t | Zeit | cond | Lidar], und die
Zeit-Einbettung nutzt Frequenzen 1 … 1000 mal 2π.

Schnittstelle wie FMModell/dummy_untrained/model.py:
    model, cfg = load_model(modellordner)
    wege = ziehen(model, cfg, lidar, cond, k=10, seed=0)   # [k, 20, 2] in m, Fahrzeugframe base_link

    lidar [720]  aufbereiteter Scan, wie ihn collector/fm_collect.py baut (Paket["lidar"])
    cond  [4]    Ziel x / 4 m, Ziel y / 4 m, v / 0,8 m/s, omega / 1,5 rad/s (Paket["cond"])
"""

import math
import os

import torch
from torch import nn


def time_embedding(t, dim):
    """t in [0, 1] -> [B, dim] Sinus/Cosinus mit Frequenzen von 1 bis 1000 (wie im Training)."""
    half = dim // 2
    freqs = torch.exp(torch.linspace(0.0, math.log(1000.0), half, device=t.device))
    ang = t[:, None] * freqs[None, :] * 2 * math.pi
    return torch.cat([torch.sin(ang), torch.cos(ang)], dim=-1)


class FlowMLP(nn.Module):
    """v_θ(x_t, t, lidar, cond) -> Geschwindigkeit [40]. Schichtnamen müssen zu model.pt passen."""

    def __init__(self, cfg, lidar_dim, cond_dim, out_dim=40):
        super().__init__()
        self.cfg, self.out_dim = cfg, out_dim
        if lidar_dim > 0:
            self.lidar_enc = nn.Sequential(
                nn.Linear(lidar_dim, cfg["lidar_hidden"]), nn.SiLU(),
                nn.Linear(cfg["lidar_hidden"], cfg["lidar_features"]), nn.SiLU())
            n_lidar = cfg["lidar_features"]
        else:
            self.lidar_enc, n_lidar = None, 0
        self.time_mlp = nn.Sequential(nn.Linear(cfg["time_emb"], cfg["time_emb"]), nn.SiLU())
        layers, n_in = [], out_dim + cfg["time_emb"] + cond_dim + n_lidar
        for _ in range(cfg["n_layers"]):
            layers += [nn.Linear(n_in, cfg["hidden"]), nn.SiLU()]
            if cfg.get("dropout", 0.0) > 0:
                layers.append(nn.Dropout(cfg["dropout"]))
            n_in = cfg["hidden"]
        layers.append(nn.Linear(n_in, out_dim))
        self.trunk = nn.Sequential(*layers)

    def forward(self, x_t, t, lidar, cond):
        parts = [x_t, self.time_mlp(time_embedding(t, self.cfg["time_emb"])), cond]
        if self.lidar_enc is not None:
            parts.append(self.lidar_enc(lidar))
        return self.trunk(torch.cat(parts, dim=-1))


def load_model(model_dir, device="cpu"):
    """model.pt laden. Die Config kommt aus dem Checkpoint selbst (passt so sicher zu den Gewichten)."""
    ckpt = torch.load(os.path.join(model_dir, "model.pt"), map_location=device, weights_only=True)
    cfg = dict(ckpt["config"])
    model = FlowMLP(cfg, ckpt["lidar_dim"], ckpt["cond_dim"]).to(device)
    model.load_state_dict(ckpt["state_dict"])     # strict: bricht ab, wenn ein Name oder eine Form nicht passt
    model.eval()
    return model, cfg


def source_sample(cfg, k, generator=None):
    """Startpunkte x_0 [k, 40] (skaliert), wie source_sample() im Training."""
    x = torch.randn((k, 40), generator=generator) * cfg["source_sigma"]
    if cfg["source"] == "line":
        i = torch.arange(1, 21, dtype=x.dtype)
        line = torch.stack([i * cfg["line_spacing"] / cfg["traj_scale"], torch.zeros_like(i)], -1).reshape(-1)
        x = x + line
    return x


@torch.no_grad()
def ziehen(model, cfg, lidar, cond, k=10, seed=0):
    """k Wege ziehen: x_0 in ode_steps Euler-Schritten nach x_1 bringen, mal traj_scale.
    Rückgabe: numpy [k, 20, 2] in m im Fahrzeugframe (x vorne, y links), Start (0, 0) nicht enthalten."""
    g = torch.Generator().manual_seed(int(seed))
    lid = torch.as_tensor(lidar, dtype=torch.float32)[None].expand(k, -1)
    cnd = torch.as_tensor(cond, dtype=torch.float32)[None].expand(k, -1)
    x = source_sample(cfg, k, g)
    n = cfg["ode_steps"]
    dt = 1.0 / n
    for i in range(n):
        t = torch.full((k,), i * dt)
        x = x + dt * model(x, t, lid, cnd)
    return (x * cfg["traj_scale"]).reshape(k, 20, 2).numpy()
