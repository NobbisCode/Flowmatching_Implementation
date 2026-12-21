"""Neue Pfade für Scan 380 ohne ROS und Motorbefehle erzeugen."""
import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "FMModell" / "10_mix_v3b_512x4"


def auswahl(index):
    return "Kein zulässiger Pfad" if index is None else f"Pfad {index}"


def main():
    parser = argparse.ArgumentParser(description=__doc__, add_help=False,
                                     usage="%(prog)s [--k K] [--seed S] [--goal X Y] [--experimental] [--diagnose] [--save DATEI]")
    parser._optionals.title = "Optionen"
    parser.add_argument("-h", "--help", action="help", help="Hilfe anzeigen und beenden")
    parser.add_argument("--k", type=int, default=16, help="Anzahl der Pfade (Standard 16)")
    parser.add_argument("--seed", type=int, default=0, help="Startwert des Zufallsgenerators (Standard 0)")
    parser.add_argument("--experimental", action="store_true",
                        help="Pfade mit den Messwerten vom 17. Dezember bewerten und beide Profile vergleichen")
    parser.add_argument("--goal", type=float, nargs=2, metavar=("X", "Y"), help="Ziel im Fahrzeugkoordinatensystem in Metern")
    parser.add_argument("--save", type=Path, help="Grafik als PNG speichern statt im Fenster anzeigen")
    parser.add_argument("--diagnose", action="store_true",
                        help="Zusätzlich die mittlere Gierbeschleunigung je Abschnitt anzeigen")
    args = parser.parse_args()
    if args.k < 1:
        parser.error("--k muss größer als null sein")
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(MODEL))
    import model
    from FM_Auswahl_V5 import pfadauswahl as fm
    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    with np.load(ROOT / "FM_Auswahl_V5" / "example.npz") as data:
        r = data["ranges"]
        goal = np.asarray(args.goal if args.goal else data["goal"])
    net, cfg = model.load_model(str(MODEL))
    # Match collector/fm_collect.py for model 10, starting from rest.
    assert cfg["lidar_encoding"] == "inverse"
    hit = np.isfinite(r)
    bins = cfg["lidar_bins"]
    start = np.arange(bins) * len(r) // bins
    minima = np.minimum.reduceat(np.where(hit, r, 12.).astype(np.float32), start)
    share = np.add.reduceat(hit.astype(np.float32), start) / np.diff(np.r_[start, len(r)])
    lidar = np.r_[np.clip(.15 / np.maximum(minima, .001), 0, 1), share].astype(np.float32)
    cond = np.r_[goal / cfg["goal_scale"], 0., 0.].astype(np.float32)
    paths = model.ziehen(net, cfg, lidar, cond, k=args.k, seed=args.seed)
    packet = dict(goal=goal, ranges_grid=r, v=0.)
    best = fm.waehle(paths, packet)
    if args.experimental:
        reference = fm.waehle.rows
        print("Standardauswahl:", auswahl(best))
        best = fm.waehle(paths, packet, limits=fm.EXPERIMENTAL)
    print("Pfadauswahl:", auswahl(best), "|", fm.waehle.info)
    rows = 3 if args.diagnose else 2
    fig = plt.figure(figsize=(13, 8 if args.diagnose else 6), layout="constrained")
    grid = fig.add_gridspec(rows, 2)
    ax = fig.add_subplot(grid[:, 0])
    angle = np.flatnonzero(hit) * 2*np.pi / len(r)
    ax.scatter(fm.LASER_X + r[hit]*np.cos(angle), r[hit]*np.sin(angle),
               s=6, color="#344054", label="LiDAR")
    ax.add_patch(plt.Rectangle(-fm.BODY, *2*fm.BODY, color="gray", alpha=.18))
    ax.plot(*fm.waehle.outline.T, "--", color="#455465", label="Sicherheitskontur")
    ax.scatter(*goal, marker="*", color="black", s=150, label="Ziel", zorder=6)
    for i, (path, row) in enumerate(zip(paths, fm.waehle.rows)):
        status = "Ausgewählt" if i == best else fm.STATUS_DE[row["status"]]
        if "obstacle" in row:
            ox, oy = row["obstacle"]
            ax.scatter(ox, oy, marker="x", color="#cc2626", label="Kollisionsecho", zorder=7)
            status += f" bei ({ox:.3f} | {oy:.3f}) m".replace(".", ",")
        cost = f" | Kosten: {row['score']:.4f}".replace(".", ",") if "score" in row else ""
        print(f"Pfad {i:2d} | {status}{cost}")
        chosen = i == best
        ok = row["status"] == "OK"
        label = f"Gewählter Pfad {i}" if chosen else "Zulässig" if ok else "Abgelehnt"
        color = "#00845c" if chosen else "#3273dc" if ok else "#cc4949"
        ax.plot(*np.vstack(([0, 0], path)).T, color=color, lw=3 if chosen else 1,
                zorder=5 if chosen else 2, label=label)
    handles, labels = ax.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    ax.legend(unique.values(), unique.keys(), loc="upper left")
    limits = np.vstack(([0, 0], goal, paths.reshape(-1, 2)))
    ax.set(xlim=(limits[:, 0].min()-.6, limits[:, 0].max()+.6),
           ylim=(limits[:, 1].min()-.8, limits[:, 1].max()+.8),
           xlabel="x (m)", ylabel="y (m)", aspect="equal", title="LiDAR-Scan 380")
    from textwrap import fill
    fig.suptitle(fill(fm.waehle.info, width=85))
    if best is not None:
        plan = fm.waehle.profile
        active = fm.EXPERIMENTAL if args.experimental else fm.CONTROLLER
        speed = fig.add_subplot(grid[0, 1])
        yaw = fig.add_subplot(grid[1, 1], sharex=speed)
        panels = [speed, yaw]
        speed.set(title=f"Längsgeschwindigkeit · Pfad {best}", ylabel="v (m/s)")
        yaw.set(title="Winkelgeschwindigkeit um die z-Achse", ylabel="ω (rad/s)")
        yaw.axhline(0, color="0.6", lw=.8)
        if args.diagnose:
            accel = fig.add_subplot(grid[2, 1], sharex=speed)
            panels.append(accel)
            accel.set(title="Mittlere Gierbeschleunigung je Abschnitt", ylabel="α (rad/s²)")

        def bounds(panel, value):
            for sign in (-1, 1):
                panel.axhline(sign*value, color="#bb4242", ls="--", lw=1.2)
            panel.text(.99, .98, f"Grenze ±{value:g}".replace(".", ","),
                       transform=panel.transAxes, ha="right", va="top", color="#993232",
                       bbox=dict(facecolor="white", edgecolor="none", alpha=.85, pad=1))

        bounds(yaw, active.wmax)
        if args.diagnose and np.isfinite(active.yaw_accel):
            bounds(accel, active.yaw_accel)

        def draw(p, label, color):
            print(f"{label}: Fahrzeit {p['t'][-1]:.3f} s | Höchstgeschwindigkeit {p['v'].max():.3f} m/s".replace(".", ","))
            speed.plot(p["t"], p["v"], color=color, lw=2, label=label)
            yaw.plot(p["t"], p["omega"], color=color, lw=2)
            if args.diagnose:
                accel.stairs(p["alpha"], p["t"], color=color, lw=1.6, baseline=None)
                peak = np.abs(p["alpha"]).max()
                print(f"{label}: Maximale Gierbeschleunigung (Betrag) {peak:.4f} rad/s²".replace(".", ","))

        if args.experimental and reference[best]["status"] == "OK":
            draw(reference[best]["profile"], "Standard", "#3273dc")
        draw(plan, "Experimentell" if args.experimental else "Standard", "#00845c")
        speed.legend()
        for panel in panels:
            panel.grid(alpha=.22)
            panel.margins(x=.01, y=.13)
            panel.tick_params(labelbottom=panel is panels[-1])
        panels[-1].set_xlabel("Zeit (s)")
    else:
        empty = fig.add_subplot(grid[:, 1])
        empty.set_axis_off()
        empty.text(.5, .5, "Kein zulässiger Pfad", ha="center")
    for axis in fig.axes:
        for ticks in (axis.xaxis, axis.yaxis):
            ticks.set_major_formatter(lambda value, _: f"{value:g}".replace(".", ","))
    if args.save:
        fig.savefig(args.save, dpi=150)
    else:
        plt.show()


if __name__ == "__main__":
    main()
