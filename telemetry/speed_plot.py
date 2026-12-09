#!/usr/bin/env python3
"""Geschwindigkeitsplot für die Telemetrie (läuft auf dem PC).

Abonniert /odom und zeigt in einem Fenster zwei Diagramme:
  oben:  die letzten 10 s (Live-Ausschnitt, scrollt mit)
  unten: der gesamte Verlauf seit Start (bzw. seit dem letzten Reset)
Jeweils Geschwindigkeit v [m/s] und Drehrate w [rad/s].

    python3 telemetry/speed_plot.py               # Standard: 10-s-Fenster
    python3 telemetry/speed_plot.py --window 20   # anderes Live-Fenster

Tasten im Fenster:
    r   Reset: Gesamtverlauf leeren, neuer Start (z. B. vor einer neuen Fahrt)
    s   Gesamtverlauf als CSV und PNG in logs/ speichern
"""
import argparse
import csv
import os
import signal
import threading
import time

import matplotlib

matplotlib.use("TkAgg")  # X11 über WSLg, robuster als Qt/Wayland
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402

MAX_DRAW_POINTS = 4000  # Gesamtverlauf wird zum Zeichnen ausgedünnt
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class OdomRecorder(Node):
    """Sammelt (t, v, w) aus /odom. t = Sekunden seit dem ersten Wert."""

    def __init__(self):
        super().__init__("speed_plot")
        self.lock = threading.Lock()
        self.reset()
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)

    def reset(self):
        with getattr(self, "lock", threading.Lock()):
            self.t0 = None
            self.t, self.v, self.w = [], [], []

    def on_odom(self, msg):
        now = time.monotonic()
        with self.lock:
            if self.t0 is None:
                self.t0 = now
            self.t.append(now - self.t0)
            self.v.append(msg.twist.twist.linear.x)
            self.w.append(msg.twist.twist.angular.z)

    def snapshot(self):
        with self.lock:
            return np.array(self.t), np.array(self.v), np.array(self.w)


def thin(t, *ys, n=MAX_DRAW_POINTS):
    if len(t) <= n:
        return (t, *ys)
    idx = np.linspace(0, len(t) - 1, n).astype(int)
    return (t[idx], *(y[idx] for y in ys))


def save(rec):
    t, v, w = rec.snapshot()
    if len(t) == 0:
        print("Nichts zu speichern.")
        return
    os.makedirs(os.path.join(REPO, "logs"), exist_ok=True)
    stem = os.path.join(REPO, "logs", time.strftime("speed_%Y%m%d_%H%M%S"))
    with open(stem + ".csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t", "v", "w"])
        wr.writerows(zip(np.round(t, 3), np.round(v, 4), np.round(w, 4)))
    plt.savefig(stem + ".png", dpi=120)
    print(f"Gespeichert: {stem}.csv / .png")


def main():
    # Standard-Tastenkürzel von matplotlib (s = Speichern-Dialog, r = Home) abschalten
    for key in ("keymap.save", "keymap.home"):
        plt.rcParams[key] = [k for k in plt.rcParams[key] if k not in ("s", "r")]
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--window", type=float, default=10.0, help="Live-Fenster in s")
    args = ap.parse_args()

    # ROS soll keine Signale abfangen: Strg+C / kill schließen einfach das Fenster.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    rec = OdomRecorder()

    def spin():
        try:
            rclpy.spin(rec)
        except ExternalShutdownException:
            pass

    threading.Thread(target=spin, daemon=True).start()

    fig, (ax_live, ax_all) = plt.subplots(2, 1, figsize=(9, 7))
    fig.canvas.manager.set_window_title("Scout Mini – Geschwindigkeit")
    lines = {}
    for ax in (ax_live, ax_all):
        lines[ax] = (
            ax.plot([], [], label="v [m/s]", color="tab:blue")[0],
            ax.plot([], [], label="ω [rad/s]", color="tab:orange")[0],
        )
        ax.axhline(0, color="gray", lw=0.6)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left")
        ax.set_xlabel("Zeit seit Start [s]")
    ax_live.set_title(f"Letzte {args.window:g} s")  # Platzhalter, damit das Layout Platz lässt
    ax_all.set_title("Gesamt")
    fig.text(0.99, 0.01, "Tasten: r = Reset, s = Speichern (logs/)", ha="right", fontsize=8, color="gray")
    fig.tight_layout(rect=(0, 0.03, 1, 1), h_pad=2.0)

    def autoscale_y(ax, *ys):
        vals = np.concatenate([y for y in ys if len(y)]) if any(len(y) for y in ys) else np.array([0.0])
        lo, hi = float(vals.min()), float(vals.max())
        pad = max(0.1, 0.1 * (hi - lo))
        ax.set_ylim(min(lo, 0) - pad, max(hi, 0) + pad)

    def update(_):
        t, v, w = rec.snapshot()
        if len(t) == 0:
            ax_live.set_title("Warte auf /odom ...")
            return
        # oben: letzte N Sekunden
        end = t[-1]
        m = t >= end - args.window
        lines[ax_live][0].set_data(t[m], v[m])
        lines[ax_live][1].set_data(t[m], w[m])
        ax_live.set_xlim(max(0.0, end - args.window), max(args.window, end))
        autoscale_y(ax_live, v[m], w[m])
        ax_live.set_title(f"Letzte {args.window:g} s   |   v = {v[-1]:+.2f} m/s,  ω = {w[-1]:+.2f} rad/s")
        # unten: alles seit Start
        tt, vv, ww = thin(t, v, w)
        lines[ax_all][0].set_data(tt, vv)
        lines[ax_all][1].set_data(tt, ww)
        ax_all.set_xlim(0, max(end, 1.0))
        autoscale_y(ax_all, v, w)
        ax_all.set_title(f"Gesamt: {end:.0f} s   |   v max = {np.abs(v).max():.2f} m/s,  "
                         f"ω max = {np.abs(w).max():.2f} rad/s")

    def on_key(ev):
        if ev.key == "r":
            rec.reset()
            print("Reset: neuer Start.")
        elif ev.key == "s":
            save(rec)

    fig.canvas.mpl_connect("key_press_event", on_key)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: plt.close("all"))
    # Tk prüft Python-Signale nur, wenn Python-Code läuft: kurzer Timer hält das wach
    keepalive = fig.canvas.new_timer(interval=200)
    keepalive.add_callback(lambda: None)
    keepalive.start()
    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    try:
        plt.show()
    finally:
        rec.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
