#!/usr/bin/env python3
"""Sammelt die aktuellen Daten für das Flow-Matching-Netz und packt sie in ein Paket.

Abonniert /scan und /odom, nimmt das Ziel von der Kommandozeile, bereitet alles so auf
wie im Training und speichert das Paket als .npz. Das Netz selbst wird hier noch nicht
aufgerufen.

    python3 collector/fm_collect.py --goal 1.5 0.3
    python3 collector/fm_collect.py --goal 2.0 0.0 --out logs/paket.npz
    python3 collector/fm_collect.py --goal 2.0 0.0 --watch   # Dauer-Modus, speichert nichts

Das Ziel ist im Fahrzeugframe: x nach vorne, y nach links, in Metern.

Inhalt des Pakets (.npz)
  Eingang fürs Netz
    lidar        [720]   pro Sektor (360): min(0,15 m / r_min, 1), danach Anteil Strahlen mit Echo
    cond         [4]     Ziel x / 4 m, Ziel y / 4 m, v / 0,8 m/s, omega / 1,5 rad/s
  Rohdaten zum Nachvollziehen
    ranges_raw   [n]     /scan, wie empfangen
    ranges_grid  [1450]  auf das Trainingsraster gebracht (Strahl i bei i * 360° / 1450,
                         0 = vorne, gegen den Uhrzeigersinn, inf = kein Echo, Strahl 0 und 1449 = inf)
    angle_min, angle_increment, scan_stamp
    goal         [2]     m, Fahrzeugframe
    v, w                 aus /odom (die Nachricht, die zeitlich am nächsten am Scan liegt)
    odom_pose    [3]     x, y, yaw im Frame odom, odom_dt = Zeitabstand zum Scan
    model_dir            Modell, dessen Normierung benutzt wurde

Die Aufbereitung des Scans entspricht lidar_features() im Trainings-Repo
(PoserClaus/flow-matching-path-planner, src/Training_Set_Generation/Flow_Matching/Data.py).
"""

import argparse
import json
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MODEL = os.path.join(REPO, "FMModell", "08_mix_v2_512x4")

# Werte aus FMModell/README.md (nicht in config.json enthalten)
N_BEAMS = 1450          # RPLIDAR A2M12 im Training
MAX_RANGE = 12.0        # m, "kein Echo" zählt als so weit
MIN_RANGE = 0.15        # m, für die inverse Kodierung
V_NORM = 0.8            # m/s
W_NORM = 1.5            # rad/s


# ── Aufbereitung (ohne ROS) ──────────────────────────────────────────────────

def scan_to_grid(ranges, angle_min, angle_increment, range_min, range_max):
    """Beliebigen LaserScan auf das Trainingsraster bringen: 1450 Strahlen, Strahl i bei i * 2pi / 1450."""
    r = np.asarray(ranges, dtype=float).copy()
    invalid = ~np.isfinite(r) | (r < max(range_min, 1e-3)) | (r > min(range_max, MAX_RANGE))
    r[invalid] = np.inf
    step = 2.0 * math.pi / N_BEAMS
    if len(r) != N_BEAMS or abs(angle_increment - step) > 1e-6 or abs(angle_min) > 1e-6:
        # anderes Raster: jeden Strahl dem nächsten Rasterstrahl zuordnen, nächstes Echo gewinnt
        ang = (angle_min + np.arange(len(r)) * angle_increment) % (2.0 * math.pi)
        idx = np.rint(ang / step).astype(int) % N_BEAMS
        grid = np.full(N_BEAMS, np.inf)
        np.minimum.at(grid, idx, r)
        r = grid
    r[0] = r[-1] = np.inf          # im Training immer ohne Echo (FMModell/README.md)
    return r


def lidar_features(ranges_grid, bins, encoding):
    """[1450] -> [2 * bins], wie Flow_Matching/Data.lidar_features."""
    n = len(ranges_grid)
    hit = np.isfinite(ranges_grid)
    r = np.where(hit, ranges_grid, MAX_RANGE).astype(np.float32)
    starts = (np.arange(bins) * n) // bins
    r_min = np.minimum.reduceat(r, starts)
    counts = np.diff(np.append(starts, n))
    hit_share = np.add.reduceat(hit.astype(np.float32), starts) / counts
    if encoding == "inverse":
        f = np.clip(MIN_RANGE / np.maximum(r_min, 1e-3), 0.0, 1.0)
    elif encoding == "linear":
        f = np.clip(r_min / MAX_RANGE, 0.0, 1.0)
    else:
        raise ValueError(f"lidar_encoding unbekannt: {encoding}")
    return np.concatenate([f, hit_share]).astype(np.float32)


def build_package(scan: LaserScan, odom: Odometry, odom_dt, goal, model_cfg, model_dir):
    ranges_grid = scan_to_grid(scan.ranges, scan.angle_min, scan.angle_increment,
                               scan.range_min, scan.range_max)
    lidar = lidar_features(ranges_grid, int(model_cfg["lidar_bins"]), model_cfg["lidar_encoding"])
    v, w = odom.twist.twist.linear.x, odom.twist.twist.angular.z
    cond = []
    if model_cfg["use_goal"]:
        cond += [goal[0] / model_cfg["goal_scale"], goal[1] / model_cfg["goal_scale"]]
    if model_cfg["use_speed"]:
        cond += [v / V_NORM, w / W_NORM]
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return {
        "lidar": lidar,
        "cond": np.asarray(cond, dtype=np.float32),
        "ranges_raw": np.asarray(scan.ranges, dtype=np.float32),
        "ranges_grid": ranges_grid.astype(np.float32),
        "angle_min": scan.angle_min,
        "angle_increment": scan.angle_increment,
        "scan_stamp": scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9,
        "goal": np.asarray(goal, dtype=np.float32),
        "v": v, "w": w,
        "odom_pose": np.array([p.x, p.y, yaw]),
        "odom_dt": odom_dt,
        "model_dir": model_dir,
    }


def summary(pkg, model_cfg):
    g = pkg["ranges_grid"]
    hit = np.isfinite(g)
    i = int(np.argmin(np.where(hit, g, np.inf)))
    ang = math.degrees(i * 2 * math.pi / N_BEAMS)
    bins = int(model_cfg["lidar_bins"])
    lines = [
        f"Scan:       {len(pkg['ranges_raw'])} Strahlen empfangen, {hit.sum()} mit Echo ({hit.mean():.0%}), "
        f"nächstes Hindernis {g[i]:.2f} m bei {ang:.0f}° (0° = vorne, gegen den Uhrzeigersinn)",
        f"Odometrie:  v = {pkg['v']:+.3f} m/s, ω = {pkg['w']:+.3f} rad/s "
        f"(Zeitabstand zum Scan {pkg['odom_dt'] * 1000:.0f} ms)",
        f"Ziel:       ({pkg['goal'][0]:+.2f}, {pkg['goal'][1]:+.2f}) m im Fahrzeugframe, "
        f"Abstand {np.hypot(*pkg['goal']):.2f} m",
        f"Netz-Eingang lidar [{len(pkg['lidar'])}]: Abstandswerte {pkg['lidar'][:bins].min():.2f} … "
        f"{pkg['lidar'][:bins].max():.2f}, Echo-Anteile {pkg['lidar'][bins:].min():.2f} … {pkg['lidar'][bins:].max():.2f}",
        f"Netz-Eingang cond  [{len(pkg['cond'])}]: " + ", ".join(f"{c:+.3f}" for c in pkg["cond"]),
    ]
    return "\n".join(lines)


# ── ROS ──────────────────────────────────────────────────────────────────────

class Collector(Node):
    def __init__(self):
        super().__init__("fm_collect")
        self.scan = None
        self.scan_new = False    # Scan noch nicht verpackt (Dauer-Modus)
        self.n_scan = 0          # empfangene Nachrichten (Dauer-Modus zählt pro Sekunde)
        self.n_odom = 0
        self.odoms = []          # (stamp, msg), die letzten ~2 s
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        # best effort: passt zu jedem Publisher (auch "reliable") und ist über WLAN robuster
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)

    def on_scan(self, msg):
        self.scan = msg
        self.scan_new = True
        self.n_scan += 1

    def on_odom(self, msg):
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.odoms.append((st, msg))
        self.odoms = self.odoms[-100:]
        self.n_odom += 1

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_at(self, stamp):
        if not self.odoms:
            return None, None
        st, msg = min(self.odoms, key=lambda o: abs(o[0] - stamp))
        return msg, abs(st - stamp)


def _ms(values):
    """'Ø x ms, max y ms' für eine Liste Sekunden, '–' wenn leer."""
    if not values:
        return "–"
    return f"Ø {np.mean(values) * 1000:4.0f} ms, max {np.max(values) * 1000:4.0f} ms"


def watch(node, goal, model_cfg, model_dir):
    """Dauer-Modus: zu jedem neuen Scan ein Paket bauen (nicht speichern), jede Sekunde Kennzahlen ausgeben."""
    print("Dauer-Modus: baut zu jedem neuen Scan ein Paket, speichert nichts. Beenden mit Ctrl+C.\n"
          "  Pakete/s     gebaute Pakete (verworfen = kein /odom innerhalb 100 ms um den Scan)\n"
          "  /scan /odom  empfangene Nachrichten pro Sekunde\n"
          "  Scan↔Odom    Zeitabstand der Stempel von Scan und zugeordneter Odometrie\n"
          "  Scan-Alter   wie alt der Scan (Stempel) beim Packen ist\n")
    t0 = t_win = time.time()
    win = {"pkg": 0, "drop": 0, "dt": [], "age": []}
    total = {"pkg": 0, "drop": 0, "dt": [], "age": [], "scan": 0, "odom": 0}
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.scan_new:
                node.scan_new = False
                st = node.scan.header.stamp.sec + node.scan.header.stamp.nanosec * 1e-9
                odom, dt = node.odom_at(st)
                if dt is None or dt >= 0.1:
                    win["drop"] += 1
                else:
                    build_package(node.scan, odom, dt, goal, model_cfg, model_dir)
                    win["pkg"] += 1
                    win["dt"].append(dt)
                    win["age"].append(node.now() - st)
            now = time.time()
            if now - t_win >= 1.0:
                span = now - t_win
                print(f"{now - t0:5.0f} s | Pakete {win['pkg'] / span:4.1f}/s (verworfen {win['drop']}) | "
                      f"/scan {node.n_scan / span:4.1f}/s  /odom {node.n_odom / span:5.1f}/s | "
                      f"Scan↔Odom {_ms(win['dt'])} | Scan-Alter {_ms(win['age'])}", flush=True)
                for k in ("pkg", "drop", "dt", "age"):
                    total[k] += win[k]
                total["scan"] += node.n_scan
                total["odom"] += node.n_odom
                win = {"pkg": 0, "drop": 0, "dt": [], "age": []}
                node.n_scan = node.n_odom = 0
                t_win = now
    except KeyboardInterrupt:
        pass
    span = t_win - t0
    if span > 0:
        print(f"\nGesamt über {span:.0f} s: Pakete {total['pkg'] / span:.1f}/s (verworfen {total['drop']}), "
              f"/scan {total['scan'] / span:.1f}/s, /odom {total['odom'] / span:.1f}/s\n"
              f"  Scan↔Odom   {_ms(total['dt'])}\n"
              f"  Scan-Alter  {_ms(total['age'])}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--goal", type=float, nargs=2, required=True, metavar=("X", "Y"),
                   help="Ziel in m im Fahrzeugframe (x vorne, y links)")
    p.add_argument("--model", default=DEFAULT_MODEL, help="Modellordner (für die Normierung)")
    p.add_argument("--out", default=None, help="Zieldatei .npz (Standard: logs/fm_paket_<Zeit>.npz)")
    p.add_argument("--timeout", type=float, default=10.0, help="s, so lange auf /scan und /odom warten")
    p.add_argument("--watch", action="store_true",
                   help="Dauer-Modus: laufend Pakete bauen, Rate und Verzögerungen ausgeben, nichts speichern")
    args = p.parse_args()

    with open(os.path.join(args.model, "config.json"), encoding="utf-8") as f:
        model_cfg = json.load(f)
    if np.hypot(*args.goal) > model_cfg["goal_scale"]:
        print(f"Hinweis: Ziel ist weiter als {model_cfg['goal_scale']} m entfernt; "
              f"so weite Ziele hat das Netz im Training kaum gesehen.")

    rclpy.init()
    node = Collector()
    if args.watch:
        try:
            watch(node, args.goal, model_cfg, args.model)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return
    t_end = time.time() + args.timeout
    pkg = None
    try:
        # erst nach dem Start empfangene Daten verwenden, damit das Paket "aktuell" ist
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.scan is not None and node.odoms:
                st = node.scan.header.stamp.sec + node.scan.header.stamp.nanosec * 1e-9
                odom, dt = node.odom_at(st)
                if dt is not None and dt < 0.1:
                    pkg = build_package(node.scan, odom, dt, args.goal, model_cfg, args.model)
                    break
    except KeyboardInterrupt:
        pass
    finally:
        missing = [t for t, ok in (("/scan", node.scan is not None), ("/odom", bool(node.odoms))) if not ok]
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if pkg is None:
        raise SystemExit("Kein Paket: " + (f"keine Daten auf {', '.join(missing)}" if missing
                                            else "/odom passt zeitlich nicht zum Scan (> 100 ms)")
                         + f" innerhalb von {args.timeout:.0f} s.")

    out = args.out or os.path.join(REPO, "logs", time.strftime("fm_paket_%Y%m%d_%H%M%S.npz"))
    np.savez(out, **pkg)
    print(summary(pkg, model_cfg))
    print(f"Gespeichert: {out}")


if __name__ == "__main__":
    main()
