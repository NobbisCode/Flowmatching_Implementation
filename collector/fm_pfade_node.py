#!/usr/bin/env python3
"""Demo-Kette: Collector-Paket -> Flow-Matching-Netz -> Pfade in RViz. Steuert den Roboter NICHT (kein /cmd_vel).

Zu jedem neuen Scan:
  1. Paket vom Collector (collector/fm_collect.py): lidar [720], cond [4], Ziel von /fm_goal schon im
     Fahrzeugframe base_link
  2. K Pfade ziehen (Standard: FMModell/08_mix_v2_512x4, trainiert; zum Vergleich --model FMModell/dummy_untrained)
  3. Pfade als Linien auf /fm_paths senden (visualization_msgs/MarkerArray, Frame base_link, Zeitstempel des Scans)
     Dazu gelbe Punkte (Namespace fm_lidar_netz): der Lidar, wie ihn das Netz sieht, also ein Punkt pro Sektor.
     Die gelben Punkte kommen auch ohne Ziel, dann ohne Pfade.

    ./fm_paths.sh [--k 1] [--seed 0] [--model FMModell/<ordner>] [--goal X Y]   # kurz, aus dem Repo-Ordner

    # ausgeschrieben (das macht fm_paths.sh):
    source /opt/ros/lyrical/setup.bash
    ~/fm_ws/venv/bin/python collector/fm_pfade_node.py [--k 1] [--seed 0] [--model FMModell/<ordner>] [--goal X Y]

Ohne gültiges Ziel zieht der Node keine Pfade und nimmt die alten aus RViz: kein /fm_goal, Ziel zurückgenommen
(Fenster FM-Ziel geschlossen) oder länger als 1 s kein Herzschlag vom Fenster (siehe fm_collect.py).
"""

import argparse
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from fm_collect import DEFAULT_MODEL, MIN_RANGE, VEHICLE_FRAME, Collector, lidar_features, scan_to_grid
from fm_netz_test import load_model_module


LIDAR_Z = 0.12      # m, Höhe der gelben Punkte in RViz: über dem roten /scan (Lidar sitzt auf 0,08 m)
LIDAR_X = 0.074     # m, Lidar vor der Fahrzeugmitte (TF base_link -> laser_frame, wie im Training)


def netz_punkte(lidar, bins):
    """Netz-Eingang lidar [2 * bins] (Kodierung "inverse") zurück in Punkte [n, 2] in m, Fahrzeugframe.
    Das Netz kennt pro Sektor nur den kleinsten Abstand, nicht den genauen Strahl: Punkt in der Sektormitte.
    Sektoren ganz ohne Echo fehlen. Näher als MIN_RANGE (0,15 m) sieht für das Netz aus wie MIN_RANGE."""
    f, echo = lidar[:bins], lidar[bins:]
    k = np.flatnonzero(echo > 0)
    r = MIN_RANGE / f[k]
    a = (k + 0.5) * 2.0 * np.pi / bins
    return np.stack([LIDAR_X + r * np.cos(a), r * np.sin(a)], axis=-1)


class PfadeNode(Collector):
    def __init__(self, mod, model, cfg, model_dir, k, fixed_goal=None, seed=0):
        super().__init__("fm_pfade", fixed_goal)
        self.mod, self.model, self.cfg, self.model_dir, self.k = mod, model, cfg, model_dir, k
        self.seed = seed                # >= 0: immer dasselbe Startrauschen; < 0: bei jedem Scan neues
        self.pub = self.create_publisher(MarkerArray, "/fm_paths", 10)
        self.n_done, self.t_net, self.t_last_log = 0, [], time.time()

    def step(self):
        """Zum neuesten Scan Pfade ziehen und senden."""
        pkg, reason = self.package_for_scan(self.cfg, self.model_dir)
        if pkg is None:
            # Sicherheit: DELETEALL nimmt alte Pfade sofort aus RViz, nicht erst nach 1 s
            self.pub.publish(MarkerArray(markers=[self.clear_marker()] + self.lidar_markers(self.scan_lidar())))
            self.get_logger().info(f"Kein Paket, keine Pfade: {reason}", throttle_duration_sec=5.0)
            return
        t0 = time.perf_counter()
        seed = self.seed if self.seed >= 0 else self.n_done
        wege = self.mod.ziehen(self.model, self.cfg, pkg["lidar"], pkg["cond"], k=self.k, seed=seed)
        self.t_net.append(time.perf_counter() - t0)
        goal = pkg["goal"]
        self.publish(wege, goal, pkg["lidar"])
        self.n_done += 1
        if time.time() - self.t_last_log >= 5.0:
            self.get_logger().info(
                f"{self.n_done} Pakete, Netz Ø {np.mean(self.t_net) * 1000:.1f} ms für {self.k} Pfade, "
                f"Ziel im Fahrzeugframe ({goal[0]:+.2f}, {goal[1]:+.2f}) m")
            self.t_net, self.t_last_log = [], time.time()

    @staticmethod
    def clear_marker():
        m = Marker()
        m.action = Marker.DELETEALL
        return m

    def scan_lidar(self):
        """Netz-Eingang lidar zum neuesten Scan, auch ohne Ziel (gleiche Aufbereitung wie im Paket)."""
        s = self.scan
        grid = scan_to_grid(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
        return lidar_features(grid, int(self.cfg["lidar_bins"]), self.cfg["lidar_encoding"])

    def lidar_markers(self, lidar):
        """Gelbe Punkte: Lidar, wie ihn das Netz sieht. Leere Liste bei anderer Kodierung als "inverse"."""
        if self.cfg["lidar_encoding"] != "inverse":
            return []
        q = Marker()
        q.header.frame_id = VEHICLE_FRAME
        q.header.stamp = self.scan.header.stamp
        q.ns, q.id, q.type, q.action = "fm_lidar_netz", 0, Marker.POINTS, Marker.ADD
        q.pose.orientation.w = 1.0
        q.scale.x = q.scale.y = 0.05
        q.color.r, q.color.g, q.color.b, q.color.a = 1.0, 0.85, 0.0, 1.0
        q.lifetime = Duration(sec=1)
        q.points = [Point(x=float(x), y=float(y), z=LIDAR_Z) for x, y in netz_punkte(lidar, self.cfg["lidar_bins"])]
        return [q]

    def publish(self, wege, goal, lidar):
        arr = MarkerArray(markers=[self.clear_marker()])
        life = Duration(sec=1)          # alte Pfade verschwinden, wenn der Node stoppt
        for i, w in enumerate(wege):
            m = Marker()
            m.header.frame_id = VEHICLE_FRAME
            m.header.stamp = self.scan.header.stamp
            m.ns, m.id, m.type, m.action = "fm_paths", i, Marker.LINE_STRIP, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.02
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.6, 1.0, 0.8
            m.lifetime = life
            m.points = [Point(x=0.0, y=0.0, z=0.05)] + [Point(x=float(x), y=float(y), z=0.05) for x, y in w]
            arr.markers.append(m)
        g = Marker()                    # Ziel, wie das Netz es sieht (Fahrzeugframe)
        g.header.frame_id = VEHICLE_FRAME
        g.header.stamp = self.scan.header.stamp
        g.ns, g.id, g.type, g.action = "fm_goal_base", 0, Marker.CYLINDER, Marker.ADD
        g.pose.position.x, g.pose.position.y, g.pose.position.z = float(goal[0]), float(goal[1]), 0.02
        g.pose.orientation.w = 1.0
        g.scale.x = g.scale.y = 0.3
        g.scale.z = 0.02
        g.color.r, g.color.g, g.color.b, g.color.a = 0.2, 0.6, 1.0, 0.4
        g.lifetime = life
        arr.markers.append(g)
        arr.markers += self.lidar_markers(lidar)
        self.pub.publish(arr)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL, help="Modellordner (Standard: 08_mix_v2_512x4)")
    p.add_argument("--k", type=int, default=1, help="Pfade pro Scan (Standard 1: Qualität eines einzelnen Pfads prüfen)")
    p.add_argument("--goal", type=float, nargs=2, default=None, metavar=("X", "Y"),
                   help="festes Ziel in m im Fahrzeugframe. Ohne: Ziel von /fm_goal")
    p.add_argument("--seed", type=int, default=0,
                   help="Startrauschen: fester Wert (Standard 0) = gleiches Rauschen bei jedem Scan, der Pfad ändert "
                        "sich nur mit Scan und Ziel. -1 = bei jedem Scan neues Rauschen (Pfad springt, zeigt die Streuung)")
    args = p.parse_args()

    mod = load_model_module(args.model)
    model, cfg = mod.load_model(args.model)
    rclpy.init()
    node = PfadeNode(mod, model, cfg, args.model, args.k, args.goal, args.seed)
    seed_txt = f"Seed {args.seed} (fest)" if args.seed >= 0 else "Seed neu je Scan"
    node.get_logger().info(f"Modell {args.model}, K = {args.k}, {seed_txt}. Sendet Pfade auf /fm_paths, kein /cmd_vel.")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.scan_new:
                node.step()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
