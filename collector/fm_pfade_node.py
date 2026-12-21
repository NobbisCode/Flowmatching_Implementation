#!/usr/bin/env python3
"""Demo-Kette: Collector-Paket -> Flow-Matching-Netz -> Pfade in RViz. Steuert den Roboter NICHT (kein /cmd_vel).

Zu jedem neuen Scan:
  1. Paket vom Collector (collector/fm_collect.py): lidar [720], cond [4], Ziel von /fm_goal schon im
     Fahrzeugframe base_link
  2. Nur wenn sich etwas geändert hat (Ziel, Bewegung, Tempo oder Lidar, siehe neu_noetig): K Pfade ziehen. Sonst bleiben
     die letzten Pfade stehen, fest am Boden (Frame odom). Mit --immer wird bei jedem Scan neu gezogen.
     Modell (Standard: FMModell/10_mix_v3b_512x4, trainiert; zum Vergleich --model FMModell/dummy_untrained)
  3. Zu neuen Pfaden wählt die Auswahl (FM_Auswahl_V5/<name>.py, Standard pfadauswahl) einen aus, siehe FM_Auswahl_V5/README.md
  4. Pfade als Linien auf /fm_paths senden (visualization_msgs/MarkerArray, Zeitstempel des Scans):
     der gewählte dick und deckend (Namespace fm_auswahl), die anderen dünn und blass (fm_paths)
     Würde der gewählte Pfad später kollidieren: roter Punkt an der Stelle, darüber die Tempogrenze (fm_kollision)
     Dazu gelbe Punkte (Namespace fm_lidar_netz): der Lidar, wie ihn das Netz sieht, also ein Punkt pro Sektor.
     Die gelben Punkte kommen auch ohne Ziel, dann ohne Pfade.
  5. Den gewählten Pfad bei jedem Scan als nav_msgs/Path auf /fm_path (Frame odom) für den Regler
     (FM_Controller/pure_pursuit.py); ohne gewählten Pfad oder ohne Ziel einen leeren Pfad (Regler hält an)
  6. Knopf „Karte neu“ in RViz (/fm_map_reset_request): 0,5 s später /slam_toolbox/reset
  7. Ziel näher als ZIEL_ERREICHT (0,20 m): keine Pfade, leerer Pfad auf /fm_path, std_msgs/Empty auf /fm_goal_reached
     (das Dashboard schaltet den Regler dann aus)

    ./fm_paths.sh [--k 1] [--seed 0] [--model FMModell/<ordner>] [--goal X Y]   # kurz, aus dem Repo-Ordner

    # ausgeschrieben (das macht fm_paths.sh):
    source /opt/ros/lyrical/setup.bash
    ~/fm_ws/venv/bin/python collector/fm_pfade_node.py [--k 1] [--seed 0] [--model FMModell/<ordner>] [--goal X Y]

Ohne gültiges Ziel zieht der Node keine Pfade und nimmt die alten aus RViz: kein /fm_goal, Ziel zurückgenommen
(Fenster FM-Ziel geschlossen) oder länger als 1 s kein Herzschlag vom Fenster (siehe fm_collect.py).
"""

import argparse
import importlib.util
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as PathMsg
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Empty

try:                    # auf dem Roboter da; ohne slam_toolbox geht nur „Karte neu“ nicht
    from slam_toolbox.srv import Reset as SlamReset
except ImportError:
    SlamReset = None

from fm_collect import DEFAULT_MODEL, MIN_RANGE, VEHICLE_FRAME, Collector, lidar_features, scan_to_grid
from fm_netz_test import load_model_module


ODOM_FRAME = "odom"
AUSWAHL_ORDNER = Path(__file__).resolve().parent.parent / "FM_Auswahl_V5"
STANDARD_AUSWAHL = "pfadauswahl"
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


# Wann neue Pfade nötig sind, verglichen mit dem Zeitpunkt der letzten Berechnung
ZIEL_ERREICHT = 0.20        # m: Ziel so nah an der Fahrzeugmitte = erreicht, leerer Pfad, Regler aus
NEU_WEG = 0.03              # m gefahren
NEU_DREHUNG = np.radians(2.0)
NEU_ZIEL = 0.03             # m, Ziel im Fahrzeugframe verschoben (Klick, SLAM-Korrektur)
NEU_V, NEU_W = 0.05, 0.1    # m/s, rad/s: Tempo ist auch ein Netz-Eingang (wichtig beim Anhalten)
# Lidar: so viele Sektoren nebeneinander müssen sich in 2 Scans nacheinander geändert haben. Im Stand gemessen
# (17.12.2026): Rauschen ergibt höchstens 3, ein 10 cm breites Hindernis in 1,5 m Abstand 4.
LIDAR_SEKTOREN, LIDAR_SCANS = 4, 2
LIDAR_TOLERANZ = 0.15       # m
LIDAR_WEITE = 3.0           # m, weiter entfernte Änderungen zählen nicht (Pfade sind höchstens 2 m lang)


def lidar_aenderung(alt, neu, bins):
    """Längste Gruppe benachbarter Sektoren, in denen etwas dazugekommen oder verschwunden ist.
    Kanten flackern zwischen zwei Abständen, deshalb zählt auch, was in +-2 Nachbarsektoren vorkommt."""
    a, b = MIN_RANGE / np.maximum(alt[:bins], 1e-6), MIN_RANGE / np.maximum(neu[:bins], 1e-6)

    def fehlt(x, y):        # Abstand x kommt in y an dieser Stelle nicht vor
        n = np.stack([np.roll(y, k) for k in range(-2, 3)])
        return (x < LIDAR_WEITE) & ((x < n.min(0) - LIDAR_TOLERANZ) | (x > n.max(0) + LIDAR_TOLERANZ))

    g = fehlt(a, b) | fehlt(b, a)
    if g.all():
        return bins
    longest = count = 0
    for x in np.roll(g, -int(np.argmin(g))):    # bei einem unveränderten Sektor anfangen (Ring)
        count = count + 1 if x else 0
        longest = max(longest, count)
    return longest


def lade_auswahl(name):
    """Funktion waehle(wege, paket) aus FM_Auswahl_V5/<name>.py."""
    datei = AUSWAHL_ORDNER / f"{name}.py"
    if not datei.is_file():
        da = ", ".join(sorted(f.stem for f in AUSWAHL_ORDNER.glob("*.py") if not f.stem.startswith("test_")))
        raise SystemExit(f"Auswahl nicht gefunden: {datei} (vorhanden: {da})")
    spec = importlib.util.spec_from_file_location(f"auswahl_{name}", datei)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.waehle


class PfadeNode(Collector):
    def __init__(self, mod, model, cfg, model_dir, k, fixed_goal=None, seed=0, immer=False, waehle=None):
        super().__init__("fm_pfade", fixed_goal)
        self.mod, self.model, self.cfg, self.model_dir, self.k = mod, model, cfg, model_dir, k
        self.seed = seed                # >= 0: immer dasselbe Startrauschen; < 0: bei jedem Scan neues
        self.pub = self.create_publisher(MarkerArray, "/fm_paths", 10)
        self.pub_path = self.create_publisher(PathMsg, "/fm_path", 10)    # gewählter Pfad für den Regler
        # Knopf „Karte neu“ in RViz: nach 0,5 s (Dashboard hat dann STOP und Ziel gelöscht) slam_toolbox zurücksetzen
        self.create_subscription(Empty, "/fm_map_reset_request", self.on_map_reset, 5)
        self.pub_erreicht = self.create_publisher(Empty, "/fm_goal_reached", 5)   # Dashboard schaltet den Regler aus
        self.erreicht = False
        self.slam_reset = self.create_client(SlamReset, "/slam_toolbox/reset") if SlamReset else None
        self.reset_timer = None
        self.immer = immer
        self.waehle = waehle            # Auswahl: waehle(wege, paket) -> Nummer oder None
        self.gewaehlt = None            # Nummer des gewählten Pfads
        self.kollision = None           # (Punkt [2] im Frame odom, v_grenze) oder None
        self.n_done, self.t_net, self.t_last_log = 0, [], time.time()
        self.ref = None                 # Paket der letzten Berechnung, None = keine gültigen Pfade
        self.wege_odom = None           # letzte Pfade [K, 20, 2] und ihr Start [2] im Frame odom
        self.n_lidar = 0                # Scans in Folge mit geändertem Lidar
        self.n_scans, self.gruende = 0, {}      # fürs Log

    def step(self):
        """Zum neuesten Scan Pfade ziehen und senden."""
        pkg, reason = self.package_for_scan(self.cfg, self.model_dir)
        if pkg is None:
            self.ref = None
            self.publish_path(None)     # leerer Pfad: Regler hält an
            # Sicherheit: DELETEALL nimmt alte Pfade sofort aus RViz, nicht erst nach 1 s
            self.pub.publish(MarkerArray(markers=[self.clear_marker()] + self.lidar_markers(self.scan_lidar())))
            self.get_logger().info(f"Kein Paket, keine Pfade: {reason}", throttle_duration_sec=5.0)
            return
        self.n_scans += 1
        if np.hypot(*pkg["goal"]) < ZIEL_ERREICHT:
            # Ziel erreicht: keine Pfade, leerer Pfad (Regler hält an), Meldung bei jedem Scan (Dashboard: Regler aus)
            if not self.erreicht:
                self.get_logger().info(f"Ziel erreicht (näher als {ZIEL_ERREICHT:.2f} m)")
            self.erreicht, self.ref = True, None
            self.pub_erreicht.publish(Empty())
            self.publish_path(None)
            self.pub.publish(MarkerArray(markers=[self.clear_marker()] + self.lidar_markers(pkg["lidar"])))
            return
        self.erreicht = False
        grund = self.neu_noetig(pkg)
        if grund:
            t0 = time.perf_counter()
            seed = self.seed if self.seed >= 0 else self.n_done
            wege = self.mod.ziehen(self.model, self.cfg, pkg["lidar"], pkg["cond"], k=self.k, seed=seed)
            self.t_net.append(time.perf_counter() - t0)
            x, y, yaw = pkg["odom_pose"]
            c, s = np.cos(yaw), np.sin(yaw)
            self.wege_odom = wege @ np.array([[c, s], [-s, c]]) + [x, y], (x, y)
            self.gewaehlt = self.auswaehlen(wege, pkg)
            self.pruefungen = getattr(self.waehle, "rows", [])
            self.plan_rotation = np.array([[c, s], [-s, c]])
            # optional von der Auswahl: wo der gewählte Pfad kollidieren würde (Fahrzeugframe) und Tempogrenze
            k_xy = getattr(self.waehle, "kollision_xy", None) if self.gewaehlt is not None else None
            self.kollision = None if k_xy is None else (
                np.asarray(k_xy) @ np.array([[c, s], [-s, c]]) + [x, y], getattr(self.waehle, "v_grenze", None))
            self.ref, self.n_lidar = pkg, 0
            self.gruende[grund] = self.gruende.get(grund, 0) + 1
            self.n_done += 1
        goal = pkg["goal"]
        self.publish(goal, pkg["lidar"])
        self.publish_path(self.gewaehlt)
        if time.time() - self.t_last_log >= 5.0:
            netz = (f"Netz Ø {np.mean(self.t_net) * 1000:.1f} ms für {self.k} Pfade, Gründe: "
                    + ", ".join(f"{g} {n}" for g, n in self.gruende.items())) if self.t_net else "nichts geändert"
            self.get_logger().info(f"{self.n_scans} Scans, {len(self.t_net)}-mal neu berechnet ({netz}), "
                                   f"Ziel im Fahrzeugframe ({goal[0]:+.2f}, {goal[1]:+.2f}) m, "
                                   f"gewählter Pfad: {self.gewaehlt if self.gewaehlt is not None else 'keiner'}"
                                   + (f" ({info})" if (info := getattr(self.waehle, "info", "")) else ""))
            self.t_net, self.t_last_log, self.n_scans, self.gruende = [], time.time(), 0, {}

    def on_map_reset(self, _msg):
        if self.slam_reset is None:
            self.get_logger().error("Karte neu: slam_toolbox nicht gefunden, kein Reset")
            return
        if self.reset_timer is None:
            self.reset_timer = self.create_timer(0.5, self.map_reset_jetzt)

    def map_reset_jetzt(self):
        self.reset_timer.cancel()
        self.destroy_timer(self.reset_timer)
        self.reset_timer = None
        if not self.slam_reset.service_is_ready():
            self.get_logger().error("Karte neu: /slam_toolbox/reset nicht erreichbar (läuft SLAM?)")
            return
        self.ref = None                 # alte Pfade gelten nicht mehr
        fut = self.slam_reset.call_async(SlamReset.Request(pause_new_measurements=False))
        fut.add_done_callback(lambda f: self.get_logger().info(
            "Karte neu: slam_toolbox zurückgesetzt" if f.result() is not None and f.result().result == 0
            else f"Karte neu: Reset fehlgeschlagen ({f.result()})"))

    def auswaehlen(self, wege, pkg):
        """Nummer des gewählten Pfads oder None. Ein Fehler in der Auswahl hält den Node nicht an."""
        if self.waehle is None:
            return None
        try:
            i = self.waehle(wege, pkg)
            if i is None:
                return None
            if not 0 <= int(i) < len(wege):
                raise ValueError(f"Nummer {i} gibt es nicht, nur 0 bis {len(wege) - 1}")
            return int(i)
        except Exception as e:
            self.get_logger().error(f"Auswahl fehlgeschlagen, kein Pfad gewählt: {type(e).__name__}: {e}",
                                    throttle_duration_sec=2.0)
            return None

    def neu_noetig(self, pkg):
        """Grund für neue Pfade oder None. Verglichen wird immer mit der letzten Berechnung, nicht mit dem letzten
        Scan: So lösen auch langsame Änderungen irgendwann aus."""
        ref = self.ref
        if self.immer:
            return "immer"
        if ref is None:
            return "Start"
        d = pkg["odom_pose"] - ref["odom_pose"]
        if np.hypot(d[0], d[1]) > NEU_WEG or abs((d[2] + np.pi) % (2 * np.pi) - np.pi) > NEU_DREHUNG:
            return "Bewegung"
        if np.hypot(*(pkg["goal"] - ref["goal"])) > NEU_ZIEL:
            return "Ziel"
        if abs(pkg["v"] - ref["v"]) > NEU_V or abs(pkg["w"] - ref["w"]) > NEU_W:
            return "Tempo"
        if self.cfg["lidar_encoding"] != "inverse":
            return "immer"              # Vergleich unten kennt nur diese Kodierung
        if lidar_aenderung(ref["lidar"], pkg["lidar"], self.cfg["lidar_bins"]) >= LIDAR_SEKTOREN:
            self.n_lidar += 1
        else:
            self.n_lidar = 0
        return "Lidar" if self.n_lidar >= LIDAR_SCANS else None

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

    def publish(self, goal, lidar):
        wege, start = self.wege_odom
        arr = MarkerArray(markers=[self.clear_marker()])
        life = Duration(sec=1)          # alte Pfade verschwinden, wenn der Node stoppt
        for i, w in enumerate(wege):
            dick = i == self.gewaehlt
            z = 0.07 if dick else 0.05  # der gewählte liegt über den anderen
            m = Marker()
            m.header.frame_id = ODOM_FRAME
            m.header.stamp = self.scan.header.stamp
            m.ns, m.id, m.type, m.action = "fm_auswahl" if dick else "fm_paths", i, Marker.LINE_STRIP, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.06 if dick else 0.02
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.6, 1.0, (1.0 if dick else 0.3)
            if i < len(self.pruefungen) and self.pruefungen[i]["status"] != "OK":
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.25, 0.1, 0.45
            m.lifetime = life
            m.points = [Point(x=float(start[0]), y=float(start[1]), z=z)]
            m.points += [Point(x=float(x), y=float(y), z=z) for x, y in w]
            arr.markers.append(m)
        # Diagnose im Odometrie-Frame des letzten Planungsschritts.
        echoes = [row["obstacle"] for row in self.pruefungen if "obstacle" in row]
        outline = getattr(self.waehle, "outline", [])
        for ns, points, kind, size, rgb in (
            ("Sicherheitskontur", outline, Marker.LINE_STRIP, .015, (0.2, 1., .6)),
            ("Kollisionsechos", echoes, Marker.SPHERE_LIST, .07, (1., .1, .1)),
        ):
            if not len(points):
                continue
            marker = Marker()
            marker.header.frame_id = ODOM_FRAME
            marker.header.stamp = self.scan.header.stamp
            marker.ns, marker.type, marker.action = ns, kind, Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = size
            marker.color.r, marker.color.g, marker.color.b = rgb
            marker.color.a, marker.lifetime = 1., life
            xy = np.asarray(points) @ self.plan_rotation + start
            marker.points = [Point(x=float(x), y=float(y), z=.13) for x, y in xy]
            arr.markers.append(marker)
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
        arr.markers += self.kollision_markers(life)
        arr.markers += self.lidar_markers(lidar)
        self.pub.publish(arr)

    def publish_path(self, i):
        """Gewählten Pfad i (Frame odom, ab der Roboterposition bei der Planung) auf /fm_path senden, bei jedem Scan.
        i = None oder keine Pfade: leerer Pfad, der Regler hält dann an."""
        msg = PathMsg()
        msg.header.frame_id = ODOM_FRAME
        msg.header.stamp = self.get_clock().now().to_msg()
        if i is not None and self.wege_odom is not None:
            wege, start = self.wege_odom
            for x, y in [start] + [tuple(p) for p in wege[i]]:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
        self.pub_path.publish(msg)

    def kollision_markers(self, life):
        """Roter Punkt, wo der gewählte Pfad kollidieren würde, darüber die Tempogrenze. Leer, wenn er frei ist."""
        if self.kollision is None:
            return []
        (px, py), vg = self.kollision
        out = []
        for typ, z, groesse in ((Marker.SPHERE, 0.07, 0.15), (Marker.TEXT_VIEW_FACING, 0.35, 0.15)):
            m = Marker()
            m.header.frame_id = ODOM_FRAME
            m.header.stamp = self.scan.header.stamp
            m.ns, m.id, m.type, m.action = "fm_kollision", len(out), typ, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(px), float(py), z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = groesse
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.15, 0.1, 1.0
            m.lifetime = life
            if typ == Marker.TEXT_VIEW_FACING:
                if vg is None:
                    continue
                m.text = f"v <= {vg:.2f} m/s"
            out.append(m)
        return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--model", default=DEFAULT_MODEL, help="Modellordner (Standard: 10_mix_v3b_512x4)")
    p.add_argument("--k", type=int, default=1, help="Pfade pro Scan (Standard 1: Qualität eines einzelnen Pfads prüfen)")
    p.add_argument("--goal", type=float, nargs=2, default=None, metavar=("X", "Y"),
                   help="festes Ziel in m im Fahrzeugframe. Ohne: Ziel von /fm_goal")
    p.add_argument("--seed", type=int, default=0,
                   help="Startrauschen: fester Wert (Standard 0) = gleiches Rauschen bei jedem Scan, der Pfad ändert "
                        "sich nur mit Scan und Ziel. -1 = bei jedem Scan neues Rauschen (Pfad springt, zeigt die Streuung)")
    p.add_argument("--immer", action="store_true", help="bei jedem Scan neue Pfade, auch wenn sich nichts geändert hat")
    p.add_argument("--auswahl", default=STANDARD_AUSWAHL, metavar="NAME",
                   help=f"welcher Pfad genommen wird: FM_Auswahl_V5/<NAME>.py (Standard: {STANDARD_AUSWAHL})")
    args = p.parse_args()
    waehle = lade_auswahl(args.auswahl)

    mod = load_model_module(args.model)
    model, cfg = mod.load_model(args.model)
    rclpy.init()
    node = PfadeNode(mod, model, cfg, args.model, args.k, args.goal, args.seed, args.immer, waehle)
    seed_txt = f"Seed {args.seed} (fest)" if args.seed >= 0 else "Seed neu je Scan"
    node.get_logger().info(f"Modell {args.model}, K = {args.k}, {seed_txt}, Auswahl {args.auswahl}. Sendet Pfade auf /fm_paths, den gewählten auf /fm_path, kein /cmd_vel.")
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
