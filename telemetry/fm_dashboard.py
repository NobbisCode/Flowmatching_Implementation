#!/usr/bin/env python3
"""Schlankes Dashboard für RViz (läuft auf dem PC, ohne eigenes Fenster). Ersetzt das Zielfenster.

Ziel setzen:
  1. In RViz Werkzeug "Publish Point" (Taste p), auf die Karte klicken -> gelber Kandidat
  2. An der Maus öffnet sich sofort ein kleines Popup: "Als Ziel setzen" (Enter) oder "Punkt verwerfen" (Esc)
     -> Ziel wird blau. Ein weiterer Klick in die Karte verschiebt den Kandidaten, das Popup bleibt offen.
     Ersatzweise geht beides auch über das Menü am gelben Punkt (Werkzeug Interact).
  3. Ziel löschen: auf den blauen Punkt klicken (Werkzeug Interact, nach p ist es automatisch wieder aktiv,
     oder mit p direkt auf den Punkt). Ebenso entfernt ein Klick mit p auf den gelben Punkt den Kandidaten.
Ohne Bildschirm (kein DISPLAY) gibt es kein Popup, nur die Menüs.

Sicherheit (wie zuvor goal_picker.py): Das aktive Ziel geht als Herzschlag alle 0,2 s auf /fm_goal (best effort).
Der Collector auf dem Roboter verwirft es nach 1 s ohne Nachricht. Beim Beenden (Ctrl+C, RViz geschlossen über
open_rviz.sh) und bei "Ziel löschen" geht "kein Ziel" (NaN) raus, dann stoppt der Roboter sofort.

Regler freigeben (GO/STOP):
  Knopf oben in der RViz-Werkzeugleiste neben Publish Point (Plugin telemetry/fm_rviz_tools, Taste g): rot „Regler aus“
  = Regler steht, Klick gibt ihn frei; grün „Regler an“ = Regler fährt, Klick hält ihn an. Ist das Ziel erreicht,
  schaltet das Dashboard den Regler aus (Meldung /fm_goal_reached vom FM-Node). Der Knopf sendet nur den Wunsch
  auf /fm_enable_request, das Dashboard entscheidet. Die Freigabe geht als Herzschlag alle 0,2 s auf /fm_enable
  (best effort, False = STOP). Der Regler (FM_Controller/pure_pursuit.py) fährt nur, solange True ankommt; nach 0,5 s
  ohne Nachricht hält er an. Beim Beenden des Dashboards geht STOP raus.

Topics:
  ein   /clicked_point    geometry_msgs/PointStamped    aus RViz (Frame map)
  aus   /fm_goal          geometry_msgs/PointStamped    aktives Ziel (Frame map), 5 Hz; NaN = kein Ziel
  ein   /fm_enable_request std_msgs/Bool                Wunsch vom GO/STOP-Knopf in RViz
  ein   /fm_goal_reached  std_msgs/Empty                vom FM-Node: Ziel erreicht -> Regler aus
  ein   /fm_map_reset_request std_msgs/Empty          Knopf „Karte neu“ in RViz: STOP und Ziel löschen (den Reset
                                                        von slam_toolbox macht der FM-Node auf dem Roboter)
  aus   /fm_enable        std_msgs/Bool                 Freigabe für den Regler, 5 Hz; False = STOP
  aus   /fm_goal_im/...   Interactive Markers           Kandidat und Ziel mit Menü

    python3 telemetry/fm_dashboard.py
"""
import math
import signal
import time
import tkinter as tk

import rclpy
from geometry_msgs.msg import PointStamped
from interactive_markers import InteractiveMarkerServer, MenuHandler
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Empty
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker

HEARTBEAT_S = 0.2       # so oft geht das aktive Ziel raus (Collector: verwirft es nach 1 s ohne Nachricht)
# best effort: im WLAN hält ein verlorenes Paket die folgenden nicht auf (docs/sicherheit_ziel_herzschlag_*.md)
GOAL_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)

YELLOW, BLUE = (1.0, 0.85, 0.0), (0.65, 0.87, 1.0)   # Ziel: Hellblau #a6ddff, heller als die Pfade
HIT_M = 0.3             # Klick mit p so nah an einem Punkt = diesen Punkt entfernen
# Popup-Farben: Dunkelblau, Hellblau, Weiß
BG, ACCENT, FG = "#000323", "#a6ddff", "#ffffff"
FONT = "Montserrat"     # fällt automatisch auf die Standardschrift zurück, wenn nicht installiert


class Popup:
    """Kleines Fenster an der Mausposition: Punkt als Ziel setzen oder verwerfen. Lebt nur bis zur Entscheidung."""

    def __init__(self, root, on_set, on_drop):
        self.root, self.on_set, self.on_drop = root, on_set, on_drop
        self.win = None
        self.label = None

    def open(self, x, y):
        text = f"Punkt ({x:+.2f}, {y:+.2f}) m"
        if self.win is not None:             # schon offen: nur den neuen Punkt anzeigen
            self.label.config(text=text)
            self.win.lift()
            return
        w = self.win = tk.Toplevel(self.root, bg=BG, padx=12, pady=10)
        w.title("FM-Ziel")
        w.resizable(False, False)
        w.attributes("-topmost", True)
        w.protocol("WM_DELETE_WINDOW", self.on_drop)      # Fenster zu = verwerfen
        self.label = tk.Label(w, text=text, bg=BG, fg=FG, font=(FONT, 10))
        self.label.pack(pady=(0, 8))
        row = tk.Frame(w, bg=BG)
        row.pack()
        tk.Button(row, text="Als Ziel setzen", command=self.on_set, bg=ACCENT, fg=BG, activebackground=FG,
                  font=(FONT, 10, "bold"), relief="flat", padx=10, pady=4).pack(side="left", padx=(0, 6))
        tk.Button(row, text="Punkt verwerfen", command=self.on_drop, bg=BG, fg=FG, activebackground="#1a1d3a",
                  activeforeground=FG, highlightbackground=ACCENT, font=(FONT, 10), relief="solid", bd=1,
                  padx=10, pady=3).pack(side="left")
        w.bind("<Return>", lambda _e: self.on_set())
        w.bind("<Escape>", lambda _e: self.on_drop())
        px, py = self.root.winfo_pointerxy()         # neben die Maus, nicht darunter (sonst verdeckt es den Punkt)
        w.geometry(f"+{max(px + 20, 0)}+{max(py - 20, 0)}")
        w.focus_force()

    def close(self):
        if self.win is not None:
            self.win.destroy()
            self.win = self.label = None


class Dashboard(Node):
    def __init__(self, root=None):
        super().__init__("fm_dashboard")
        self.popup = Popup(root, self.confirm, self.drop_candidate) if root is not None else None
        self.candidate = None    # PointStamped
        self.goal = None         # PointStamped
        self.server = InteractiveMarkerServer(self, "fm_goal_im")
        self.menu_cand = MenuHandler()
        self.menu_cand.insert("Als Ziel setzen", callback=lambda _f: self.confirm())
        self.menu_cand.insert("Kandidat verwerfen", callback=lambda _f: self.drop_candidate())
        self.pub_goal = self.create_publisher(PointStamped, "/fm_goal", GOAL_QOS)
        self.enabled = False     # GO/STOP für den Regler, startet immer mit STOP
        self.pub_enable = self.create_publisher(Bool, "/fm_enable", GOAL_QOS)
        self.create_subscription(Bool, "/fm_enable_request", lambda m: self.set_enabled(bool(m.data)), 5)
        self.create_subscription(Empty, "/fm_map_reset_request", self.on_map_reset, 5)
        self.create_subscription(Empty, "/fm_goal_reached", self.on_goal_reached, 5)
        self.create_subscription(PointStamped, "/clicked_point", self.on_click, 10)
        self.create_timer(HEARTBEAT_S, self.heartbeat)

    # ── Ziel ────────────────────────────────────────────────────────────────
    def on_click(self, msg):
        if self.goal is not None and self._near(msg, self.goal):         # Klick auf das blaue Ziel
            self.clear_goal()
            return
        if self.candidate is not None and self._near(msg, self.candidate):   # Klick auf den gelben Kandidaten
            self.drop_candidate()
            return
        self.candidate = msg
        self.show("kandidat", msg, "Kandidat", YELLOW, self.menu_cand)
        if self.popup is not None:
            self.popup.open(msg.point.x, msg.point.y)

    def confirm(self):
        if self.candidate is None:
            return
        self.goal, self.candidate = self.candidate, None
        if self.popup is not None:
            self.popup.close()
        self.server.erase("kandidat")
        self.show("ziel", self.goal, "Ziel (anklicken = löschen)", BLUE, None)
        self.heartbeat()
        self.get_logger().info(f"Ziel gesetzt: ({self.goal.point.x:+.2f}, {self.goal.point.y:+.2f}) m")

    def drop_candidate(self):
        self.candidate = None
        if self.popup is not None:
            self.popup.close()
        self.server.erase("kandidat")
        self.server.applyChanges()

    def clear_goal(self):
        """Ziel zurücknehmen: 'kein Ziel' (NaN) mehrfach senden, blauen Marker entfernen."""
        had_goal, self.goal = self.goal is not None, None
        msg = PointStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x = msg.point.y = msg.point.z = float("nan")
        for _ in range(5):       # best effort: mehrfach senden, damit es sicher ankommt
            self.pub_goal.publish(msg)
            time.sleep(0.05)
        self.server.erase("ziel")
        self.server.applyChanges()
        if had_goal:
            self.get_logger().info("Ziel gelöscht")

    @staticmethod
    def _near(a, b):
        return math.hypot(a.point.x - b.point.x, a.point.y - b.point.y) < HIT_M

    def on_goal_feedback(self, fb):
        if fb.event_type == InteractiveMarkerFeedback.BUTTON_CLICK:
            self.clear_goal()

    # ── GO/STOP ─────────────────────────────────────────────────────────────
    def on_goal_reached(self, _msg):
        """Ziel erreicht (FM-Node): Regler aus. Das Ziel bleibt stehen; GO bei erreichtem Ziel schaltet gleich wieder aus."""
        if self.enabled:
            self.get_logger().info("Ziel erreicht")
            self.set_enabled(False)

    def on_map_reset(self, _msg):
        """Karte wird neu aufgebaut: Regler anhalten, Ziel löschen (es liegt in der alten Karte)."""
        self.get_logger().info("Karte neu: STOP, Ziel und Kandidat gelöscht")
        self.set_enabled(False)
        self.drop_candidate()
        self.clear_goal()

    def set_enabled(self, an):
        self.enabled = an
        msg = Bool(data=an)
        for _ in range(1 if an else 5):   # STOP mehrfach, damit es sicher ankommt (best effort)
            self.pub_enable.publish(msg)
            if not an:
                time.sleep(0.02)
        self.get_logger().info("Regler freigegeben (GO)" if an else "Regler angehalten (STOP)")

    def heartbeat(self):
        self.pub_enable.publish(Bool(data=self.enabled))
        if self.goal is not None:
            self.goal.header.stamp = self.get_clock().now().to_msg()
            self.pub_goal.publish(self.goal)

    def show(self, name, pt, text, color, menu):
        im = InteractiveMarker()
        im.header.frame_id = pt.header.frame_id or "map"
        im.name, im.description, im.scale = name, text, 0.4
        im.pose.position.x, im.pose.position.y, im.pose.position.z = pt.point.x, pt.point.y, 0.05
        im.pose.orientation.w = 1.0
        ball = Marker()
        ball.type = Marker.SPHERE
        ball.scale.x = ball.scale.y = ball.scale.z = 0.25
        ball.color.r, ball.color.g, ball.color.b = color
        ball.color.a = 1.0
        ctrl = InteractiveMarkerControl()
        # Kandidat: Menü als Ausweg zum Popup. Ziel: Knopf, ein Klick löscht es.
        ctrl.interaction_mode = InteractiveMarkerControl.MENU if menu else InteractiveMarkerControl.BUTTON
        ctrl.always_visible = True
        ctrl.markers.append(ball)
        im.controls.append(ctrl)
        if menu:
            self.server.insert(im)
            menu.apply(self.server, name)
        else:
            self.server.insert(im, feedback_callback=self.on_goal_feedback)
        self.server.applyChanges()


def main():
    # eigene Signalbehandlung: ROS darf beim Ctrl+C nicht vorher herunterfahren, sonst geht "kein Ziel" nicht mehr raus
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        root = tk.Tk()
        root.withdraw()                      # kein Hauptfenster, nur das Popup nach einem Klick
    except tk.TclError:
        root = None
    node = Dashboard(root)
    if root is None:
        node.get_logger().warning("Kein Bildschirm: kein Popup, Ziel nur über das Menü am gelben Punkt setzen")
    stop = {"flag": False}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.update(flag=True))
    node.get_logger().info("Dashboard läuft: Ziel in RViz mit p + Klick, dann im Popup Als Ziel setzen")
    try:
        while rclpy.ok() and not stop["flag"]:
            rclpy.spin_once(node, timeout_sec=0.03 if root is not None else 0.1)
            if root is not None:
                root.update()                # Popup bedienen (alles in einem Thread, kein Locking nötig)
    finally:
        # Sicherheit: beim Beenden das Ziel zurücknehmen, damit der Roboter keine neuen Pfade mehr rechnet
        node.set_enabled(False)     # Regler anhalten
        node.clear_goal()
        time.sleep(0.2)
        if root is not None:
            root.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
