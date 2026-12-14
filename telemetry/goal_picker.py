#!/usr/bin/env python3
"""Ziel für das Flow-Matching-Netz per Klick auf die Karte festlegen (läuft auf dem PC, zusammen mit RViz).

Ablauf:
  1. In RViz das Werkzeug "Publish Point" wählen (Taste p) und auf die Karte klicken.
     Der Punkt erscheint als gelber Marker ("Kandidat").
  2. Im Fenster "FM-Ziel" auf "Als Ziel setzen" klicken (oder Enter drücken).
     Der Punkt wird grün und auf /fm_goal gesendet.
  Ein neuer Klick ersetzt nur den Kandidaten, das aktive Ziel bleibt, bis es bestätigt wird.

Sicherheit: Das aktive Ziel wird 5-mal pro Sekunde neu gesendet (Herzschlag). Der Collector auf dem Roboter
verwirft es, wenn länger als 1 s nichts kommt (Fenster abgestürzt, PC hängt, WLAN weg). Beim normalen Schließen
sendet das Fenster zusätzlich "kein Ziel" (Punkt = NaN), dann stoppt der Roboter sofort.

Topics:
  ein   /clicked_point   geometry_msgs/PointStamped   aus RViz (Frame map)
  aus   /fm_goal         geometry_msgs/PointStamped   bestätigtes Ziel im Frame map, 5 Hz; NaN = kein Ziel
  aus   /fm_goal_markers visualization_msgs/MarkerArray  gelb = Kandidat, grün = aktives Ziel

    python3 telemetry/goal_picker.py
"""
import signal
import threading
import time
import tkinter as tk

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker, MarkerArray

HEARTBEAT_S = 0.2       # so oft wird das aktive Ziel neu gesendet (Collector: verwirft es nach 1 s ohne Nachricht)

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Ziel-Herzschlag: best effort, damit im WLAN ein verlorenes Paket die folgenden nicht aufhält (bei "reliable"
# wurden Lücken bis 1,3 s gemessen). Kein transient local nötig: der Herzschlag kommt ohnehin alle 0,2 s.
GOAL_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)


class GoalPicker(Node):
    def __init__(self):
        super().__init__("fm_goal_picker")
        self.lock = threading.Lock()
        self.candidate = None    # PointStamped
        self.goal = None         # PointStamped
        self.create_subscription(PointStamped, "/clicked_point", self.on_click, 10)
        self.pub_goal = self.create_publisher(PointStamped, "/fm_goal", GOAL_QOS)
        self.pub_markers = self.create_publisher(MarkerArray, "/fm_goal_markers", LATCHED)
        self.create_timer(HEARTBEAT_S, self.heartbeat)

    def heartbeat(self):
        with self.lock:
            goal = self.goal
        if goal is not None:
            goal.header.stamp = self.get_clock().now().to_msg()
            self.pub_goal.publish(goal)

    def clear_goal(self):
        """Ziel zurücknehmen: "kein Ziel" senden (NaN), Marker entfernen."""
        with self.lock:
            self.goal = self.candidate = None
        msg = PointStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x = msg.point.y = msg.point.z = float("nan")
        for _ in range(5):       # best effort: mehrfach senden, damit es sicher ankommt
            self.pub_goal.publish(msg)
            time.sleep(0.05)
        self.publish_markers()

    def on_click(self, msg):
        with self.lock:
            self.candidate = msg
        self.publish_markers()

    def confirm(self):
        """Kandidat wird aktives Ziel. Gibt das neue Ziel zurück oder None, wenn es keinen Kandidaten gibt."""
        with self.lock:
            if self.candidate is None:
                return None
            self.goal, self.candidate = self.candidate, None
            goal = self.goal
        goal.header.stamp = self.get_clock().now().to_msg()
        self.pub_goal.publish(goal)
        self.publish_markers()
        return goal

    def publish_markers(self):
        with self.lock:
            items = [("Kandidat", 0, self.candidate, (1.0, 0.85, 0.0)),
                     ("Ziel", 1, self.goal, (0.1, 0.9, 0.2))]
        arr = MarkerArray()
        for label, i, pt, (r, g, b) in items:
            for kind, mid in ((Marker.SPHERE, i), (Marker.TEXT_VIEW_FACING, 10 + i)):
                m = Marker()
                m.header.frame_id = pt.header.frame_id if pt else "map"
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns, m.id, m.type = "fm_goal", mid, kind
                if pt is None:
                    m.action = Marker.DELETE
                else:
                    m.action = Marker.ADD
                    m.pose.position.x, m.pose.position.y = pt.point.x, pt.point.y
                    m.pose.position.z = 0.05 if kind == Marker.SPHERE else 0.45
                    m.pose.orientation.w = 1.0
                    if kind == Marker.SPHERE:
                        m.scale.x = m.scale.y = m.scale.z = 0.2
                    else:
                        m.scale.z = 0.2
                        m.text = label
                    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
                arr.markers.append(m)
        self.pub_markers.publish(arr)


def fmt(pt):
    return "–" if pt is None else f"x = {pt.point.x:+.2f} m, y = {pt.point.y:+.2f} m  ({pt.header.frame_id})"


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GoalPicker()
    threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

    root = tk.Tk()
    root.title("FM-Ziel")
    root.attributes("-topmost", True)
    tk.Label(root, text="RViz: 'Publish Point' (Taste p), dann auf die Karte klicken", fg="#555").pack(padx=12, pady=(10, 4))
    cand_var, goal_var = tk.StringVar(), tk.StringVar()
    for title, var, color in (("Kandidat (gelb):", cand_var, "#b38f00"), ("Aktives Ziel (grün):", goal_var, "#1a8f2e")):
        row = tk.Frame(root)
        row.pack(fill="x", padx=12, pady=2)
        tk.Label(row, text=title, width=18, anchor="w", fg=color, font=("TkDefaultFont", 10, "bold")).pack(side="left")
        tk.Label(row, textvariable=var, anchor="w", font=("TkFixedFont", 10)).pack(side="left")
    btn = tk.Button(root, text="Als Ziel setzen  (Enter)", command=lambda: node.confirm())
    btn.pack(padx=12, pady=(8, 12), fill="x")
    root.bind("<Return>", lambda _e: node.confirm())

    def refresh():
        with node.lock:
            cand, goal = node.candidate, node.goal
        cand_var.set(fmt(cand))
        goal_var.set(fmt(goal))
        btn.config(state="normal" if cand else "disabled")
        root.after(100, refresh)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: root.quit())
    root.after(100, refresh)
    root.protocol("WM_DELETE_WINDOW", root.quit)
    try:
        root.mainloop()
    finally:
        # Sicherheit: beim Schließen das Ziel zurücknehmen, damit der Roboter keine neuen Pfade mehr rechnet
        node.clear_goal()
        time.sleep(0.2)          # dem "kein Ziel" Zeit geben, über das Netz rauszugehen
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
