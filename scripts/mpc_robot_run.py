#!/usr/bin/env python3
"""
mpc_robot_run.py
das ist ein Echter MPC-Path-Follower für AgileX Scout Mini / ROS 2.

Ausführung auf dem Scout Mini:
    source /opt/ros/<deine_ros_distro>/setup.bash
    python3 mpc_robot_run.py --go --viz --path s_curve
    python3 mpc_robot_run.py --go --viz --fm --vmax 0.10
"""

from __future__ import annotations

import argparse
import csv
from collections import deque
import math
import os
import sys
import time
from pathlib import Path as FilePath

import numpy as np
import rclpy

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from mpc_controller import (
    MPCConfig,
    MPCController,
    differential_side_speeds,
    load_path_csv,
    make_path,
    wrap_angle,
)


# --------------------------- ROS node ---------------------------------

class ScoutMPCNode(Node):
    def __init__(self, args):
        super().__init__("scout_mpc_path_follower")

        self.args = args
        self.odom_msg = None
        self.map_msg = None
        self.scan_msg = None
        self.odom_rx = None
        self.map_rx = None
        self.scan_rx = None
        self.fm_path = None
        self.fm_path_rx = None
        self.fm_path_seq = 0

        self.cmd_pub = self.create_publisher(Twist, args.cmd_topic, 10)

        self.odom_sub = self.create_subscription(
            Odometry, args.odom_topic, self._odom_cb, 20
        )

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, args.map_topic, self._map_cb, map_qos
        )

        # Laut Scout-Mini-Cheat-Sheet ist /scan Best Effort.
        self.scan_sub = self.create_subscription(
            LaserScan, args.scan_topic, self._scan_cb, qos_profile_sensor_data
        )
        self.fm_sub = self.create_subscription(
            Path, args.fm_topic, self._fm_cb, 10
        ) if args.fm else None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.base_frame = args.base_frame.strip()
        self.map_frame = args.map_frame.strip() or "map"

    def _odom_cb(self, msg):
        self.odom_msg = msg
        self.odom_rx = time.monotonic()
        if not self.base_frame and msg.child_frame_id:
            self.base_frame = msg.child_frame_id

    def _map_cb(self, msg):
        self.map_msg = msg
        self.map_rx = time.monotonic()
        if msg.header.frame_id:
            self.map_frame = msg.header.frame_id

    def _scan_cb(self, msg):
        self.scan_msg = msg
        self.scan_rx = time.monotonic()

    def _fm_cb(self, msg):
        if len(msg.poses) < 2:
            self.fm_path = None
            self.fm_path_rx = time.monotonic()
            self.fm_path_seq += 1
            return
        if msg.header.frame_id != "odom":
            self.fm_path = None
            self.fm_path_rx = time.monotonic()
            self.fm_path_seq += 1
            return
        if self.odom_msg is not None and self.odom_msg.header.frame_id != "odom":
            self.fm_path = None
            self.fm_path_rx = time.monotonic()
            self.fm_path_seq += 1
            return
        self.fm_path = np.asarray([
            [pose.pose.position.x, pose.pose.position.y] for pose in msg.poses
        ], dtype=float)
        self.fm_path_rx = time.monotonic()
        self.fm_path_seq += 1

    def wait_for_fresh_fm_path(self, timeout_sec):
        """Stop while waiting briefly for a valid path after an FM gap."""
        deadline = time.monotonic() + timeout_sec
        next_stop = 0.0
        while rclpy.ok():
            self.spin_some()
            now = time.monotonic()
            if (self.fm_path is not None and self.fm_path_rx is not None and
                    now - self.fm_path_rx <= self.args.fm_timeout):
                return self.fm_path.copy(), self.fm_path_seq
            if now >= deadline:
                break
            if now >= next_stop:
                self.publish_cmd(0.0, 0.0)
                next_stop = now + 0.10
            time.sleep(0.02)
        return None, self.fm_path_seq

    def spin_some(self):
        rclpy.spin_once(self, timeout_sec=0.0)

    def wait_ready(self, timeout_sec=30.0):
        print("\nWarte auf /odom, /scan und FM-Pfad ..." if self.args.fm else
              "\nWarte auf /odom, /map, /scan und TF ...")
        print(f"  Odom: {self.args.odom_topic}")
        if not self.args.fm:
            print(f"  Map:  {self.args.map_topic}")
        else:
            print(f"  FM:   {self.args.fm_topic} (nav_msgs/Path, Frame odom)")
        print(f"  Scan: {self.args.scan_topic}")
        start = time.monotonic()
        last_tf_error = None

        while rclpy.ok() and time.monotonic() - start < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.odom_msg is None or self.scan_msg is None or
                    (not self.args.fm and self.map_msg is None)):
                continue
            if self.args.fm and self.fm_path is None:
                continue
            if self.args.fm:
                pose_msg = self.odom_msg.pose.pose
                q = pose_msg.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                pose = np.array([pose_msg.position.x, pose_msg.position.y,
                                 wrap_angle(yaw)], dtype=float)
                print("\nROS-Daten und ausgewählter FM-Pfad verfügbar.")
                print("  Regelungsframe: odom")
                print(f"  Startpose: x={pose[0]:.2f} m, y={pose[1]:.2f} m, "
                      f"yaw={math.degrees(pose[2]):.1f} deg")
                return pose
            if not self.base_frame:
                continue
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.map_frame, self.base_frame, Time()
                )
                pose = self._pose_from_transform(tf)
                print("\nROS-Daten verfügbar.")
                print(f"  Fixed Frame: {self.map_frame}")
                print(f"  Base Frame:  {self.base_frame}")
                print(f"  Startpose:   x={pose[0]:.2f} m, "
                      f"y={pose[1]:.2f} m, yaw={math.degrees(pose[2]):.1f} deg")
                return pose
            except TransformException as exc:
                last_tf_error = exc

        if self.args.fm:
            raise RuntimeError(
                "ROS-Daten oder aktueller /fm_path nicht rechtzeitig verfügbar "
                f"(Timeout {timeout_sec:.1f} s)."
            )
        raise RuntimeError(
            "ROS-Daten/TF nicht rechtzeitig verfügbar. "
            f"Letzter TF-Fehler: {last_tf_error!r}"
        )

    @staticmethod
    def _pose_from_transform(tf_msg):
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return np.array([t.x, t.y, wrap_angle(yaw)], dtype=float)

    def get_state(self):
        now = time.monotonic()
        if self.odom_msg is None or self.odom_rx is None:
            raise RuntimeError("Noch keine Odometrie empfangen.")
        age = now - self.odom_rx
        if age > self.args.odom_timeout:
            raise RuntimeError(f"Odometrie veraltet ({age:.2f} s).")

        twist = self.odom_msg.twist.twist
        if self.args.fm:
            pose_msg = self.odom_msg.pose.pose
            q = pose_msg.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            pose = np.array([pose_msg.position.x, pose_msg.position.y,
                             wrap_angle(yaw)], dtype=float)
            return pose, float(twist.linear.x), float(twist.angular.z)

        if self.map_msg is None or self.map_rx is None:
            raise RuntimeError("Keine SLAM-Karte empfangen.")

        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
        except TransformException as exc:
            raise RuntimeError(f"TF map->base nicht verfügbar: {exc}") from exc

        pose = self._pose_from_transform(tf)
        return pose, float(twist.linear.x), float(twist.angular.z)

    def get_odom_pose(self):
        if self.odom_msg is None or self.odom_rx is None:
            raise RuntimeError("Keine Odometrie für Rückzug verfügbar.")
        age = time.monotonic() - self.odom_rx
        if age > self.args.odom_timeout:
            raise RuntimeError(f"Odometrie für Rückzug veraltet ({age:.2f} s).")
        pose_msg = self.odom_msg.pose.pose
        q = pose_msg.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return np.array([pose_msg.position.x, pose_msg.position.y,
                         wrap_angle(yaw)], dtype=float)

    def front_obstacle_distance(self):
        if self.scan_msg is None or self.scan_rx is None:
            raise RuntimeError("Noch keine LiDAR-Daten auf /scan empfangen.")
        age = time.monotonic() - self.scan_rx
        if age > self.args.scan_timeout:
            raise RuntimeError(f"LiDAR-Daten veraltet ({age:.2f} s).")

        scan = self.scan_msg
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        half_angle = math.radians(self.args.scan_front_angle_deg)
        valid = (
            (np.abs(angles) <= half_angle)
            & np.isfinite(ranges)
            & (ranges >= max(scan.range_min, 0.05))
            & (ranges <= scan.range_max)
        )
        if not np.any(valid):
            return float("inf")
        return float(np.min(ranges[valid]))

    def scan_obstacles_world(self, pose):
        """Return valid 360-degree LiDAR returns in the current pose frame."""
        if self.scan_msg is None or self.scan_rx is None:
            raise RuntimeError("Kein LiDAR-Scan für Rückwärtsprüfung verfügbar.")
        age = time.monotonic() - self.scan_rx
        if age > self.args.scan_timeout:
            raise RuntimeError(f"LiDAR-Scan für Rückwärtsprüfung veraltet ({age:.2f} s).")

        scan = self.scan_msg
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = (np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.05)) &
                 (ranges <= scan.range_max))
        if not np.any(valid):
            raise RuntimeError("LiDAR liefert keine gültigen Echos für Rückwärtsprüfung.")

        r, a = ranges[valid], angles[valid]
        # SYSTEM.md: laser_frame liegt 7,4 cm vor base_link, ohne Rotation.
        local_x = 0.074 + r * np.cos(a)
        local_y = r * np.sin(a)
        c, s = math.cos(float(pose[2])), math.sin(float(pose[2]))
        return np.column_stack((pose[0] + c * local_x - s * local_y,
                                pose[1] + s * local_x + c * local_y))

    @staticmethod
    def sampled_route(points, spacing=0.05):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2 or len(points) < 2:
            return np.empty((0, 2), dtype=float)
        segment_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(segment_lengths)]
        if arc[-1] < 1e-4:
            return points[:1]
        samples = np.r_[np.arange(0.0, arc[-1], spacing), arc[-1]]
        return np.column_stack((np.interp(samples, arc, points[:, 0]),
                                np.interp(samples, arc, points[:, 1])))

    def recovery_route_clear(self, route, pose):
        obstacles = self.scan_obstacles_world(pose)
        samples = self.sampled_route(route)
        if len(samples) < 2:
            return False
        # Circular Scout footprint (0.30 m) plus the agreed 0.10 m clearance.
        clearance = 0.40
        d2 = np.sum((samples[:, None, :] - obstacles[None, :, :]) ** 2, axis=2)
        return bool(float(np.min(d2)) > clearance ** 2)

    def recover_backtrack(self, history, current_pose):
        """Back up along the recorded safe odometry trail, then stop."""
        for _ in range(3):
            self.publish_cmd(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(0.05)
        if len(history) < 2:
            print("Rückzug nicht möglich: keine gespeicherte sichere Spur.")
            return False

        now = time.monotonic()
        target_time = now - self.args.recovery_history
        candidates = [entry for entry in history if entry[0] <= target_time]
        target = candidates[-1] if candidates else history[0]
        target_pose = target[1]
        target_distance = float(np.linalg.norm(current_pose[:2] - target_pose[:2]))
        if target_distance < self.args.recovery_min_distance:
            print("Rückzug nicht nötig: gespeicherte sichere Pose liegt direkt hier.")
            return False

        safe_history = [entry[1] for entry in history if entry[0] >= target[0]]
        route = np.vstack((np.asarray(current_pose[:2]),
                           np.asarray([pose[:2] for pose in reversed(safe_history)])))
        # Drop points closer than 2 cm to avoid unstable nearest-point selection.
        keep = np.r_[True, np.linalg.norm(np.diff(route, axis=0), axis=1) >= 0.02]
        route = route[keep]
        if len(route) < 2:
            print("Rückzug nicht möglich: gespeicherte Spur ist zu kurz.")
            return False

        try:
            if not self.recovery_route_clear(route, current_pose):
                print("Rückzug gesperrt: Hindernis im gespeicherten Rückweg.")
                return False
        except RuntimeError as exc:
            print(f"Rückzug gesperrt: {exc}")
            return False

        print(f"Rückzug auf sichere Pose X(k-1), etwa {target_distance:.2f} m.")

        route_arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
        target_xy = route[-1]
        start = time.monotonic()
        next_tick = start
        route_index = 0
        while rclpy.ok() and time.monotonic() - start < self.args.recovery_max_time:
            rclpy.spin_once(self, timeout_sec=0.0)
            try:
                pose = self.get_odom_pose()
                remaining_route = np.vstack((pose[:2], route[route_index:]))
                if not self.recovery_route_clear(remaining_route, pose):
                    print("Rückzug abgebrochen: Rückweg ist nicht mehr frei.")
                    return False
            except Exception as exc:
                print(f"Rückzug abgebrochen: Sensordaten nicht sicher ({exc}).")
                return False

            if float(np.linalg.norm(pose[:2] - target_xy)) <= self.args.recovery_goal_tolerance:
                self.publish_cmd(0.0, 0.0)
                print("Sichere vorherige Pose erreicht; Roboter bleibt stehen.")
                return True

            nearest = route_index + int(np.argmin(np.linalg.norm(
                route[route_index:] - pose[:2], axis=1
            )))
            route_index = max(route_index, nearest)
            look_arc = min(route_arc[-1], route_arc[route_index] + self.args.recovery_lookahead)
            look_idx = int(np.clip(np.searchsorted(route_arc, look_arc), 0, len(route) - 1))
            look = route[look_idx]
            dx, dy = look[0] - pose[0], look[1] - pose[1]
            rear_yaw = wrap_angle(pose[2] + np.pi)
            alpha = wrap_angle(math.atan2(dy, dx) - rear_yaw)
            speed = min(self.args.recovery_speed, self.args.vmax)
            omega = float(np.clip(2.0 * speed * math.sin(alpha) /
                                  max(self.args.recovery_lookahead, 0.05),
                                  -self.args.recovery_max_w,
                                  self.args.recovery_max_w))
            self.publish_cmd(-speed, omega)

            next_tick += 0.05
            delay = next_tick - time.monotonic()
            if delay > 0.0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

        print("Rückzug abgebrochen: Zeitlimit erreicht, Roboter bleibt stehen.")
        return False

    def publish_cmd(self, v, omega):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(omega)
        self.cmd_pub.publish(msg)

    def path_has_occupied_cells(self, path, occupied_threshold=65,
                                ignore_start_m=0.40):
        """
        Prüft die Mittellinie des Pfads gegen bekannte belegte /map-Zellen.
        Unbekannte Zellen (-1) werden nicht als frei interpretiert.
        Dies ersetzt keine vollständige Footprint-/Hindernisplanung.
        """
        grid = self.map_msg
        info = grid.info
        width, height = int(info.width), int(info.height)
        if width <= 0 or height <= 0 or info.resolution <= 0:
            raise RuntimeError("Ungültige OccupancyGrid-Metadaten.")

        data = np.asarray(grid.data, dtype=np.int16).reshape(height, width)
        origin = info.origin
        q = origin.orientation
        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        c, s = math.cos(origin_yaw), math.sin(origin_yaw)

        ds = np.linalg.norm(np.diff(path, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(ds)]
        for point, distance in zip(path, arc):
            if distance < ignore_start_m:
                continue
            dx = point[0] - origin.position.x
            dy = point[1] - origin.position.y
            local_x = c * dx + s * dy
            local_y = -s * dx + c * dy
            ix = int(math.floor(local_x / info.resolution))
            iy = int(math.floor(local_y / info.resolution))
            if ix < 0 or iy < 0 or ix >= width or iy >= height:
                continue  # außerhalb der bekannten Karte: nicht als frei bewerten
            value = int(data[iy, ix])
            if value >= occupied_threshold:
                return False, (float(point[0]), float(point[1]), value)
        return True, None


# --------------------------- RViz -------------------------------------

class RvizPublisher:
    def __init__(self, node, path, frame):
        self.node = node
        self.frame = frame

        latched_path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.reference_pub = node.create_publisher(
            Path, "/mpc/path", latched_path_qos
        )
        self.trail_pub = node.create_publisher(Path, "/mpc/trail", 10)
        self.pred_pub = node.create_publisher(Path, "/mpc/pred", 10)
        self.pose_pub = node.create_publisher(PoseStamped, "/mpc/pose", 10)

        self.trail = Path()
        self.trail.header.frame_id = frame

        self.publish_reference(path)

    def _pose_msg(self, x, y, yaw, stamp):
        msg = PoseStamped()
        msg.header.frame_id = self.frame
        msg.header.stamp = stamp
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.03
        msg.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return msg

    def publish_reference(self, path):
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.poses = [
            self._pose_msg(x, y, 0.0, msg.header.stamp) for x, y in path
        ]
        self.reference_pub.publish(msg)

    def publish_state(self, pose, prediction):
        stamp = self.node.get_clock().now().to_msg()
        current = self._pose_msg(pose[0], pose[1], pose[2], stamp)
        self.pose_pub.publish(current)

        self.trail.header.stamp = stamp
        self.trail.poses.append(current)
        if len(self.trail.poses) > 5000:
            self.trail.poses = self.trail.poses[-5000:]
        self.trail_pub.publish(self.trail)

        pred = Path()
        pred.header.frame_id = self.frame
        pred.header.stamp = stamp
        for state in np.asarray(prediction):
            pred.poses.append(
                self._pose_msg(state[0], state[1], state[2], stamp)
            )
        self.pred_pub.publish(pred)


# --------------------------- Path setup -------------------------------

def transform_local_path_to_map(path_local, start_pose):
    x0, y0, yaw0 = start_pose
    c, s = math.cos(yaw0), math.sin(yaw0)
    rotation = np.array([[c, -s], [s, c]])
    result = np.asarray(path_local, dtype=float).copy()
    result[:, :2] = result[:, :2] @ rotation.T
    result[:, 0] += x0
    result[:, 1] += y0
    return result


def build_cli():
    p = argparse.ArgumentParser(
        description="Echter MPC Path Follower für AgileX Scout Mini (ROS 2)"
    )
    p.add_argument("--go", action="store_true",
                   help="Echten Roboter nach Sicherheitsbestätigung steuern")
    p.add_argument("--viz", action="store_true",
                   help="MPC-Topics für RViz2 veröffentlichen")

    source = p.add_mutually_exclusive_group()
    source.add_argument("--fm", action="store_true",
                        help="Ausgewählten FM-Pfad aus /fm_paths in odom verfolgen")
    source.add_argument("--csv", help="CSV mit x,y-Wegpunkten")
    source.add_argument("--path", choices=["straight", "curve", "s_curve", "slalom"],
                        help="Generierter Testpfad")

    p.add_argument("--path-frame", choices=["start", "map"], default="start",
                   help="'start': lokal ab Startpose; 'map': CSV-Koordinaten direkt in map")
    p.add_argument("--length", type=float, default=4.0, help="Pfadlänge [m]")
    p.add_argument("--amplitude", type=float, default=0.50, help="Kurvenamplitude [m]")
    p.add_argument("--wave", type=float, default=4.0, help="Wellenlänge [m]")
    p.add_argument("--smooth-csv", action="store_true")

    p.add_argument("--vmax", type=float, default=0.20, help="Max. Vorwärtsgeschwindigkeit [m/s]")
    p.add_argument("--wmax", type=float, default=0.45, help="Max. Drehgeschwindigkeit [rad/s]")
    p.add_argument("--track-width", type=float, default=0.0,
                   help="Effektive Spurweite [m], nur für Diagnose von v_left/v_right; 0=aus")
    p.add_argument("--goal-tolerance", type=float, default=0.12)
    p.add_argument("--obstacle-stop", type=float, default=0.45,
                   help="Stop-Abstand im vorderen LiDAR-Sektor [m]")
    p.add_argument("--scan-front-angle-deg", type=float, default=35.0)
    p.add_argument("--scan-timeout", type=float, default=0.70)
    p.add_argument("--odom-timeout", type=float, default=0.50)
    p.add_argument("--map-timeout", type=float, default=5.0)
    p.add_argument("--recovery-history", type=float, default=1.0,
                   help="Zeitfenster sicherer Odometrie-Spur für Rückzug [s]")
    p.add_argument("--recovery-speed", type=float, default=0.06,
                   help="Langsame Rückwärtsgeschwindigkeit [m/s]")
    p.add_argument("--recovery-max-time", type=float, default=3.0,
                   help="Maximale Dauer des Rückzugs [s]")
    p.add_argument("--recovery-min-distance", type=float, default=0.08,
                   help="Kleinste Rückzugsstrecke [m]")
    p.add_argument("--recovery-goal-tolerance", type=float, default=0.06,
                   help="Abstand zum gespeicherten Rückzugspunkt [m]")
    p.add_argument("--recovery-lookahead", type=float, default=0.18,
                   help="Vorausschau beim Rückwärtsfolgen der gespeicherten Spur [m]")
    p.add_argument("--recovery-max-w", type=float, default=0.25,
                   help="Maximale Drehrate während des Rückzugs [rad/s]")

    p.add_argument("--cmd-topic", default="/cmd_vel")
    p.add_argument("--odom-topic", default="/odom")
    p.add_argument("--map-topic", default="/map")
    p.add_argument("--scan-topic", default="/scan")
    p.add_argument("--fm-topic", default="/fm_path")
    p.add_argument("--fm-timeout", type=float, default=1.0,
                   help="Alter, ab dem ein FM-Pfad als veraltet gilt [s]")
    p.add_argument("--fm-wait-timeout", type=float, default=3.0,
                   help="Bei leerem/veraltetem FM-Pfad anhalten und so lange auf einen frischen Pfad warten [s]")
    p.add_argument("--map-frame", default="map")
    p.add_argument("--base-frame", default="")

    p.add_argument("--control-dt", type=float, default=0.10)
    p.add_argument("--mpc-dt", type=float, default=0.15)
    p.add_argument("--horizon", type=int, default=12)
    p.add_argument("--latency", type=float, default=0.0)
    p.add_argument("--logdir", default="mpc_logs")
    p.add_argument("--ready-timeout", type=float, default=30.0)
    return p


# --------------------------- Main -------------------------------------

def send_stop(node, repeats=15):
    print("\nSende Nullgeschwindigkeit ...")
    for _ in range(repeats):
        try:
            node.publish_cmd(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.0)
        except Exception as exc:
            print(f"Warnung beim Stoppen: {exc}")
            break
        time.sleep(0.05)
    print("Stopp-Befehle gesendet.")


def main():
    args = build_cli().parse_args()

    if not args.go:
        raise SystemExit(
            "Kein Simulationsmodus vorhanden. "
            "Für den echten Roboter muss --go angegeben werden."
        )
    if not (0.0 < args.vmax <= 0.30):
        raise SystemExit("--vmax muss für die erste reale Inbetriebnahme in (0, 0.30] liegen.")
    if not (0.0 < args.wmax <= 0.60):
        raise SystemExit("--wmax muss für die erste reale Inbetriebnahme in (0, 0.60] liegen.")
    if args.obstacle_stop <= 0.0:
        raise SystemExit("--obstacle-stop muss positiv sein.")
    if args.fm_timeout <= 0.0:
        raise SystemExit("--fm-timeout muss positiv sein.")
    if args.fm_wait_timeout <= 0.0:
        raise SystemExit("--fm-wait-timeout muss positiv sein.")
    if args.recovery_history <= 0.0 or args.recovery_max_time <= 0.0:
        raise SystemExit("--recovery-history und --recovery-max-time müssen positiv sein.")
    if not (0.0 < args.recovery_speed <= 0.30):
        raise SystemExit("--recovery-speed muss in (0, 0.30] liegen.")
    if (args.recovery_min_distance < 0.0 or args.recovery_goal_tolerance <= 0.0 or
            args.recovery_lookahead <= 0.0 or args.recovery_max_w <= 0.0):
        raise SystemExit("Rückzugsabstände und --recovery-max-w müssen positiv sein.")
    if args.track_width < 0.0:
        raise SystemExit("--track-width darf nicht negativ sein.")

    if args.fm:
        path_input = None
        print(f"FM-Modus: ausgewählten Pfad aus {args.fm_topic} verfolgen")
    elif args.csv:
        path_input = load_path_csv(args.csv, smooth=args.smooth_csv)
        print(f"CSV-Pfad geladen: {args.csv} ({len(path_input)} Punkte)")
    else:
        path_input = make_path(
            args.path or "straight", length=args.length,
            amplitude=args.amplitude, wave=args.wave
        )
        print(f"Pfad erzeugt: {args.path} ({len(path_input)} Punkte)")

    cfg = MPCConfig(
        control_dt=args.control_dt,
        dt=args.mpc_dt,
        horizon=args.horizon,
        max_v=args.vmax,
        max_w=args.wmax,
        latency=args.latency,
        goal_tolerance=args.goal_tolerance,
    )
    controller = MPCController(cfg)
    node = None
    logfile = None
    robot_started = False
    reason = "Unbekannter Abbruch"

    try:
        # Keep the ROS context alive on Ctrl+C until finally sends zero velocity.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = ScoutMPCNode(args)
        start_pose = node.wait_ready(args.ready_timeout)

        if args.fm:
            path_map = np.asarray(node.fm_path, dtype=float)
            path_frame = "odom"
        elif args.path_frame == "start":
            path_map = transform_local_path_to_map(path_input, start_pose)
            path_frame = node.map_frame
        else:
            path_map = np.asarray(path_input, dtype=float)
            path_frame = node.map_frame

        controller.set_path(path_map)

        clear, hit = (node.path_has_occupied_cells(path_map) if not args.fm
                      else (True, None))
        if not clear:
            x, y, value = hit
            raise RuntimeError(
                f"Pfadprüfung: belegte /map-Zelle bei x={x:.2f}, y={y:.2f} "
                f"(Occupancy={value}). Anderen Pfad wählen."
            )

        print("\n--- Fahrkonfiguration ---")
        print(f"Frame:              {path_frame}")
        print(f"Pfad-Frame:         {'fm_auswahl / odom' if args.fm else args.path_frame}")
        print(f"Pfadlänge:          {controller.s[-1]:.2f} m")
        print(f"Pfad-X:             {path_map[:,0].min():.2f} bis {path_map[:,0].max():.2f} m")
        print(f"Pfad-Y:             {path_map[:,1].min():.2f} bis {path_map[:,1].max():.2f} m")
        print(f"Max. v:             {args.vmax:.2f} m/s")
        print(f"Max. omega:         {args.wmax:.2f} rad/s")
        print(f"LiDAR Front-Stop:   {args.obstacle_stop:.2f} m")
        if args.fm:
            print(f"FM-Pfad-Wartezeit:  {args.fm_wait_timeout:.1f} s")
        print("Pfadprüfung:        FM-Pfad kommt aus /fm_paths" if args.fm else
              "Pfadprüfung:        keine belegte Karten-Zelle auf der Mittellinie gefunden")
        if args.track_width > 0.0:
            print(f"Spurweite Diagnose: {args.track_width:.3f} m")
        else:
            print("Spurweite Diagnose: deaktiviert (effektive Spurweite noch nicht kalibriert)")
        print("Hinweis: /cmd_vel wird NICHT in Radgeschwindigkeiten umgerechnet; "
              "das übernimmt der Scout-Treiber.")

        viz = RvizPublisher(node, path_map, path_frame) if args.viz else None

        print("\nSICHERHEITSKONTROLLE:")
        print("- Roboter steht auf freier, ebener Fläche.")
        print("- Räder/Antriebe sind korrekt freigegeben; Not-Aus ist erreichbar.")
        if args.fm:
            print("- FM-Pfad und Roboterpose verwenden beide den Frame odom.")
        else:
            print("- Fahrbereich ist frei und durchgehend innerhalb der SLAM-Karte.")
        print("- LiDAR zeigt nach vorne; Frontsektor ist korrekt ausgerichtet.")
        print("- Ersttest mit 0.10 m/s und abgesperrtem Bereich durchführen.")
        input("\nENTER = echten Scout Mini starten, Strg+C = abbrechen: ")

        os.makedirs(args.logdir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        log_path = os.path.join(args.logdir, f"mpc_robot_{stamp}.csv")
        logfile = open(log_path, "w", newline="", encoding="utf-8")
        writer = csv.writer(logfile)
        writer.writerow([
            "time_s", "x_map_m", "y_map_m", "yaw_rad",
            "v_measured_mps", "omega_measured_radps",
            "v_command_mps", "omega_command_radps",
            "cross_track_m", "remaining_m", "solve_ms",
            "front_scan_min_m", "solver_success",
            "v_left_diagnostic_mps", "v_right_diagnostic_mps",
        ])

        # input() blocks ROS callbacks. Refresh odometry and LiDAR before
        # seeding the recovery history or entering the control loop.
        fresh_deadline = time.monotonic() + max(1.0, 3.0 * args.odom_timeout)
        while rclpy.ok() and time.monotonic() < fresh_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            fresh_now = time.monotonic()
            odom_fresh = (node.odom_rx is not None and
                          fresh_now - node.odom_rx <= args.odom_timeout)
            scan_fresh = (node.scan_rx is not None and
                          fresh_now - node.scan_rx <= args.scan_timeout)
            fm_fresh = (not args.fm or
                        (node.fm_path is not None and node.fm_path_rx is not None and
                         fresh_now - node.fm_path_rx <= args.fm_timeout))
            if odom_fresh and scan_fresh and fm_fresh:
                break
        else:
            raise RuntimeError(
                "Nach der Sicherheitsabfrage kamen keine frischen erforderlichen Daten "
                "(/odom, /scan und ggf. /fm_path)."
            )

        robot_started = True
        t_start = time.monotonic()
        next_tick = t_start
        last_status = t_start
        last_history_save = t_start
        tick = 0
        last_fm_seq = node.fm_path_seq
        history = deque(maxlen=max(5, int(args.recovery_history * 20.0) + 10))
        history.append((t_start, node.get_odom_pose()))
        print("\nMPC Path Following läuft. Strg+C = Stopp.")

        while rclpy.ok():
            node.spin_some()
            now = time.monotonic()

            # Jede Schleife prüft die Aktualität der Sensoren.
            pose, v_meas, omega_meas = node.get_state()
            odom_pose = node.get_odom_pose()
            front_min = node.front_obstacle_distance()
            if front_min < args.obstacle_stop:
                recovered = node.recover_backtrack(history, odom_pose)
                reason = (f"Hindernis bei {front_min:.2f} m; zur sicheren X(k-1)-Pose "
                          f"zurückgefahren und gestoppt" if recovered else
                          f"Hindernis bei {front_min:.2f} m; Rückzug nicht sicher möglich, gestoppt")
                break
            if now - last_history_save >= 0.05:
                history.append((now, odom_pose.copy()))
                last_history_save = now

            if tick % max(1, int(round(args.control_dt / 0.02))) == 0:
                if args.fm:
                    if (node.fm_path is None or node.fm_path_rx is None or
                            time.monotonic() - node.fm_path_rx > args.fm_timeout):
                        gap = "leer" if node.fm_path is None else "veraltet"
                        print(f"\nFM-Pfad {gap}; sende Nullgeschwindigkeit und warte "
                              f"maximal {args.fm_wait_timeout:.1f} s auf einen frischen Pfad ...")
                        recovered_path, recovered_seq = node.wait_for_fresh_fm_path(
                            args.fm_wait_timeout
                        )
                        if recovered_path is None:
                            reason = ("NOT-STOPP: seit "
                                      f"{args.fm_wait_timeout:.1f} s kein frischer ausgewählter FM-Pfad")
                            break
                        path_map = recovered_path
                        controller.set_path(path_map, preserve_control=False)
                        last_fm_seq = recovered_seq
                        if viz is not None:
                            viz.publish_reference(path_map)
                        print("Frischer FM-Pfad empfangen; MPC setzt die Fahrt fort.")
                        continue
                    if node.fm_path_seq != last_fm_seq:
                        path_map = np.asarray(node.fm_path, dtype=float)
                        controller.set_path(path_map, preserve_control=True)
                        last_fm_seq = node.fm_path_seq
                        if viz is not None:
                            viz.publish_reference(path_map)
                t0 = time.perf_counter()
                command, prediction, reference, remaining, solver_ok = controller.solve(pose)
                solve_ms = (time.perf_counter() - t0) * 1000.0

                if not solver_ok:
                    reason = "ABBRUCH: MPC-Optimierer meldet keinen erfolgreichen Solve."
                    break

                goal_distance = float(np.linalg.norm(pose[:2] - path_map[-1]))
                if not args.fm and goal_distance <= args.goal_tolerance:
                    reason = f"Ziel erreicht (Abstand {goal_distance:.2f} m)"
                    break

                cross_track = float(np.min(
                    np.linalg.norm(path_map - pose[:2], axis=1)
                ))

                # Optionale Differential-Kinematik nur zur Diagnose.
                if args.track_width > 0.0:
                    v_left, v_right = differential_side_speeds(
                        command[0], command[1], args.track_width
                    )
                else:
                    v_left, v_right = float("nan"), float("nan")

                if viz is not None:
                    viz.publish_state(pose, prediction)

                writer.writerow([
                    f"{now - t_start:.3f}",
                    f"{pose[0]:.4f}", f"{pose[1]:.4f}", f"{pose[2]:.5f}",
                    f"{v_meas:.4f}", f"{omega_meas:.4f}",
                    f"{command[0]:.4f}", f"{command[1]:.4f}",
                    f"{cross_track:.4f}", f"{remaining:.3f}",
                    f"{solve_ms:.2f}", f"{front_min:.3f}", int(solver_ok),
                    f"{v_left:.4f}", f"{v_right:.4f}",
                ])
                logfile.flush()

                node.publish_cmd(command[0], command[1])

                if now - last_status >= 1.0:
                    last_status = now
                    print(
                        f"t={now-t_start:5.1f}s "
                        f"pos=({pose[0]:+.2f},{pose[1]:+.2f}) "
                        f"v={v_meas:.2f} w={omega_meas:+.2f} "
                        f"cmd=({command[0]:.2f},{command[1]:+.2f}) "
                        f"cte={cross_track*100:.0f}cm "
                        f"rest={remaining:.2f}m scan={front_min:.2f}m"
                    )

            tick += 1
            next_tick += 0.02
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()

        if reason == "Unbekannter Abbruch":
            reason = "ROS 2 wurde beendet"

    except KeyboardInterrupt:
        reason = "Abbruch durch Benutzer (Strg+C)"
    except Exception as exc:
        reason = f"ABBRUCH: {exc}"
        print(f"\n{reason}")
    finally:
        if node is not None and rclpy.ok():
            send_stop(node)
        if logfile is not None:
            logfile.close()
        if robot_started:
            print(f"\nFahrt beendet: {reason}")
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print(f"\nErgebnis: {reason}")
    if logfile is not None:
        print(f"Log: {log_path}")


if __name__ == "__main__":
    main()
