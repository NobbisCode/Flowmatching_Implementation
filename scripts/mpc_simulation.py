#!/usr/bin/env python3
"""MPC path-following simulation for the AgileX Scout Mini.

Project-oriented version:
- Reusable MPCController API (also importable from mpc_robot_run.py).
- Accepts an externally generated reference trajectory (CSV x,y), e.g. from
  the ML/path-planning part of the project.
- Keeps reference-path coordinates in metres and robot pose as [x, y, yaw].
- Separates the controller model from the imperfect simulated robot.
- Logs tracking error, commands, measured speed and solver time.

CSV format: two columns x,y. Header is optional. Coordinates must be metres
and use the same world/map frame as the robot pose.

This is a simulation, NOT a ROS node and NOT a safety-certified controller.
Obstacle avoidance is not implemented in the MPC cost function.
"""

from __future__ import annotations

import argparse
import csv
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

import numpy as np
from scipy.optimize import minimize


# ---------------------------------------------------------------------------
# 1. Robot and controller configuration
# ---------------------------------------------------------------------------

@dataclass
class RobotSpec:
    length: float = 0.612
    width: float = 0.580
    max_speed_hw: float = 2.7


ROBOT = RobotSpec()


@dataclass
class MPCConfig:
    # Controller frequency and prediction horizon
    control_dt: float = 0.10
    dt: float = 0.15
    N: int = 12

    # Conservative project test limits; tune only after measured robot tests
    max_v: float = 0.50
    max_w: float = 0.80
    max_acc: float = 0.60
    max_dec: float = 0.80
    max_lat_acc: float = 0.50
    acc_limit_v: float = 0.80
    acc_limit_w: float = 1.50

    # Objective weights
    Q_position: float = 18.0
    Q_heading: float = 3.0
    Q_velocity: float = 0.8
    R_control: float = 0.20
    R_delta_control: float = 0.50
    Q_terminal: float = 30.0

    # Other parameters
    latency: float = 0.08
    search_window: int = 160
    maxiter: int = 35
    path_spacing: float = 0.05
    goal_tolerance: float = 0.12
    start_speed: float = 0.15


@dataclass
class SimConfig:
    """Illustrative model mismatch; values must be identified on the real robot."""
    dt: float = 0.10
    tau_v: float = 0.18
    tau_w: float = 0.14
    acc_limit_v: float = 0.80
    acc_limit_w: float = 1.50
    latency: float = 0.08
    yaw_gain: float = 0.90
    lateral_slip: float = 0.025
    position_noise: float = 0.005
    yaw_noise: float = 0.005
    seed: int = 7


def wrap_angle(angle):
    """Wrap angle(s) to [-pi, pi)."""
    return (np.asarray(angle) + np.pi) % (2.0 * np.pi) - np.pi


def _as_path(points: Sequence[Sequence[float]]) -> np.ndarray:
    """Validate and return a finite Nx2 path with duplicate points removed."""
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] < 2:
        raise ValueError("Der Pfad muss ein Nx2-Array mit x,y-Koordinaten sein.")
    pts = pts[:, :2]
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) < 2:
        raise ValueError("Der Pfad benötigt mindestens zwei gültige Punkte.")
    keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-5]
    pts = pts[keep]
    if len(pts) < 2:
        raise ValueError("Der Pfad besteht nur aus gleichen Punkten.")
    return pts


def resample(points, spacing=0.05):
    """Resample path at approximately equal arc-length spacing [m]."""
    pts = _as_path(points)
    if spacing <= 0:
        raise ValueError("spacing muss größer als 0 sein.")
    ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(ds)]
    samples = np.arange(0.0, arc[-1], spacing)
    if len(samples) == 0 or samples[-1] < arc[-1]:
        samples = np.r_[samples, arc[-1]]
    return np.column_stack((np.interp(samples, arc, pts[:, 0]),
                            np.interp(samples, arc, pts[:, 1])))


def path_from_waypoints(waypoints, smooth=False, spacing=0.05):
    """Convert waypoints to a path. External ML paths are not smoothed by default."""
    pts = _as_path(waypoints)
    if smooth and len(pts) >= 3:
        from scipy.interpolate import PchipInterpolator
        ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(ds)]
        count = max(2, int(np.ceil(arc[-1] / spacing)) + 1)
        ss = np.linspace(0.0, arc[-1], count)
        return np.column_stack((PchipInterpolator(arc, pts[:, 0])(ss),
                                PchipInterpolator(arc, pts[:, 1])(ss)))
    return resample(pts, spacing)


def load_path_csv(filename, spacing=0.05, smooth=False):
    """Load CSV with x,y columns; accepts an optional text header."""
    try:
        data = np.genfromtxt(filename, delimiter=",", comments="#", dtype=float,
                             invalid_raise=False)
    except OSError as exc:
        raise FileNotFoundError(f"CSV-Datei nicht lesbar: {filename}") from exc
    if data.ndim == 1:
        data = data.reshape(1, -1)
    if data.shape[1] < 2:
        raise ValueError("CSV muss mindestens zwei Spalten (x,y) enthalten.")
    return path_from_waypoints(data[:, :2], smooth=smooth, spacing=spacing)


def make_path(name="s_curve", length=8.0, amplitude=0.8, wave=5.0,
              seed=7, n_points=8, spacing=0.05):
    """Small set of reproducible test paths; project runs should use --csv."""
    if name == "straight":
        raw = np.array([[0, 0], [length, 0]], dtype=float)
    elif name == "s_curve":
        x = np.linspace(0.0, length, 250)
        raw = np.column_stack((x, amplitude * np.sin(2 * np.pi * x / wave)))
    elif name == "circle":
        t = np.linspace(0, 2 * np.pi, 400)
        raw = np.column_stack((2.0 * np.cos(t), 2.0 * np.sin(t)))
    elif name == "slalom":
        x = np.linspace(0.0, length, 400)
        raw = np.column_stack((x, amplitude * np.sin(2 * np.pi * x / 2.8)))
    elif name == "random":
        rng = np.random.default_rng(seed)
        pts = [np.array([0.0, 0.0])]
        heading = 0.0
        for _ in range(max(2, n_points) - 1):
            heading += np.deg2rad(rng.uniform(-45.0, 45.0))
            step = rng.uniform(1.0, 2.0)
            pts.append(pts[-1] + step * np.array([np.cos(heading), np.sin(heading)]))
        raw = np.asarray(pts)
    else:
        raise ValueError(f"Unbekannter Testpfad: {name}")
    return resample(raw, spacing)


def cross_track_error(path, position):
    """Minimum Euclidean distance to sampled reference path [m]."""
    return float(np.min(np.linalg.norm(np.asarray(path)[:, :2] - np.asarray(position)[:2], axis=1)))


# ---------------------------------------------------------------------------
# 2. MPC controller (same public class name for project compatibility)
# ---------------------------------------------------------------------------

class MPCController:
    """Receding-horizon path tracker. State is [x, y, yaw], controls [v, w]."""

    def __init__(self, cfg: Optional[MPCConfig] = None):
        self.cfg = cfg or MPCConfig()
        self.path = None
        self.s = None
        self.kappa = None
        self.v_profile = None
        self.progress_index = 0
        self.last_solution = None
        self.last_control = np.zeros(2, dtype=float)

    def set_path(self, points):
        """Set/update the reference path received from the planner/ML module."""
        pts = _as_path(points)
        if len(pts) < 3:
            pts = resample(pts, self.cfg.path_spacing)
        d = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        self.path = pts
        self.s = np.r_[0.0, np.cumsum(d)]
        self.progress_index = 0
        self.last_solution = None
        self.last_control[:] = 0.0

        # Heading and curvature from path geometry
        seg_yaw = np.unwrap(np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0])))
        yaw = np.empty(len(pts), dtype=float)
        yaw[0], yaw[-1] = seg_yaw[0], seg_yaw[-1]
        if len(pts) > 2:
            yaw[1:-1] = 0.5 * (seg_yaw[:-1] + seg_yaw[1:])
        kappa = np.zeros(len(pts), dtype=float)
        if len(pts) > 2:
            ds_mid = 0.5 * (d[:-1] + d[1:])
            kappa[1:-1] = np.diff(seg_yaw) / np.maximum(ds_mid, 1e-6)
            # modest moving-average smoothing, without changing path coordinates
            win = min( nine := 9, len(kappa) if len(kappa) % 2 else len(kappa) - 1 )
            if win >= 3:
                pad = win // 2
                kappa = np.convolve(np.pad(kappa, (pad, pad), mode="edge"),
                                    np.ones(win) / win, mode="valid")
        self.kappa = kappa

        # Curvature-based speed profile, then backward braking and forward accel
        abs_k = np.maximum(np.abs(kappa), 1e-3)
        v_curve = np.sqrt(self.cfg.max_lat_acc / abs_k)
        v_yaw = self.cfg.max_w / abs_k
        v = np.minimum.reduce((np.full(len(pts), self.cfg.max_v), v_curve, v_yaw))
        v = np.maximum(v, min(self.cfg.start_speed, self.cfg.max_v))
        v[-1] = 0.0
        for i in range(len(v) - 2, -1, -1):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * self.cfg.max_dec * d[i]))
        v[0] = min(v[0], self.cfg.start_speed)
        for i in range(1, len(v)):
            v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2 * self.cfg.max_acc * d[i - 1]))
        self.v_profile = v

    @staticmethod
    def predict(state, v, w, dt):
        """Controller's nominal unicycle model."""
        x, y, yaw = np.asarray(state, dtype=float)
        mid = yaw + 0.5 * w * dt
        return np.array([x + v * np.cos(mid) * dt,
                         y + v * np.sin(mid) * dt,
                         wrap_angle(yaw + w * dt)], dtype=float)

    def _nearest_progress(self, state):
        lo = max(0, self.progress_index - 2)
        hi = min(len(self.path), self.progress_index + self.cfg.search_window)
        idx = lo + int(np.argmin(np.linalg.norm(self.path[lo:hi] - state[:2], axis=1)))
        self.progress_index = max(self.progress_index, idx)
        return self.progress_index

    def sample_path(self, arc_length):
        arc_length = float(np.clip(arc_length, 0.0, self.s[-1]))
        i = int(np.clip(np.searchsorted(self.s, arc_length, side="right") - 1,
                        0, len(self.path) - 2))
        ds = max(self.s[i + 1] - self.s[i], 1e-9)
        ratio = (arc_length - self.s[i]) / ds
        point = self.path[i] + ratio * (self.path[i + 1] - self.path[i])
        yaw = np.arctan2(self.path[i + 1, 1] - self.path[i, 1],
                         self.path[i + 1, 0] - self.path[i, 0])
        return point, yaw

    def build_reference(self, state):
        idx = self._nearest_progress(state)
        arc = self.s[idx]
        remaining = max(0.0, self.s[-1] - arc)
        refs = []
        current_v = max(0.0, self.last_control[0])
        for k in range(self.cfg.N):
            target_v = float(np.interp(arc, self.s, self.v_profile))
            reachable_v = current_v + self.cfg.max_acc * self.cfg.dt
            v_ref = min(target_v, reachable_v)
            # Do not force a positive speed near the goal: braking profile wins.
            arc = min(arc + v_ref * self.cfg.dt, self.s[-1])
            point, yaw = self.sample_path(arc)
            v_at_point = float(np.interp(arc, self.s, self.v_profile))
            refs.append([point[0], point[1], yaw, v_at_point])
            current_v = v_ref
        return np.asarray(refs, dtype=float), remaining

    def objective(self, flat_controls, state, reference):
        c = self.cfg
        controls = np.asarray(flat_controls).reshape(c.N, 2)
        predicted = np.asarray(state, dtype=float).copy()
        previous = self.last_control.copy()
        cost = 0.0
        for k, (v, w) in enumerate(controls):
            predicted = self.predict(predicted, v, w, c.dt)
            ref = reference[k]
            e_xy = predicted[:2] - ref[:2]
            e_yaw = wrap_angle(predicted[2] - ref[2])
            cost += (c.Q_position * float(e_xy @ e_xy)
                     + c.Q_heading * float(e_yaw ** 2)
                     + c.Q_velocity * float((v - ref[3]) ** 2)
                     + c.R_control * float(np.array([v, w]) @ np.array([v, w]))
                     + c.R_delta_control * float((np.array([v, w]) - previous) @
                                                  (np.array([v, w]) - previous)))
            previous = np.array([v, w])
        terminal_error = predicted[:2] - reference[-1, :2]
        cost += c.Q_terminal * float(terminal_error @ terminal_error)
        return float(cost)

    def rollout(self, state, controls):
        states = [np.asarray(state, dtype=float).copy()]
        current = states[0].copy()
        for v, w in np.asarray(controls).reshape(self.cfg.N, 2):
            current = self.predict(current, v, w, self.cfg.dt)
            states.append(current.copy())
        return np.asarray(states)

    def solve(self, measured_state):
        """Return (first [v,w], predicted states, reference, remaining, success)."""
        if self.path is None:
            raise RuntimeError("Vor solve() muss set_path(points) aufgerufen werden.")
        c = self.cfg
        state = np.asarray(measured_state, dtype=float).copy()
        if state.shape != (3,) or not np.all(np.isfinite(state)):
            raise ValueError("Pose muss [x, y, yaw] mit drei endlichen Werten sein.")

        # Simple delay compensation: extrapolate with last applied command.
        if c.latency > 0:
            state = self.predict(state, self.last_control[0], self.last_control[1], c.latency)
        reference, remaining = self.build_reference(state)

        if self.last_solution is None:
            guess = np.zeros((c.N, 2), dtype=float)
            guess[:, 0] = min(c.start_speed, c.max_v)
        else:
            guess = np.vstack((self.last_solution[1:], self.last_solution[-1:]))

        # Build a feasible warm start by clipping sequentially. The bounds
        # below keep each horizon command close to this feasible warm start.
        feasible = guess.copy()
        prev = self.last_control.copy()
        for k in range(c.N):
            feasible[k, 0] = np.clip(feasible[k, 0],
                                     max(0.0, prev[0] - c.acc_limit_v * c.dt),
                                     min(c.max_v, prev[0] + c.acc_limit_v * c.dt))
            feasible[k, 1] = np.clip(feasible[k, 1],
                                     max(-c.max_w, prev[1] - c.acc_limit_w * c.dt),
                                     min(c.max_w, prev[1] + c.acc_limit_w * c.dt))
            prev = feasible[k]
        bounds = []
        prev = self.last_control.copy()
        for k in range(c.N):
            bounds.extend([(max(0.0, prev[0] - c.acc_limit_v * c.dt),
                            min(c.max_v, prev[0] + c.acc_limit_v * c.dt)),
                           (max(-c.max_w, prev[1] - c.acc_limit_w * c.dt),
                            min(c.max_w, prev[1] + c.acc_limit_w * c.dt))])
            prev = feasible[k]

        result = minimize(self.objective, feasible.ravel(), args=(state, reference),
                          method="SLSQP", bounds=bounds,
                          options={"maxiter": c.maxiter, "ftol": 2e-3, "disp": False})
        candidate = result.x.reshape(c.N, 2) if np.all(np.isfinite(result.x)) else feasible
        if (not result.success and
                self.objective(candidate.ravel(), state, reference) >
                self.objective(feasible.ravel(), state, reference)):
            candidate = feasible
        command = candidate[0].copy()
        self.last_solution = candidate.copy()
        self.last_control = command.copy()
        return command, self.rollout(state, candidate), reference, remaining, bool(result.success)


# ---------------------------------------------------------------------------
# 3. Imperfect simulated Scout Mini
# ---------------------------------------------------------------------------

class SimulatedRobot:
    """Simple skid-steer approximation with delay, lag, slip and sensor noise."""

    def __init__(self, state, cfg: Optional[SimConfig] = None):
        self.cfg = cfg or SimConfig()
        self.state = np.asarray(state, dtype=float).copy()  # true [x,y,yaw]
        self.v = 0.0
        self.w = 0.0
        self.rng = np.random.default_rng(self.cfg.seed)
        delay_steps = max(0, int(round(self.cfg.latency / self.cfg.dt)))
        self.command_queue = deque([(0.0, 0.0)] * delay_steps)

    def step(self, v_cmd, w_cmd):
        c = self.cfg
        self.command_queue.append((float(v_cmd), float(w_cmd)))
        v_target, w_target = self.command_queue.popleft() if self.command_queue else (v_cmd, w_cmd)
        # Integrate smaller internal steps for numerical stability.
        substeps = 10
        h = c.dt / substeps
        for _ in range(substeps):
            dv = np.clip((v_target - self.v) * h / max(c.tau_v, 1e-4),
                         -c.acc_limit_v * h, c.acc_limit_v * h)
            dw = np.clip((w_target - self.w) * h / max(c.tau_w, 1e-4),
                         -c.acc_limit_w * h, c.acc_limit_w * h)
            self.v = float(np.clip(self.v + dv, 0.0, ROBOT.max_speed_hw))
            self.w = float(np.clip(self.w + dw, -2.0, 2.0))
            yaw_rate = c.yaw_gain * self.w
            lateral_velocity = -c.lateral_slip * self.v * yaw_rate
            x, y, yaw = self.state
            self.state = np.array([
                x + (self.v * np.cos(yaw) - lateral_velocity * np.sin(yaw)) * h,
                y + (self.v * np.sin(yaw) + lateral_velocity * np.cos(yaw)) * h,
                wrap_angle(yaw + yaw_rate * h)], dtype=float)

    def measure(self):
        measured = self.state.copy()
        measured[:2] += self.rng.normal(0.0, self.cfg.position_noise, size=2)
        measured[2] = wrap_angle(measured[2] + self.rng.normal(0.0, self.cfg.yaw_noise))
        return measured

    def read(self):
        """Compatible with the simple read() interface used in robot adapters."""
        return float(self.v), float(self.w)


# ---------------------------------------------------------------------------
# 4. Simulation runner and logs
# ---------------------------------------------------------------------------

class Simulation:
    def __init__(self, path, mpc_cfg=None, sim_cfg=None, start_offset=0.25,
                 start_yaw_error_deg=8.0):
        self.path = _as_path(path)
        self.mpc_cfg = mpc_cfg or MPCConfig()
        self.sim_cfg = sim_cfg or SimConfig(dt=self.mpc_cfg.control_dt,
                                            latency=self.mpc_cfg.latency)
        self.controller = MPCController(self.mpc_cfg)
        self.controller.set_path(self.path)
        self.ctrl = self.controller  # backwards-compatible alias

        first_direction = self.path[1] - self.path[0]
        path_yaw = float(np.arctan2(first_direction[1], first_direction[0]))
        normal = np.array([-np.sin(path_yaw), np.cos(path_yaw)])
        start_xy = self.path[0] + float(start_offset) * normal
        start_yaw = wrap_angle(path_yaw + np.deg2rad(start_yaw_error_deg))
        self.robot = SimulatedRobot([start_xy[0], start_xy[1], start_yaw], self.sim_cfg)
        self.t = 0.0
        self.done = False
        self.max_time = max(60.0, self.controller.s[-1] / max(0.1, self.mpc_cfg.max_v) * 4.0)
        self.prediction = np.tile(self.robot.state, (self.mpc_cfg.N + 1, 1))
        self.reference = np.zeros((self.mpc_cfg.N, 4))
        self.log = {key: [] for key in (
            "t", "x", "y", "yaw", "v", "w", "v_cmd", "w_cmd",
            "v_ref", "cross_track_error", "solve_ms", "solver_ok")}

    def step(self):
        if self.done:
            return False
        measured_pose = self.robot.measure()
        t0 = time.perf_counter()
        command, predicted, reference, remaining, solver_ok = self.controller.solve(measured_pose)
        solve_ms = (time.perf_counter() - t0) * 1000.0

        self.robot.step(command[0], command[1])
        true = self.robot.state.copy()
        self.prediction = predicted
        self.reference = reference
        self.log["t"].append(self.t)
        self.log["x"].append(true[0])
        self.log["y"].append(true[1])
        self.log["yaw"].append(true[2])
        self.log["v"].append(self.robot.v)
        self.log["w"].append(self.robot.w)
        self.log["v_cmd"].append(command[0])
        self.log["w_cmd"].append(command[1])
        self.log["v_ref"].append(reference[0, 3])
        self.log["cross_track_error"].append(cross_track_error(self.path, true[:2]))
        self.log["solve_ms"].append(solve_ms)
        self.log["solver_ok"].append(int(solver_ok))
        self.t += self.sim_cfg.dt

        goal_distance = float(np.linalg.norm(true[:2] - self.path[-1]))
        if (remaining <= self.mpc_cfg.goal_tolerance and
                goal_distance <= max(0.25, self.mpc_cfg.goal_tolerance * 2.0) and
                self.robot.v < 0.12):
            self.done = True
        elif self.t >= self.max_time:
            self.done = True
        return not self.done

    def run(self, max_steps=None):
        steps = 0
        while not self.done and (max_steps is None or steps < max_steps):
            self.step()
            steps += 1
        return self.log_arrays()

    def log_arrays(self):
        return {key: np.asarray(values) for key, values in self.log.items()}


def save_log_csv(simulation: Simulation, filename):
    log = simulation.log_arrays()
    keys = list(log)
    with open(filename, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(keys)
        if len(log["t"]):
            writer.writerows(zip(*(log[k] for k in keys)))


def print_summary(simulation: Simulation):
    log = simulation.log_arrays()
    if not len(log["t"]):
        print("Keine Simulationsdaten vorhanden.")
        return
    err = log["cross_track_error"]
    solve = log["solve_ms"]
    print("\n--- Simulationsergebnis ---")
    print(f"Simulationszeit:       {log['t'][-1]:.1f} s")
    print(f"Mittlere Geschwindigkeit: {np.mean(log['v']):.3f} m/s")
    print(f"Mittlerer Querfehler:  {np.mean(err):.3f} m")
    print(f"Maximaler Querfehler:  {np.max(err):.3f} m")
    print(f"MPC-Rechenzeit:        Ø {np.mean(solve):.2f} ms, max {np.max(solve):.2f} ms")
    print(f"Solver erfolgreich:    {100*np.mean(log['solver_ok']):.1f} % der Schritte")
    print(f"Endposition:           x={log['x'][-1]:.2f}, y={log['y'][-1]:.2f} m")


def plot_results(simulation: Simulation, filename=None, show=True):
    import matplotlib.pyplot as plt
    log = simulation.log_arrays()
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    ax_path, ax_vel = axes[0]
    ax_err, ax_time = axes[1]

    ax_path.plot(simulation.path[:, 0], simulation.path[:, 1], "b--", label="Referenzpfad")
    if len(log["t"]):
        ax_path.plot(log["x"], log["y"], "r", label="Roboterbahn")
        ax_path.plot(log["x"][0], log["y"][0], "go", label="Start")
        ax_path.plot(log["x"][-1], log["y"][-1], "kx", label="Ende")
    ax_path.set_title("Pfadverfolgung")
    ax_path.set_xlabel("x [m]")
    ax_path.set_ylabel("y [m]")
    ax_path.axis("equal")
    ax_path.grid(True)
    ax_path.legend()

    if len(log["t"]):
        ax_vel.plot(log["t"], log["v"], label="v Ist")
        ax_vel.plot(log["t"], log["v_ref"], "--", label="v Soll")
        ax_vel.plot(log["t"], log["w"], label="ω Ist [rad/s]")
    ax_vel.set_title("Geschwindigkeiten")
    ax_vel.set_xlabel("Zeit [s]")
    ax_vel.grid(True)
    ax_vel.legend()

    if len(log["t"]):
        ax_err.plot(log["t"], log["cross_track_error"], label="Querfehler")
    ax_err.set_title("Querabweichung")
    ax_err.set_xlabel("Zeit [s]")
    ax_err.set_ylabel("Fehler [m]")
    ax_err.grid(True)
    ax_err.legend()

    if len(log["t"]):
        ax_time.plot(log["t"], log["solve_ms"], label="MPC-Rechenzeit")
        ax_time.axhline(simulation.mpc_cfg.control_dt * 1000.0,
                        linestyle="--", label="Regelperiode")
    ax_time.set_title("Rechenzeit des Optimierers")
    ax_time.set_xlabel("Zeit [s]")
    ax_time.set_ylabel("Zeit [ms]")
    ax_time.grid(True)
    ax_time.legend()

    fig.suptitle("MPC-Pfadverfolgung – AgileX Scout Mini (Simulation)")
    fig.tight_layout()
    if filename:
        fig.savefig(filename, dpi=150)
        print(f"Plot gespeichert: {filename}")
    if show:
        plt.show()
    else:
        plt.close(fig)


# ---------------------------------------------------------------------------
# 5. CLI
# ---------------------------------------------------------------------------

def parse_args():
    parser = argparse.ArgumentParser(description="MPC-Simulation für AgileX Scout Mini")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--csv", type=str, help="Externe Trajektorie als CSV (Spalten x,y in m)")
    source.add_argument("--path", choices=["straight", "s_curve", "circle", "slalom", "random"],
                        default="s_curve", help="Testpfad, falls keine CSV angegeben ist")
    parser.add_argument("--smooth-csv", action="store_true",
                        help="CSV-Pfad mit PCHIP glätten (standardmäßig bleibt er unverändert)")
    parser.add_argument("--vmax", type=float, default=0.50, help="Max. Geschwindigkeit [m/s]")
    parser.add_argument("--wmax", type=float, default=0.80, help="Max. Drehrate [rad/s]")
    parser.add_argument("--offset", type=float, default=0.25,
                        help="Seitlicher Startversatz zum Pfad [m]; 0 startet auf dem Pfad")
    parser.add_argument("--yaw-error", type=float, default=8.0,
                        help="Anfänglicher Orientierungsfehler [Grad]")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--ideal", action="store_true", help="Idealer Roboter ohne Störungen")
    parser.add_argument("--latency", type=float, default=0.08, help="Simulierte Befehlslatenz [s]")
    parser.add_argument("--yaw-gain", type=float, default=0.90,
                        help="Simulierter Drehfaktor des Skid-Steering")
    parser.add_argument("--noise", type=float, default=0.005,
                        help="Positionsmessrauschen [m]")
    parser.add_argument("--log", default="mpc_simulation_log.csv", help="Ausgabe-CSV für Messdaten")
    parser.add_argument("--plot", default="mpc_simulation_result.png", help="Plot-Datei")
    parser.add_argument("--no-gui", action="store_true", help="Plot speichern, nicht anzeigen")
    parser.add_argument("--max-time", type=float, default=None, help="Maximale Simulationszeit [s]")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.vmax <= 0 or args.vmax > ROBOT.max_speed_hw:
        raise SystemExit(f"--vmax muss zwischen 0 und {ROBOT.max_speed_hw} m/s liegen.")
    if args.wmax <= 0 or args.latency < 0:
        raise SystemExit("--wmax muss positiv und --latency darf nicht negativ sein.")

    if args.csv:
        path = load_path_csv(args.csv, smooth=args.smooth_csv)
        print(f"Externe Trajektorie geladen: {args.csv} ({len(path)} Punkte)")
    else:
        path = make_path(args.path, seed=args.seed)
        print(f"Testpfad erzeugt: {args.path} ({len(path)} Punkte)")

    mpc_cfg = MPCConfig(max_v=args.vmax, max_w=args.wmax, latency=args.latency)
    if args.ideal:
        sim_cfg = SimConfig(dt=mpc_cfg.control_dt, tau_v=0.02, tau_w=0.02,
                            acc_limit_v=100.0, acc_limit_w=100.0, latency=0.0,
                            yaw_gain=1.0, lateral_slip=0.0,
                            position_noise=0.0, yaw_noise=0.0, seed=args.seed)
        mpc_cfg.latency = 0.0
    else:
        sim_cfg = SimConfig(dt=mpc_cfg.control_dt, latency=args.latency,
                            yaw_gain=args.yaw_gain, position_noise=args.noise,
                            seed=args.seed)

    simulation = Simulation(path, mpc_cfg, sim_cfg,
                            start_offset=args.offset,
                            start_yaw_error_deg=args.yaw_error)
    if args.max_time is not None:
        simulation.max_time = max(0.1, args.max_time)

    print(f"Pfadlänge: {simulation.controller.s[-1]:.2f} m")
    print(f"MPC: N={mpc_cfg.N}, dt={mpc_cfg.dt:.2f} s, Regelperiode={mpc_cfg.control_dt:.2f} s")
    simulation.run()
    print_summary(simulation)
    save_log_csv(simulation, args.log)
    print(f"Messdaten gespeichert: {args.log}")
    plot_results(simulation, filename=args.plot, show=not args.no_gui)


if __name__ == "__main__":
    main()
