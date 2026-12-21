#!/usr/bin/env python3
"""
mpc_controller.py
Reiner MPC-Kern für den realen AgileX Scout Mini.
- Das kinematische Unicycle-Modell ist das Vorhersagemodell des MPC,
  keine Simulation des realen Roboters:)
- Der reale Zustand kommt ausschließlich aus ROS 2 /odom + TF.
- Stellgrößen sind v [m/s] und omega [rad/s].
- /cmd_vel wird als Twist veröffentlicht. Die Umrechnung auf die
  linken/rechten Antriebe übernimmt der Scout-Treiber.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Optional, Sequence
import numpy as np
from scipy.optimize import minimize
def wrap_angle(angle):# es sollte hier der bereich zwischen pi und -pi liegen
    return (np.asarray(angle) + np.pi) % (2.0 * np.pi) - np.pi


def as_path(points: Sequence[Sequence[float]]) -> np.ndarray:
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] < 2:
        raise ValueError("Pfad muss ein Nx2-Array mit x,y-Koordinaten sein.")
    pts = pts[:, :2]
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) < 2:
        raise ValueError("Der Pfad benötigt mindestens zwei gültige Punkte.")
    keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-5]
    pts = pts[keep]
    if len(pts) < 2:
        raise ValueError("Der Pfad enthält keine ausreichende Strecke.")
    return pts


def resample_path(points, spacing: float = 0.05) -> np.ndarray:
    if spacing <= 0:
        raise ValueError("Pfadabstand muss positiv sein.")
    pts = as_path(points)
    ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(ds)]
    samples = np.arange(0.0, arc[-1], spacing)
    samples = np.r_[samples, arc[-1]]
    return np.column_stack((
        np.interp(samples, arc, pts[:, 0]),
        np.interp(samples, arc, pts[:, 1]),
    ))


def load_path_csv(filename: str, spacing: float = 0.05,
                  smooth: bool = False) -> np.ndarray:
    try:
        data = np.genfromtxt(filename, delimiter=",", comments="#",
                             dtype=float, invalid_raise=False)
    except OSError as exc:
        raise FileNotFoundError(f"CSV-Datei nicht lesbar: {filename}") from exc
    if data.ndim == 1:
        data = data.reshape(1, -1)
    if data.shape[1] < 2:
        raise ValueError("CSV benötigt mindestens die Spalten x,y.")
    pts = data[:, :2]
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    pts = as_path(pts)
    if smooth and len(pts) >= 3:
        from scipy.interpolate import PchipInterpolator
        ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        arc = np.r_[0.0, np.cumsum(ds)]
        count = max(3, int(np.ceil(arc[-1] / spacing)) + 1)
        ss = np.linspace(0.0, arc[-1], count)
        pts = np.column_stack((
            PchipInterpolator(arc, pts[:, 0])(ss),
            PchipInterpolator(arc, pts[:, 1])(ss),
        ))
    return resample_path(pts, spacing)


def make_path(name: str = "straight", length: float = 4.0,
              amplitude: float = 0.5, wave: float = 4.0,
              spacing: float = 0.05) -> np.ndarray:
    if length <= 0:
        raise ValueError("Streckenlänge muss positiv sein.")
    if name == "straight":
        raw = np.array([[0.0, 0.0], [length, 0.0]])
    elif name == "curve":
        x = np.linspace(0.0, length, 300)
        y = amplitude * (1.0 - np.cos(np.pi * x / length))
        raw = np.column_stack((x, y))
    elif name == "s_curve":
        if wave <= 0:
            raise ValueError("wave muss positiv sein.")
        x = np.linspace(0.0, length, 400)
        y = amplitude * np.sin(2.0 * np.pi * x / wave)
        raw = np.column_stack((x, y))
    elif name == "slalom":
        x = np.linspace(0.0, length, 500)
        y = amplitude * np.sin(2.0 * np.pi * x / max(1.0, wave / 2.0))
        raw = np.column_stack((x, y))
    else:
        raise ValueError(f"Unbekannter Pfadtyp: {name}")
    return resample_path(raw, spacing)


def nearest_path_distance(path: np.ndarray, position) -> float:
    return float(np.min(np.linalg.norm(path - np.asarray(position)[:2], axis=1)))


@dataclass
class MPCConfig:
    control_dt: float = 0.10
    dt: float = 0.15
    horizon: int = 12

    max_v: float = 0.20
    max_w: float = 0.45
    max_acc: float = 0.30
    max_dec: float = 0.40
    max_lat_acc: float = 0.25
    acc_limit_v: float = 0.35
    acc_limit_w: float = 0.80

    q_position: float = 22.0
    q_heading: float = 4.0
    q_velocity: float = 0.8
    r_control: float = 0.15
    r_delta: float = 0.8
    q_terminal: float = 35.0

    latency: float = 0.0
    search_window: int = 120
    maxiter: int = 40
    path_spacing: float = 0.05
    goal_tolerance: float = 0.12
    start_speed: float = 0.08


class MPCController:
    """
    Receding-horizon MPC.
    Zustand: [x, y, yaw], Eingänge: [v, omega].
    Das Modell sagt die Bewegung voraus; es simuliert keinen Roboter.
    """

    def __init__(self, cfg: Optional[MPCConfig] = None):
        self.cfg = cfg or MPCConfig()
        self.path = None
        self.s = None
        self.curvature = None
        self.speed_profile = None
        self.progress_index = 0
        self.last_solution = None
        self.last_control = np.zeros(2, dtype=float)

    @staticmethod
    def predict(state, v, omega, dt):
        x, y, yaw = np.asarray(state, dtype=float)
        yaw_mid = yaw + 0.5 * omega * dt
        return np.array([
            x + v * np.cos(yaw_mid) * dt,
            y + v * np.sin(yaw_mid) * dt,
            wrap_angle(yaw + omega * dt),
        ], dtype=float)
    def set_path(self, points, preserve_control: bool = False):
        pts = resample_path(points, self.cfg.path_spacing)
        if len(pts) < 3:
            raise ValueError("Der resampelte Pfad hat zu wenige Punkte.")
        ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        self.path = pts
        self.s = np.r_[0.0, np.cumsum(ds)]
        self.progress_index = 0
        if not preserve_control:
            self.last_solution = None
            self.last_control[:] = 0.0

        seg_yaw = np.unwrap(np.arctan2(np.diff(pts[:, 1]),
                                       np.diff(pts[:, 0])))
        kappa = np.zeros(len(pts), dtype=float)
        if len(pts) > 2:
            ds_mid = 0.5 * (ds[:-1] + ds[1:])
            kappa[1:-1] = np.diff(seg_yaw) / np.maximum(ds_mid, 1e-6)
            win = min(9, len(kappa) if len(kappa) % 2 else len(kappa) - 1)
            if win >= 3:
                pad = win // 2
                kappa = np.convolve(
                    np.pad(kappa, (pad, pad), mode="edge"),
                    np.ones(win) / win, mode="valid"
                )
        self.curvature = kappa

        abs_k = np.maximum(np.abs(kappa), 1e-3)
        v_curve = np.sqrt(self.cfg.max_lat_acc / abs_k)
        v_yaw = self.cfg.max_w / abs_k
        v_profile = np.minimum.reduce((
            np.full(len(pts), self.cfg.max_v), v_curve, v_yaw
        ))
        v_profile = np.maximum(v_profile, min(self.cfg.start_speed,
                                               self.cfg.max_v))
        v_profile[-1] = 0.0

        for i in range(len(v_profile) - 2, -1, -1):
            v_profile[i] = min(
                v_profile[i],
                np.sqrt(v_profile[i + 1] ** 2 + 2.0 * self.cfg.max_dec * ds[i])
            )
        v_profile[0] = min(v_profile[0], self.cfg.start_speed)
        for i in range(1, len(v_profile)):
            v_profile[i] = min(
                v_profile[i],
                np.sqrt(v_profile[i - 1] ** 2 + 2.0 * self.cfg.max_acc * ds[i - 1])
            )
        self.speed_profile = v_profile

    def _nearest_progress(self, state):
        lo = max(0, self.progress_index - 3)
        hi = min(len(self.path), self.progress_index + self.cfg.search_window)
        idx = lo + int(np.argmin(np.linalg.norm(
            self.path[lo:hi] - np.asarray(state[:2]), axis=1
        )))
        self.progress_index = max(self.progress_index, idx)
        return self.progress_index

    def sample_path(self, arc):
        arc = float(np.clip(arc, 0.0, self.s[-1]))
        i = int(np.clip(np.searchsorted(self.s, arc, side="right") - 1,
                        0, len(self.path) - 2))
        ds = max(self.s[i + 1] - self.s[i], 1e-9)
        ratio = (arc - self.s[i]) / ds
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
        for _ in range(self.cfg.horizon):
            target_v = float(np.interp(arc, self.s, self.speed_profile))
            reachable_v = current_v + self.cfg.max_acc * self.cfg.dt
            v_ref = min(target_v, reachable_v)
            arc = min(arc + v_ref * self.cfg.dt, self.s[-1])
            point, yaw = self.sample_path(arc)
            v_at_point = float(np.interp(arc, self.s, self.speed_profile))
            refs.append([point[0], point[1], yaw, v_at_point])
            current_v = v_ref
        return np.asarray(refs, dtype=float), remaining

    def objective(self, flat_controls, state, reference):
        c = self.cfg
        controls = np.asarray(flat_controls).reshape(c.horizon, 2)
        predicted = np.asarray(state, dtype=float).copy()
        previous = self.last_control.copy()
        cost = 0.0
        for k, (v, omega) in enumerate(controls):
            predicted = self.predict(predicted, v, omega, c.dt)
            ref = reference[k]
            e_xy = predicted[:2] - ref[:2]
            e_yaw = wrap_angle(predicted[2] - ref[2])
            u = np.array([v, omega])
            du = u - previous
            cost += (
                c.q_position * float(e_xy @ e_xy)
                + c.q_heading * float(e_yaw ** 2)
                + c.q_velocity * float((v - ref[3]) ** 2)
                + c.r_control * float(u @ u)
                + c.r_delta * float(du @ du)
            )
            previous = u
        terminal_error = predicted[:2] - reference[-1, :2]
        cost += c.q_terminal * float(terminal_error @ terminal_error)
        return float(cost)

    def rollout(self, state, controls):
        states = [np.asarray(state, dtype=float).copy()]
        current = states[0].copy()
        for v, omega in np.asarray(controls).reshape(self.cfg.horizon, 2):
            current = self.predict(current, v, omega, self.cfg.dt)
            states.append(current.copy())
        return np.asarray(states)

    def solve(self, measured_state):
        if self.path is None:
            raise RuntimeError("Zuerst set_path(points) aufrufen.")
        state = np.asarray(measured_state, dtype=float).copy()
        if state.shape != (3,) or not np.all(np.isfinite(state)):
            raise ValueError("Pose muss [x, y, yaw] enthalten.")
        c = self.cfg
        if c.latency > 0.0:
            state = self.predict(state, self.last_control[0],
                                 self.last_control[1], c.latency)
        reference, remaining = self.build_reference(state)

        if self.last_solution is None:
            guess = np.zeros((c.horizon, 2), dtype=float)
            guess[:, 0] = min(c.start_speed, c.max_v)
        else:
            guess = np.vstack((self.last_solution[1:],
                               self.last_solution[-1:]))

        feasible = guess.copy()
        previous = self.last_control.copy()
        bounds = []
        for k in range(c.horizon):
            lo_v = max(0.0, previous[0] - c.acc_limit_v * c.dt)
            hi_v = min(c.max_v, previous[0] + c.acc_limit_v * c.dt)
            lo_w = max(-c.max_w, previous[1] - c.acc_limit_w * c.dt)
            hi_w = min(c.max_w, previous[1] + c.acc_limit_w * c.dt)
            feasible[k, 0] = np.clip(feasible[k, 0], lo_v, hi_v)
            feasible[k, 1] = np.clip(feasible[k, 1], lo_w, hi_w)
            bounds.extend([(lo_v, hi_v), (lo_w, hi_w)])
            previous = feasible[k]

        result = minimize(
            self.objective, feasible.ravel(), args=(state, reference),
            method="SLSQP", bounds=bounds,
            options={"maxiter": c.maxiter, "ftol": 1e-3, "disp": False}
        )
        candidate = (result.x.reshape(c.horizon, 2)
                     if result.x is not None and np.all(np.isfinite(result.x))
                     else feasible)
        if (not result.success and
                self.objective(candidate.ravel(), state, reference) >
                self.objective(feasible.ravel(), state, reference)):
            candidate = feasible

        command = candidate[0].copy()
        self.last_solution = candidate.copy()
        self.last_control = command.copy()
        predicted = self.rollout(state, candidate)
        return command, predicted, reference, remaining, bool(result.success)


def differential_side_speeds(v: float, omega: float,
                              track_width: float):
    """
    Kinematische Beziehung für linke/rechte Seite.
    Nur Diagnose/Modellprüfung: NICHT zusätzlich auf /cmd_vel anwenden.
    """
    if track_width <= 0:
        raise ValueError("track_width muss positiv sein.")
    v_left = v - 0.5 * track_width * omega
    v_right = v + 0.5 * track_width * omega
    return float(v_left), float(v_right)
