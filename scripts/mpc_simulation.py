"""
=====================================================================
MPC-Pfadfolgeregler – Simulation mit Bedienoberfläche (ohne ROS)
Roboter: AgileX Scout Mini (Skid-Steering, 4 Räder)
=====================================================================

WAS MACHT DIESE DATEI?
    Ein simulierter Roboter fährt einen Referenzpfad ab. Ein MPC-Regler
    (Model Predictive Control) berechnet alle 0,1 s die Geschwindigkeit v
    und die Drehrate w. Alles läuft live im Fenster, das du mit Knöpfen
    und Schiebereglern bedienst.

    Die Simulation ist absichtlich "unperfekt" (realistischer):
      - Antriebe reagieren verzögert und können nur begrenzt beschleunigen
      - Befehle kommen mit Totzeit (Latenz) beim Roboter an
      - Skid-Steering: Der Roboter dreht weniger als befohlen und rutscht
        in Kurven seitlich weg (der Regler weiß davon NICHTS)
      - Messrauschen auf Position und Ausrichtung

START (im Terminal, venv aktiv):
    python3 mpc_simulation.py                  # öffnet das Fenster mit Bedienung
    python3 mpc_simulation.py --autostart      # Fahrt beginnt sofort
    python3 mpc_simulation.py --save bild.png  # ohne Fenster, speichert nur ein PNG

BEDIENUNG IM FENSTER (unten):
    Start / Pause ... Fahrt starten oder anhalten
    Wiederholen ..... gleicher Weg, Roboter startet von vorn (mit den aktuellen
                      Reglereinstellungen der Schieberegler)
    Neuer Weg ....... würfelt einen neuen Zufallsweg (neuer Seed), wartet auf Start
    Pfad (Liste) .... Pfadtyp wählen: random, forest, warehouse, hairpin ...
    Seed ............ Zahl eintippen + Enter: immer derselbe Zufallsweg
    Realistisch ..... Häkchen: Rutschen, Rauschen, Totzeit an/aus
    Schieberegler ... Geschwindigkeit, Wegpunkte (Länge), Zackigkeit,
                      Hindernisse, Tempo der Wiedergabe.
                      Ändern der ersten vier gilt nach "Wiederholen" / "Neuer Weg".

AUFBAU DER DATEI  (mit Strg+F nach "=== 1." usw. suchen)
    === 1. KONFIGURATION    Alle Zahlen zum Einstellen (Roboter, Regler, Realismus)
    === 2. HILFSFUNKTIONEN  Winkel, Abstand zu Hindernissen
    === 3. PFADE            Zufallsweg, Testpfade, eigene Wegpunkte, Hindernisse
    === 4. MPC-REGLER       Der eigentliche Regler (Klasse MPCController)
    === 5. ROBOTER          Simulierter Roboter (Klasse SimulatedRobot)
    === 6. SIMULATION       Ein Durchlauf, Schritt für Schritt (Klasse Simulation)
    === 7. PLOT             Die 4 Diagramme (Klasse Plotter)
    === 8. BEDIENOBERFLÄCHE Knöpfe, Regler, Ablaufsteuerung (Klasse App)
    === 9. MAIN             Kommandozeile und Start

WO ÄNDERE ICH WAS?
    Roboter-Abmessungen ............ RobotSpec          (Abschnitt 1)
    Regler-Gewichte, Grenzen ....... MPCConfig          (Abschnitt 1)
    Realismus (Rutschen, Rauschen) . SimConfig          (Abschnitt 1)
    Neuen Testpfad einbauen ........ make_path()        (Abschnitt 3)
    Feste Hindernisse .............. OBSTACLE_SETS      (Abschnitt 3)
    Kostenfunktion des MPC ......... MPCController.objective (Abschnitt 4)
    Aussehen des Plots ............. Plotter            (Abschnitt 7)
    Knöpfe und Schieberegler ....... App._build_widgets (Abschnitt 8)

EIGENE PFADE:
    --waypoints "0,0; 3,0; 5,2; 3,4"     Wegpunkte (x,y) in Metern
    --csv mein_pfad.csv                  CSV mit Spalten x,y
    --obstacles "2,0.5,0.3; 6,1,0.4"     Hindernisse als x,y,Radius
    --no-smooth                          scharfe Ecken statt glattem Spline

WICHTIGE ANNAHMEN (bitte mit dem echten Roboter prüfen!):
    Beschleunigungsgrenzen, Totzeit, Rutsch-Faktor und Rauschen sind
    SCHÄTZWERTE, keine gemessenen Werte des Scout Mini. Messt sie am echten
    Roboter und tragt sie in SimConfig ein.
"""

import argparse
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
from scipy.optimize import minimize


# =====================================================================
# === 1. KONFIGURATION
# =====================================================================

@dataclass
class RobotSpec:
    """Abmessungen des AgileX Scout Mini (aus eurer Parametertabelle)."""
    length: float = 0.612       # m
    width: float = 0.580        # m
    max_speed_hw: float = 2.7   # m/s, Hardwarelimit ohne Last


ROBOT = RobotSpec()


@dataclass
class MPCConfig:
    """Einstellungen des Reglers."""
    # --- Vorhersagehorizont ---
    N: int = 10                 # Anzahl Schritte im Horizont
    dt: float = 0.15            # Länge eines Horizontschritts [s]  (N*dt = 1,5 s)
    control_dt: float = 0.1     # Regelperiode (wie oft der Regler läuft) [s]

    # --- Grenzen für die Sollwerte ---
    max_v: float = 1.2          # max. Geschwindigkeit [m/s]  (--vmax)
    max_w: float = 1.5          # max. Drehrate [rad/s]       (--wmax)
    min_speed: float = 0.15     # Mindestgeschwindigkeit im Profil [m/s]

    # --- Geschwindigkeitsprofil entlang des Pfads ---
    max_lat_acc: float = 1.0    # erlaubte Querbeschleunigung in Kurven [m/s²]
    max_acc: float = 0.8        # Beschleunigen auf gerader Strecke [m/s²]
    max_dec: float = 0.8        # Bremsen vor Kurven / am Ende [m/s²]

    # --- Beschleunigungsgrenzen der Befehle (Antrieb schafft nicht mehr) ---
    acc_limit_v: float = 1.5    # [m/s²]
    acc_limit_w: float = 4.0    # [rad/s²]

    # --- Gewichte der Kostenfunktion ---
    Q_position: float = 10.0    # Abweichung von der Bahn
    Q_heading: float = 2.0      # Abweichung der Ausrichtung
    Q_velocity: float = 1.0     # Abweichung von der Sollgeschwindigkeit
    R_control: float = 0.1      # Änderung der Befehle (glatte Fahrt)
    Q_terminal: float = 20.0    # Abweichung am Ende des Horizonts

    # --- Sonstiges ---
    latency: float = 0.1        # Totzeit, die der Regler ausgleicht [s]
    search_window: int = 120    # Pfadpunkte, in denen der nächste Punkt gesucht wird
    maxiter: int = 30           # max. Iterationen des Optimierers (SLSQP)


@dataclass
class SimConfig:
    """Realismus des simulierten Roboters (alles Schätzwerte!)."""
    dt: float = 0.1             # Simulationsschritt = Regelperiode [s]
    tau_v: float = 0.15         # Verzögerung Geschwindigkeit [s]
    tau_w: float = 0.10         # Verzögerung Drehrate [s]
    acc_limit_v: float = 1.5    # Beschleunigungsgrenze Antrieb [m/s²]
    acc_limit_w: float = 4.0    # Beschleunigungsgrenze Drehen [rad/s²]
    latency: float = 0.1        # Totzeit der Befehle [s]
    yaw_gain: float = 0.85      # Skid-Steering: tatsächliche / befohlene Drehrate
    lat_slip: float = 0.05      # seitliches Wegrutschen in Kurven [s]
    pos_noise: float = 0.01     # Messrauschen Position [m]
    yaw_noise: float = 0.01     # Messrauschen Ausrichtung [rad]
    seed: int = 0               # Zufallszahlen für das Rauschen


def ideal_sim_config():
    """Perfekter Roboter ohne Störungen (zum Vergleich: --ideal)."""
    return SimConfig(tau_v=0.02, tau_w=0.02, acc_limit_v=1e3, acc_limit_w=1e3,
                     latency=0.0, yaw_gain=1.0, lat_slip=0.0,
                     pos_noise=0.0, yaw_noise=0.0)


# =====================================================================
# === 2. HILFSFUNKTIONEN
# =====================================================================

def wrap_angle(angle):
    """Winkel auf [-pi, pi) bringen."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def footprint_clearance(state, obstacles):
    """Kleinster Abstand zwischen Roboter-Rechteck und den Hindernissen.
    Negativ bedeutet Kollision."""
    if not obstacles:
        return np.inf
    x, y, th = state
    c, s = np.cos(th), np.sin(th)
    best = np.inf
    for ox, oy, r in obstacles:
        dx, dy = ox - x, oy - y
        lx = c * dx + s * dy                 # Hindernis im Roboter-Koordinatensystem
        ly = -s * dx + c * dy
        cx = np.clip(lx, -ROBOT.length / 2, ROBOT.length / 2)
        cy = np.clip(ly, -ROBOT.width / 2, ROBOT.width / 2)
        best = min(best, np.hypot(lx - cx, ly - cy) - r)
    return float(best)


def cross_track_error(path, p):
    """Abstand des Roboters zum Referenzpfad (Querabweichung)."""
    return float(np.min(np.linalg.norm(path - p, axis=1)))


# =====================================================================
# === 3. PFADE
# =====================================================================

# Feste Hindernis-Parcours: Name -> (Wegpunkte, Hindernisse (x, y, Radius))
OBSTACLE_SETS = {
    'obstacle_course': (
        [[0, 0], [2, -0.8], [4, 0.8], [6, -0.8], [8, 0.8],
         [10, -0.8], [12, 0]],
        [(2, 0.5, 0.3), (4, -0.5, 0.3), (6, 0.5, 0.3),
         (8, -0.5, 0.3), (10, 0.5, 0.3)]),
    'warehouse': (
        [[0, 0], [4, 0], [4.8, 1.5], [4, 3], [1, 3], [0.2, 4.5],
         [1, 6], [5, 6], [6, 7.5], [5, 9], [1, 9]],
        [(2.5, 1.5, 0.6), (2.5, 4.5, 0.6), (3.0, 7.5, 0.6),
         (6.5, 4.0, 0.5), (6.5, 1.0, 0.5)]),
    'forest': (
        [[0, 0], [1.5, -1.0], [3, 0.5], [4.5, 1.8], [6, 0.2],
         [7.5, -1.2], [9, 0.4], [10.5, 1.6], [12, 0.5]],
        [(1.5, 0.3, 0.35), (3, -0.9, 0.3), (4.5, 0.4, 0.35),
         (6, 1.5, 0.3), (7.5, 0.1, 0.35), (9, -1.0, 0.3),
         (10.5, 0.3, 0.35), (12, 1.8, 0.3)]),
}


def random_waypoints(seed=1, n_points=12, step=(1.2, 2.4),
                     max_turn_deg=85.0, min_gap=1.0):
    """Zufälliger Weg: Schritt für Schritt mit zufälliger Länge und zufälliger
    Richtungsänderung. Kreuzt sich nicht selbst. Gleicher Seed = gleicher Weg."""
    rng = np.random.default_rng(seed)
    pts = [np.array([0.0, 0.0])]
    heading = 0.0
    tries = 0
    while len(pts) < n_points and tries < 5000:
        tries += 1
        h = heading + np.deg2rad(rng.uniform(-max_turn_deg, max_turn_deg))
        cand = pts[-1] + rng.uniform(*step) * np.array([np.cos(h), np.sin(h)])
        if any(np.linalg.norm(cand - p) < min_gap for p in pts[:-1]):
            continue
        pts.append(cand)
        heading = h
    return np.array(pts)


def random_obstacles(path, n, seed=1, clearance=0.55):
    """n zufällige Kreis-Hindernisse neben dem Pfad (nie auf dem Pfad)."""
    rng = np.random.default_rng(seed + 1000)
    obstacles = []
    tries = 0
    while len(obstacles) < n and tries < 5000:
        tries += 1
        i = int(rng.integers(5, len(path) - 5))
        d = path[i + 3] - path[i - 3]
        nrm = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-9)
        r = rng.uniform(0.2, 0.4)
        off = rng.choice([-1, 1]) * rng.uniform(r + clearance, r + 1.3)
        c = path[i] + off * nrm
        if np.min(np.linalg.norm(path - c, axis=1)) < r + clearance:
            continue
        if any(np.hypot(c[0] - ox, c[1] - oy) < r + orr + 0.8
               for ox, oy, orr in obstacles):
            continue
        obstacles.append((float(c[0]), float(c[1]), float(r)))
    return obstacles


def resample(pts, spacing=0.05):
    """Pfad gleichmäßig im Abstand `spacing` [m] neu abtasten."""
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    s_new = np.arange(0.0, s[-1], spacing)
    return np.column_stack((np.interp(s_new, s, pts[:, 0]),
                            np.interp(s_new, s, pts[:, 1])))


def path_from_waypoints(waypoints, smooth=True, spacing=0.05):
    """Wegpunkte [[x,y],...] -> glatter Pfad (PCHIP-Spline, überschwingt nicht).
    smooth=False: gerade Linien mit scharfen Ecken."""
    w = np.asarray(waypoints, float)
    if smooth and len(w) >= 3:
        from scipy.interpolate import PchipInterpolator
        d = np.linalg.norm(np.diff(w, axis=0), axis=1)
        s = np.concatenate(([0.0], np.cumsum(d)))
        sx, sy = PchipInterpolator(s, w[:, 0]), PchipInterpolator(s, w[:, 1])
        ss = np.arange(0.0, s[-1], spacing)
        return np.column_stack((sx(ss), sy(ss)))
    return resample(w, spacing)


def make_path(name, amp=1.5, wave=5.0, length=15.0, seed=1, n_points=12,
              spacing=0.05, max_turn=85.0):
    """Erzeugt einen Pfad (Nx2-Array, x/y in Metern).
    NEUEN PFAD EINBAUEN: einfach einen weiteren `elif name == '...'`-Block
    ergänzen, der ein Array `pts` mit den Spalten x,y liefert."""
    if name == 'random':
        pts = path_from_waypoints(random_waypoints(seed, n_points,
                                                   max_turn_deg=max_turn))
    elif name == 'sine':
        x = np.linspace(0.0, length, int(length * 60))
        pts = np.column_stack((x, amp * np.sin(2.0 * np.pi * x / wave)))
    elif name == 's_curve':
        x = np.linspace(0.0, 10.0, 400)
        pts = np.column_stack((x, 1.5 * np.sin(0.6 * x)))
    elif name == 'circle':
        t = np.linspace(0.0, 2.0 * np.pi, 500)
        pts = np.column_stack((2.0 * np.cos(t) - 2.0, 2.0 * np.sin(t)))
    elif name == 'eight':
        t = np.linspace(0.0, 2.0 * np.pi, 600)
        pts = np.column_stack((3.0 * np.sin(t), 1.5 * np.sin(2.0 * t)))
    elif name == 'lane_change':
        x = np.linspace(0.0, 12.0, 400)
        pts = np.column_stack((x, 1.5 / (1.0 + np.exp(-2.0 * (x - 6.0)))))
    elif name == 'square':
        pts = np.array([[0, 0], [4, 0], [4, 4], [0, 4], [0, 0]], float)
    elif name == 'slalom':
        x = np.linspace(0.0, 12.0, 600)
        pts = np.column_stack((x, np.sin(2.0 * np.pi * x / 3.0)))
    elif name == 'spiral':
        t = np.linspace(0.0, 4.0 * np.pi, 800)
        r = 0.6 + 0.25 * t
        pts = np.column_stack((r * np.cos(t), r * np.sin(t)))
    elif name == 'u_turn':
        pts = path_from_waypoints([[0, 0], [4, 0], [5.5, 0.8],
                                   [5.5, 2.2], [4, 3], [0, 3]])
    elif name == 'hairpin':
        pts = path_from_waypoints([[0, 0], [4, 0], [4.6, 0.5], [4, 1.0],
                                   [0, 1.0], [-0.6, 1.5], [0, 2.0], [4, 2.0]])
    elif name == 'rough':
        x = np.linspace(0.0, 12.0, 700)
        y = 1.2 * np.sin(0.7 * x) + 0.35 * np.sin(2.5 * x)
        pts = np.column_stack((x, y))
    elif name in OBSTACLE_SETS:
        pts = path_from_waypoints(OBSTACLE_SETS[name][0])
    else:
        raise ValueError(f'Unbekannter Pfad: {name}')
    return resample(pts, spacing)


# =====================================================================
# === 4. MPC-REGLER
# =====================================================================

class MPCController:
    """
    Ablauf bei jedem Aufruf von solve():
      1. Zustand um die Totzeit nach vorn rechnen (Latenz-Ausgleich)
      2. Referenz für die nächsten N Schritte aus dem Pfad und dem
         Geschwindigkeitsprofil bauen                 (build_reference)
      3. Optimierer sucht die N Befehle (v, w), deren vorhergesagte Fahrt
         der Referenz am nächsten kommt               (objective)
      4. Nur der erste Befehl wird gesendet, im nächsten Schritt beginnt
         alles von vorn (Receding Horizon)
    Modell des Reglers: einfaches Unicycle-Modell. Rutschen und Verzögerung
    kennt er nicht – die korrigiert er nur über die Rückführung (neue Messung).
    """

    def __init__(self, cfg=None):
        self.cfg = cfg or MPCConfig()
        self.path = None
        self.s = None                # Bogenlänge jedes Pfadpunkts
        self.v_profile = None        # Sollgeschwindigkeit je Pfadpunkt
        self.progress_index = 0      # Fortschritt auf dem Pfad
        self.last_solution = None    # für Warmstart
        self.last_control = np.zeros(2)

    # ---------- Pfad vorbereiten ----------
    def set_path(self, points):
        """Pfad setzen und das Geschwindigkeitsprofil dazu berechnen."""
        c = self.cfg
        pts = np.asarray(points, float)
        d = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        pts = pts[np.concatenate(([True], d > 1e-5))]
        d = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        self.path = pts
        self.s = np.concatenate(([0.0], np.cumsum(d)))
        self.progress_index = 0

        # Krümmung entlang des Pfads (leicht geglättet)
        dx, dy = np.diff(pts, axis=0).T
        yaw_seg = np.unwrap(np.arctan2(dy, dx))
        kappa = np.zeros(len(pts))
        kappa[1:-1] = np.diff(yaw_seg) / (0.5 * (d[1:] + d[:-1]))
        w = max(3, int(0.5 / np.median(d))) | 1       # Fensterbreite ~0,5 m, ungerade
        kp = np.pad(kappa, (w // 2, w // 2), mode='edge')
        kappa = np.convolve(kp, np.ones(w) / w, mode='valid')[:len(kappa)]
        self.kappa = kappa

        # Geschwindigkeitsprofil:
        #  - in Kurven langsamer (Querbeschleunigung und Drehrate begrenzt)
        #  - vor Kurven und am Ende rechtzeitig abbremsen (Rückwärtsdurchlauf)
        #  - nach Kurven nur mit begrenzter Beschleunigung (Vorwärtsdurchlauf)
        k = np.maximum(np.abs(kappa), 1e-3)
        v = np.minimum.reduce([np.full_like(k, c.max_v),
                               np.sqrt(c.max_lat_acc / k),
                               0.8 * c.max_w / k])
        v = np.maximum(v, c.min_speed)
        v[-1] = 0.0
        for i in range(len(v) - 2, -1, -1):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * c.max_dec * d[i]))
        v[0] = min(v[0], 0.2)
        for i in range(1, len(v)):
            v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2 * c.max_acc * d[i - 1]))
        self.v_profile = v

    def sample_path(self, s):
        """Punkt und Fahrtrichtung auf dem Pfad bei Bogenlänge s."""
        s = np.clip(s, 0.0, self.s[-1])
        i = int(np.clip(np.searchsorted(self.s, s, side='right') - 1,
                        0, len(self.path) - 2))
        ds = self.s[i + 1] - self.s[i]
        ratio = (s - self.s[i]) / ds
        direction = self.path[i + 1] - self.path[i]
        point = self.path[i] + ratio * direction
        return point, np.arctan2(direction[1], direction[0])

    # ---------- Referenz für den Horizont ----------
    def build_reference(self, state):
        """Liefert (Referenz[N x 4: x, y, yaw, v_soll], Restweg)."""
        c = self.cfg
        # nächsten Pfadpunkt nur in einem Fenster vor dem letzten Fortschritt
        # suchen (sonst Sprünge bei Pfaden, die sich selbst annähern)
        lo = self.progress_index
        hi = min(len(self.path), lo + c.search_window)
        dist = np.linalg.norm(self.path[lo:hi] - state[:2], axis=1)
        nearest = lo + int(np.argmin(dist))
        self.progress_index = nearest

        s = self.s[nearest]
        remaining = self.s[-1] - s
        v_start = self.last_control[0]
        ref = []
        for k in range(c.N):
            # Sollgeschwindigkeit aus dem Profil, aber nicht schneller, als der
            # Roboter von seiner aktuellen Geschwindigkeit aus erreichen kann
            v_t = min(np.interp(s, self.s, self.v_profile),
                      v_start + c.max_acc * c.dt * (k + 1))
            v_t = max(v_t, 0.05)
            s = min(s + v_t * c.dt, self.s[-1])
            point, yaw = self.sample_path(s)
            ref.append([point[0], point[1], yaw,
                        np.interp(s, self.s, self.v_profile)])
        return np.asarray(ref), remaining

    # ---------- Modell + Kostenfunktion ----------
    @staticmethod
    def predict(state, v, w, dt):
        """Ein Schritt des Unicycle-Modells."""
        x, y, th = state
        return np.array([x + v * np.cos(th) * dt,
                         y + v * np.sin(th) * dt,
                         wrap_angle(th + w * dt)])

    def objective(self, controls, state, reference):
        """Kostenfunktion: je kleiner, desto besser folgt die Vorhersage
        der Referenz. HIER kann man neue Terme ergänzen (z. B. Hindernisse)."""
        c = self.cfg
        controls = controls.reshape(c.N, 2)
        predicted = state.copy()
        prev = self.last_control
        cost = 0.0
        for k in range(c.N):
            v, w = controls[k]
            predicted = self.predict(predicted, v, w, c.dt)
            ref = reference[k]
            cost += (c.Q_position * np.sum((predicted[:2] - ref[:2]) ** 2)
                     + c.Q_heading * wrap_angle(predicted[2] - ref[2]) ** 2
                     + c.Q_velocity * (v - ref[3]) ** 2
                     + c.R_control * np.sum((controls[k] - prev) ** 2))
            prev = controls[k]
        cost += c.Q_terminal * np.sum((predicted[:2] - reference[-1, :2]) ** 2)
        return cost

    def rollout(self, state, controls):
        """Vorhergesagte Trajektorie (nur für den Plot)."""
        pred = [state.copy()]
        s = state.copy()
        for v, w in np.asarray(controls).reshape(self.cfg.N, 2):
            s = self.predict(s, v, w, self.cfg.dt)
            pred.append(s)
        return np.array(pred)

    # ---------- Optimierung ----------
    def solve(self, measured_state):
        """Hauptfunktion. Gibt zurück:
        (Befehl [v, w], Vorhersage, Referenz, Restweg, Optimierer_ok)."""
        c = self.cfg

        # 1. Latenz ausgleichen: der neue Befehl wirkt erst nach `latency`,
        #    bis dahin läuft noch der letzte Befehl
        state = measured_state.copy()
        if c.latency > 0:
            state = self.predict(state, self.last_control[0],
                                 self.last_control[1], c.latency)

        reference, remaining = self.build_reference(state)

        # 2. Startwert: letzte Lösung um einen Schritt verschoben (Warmstart)
        if self.last_solution is None:
            guess = np.zeros((c.N, 2))
            guess[:, 0] = 0.5 * reference[0, 3]
        else:
            guess = np.vstack((self.last_solution[1:], self.last_solution[-1:]))

        # 3. Grenzen. Der erste Befehl darf sich pro Regelperiode nur um die
        #    Beschleunigungsgrenze ändern.
        lv, lw = self.last_control
        dv = c.acc_limit_v * c.control_dt
        dw = c.acc_limit_w * c.control_dt
        bounds = [(max(0.0, lv - dv), min(c.max_v, lv + dv)),
                  (max(-c.max_w, lw - dw), min(c.max_w, lw + dw))]
        bounds += [(0.0, c.max_v), (-c.max_w, c.max_w)] * (c.N - 1)
        guess[0] = np.clip(guess[0], [b[0] for b in bounds[:2]],
                           [b[1] for b in bounds[:2]])

        # 4. Optimieren
        result = minimize(self.objective, guess.flatten(),
                          args=(state, reference), method='SLSQP',
                          bounds=bounds,
                          options={'maxiter': c.maxiter, 'ftol': 1e-3,
                                   'disp': False})
        sol = result.x.reshape(c.N, 2)
        # Fehlgeschlagen und schlechter als der Startwert -> Startwert nehmen
        if not result.success and result.fun > self.objective(
                guess.flatten(), state, reference):
            sol = guess
        self.last_solution = sol
        self.last_control = sol[0].copy()
        return sol[0], self.rollout(state, sol), reference, remaining, result.success


# =====================================================================
# === 5. ROBOTER (Simulation)
# =====================================================================

class SimulatedRobot:
    """
    Simulierter Scout Mini. Zwischen Befehl und Bewegung passiert:
      Totzeit -> Antriebsverzögerung + Beschleunigungsgrenze ->
      Skid-Steering (Drehrate kleiner, seitliches Rutschen) -> Bewegung
    Die Messung (measure) hat zusätzlich Rauschen.
    """

    def __init__(self, state, cfg=None):
        self.cfg = cfg or SimConfig()
        self.state = np.array(state, float)     # wahrer Zustand x, y, theta
        self.v = 0.0                            # wahre Geschwindigkeit
        self.w = 0.0                            # befohlene Drehrate nach Antrieb
        self.rng = np.random.default_rng(self.cfg.seed)
        n_delay = int(round(self.cfg.latency / self.cfg.dt))
        self.queue = deque([(0.0, 0.0)] * n_delay)   # Totzeit-Warteschlange

    def step(self, v_cmd, w_cmd):
        c = self.cfg
        # Totzeit: neuen Befehl hinten anstellen, alten vorne herausnehmen
        self.queue.append((v_cmd, w_cmd))
        v_cmd, w_cmd = self.queue.popleft()

        n = 10
        h = c.dt / n
        for _ in range(n):
            # Antrieb: Verzögerung 1. Ordnung + Beschleunigungsgrenze
            dv = (v_cmd - self.v) * h / c.tau_v
            dw = (w_cmd - self.w) * h / c.tau_w
            self.v += np.clip(dv, -c.acc_limit_v * h, c.acc_limit_v * h)
            self.w += np.clip(dw, -c.acc_limit_w * h, c.acc_limit_w * h)

            # Skid-Steering: weniger Drehung als befohlen + seitliches Rutschen
            w_real = c.yaw_gain * self.w
            v_lat = -c.lat_slip * self.v * w_real
            x, y, th = self.state
            self.state = np.array([
                x + (self.v * np.cos(th) - v_lat * np.sin(th)) * h,
                y + (self.v * np.sin(th) + v_lat * np.cos(th)) * h,
                wrap_angle(th + w_real * h)])

    def measure(self):
        """Gemessener Zustand (mit Rauschen), den der Regler zu sehen bekommt."""
        s = self.state.copy()
        s[:2] += self.rng.normal(0.0, self.cfg.pos_noise, 2)
        s[2] = wrap_angle(s[2] + self.rng.normal(0.0, self.cfg.yaw_noise))
        return s


# =====================================================================
# === 6. SIMULATION
# =====================================================================

@dataclass
class Params:
    """Alle Einstellungen eines Durchlaufs (kommen von Kommandozeile/Fenster)."""
    path: str = 'random'
    seed: int = 1
    points: int = 12            # Zufallspfad: Anzahl Wegpunkte (= Länge)
    max_turn: float = 85.0      # Zufallspfad: Zackigkeit [Grad]
    n_obstacles: int = 0        # zufällige Hindernisse neben dem Pfad
    vmax: float = 2.5           # max. Geschwindigkeit [m/s]
    wmax: float = 1.5           # max. Drehrate [rad/s]
    realistic: bool = True      # False = perfekter Roboter
    tempo: int = 3              # Simulationsschritte pro Bild (nur Fenster)
    offset: float = 0.5         # Startversatz quer zum Pfad [m]
    amp: float = 1.5            # sine
    wave: float = 5.0           # sine
    length: float = 15.0        # sine
    yaw_gain: Optional[float] = None
    latency: Optional[float] = None
    noise: Optional[float] = None
    custom_path: Optional[np.ndarray] = None       # --waypoints / --csv
    custom_obstacles: Optional[list] = None        # --obstacles


class Simulation:
    """Ein kompletter Durchlauf: Pfad + Hindernisse + Regler + Roboter.
    step() führt genau EINEN Regelschritt aus:
        messen -> MPC rechnet -> Roboter fährt 0,1 s -> Werte ins Log."""

    def __init__(self, path, obstacles, mpc_cfg, sim_cfg, offset=0.5):
        self.path = path
        self.obstacles = obstacles or []
        self.ctrl = MPCController(mpc_cfg)
        self.ctrl.set_path(path)

        # Startposition: seitlich versetzt und leicht verdreht
        d = path[5] - path[0]
        yaw0 = np.arctan2(d[1], d[0])
        start = np.array([path[0, 0] - offset * np.sin(yaw0),
                          path[0, 1] + offset * np.cos(yaw0),
                          yaw0 + 0.3])
        self.robot = SimulatedRobot(start, sim_cfg)

        self.t = 0.0
        self.done = False
        self.max_time = max(180.0, self.ctrl.s[-1] / 0.3)
        self.pred = np.tile(start, (mpc_cfg.N + 1, 1))
        self.ref = np.tile(np.append(start[:2], [start[2], 0.0]), (mpc_cfg.N, 1))
        self.log = {k: [] for k in ('t', 'x', 'y', 'v', 'w', 'v_cmd', 'w_cmd',
                                    'v_ref', 'err', 'clearance', 'solve_ms')}

    def step(self):
        """Ein Regelschritt. Gibt False zurück, wenn der Durchlauf zu Ende ist."""
        if self.done:
            return False
        measured = self.robot.measure()
        t0 = time.perf_counter()
        control, pred, ref, remaining, _ = self.ctrl.solve(measured)
        solve_ms = (time.perf_counter() - t0) * 1000.0

        if remaining < 0.1 or self.t >= self.max_time:
            self.done = True
            return False

        self.robot.step(control[0], control[1])
        true = self.robot.state
        self.pred, self.ref = pred, ref
        for key, val in (('t', self.t), ('x', true[0]), ('y', true[1]),
                         ('v', self.robot.v), ('w', self.robot.w),
                         ('v_cmd', control[0]), ('w_cmd', control[1]),
                         ('v_ref', ref[0, 3]),
                         ('err', cross_track_error(self.path, true[:2])),
                         ('clearance', footprint_clearance(true, self.obstacles)),
                         ('solve_ms', solve_ms)):
            self.log[key].append(val)
        self.t += self.robot.cfg.dt
        return True

    def log_arrays(self):
        return {k: np.array(v) for k, v in self.log.items()}


def build_scenario(p):
    """Baut aus den Einstellungen eine fertige Simulation."""
    # --- Pfad ---
    if p.custom_path is not None:
        path = p.custom_path
    else:
        path = make_path(p.path, amp=p.amp, wave=p.wave, length=p.length,
                         seed=p.seed, n_points=p.points, max_turn=p.max_turn)

    # --- Hindernisse ---
    obstacles = []
    if p.custom_path is None and p.path in OBSTACLE_SETS:
        obstacles = list(OBSTACLE_SETS[p.path][1])
    if p.n_obstacles:
        obstacles = random_obstacles(path, p.n_obstacles, p.seed)
    if p.custom_obstacles is not None:
        obstacles = p.custom_obstacles

    # --- Realismus ---
    sim_cfg = SimConfig() if p.realistic else ideal_sim_config()
    if p.realistic:
        if p.yaw_gain is not None:
            sim_cfg.yaw_gain = p.yaw_gain
        if p.latency is not None:
            sim_cfg.latency = p.latency
        if p.noise is not None:
            sim_cfg.pos_noise = p.noise

    mpc_cfg = MPCConfig(max_v=p.vmax, max_w=p.wmax, latency=sim_cfg.latency)
    return Simulation(path, obstacles, mpc_cfg, sim_cfg, p.offset)


def summary_lines(sim):
    """Kennzahlen eines Durchlaufs als Textzeilen."""
    log = sim.log_arrays()
    if len(log['t']) == 0:
        return ['Noch keine Daten.']
    settled = log['err'][log['t'] > 5.0]
    lines = [f'Fahrzeit:          {log["t"][-1]:.1f} s',
             f'Geschwindigkeit:   Ø {log["v"].mean():.2f} m/s, '
             f'max {log["v"].max():.2f} m/s']
    if len(settled):
        lines.append(f'Max. Querfehler (nach 5 s Einschwingen): '
                     f'{settled.max():.3f} m')
    lines.append(f'Mittl. Querfehler: {log["err"].mean():.3f} m')
    if sim.obstacles:
        c = np.min(log['clearance'])
        lines.append(f'Min. Hindernisabstand: {c:.3f} m  ->  '
                     + ('KOLLISION!' if c < 0 else 'keine Kollision'))
    lines.append(f'Rechenzeit MPC:    Ø {log["solve_ms"].mean():.1f} ms, '
                 f'max {log["solve_ms"].max():.1f} ms (Regelperiode 100 ms)')
    return lines


def short_summary(sim):
    """Eine Zeile für die Statusanzeige im Fenster."""
    log = sim.log_arrays()
    if len(log['t']) == 0:
        return ''
    settled = log['err'][log['t'] > 5.0]
    txt = (f'Fertig: {log["t"][-1]:.0f} s, Ø {log["v"].mean():.2f} m/s, '
           f'max. Fehler {100 * (settled.max() if len(settled) else log["err"].max()):.1f} cm')
    if sim.obstacles:
        c = np.min(log['clearance'])
        txt += (f', min. Abstand {100 * c:.0f} cm'
                + (' – KOLLISION!' if c < 0 else ''))
    return txt


# =====================================================================
# === 7. PLOT
# =====================================================================

def robot_outline(state):
    """Eckpunkte des Roboter-Rechtecks (612 x 580 mm) für den Plot."""
    x, y, th = state
    l, w = ROBOT.length / 2.0, ROBOT.width / 2.0
    corners = np.array([[l, w], [l, -w], [-l, -w], [-l, w], [l, w]])
    c, s = np.cos(th), np.sin(th)
    return corners @ np.array([[c, -s], [s, c]]).T + np.array([x, y])


class Plotter:
    """Vier Diagramme (Linien werden nur aktualisiert, nicht neu gezeichnet):
       oben links  : Bahn (Referenz, gefahren, Vorhersage, Hindernisse, Roboter)
       oben rechts : Geschwindigkeiten (Ist, Soll aus Profil, Drehrate)
       unten links : Querabweichung (+ Hindernisabstand in rot)
       unten rechts: Zoom auf den MPC-Horizont
    controls=True lässt unten Platz für die Bedienelemente."""

    def __init__(self, controls=True):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.fig = plt.figure(figsize=(13, 10 if controls else 9))
        axs = self.fig.subplots(2, 2)
        self.path_ax, self.vel_ax = axs[0]
        self.err_ax, self.pred_ax = axs[1]
        self.fig.subplots_adjust(left=0.06, right=0.96, hspace=0.38, wspace=0.2,
                                 top=0.89 if controls else 0.92,
                                 bottom=0.31 if controls else 0.07)
        self.fig.suptitle('MPC-Pfadfolgeregler – AgileX Scout Mini', fontsize=13)
        self.status = self.fig.text(0.5, 0.94 if controls else 0.955, '',
                                    ha='center', fontsize=10)
        self.err_twin = None

    def set_status(self, text):
        self.status.set_text(text)

    def set_scenario(self, path, obstacles):
        """Neuen Pfad/Hindernisse zeichnen (statische Teile) und leere
        Linien für die bewegten Teile anlegen."""
        from matplotlib.patches import Circle
        for ax in (self.path_ax, self.vel_ax, self.err_ax, self.pred_ax):
            ax.clear()
        if self.err_twin is not None:
            self.err_twin.remove()
            self.err_twin = None

        # --- Bahn ---
        a = self.path_ax
        a.plot(path[:, 0], path[:, 1], 'b--', lw=1, label='Referenzpfad')
        self.trail, = a.plot([], [], 'r-', lw=1.5, label='Gefahrener Pfad')
        self.pred_line, = a.plot([], [], 'm.-', ms=4, label='MPC-Vorhersage')
        for ox, oy, r in obstacles:
            a.add_patch(Circle((ox, oy), r, color='0.45', alpha=0.8))
        self.robot_line, = a.plot([], [], 'k-', lw=1.5)
        a.set_aspect('equal', adjustable='datalim')
        a.margins(0.06)
        a.autoscale_view()
        a.set_title('Bahnverfolgung')
        a.set_xlabel('x [m]')
        a.set_ylabel('y [m]')
        a.grid(True)
        a.legend(loc='best', fontsize=8)

        # --- Geschwindigkeiten ---
        a = self.vel_ax
        self.v_line, = a.plot([], [], label='v ist [m/s]')
        self.vref_line, = a.plot([], [], ':', label='v Soll (Profil) [m/s]')
        self.w_line, = a.plot([], [], label='ω ist [rad/s]')
        a.set_title('Geschwindigkeiten')
        a.set_xlabel('t [s]')
        a.grid(True)
        a.legend(loc='upper right', fontsize=8)

        # --- Querabweichung (+ Hindernisabstand) ---
        a = self.err_ax
        self.err_line, = a.plot([], [], 'g-')
        a.set_title('Querabweichung')
        a.set_xlabel('t [s]')
        a.set_ylabel('Fehler [m]')
        a.grid(True)
        self.clear_line = None
        if obstacles:
            self.err_twin = a.twinx()
            self.clear_line, = self.err_twin.plot([], [], 'r:')
            self.err_twin.axhline(0.0, color='r', lw=0.8)
            self.err_twin.set_ylabel('Hindernisabstand [m]', color='r')

        # --- Zoom auf den Horizont ---
        a = self.pred_ax
        self.ref_h, = a.plot([], [], 'b.-', label='Referenz im Horizont')
        self.pred_h, = a.plot([], [], 'm.--', label='Vorhersage')
        for ox, oy, r in obstacles:
            a.add_patch(Circle((ox, oy), r, color='0.45', alpha=0.8))
        self.robot_h, = a.plot([], [], 'k-')
        a.set_xlim(-2, 2)
        a.set_ylim(-2, 2)
        a.set_aspect('equal', adjustable='box')
        a.set_title('MPC-Horizont (Zoom)')
        a.set_xlabel('x [m]')
        a.set_ylabel('y [m]')
        a.grid(True)
        a.legend(loc='upper right', fontsize=8)

    def update(self, sim):
        """Bewegte Teile mit dem aktuellen Stand der Simulation füllen."""
        log, st = sim.log, sim.robot.state
        self.trail.set_data(log['x'], log['y'])
        self.pred_line.set_data(sim.pred[:, 0], sim.pred[:, 1])
        o = robot_outline(st)
        self.robot_line.set_data(o[:, 0], o[:, 1])
        self.robot_h.set_data(o[:, 0], o[:, 1])

        self.v_line.set_data(log['t'], log['v'])
        self.vref_line.set_data(log['t'], log['v_ref'])
        self.w_line.set_data(log['t'], log['w'])
        self.err_line.set_data(log['t'], log['err'])
        t_max = max(10.0, sim.t)
        for ax in (self.vel_ax, self.err_ax):
            ax.relim()
            ax.autoscale_view()
            ax.set_xlim(0, t_max)
        if self.clear_line is not None:
            self.clear_line.set_data(log['t'], log['clearance'])
            self.err_twin.relim()
            self.err_twin.autoscale_view()
        if log['err']:
            self.err_ax.set_title(f'Querabweichung (aktuell {log["err"][-1]:.3f} m)')

        self.ref_h.set_data(sim.ref[:, 0], sim.ref[:, 1])
        self.pred_h.set_data(sim.pred[1:, 0], sim.pred[1:, 1])
        self.pred_ax.set_xlim(st[0] - 2.0, st[0] + 2.0)
        self.pred_ax.set_ylim(st[1] - 2.0, st[1] + 2.0)


# =====================================================================
# === 8. BEDIENOBERFLÄCHE
# =====================================================================

class App:
    """Fenster mit Plot und Bedienelementen.
    Ein Timer ruft tick() ca. 30x pro Sekunde auf. Läuft die Fahrt, führt
    tick() einige Simulationsschritte aus und aktualisiert den Plot.
    Die Knöpfe lösen nur die on_*-Funktionen aus."""

    PATH_CHOICES = ['random', 'forest', 'warehouse', 'obstacle_course',
                    'hairpin', 'eight', 'sine']

    def __init__(self, params, autostart=False):
        self.p = params
        self.running = False
        self.sim = None
        self.plotter = Plotter(controls=True)
        self._build_widgets()
        self.rebuild()
        self.running = autostart
        self._update_start_label()
        self.timer = self.plotter.fig.canvas.new_timer(interval=30)
        self.timer.add_callback(self.tick)
        self.timer.start()

    # ---------- Bedienelemente anlegen ----------
    def _build_widgets(self):
        from matplotlib.widgets import (Button, CheckButtons, RadioButtons,
                                        Slider, TextBox)
        fig, p = self.plotter.fig, self.p

        # Pfadauswahl (Liste links)
        choices = list(self.PATH_CHOICES)
        if p.path not in choices:
            choices.append(p.path)
        ax = fig.add_axes([0.02, 0.03, 0.14, 0.23])
        ax.set_title('Pfad', fontsize=9)
        self.radio = RadioButtons(ax, choices,
                                  active=choices.index(p.path)
                                  if p.custom_path is None else 0)
        for lab in self.radio.labels:
            lab.set_fontsize(8)
        self.radio.on_clicked(self.on_path)

        # Knöpfe
        self.btn_start = Button(fig.add_axes([0.18, 0.18, 0.10, 0.055]), 'Start')
        self.btn_repeat = Button(fig.add_axes([0.29, 0.18, 0.10, 0.055]), 'Wiederholen')
        self.btn_new = Button(fig.add_axes([0.40, 0.18, 0.10, 0.055]), 'Neuer Weg')
        self.btn_start.on_clicked(self.on_start)
        self.btn_repeat.on_clicked(self.on_repeat)
        self.btn_new.on_clicked(self.on_new_path)

        # Häkchen "Realistisch"
        ax = fig.add_axes([0.18, 0.10, 0.32, 0.055])
        self.check = CheckButtons(ax, ['Realistisch (Rutschen, Rauschen, Totzeit)'],
                                  [p.realistic])
        for lab in self.check.labels:
            lab.set_fontsize(8)

        # Seed
        self.seed_box = TextBox(fig.add_axes([0.23, 0.03, 0.08, 0.05]), 'Seed ',
                                initial=str(p.seed))
        self.seed_box.on_submit(self.on_seed)

        # Schieberegler
        def slider(y, label, lo, hi, init, step):
            s = Slider(fig.add_axes([0.66, y, 0.28, 0.022]), label, lo, hi,
                       valinit=init, valstep=step)
            s.label.set_fontsize(8)
            s.valtext.set_fontsize(8)
            return s

        self.s_vmax = slider(0.22, 'Geschwindigkeit max [m/s]', 0.3, 2.7, p.vmax, 0.1)
        self.s_points = slider(0.18, 'Wegpunkte (Länge)', 5, 150, p.points, 1)
        self.s_turn = slider(0.14, 'Zackigkeit [Grad]', 20, 150, p.max_turn, 5)
        self.s_obs = slider(0.10, 'Hindernisse', 0, 60, p.n_obstacles, 1)
        self.s_tempo = slider(0.06, 'Tempo (Schritte/Bild)', 1, 10, p.tempo, 1)
        for sl in (self.s_vmax, self.s_points, self.s_turn, self.s_obs):
            sl.on_changed(self.on_setting_changed)
        fig.text(0.66, 0.025, "Die ersten vier Regler gelten nach 'Wiederholen' "
                 "oder 'Neuer Weg'.", fontsize=7, color='0.4')

    # ---------- Einstellungen lesen / Szenario neu bauen ----------
    def _read_settings(self):
        p = self.p
        p.vmax = float(self.s_vmax.val)
        p.points = int(self.s_points.val)
        p.max_turn = float(self.s_turn.val)
        p.n_obstacles = int(self.s_obs.val)
        p.tempo = int(self.s_tempo.val)
        p.realistic = bool(self.check.get_status()[0])

    def rebuild(self):
        """Szenario mit den aktuellen Einstellungen neu aufbauen (Roboter am Start)."""
        self._read_settings()
        self.sim = build_scenario(self.p)
        self.plotter.set_scenario(self.sim.path, self.sim.obstacles)
        self.plotter.update(self.sim)
        self.plotter.set_status(
            f"Bereit – Pfad {self.sim.ctrl.s[-1]:.0f} m, "
            f"{len(self.sim.obstacles)} Hindernisse, Seed {self.p.seed}. "
            f"'Start' drücken.")
        self.plotter.fig.canvas.draw_idle()

    def _update_start_label(self):
        self.btn_start.label.set_text('Pause' if self.running else 'Start')
        self.plotter.fig.canvas.draw_idle()

    # ---------- Knöpfe ----------
    def on_start(self, _event=None):
        if self.sim.done:            # nach Ende: von vorn beginnen
            self.rebuild()
        self.running = not self.running
        self._update_start_label()

    def on_repeat(self, _event=None):
        self.rebuild()
        self.running = True
        self._update_start_label()

    def on_new_path(self, _event=None):
        self.p.seed = int(np.random.randint(1, 10000))
        if self.p.custom_path is not None or self.p.path not in self.PATH_CHOICES:
            self.p.custom_path = None
            self.p.custom_obstacles = None
            self.p.path = 'random'
        self._set_seed_text()
        self.rebuild()
        self.running = False
        self._update_start_label()

    def on_seed(self, text):
        try:
            self.p.seed = int(text)
        except ValueError:
            self._set_seed_text()
            return
        self.rebuild()
        self.running = False
        self._update_start_label()

    def on_path(self, label):
        self.p.path = label
        self.p.custom_path = None
        self.p.custom_obstacles = None
        self.rebuild()
        self.running = False
        self._update_start_label()

    def on_setting_changed(self, _val):
        if self.sim is not None:
            self.plotter.set_status("Einstellung geändert – 'Wiederholen' oder "
                                    "'Neuer Weg' drücken, damit sie gilt.")
            self.plotter.fig.canvas.draw_idle()

    def _set_seed_text(self):
        self.seed_box.eventson = False
        self.seed_box.set_val(str(self.p.seed))
        self.seed_box.eventson = True

    # ---------- Timer ----------
    def tick(self):
        """Wird vom Timer aufgerufen. Fährt einige Schritte und zeichnet neu."""
        if not self.running or self.sim.done:
            return
        steps = int(self.s_tempo.val)
        for _ in range(steps):
            if not self.sim.step():
                break
        self.plotter.update(self.sim)
        if self.sim.done:
            self.running = False
            self._update_start_label()
            self.plotter.set_status(short_summary(self.sim)
                                    + " – 'Wiederholen' drücken.")
            print('\n'.join(summary_lines(self.sim)) + '\n')
        else:
            log = self.sim.log
            self.plotter.set_status(
                f"t = {self.sim.t:.1f} s    v = {log['v'][-1]:.2f} m/s    "
                f"Fehler = {100 * log['err'][-1]:.1f} cm")
        self.plotter.fig.canvas.draw_idle()


# =====================================================================
# === 9. MAIN
# =====================================================================

def parse_args():
    p = argparse.ArgumentParser(description='MPC-Simulation Scout Mini')
    g = p.add_argument_group('Pfad')
    g.add_argument('--path', default='random',
                   help='random (Standard), sine, s_curve, circle, eight, '
                        'lane_change, square, slalom, spiral, u_turn, hairpin, '
                        'rough, obstacle_course, warehouse, forest')
    g.add_argument('--seed', type=int, default=1,
                   help='Zufallspfad: gleicher Seed = gleicher Pfad')
    g.add_argument('--points', type=int, default=12,
                   help='Zufallspfad: Anzahl Wegpunkte (mehr = länger)')
    g.add_argument('--max-turn', type=float, default=85.0,
                   help='Zufallspfad: max. Richtungsänderung pro Wegpunkt [Grad]')
    g.add_argument('--n-obstacles', type=int, default=0,
                   help='Anzahl zufälliger Hindernisse neben dem Pfad')
    g.add_argument('--obstacles', default=None,
                   help='eigene Hindernisse: "x,y,r; x,y,r"')
    g.add_argument('--waypoints', default=None, help='"x,y; x,y; ..."')
    g.add_argument('--csv', default=None, help='CSV mit Wegpunkten x,y')
    g.add_argument('--no-smooth', action='store_true',
                   help='Wegpunkte nicht glätten (scharfe Ecken)')
    g.add_argument('--amp', type=float, default=1.5, help='sine: Ausschlag [m]')
    g.add_argument('--wave', type=float, default=5.0, help='sine: Wellenlänge [m]')
    g.add_argument('--length', type=float, default=15.0, help='sine: Länge [m]')

    g = p.add_argument_group('Regler')
    g.add_argument('--vmax', type=float, default=1.2,
                   help=f'max. Geschwindigkeit [m/s] (Hardware: {ROBOT.max_speed_hw})')
    g.add_argument('--wmax', type=float, default=1.5, help='max. Drehrate [rad/s]')

    g = p.add_argument_group('Realismus')
    g.add_argument('--ideal', action='store_true',
                   help='perfekter Roboter ohne Verzögerung, Rutschen, Rauschen')
    g.add_argument('--yaw-gain', type=float, default=None,
                   help='Skid-Steering: tatsächliche/befohlene Drehrate (Std. 0.85)')
    g.add_argument('--latency', type=float, default=None,
                   help='Totzeit der Befehle [s] (Std. 0.1)')
    g.add_argument('--noise', type=float, default=None,
                   help='Positionsrauschen [m] (Std. 0.01)')

    g = p.add_argument_group('Darstellung')
    g.add_argument('--offset', type=float, default=0.5,
                   help='Startversatz quer zum Pfad [m]')
    g.add_argument('--tempo', type=int, default=3,
                   help='Simulationsschritte pro Bild (1-10)')
    g.add_argument('--autostart', action='store_true',
                   help='Fahrt beginnt sofort, ohne Start-Knopf')
    g.add_argument('--save', default=None,
                   help='ohne Fenster simulieren und Plot als Bild speichern')
    return p.parse_args()


def params_from_args(args):
    p = Params(path=args.path, seed=args.seed, points=args.points,
               max_turn=args.max_turn, n_obstacles=args.n_obstacles,
               vmax=args.vmax, wmax=args.wmax, realistic=not args.ideal,
               tempo=args.tempo, offset=args.offset, amp=args.amp,
               wave=args.wave, length=args.length, yaw_gain=args.yaw_gain,
               latency=args.latency, noise=args.noise)
    if args.csv:
        pts = np.loadtxt(args.csv, delimiter=',', comments='#')[:, :2]
        p.custom_path = path_from_waypoints(pts, smooth=not args.no_smooth)
    elif args.waypoints:
        pts = [[float(v) for v in pair.split(',')]
               for pair in args.waypoints.split(';') if pair.strip()]
        p.custom_path = path_from_waypoints(pts, smooth=not args.no_smooth)
    if args.obstacles:
        p.custom_obstacles = [tuple(float(v) for v in o.split(','))
                              for o in args.obstacles.split(';') if o.strip()]
    return p


def main():
    args = parse_args()
    params = params_from_args(args)

    if args.save:
        # ohne Fenster: komplett durchrechnen, Bild speichern
        import matplotlib
        matplotlib.use('Agg')
        sim = build_scenario(params)
        print(f'Pfadlänge: {sim.ctrl.s[-1]:.1f} m, Hindernisse: {len(sim.obstacles)}')
        while sim.step():
            pass
        plotter = Plotter(controls=False)
        plotter.set_scenario(sim.path, sim.obstacles)
        plotter.update(sim)
        plotter.set_status(short_summary(sim))
        print('\n'.join(summary_lines(sim)))
        plotter.fig.savefig(args.save, dpi=130)
        print(f'Plot gespeichert: {args.save}')
        return

    import matplotlib.pyplot as plt
    app = App(params, autostart=args.autostart)   # Referenz halten!
    plt.show()


if __name__ == '__main__':
    main()