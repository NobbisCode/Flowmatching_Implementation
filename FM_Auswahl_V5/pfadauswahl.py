"""Independent Scout Mini path selector. SI units, robot frame, +x forward."""
from collections import Counter
from typing import NamedTuple
import numpy as np

RADIUS = np.hypot(.306, .290) + .05
LASER_X = .074
V_MAX, W_MAX = .30, .95
ACCEL, BRAKE, LATERAL = .8, 1., .6
RPM_LIMIT, RPM_PER_MPS, TRACK = 970., 735 / 1.42, .96


def speed_limit(k, vmax=V_MAX, wmax=W_MAX, lateral=LATERAL):
    """Outer wheel, yaw, lateral acceleration and cruise envelopes."""
    q = np.abs(k)
    wheel = RPM_LIMIT / RPM_PER_MPS / (1 + TRACK * q / 2)
    safe = np.maximum(q, 1e-10)
    return np.minimum(np.minimum(vmax, wheel),
                      np.minimum(wmax / safe, np.sqrt(lateral / safe)))


class Limits(NamedTuple):
    vmax: float
    wmax: float
    accel: float
    brake: float
    lateral: float
    yaw_accel: float = np.inf


CONTROLLER = Limits(V_MAX, W_MAX, ACCEL, BRAKE, LATERAL)
# 17.12.2026, slow RC mode, odometry. No measured lateral limit.
EXPERIMENTAL = Limits(1.42, .95, 2.6, 3.4, np.inf, 2.4)


def retime(v2, ds, k, initial, limits):
    """Reduce local squared speeds until both longitudinal and yaw bounds hold."""
    for _ in range(100):
        for i in reversed(range(len(ds))):
            v2[i] = min(v2[i], v2[i+1] + 2*limits.brake*ds[i])
        if initial**2 > v2[0] + 1e-10:
            return None
        v2[0] = initial**2
        for i, d in enumerate(ds):
            v2[i+1] = min(v2[i+1], v2[i] + 2*limits.accel*d)
        v = np.sqrt(v2)
        omega = k*v
        dt = 2*ds / (v[1:] + v[:-1])
        alpha = np.diff(omega) / dt
        bad = np.flatnonzero(np.abs(alpha) > limits.yaw_accel + 1e-8)
        if not len(bad):
            return v, dt, omega, alpha

        # With a sign change, scaling both speeds by f scales alpha by f².
        # Otherwise trim only the larger yaw magnitude. Slowing increases dt.
        updated = v2.copy()
        for i in bad:
            a, b = omega[i:i+2]
            if a*b < 0 and i != 0:
                pair = slice(i, i+2)
                updated[pair] = np.minimum(updated[pair],
                                           v2[pair]*limits.yaw_accel/abs(alpha[i]))
            elif i == 0:
                # profile() pads k so k[0] == k[1]. Here alpha = k*a_long.
                if v[1] <= initial:
                    return None  # slowing the next sample would worsen braking
                bound = initial**2 + 2*ds[0]*limits.yaw_accel/abs(k[0])
                updated[1] = min(updated[1], bound)
            else:
                j = i if abs(a) > abs(b) else i+1
                target = min(abs(a), abs(b)) + limits.yaw_accel*dt[i]
                updated[j] = min(updated[j], (target/k[j])**2)
        v2 = updated
    return None


def profile(p, s, initial, limits=CONTROLLER):
    # Uniform arc samples, curvature from chords spanning about 15 cm per side.
    u = np.linspace(0, s[-1], max(3, int(np.ceil(s[-1] / .05)) + 1))
    xy = np.column_stack([np.interp(u, s, axis) for axis in p.T])
    h = min(3, (len(u) - 1) // 2)
    a = xy[h:-h] - xy[:-2*h]
    b = xy[2*h:] - xy[h:-h]
    norm = lambda z: np.linalg.norm(z, axis=1)
    k = 2 * (a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0]) / np.maximum(
        norm(a)*norm(b)*norm(a+b), 1e-10)
    k = np.pad(k, h, mode="edge")
    look = xy[np.searchsorted(u, min(.4, u[-1]))]
    pp = 2 * look[1] / max(look @ look, 1e-9)
    def cap(curvature):
        return speed_limit(curvature, limits.vmax, limits.wmax, limits.lateral)

    v2 = cap(k)**2
    v2[u <= .4] = np.minimum(v2[u <= .4], cap(pp)**2)
    v2[-1] = 0.
    ds = np.diff(u)
    result = retime(v2, ds, k, initial, limits)
    if result is None:
        return None
    v, dt, omega, alpha = result
    return dict(s=u, xy=xy, kappa=k, v=v, t=np.r_[0., dt.cumsum()],
                omega=omega, alpha=alpha)


def evaluate(path, goal, cloud, reach, initial, limits=CONTROLLER):
    points = np.asarray(path, float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        return dict(status="INVALID")
    p = np.vstack(([0., 0.], points))
    p = p[np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-6]]
    d = np.diff(p, axis=0)
    lengths = np.linalg.norm(d, axis=1)
    s = np.r_[0., lengths.cumsum()]
    if s[-1] < .05 or s[-1] > 15 or lengths.max() > .5:
        return dict(status="GAP")
    end = np.linalg.norm(goal - p[-1])
    if end >= np.linalg.norm(goal):
        return dict(status="NO_PROGRESS")
    # Ein Pfad hinter dem Fahrzeug wird nach einer Drehung vorwärts verfolgt.
    # Für ein Ziel vor dem Fahrzeug bleibt ein Rückwärtsstart unzulässig.
    if goal[0] > 0 and p[1, 0] <= 0:
        return dict(status="BACKWARD_START")
    # FM pads short paths with noisy samples near the endpoint. Keep all
    # segments for collision checks, ignore terminal jitter in dynamics.
    last = np.flatnonzero(np.linalg.norm(p - p[-1], axis=1) > .04)
    stop = last[-1] + 1 if len(last) else len(p)-1
    motion = np.vstack((p[:stop], p[-1]))
    delta = np.diff(motion, axis=0)
    arc = np.r_[0., np.linalg.norm(delta, axis=1).cumsum()]
    if np.any(np.sum(delta[1:]*delta[:-1], axis=1) < 0):
        return dict(status="REVERSAL")

    # Exact distance to each segment including the connection from the origin.
    x = cloud[:, 0, None] - p[:-1, 0]
    y = cloud[:, 1, None] - p[:-1, 1]
    f = np.clip((x*d[:, 0] + y*d[:, 1]) / lengths**2, 0, 1)
    gap = np.sqrt(np.min((x-f*d[:, 0])**2 + (y-f*d[:, 1])**2)) - RADIUS
    if gap <= 0:
        return dict(status="COLLISION", clearance=gap)
    plan = profile(motion, arc, initial, limits)
    if plan is None:
        return dict(status="SPEED")
    # Require supporting returns across the newly swept front of the disk.
    offsets = RADIUS * np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))
    edge = plan["xy"][:, None, :] + offsets
    outside = np.linalg.norm(edge, axis=2) > RADIUS + 1e-6
    edge = edge[outside] - [LASER_X, 0]
    idx = np.floor(np.arctan2(edge[:, 1], edge[:, 0])*len(reach)/(2*np.pi)).astype(int)
    if np.any(np.linalg.norm(edge, axis=1) > reach[idx % len(reach)]):
        return dict(status="UNKNOWN")
    turn = np.abs(np.diff(np.unwrap(np.arctan2(delta[:, 1], delta[:, 0])))).sum()
    score = 3*end + .30*s[-1] + .10*plan["t"][-1] + .15*turn + .04/(gap+.05)
    return dict(status="OK", score=float(score), clearance=gap, profile=plan)


ANGLES = np.arange(32)*2*np.pi/32


STATUS_DE = {
    "OK": "Zulässig",
    "INVALID": "Ungültige Pfaddaten",
    "GAP": "Unzulässige Pfadlänge oder Punktabstände",
    "NO_PROGRESS": "Kein Zielfortschritt",
    "BACKWARD_START": "Rückwärtsstart bei Ziel vor dem Fahrzeug",
    "REVERSAL": "Richtungswechsel über 90°",
    "COLLISION": "Kollision",
    "SPEED": "Kein zulässiges Geschwindigkeitsprofil",
    "UNKNOWN": "Unzureichende Sicht",
}


def waehle(wege, paket, *, limits=CONTROLLER):
    """Return original index or None. Diagnostics refer to the latest call."""
    waehle.rows, waehle.profile, waehle.info = [], None, "Ungültiger LiDAR-Scan"
    r = np.asarray(paket["ranges_grid"], float)
    goal = np.asarray(paket["goal"], float)
    initial = float(paket.get("v", 0.))
    if (r.ndim != 1 or len(r) < 180 or goal.shape != (2,)
            or not np.isfinite(goal).all() or not 0 <= initial <= 1.42):
        waehle.info = "Ungültige Eingabedaten"
        return None
    valid = np.isfinite(r) & (r > 0) & (r <= 12)
    angle = np.flatnonzero(valid)*2*np.pi/len(r)
    cloud = np.column_stack((LASER_X+r[valid]*np.cos(angle), r[valid]*np.sin(angle)))
    keep = (np.abs(cloud[:, 0]) >= .306) | (np.abs(cloud[:, 1]) >= .290)
    cloud = cloud[keep]
    if len(cloud) < 10:
        return None
    # 5 degree sectors. Missing sectors stay unknown, individual gaps tolerated.
    reach = np.zeros(72)
    np.maximum.at(reach, (angle[keep]*72/(2*np.pi)).astype(int)%72, r[valid][keep])
    rows = [evaluate(path, goal, cloud, reach, initial, limits) for path in wege]
    waehle.rows = rows
    waehle.info = ", ".join(f"{STATUS_DE[key]}: {n}" for key, n in Counter(
        row["status"] for row in rows).items()) or "Keine Pfade vorhanden"
    best = min((i for i, row in enumerate(rows) if row["status"] == "OK"),
               key=lambda i: rows[i]["score"], default=None)
    if best is not None:
        waehle.profile = rows[best]["profile"]
    return best
