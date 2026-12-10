#!/usr/bin/env python3
"""
=====================================================================
mpc_robot_run.py  –  MPC-Regler auf dem ECHTEN Scout Mini ausprobieren
                     (mit optionaler RViz-Visualisierung, ROS1)
=====================================================================

LÄUFT AUF: dem Roboter (ccps@scoutmini).
BRAUCHT:   mpc_simulation.py im selben Ordner, numpy und scipy.
           Für --viz zusätzlich ROS1 (rospy, tf, roscore läuft).

AUFRUFE:
    python3 mpc_robot_run.py                 # TROCKENTEST: Roboter bleibt stehen
    python3 mpc_robot_run.py --viz           # Trockentest + RViz
    python3 mpc_robot_run.py --check         # Vorzeichen-Test (fährt kurz!)
    python3 mpc_robot_run.py --go            # echter Test: 3 m geradeaus, 0,3 m/s
    python3 mpc_robot_run.py --go --viz      # echt fahren + RViz
    python3 mpc_robot_run.py --go --path curve
    python3 mpc_robot_run.py --go --path random --seed 7 --points 5

RVIZ (mit --viz):
    Terminal 1: roscore
    Terminal 2: rviz
    Terminal 3: python3 mpc_robot_run.py --viz
    In RViz: Fixed Frame = odom
        Add -> Path  -> /mpc/path   (Sollpfad)
        Add -> Path  -> /mpc/trail  (gefahrener Weg)
        Add -> Path  -> /mpc/pred   (MPC-Vorhersage)
        Add -> Pose  -> /mpc/pose   (Roboterpose)
        Add -> TF
    Roboter und RViz auf verschiedenen Rechnern/VM:
        export ROS_MASTER_URI=http://<IP-Roboter>:11311
        export ROS_IP=<eigene IP>
        (UTM: Netzwerk auf "Bridged" stellen)

WIE FUNKTIONIERT ES?
    1. Der Roboter meldet seine Geschwindigkeit v und Drehrate w (Radsensoren).
    2. Daraus wird die Position fortlaufend berechnet (Koppelnavigation).
       Start = (0, 0), Blickrichtung = x-Achse. Der Pfad beginnt genau dort.
    3. Der MPC-Regler berechnet alle 0,1 s neue Werte für v und w und schickt
       sie an den Roboter (Befehl wird alle 20 ms wiederholt).
    4. Alles wird in logs/*.csv gespeichert.

SICHERHEIT (eingebaut):
    - Ohne --go bewegt sich der Roboter NICHT (Trockentest in der Simulation).
    - Vor dem echten Start musst du ENTER drücken.
    - Strg+C stoppt sofort (Roboter bekommt mehrfach v=0, w=0).
    - Abbruch bei Abweichung > 1 m vom Pfad, bei Zeitüberschreitung, bei Fehlern.
    - Geschwindigkeit ist auf 1,0 m/s begrenzt.
    - Der Regler erkennt KEINE Hindernisse. Fläche vorher freiräumen!
    - Not-Aus / Fernbedienung immer in Reichweite halten.
"""

import argparse
import csv
import os
import sys
import time

import numpy as np

import mpc_simulation as sim

TICK = 0.02            # Befehle werden alle 20 ms (50 Hz) gesendet
CTRL_EVERY = 5         # alle 5 Ticks (= 0,1 s) rechnet der MPC neu
MAX_SPEED_CAP = 1.0    # harte Obergrenze für --vmax [m/s]
ABORT_DISTANCE = 1.0   # Abbruch, wenn weiter als 1 m vom Pfad [m]


# ---------------------------------------------------------------------
# RViz-Visualisierung (ROS1)
# ---------------------------------------------------------------------
class RvizViz:
    """Publiziert Pfad, Trail, Vorhersage, Pose und TF (odom -> base_link)."""

    def __init__(self, path, frame='odom'):
        import rospy
        import tf
        from nav_msgs.msg import Path
        from geometry_msgs.msg import PoseStamped
        self.rospy, self.tf = rospy, tf
        self.Path, self.PoseStamped = Path, PoseStamped
        self.frame = frame

        # disable_signals=True: Strg+C bleibt ein normaler KeyboardInterrupt
        rospy.init_node('mpc_viz', anonymous=True, disable_signals=True)
        self.path_pub = rospy.Publisher('/mpc/path', Path, queue_size=1, latch=True)
        self.trail_pub = rospy.Publisher('/mpc/trail', Path, queue_size=1)
        self.pred_pub = rospy.Publisher('/mpc/pred', Path, queue_size=1)
        self.pose_pub = rospy.Publisher('/mpc/pose', PoseStamped, queue_size=1)
        self.br = tf.TransformBroadcaster()

        # Sollpfad (einmalig, latched)
        ref = Path()
        ref.header.frame_id = frame
        ref.header.stamp = rospy.Time.now()
        ref.poses = [self._pose(x, y, 0.0) for x, y in path[:, :2]]
        self.path_pub.publish(ref)

        self.trail = Path()
        self.trail.header.frame_id = frame

    def _pose(self, x, y, th):
        m = self.PoseStamped()
        m.header.frame_id = self.frame
        m.header.stamp = self.rospy.Time.now()
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        q = self.tf.transformations.quaternion_from_euler(0, 0, float(th))
        m.pose.orientation.x, m.pose.orientation.y = q[0], q[1]
        m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
        return m

    def publish_tf(self, pose):
        """Jeden Tick (50 Hz): Transform odom -> base_link."""
        self.br.sendTransform((pose[0], pose[1], 0.0),
                              self.tf.transformations.quaternion_from_euler(
                                  0, 0, pose[2]),
                              self.rospy.Time.now(), 'base_link', self.frame)

    def publish_state(self, pose, pred=None):
        """Bei jeder MPC-Rechnung (10 Hz): Pose, Trail, Vorhersage."""
        p = self._pose(pose[0], pose[1], pose[2])
        self.pose_pub.publish(p)
        self.trail.header.stamp = p.header.stamp
        self.trail.poses.append(p)
        self.trail_pub.publish(self.trail)

        if pred is not None:
            try:
                arr = np.asarray(pred, float)
                if arr.ndim == 2 and arr.shape[1] >= 2:
                    msg = self.Path()
                    msg.header.frame_id = self.frame
                    msg.header.stamp = p.header.stamp
                    msg.poses = [self._pose(r[0], r[1], 0.0) for r in arr]
                    self.pred_pub.publish(msg)
            except Exception:
                pass                       # Vorhersage-Anzeige ist nicht kritisch


# ---------------------------------------------------------------------
# Roboter-Anbindung
# ---------------------------------------------------------------------
class RealRobot:
    """Echter Scout Mini über CAN (pyagxrobots, wie in scout_control.py)."""

    def __init__(self):
        import pyagxrobots
        self.base = pyagxrobots.pysdkugv.ScoutMiniBase()
        self.base.EnableCAN()

    def info(self):
        """Akkuspannung, Modus, Fehlercode (nur zur Anzeige)."""
        out = {}
        for name, fn in (('Akku [V]', 'GetBatteryVoltage'),
                         ('Steuermodus', 'GetControlMode'),
                         ('Fehlercode', 'GetErrorCode')):
            try:
                out[name] = getattr(self.base, fn)()
            except Exception as exc:          # nicht kritisch
                out[name] = f'? ({exc})'
        return out

    def read(self):
        """Gemessene (v [m/s], w [rad/s]) vom Roboter."""
        return (float(self.base.GetLinearVelocity()),
                float(self.base.GetAngularVelocity()))

    def send(self, v, w):
        self.base.SetMotionCommand(linear_vel=float(v), angular_vel=float(w))


class DryRobot:
    """Trockentest: simulierter Roboter, es wird NICHTS an die Hardware gesendet."""

    def __init__(self):
        cfg = sim.SimConfig(dt=TICK)
        self.sim = sim.SimulatedRobot(np.zeros(3), cfg)

    def info(self):
        return {'Modus': 'TROCKENTEST (Simulation, Roboter bleibt stehen)'}

    def read(self):
        return self.sim.v, self.sim.w

    def send(self, v, w):
        self.sim.step(v, w)


# ---------------------------------------------------------------------
# Pfad
# ---------------------------------------------------------------------
def align_path(path):
    """Pfad so drehen/verschieben, dass er bei (0, 0) beginnt und anfangs in
    +x-Richtung zeigt (= Startpose des Roboters)."""
    path = np.asarray(path, float)
    d = path[1] - path[0]                  # Richtung des ersten Wegstücks
    a = -np.arctan2(d[1], d[0])
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return (path - path[0]) @ rot.T


def build_path(args):
    if args.path == 'straight':
        return sim.resample(np.array([[0.0, 0.0], [args.length, 0.0]]), 0.05)
    if args.path == 'curve':
        # Ausweichbogen: 4 m lang, geht 1 m nach links und kommt zurück
        x = np.linspace(0.0, 4.0, 240)
        return sim.resample(np.column_stack(
            (x, 0.5 * (1.0 - np.cos(2.0 * np.pi * x / 4.0)))), 0.05)
    else:
        path = sim.make_path(args.path, amp=args.amp, wave=args.wave,
                             length=args.length, seed=args.seed,
                             n_points=args.points, max_turn=args.max_turn)
    return align_path(path)


# ---------------------------------------------------------------------
# Hilfsfunktionen
# ---------------------------------------------------------------------
def stop_robot(robot, repeats=15):
    """Mehrfach Stopp senden (sicher ist sicher)."""
    for _ in range(repeats):
        try:
            robot.send(0.0, 0.0)
        except Exception as exc:
            print(f'  (Stopp-Befehl fehlgeschlagen: {exc})')
            break
        time.sleep(TICK)


def confirm(text):
    print(text)
    try:
        input('>>> ENTER = starten, Strg+C = abbrechen ')
    except (KeyboardInterrupt, EOFError):
        print('\nAbgebrochen.')
        sys.exit(0)


def run_check(robot, real):
    """Vorzeichen-Test: kurz vorwärts, dann nach LINKS drehen (gegen den
    Uhrzeigersinn). So siehst du, ob v und w richtig herum angekommen."""
    steps = [('vorwärts 0,15 m/s', 0.15, 0.0, 1.5),
             ('Pause', 0.0, 0.0, 0.7),
             ('Drehung nach LINKS, 0,3 rad/s', 0.0, 0.3, 2.0),
             ('Pause', 0.0, 0.0, 0.5)]
    if real:
        confirm('\nVORZEICHEN-TEST: Roboter fährt ca. 0,2 m vorwärts und dreht sich\n'
                'dann ca. 35 Grad nach LINKS (gegen den Uhrzeigersinn).\n'
                'Fläche frei? Not-Aus in der Hand?')
    try:
        for label, v, w, dur in steps:
            print(f'-> {label}')
            t0 = time.monotonic()
            next_t = t0
            last_print = 0.0
            while time.monotonic() - t0 < dur:
                robot.send(v, w)
                now = time.monotonic() - t0
                if now - last_print >= 0.5:
                    mv, mw = robot.read()
                    print(f'   gemessen: v = {mv:+.2f} m/s, w = {mw:+.2f} rad/s')
                    last_print = now
                next_t += TICK
                time.sleep(max(0.0, next_t - time.monotonic()))
    finally:
        stop_robot(robot)
    print('\nRichtig, wenn: Roboter fuhr VORWÄRTS, drehte sich nach LINKS und die\n'
          'gemessenen Werte positiv waren (v > 0 beim Fahren, w > 0 beim Drehen).\n'
          'Sonst NICHT mit --go weitermachen, sondern Vorzeichen prüfen!')


# ---------------------------------------------------------------------
# Hauptprogramm
# ---------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description='MPC auf dem echten Scout Mini')
    p.add_argument('--go', action='store_true',
                   help='ECHT fahren (ohne --go: Trockentest ohne Bewegung)')
    p.add_argument('--check', action='store_true',
                   help='Vorzeichen-Test (fährt kurz, mit --go oder im Trockentest)')
    p.add_argument('--viz', action='store_true',
                   help='RViz-Visualisierung (ROS1, roscore muss laufen)')
    p.add_argument('--frame', default='odom',
                   help='RViz Fixed Frame (Standard: odom)')
    p.add_argument('--path', default='straight',
                   help='straight (Standard), curve, random, sine, hairpin, ...')
    p.add_argument('--length', type=float, default=3.0,
                   help='Länge für straight / sine [m]')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--points', type=int, default=5,
                   help='random: Wegpunkte (5 = ca. 6 m Weg)')
    p.add_argument('--max-turn', type=float, default=60.0)
    p.add_argument('--amp', type=float, default=0.5)
    p.add_argument('--wave', type=float, default=4.0)
    p.add_argument('--vmax', type=float, default=0.3,
                   help='max. Geschwindigkeit [m/s] (Standard 0,3; max. 1,0)')
    p.add_argument('--wmax', type=float, default=0.6,
                   help='max. Drehrate [rad/s]')
    p.add_argument('--latency', type=float, default=0.1,
                   help='geschätzte Totzeit [s]')
    p.add_argument('--fast', action='store_true',
                   help='nur Trockentest: ohne Wartezeit rechnen')
    p.add_argument('--logdir', default='logs')
    args = p.parse_args()

    if args.vmax > MAX_SPEED_CAP or args.vmax <= 0:
        sys.exit(f'--vmax muss zwischen 0 und {MAX_SPEED_CAP} m/s liegen.')

    real = args.go
    robot = RealRobot() if real else DryRobot()
    print('=' * 60)
    for k, v in robot.info().items():
        print(f'{k}: {v}')
    print('=' * 60)

    if args.check:
        run_check(robot, real)
        return

    # --- Pfad und Regler ---
    path = build_path(args)
    cfg = sim.MPCConfig(max_v=args.vmax, max_w=args.wmax, latency=args.latency)
    # vorsichtige Werte für den ersten Test auf echter Hardware:
    cfg.max_acc = cfg.max_dec = 0.3        # sanft beschleunigen/bremsen [m/s²]
    cfg.max_lat_acc = 0.3                  # kleine Querbeschleunigung [m/s²]
    cfg.acc_limit_v = 0.5                  # Befehlsänderung max. 0,5 m/s²
    cfg.acc_limit_w = 1.5                  # und 1,5 rad/s²
    cfg.min_speed = min(cfg.min_speed, 0.5 * args.vmax)
    ctrl = sim.MPCController(cfg)
    ctrl.set_path(path)
    length = ctrl.s[-1]
    max_time = length / 0.08 + 20.0

    print(f'Pfad "{args.path}": Länge {length:.1f} m')
    print(f'Platzbedarf (Startpose = Ursprung, Blick nach +x):')
    print(f'   x von {path[:, 0].min():+.1f} bis {path[:, 0].max():+.1f} m (vorn)')
    print(f'   y von {path[:, 1].min():+.1f} bis {path[:, 1].max():+.1f} m '
          f'(+ = links)  plus ca. 0,5 m Sicherheitsabstand')
    print(f'Max. Geschwindigkeit {args.vmax} m/s, max. Drehrate {args.wmax} rad/s')

    # --- RViz ---
    viz = None
    if args.viz:
        try:
            viz = RvizViz(path, frame=args.frame)
            print(f'RViz-Visualisierung aktiv (Fixed Frame = {args.frame}).')
        except Exception as exc:
            print(f'WARNUNG: RViz-Visualisierung nicht möglich ({exc!r}).\n'
                  f'         Läuft roscore? Ist ROS1 installiert? Weiter ohne RViz.')
            viz = None

    if real:
        confirm('\nACHTUNG: Der Roboter fährt jetzt WIRKLICH. Fläche frei? '
                'Not-Aus in Reichweite?')
    else:
        print('\n(TROCKENTEST – es wird nichts an den Roboter gesendet.)')

    # --- Logdateien ---
    os.makedirs(args.logdir, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    tag = 'robot' if real else 'dry'
    log_path = os.path.join(args.logdir, f'run_{tag}_{stamp}.csv')
    np.savetxt(log_path.replace('.csv', '_path.csv'), path, delimiter=',',
               header='x,y', comments='')
    logfile = open(log_path, 'w', newline='')
    writer = csv.writer(logfile)
    writer.writerow(['t', 'x', 'y', 'theta', 'v_meas', 'w_meas', 'v_cmd',
                     'w_cmd', 'cross_track', 'remaining', 'solve_ms'])

    # --- Regelschleife ---
    pose = np.zeros(3)                    # x, y, theta (Koppelnavigation)
    cmd = np.zeros(2)
    errs, solves = [], []
    reason = '?'
    t_start = time.monotonic()
    last = t_start
    next_t = t_start
    last_status = 0.0
    tick = 0
    try:
        while True:
            now = time.monotonic()
            if real:                       # echter Roboter: echte Uhr
                dt = now - last
                t = now - t_start
            else:                          # Trockentest: virtuelle Zeit,
                dt = TICK                  # passend zur Simulation
                t = tick * TICK
            last = now

            # 1. Roboter messen, Position fortschreiben (Mittelpunktverfahren)
            v_meas, w_meas = robot.read()
            th_mid = pose[2] + 0.5 * w_meas * dt
            pose[0] += v_meas * np.cos(th_mid) * dt
            pose[1] += v_meas * np.sin(th_mid) * dt
            pose[2] = sim.wrap_angle(pose[2] + w_meas * dt)

            # 1b. RViz: TF jeden Tick
            if viz is not None:
                try:
                    viz.publish_tf(pose)
                except Exception:
                    pass

            # 2. alle 0,1 s: MPC rechnet neu
            if tick % CTRL_EVERY == 0:
                t0 = time.perf_counter()
                control, _pred, _ref, remaining, _ok = ctrl.solve(pose)
                solve_ms = (time.perf_counter() - t0) * 1000.0
                cte = sim.cross_track_error(path, pose[:2])
                errs.append(cte)
                solves.append(solve_ms)

                if viz is not None:
                    try:
                        viz.publish_state(pose, _pred)
                    except Exception:
                        pass

                if remaining < 0.1:
                    reason = 'Ziel erreicht'
                    break
                if cte > ABORT_DISTANCE:
                    reason = f'ABBRUCH: {cte:.2f} m vom Pfad entfernt'
                    break
                if t > max_time:
                    reason = 'ABBRUCH: Zeitlimit'
                    break
                cmd = np.array(control)
                writer.writerow([f'{t:.3f}', f'{pose[0]:.4f}', f'{pose[1]:.4f}',
                                 f'{pose[2]:.4f}', f'{v_meas:.4f}', f'{w_meas:.4f}',
                                 f'{cmd[0]:.4f}', f'{cmd[1]:.4f}', f'{cte:.4f}',
                                 f'{remaining:.3f}', f'{solve_ms:.1f}'])
                if t - last_status >= 1.0:
                    last_status = t
                    print(f't={t:5.1f}s  Pos=({pose[0]:+.2f},{pose[1]:+.2f})  '
                          f'v={v_meas:.2f} w={w_meas:+.2f}  '
                          f'Befehl v={cmd[0]:.2f} w={cmd[1]:+.2f}  '
                          f'Fehler={100 * cte:.0f} cm  Rest={remaining:.1f} m')

            # 3. Befehl senden (alle 20 ms, auch zwischen den MPC-Rechnungen)
            robot.send(cmd[0], cmd[1])
            tick += 1

            next_t += TICK
            delay = next_t - time.monotonic()
            if delay > 0:
                if real or not args.fast:
                    time.sleep(delay)
            else:
                next_t = time.monotonic()     # hinterher: Takt neu aufsetzen
    except KeyboardInterrupt:
        reason = 'Abbruch durch Benutzer (Strg+C)'
    except Exception as exc:
        reason = f'ABBRUCH durch Fehler: {exc!r}'
    finally:
        print('\nSTOPP ...')
        stop_robot(robot)
        logfile.close()

    print('=' * 60)
    print(f'Ergebnis: {reason}')
    if errs:
        e = np.array(errs) * 100
        print(f'Querabweichung laut Schätzung: Ø {e.mean():.1f} cm, max {e.max():.1f} cm')
        print(f'Rechenzeit MPC: Ø {np.mean(solves):.1f} ms, max {np.max(solves):.1f} ms '
              f'(Limit 100 ms)')
    print(f'Geschätzte Endposition: x={pose[0]:+.2f} m, y={pose[1]:+.2f} m, '
          f'Winkel={np.degrees(pose[2]):+.0f} Grad')
    print(f'Soll-Endpunkt:          x={path[-1, 0]:+.2f} m, y={path[-1, 1]:+.2f} m')
    if not real:
        true = robot.sim.state
        print(f'(Trockentest) wahre Position in der Simulation: x={true[0]:+.2f} m, '
              f'y={true[1]:+.2f} m  -> Differenz zur Schätzung '
              f'{np.hypot(*(true[:2] - pose[:2])):.2f} m (Drift der Koppelnavigation)')
    else:
        print('TIPP: Messe jetzt mit dem Zollstock, wo der Roboter WIRKLICH steht, '
              'und vergleiche mit dem Soll-Endpunkt.')
    print(f'Log gespeichert: {log_path}')


if __name__ == '__main__':
    main()