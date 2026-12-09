
#!/usr/bin/env python3

import time
import numpy as np
import rclpy

from nav_msgs.msg import Odometry
from mpc_simulation import MPCController, MPCConfig, resample, wrap_angle
from scout_control import ScoutController


# -------------------- Einstellungen --------------------

PATH_LENGTH = 2.0
MAX_SPEED = 0.20
MAX_TURN = 0.50

CONTROL_DT = 0.10
PUBLISH_RATE = 0.02
MAX_RUNTIME = 30.0


def quaternion_to_yaw(q):
    return np.arctan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y**2 + q.z**2)
    )


def main():

    rclpy.init()

    ctrl = ScoutController(
        "/cmd_vel",
        max_linear=MAX_SPEED,
        max_angular=MAX_TURN
    )

    odom = {
        "x": None,
        "y": None,
        "yaw": None,
        "time": 0.0
    }

    def odom_callback(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        odom["x"] = p.x
        odom["y"] = p.y
        odom["yaw"] = quaternion_to_yaw(q)
        odom["time"] = time.monotonic()

    ctrl.node.create_subscription(
        Odometry, "/odom", odom_callback, 10
    )

    mpc = None
    last_v = 0.0
    last_w = 0.0

    try:
        print("Warte auf /cmd_vel und /odom ...")
        ctrl.wait_for_subscriber()

        # Erste Odometrie abwarten
        start_wait = time.monotonic()

        while odom["x"] is None:
            rclpy.spin_once(ctrl.node, timeout_sec=0.1)

            if time.monotonic() - start_wait > 10:
                raise RuntimeError("Keine Daten auf /odom!")

        # Startpose speichern
        x0 = odom["x"]
        y0 = odom["y"]
        yaw0 = odom["yaw"]

        print("Odometrie empfangen.")
        print(f"Startposition: x={x0:.2f}, y={y0:.2f}")
        print("Referenzpfad: 2 Meter geradeaus")

        # MPC-Konfiguration
        cfg = MPCConfig(
            max_v=MAX_SPEED,
            max_w=MAX_TURN,
            min_speed=0.05,
            control_dt=CONTROL_DT,
            latency=0.05,
            max_acc=0.3,
            max_dec=0.3,
            acc_limit_v=0.5,
            acc_limit_w=1.0
        )

        mpc = MPCController(cfg)

        path = resample(
            np.array([
                [0.0, 0.0],
                [PATH_LENGTH, 0.0]
            ]),
            0.05
        )

        mpc.set_path(path)

        print("\nMPC bereit.")
        input("Fläche frei und Not-Aus bereit? ENTER zum Starten: ")

        start_time = time.monotonic()
        next_control = start_time
        iteration = 0

        print("\nScout Mini startet ...")

        while time.monotonic() - start_time < MAX_RUNTIME:

            rclpy.spin_once(
                ctrl.node,
                timeout_sec=PUBLISH_RATE
            )

            now = time.monotonic()

            # Sicherheitsprüfung: Odometrie muss aktuell sein
            if now - odom["time"] > 0.5:
                raise RuntimeError("Odometrie verloren!")

            # Lokale Position relativ zur Startpose
            dx = odom["x"] - x0
            dy = odom["y"] - y0

            x = np.cos(yaw0) * dx + np.sin(yaw0) * dy
            y = -np.sin(yaw0) * dx + np.cos(yaw0) * dy
            yaw = wrap_angle(odom["yaw"] - yaw0)

            state = np.array([x, y, yaw])

            # MPC alle 0,1 Sekunden neu berechnen
            if now >= next_control:

                command, prediction, reference, remaining, ok = (
                    mpc.solve(state)
                )

                if not ok:
                    raise RuntimeError("MPC-Optimierung fehlgeschlagen!")

                last_v = float(command[0])
                last_w = float(command[1])

                next_control = now + CONTROL_DT
                iteration += 1

                print(
                    f"\rx={x:.2f} m | y={y:.2f} m | "
                    f"v={last_v:.2f} m/s | "
                    f"w={last_w:.2f} rad/s | "
                    f"Rest={remaining:.2f} m",
                    end="",
                    flush=True
                )

                # Ziel erreicht
                if remaining < 0.10:
                    print("\nZiel erreicht!")
                    break

            # Letzten Befehl kontinuierlich senden
            ctrl.send(last_v, last_w)

        else:
            print("\nMaximale Laufzeit erreicht.")

    except KeyboardInterrupt:
        print("\nAbbruch durch Benutzer.")

    except Exception as exc:
        print(f"\nFEHLER: {exc}")

    finally:
        print("\nRoboter wird gestoppt.")
        ctrl.stop(repeats=15)
        ctrl.destroy()
        rclpy.shutdown()
        print("Programm beendet.")


if __name__ == "__main__":
    main()
