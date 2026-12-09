
#!/usr/bin/env python3

import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize
from scipy.interpolate import CubicSpline

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# ============================================================
# MPC CONFIGURATION
# ============================================================

@dataclass
class MPCConfig:

    horizon: int = 12
    dt: float = 0.25
    control_rate: float = 5.0

    # Robot speed
    max_speed: float = 0.20
    min_speed: float = 0.06
    max_angular_speed: float = 0.65

    # Robot dimensions
    robot_radius: float = 0.42

    # Obstacle dimensions
    obstacle_radius: float = 0.20
    safety_margin: float = 0.15

    # MPC weights
    weight_position: float = 20.0
    weight_heading: float = 2.0
    weight_velocity: float = 1.0
    weight_angular: float = 0.15
    weight_smoothness: float = 0.5
    weight_terminal: float = 30.0

    # Optimization
    max_iterations: int = 60

    # Path
    path_length: float = 6.0
    random_seed: int = 7

    @property
    def safe_distance(self):
        return (
            self.robot_radius
            + self.obstacle_radius
            + self.safety_margin
        )


# ============================================================
# HELPER FUNCTIONS
# ============================================================

def wrap_angle(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def quaternion_to_yaw(q):

    siny_cosp = 2.0 * (
        q.w * q.z + q.x * q.y
    )

    cosy_cosp = 1.0 - 2.0 * (
        q.y * q.y + q.z * q.z
    )

    return math.atan2(siny_cosp, cosy_cosp)


# ============================================================
# MAIN MPC NODE
# ============================================================

class ScoutMiniMPC(Node):

    def __init__(self):

        super().__init__("scout_mini_mpc")

        self.cfg = MPCConfig()

        # ----------------------------------------------------
        # ROS PARAMETERS
        # ----------------------------------------------------

        self.declare_parameter("enable_motion", False)
        self.declare_parameter("cmd_topic", "")
        self.declare_parameter("odom_topic", "")

        self.enable_motion = bool(
            self.get_parameter("enable_motion").value
        )

        self.requested_cmd_topic = str(
            self.get_parameter("cmd_topic").value
        )

        self.requested_odom_topic = str(
            self.get_parameter("odom_topic").value
        )

        self.cmd_pub = None
        self.odom_sub = None

        self.cmd_topic = None
        self.odom_topic = None

        # ----------------------------------------------------
        # ROBOT STATE
        # ----------------------------------------------------

        self.x = None
        self.y = None
        self.yaw = None

        self.initial_pose = None

        self.path = None
        self.path_yaw = None
        self.obstacles = None

        self.path_index = 0

        self.robot_history = []

        self.previous_solution = None

        self.finished = False

        # ----------------------------------------------------
        # MPC PARAMETERS
        # ----------------------------------------------------

        self.n = self.cfg.horizon
        self.dt = self.cfg.dt

        self.safe_distance = self.cfg.safe_distance

        # ----------------------------------------------------
        # TIMERS
        # ----------------------------------------------------

        self.create_timer(
            1.0,
            self.discover_topics
        )

        self.create_timer(
            1.0 / self.cfg.control_rate,
            self.control_loop
        )

        self.get_logger().info(
            "Scout Mini MPC gestartet."
        )

        self.get_logger().info(
            f"Bewegung freigegeben: {self.enable_motion}"
        )

        self.get_logger().info(
            "Warte auf ROS-Topics und Odometrie ..."
        )

    # ========================================================
    # ROS TOPIC DISCOVERY
    # ========================================================

    def discover_topics(self):

        topic_list = self.get_topic_names_and_types()

        if self.odom_sub is None:

            candidates = []

            for name, types in topic_list:

                if "nav_msgs/msg/Odometry" in types:
                    candidates.append(name)

            if self.requested_odom_topic:

                selected = self.requested_odom_topic

            else:

                preferred = [
                    name for name in candidates
                    if "odom" in name.lower()
                ]

                selected = (
                    preferred[0] if preferred
                    else None
                )

            if selected:

                self.odom_topic = selected

                self.odom_sub = self.create_subscription(
                    Odometry,
                    selected,
                    self.odom_callback,
                    10
                )

                self.get_logger().info(
                    f"Odometrie gefunden: {selected}"
                )

        if self.cmd_pub is None:

            candidates = []

            for name, types in topic_list:

                if "geometry_msgs/msg/Twist" in types:
                    candidates.append(name)

            if self.requested_cmd_topic:

                selected = self.requested_cmd_topic

            else:

                preferred = [
                    name for name in candidates
                    if "cmd_vel" in name.lower()
                ]

                selected = (
                    preferred[0] if preferred
                    else None
                )

            if selected:

                self.cmd_topic = selected

                self.cmd_pub = self.create_publisher(
                    Twist,
                    selected,
                    10
                )

                self.get_logger().info(
                    f"Geschwindigkeitsthema gefunden: {selected}"
                )

        if self.odom_sub is None or self.cmd_pub is None:

            self.get_logger().warning(
                "Warte weiterhin auf /odom und /cmd_vel ..."
            )

    # ========================================================
    # ODOMETRY
    # ========================================================

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        self.yaw = quaternion_to_yaw(
            msg.pose.pose.orientation
        )

        self.robot_history.append(
            (self.x, self.y)
        )

        if len(self.robot_history) > 3000:
            self.robot_history.pop(0)

        if self.path is None:

            self.initial_pose = (
                self.x,
                self.y,
                self.yaw
            )

            self.generate_path()

    # ========================================================
    # RANDOM PATH GENERATION
    # ========================================================

    def generate_path(self):

        rng = np.random.default_rng(
            self.cfg.random_seed
        )

        waypoint_x = np.array([
            0.0,
            1.2,
            2.4,
            3.6,
            4.8,
            6.0
        ])

        waypoint_y = np.array([
            0.0,
            rng.uniform(0.3, 0.8),
            rng.uniform(-0.5, 0.5),
            rng.uniform(-0.8, 0.0),
            rng.uniform(0.2, 0.8),
            0.0
        ])

        spline = CubicSpline(
            waypoint_x,
            waypoint_y
        )

        local_x = np.linspace(
            0.0,
            self.cfg.path_length,
            300
        )

        local_y = spline(local_x)

        dx = np.gradient(local_x)
        dy = np.gradient(local_y)

        local_yaw = np.arctan2(
            dy,
            dx
        )

        # Transform local path into odometry frame
        x0, y0, yaw0 = self.initial_pose

        cos_yaw = math.cos(yaw0)
        sin_yaw = math.sin(yaw0)

        world_x = (
            x0
            + cos_yaw * local_x
            - sin_yaw * local_y
        )

        world_y = (
            y0
            + sin_yaw * local_x
            + cos_yaw * local_y
        )

        self.path = np.column_stack(
            (world_x, world_y)
        )

        self.path_yaw = local_yaw + yaw0

        # Virtual obstacles, not sensor detections
        obstacle_indices = [105, 205]

        self.obstacles = self.path[
            obstacle_indices
        ].copy()

        self.get_logger().info(
            "Zufällige Fahrstrecke erstellt."
        )

        for i, obstacle in enumerate(self.obstacles):

            self.get_logger().info(
                f"Hindernis {i + 1}: "
                f"x={obstacle[0]:.2f} m, "
                f"y={obstacle[1]:.2f} m"
            )

        self.get_logger().info(
            f"Sicherheitsabstand: "
            f"{self.safe_distance:.2f} m"
        )

    # ========================================================
    # REFERENCE GENERATION
    # ========================================================

    def get_reference(self):

        distances = np.linalg.norm(
            self.path - np.array([self.x, self.y]),
            axis=1
        )

        start = max(
            0,
            self.path_index - 5
        )

        end = min(
            len(self.path),
            self.path_index + 60
        )

        nearest = start + np.argmin(
            distances[start:end]
        )

        self.path_index = max(
            self.path_index,
            nearest
        )

        spacing = np.mean(
            np.linalg.norm(
                np.diff(self.path, axis=0),
                axis=1
            )
        )

        distance_per_step = (
            self.cfg.max_speed * self.dt
        )

        index_step = max(
            1,
            int(distance_per_step / spacing)
        )

        indices = [
            min(
                self.path_index + k * index_step,
                len(self.path) - 1
            )
            for k in range(self.n)
        ]

        reference_positions = self.path[indices]
        reference_yaws = self.path_yaw[indices]

        return reference_positions, reference_yaws

    # ========================================================
    # ADAPTIVE SPEED
    # ========================================================

    def calculate_reference_speed(self):

        i1 = min(
            self.path_index + 2,
            len(self.path) - 1
        )

        i2 = min(
            self.path_index + 10,
            len(self.path) - 1
        )

        heading_change = abs(
            wrap_angle(
                self.path_yaw[i2]
                - self.path_yaw[i1]
            )
        )

        distance = np.linalg.norm(
            self.path[i2] - self.path[i1]
        )

        curvature = heading_change / max(
            distance,
            0.1
        )

        speed = (
            self.cfg.max_speed
            / (1.0 + 1.5 * curvature)
        )

        return float(
            np.clip(
                speed,
                self.cfg.min_speed,
                self.cfg.max_speed
            )
        )

    # ========================================================
    # MPC PREDICTION
    # ========================================================

    def predict_trajectory(self, controls):

        controls = np.asarray(
            controls
        ).reshape(self.n, 2)

        states = []

        x = self.x
        y = self.y
        yaw = self.yaw

        for v, w in controls:

            x += (
                v * math.cos(yaw) * self.dt
            )

            y += (
                v * math.sin(yaw) * self.dt
            )

            yaw = wrap_angle(
                yaw + w * self.dt
            )

            states.append(
                [x, y, yaw]
            )

        return np.asarray(states)

    # ========================================================
    # MPC COST FUNCTION
    # ========================================================

    def objective(
        self,
        controls,
        reference,
        reference_yaw,
        reference_speed
    ):

        controls = np.asarray(
            controls
        ).reshape(self.n, 2)

        predicted = self.predict_trajectory(
            controls.flatten()
        )

        cost = 0.0

        for k in range(self.n):

            position_error = (
                predicted[k, :2] - reference[k]
            )

            heading_error = wrap_angle(
                predicted[k, 2] - reference_yaw[k]
            )

            velocity_error = (
                controls[k, 0] - reference_speed
            )

            angular_velocity = controls[k, 1]

            cost += (
                self.cfg.weight_position
                * np.dot(position_error, position_error)
            )

            cost += (
                self.cfg.weight_heading
                * heading_error ** 2
            )

            cost += (
                self.cfg.weight_velocity
                * velocity_error ** 2
            )

            cost += (
                self.cfg.weight_angular
                * angular_velocity ** 2
            )

            if k > 0:

                difference = (
                    controls[k] - controls[k - 1]
                )

                cost += (
                    self.cfg.weight_smoothness
                    * np.dot(difference, difference)
                )

        terminal_error = (
            predicted[-1, :2] - reference[-1]
        )

        cost += (
            self.cfg.weight_terminal
            * np.dot(terminal_error, terminal_error)
        )

        return float(cost)

    # ========================================================
    # OBSTACLE CONSTRAINTS
    # ========================================================

    def obstacle_constraints(self, controls):

        if self.obstacles is None or len(self.obstacles) == 0:
            return np.ones(self.n)

        predicted = self.predict_trajectory(
            controls
        )

        values = []

        for state in predicted:

            robot_position = state[:2]

            for obstacle in self.obstacles:

                distance_squared = np.sum(
                    (robot_position - obstacle) ** 2
                )

                values.append(
                    distance_squared - self.safe_distance ** 2
                )

        return np.asarray(values)

    # ========================================================
    # SOLVE MPC
    # ========================================================

    def solve_mpc(self):

        reference, reference_yaw = (
            self.get_reference()
        )

        reference_speed = (
            self.calculate_reference_speed()
        )

        if self.previous_solution is None:

            initial_guess = np.zeros(
                (self.n, 2)
            )

            initial_guess[:, 0] = reference_speed

        else:

            initial_guess = np.vstack([
                self.previous_solution[1:],
                self.previous_solution[-1]
            ])

        initial_guess = initial_guess.flatten()

        bounds = []

        for _ in range(self.n):

            bounds.append(
                (0.0, self.cfg.max_speed)
            )

            bounds.append(
                (
                    -self.cfg.max_angular_speed,
                    self.cfg.max_angular_speed
                )
            )

        result = minimize(
            self.objective,
            initial_guess,
            args=(
                reference,
                reference_yaw,
                reference_speed
            ),
            method="SLSQP",
            bounds=bounds,
            constraints=[
                {
                    "type": "ineq",
                    "fun": self.obstacle_constraints
                }
            ],
            options={
                "maxiter": self.cfg.max_iterations,
                "ftol": 1e-3,
                "disp": False
            }
        )

        if not result.success:

            self.get_logger().warning(
                f"MPC Optimierung fehlgeschlagen: "
                f"{result.message}"
            )

            self.previous_solution = None

            return None

        solution = result.x.reshape(
            self.n,
            2
        )

        self.previous_solution = solution

        return solution

    # ========================================================
    # PUBLISH VELOCITY
    # ========================================================

    def publish_velocity(self, v, w):

        if self.cmd_pub is None:
            return

        msg = Twist()

        msg.linear.x = float(v)
        msg.angular.z = float(w)

        self.cmd_pub.publish(msg)

    def stop_robot(self):

        self.publish_velocity(0.0, 0.0)

    # ========================================================
    # MAIN CONTROL LOOP
    # ========================================================

    def control_loop(self):

        if self.cmd_pub is None:
            return

        if self.x is None:
            return

        if self.path is None:
            self.stop_robot()
            return

        if self.finished:
            self.stop_robot()
            return

        # Check if path is completed
        goal = self.path[-1]

        distance_to_goal = np.linalg.norm(
            np.array([self.x, self.y]) - goal
        )

        if distance_to_goal < 0.25:

            self.finished = True
            self.stop_robot()

            self.get_logger().info(
                "Ziel erreicht. Roboter gestoppt."
            )

            return

        # Solve MPC
        solution = self.solve_mpc()

        if solution is None:

            self.stop_robot()

            self.get_logger().warning(
                "Roboter gestoppt: Keine gültige MPC-Lösung."
            )

            return

        # First control action
        v = float(solution[0, 0])
        w = float(solution[0, 1])

        # Preview mode: do not move the robot
        if self.enable_motion:

            self.publish_velocity(v, w)

        else:

            self.stop_robot()

        self.get_logger().info(
            f"v={v:.3f} m/s | "
            f"w={w:.3f} rad/s | "
            f"Index={self.path_index}"
        )

    # ========================================================
    # SHUTDOWN
    # ========================================================

    def destroy_node(self):

        if self.cmd_pub is not None:

            for _ in range(5):
                self.stop_robot()
                time.sleep(0.05)

        super().destroy_node()


# ============================================================
# MAIN
# ============================================================

def main(args=None):

    rclpy.init(args=args)

    node = ScoutMiniMPC()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        print("\nProgramm wird beendet ...")

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()
