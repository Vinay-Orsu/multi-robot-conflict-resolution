#!/usr/bin/env python3

import sys, os
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

import rclpy
from rclpy.parameter import Parameter
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import cvxpy as cp
from ament_index_python.packages import get_package_share_directory

# Local import
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config
from conflict_resolution_in_warehouse_robotics.utils.math import get_configurations, yaw_from_quat, clamp

# Global config
CONFIG = get_params_config()

@dataclass
class NeighborState:
    """
    Neighbor robot state.
    
    Attributes:
        name (str): neighbor robot name (e.g., "turtle1")
        x (float): x position in world frame
        y (float): y position in world frame
        yaw (float): yaw angle in world frame
        vx (float): x velocity in world frame
        vy (float): y velocity in world frame
        stamp_sec (float): timestamp of last update (seconds since epoch)
    """
    name: str
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    stamp_sec: float


class ResolutionNode(Node):
    def __init__(self):
        # Namespace is injected via env var in the launch file for this draft
        ns = os.environ.get("ROBOT_NAMESPACE", "").strip("/")
        node_name = "resolution_node"
        super().__init__(node_name, namespace=ns if ns else None)

        # Identify robot id if possible (used for deterministic tie-break).
        rid_env = os.environ.get("ROBOT_ID", "")
        try:
            self.robot_id = int(rid_env)
        except Exception:
            # derive from namespace "turtleX" if present
            self.robot_id = int(ns.replace("turtle", "")) if ns.startswith("turtle") and ns[6:].isdigit() else 0

        # ---------- Parameters ----------
        self.declare_parameter("delta", 0.28)  # safety distance (m)
        self.declare_parameter("alpha", 2.0)   # CBF gain
        self.declare_parameter("v_min", 0.0)
        self.declare_parameter("v_max", 0.5)
        self.declare_parameter("w_min", -1.5)
        self.declare_parameter("w_max", 1.5)

        # QP weights
        self.declare_parameter("lambda_w", 0.2)
        self.declare_parameter("rho_safe", 1e4)
        self.declare_parameter("rho_live", 1e2)

        # Lidar subsampling
        self.declare_parameter("forward_arc_deg", 60.0)  # +/- arc/2
        self.declare_parameter("max_points", 24)         # number of constraints
        self.declare_parameter("rmax_use", 3.0)          # ignore farther points

        # Liveness (optional)
        self.declare_parameter("enable_liveness", True)
        self.declare_parameter("neighbor_names", [])     # e.g., ["turtle0","turtle1"]
        self.declare_parameter("neighbor_radius", 1.5)   # consider neighbors within this distance (m)
        self.declare_parameter("deadlock_angle_thresh", 0.35)  # rad
        self.declare_parameter("deadlock_speed_thresh", 0.12)  # m/s
        self.declare_parameter("kappa", 0.10)            # m/s speed split
        self.declare_parameter("hold_dominant_neighbor_sec", 0.7)

        # Use sim time
        self.set_parameters([Parameter("use_sim_time", True)])

        # ---------- State ----------
        self.latest_scan: Optional[LaserScan] = None
        self.latest_nominal: Twist = Twist()
        self.odom: Optional[Odometry] = None
        self.neighbors: dict[str, NeighborState] = {}
        self._dominant_neighbor: Optional[str] = None
        self._dominant_until: float = 0.0

        # ---------- ROS I/O ----------
        self.sub_scan = self.create_subscription(LaserScan, "scan", self._on_scan, 10)
        self.sub_cmd = self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.sub_odom = self.create_subscription(Odometry, "odom", self._on_odom, 10)

        self.pub_cmd = self.create_publisher(Twist, "cmd_vel_filtered", 10)

        # Neighbor subscriptions (absolute topic names)
        enable_liveness = bool(self.get_parameter("enable_liveness").value)
        neighbor_names = list(self.get_parameter("neighbor_names").value)
        if enable_liveness and neighbor_names:
            for name in neighbor_names:
                # do not subscribe to self
                if name.strip("/") == (ns if ns else name.strip("/")):
                    continue
                topic = f"/{name}/odom"
                self.create_subscription(Odometry, topic, lambda msg, n=name: self._on_neighbor_odom(n, msg), 10)

        # ---------- QP template (if cvxpy available) ----------
        self._qp_ready = False
        self._build_qp_template()

        self.timer = self.create_timer(0.05, self._step)  # 20 Hz
        self.get_logger().info(
            f"LivePointNode started in namespace='{ns}', robot_id={self.robot_id}"
        )

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    # ---------------- callbacks ----------------
    def _on_scan(self, msg: LaserScan):
        """
        Update latest scan.

        Args:
            msg (LaserScan): laser scan message
        """
        self.latest_scan = msg

    def _on_cmd(self, msg: Twist):
        """
        Update nominal command.

        Args:
            msg (Twist): command velocity message
        """
        self.latest_nominal = msg

    def _on_odom(self, msg: Odometry):
        """
        Update own odometry.

        Args:
            msg (Odometry): odometry message"""
        self.odom = msg

    def _on_neighbor_odom(self, name: str, msg: Odometry):
        """
        Update neighbor state from odometry message.
        
        Args:
            name (str): neighbor robot name (e.g., "turtle1")
            msg (Odometry): odometry message
        """
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quat(q)
        # Odometry twist is usually in child frame; rotate into world/odom frame using yaw.
        vx_body = msg.twist.twist.linear.x
        vy_body = msg.twist.twist.linear.y
        vx = np.cos(yaw) * vx_body - np.sin(yaw) * vy_body
        vy = np.sin(yaw) * vx_body + np.cos(yaw) * vy_body
        self.neighbors[name] = NeighborState(
            name=name,
            x=float(p.x),
            y=float(p.y),
            yaw=float(yaw),
            vx=float(vx),
            vy=float(vy),
            stamp_sec=self._now_sec(),
        )

    # ---------------- QP ----------------
    def _build_qp_template(self):
        """
        Build cvxpy QP template with decision variables and parameters.
        Constraints will be built dynamically per cycle.
        """
        # Decision variables
        self._v = cp.Variable()
        self._w = cp.Variable()
        self._s_safe = cp.Variable(nonneg=True)
        self._s_live = cp.Variable(nonneg=True)

        # Parameters
        self._v_nom = cp.Parameter()
        self._w_nom = cp.Parameter()
        self._sigma = cp.Parameter()   # +/-1
        self._v_j = cp.Parameter()
        self._kappa = cp.Parameter()
        self._deadlock_on = cp.Parameter(nonneg=True)  # 0 or 1 (we'll gate constraint by multiplying RHS)

        # We will create constraints list dynamically per cycle because lidar constraints change.
        self._qp_ready = True

    # ---------------- helper: lidar subsampling ----------------
    def _scan_to_points(self, scan: LaserScan) -> np.ndarray:
        """
        Convert scan to a reduced set of points in robot frame:
        - within +/- forward_arc/2
        - within rmax_use
        - choose up to max_points closest points
        Returns array shape (M,2) [x,y] with x>0.

        Args:
            scan (LaserScan): LaserScan message

        Returns:
            np.ndarray of shape (M,2)
        """
        arc_deg = float(self.get_parameter("forward_arc_deg").value)
        max_pts = int(self.get_parameter("max_points").value)
        rmax_use = float(self.get_parameter("rmax_use").value)

        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        ranges = np.array(scan.ranges, dtype=np.float64)

        # filter finite
        finite = np.isfinite(ranges)
        ranges = ranges[finite]
        angles = angles[finite]

        # forward arc
        half = np.radians(arc_deg) / 2.0
        arc = np.logical_and(angles >= -half, angles <= half)
        ranges = ranges[arc]
        angles = angles[arc]

        # range cutoff
        good = np.logical_and(ranges > 0.01, ranges <= rmax_use)
        ranges = ranges[good]
        angles = angles[good]

        if ranges.size == 0:
            return np.zeros((0, 2), dtype=np.float64)

        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)

        # keep x>0
        mask = x > 0.0
        x = x[mask]
        y = y[mask]
        if x.size == 0:
            return np.zeros((0, 2), dtype=np.float64)

        # choose closest max_pts by range (x^2+y^2)
        d2 = x*x + y*y
        idx = np.argsort(d2)[:max_pts]
        return np.stack([x[idx], y[idx]], axis=1)

    # ---------------- deadlock detection ----------------
    def _select_dominant_neighbor(self) -> Tuple[bool, Optional[str], float, float]:
        """
        Select dominant neighbor if any deadlock-like situation detected.

        Returns:
            deadlock: bool, whether deadlock-like situation detected
            dominant_neighbor_name: Optional[str], name of dominant neighbor if any
            vj_speed: float, speed of dominant neighbor
            sigma: float, +1 if self has priority, -1 if neighbor has priority
        """
        if self.odom is None:
            return False, None, 0.0, 1.0

        enable = bool(self.get_parameter("enable_liveness").value)
        if not enable or not self.neighbors:
            return False, None, 0.0, 1.0

        # Hysteresis: keep current dominant for a bit
        now = self._now_sec()
        if self._dominant_neighbor and now < self._dominant_until and self._dominant_neighbor in self.neighbors:
            n = self.neighbors[self._dominant_neighbor]
            vj = np.hypot(n.vx, n.vy)
            sigma = 1.0 if self.robot_id < int(n.name.replace("turtle","")) else -1.0
            return True, self._dominant_neighbor, vj, sigma

        # own pose and velocity in world
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = yaw_from_quat(q)
        vx_body = self.odom.twist.twist.linear.x
        vy_body = self.odom.twist.twist.linear.y
        vx = np.cos(yaw) * vx_body - np.sin(yaw) * vy_body
        vy = np.sin(yaw) * vx_body + np.cos(yaw) * vy_body
        vi = np.array([vx, vy], dtype=np.float64)

        R = float(self.get_parameter("neighbor_radius").value)
        ang_th = float(self.get_parameter("deadlock_angle_thresh").value)
        sp_th = float(self.get_parameter("deadlock_speed_thresh").value)

        best = None
        best_score = -1.0

        for name, n in self.neighbors.items():
            # skip stale
            if now - n.stamp_sec > 0.5:
                continue

            dp = np.array([n.x - float(p.x), n.y - float(p.y)], dtype=np.float64)
            dist = float(np.linalg.norm(dp))
            if dist <= 1e-6 or dist > R:
                continue

            vj = np.array([n.vx, n.vy], dtype=np.float64)
            vrel = vj - vi

            vrel_norm = float(np.linalg.norm(vrel))
            if vrel_norm <= 1e-6:
                continue

            # angle between dp and vrel
            cosang = float(np.dot(dp, vrel) / (dist * vrel_norm + 1e-9))
            cosang = clamp(cosang, -1.0, 1.0)
            ang = np.acos(cosang)

            # deadlock-like if angle small and both slow
            if ang > ang_th:
                continue

            if float(np.linalg.norm(vi)) > sp_th and float(np.linalg.norm(vj)) > sp_th:
                # both moving reasonably -> less likely a deadlock
                continue

            # score: prefer closer and more symmetric
            score = (1.0 / (dist + 1e-3)) + (1.0 / (ang + 1e-3))
            if score > best_score:
                best_score = score
                best = (name, dist, float(np.linalg.norm(vj)))

        if best is None:
            return False, None, 0.0, 1.0

        dom_name, _, vj_speed = best
        # deterministic tie-break based on integer id in "turtleK"
        try:
            j_id = int(dom_name.replace("turtle", ""))
        except Exception:
            j_id = 0
        sigma = 1.0 if self.robot_id < j_id else -1.0

        hold = float(self.get_parameter("hold_dominant_neighbor_sec").value)
        self._dominant_neighbor = dom_name
        self._dominant_until = now + hold
        return True, dom_name, vj_speed, sigma

    # ---------------- main step ----------------
    def _step(self):
        if self.latest_scan is None:
            return

        # Nominal commands (assume Twist: linear.x, angular.z)
        v_nom = float(self.latest_nominal.linear.x)
        w_nom = float(self.latest_nominal.angular.z)

        # Build lidar constraints set
        pts = self._scan_to_points(self.latest_scan)

        # Liveness decision
        deadlock, dom, vj, sigma = self._select_dominant_neighbor()
        kappa = float(self.get_parameter("kappa").value)

        # Solve QP if available, else reactive fallback
        v, w, s_safe, s_live, status = self._solve_qp(pts, v_nom, w_nom, deadlock, vj, sigma, kappa)

        # Publish
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub_cmd.publish(cmd)


    def _solve_qp(
            self, 
            pts: np.ndarray,
            v_nom: float, 
            w_nom: float,
            deadlock: bool, 
            vj_speed: float, 
            sigma: float, 
            kappa: float
        ) -> Tuple[float, float, float, float, str]:
        """
        Solve the quadratic program for velocity commands.
        
        Args:
            pts (np.ndarray): np.ndarray of shape (M,2) lidar points in robot frame
            v_nom (float): nominal forward speed
            w_nom (float): nominal angular speed
            deadlock (bool): whether deadlock-like situation detected
            vj_speed (float): speed of dominant neighbor
            sigma (float): +1 if self has priority, -1 if neighbor has priority
            kappa (float): speed split parameter
            
        Returns:
            v (float): filtered forward speed
            w (float): filtered angular speed
            s_safe (float): safety slack
            s_live (float): liveness slack
            status (str): solver status string
        """
        delta = float(self.get_parameter("delta").value)
        alpha = float(self.get_parameter("alpha").value)
        v_min = float(self.get_parameter("v_min").value)
        v_max = float(self.get_parameter("v_max").value)
        w_min = float(self.get_parameter("w_min").value)
        w_max = float(self.get_parameter("w_max").value)

        lam_w = float(self.get_parameter("lambda_w").value)
        rho_safe = float(self.get_parameter("rho_safe").value)
        rho_live = float(self.get_parameter("rho_live").value)

        # Gate liveness: yield-only (sigma<0 yields), else no liveness constraint.
        enable_live = bool(self.get_parameter("enable_liveness").value)
        live_active = bool(deadlock and enable_live and (sigma < 0.0))

        # Build constraints
        constraints = [
            self._v >= v_min, self._v <= v_max,
            self._w >= w_min, self._w <= w_max,
        ]

        delta2 = delta * delta
        # Safety constraints (linear in v + s_safe)
        for xk, yk in pts:
            hk = xk*xk + yk*yk - delta2
            constraints.append((-2.0 * xk) * self._v + self._s_safe >= -alpha * hk)

        # Liveness constraint (yield-only)
        if live_active:
            constraints.append(self._v - self._s_live <= float(vj_speed) - float(kappa))
            # Explanation: v <= vj - kappa + s_live  ==> v - s_live <= vj - kappa
        # else no constraint; s_live will be driven to 0 by objective.

        # Objective
        objective = cp.Minimize(
            cp.square(self._v - float(v_nom)) +
            lam_w * cp.square(self._w - float(w_nom)) +
            rho_safe * cp.square(self._s_safe) +
            rho_live * cp.square(self._s_live)
        )
        prob = cp.Problem(objective, constraints)
        prob.solve(solver=cp.OSQP, warm_start=True, verbose=False)

        if prob.status not in ("optimal", "optimal_inaccurate") or self._v.value is None:
            # Conservative fallback
            v, w = 0.0, 0.0
            return v, w, float("inf"), float("inf"), prob.status

        return (float(self._v.value), float(self._w.value),
                float(self._s_safe.value), float(self._s_live.value),
                prob.status)


def main():
    rclpy.init()
    node = ResolutionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
