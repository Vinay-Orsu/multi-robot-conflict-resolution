#!/usr/bin/env python3
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

import cvxpy as cp

# Your helpers (keep these)
from conflict_resolution_in_warehouse_robotics.utils.math import quat_to_yaw, clamp


@dataclass
class NeighborState:
    name: str
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    stamp_sec: float


def cross2(a: np.ndarray, b: np.ndarray) -> float:
    return float(a[0] * b[1] - a[1] * b[0])


class LivePointFilterNode(Node):
    """
    LIVEPOINT-style cmd_vel filter for differential drive:
      - Safety constraints from lidar points (in base frame)
      - Optional liveness / yielding based on dominant neighbor selection
    """

    def __init__(self) -> None:
        super().__init__("livepoint_filter")

        # ---------- Parameters ----------
        # Safety
        self.declare_parameter("delta", 0.20)     # [m]
        self.declare_parameter("alpha", 1.0)      # CBF gain
        self.declare_parameter("tau", 0.10)       # inflation horizon for delta_eff = delta + tau * max(0,v_nom)

        # Bounds
        self.declare_parameter("v_min", 0.0)
        self.declare_parameter("v_max", 0.8)
        self.declare_parameter("w_min", -2.5)
        self.declare_parameter("w_max", 2.5)

        # Objective weights
        self.declare_parameter("lambda_w", 0.25)
        self.declare_parameter("rho_safe", 1e4)
        self.declare_parameter("rho_live", 1e4)

        # Lidar usage
        self.declare_parameter("lidar_max_points", 32)     # max points used as safety constraints
        self.declare_parameter("lidar_forward_only", False)  # if True, use only x>0 points
        self.declare_parameter("lidar_min_range", 0.05)    # discard too-close readings
        self.declare_parameter("lidar_max_range", 12.0)    # discard beyond this (also used if scan.range_max is inf)

        # Liveness (dominant neighbor / yielding)
        self.declare_parameter("enable_liveness", True)
        self.declare_parameter("neighbor_names", [])       # list[str], e.g. ["turtle0","turtle1",...]
        self.declare_parameter("deadlock_dist", 1.5)       # neighbor considered if within this distance
        self.declare_parameter("stale_neighbor_sec", 0.5)  # ignore old neighbor odom
        self.declare_parameter("hold_dominant_sec", 0.8)   # hysteresis: keep dominant neighbor for this long
        self.declare_parameter("yield_speed", 0.03)        # absolute speed cap for yielders
        self.declare_parameter("tie_break_low_id_wins", True)  # deterministic priority by robot_id
        self.declare_parameter("robot_id", -1)             # set explicitly if you don't use namespace parsing

        # Optional: progress-based deadlock trigger
        self.declare_parameter("use_progress_deadlock", True)
        self.declare_parameter("progress_speed_thresh", 0.05)  # considered stuck if |v| below
        self.declare_parameter("progress_nom_thresh", 0.15)    # considered trying if v_nom above
        self.declare_parameter("progress_time_sec", 0.6)       # both stuck for this long -> deadlock

        # ---------- Identify robot id ----------
        rid_param = int(self.get_parameter("robot_id").value)
        if rid_param >= 0:
            self.robot_id = rid_param
        else:
            ns = self.get_namespace().strip("/")
            # Common patterns: "/turtle0", "/robot1", "/tb3_2" etc.
            # Best effort: extract trailing integer.
            self.robot_id = self._extract_trailing_int(ns) if ns else 0

        # ---------- State ----------
        self.latest_scan: Optional[LaserScan] = None
        self.latest_nominal: Twist = Twist()
        self.odom: Optional[Odometry] = None

        self.neighbors: Dict[str, NeighborState] = {}
        self._dominant_neighbor: Optional[str] = None
        self._dominant_until: float = 0.0

        # progress-based deadlock timers
        self._stuck_time: float = 0.0

        # ---------- ROS I/O ----------
        self.sub_scan = self.create_subscription(LaserScan, "scan", self._on_scan, 10)
        self.sub_cmd = self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.sub_odom = self.create_subscription(Odometry, "odom", self._on_odom, 10)

        self.pub_cmd = self.create_publisher(Twist, "cmd_vel_filtered", 10)

        # neighbor odom subscriptions
        self._setup_neighbor_subs()

        # timer (20 Hz)
        self.timer = self.create_timer(0.05, self._step)

        self.get_logger().info(
            f"LivePointFilterNode started ns='{self.get_namespace()}' robot_id={self.robot_id}"
        )

    # ------------------ ROS callbacks ------------------

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def _on_cmd(self, msg: Twist) -> None:
        self.latest_nominal = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _on_neighbor_odom(self, name: str, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        # Twist in child frame; rotate into world
        vx_body = msg.twist.twist.linear.x
        vy_body = msg.twist.twist.linear.y
        vx = math.cos(yaw) * vx_body - math.sin(yaw) * vy_body
        vy = math.sin(yaw) * vx_body + math.cos(yaw) * vy_body

        self.neighbors[name] = NeighborState(
            name=name,
            x=float(p.x), y=float(p.y), yaw=float(yaw),
            vx=float(vx), vy=float(vy),
            stamp_sec=self._now_sec(),
        )

    # ------------------ Main step ------------------

    def _step(self) -> None:
        if self.latest_scan is None:
            return

        # Nominal cmd_vel
        v_nom = float(self.latest_nominal.linear.x)
        w_nom = float(self.latest_nominal.angular.z)

        # Lidar points -> constraints
        pts = self._scan_to_points(self.latest_scan)

        # Liveness decision (dominant neighbor + yield flag)
        deadlock_on, yields, neighbor_v = self._liveness_decision(v_nom)

        # Solve QP
        v, w, status = self._solve_qp(
            pts=pts,
            v_nom=v_nom,
            w_nom=w_nom,
            deadlock_on=deadlock_on,
            yields=yields,
            neighbor_v=neighbor_v,
        )

        # publish
        out = Twist()
        out.linear.x = float(v)
        out.angular.z = float(w)
        self.pub_cmd.publish(out)

        # (Optional) occasional debug
        # self.get_logger().info(f"v_nom={v_nom:.2f} -> v={v:.2f} deadlock={deadlock_on} yields={yields} {status}")

    # ------------------ QP ------------------

    def _solve_qp(
        self,
        pts: np.ndarray,
        v_nom: float,
        w_nom: float,
        deadlock_on: bool,
        yields: bool,
        neighbor_v: float,
    ) -> Tuple[float, float, str]:
        """
        QP variables: v, w, s_safe>=0, s_live>=0

        minimize (v-vnom)^2 + lam_w (w-wnom)^2 + rho_safe s_safe^2 + rho_live s_live^2
        s.t.  (-2 xk) v + s_safe >= -alpha*(xk^2+yk^2 - delta_eff^2)   for all pts
              if deadlock_on and yields:  v - s_live <= yield_speed    (absolute cap)
              bounds on v,w
        """
        delta = float(self.get_parameter("delta").value)
        alpha = float(self.get_parameter("alpha").value)
        tau = float(self.get_parameter("tau").value)

        v_min = float(self.get_parameter("v_min").value)
        v_max = float(self.get_parameter("v_max").value)
        w_min = float(self.get_parameter("w_min").value)
        w_max = float(self.get_parameter("w_max").value)

        lam_w = float(self.get_parameter("lambda_w").value)
        rho_safe = float(self.get_parameter("rho_safe").value)
        rho_live = float(self.get_parameter("rho_live").value)

        yield_speed = float(self.get_parameter("yield_speed").value)

        delta_eff = delta + tau * max(0.0, v_nom)
        delta2 = delta_eff * delta_eff

        # decision variables
        v = cp.Variable()
        w = cp.Variable()
        s_safe = cp.Variable(nonneg=True)
        s_live = cp.Variable(nonneg=True)

        constraints = [
            v >= v_min, v <= v_max,
            w >= w_min, w <= w_max,
        ]

        # Safety constraints
        # NOTE: This is the same point-cloud CBF inequality as in your Pygame code.
        for xk, yk in pts:
            hk = xk * xk + yk * yk - delta2
            constraints.append((-2.0 * xk) * v + s_safe >= -alpha * hk)

        # Liveness (yield-only): absolute cap works even when everyone is stopped.
        if deadlock_on and yields:
            constraints.append(v - s_live <= yield_speed)

        objective = cp.Minimize(
            cp.square(v - v_nom)
            + lam_w * cp.square(w - w_nom)
            + rho_safe * cp.square(s_safe)
            + rho_live * cp.square(s_live)
        )

        prob = cp.Problem(objective, constraints)

        try:
            prob.solve(solver=cp.OSQP, warm_start=True, verbose=False)
        except Exception as e:
            self.get_logger().warn(f"QP solve exception: {e}")
            return 0.0, 0.0, "exception"

        if prob.status not in ("optimal", "optimal_inaccurate") or v.value is None or w.value is None:
            return 0.0, 0.0, prob.status

        # clamp
        v_out = float(clamp(float(v.value), v_min, v_max))
        w_out = float(clamp(float(w.value), w_min, w_max))
        return v_out, w_out, prob.status

    # ------------------ Lidar processing ------------------

    def _scan_to_points(self, scan: LaserScan) -> np.ndarray:
        """
        Convert LaserScan to (M,2) points in robot frame.

        Uses:
          - finite ranges
          - [lidar_min_range, lidar_max_range]
          - optional forward-only x>0
          - subsample to lidar_max_points via closest-distance
        """
        max_pts = int(self.get_parameter("lidar_max_points").value)
        forward_only = bool(self.get_parameter("lidar_forward_only").value)
        rmin = float(self.get_parameter("lidar_min_range").value)
        rmax_use = float(self.get_parameter("lidar_max_range").value)

        ranges = np.asarray(scan.ranges, dtype=np.float64)
        n = ranges.shape[0]
        if n == 0:
            return np.zeros((0, 2), dtype=np.float64)

        angles = scan.angle_min + np.arange(n, dtype=np.float64) * scan.angle_increment

        finite = np.isfinite(ranges)
        ranges = ranges[finite]
        angles = angles[finite]

        good = np.logical_and(ranges >= rmin, ranges <= rmax_use)
        ranges = ranges[good]
        angles = angles[good]

        if ranges.size == 0:
            return np.zeros((0, 2), dtype=np.float64)

        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)

        if forward_only:
            m = x > 0.0
            x = x[m]
            y = y[m]
            if x.size == 0:
                return np.zeros((0, 2), dtype=np.float64)

        pts = np.stack([x, y], axis=1)

        # subsample: keep closest points
        if pts.shape[0] > max_pts:
            d2 = np.sum(pts * pts, axis=1)
            idx = np.argsort(d2)[:max_pts]
            pts = pts[idx]

        return pts

    # ------------------ Liveness ------------------

    def _liveness_decision(self, v_nom: float) -> Tuple[bool, bool, float]:
        """
        Returns:
          deadlock_on: bool
          yields: bool (this robot should yield)
          neighbor_speed: float (for logging; not essential if you use absolute yield cap)
        """
        enable = bool(self.get_parameter("enable_liveness").value)
        if not enable or self.odom is None:
            return False, False, 0.0

        # select dominant neighbor (with hysteresis)
        ok, dom_name, dom_speed = self._select_dominant_neighbor()
        if not ok or dom_name is None:
            self._stuck_time = 0.0
            return False, False, 0.0

        # progress-based deadlock gating (recommended)
        use_progress = bool(self.get_parameter("use_progress_deadlock").value)
        if use_progress:
            v_thresh = float(self.get_parameter("progress_speed_thresh").value)
            nom_thresh = float(self.get_parameter("progress_nom_thresh").value)
            t_req = float(self.get_parameter("progress_time_sec").value)

            # approximate actual speed from odom twist
            v_meas = float(self.odom.twist.twist.linear.x)
            trying = v_nom > nom_thresh
            stuck = abs(v_meas) < v_thresh

            if trying and stuck:
                self._stuck_time += 0.05  # timer period
            else:
                self._stuck_time = max(0.0, self._stuck_time - 0.10)

            deadlock_on = (self._stuck_time >= t_req)
        else:
            deadlock_on = True

        if not deadlock_on:
            return False, False, dom_speed

        # tie-break: decide who yields
        yields = self._should_yield_to(dom_name)

        return True, yields, dom_speed

    def _select_dominant_neighbor(self) -> Tuple[bool, Optional[str], float]:
        now = self._now_sec()

        deadlock_dist = float(self.get_parameter("deadlock_dist").value)
        stale_sec = float(self.get_parameter("stale_neighbor_sec").value)
        hold_sec = float(self.get_parameter("hold_dominant_sec").value)

        # Hysteresis: keep current dominant neighbor if still valid
        if self._dominant_neighbor and now < self._dominant_until:
            n = self.neighbors.get(self._dominant_neighbor)
            if n and (now - n.stamp_sec) <= stale_sec:
                d = self._dist_to_neighbor(n)
                if d <= deadlock_dist:
                    return True, self._dominant_neighbor, float(math.hypot(n.vx, n.vy))

        # else: search for closest neighbor within deadlock_dist
        if not self.neighbors:
            return False, None, 0.0

        best_name = None
        best_d = float("inf")
        best_speed = 0.0

        for name, n in self.neighbors.items():
            if (now - n.stamp_sec) > stale_sec:
                continue
            d = self._dist_to_neighbor(n)
            if d <= deadlock_dist and d < best_d:
                best_d = d
                best_name = name
                best_speed = float(math.hypot(n.vx, n.vy))

        if best_name is None:
            self._dominant_neighbor = None
            self._dominant_until = 0.0
            return False, None, 0.0

        self._dominant_neighbor = best_name
        self._dominant_until = now + hold_sec
        return True, best_name, best_speed

    def _should_yield_to(self, neighbor_name: str) -> bool:
        """
        Deterministic priority rule.
        Default: lower robot_id wins -> higher yields.
        """
        tie_low_wins = bool(self.get_parameter("tie_break_low_id_wins").value)

        # Best-effort extraction of neighbor id from its name (e.g. "turtle3", "robot2")
        j_id = self._extract_trailing_int(neighbor_name)
        if j_id is None:
            # if unknown, fall back to lexicographic
            return (self.get_name() > neighbor_name)

        if tie_low_wins:
            return self.robot_id > j_id
        else:
            return self.robot_id < j_id

    def _dist_to_neighbor(self, n: NeighborState) -> float:
        p = self.odom.pose.pose.position
        dx = n.x - float(p.x)
        dy = n.y - float(p.y)
        return float(math.hypot(dx, dy))

    # ------------------ Neighbor subscriptions ------------------

    def _setup_neighbor_subs(self) -> None:
        names = list(self.get_parameter("neighbor_names").value)
        if not names:
            return

        my_ns = self.get_namespace().strip("/")
        for name in names:
            clean = str(name).strip("/")
            if not clean:
                continue
            # Skip subscribing to self if list includes self
            if my_ns and clean == my_ns:
                continue

            topic = f"/{clean}/odom"
            self.create_subscription(Odometry, topic, lambda msg, n=clean: self._on_neighbor_odom(n, msg), 10)
            self.get_logger().info(f"Subscribed neighbor odom: {topic}")

    # ------------------ Time / parsing helpers ------------------

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    @staticmethod
    def _extract_trailing_int(s: str) -> Optional[int]:
        if not s:
            return None
        # collect trailing digits
        i = len(s) - 1
        while i >= 0 and s[i].isdigit():
            i -= 1
        if i == len(s) - 1:
            return None
        return int(s[i + 1:])

    # ------------------ main ------------------

def main() -> None:
    rclpy.init()
    node = LivePointFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
