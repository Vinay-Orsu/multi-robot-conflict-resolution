#!/usr/bin/env python3
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

import osqp
import scipy.sparse as sp
from sklearn.cluster import DBSCAN

# Local imports
from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config, get_robot_id
from conflict_resolution_in_warehouse_robotics.utils.data_structures import NeighborState
from conflict_resolution_in_warehouse_robotics.utils.math import quat_to_yaw, clamp, cross2

CONFIG = get_params_config()

class ResolutionNode(Node):
    """
    Resolution cmd_vel filter for differential drive:
      - Safety constraints from lidar points (in base frame)
      - Liveness / yielding based on dominant neighbor selection

    Publishes filtered cmd_vel as "cmd_vel_filtered".

    Attributes:
        robot_id (int): Unique robot identifier.
        base_frame (str): TF frame of the robot base.
        tf_buffer (Buffer): TF2 buffer for transform lookups.
        tf_listener (TransformListener): TF2 listener.
        latest_scan (Optional[LaserScan]): Latest received LaserScan message.
        latest_nominal (Twist): Latest received nominal cmd_vel message.
        odom (Optional[Odometry]): Latest received Odometry message.
        neighbors (Dict[str, NeighborState]): States of neighboring robots.
        _pred_neighbors (Dict[str, NeighborState]): Predicted states of neighbors during outages.
        _dominant_neighbor (Optional[str]): Name of the current dominant neighbor.
        _dominant_until (float): Time until which the dominant neighbor is held.
        _stuck_time (float): Timer for progress-based deadlock detection.
        sub_scan: Subscription to "scan" topic.
        sub_cmd: Subscription to "cmd_vel" topic.
        sub_odom: Subscription to "odom" topic.
        pub_cmd: Publisher for "cmd_vel_filtered" topic.
        timer: Timer for periodic processing.
    """

    def __init__(self) -> None:
        super().__init__("resolution_node")

        # ---------- Parameters ----------
        # Safety
        self.declare_parameter("delta", 0.20)     # [m]
        self.declare_parameter("alpha", 1.0)      # CBF gain
        self.declare_parameter("tau", 0.10)       # inflation horizon for delta_eff = delta + tau * max(0,v_nom)

        # Bounds
        self.declare_parameter("v_min", 0.0)
        self.declare_parameter("v_max", 0.31)
        self.declare_parameter("w_min", -1.90)
        self.declare_parameter("w_max", 1.90)

        # Objective weights
        self.declare_parameter("lambda_w", 0.25)
        self.declare_parameter("rho_safe", 1e4)
        self.declare_parameter("rho_live", 1e4)
        self.declare_parameter("lookahead_L", 0.25)

        # Lidar usage
        self.declare_parameter("lidar_forward_arc_deg", 180)    # only use points within +/- this angle
        self.declare_parameter("lidar_num_bins", 72)            # for angular binning
        self.declare_parameter("lidar_max_points", 64)          # max points used as safety constraints
        self.declare_parameter("lidar_range", 12.0)             # discard beyond this (also used if scan.range_max is inf)

        # Liveness (dominant neighbor / yielding)
        self.declare_parameter("enable_liveness", True)
        self.declare_parameter("neighbor_names", ["turtle0", "turtle1"])       # list[str], e.g. ["turtle0","turtle1",...]
        self.declare_parameter("deadlock_dist", 1.5)            # neighbor considered if within this distance
        self.declare_parameter("stale_neighbor_sec", 0.5)       # ignore old neighbor odom
        self.declare_parameter("hold_dominant_sec", 0.8)        # hysteresis: keep dominant neighbor for this long
        self.declare_parameter("yield_speed", 0.03)             # absolute speed cap for yielders
        self.declare_parameter("lp_enable", True)
        self.declare_parameter("lp_l_thresh", 0.3)
        self.declare_parameter("lp_zeta", 2.0)
        self.declare_parameter("lp_eps", 1e-6)
        self.declare_parameter("tie_break_low_id_wins", True)   # deterministic priority by robot_id
        self.declare_parameter("robot_id", -1)                  # set explicitly if you don't use namespace parsing

        #
        self.declare_parameter("escape_enable", True)
        self.declare_parameter("escape_enter_dist", 0.75)       # enter when very close
        self.declare_parameter("escape_exit_dist", 1.00)        # exit only when clearly safer (hysteresis)
        self.declare_parameter("escape_stuck_sec", 0.35)        # must be stuck this long to enter
        self.declare_parameter("escape_turn_sec", 0.50)         # commit turn at least this long
        self.declare_parameter("escape_w", 0.9)                 # turn rate
        self.declare_parameter("escape_v_nom", 0.0)             # set to 0 during escape (or negative if you allow reverse)
        self.declare_parameter("escape_back_v", -0.05)          # optional reverse during escape
        self.declare_parameter("escape_use_reverse", False)     # start with False, turn on if needed
        self.declare_parameter("cmd_smooth_tau", 0.10)          # seconds

        # Progress-based deadlock trigger
        self.declare_parameter("use_progress_deadlock", True)
        self.declare_parameter("progress_speed_thresh", 0.05)   # considered stuck if |v| below
        self.declare_parameter("progress_nom_thresh", 0.15)     # considered trying if v_nom above
        self.declare_parameter("progress_time_sec", 0.6) 

        # Communication Outage Handling
        self.declare_parameter("outage_use_prediction", True) 
        self.declare_parameter("outage_use_lidar_proxy", True)
        self.declare_parameter("predict_max_sec", 2.0)
        self.declare_parameter("lidar_proxy_dist", 2.0)
        self.declare_parameter("lidar_min_points", 5)
        self.declare_parameter("lidar_proxy_cluster_eps", 0.3)
        self.declare_parameter("lidar_proxy_max_range", 3.0)

        # ---------- Identify robot id ----------
        ns = self.get_namespace().strip("/")
        self.robot_id = get_robot_id(ns) if ns else 0

        # ---------- TF ----------
        self.base_frame = f"{ns}/base_link" if ns else "base_link"
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------- State ----------
        self.latest_scan: Optional[LaserScan] = None
        self.latest_nominal: Twist = Twist()
        self.odom: Optional[Odometry] = None

        self.neighbors: Dict[str, NeighborState] = {}
        self._pred_neighbors: Dict[str, NeighborState] = {}
        self._dominant_neighbor: Optional[str] = None
        self._dominant_until: float = 0.0

        # progress-based deadlock timers
        self._stuck_time: float = 0.0

        # escape maneuver state
        self._escape_active = False
        self._escape_until = 0.0
        self._escape_sign = 1.0
        self._escape_stuck_time = 0.0
        self._v_filt = 0.0
        self._w_filt = 0.0  

        # ---------- ROS I/O ----------
        self.sub_scan = self.create_subscription(LaserScan, "scan", self._on_scan, 10)
        self.sub_cmd = self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.sub_odom = self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.pub_cmd = self.create_publisher(Twist, "cmd_vel_filtered", 10)

        # neighbor odom subscriptions
        if not CONFIG.get("sim_communication_outage", False):
            self._setup_neighbor_subs()
        elif CONFIG.get("verbose", False):
            self.get_logger().info("Simulated communication outage enabled; neighbor subs disabled.")

        # timer (50 Hz)
        self.timer = self.create_timer(0.02, self._step)

        if CONFIG.get("verbose", False):
            self.get_logger().info(
                f"Resolution Node started ns='{self.get_namespace()}' robot_id={self.robot_id}"
            )

    # ------------------ ROS callbacks ------------------
    def _on_scan(self, msg: LaserScan) -> None:
        """
        Callback for incoming LaserScan messages.
        """
        self.latest_scan = msg

    def _on_cmd(self, msg: Twist) -> None:
        """
        Callback for incoming nominal cmd_vel messages.
        """
        self.latest_nominal = msg

    def _on_odom(self, msg: Odometry) -> None:
        """
        Callback for incoming Odometry messages.
        """
        self.odom = msg

    def _on_neighbor_odom(self, name: str, msg: Odometry) -> None:
        """
        Callback for incoming neighbor Odometry messages. Updates the neighbor's state.
        """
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
        """
        Main processing step called periodically by the timer.
        """
        if self.latest_scan is None:
            return

        # Nominal cmd_vel
        v_nom = float(self.latest_nominal.linear.x)
        w_nom = float(self.latest_nominal.angular.z)

        # Lidar points -> constraints
        pts = self._scan_to_points(self.latest_scan)
        if pts is None:
            return

        # Liveness decision (dominant neighbor + yield flag)
        deadlock_on, yields, neighbor_v = self._liveness_decision(v_nom, pts)

        # 
        now = self._now_sec()
        dists = np.linalg.norm(pts, axis=1)
        dmin = float(dists.min())

        escape_enable = bool(self.get_parameter("escape_enable").value)
        enter_dist = float(self.get_parameter("escape_enter_dist").value)
        exit_dist  = float(self.get_parameter("escape_exit_dist").value)
        turn_sec   = float(self.get_parameter("escape_turn_sec").value)

        # progress signal
        v_curr = float(self.odom.twist.twist.linear.x) if self.odom is not None else 0.0
        v_cmd  = float(self.latest_nominal.linear.x)

        # accumulate stuck time only when close and trying to move
        if escape_enable and (dmin < enter_dist) and (abs(v_curr) < 0.03) and (abs(v_cmd) > 0.08):
            self._escape_stuck_time += 0.02
        else:
            self._escape_stuck_time = 0.0

        stuck_sec = float(self.get_parameter("escape_stuck_sec").value)

        # --- enter escape ---
        if (not self._escape_active) and (self._escape_stuck_time >= stuck_sec):
            # decide turn direction ONCE
            mask_left = pts[:, 1] > 0.0
            mask_right = pts[:, 1] < 0.0
            left = float(np.sum(1.0 / (dists[mask_left] + 1e-3))) if np.any(mask_left) else 0.0
            right = float(np.sum(1.0 / (dists[mask_right] + 1e-3))) if np.any(mask_right) else 0.0
            self._escape_sign = +1.0 if left > right else -1.0

            self._escape_active = True
            self._escape_until = now + turn_sec

        if self._escape_active:
            w_nom = float(self._escape_sign * float(self.get_parameter("escape_w").value))

            # IMPORTANT: stop forward creep during escape (removes oscillation)
            v_nom = float(self.get_parameter("escape_v_nom").value)

            if bool(self.get_parameter("escape_use_reverse").value):
                v_nom = float(self.get_parameter("escape_back_v").value)

            # exit condition: only after minimum turn time AND clearance improved
            if (now >= self._escape_until) and (dmin > exit_dist):
                self._escape_active = False
                self._escape_stuck_time = 0.0

        # Solve QP
        v, w, _, _ = self._solve_qp(
            pts=pts,
            v_nom=v_nom,
            w_nom=w_nom,
            deadlock_on=deadlock_on,
            yields=yields,
            neighbor_v=neighbor_v,
        )

        if pts is not None and pts.shape[0] > 0:
            dmin = float(np.min(np.linalg.norm(pts, axis=1)))
            if dmin < 0.5:
                w = float(clamp(w, CONFIG["min_angular_vel"], CONFIG["max_angular_vel"]))

        tau = float(self.get_parameter("cmd_smooth_tau").value)
        dt = 0.02
        a = dt / max(1e-6, tau)

        self._v_filt = (1 - a) * self._v_filt + a * v
        self._w_filt = (1 - a) * self._w_filt + a * w

        # publish
        out = Twist()
        out.linear.x = float(self._v_filt)
        out.angular.z = float(self._w_filt)
        self.pub_cmd.publish(out)

    # ------------------ QP ------------------
    def _safety_metrics(
        self,
        pts: np.ndarray,
        delta_eff: float,
        alpha: float,
        v_test: float,
        s_safe_test: float,
    ):
        """
        Compute safety metrics for diagnostics.

        Args:
            pts (np.ndarray): (M,2) lidar points in base frame
            delta_eff (float): effective safety distance
            alpha (float): CBF gain
            v_test (float): test linear velocity
            s_safe_test (float): test safety slack

        Returns:
            Tuple[Optional[float], float, Optional[float], float, Optional[float]]: 
                (d_min, delta_eff, min_h, s_safe, lhs_min)
        """
        if pts is None or pts.shape[0] == 0:
            return None
        
        x = pts[:,0]; y = pts[:,1]
        h = x*x + y*y - delta_eff*delta_eff
        lhs = (-2.0*x)*v_test + s_safe_test + alpha*h

        d_min = float(np.min(np.sqrt(x*x+y*y)))
        min_h = float(np.min(h))
        s_safe = float(s_safe_test)
        lhs_min = float(np.min(lhs))

        return d_min, delta_eff, min_h, s_safe, lhs_min

    def _solve_qp(
        self,
        pts: np.ndarray,
        v_nom: float,
        w_nom: float,
        deadlock_on: bool,
        yields: bool,
        neighbor_v: float,
    ) -> Tuple[float, float, float, float]:
        """
        QP variables: v, w, s_safe>=0, s_live>=0

        minimize (v-vnom)^2 + lam_w (w-wnom)^2 + rho_safe s_safe^2 + rho_live s_live^2
        s.t.  (-2 xk) v + s_safe >= -alpha*(xk^2+yk^2 - delta_eff^2)   for all pts
              if deadlock_on and yields:  v - s_live <= yield_speed    (absolute cap)
              bounds on v,w

        Args:
            pts (np.ndarray): (M,2) lidar points in base frame
            v_nom (float): nominal linear velocity
            w_nom (float): nominal angular velocity
            deadlock_on (bool): whether deadlock detection is active
            yields (bool): whether this robot should yield
            neighbor_v (float): dominant neighbor speed

        Returns:
            Tuple[float, float, float, float]: (v, w, s_safe, s_live)
        """
        # Parameters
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
        lookahead_L = float(self.get_parameter("lookahead_L").value)

        yield_speed = float(self.get_parameter("yield_speed").value)

        # Effective safety distance
        delta_eff = delta + tau * max(0.0, v_nom)
        
        P = sp.csc_matrix(np.diag([2.0, 2.0 * lam_w, 2.0 * rho_safe, 2.0 * rho_live]))
        q = np.array([-2.0 * v_nom, -2.0 * lam_w * w_nom, 0.0, 0.0])

        A_rows = []
        l = []
        u = []

        # Safety constraints from lidar points
        for (xk, yk) in pts:
            rx = xk - lookahead_L
            ry = yk
            hk = rx*rx + ry*ry - delta_eff*delta_eff
            A_rows.append([-2.0*rx, -2.0*lookahead_L*ry, 1.0, 0.0])
            l.append(-alpha * hk)
            u.append(np.inf)

        # Liveness / yielding constraint
        if deadlock_on and yields:
            zeta = float(self.get_parameter("lp_zeta").value)
            v_cap = float(neighbor_v) / max(zeta, 1e-6)
            v_cap = float(clamp(v_cap, CONFIG["min_linear_vel"], CONFIG["max_linear_vel"]))
            A_rows.append([1.0, 0.0, 0.0, -1.0])
            l.append(-np.inf)
            u.append(v_cap)

        # Bounds on v,w and slack variables
        A_rows.append([1.0, 0.0, 0.0, 0.0])
        l.append(v_min)
        u.append(v_max)

        A_rows.append([0.0, 1.0, 0.0, 0.0])
        l.append(w_min)
        u.append(w_max)

        A_rows.append([0.0, 0.0, 1.0, 0.0])
        l.append(0.0)
        u.append(np.inf)

        A_rows.append([0.0, 0.0, 0.0, 1.0])
        l.append(0.0)
        u.append(np.inf)

        A = sp.csc_matrix(np.array(A_rows, dtype=np.float64))
        l = np.array(l, dtype=np.float64)
        u = np.array(u, dtype=np.float64)

        # Solve QP
        solver = osqp.OSQP()
        solver.setup(P=P, q=q, A=A, l=l, u=u, verbose=False, polish=False, eps_abs=1e-5, eps_rel=1e-5)
        result = solver.solve()

        if result.info.status_val not in (1, 2):  # optimal or suboptimal
            self.get_logger().warn(f"QP failed: status {result.info.status_val}")
            return 0.0, 0.0, 1e9, 1e9
        
        z = result.x
        v = float(clamp(z[0], v_min, v_max))
        w = float(clamp(z[1], w_min, w_max))
        return v, w, z[2], z[3]

    # ------------------ Lidar processing ------------------
    def _tf_scan_to_base(self, scan_frame: str) -> Optional[Tuple[float, float, float]]:
        """
        Provides transform from scan frame to base frame.

        Args:
            scan_frame (str): TF frame of the LaserScan

        Returns:
            Optional[Tuple[float, float, float]]: (x, y, yaw) of scan frame in base frame, or None if lookup fails.
        """
        try:
            tf = self.tf_buffer.lookup_transform(
                target_frame=self.base_frame,
                source_frame=scan_frame,
                time=rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
            return None  # return unmodified
        
        # extract translation + yaw
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        return float(t.x), float(t.y), float(yaw)
    
    def _angular_binning(self, angles: np.ndarray, ranges: np.ndarray, n_bins: int) -> Tuple[np.ndarray, np.ndarray]:
        """
        Bin values by angles into n_bins, taking min value per bin.

        Args:
            angles (np.ndarray): (N,) angles in radians.
            ranges (np.ndarray): (N,) ranges to bin.
            n_bins (int): Number of angular bins.

        Returns:
            Tuple[np.ndarray, np.ndarray]: (bin_angles, binned_ranges)
        """
        bin_edges = np.linspace(-math.pi, math.pi, n_bins + 1)
        bins = np.digitize(angles, bin_edges) - 1
        bins = np.clip(bins, 0, n_bins - 1)

        binned_values = np.full((n_bins,), np.inf, dtype=np.float64)
        for b, r in zip(bins, ranges):
            if r < binned_values[b]:
                binned_values[b] = r

        bin_angles = 0.5 * (bin_edges[:-1] + bin_edges[1:])

        return bin_angles, binned_values
    
    def _scan_to_points(self, scan: LaserScan) -> Optional[np.ndarray]:
        """
        Convert LaserScan to (M,2) points in robot frame.

        Uses:
          - Angular binning to reduce number of points
          - Transform to base frame
          - Keep only points in front of robot
          - Keep only closest max_pts points

        Args:
            scan (LaserScan): Incoming LaserScan message.

        Returns:
            Optional[np.ndarray]: (M,2) points in base frame, or None if no valid points.
        """
        max_pts = int(self.get_parameter("lidar_max_points").value)
        rmax_use = float(self.get_parameter("lidar_range").value)
        n_bins = int(self.get_parameter("lidar_num_bins").value)

        ranges = np.asarray(scan.ranges, dtype=np.float64)
        n = ranges.shape[0]
        if n == 0:
            return None

        angles = scan.angle_min + np.arange(n, dtype=np.float64) * scan.angle_increment

        finite = np.isfinite(ranges)
        ranges = ranges[finite]
        angles = angles[finite]

        # Restrict to valid range
        good = (ranges > 0.02) & (ranges <= rmax_use)
        ranges = ranges[good]
        angles = angles[good]
        if ranges.size == 0:
            return None
        
        # Angular binning to reduce points
        bin_angles, binned_ranges = self._angular_binning(angles, ranges, n_bins)

        # Remove invalid bins
        valid = np.isfinite(binned_ranges)
        bin_angles = bin_angles[valid]
        binned_ranges = binned_ranges[valid]
        if binned_ranges.size == 0:
            return None

        x_scan = binned_ranges * np.cos(bin_angles)
        y_scan = binned_ranges * np.sin(bin_angles)

        # Transform scan frame > base frame
        scan_frame = scan.header.frame_id
        tf = self._tf_scan_to_base(scan_frame)
        if tf is None:
            return None
        
        tx, ty, yaw = tf
        c = math.cos(yaw)
        s = math.sin(yaw)

        x_base = tx + c * x_scan - s * y_scan
        y_base = ty + s * x_scan + c * y_scan

        # Keep only points in front of robot
        keep = x_base > 0.0  
        x_base = x_base[keep]
        y_base = y_base[keep]
        if x_base.size == 0:
            return None

        pts = np.stack([x_base, y_base], axis=1)

        # Keep closest max_pts points
        if pts.shape[0] > max_pts:
            dists = np.linalg.norm(pts, axis=1)
            idx = np.argsort(dists)[:max_pts]
            pts = pts[idx]

        return pts

    # ------------------ Liveness ------------------
    def _liveness_decision(self, v_nom: float, pts_base: np.ndarray) -> Tuple[bool, bool, float]:
        """
        Decide on deadlock and yielding.

        Args: 
            v_nom (float): nominal linear velocity
            pts_base (np.ndarray): (M,2) lidar points in base frame

        Returns:
            deadlock_on: bool
            yields: bool (this robot should yield)
            neighbor_speed: float
        """
        enable = bool(self.get_parameter("enable_liveness").value)
        if not enable or self.odom is None:
            return False, False, 0.0

        # select dominant neighbor
        ok, dom_name, dom_speed = self._select_dominant_neighbor(pts_base)        
        if not ok or dom_name is None:
            self._stuck_time = 0.0
            return False, False, 0.0
        
        n = self._get_neighbor_state(dom_name)
        if n is None:
            self._stuck_time = 0.0
            return False, False, 0.0
        
        lp_enable = bool(self.get_parameter("lp_enable").value)
        deadlock_lp = False
        if lp_enable:
            lp_l_thresh = float(self.get_parameter("lp_l_thresh").value)
            live_angle = self._liveness_angle(n)

            deadlock_lp = live_angle <= lp_l_thresh

        # progress-based deadlock detection
        use_progress = bool(self.get_parameter("use_progress_deadlock").value)
        if use_progress:
            speed_thresh = float(self.get_parameter("progress_speed_thresh").value)
            nom_thresh = float(self.get_parameter("progress_nom_thresh").value)
            time_thresh = float(self.get_parameter("progress_time_sec").value)

            v_curr = 0.0
            if self.odom is not None:
                v_curr = float(self.odom.twist.twist.linear.x)

            if abs(v_curr) < speed_thresh and abs(v_nom) > nom_thresh:
                # considered stuck
                self._stuck_time += 0.02  # timer period
            else:
                self._stuck_time = 0.0

            deadlock_progress = self._stuck_time >= time_thresh

        deadlock_on = deadlock_lp or deadlock_progress

        if not deadlock_on:
            return False, False, float(dom_speed)

        # determine yielding
        yields = self._should_yield_to(dom_name)
        return True, yields, float(dom_speed)
    
    def _liveness_angle(self, neighbor: NeighborState) -> float:
        """
        Compute angle to neighbor in robot frame.

        Args:
            neighbor (NeighborState): Neighbor state.

        Returns:
            float: Angle to neighbor in radians.
        """
        if self.odom is None:
            return 0.0
        
        lp_eps = float(self.get_parameter("lp_eps").value)
        
        p = self.odom.pose.pose.position
        rx = neighbor.x - float(p.x)
        ry = neighbor.y - float(p.y)

        vix, viy = self._self_vel_world()
        rvx = neighbor.vx - vix
        rvy = neighbor.vy - viy

        numerator = rx * rvx + ry * rvy
        denominator = math.hypot(rx, ry) * math.hypot(rvx, rvy) + lp_eps
        cos_angle = clamp(numerator / denominator, -1.0, 1.0)
        angle_world = math.acos(cos_angle) 
        return angle_world
    

    def _select_dominant_neighbor(self, pts_base: np.ndarray) -> Tuple[bool, Optional[str], float]:
        """
        Selects the dominant neighbor and returns it.

        Priotity:
          1) existing dominant if still valid (hysteresis)
          2) closest neighbor within deadlock_dist
          3) If communication outage: fallback to lidar proxy neighbor if enabled and no real neighbor available

        Args:
            pts_base (np.ndarray): (M,2) lidar points in base frame

        Returns:
            bool: whether a dominant neighbor is selected
            Optional[str]: dominant neighbor name
            float: dominant neighbor speed
        """
        now = self._now_sec()

        deadlock_dist = float(self.get_parameter("deadlock_dist").value)
        stale_sec = float(self.get_parameter("stale_neighbor_sec").value)
        hold_sec = float(self.get_parameter("hold_dominant_sec").value)
        use_proxy = bool(self.get_parameter("outage_use_lidar_proxy").value)

        # 1. Hysteresis: keep current dominant neighbor if still valid
        if self._dominant_neighbor and now < self._dominant_until:
            n = self._get_neighbor_state(self._dominant_neighbor) if self._dominant_neighbor else None
            if n and (now - n.stamp_sec) <= stale_sec:
                d = self._dist_to_neighbor(n)
                if d <= deadlock_dist:
                    return True, self._dominant_neighbor, float(math.hypot(n.vx, n.vy))

        # 2. Search for closest neighbor within deadlock_dist
        if self.neighbors:
            best_name = None
            best_d = float("inf")
            best_speed = 0.0

            for name in self.neighbors.keys():
                n = self._get_neighbor_state(name)
                if n is None:
                    continue
                if (now - n.stamp_sec) > stale_sec:
                    continue
                d = self._dist_to_neighbor(n)
                if d <= deadlock_dist and d < best_d:
                    best_d = d
                    best_name = name
                    best_speed = float(math.hypot(n.vx, n.vy))

            if best_name is not None:
                self._dominant_neighbor = best_name
                self._dominant_until = now + hold_sec
                return True, best_name, best_speed

        # 3. If communication outage: fallback to lidar proxy neighbor if enabled
        if use_proxy:
            proxy = self._lidar_proxy_neighbor(pts_base)
            if proxy is not None:
                self.neighbors[proxy.name] = proxy
                self._dominant_neighbor = proxy.name
                self._dominant_until = now + hold_sec
                speed = float(math.hypot(proxy.vx, proxy.vy))
                return True, proxy.name, speed
                
        self._dominant_neighbor = None
        self._dominant_until = 0.0
        return False, None, 0.0
    
    def _get_neighbor_state(self, name: str) -> Optional[NeighborState]:
        """
        Get neighbor state, using prediction if enabled and needed.

        Args:
            name (str): Neighbor name.

        Returns:
            Optional[NeighborState]: The neighbor state, or None if not available.
        """
        n = self.neighbors.get(name)
        now = self._now_sec()

        stale_sec = float(self.get_parameter("stale_neighbor_sec").value)

        # first: check if fresh
        if n and (now - n.stamp_sec) <= stale_sec:
            return n
        
        # else: consider prediction
        if bool(self.get_parameter("outage_use_prediction").value):
            max_sec = float(self.get_parameter("predict_max_sec").value)
            dt = now - n.stamp_sec

            if dt <= 0.0 or dt > max_sec:
                return None
            
            # Constant velocity prediction
            pred_x = n.x + n.vx * dt
            pred_y = n.y + n.vy * dt
            pred_yaw = n.yaw  # assume constant heading

            return NeighborState(
                name=n.name,
                x=pred_x,
                y=pred_y,
                yaw=pred_yaw,
                vx=n.vx,
                vy=n.vy,
                stamp_sec=now,
            )

    def _lidar_proxy_neighbor(self, pts_base: np.ndarray) -> Optional[NeighborState]:
        """
        Use lidar points to create a proxy neighbor state. Cluster points and take closest cluster centroid.
        
        Args:
            pts_base (np.ndarray): (M,2) lidar points in base frame

        Returns: 
            Optional[NeighborState]: The proxy neighbor state, or None if no valid cluster found.
        """
        if self.odom is None or pts_base is None or pts_base.shape[0] == 0:
            return None
        
        max_r = float(self.get_parameter("lidar_proxy_max_range").value)
        eps = float(self.get_parameter("lidar_proxy_cluster_eps").value)
        min_pts = int(self.get_parameter("lidar_min_points").value)
        consider_dist = float(self.get_parameter("lidar_proxy_dist").value)

        # Only keep close points
        dists = np.linalg.norm(pts_base, axis=1)
        close = pts_base[dists <= max_r]
        if close.shape[0] < min_pts:
            return None
        
        # Clustering
        clustering = DBSCAN(eps=eps, min_samples=min_pts).fit(close)
        labels = clustering.labels_
        unique_labels = set(labels)
        if -1 in unique_labels:
            unique_labels.remove(-1)  # remove noise label
        if not unique_labels:
            return None
        
        # Find closest cluster centroid
        best_centroid = None
        best_dist = float("inf")
        for label in unique_labels:
            cluster_pts = close[labels == label]
            centroid = np.mean(cluster_pts, axis=0)
            dist = np.linalg.norm(centroid)
            if dist < best_dist and dist <= consider_dist:
                best_dist = dist
                best_centroid = centroid

        if best_centroid is None:
            return None
        
        # base -> world using odom
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        c = math.cos(yaw)
        s = math.sin(yaw)

        wx = float(p.x) + c * best_centroid[0] - s * best_centroid[1]
        wy = float(p.y) + s * best_centroid[0] + c * best_centroid[1]

        now = self._now_sec()
        key = "lidar_proxy"
        prev = self._pred_neighbors.get(key)

        vx = 0.0
        vy = 0.0
        if prev is not None:
            dt = now - prev.stamp_sec
            if dt > 0.0:
                vx = (wx - prev.x) / dt
                vy = (wy - prev.y) / dt

        proxy = NeighborState(
            name=key,
            x=wx,
            y=wy,
            yaw=0.0,
            vx=vx,
            vy=vy,
            stamp_sec=now,
        )
        self._pred_neighbors[key] = proxy
        return proxy

    def _should_yield_to(self, neighbor_name: str) -> bool:
        """
        Deterministic priority rule.
        Default: lower robot_id wins -> higher yields.
        """
        tie_low_wins = bool(self.get_parameter("tie_break_low_id_wins").value)

        if neighbor_name == "lidar_proxy":
            # always yield to lidar proxy neighbor
            return True

        # Best-effort extraction of neighbor id from its name (e.g. "turtle3", "robot2")
        j_id = get_robot_id(neighbor_name)
        if j_id is None:
            # if unknown, fall back to lexicographic
            return (self.get_name() > neighbor_name)

        if tie_low_wins:
            return self.robot_id > j_id
        else:
            return self.robot_id < j_id

    def _dist_to_neighbor(self, n: NeighborState) -> float:
        """
        Compute distance to neighbor.

        Args:
            n (NeighborState): Neighbor state.
        
        Returns:
            float: Distance to neighbor.
        """
        p = self.odom.pose.pose.position
        dx = n.x - float(p.x)
        dy = n.y - float(p.y)
        return np.linalg.norm([dx, dy])

    # ------------------ Neighbor subscriptions ------------------

    def _setup_neighbor_subs(self) -> None:
        """
        Setup subscriptions to neighbor odometry topics.
        """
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

    # ------
    def _self_vel_world(self) -> Tuple[float, float]:
        """
        Get self linear velocity in world frame. For differential drive.

        Returns:
            Tuple[float, float]: (vx, vy) in world frame.
        """
        if self.odom is None:
            return 0.0, 0.0
        
        q = self.odom.pose.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w)

        v = self.odom.twist.twist.linear.x

        return (
            v * math.cos(yaw),
            v * math.sin(yaw),
        )

    # ------------------ Time / parsing helpers ------------------

    def _now_sec(self) -> float:
        """
        Get current time in seconds.
        """
        return float(self.get_clock().now().nanoseconds) * 1e-9

    # ------------------ main ------------------

def main() -> None:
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
