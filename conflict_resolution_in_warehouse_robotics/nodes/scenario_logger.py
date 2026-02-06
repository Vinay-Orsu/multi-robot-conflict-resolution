# scenario_logger.py
# After the timeout-based run termination in v1, goal check.
from dataclasses import dataclass, field
from typing import Dict, Optional, List, Tuple
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from std_msgs.msg import Bool
from action_msgs.msg import GoalStatusArray, GoalStatus

from conflict_resolution_in_warehouse_robotics.utils.data_structures import RobotRunStats, ConflictEpisode

class ScenarioRunLogger(Node):
    """
    Logs per-robot success/failure, time-to-goal, conflict durations,
    and time-to-goal after FIRST global V1 conflict.
    All exported times are relative to run start (t = 0).
    """

    def __init__(
        self,
        scenario_id: str,
        robot_ids: List[int],
        namespace_prefix: str = "turtle",
        sim_communication_outage: bool = False
    ):
        super().__init__("scenario_run_logger")

        self.scenario_id = scenario_id
        self.robot_ids = robot_ids
        self.namespace_prefix = namespace_prefix

        # store experiment flag
        self.sim_communication_outage = bool(sim_communication_outage)

        self.run_start_sec: Optional[float] = None
        self.first_conflict_global_sec: Optional[float] = None

        self.stats: Dict[int, RobotRunStats] = {}
        for rid in robot_ids:
            ns = f"{namespace_prefix}{rid}"
            self.stats[rid] = RobotRunStats(robot_id=rid, namespace=ns)

        # TF for map->base lookup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Subscriptions
        self._conflict_subs = []
        self._nav_status_subs = []

        for rid in robot_ids:
            ns = self.stats[rid].namespace

            # V1 conflict flag
            self._conflict_subs.append(
                self.create_subscription(
                    Bool,
                    f"/{ns}/conflict_v1_active",
                    lambda msg, r=rid: self._on_conflict_active(r, msg),
                    10,
                )
            )

            # Nav2 goal status
            self._nav_status_subs.append(
                self.create_subscription(
                    GoalStatusArray,
                    f"/{ns}/navigate_to_pose/_action/status",
                    lambda msg, r=rid: self._on_nav_status(r, msg),
                    10,
                )
            )

    # -----------------------------
    # Run lifecycle
    # -----------------------------

    def start_run(self) -> None:
        now = self._now_sec()
        self.run_start_sec = now
        self.first_conflict_global_sec = None
        for st in self.stats.values():
            st.run_start_sec = now
            st.goal_time_sec = None
            st.success = None
            st.conflict_active = False
            st.conflict_episodes = []
            st.time_to_goal_sec = None
            st.total_conflict_time_sec = 0.0
            st.time_to_goal_after_first_conflict_global_sec = None

        self.get_logger().info(
            f"[LOGGER] Run started. scenario_id={self.scenario_id}, robots={len(self.robot_ids)}, "
            f"sim_communication_outage={self.sim_communication_outage}"
        )

    def all_done(self) -> bool:
        return all(st.success is not None for st in self.stats.values())

    # -----------------------------
    # Callbacks
    # -----------------------------

    def _on_conflict_active(self, rid: int, msg: Bool) -> None:
        if self.run_start_sec is None:
            return

        st = self.stats[rid]
        now = self._now_sec()

        # First global conflict (any robot)
        if msg.data and self.first_conflict_global_sec is None:
            self.first_conflict_global_sec = now
            # run_start_sec should exist by the time we start logging, but guard anyway
            rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
            self.get_logger().info(
                f"[LOGGER] First GLOBAL conflict at t={rel_t:.3f}s (robot {rid})"
            )

        # Rising edge
        if msg.data and not st.conflict_active:
            st.conflict_active = True
            st.conflict_episodes.append(ConflictEpisode(start_sec=now))

        # Falling edge
        elif (not msg.data) and st.conflict_active:
            st.conflict_active = False
            if st.conflict_episodes and st.conflict_episodes[-1].end_sec is None:
                st.conflict_episodes[-1].end_sec = now

    def _on_nav_status(self, rid: int, msg: GoalStatusArray) -> None:
        if not msg.status_list:
            return

        st = self.stats[rid]
        if st.success is not None:
            return

        latest = msg.status_list[-1]
        if latest.status == GoalStatus.STATUS_SUCCEEDED:
            self._finish_robot(rid, True)
        elif latest.status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
            self._finish_robot(rid, False)

    def _finish_robot(self, rid: int, success: bool) -> None:
        st = self.stats[rid]
        now = self._now_sec()

        if st.conflict_active:
            st.conflict_active = False
            if st.conflict_episodes and st.conflict_episodes[-1].end_sec is None:
                st.conflict_episodes[-1].end_sec = now

        st.goal_time_sec = now
        st.success = success

        rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
        self.get_logger().info(
            f"[LOGGER] Robot {rid} finished. success={success}, t={rel_t:.3f}s"
        )

    def mark_timed_out(self) -> None:
        """
        Mark unfinished robots as failed at timeout.
        """
        now = self._now_sec()
        for rid, st in self.stats.items():
            if st.success is not None:
                continue
            if st.conflict_active:
                st.conflict_active = False
                if st.conflict_episodes and st.conflict_episodes[-1].end_sec is None:
                    st.conflict_episodes[-1].end_sec = now
            st.goal_time_sec = now
            st.success = False
            rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
            self.get_logger().warn(
                f"[LOGGER] Robot {rid} marked failed due to run timeout at t={rel_t:.3f}s"
            )

    # -----------------------------
    # Metrics + export
    # -----------------------------

    def compute_metrics(self) -> None:
        for st in self.stats.values():
            if st.run_start_sec is not None and st.goal_time_sec is not None:
                st.time_to_goal_sec = st.goal_time_sec - st.run_start_sec

            total = 0.0
            for ep in st.conflict_episodes:
                d = ep.duration_sec()
                if d is not None:
                    total += d
            st.total_conflict_time_sec = total

            if (
                self.first_conflict_global_sec is not None
                and st.goal_time_sec is not None
                and st.goal_time_sec >= self.first_conflict_global_sec
            ):
                st.time_to_goal_after_first_conflict_global_sec = (
                    st.goal_time_sec - self.first_conflict_global_sec
                )
            else:
                st.time_to_goal_after_first_conflict_global_sec = None

    def as_dict(self) -> dict:
        now = self._now_sec()
        self.compute_metrics()

        # Convert absolute times → relative (seconds since run start)
        def rel(t: Optional[float]) -> Optional[float]:
            if t is None or self.run_start_sec is None:
                return None
            return t - self.run_start_sec

        return {
            "scenario_id": self.scenario_id,
            "run_start_t": 0.0,

            #  NEW: experiment metadata
            "sim_communication_outage": self.sim_communication_outage,

            "first_conflict_global_t": rel(self.first_conflict_global_sec),

            "robots": [
                {
                    "robot_id": st.robot_id,
                    "namespace": st.namespace,
                    "success": st.success,

                    "time_to_goal_sec": st.time_to_goal_sec,
                    "total_conflict_time_sec": st.total_conflict_time_sec,
                    "time_to_goal_after_first_conflict_sec": st.time_to_goal_after_first_conflict_global_sec,

                    "conflict_episodes": [
                        {
                            "start_t": rel(ep.start_sec),
                            "end_t": rel(ep.end_sec),
                            "duration_sec": ep.duration_sec(),
                        }
                        for ep in st.conflict_episodes
                    ],
                }
                for st in self.stats.values()
            ],
        }

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9



