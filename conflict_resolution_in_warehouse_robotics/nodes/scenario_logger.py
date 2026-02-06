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

from conflict_resolution_in_warehouse_robotics.utils.config import get_params_config


# -----------------------------
# Data structures
# -----------------------------

@dataclass
class ConflictEpisode:
    start_sec: float
    end_sec: Optional[float] = None

    def duration_sec(self) -> Optional[float]:
        if self.end_sec is None:
            return None
        return max(0.0, self.end_sec - self.start_sec)


@dataclass
class RobotRunStats:
    robot_id: int
    namespace: str

    # Absolute times (internal)
    run_start_sec: Optional[float] = None
    goal_time_sec: Optional[float] = None
    success: Optional[bool] = None

    # Conflict timing
    conflict_active: bool = False
    conflict_episodes: List[ConflictEpisode] = field(default_factory=list)

    # Computed metrics (durations)
    time_to_goal_sec: Optional[float] = None
    total_conflict_time_sec: float = 0.0
    time_to_goal_after_first_conflict_global_sec: Optional[float] = None
    total_collision_time_sec: float = 0.0
    collision_count: int = 0
    collision_detected: bool = False
    total_object_collision_time_sec: float = 0.0
    object_collision_count: int = 0


@dataclass
class CollisionEpisode:
    start_sec: float
    end_sec: Optional[float] = None

    def duration_sec(self) -> Optional[float]:
        if self.end_sec is None:
            return None
        return max(0.0, self.end_sec - self.start_sec)


@dataclass
class CollisionPairState:
    a: int
    b: int
    active: bool = False
    episodes: List[CollisionEpisode] = field(default_factory=list)


@dataclass
class ObjectCollisionState:
    robot_id: int
    object_name: str
    active: bool = False
    episodes: List[CollisionEpisode] = field(default_factory=list)


# -----------------------------
# Logger node
# -----------------------------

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
        sim_communication_outage: bool = False,   
        collision_source: str = "tf",
    ):
        super().__init__("scenario_run_logger")

        self.scenario_id = scenario_id
        self.robot_ids = robot_ids
        self.namespace_prefix = namespace_prefix

        # store experiment flag
        self.sim_communication_outage = bool(sim_communication_outage)

        self.run_start_sec: Optional[float] = None
        self.first_conflict_global_sec: Optional[float] = None
        self.first_collision_global_sec: Optional[float] = None

        self.stats: Dict[int, RobotRunStats] = {}
        for rid in robot_ids:
            ns = f"{namespace_prefix}{rid}"
            self.stats[rid] = RobotRunStats(robot_id=rid, namespace=ns)

        # Collision detection setup
        params = get_params_config()
        robot_radius = float(params.get("robot_radius", 0.175))
        self.collision_distance = float(params.get("collision_distance", 2.0 * robot_radius))
        self.collision_source = str(collision_source or "tf").strip().lower()
        if self.collision_source not in ("tf", "supervisor"):
            self.collision_source = "tf"
        self._robot_positions: Dict[int, Tuple[float, float]] = {}
        self._collision_pairs: Dict[Tuple[int, int], CollisionPairState] = {}
        self._object_collisions: Dict[Tuple[int, str], ObjectCollisionState] = {}
        ids_sorted = sorted(robot_ids)
        for i in range(len(ids_sorted)):
            for j in range(i + 1, len(ids_sorted)):
                a = ids_sorted[i]
                b = ids_sorted[j]
                self._collision_pairs[(a, b)] = CollisionPairState(a=a, b=b)

        # TF for map->base lookup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Timer to check collisions periodically (only when using TF-based detection)
        self._collision_timer = None
        if self.collision_source == "tf":
            self._collision_timer = self.create_timer(0.1, self._update_collisions)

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
        self.first_collision_global_sec = None
        for st in self.stats.values():
            st.run_start_sec = now
            st.goal_time_sec = None
            st.success = None
            st.conflict_active = False
            st.conflict_episodes = []
            st.time_to_goal_sec = None
            st.total_conflict_time_sec = 0.0
            st.time_to_goal_after_first_conflict_global_sec = None
            st.total_collision_time_sec = 0.0
            st.collision_count = 0
            st.collision_detected = False
            st.total_object_collision_time_sec = 0.0
            st.object_collision_count = 0

        self._robot_positions.clear()
        for pair in self._collision_pairs.values():
            pair.active = False
            pair.episodes = []
        self._object_collisions.clear()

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

        # Treat any collision as failure, even if goal succeeded.
        if success and st.collision_detected:
            success = False
            rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
            self.get_logger().warn(
                f"[LOGGER] Robot {rid} reached goal but had a collision; marking failed at t={rel_t:.3f}s"
            )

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
        self._close_active_collisions(now)
        self._close_active_object_collisions(now)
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

        # Collision metrics
        for st in self.stats.values():
            st.total_collision_time_sec = 0.0
            st.collision_count = 0
            st.total_object_collision_time_sec = 0.0
            st.object_collision_count = 0

        for pair in self._collision_pairs.values():
            for ep in pair.episodes:
                d = ep.duration_sec()
                if d is None:
                    continue
                if pair.a in self.stats:
                    self.stats[pair.a].total_collision_time_sec += d
                    self.stats[pair.a].collision_count += 1
                if pair.b in self.stats:
                    self.stats[pair.b].total_collision_time_sec += d
                    self.stats[pair.b].collision_count += 1

        for state in self._object_collisions.values():
            st = self.stats.get(state.robot_id)
            if st is None:
                continue
            for ep in state.episodes:
                d = ep.duration_sec()
                if d is None:
                    continue
                st.total_object_collision_time_sec += d
                st.object_collision_count += 1
                st.collision_detected = True

        # Fold object collisions into overall collision totals
        for st in self.stats.values():
            st.total_collision_time_sec += st.total_object_collision_time_sec
            st.collision_count += st.object_collision_count

        # Ensure collision_detected is consistent with episodes/counters
        for st in self.stats.values():
            if st.collision_count > 0:
                st.collision_detected = True
            if st.collision_detected and st.success is True:
                st.success = False

    def as_dict(self) -> dict:
        # Close any active collision windows at export time
        now = self._now_sec()
        self._close_active_collisions(now)
        self._close_active_object_collisions(now)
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
            "first_collision_global_t": rel(self.first_collision_global_sec),

            "robots": [
                {
                    "robot_id": st.robot_id,
                    "namespace": st.namespace,
                    "success": st.success,

                    "time_to_goal_sec": st.time_to_goal_sec,
                    "total_conflict_time_sec": st.total_conflict_time_sec,
                    "time_to_goal_after_first_conflict_sec": st.time_to_goal_after_first_conflict_global_sec,
                    "total_collision_time_sec": st.total_collision_time_sec,
                    "collision_count": st.collision_count,
                    "collision_detected": st.collision_detected,
                    "total_object_collision_time_sec": st.total_object_collision_time_sec,
                    "object_collision_count": st.object_collision_count,
                    "object_collision_episodes": self._robot_object_collision_episodes(st.robot_id, rel),
                    "collision_episodes": self._robot_collision_episodes(st.robot_id, rel),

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

            "collision_pairs": [
                {
                    "robots": [pair.a, pair.b],
                    "episodes": [
                        {
                            "start_t": rel(ep.start_sec),
                            "end_t": rel(ep.end_sec),
                            "duration_sec": ep.duration_sec(),
                        }
                        for ep in pair.episodes
                    ],
                }
                for pair in self._collision_pairs.values()
            ],
            "object_collisions": [
                {
                    "robot_id": state.robot_id,
                    "object_name": state.object_name,
                    "episodes": [
                        {
                            "start_t": rel(ep.start_sec),
                            "end_t": rel(ep.end_sec),
                            "duration_sec": ep.duration_sec(),
                        }
                        for ep in state.episodes
                    ],
                }
                for state in self._object_collisions.values()
            ],
        }

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -----------------------------
    # Collision detection
    # -----------------------------

    def _lookup_robot_xy(self, namespace: str) -> Optional[Tuple[float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", f"{namespace}/base_link", Time())
        except Exception:
            return None
        t = tf.transform.translation
        return float(t.x), float(t.y)

    def _update_collisions(self) -> None:
        if self.run_start_sec is None:
            return

        # Update latest positions (map frame)
        for rid, st in self.stats.items():
            pos = self._lookup_robot_xy(st.namespace)
            if pos is not None:
                self._robot_positions[rid] = pos

        now = self._now_sec()
        for pair in self._collision_pairs.values():
            pa = self._robot_positions.get(pair.a)
            pb = self._robot_positions.get(pair.b)
            if pa is None or pb is None:
                continue

            dist = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
            colliding = dist <= self.collision_distance

            if colliding and not pair.active:
                pair.active = True
                pair.episodes.append(CollisionEpisode(start_sec=now))
                if pair.a in self.stats:
                    self.stats[pair.a].collision_detected = True
                if pair.b in self.stats:
                    self.stats[pair.b].collision_detected = True
                if self.first_collision_global_sec is None:
                    self.first_collision_global_sec = now
                    rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
                    self.get_logger().warn(
                        f"[LOGGER] First GLOBAL collision at t={rel_t:.3f}s (robots {pair.a}, {pair.b})"
                    )
            elif (not colliding) and pair.active:
                pair.active = False
                if pair.episodes and pair.episodes[-1].end_sec is None:
                    pair.episodes[-1].end_sec = now

    def _close_active_collisions(self, now: float) -> None:
        for pair in self._collision_pairs.values():
            if pair.active:
                pair.active = False
                if pair.episodes and pair.episodes[-1].end_sec is None:
                    pair.episodes[-1].end_sec = now

    def _close_active_object_collisions(self, now: float) -> None:
        for state in self._object_collisions.values():
            if state.active:
                state.active = False
                if state.episodes and state.episodes[-1].end_sec is None:
                    state.episodes[-1].end_sec = now

    def _robot_collision_episodes(self, rid: int, rel_fn):
        episodes = []
        for pair in self._collision_pairs.values():
            if rid not in (pair.a, pair.b):
                continue
            other = pair.b if rid == pair.a else pair.a
            for ep in pair.episodes:
                episodes.append(
                    {
                        "other_robot_id": other,
                        "start_t": rel_fn(ep.start_sec),
                        "end_t": rel_fn(ep.end_sec),
                        "duration_sec": ep.duration_sec(),
                    }
                )
        episodes.sort(key=lambda e: float("inf") if e["start_t"] is None else e["start_t"])
        return episodes

    def _robot_object_collision_episodes(self, rid: int, rel_fn):
        episodes = []
        for state in self._object_collisions.values():
            if state.robot_id != rid:
                continue
            for ep in state.episodes:
                episodes.append(
                    {
                        "object_name": state.object_name,
                        "start_t": rel_fn(ep.start_sec),
                        "end_t": rel_fn(ep.end_sec),
                        "duration_sec": ep.duration_sec(),
                    }
                )
        episodes.sort(key=lambda e: float("inf") if e["start_t"] is None else e["start_t"])
        return episodes

    # -----------------------------
    # Object collision updates (called by supervisor)
    # -----------------------------

    def update_object_collisions(self, colliding_pairs: List[Tuple[int, str]]) -> None:
        if self.run_start_sec is None:
            return

        now = self._now_sec()
        active = set(colliding_pairs)

        # Start new collisions
        for pair in active:
            state = self._object_collisions.get(pair)
            if state is None:
                state = ObjectCollisionState(robot_id=pair[0], object_name=pair[1], active=True)
                state.episodes.append(CollisionEpisode(start_sec=now))
                self._object_collisions[pair] = state
            elif not state.active:
                state.active = True
                state.episodes.append(CollisionEpisode(start_sec=now))

            st = self.stats.get(pair[0])
            if st is not None:
                st.collision_detected = True
            if self.first_collision_global_sec is None:
                self.first_collision_global_sec = now
                rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
                self.get_logger().warn(
                    f"[LOGGER] First GLOBAL collision at t={rel_t:.3f}s (robot {pair[0]} vs {pair[1]})"
                )

        # End collisions no longer active
        for pair, state in list(self._object_collisions.items()):
            if state.active and pair not in active:
                state.active = False
                if state.episodes and state.episodes[-1].end_sec is None:
                    state.episodes[-1].end_sec = now

    # -----------------------------
    # Robot-robot collision updates (called by supervisor when using ground-truth positions)
    # -----------------------------
    def update_robot_collisions(self, colliding_pairs: List[Tuple[int, int]]) -> None:
        if self.run_start_sec is None:
            return

        now = self._now_sec()
        active_set = set()
        for a, b in colliding_pairs:
            if a == b:
                continue
            key = (a, b) if a < b else (b, a)
            active_set.add(key)
            pair = self._collision_pairs.get(key)
            if pair is None:
                pair = CollisionPairState(a=key[0], b=key[1])
                self._collision_pairs[key] = pair
            if not pair.active:
                pair.active = True
                pair.episodes.append(CollisionEpisode(start_sec=now))
                if pair.a in self.stats:
                    self.stats[pair.a].collision_detected = True
                if pair.b in self.stats:
                    self.stats[pair.b].collision_detected = True
                if self.first_collision_global_sec is None:
                    self.first_collision_global_sec = now
                    rel_t = (now - self.run_start_sec) if self.run_start_sec is not None else now
                    self.get_logger().warn(
                        f"[LOGGER] First GLOBAL collision at t={rel_t:.3f}s (robots {pair.a}, {pair.b})"
                    )

        for key, pair in list(self._collision_pairs.items()):
            if pair.active and key not in active_set:
                pair.active = False
                if pair.episodes and pair.episodes[-1].end_sec is None:
                    pair.episodes[-1].end_sec = now
