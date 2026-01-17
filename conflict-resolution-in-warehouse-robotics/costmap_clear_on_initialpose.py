import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap


class CostmapClearOnInitialPose(Node):
    def __init__(self):
        super().__init__("costmap_clear_on_initialpose")

        self.declare_parameter("clear_local", True)
        self.declare_parameter("clear_global", True)
        self.declare_parameter("clear_every_time", False)
        self.declare_parameter("check_period_s", 0.2)

        self.clear_local = bool(self.get_parameter("clear_local").value)
        self.clear_global = bool(self.get_parameter("clear_global").value)
        self.clear_every_time = bool(self.get_parameter("clear_every_time").value)
        self.check_period_s = float(self.get_parameter("check_period_s").value)

        self._pending_clear = False
        self._cleared_once = False

        self._local_client = self.create_client(
            ClearEntireCostmap, "local_costmap/clear_entirely_local_costmap"
        )
        self._global_client = self.create_client(
            ClearEntireCostmap, "global_costmap/clear_entirely_global_costmap"
        )

        self._sub = self.create_subscription(
            PoseWithCovarianceStamped, "initialpose", self._on_initial_pose, 10
        )

        self._timer = self.create_timer(self.check_period_s, self._tick)

    def _on_initial_pose(self, _msg: PoseWithCovarianceStamped):
        if self._cleared_once and not self.clear_every_time:
            return
        self._pending_clear = True

    def _tick(self):
        if not self._pending_clear:
            return

        if self.clear_local and not self._local_client.service_is_ready():
            return
        if self.clear_global and not self._global_client.service_is_ready():
            return

        req = ClearEntireCostmap.Request()

        if self.clear_local:
            future = self._local_client.call_async(req)
            future.add_done_callback(lambda f: self._log_result(f, "local_costmap"))

        if self.clear_global:
            future = self._global_client.call_async(req)
            future.add_done_callback(lambda f: self._log_result(f, "global_costmap"))

        self._pending_clear = False
        self._cleared_once = True
        self.get_logger().info("Clearing costmaps after initial pose.")

    def _log_result(self, future, label: str):
        try:
            future.result()
            self.get_logger().info(f"Cleared {label}.")
        except Exception as e:
            self.get_logger().warn(f"Failed to clear {label}: {e}")


def main():
    rclpy.init()
    node = CostmapClearOnInitialPose()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
