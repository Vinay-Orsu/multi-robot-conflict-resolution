import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from tf2_msgs.msg import TFMessage

class TurtleTFRelay(Node):
    def __init__(self):
        super().__init__('turtle_tf_relay')

        self.declare_parameter("namespace", "turtle0")
        self.declare_parameter("rewrite_frames", False)
        ns = self.get_parameter("namespace").get_parameter_value().string_value
        rewrite_frames = self.get_parameter("rewrite_frames").get_parameter_value().bool_value

        self.ns = ns
        self.rewrite_frames = rewrite_frames

        qos_tf = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_tf_static = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.sub_tf = self.create_subscription(
            TFMessage, "/tf", self.cb_tf, qos_tf)

        self.pub_tf = self.create_publisher(
            TFMessage, f"/{ns}/tf", qos_tf)

        self.sub_tf_static = self.create_subscription(
            TFMessage, "/tf_static", self.cb_tf_static, qos_tf_static)

        self.pub_tf_static = self.create_publisher(
            TFMessage, f"/{ns}/tf_static", qos_tf_static)

        self.get_logger().info(f"Relay running for namespace: {ns}; rewrite_frames={self.rewrite_frames}")

    def rewrite(self, transform):
        new_tf = copy.deepcopy(transform)
        if self.rewrite_frames:
            new_tf.header.frame_id = f"{self.ns}/{transform.header.frame_id}"
            new_tf.child_frame_id  = f"{self.ns}/{transform.child_frame_id}"
        return new_tf

    def cb_tf(self, msg):
        new_msg = TFMessage()
        for t in msg.transforms:
            new_msg.transforms.append(self.rewrite(t))
        self.pub_tf.publish(new_msg)

    def cb_tf_static(self, msg):
        new_msg = TFMessage()
        for t in msg.transforms:
            new_msg.transforms.append(self.rewrite(t))
        self.pub_tf_static.publish(new_msg)

def main():
    rclpy.init()
    node = TurtleTFRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
