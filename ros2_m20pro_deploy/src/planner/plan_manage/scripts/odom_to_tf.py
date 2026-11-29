#!/usr/bin/env python3
"""将 Super-LIO 里程计 (/lio/odom 或 /lio/robo/odom) 广播为 world -> base_link 动态 TF。

Odometry-to-TF broadcaster (`world -> base_link`) for RViz2 & downstream visualization.

设计依据 (对应 §3.1 & A0-3 / F-35):
  - Super-LIO 默认只广播 `world -> imu` TF；本节点补发 `world -> base_link`。
  - 严禁基于 `/LIDAR/POINTS` 的 header (`lidar_link`) 伪造 TF。
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


def build_tf_from_odom(odom_msg, parent_frame, child_frame, stamp_override=None):
    """将有效 Odometry 消息转换为 TransformStamped；含 NaN 或零四元数时返回 None。"""
    p = odom_msg.pose.pose.position
    q = odom_msg.pose.pose.orientation
    vals = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(float(v)) for v in vals):
        return None
    q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if q_norm < 1e-6:
        return None

    tf_msg = TransformStamped()
    tf_msg.header.stamp = stamp_override if stamp_override is not None else odom_msg.header.stamp
    tf_msg.header.frame_id = parent_frame or odom_msg.header.frame_id or "world"
    tf_msg.child_frame_id = child_frame
    tf_msg.transform.translation.x = float(p.x)
    tf_msg.transform.translation.y = float(p.y)
    tf_msg.transform.translation.z = float(p.z)
    tf_msg.transform.rotation.x = float(q.x) / q_norm
    tf_msg.transform.rotation.y = float(q.y) / q_norm
    tf_msg.transform.rotation.z = float(q.z) / q_norm
    tf_msg.transform.rotation.w = float(q.w) / q_norm
    return tf_msg


class OdomToTfNode(Node):
    """订阅定位里程计并广播 world -> base_link TF 的轻量 ROS 2 节点。"""

    def __init__(self):
        super().__init__("odom_to_tf")
        self.odom_topic = str(self.declare_parameter("odom_topic", "/lio/odom").value)
        self.parent_frame = str(self.declare_parameter("parent_frame", "world").value)
        self.child_frame = str(self.declare_parameter("child_frame", "base_link").value)
        self.restamp_to_now = bool(self.declare_parameter("restamp_to_now", False).value)

        self.broadcaster = TransformBroadcaster(self)
        self.sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"OdomToTf ready: '{self.odom_topic}' -> TF '{self.parent_frame}' -> '{self.child_frame}'"
        )

    def _odom_callback(self, msg):
        stamp = self.get_clock().now().to_msg() if self.restamp_to_now else None
        tf_msg = build_tf_from_odom(msg, self.parent_frame, self.child_frame, stamp)
        if tf_msg is None:
            self.get_logger().warning("Ignored non-finite or zero-quaternion odom frame", throttle_duration_sec=2.0)
            return
        self.broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
