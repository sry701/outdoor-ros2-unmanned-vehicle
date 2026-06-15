#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Int32, Float64

class PoseEstimate2D(Node):
    def __init__(self):
        super().__init__('pose_estimate_2d')

        # ----- 参数（可用 ros2 参数覆盖）-----
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('alpha_deg', 90.0)      # 机器人朝向（度）
        self.declare_parameter('x_pos', -8.0)
        self.declare_parameter('y_pos', 0.0)
        self.declare_parameter('zone_trigger', 2)      # zone_topic 触发值
        self.declare_parameter('repeat_count', 3)      # 为防丢包，重复发布次数
        self.declare_parameter('repeat_period', 0.1)   # 重发间隔（秒）

        self.frame_id       = self.get_parameter('frame_id').get_parameter_value().string_value
        self.alpha_rad      = math.radians(float(self.get_parameter('alpha_deg').value))
        self.x_pos          = float(self.get_parameter('x_pos').value)
        self.y_pos          = float(self.get_parameter('y_pos').value)
        self.zone_trigger   = int(self.get_parameter('zone_trigger').value)
        self.repeat_count   = int(self.get_parameter('repeat_count').value)
        self.repeat_period  = float(self.get_parameter('repeat_period').value)

        # ----- Pub/Sub -----
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.zone_sub = self.create_subscription(Int32, 'zone_topic', self.zone_cb, 10)
        self.x_sub    = self.create_subscription(Float64, 'car_x_coordinate', self.x_cb, 10)
        self.y_sub    = self.create_subscription(Float64, 'car_y_coordinate', self.y_cb, 10)

        # 状态
        self.has_published = False
        self._rep_timer = None
        self._repeat_remaining = 0

        self.get_logger().info(
            f'Waiting zone_topic=={self.zone_trigger} to set initial pose... '
            f'(frame={self.frame_id}, default x={self.x_pos}, y={self.y_pos}, yaw={math.degrees(self.alpha_rad):.1f}°)'
        )

    # ---- Callbacks ----
    def zone_cb(self, msg: Int32):
        if self.has_published:
            return
        if msg.data != self.zone_trigger:
            return

        pose_msg = self._make_initial_pose()
        self._publish_once(pose_msg)
        self.has_published = True

        # 可靠起见，按需重复发布几次（避免 AMCL 尚未订阅时丢包）
        self._repeat_remaining = max(0, self.repeat_count - 1)
        if self._repeat_remaining > 0:
            self._rep_timer = self.create_timer(self.repeat_period, lambda: self._republish_timer(pose_msg))

    def x_cb(self, msg: Float64):
        self.x_pos = msg.data

    def y_cb(self, msg: Float64):
        self.y_pos = msg.data

    # ---- Helpers ----
    def _make_initial_pose(self) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.pose.position.x = self.x_pos
        msg.pose.pose.position.y = self.y_pos

        # 正确的平面四元数：z=sin(yaw/2), w=cos(yaw/2)
        msg.pose.pose.orientation.z = math.sin(self.alpha_rad * 0.5)
        msg.pose.pose.orientation.w = math.cos(self.alpha_rad * 0.5)

        # （可选）给一点合理协方差
        msg.pose.covariance[0]  = 0.05 * 0.05
        msg.pose.covariance[7]  = 0.05 * 0.05
        msg.pose.covariance[35] = math.radians(5.0) ** 2
        return msg

    def _publish_once(self, pose_msg: PoseWithCovarianceStamped):
        self.initial_pose_pub.publish(pose_msg)
        self.get_logger().info(f'Set initial pose: x={self.x_pos:.3f}, y={self.y_pos:.3f}, yaw={math.degrees(self.alpha_rad):.1f}°')

    def _republish_timer(self, pose_msg: PoseWithCovarianceStamped):
        if self._repeat_remaining <= 0:
            if self._rep_timer:
                self._rep_timer.cancel()
                self._rep_timer = None
            return
        # 更新时间戳并重发
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        self.initial_pose_pub.publish(pose_msg)
        self._repeat_remaining -= 1

def main():
    rclpy.init()
    node = PoseEstimate2D()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()