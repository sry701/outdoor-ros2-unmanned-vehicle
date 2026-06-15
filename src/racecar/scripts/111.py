#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
goal_loop_ros2.py  (周期发布版，非持久化 QoS)
- 从 CSV 读取路点（map 坐标，列: x,y[,qz,qw]）
- Nav2 ComputePathThroughPoses 一次性生成“全局路径”
- 默认 QoS（volatile），并按 repub_hz 周期重发
- 每次发布前刷新 Path 与所有 PoseStamped 的时间戳
- TF(map→base_frame) 实时计算最近路径点索引，打印“现在到第几个点了”
- 可选：/StartNav=1.0；接近末端时 /arrfinal=1.0
"""

import csv
import math
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathThroughPoses
from std_msgs.msg import Float64

from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


class GoalLoopROS2(Node):
    def __init__(self):
        super().__init__('goal_loop_ros2')

        # ---------- 参数 ----------
        self.declare_parameter('csv_path', '/home/davinci-mini/racecar/src/racecar/scripts/out_test.csv')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')      # 进度用：map→base_frame
        self.declare_parameter('use_initialpose', True)
        self.declare_parameter('init_x', 0.0)
        self.declare_parameter('init_y', 0.0)
        self.declare_parameter('init_yaw_deg', 0.0)
        self.declare_parameter('waypoint_reach_thresh', 0.7)  # 判定到达路点的距离阈值（米）

        self.declare_parameter('repub_hz', 5.0)                # 周期重发频率（Hz）
        self.declare_parameter('progress_hz', 5.0)             # 进度打印频率（Hz）
        self.declare_parameter('send_start_nav', True)         # 发 /StartNav=1.0
        self.declare_parameter('arrfinal_on_finish', True)     # 末端发 /arrfinal=1.0
        self.declare_parameter('finish_dist_thresh', 1.5)      # 靠近末端阈值（m）

        # 取参
        self.csv_path = self.get_parameter('csv_path').get_parameter_value().string_value
        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.use_initialpose = self.get_parameter('use_initialpose').get_parameter_value().bool_value
        self.init_x = float(self.get_parameter('init_x').value)
        self.init_y = float(self.get_parameter('init_y').value)
        init_yaw_deg = float(self.get_parameter('init_yaw_deg').value)
        self.init_qz, self.init_qw = self.yaw_to_qzw(math.radians(init_yaw_deg))

        self.repub_hz = float(self.get_parameter('repub_hz').value)
        self.progress_hz = float(self.get_parameter('progress_hz').value)
        self.send_start_nav = self.get_parameter('send_start_nav').get_parameter_value().bool_value
        self.arrfinal_on_finish = self.get_parameter('arrfinal_on_finish').get_parameter_value().bool_value
        self.finish_dist_thresh = float(self.get_parameter('finish_dist_thresh').value)

        # ---------- TF ----------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------- 发布者（默认 QoS = volatile） ----------
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.path_pub = self.create_publisher(Path, '/pure_pursuit_path', 10)
        self.start_nav_pub = self.create_publisher(Float64, '/StartNav', 1)
        self.arrfinal_pub  = self.create_publisher(Float64, '/arrfinal', 1)

        # ---------- Nav2 Action ----------
        self.client = ActionClient(self, ComputePathThroughPoses, 'compute_path_through_poses')

        # ---------- 读取 CSV 路点 ----------
        self.waypoints: List[PoseStamped] = self.load_csv_waypoints(self.csv_path, self.map_frame)
        if not self.waypoints:
            self.get_logger().error(f'CSV 无有效路点: {self.csv_path}')
            raise SystemExit(1)
        self.get_logger().info(f'读取路点: {len(self.waypoints)} 个')

        # ---------- 初始位姿（可选） ----------
        if self.use_initialpose:
            self.publish_initialpose(self.init_x, self.init_y, self.init_qz, self.init_qw)

        # ---------- 状态 ----------
        self.global_path: Optional[Path] = None
        self.nearest_idx = 0
        self.sent_arrfinal = False

        # ---------- 定时器 ----------
        self.plan_timer = self.create_timer(0.5, self.plan_once)                       # 就绪后只规划一次
        self.repub_timer = None                                                        # 有路径后开始重发
        self.progress_timer = self.create_timer(1.0 / max(self.progress_hz, 0.1), self.report_progress)
        self.waypoint_reach_thresh = float(self.get_parameter('waypoint_reach_thresh').value)

        self.wpt_idx = 0               # 下一个目标路点（基于 CSV 的原始路点）
        self.sent_arrfinal = False     # （保留原有）

    # ----------------- 工具函数 -----------------
    def yaw_to_qzw(self, yaw_rad: float):
        half = yaw_rad * 0.5
        return math.sin(half), math.cos(half)

    def load_csv_waypoints(self, csv_path: str, frame_id: str) -> List[PoseStamped]:
        out: List[PoseStamped] = []
        with open(csv_path, 'r', newline='') as f:
            reader = csv.reader(f)
            for row in reader:
                if not row:
                    continue
                if len(row) >= 4:
                    x, y, qz, qw = [float(v) for v in row[:4]]
                else:
                    x, y = [float(v) for v in row[:2]]
                    qz, qw = 0.0, 1.0
                ps = PoseStamped()
                ps.header.frame_id = frame_id
                ps.pose.position.x = x
                ps.pose.position.y = y
                ps.pose.orientation.z = qz
                ps.pose.orientation.w = qw
                out.append(ps)
        return out

    def publish_initialpose(self, x: float, y: float, qz: float, qw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # 简单协方差
        msg.pose.covariance[0]  = 0.05 * 0.05
        msg.pose.covariance[7]  = 0.05 * 0.05
        msg.pose.covariance[35] = (math.radians(5.0)) ** 2
        for _ in range(5):
            self.initial_pose_pub.publish(msg)
        self.get_logger().info('已发布 initialpose')

    # ----------------- 规划一次：生成“全局路径” -----------------
    def plan_once(self):
        if self.global_path is not None:
            return
        if not self.client.wait_for_server(timeout_sec=0.5):
            return

        goal = ComputePathThroughPoses.Goal()
        goal.goals = self.waypoints        # ★ 一次性通过所有路点
        goal.use_start = False             # 用 TF 当前位姿作为起点
        goal.start = PoseStamped()         # 占位

        self.get_logger().info('发送 ComputePathThroughPoses（全局路径）请求...')
        send_future = self.client.send_goal_async(goal)

        def _on_goal_sent(fut):
            handle = fut.result()
            if not handle.accepted:
                self.get_logger().error('规划请求被拒绝')
                return
            res_fut = handle.get_result_async()
            res_fut.add_done_callback(self._on_plan_result)

        send_future.add_done_callback(_on_goal_sent)

    def _touch_stamps(self, path: Path):
        """把路径和每个点的时间戳刷新为 now()，避免 TF 回放到过去"""
        t = self.get_clock().now().to_msg()
        path.header.stamp = t
        for ps in path.poses:
            ps.header.stamp = t

    def _on_plan_result(self, future):
        try:
            result = future.result().result
        except Exception as e:
            self.get_logger().error(f'规划失败: {e}')
            return

        path: Path = result.path
        if not path.poses:
            self.get_logger().warn('规划返回空路径')
            return

        path.header.frame_id = self.map_frame
        self.global_path = path
        self.nearest_idx = 0
        self.sent_arrfinal = False

        self._touch_stamps(self.global_path)
        self.path_pub.publish(self.global_path)
        self.get_logger().info(f'已发布全局路径到 /pure_pursuit_path（{len(path.poses)} 点）')

        if self.send_start_nav:
            self.start_nav_pub.publish(Float64(data=1.0))
            self.get_logger().info('已发布 StartNav=1.0')

        if self.repub_timer is None:
            period = 1.0 / max(self.repub_hz, 0.1)
            self.repub_timer = self.create_timer(period, self._repub_path)

    def _repub_path(self):
        if self.global_path is None:
            return
        self._touch_stamps(self.global_path)
        self.path_pub.publish(self.global_path)

    # ----------------- 进度打印：“现在到第几个点了” -----------------
   # 2) 用这个“只按原始路点计数”的版本覆盖原来的 report_progress()

    # ----------------- 进度打印：“只按原始路点计数” -----------------
    def report_progress(self):
        """只按 CSV 的“原始路点”打印进度，并在终点触发 /arrfinal（一次）。"""
        import math
        from rclpy.time import Time
        from std_msgs.msg import Float64

        # 若没这些成员，给出默认值，避免你改别处
        if not hasattr(self, 'wpt_idx'):
            self.wpt_idx = 0
        reach = getattr(self, 'waypoint_reach_thresh', 0.7)          # 单点到达阈值（米）
        finish = getattr(self, 'finish_dist_thresh', reach)           # 终点阈值（米）
        sent_final = getattr(self, 'sent_arrfinal', False)

        # 没原始路点 or TF 不可用：不打印
        if not hasattr(self, 'waypoints') or not self.waypoints:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            rx = tf.transform.translation.x
            ry = tf.transform.translation.y
        except Exception:
            return

        total = len(self.waypoints)
        advanced = False

        # “吃掉”所有已到达的原始路点（避免高速通过时漏计）
        while self.wpt_idx < total:
            p = self.waypoints[self.wpt_idx].pose.position
            d = math.hypot(rx - p.x, ry - p.y)
            if d > reach:
                # 未到达当前原始路点：提示目标路点与剩余距离
                self.get_logger().info(
                    f'→ 目标原始路点 {self.wpt_idx + 1}/{total}，距离 {d:.2f} m')
                break
            # 到达当前原始路点
            self.get_logger().info(
                f'✅ 已到达原始路点 {self.wpt_idx + 1}/{total} (x={p.x:.2f}, y={p.y:.2f})')
            self.wpt_idx += 1
            advanced = True

        # 抵达最后一个原始路点后，靠近终点再触发 /arrfinal（只触发一次）
        if not sent_final and self.wpt_idx >= total:
            last = self.waypoints[-1].pose.position
            d_last = math.hypot(rx - last.x, ry - last.y)
            if d_last <= finish:
                self.arrfinal_pub.publish(Float64(data=1.0))
                self.sent_arrfinal = True
                self.get_logger().info('已到达最后一个“原始路点”，发布 /arrfinal = 1.0')

        # 若本周期推进了路点，顺带提示下一个目标
        if advanced and self.wpt_idx < total:
            p = self.waypoints[self.wpt_idx].pose.position
            dnext = math.hypot(rx - p.x, ry - p.y)
            self.get_logger().info(
                f'→ 下一个原始路点 {self.wpt_idx + 1}/{total}，当前距离 {dnext:.2f} m')



def main():
    rclpy.init()
    node = GoalLoopROS2()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
