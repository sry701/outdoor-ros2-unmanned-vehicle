#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateThroughPoses
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Int32
import csv
import time
from typing import List


class NavThroughPosesClient(Node):
    def __init__(self):
        super().__init__('nav_through_poses_client')

        # ---- Nav2 串路点动作客户端 ----
        self._action_client = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses'
        )

        # ---- 速度“闸门”：/cmd_vel -> /car_cmd_vel ----
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
        self.car_cmd_vel_pub = self.create_publisher(Twist, '/car_cmd_vel', 10)

        # ---- 订阅定位/分区：由 dingwei.cpp 发布 ----
        self.zone_sub = self.create_subscription(
            Int32, 'zone_topic', self.zone_callback, 10
        )

        # ---- 运行状态 ----
        self.distance_remaining = None
        self.goal_finished = False
        self.current_x = None
        self.current_y = None
        self.last_goal_x = None
        self.last_goal_y = None

        # ---- 路点相关（用于打印“第几个导航点”）----
        self.poses: List[PoseStamped] = []   # 保存发送给 Nav2 的路点
        self.reached_waypoints = set()       # 已到达的路点索引，防止重复打印
        self.waypoint_reach_radius = 0.5     # 判定到达的距离阈值（米），可调
        self._last_print_idx = -1            # 最近一次打印到达的索引（可用于串行递增打印）

        # ---- 停车控制（基于 zone==2）----
        self.stop_duration = 2.8       # 停车秒数（可调）
        self.zone2_cooldown = 8.0      # 冷却时间秒（可调）
        self.last_zone2_stop_time = 0.0
        self.is_paused_zone2 = False
        self.stop_timer_zone2 = None

        # 心跳打印，便于调试
        self.create_timer(1.0, self._heartbeat)

        self.get_logger().info('NavThroughPosesClient 启动完成')

    # 调试心跳：看看是否处于暂停中
    def _heartbeat(self):
        if self.is_paused_zone2:
            self.get_logger().info('暂停中（zone=2 触发），等待自动恢复...')

    # 订阅 zone_topic 的回调：收到 zone==2 则停车一次
    def zone_callback(self, msg: Int32):
        zone = msg.data
        now = time.time()
        if zone == 2 and not self.is_paused_zone2:
            if (now - self.last_zone2_stop_time) > self.zone2_cooldown:
                self.get_logger().info(
                    f'收到 zone=2，停车 {self.stop_duration:.1f}s（进入冷却）'
                )
                self.is_paused_zone2 = True
                self.last_zone2_stop_time = now  # 先记时间，防抖

                # 立即下发刹停
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                self.car_cmd_vel_pub.publish(twist)

                # 定时恢复
                if self.stop_timer_zone2 is None:
                    self.stop_timer_zone2 = self.create_timer(
                        self.stop_duration, self.resume_after_zone2_stop
                    )
            else:
                left = self.zone2_cooldown - (now - self.last_zone2_stop_time)
                self.get_logger().info(
                    f'zone=2 触发被冷却抑制，还需 {left:.1f}s'
                )

    # 停车后恢复
    def resume_after_zone2_stop(self):
        self.get_logger().info('zone=2 停车结束，恢复导航')
        self.is_paused_zone2 = False
        if self.stop_timer_zone2 is not None:
            self.destroy_timer(self.stop_timer_zone2)
            self.stop_timer_zone2 = None

    # 发送路点（CSV 读入后调用）
    def send_goal(self, poses: List[PoseStamped]):
        # 保存一份到成员变量，便于反馈回调里判断到达了第几个导航点
        self.poses = poses
        self.reached_waypoints.clear()
        self._last_print_idx = -1

        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = poses

        # 记录终点用于最终停车
        last_pose = poses[-1].pose
        self.last_goal_x = last_pose.position.x
        self.last_goal_y = last_pose.position.y
        self.goal_finished = False
        self.distance_remaining = None
        self.current_x = None
        self.current_y = None

        # 发送目标
        self._action_client.wait_for_server(timeout_sec=10.0)
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        self._send_goal_future.add_done_callback(self.goal_response_callback)
        self.get_logger().info(f'已发送 {len(poses)} 个路点给 Nav2')

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return
        self.get_logger().info('Goal accepted')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Navigation result: {result}')

    # Nav2 反馈：记录当前位姿与剩余距离；做终点停车；打印路点到达序号
    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback

        # 当前位姿
        if hasattr(feedback, 'current_pose'):
            self.current_x = feedback.current_pose.pose.position.x
            self.current_y = feedback.current_pose.pose.position.y

        # 剩余距离
        if hasattr(feedback, 'distance_remaining') and feedback.distance_remaining is not None:
            if feedback.distance_remaining > 0.0:
                self.distance_remaining = feedback.distance_remaining

        # —— 路点到达判定 —— #
        if self.current_x is not None and self.current_y is not None and self.poses:
            # 寻找最近的未打印路点（或者简单串行：按顺序检查）
            # 这里选择按**顺序**检查，避免倒车/绕圈导致回头打印旧点
            start_idx = max(self._last_print_idx + 1, 0)
            for i in range(start_idx, len(self.poses)):
                px = self.poses[i].pose.position.x
                py = self.poses[i].pose.position.y
                dx = self.current_x - px
                dy = self.current_y - py
                if (dx * dx + dy * dy) ** 0.5 < self.waypoint_reach_radius and i not in self.reached_waypoints:
                    self.reached_waypoints.add(i)
                    self._last_print_idx = i
                    self.get_logger().info(f'已到达第 {i + 1}/{len(self.poses)} 个导航点: ({px:.2f}, {py:.2f})')
                else:
                    # 只要第一个未达成的路点还没到半径，就不继续判后续，保证严格按序
                    if i not in self.reached_waypoints:
                        break

        # —— 最终目标到达停车 —— #
        if (
            self.current_x is not None
            and self.current_y is not None
            and not self.goal_finished
            and self.last_goal_x is not None
            and self.last_goal_y is not None
        ):
            dx = self.current_x - self.last_goal_x
            dy = self.current_y - self.last_goal_y
            if (dx * dx + dy * dy) ** 0.5 < self.waypoint_reach_radius:
                self.get_logger().info('到达最终目标，停车')
                self.goal_finished = True
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                self.car_cmd_vel_pub.publish(twist)

    # 速度闸门：暂停/到站时拦截 /cmd_vel；其余透传给 /car_cmd_vel
    def cmd_vel_callback(self, msg: Twist):
        if (
            self.distance_remaining is not None
            and self.distance_remaining > self.waypoint_reach_radius
            and not self.is_paused_zone2
            and not self.goal_finished
        ):
            self.car_cmd_vel_pub.publish(msg)
        # 否则不转发，相当于强制停车


def read_waypoints_from_csv(filename):
    waypoints = []
    with open(filename, 'r') as f:
        reader = csv.reader(f)
        for row in reader:
            # 每行: x, y, z, w
            if len(row) == 4:
                waypoints.append({
                    "x": float(row[0]),
                    "y": float(row[1]),
                    "z": float(row[2]),
                    "w": float(row[3])
                })
    return waypoints


def main(args=None):
    rclpy.init(args=args)
    node = NavThroughPosesClient()

    # 读入路点（按你的路径）
    waypoints = read_waypoints_from_csv(
        '/home/davinci-mini/racecar/src/racecar/scripts/out_test.csv'
    )

    poses = []
    for pt in waypoints:
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        # 时间戳可不填，Nav2 会处理；若需要可用 node.get_clock().now().to_msg()
        ps.pose.position.x = pt["x"]
        ps.pose.position.y = pt["y"]
        ps.pose.position.z = pt["z"]
        ps.pose.orientation.w = pt["w"]
        poses.append(ps)

    if not poses:
        node.get_logger().error('CSV 未读取到任何路点，退出。')
        rclpy.shutdown()
        return

    node.send_goal(poses)
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()