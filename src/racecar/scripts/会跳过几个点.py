#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateThroughPoses
from geometry_msgs.msg import PoseStamped, Twist
import csv
from std_srvs.srv import Trigger  # 导入 Trigger 服务

class NavThroughPosesClient(Node):
    def __init__(self):
        super().__init__('nav_through_poses_client')
        self._action_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.car_cmd_vel_pub = self.create_publisher(Twist, '/car_cmd_vel', 10)
        self.distance_remaining = None
        self.is_paused = False  # 标志位，用于控制是否暂停导航
        self.completed_laps = -1  # 已完成的圈数
        self.target_laps = 3     # 目标圈数
        self.poses = []          # 保存路径点列表
        self.lap_completed = False  # 标志位，用于判断一圈是否完成

    def send_goal(self, poses):
        self.poses = poses  # 保存路径点列表
        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = poses

        self._action_client.wait_for_server(timeout_sec=10.0)
        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Navigation result: {0}'.format(result))
        # # 如果需要继续导航，重新发送目标
        if self.completed_laps >= self.target_laps and self.is_paused == True:
            rclpy.shutdown()

        #     self.send_goal(self.poses)
            # self.completed_laps += 1
        # else:
        #     rclpy.shutdown()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        if feedback.distance_remaining > 0.0 and not self.is_paused:
            # 3米以内立刻输出
            if feedback.distance_remaining <= 3.0:
                self.get_logger().info(f'Distance to target: {feedback.distance_remaining:.2f} meters')
                self.distance_remaining = feedback.distance_remaining
            # 3米以上每变化0.5米输出一次
            else:
                # 如果是第一次进入循环或者距离变化超过0.5米，则输出
                if not hasattr(self, 'last_output_distance') or abs(feedback.distance_remaining - self.last_output_distance) >= 0.5:
                    self.get_logger().info(f'Distance to target: {feedback.distance_remaining:.2f} meters')
                    self.distance_remaining = feedback.distance_remaining
                    self.last_output_distance = feedback.distance_remaining  # 更新上次输出的距离
        # if feedback.distance_remaining > 0.0 and not self.is_paused:
        #     self.get_logger().info(f'Distance to target: {feedback.distance_remaining:.2f} meters')
        #     self.distance_remaining = feedback.distance_remaining

        # 判断是否到达目标点
        if feedback.distance_remaining < 0.5 and not self.is_paused and not self.lap_completed:
            # 当到达目标点时，记录完成一圈
            self.completed_laps += 1

            self.send_goal(self.poses)

            self.lap_completed = True  # 设置一圈完成标志位
            self.get_logger().info(f'+++++++++++++++++Completed {self.completed_laps} laps.++++++++++++++++++++++')
            # 如果完成指定圈数，则停止机器人
        if self.completed_laps >= self.target_laps:
            self.is_paused = True  # 设置标志位为暂停状态
            self.get_logger().info('Reached the target number of laps, stopping the robot.')
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.car_cmd_vel_pub.publish(twist)

        # 判断是否离开目标点
        if feedback.distance_remaining > 1.0 and self.lap_completed:
            self.lap_completed = False  # 重置一圈完成标志位
            # else:
                # 否则，继续导航
                # self.get_logger().info('Continuing to next lap.')
                # 创建一个定时器，在 4 秒后重置 lap_completed
                # self.timer = self.create_timer(4.0, self.reset_lap_completed)

        # # 判断是否离开目标点
        # if feedback.distance_remaining > 1.0 and self.lap_completed:
        #     # 这里不再直接重置 lap_completed，而是依赖定时器
        #     pass

    # def reset_lap_completed(self):
    #     # 重置一圈完成标志位
    #     self.lap_completed = False
    #     self.get_logger().info('Reset lap completed flag.')
    #     # 销毁定时器
    #     self.timer.cancel()
    #     self.timer = None



    def cmd_vel_callback(self, msg):
        # 如果剩余距离小于 1 米且标志位为暂停状态，发送零速度
        if self.distance_remaining is not None and self.distance_remaining > 0.5 and not self.is_paused:
            # 否则，正常转发速度命令
            self.car_cmd_vel_pub.publish(msg)
        # else if 

def read_waypoints_from_csv(filename):
    waypoints = []
    with open(filename, 'r') as f:
        reader = csv.reader(f)
        for row in reader:
            if len(row) == 4:  # Ensure each row has x, y, z, w
                waypoints.append({
                    "x": float(row[0]),
                    "y": float(row[1]),
                    "z": float(row[2]),
                    "w": float(row[3])
                })
    return waypoints

def main(args=None):
    rclpy.init(args=args)

    client = NavThroughPosesClient()

    # 从CSV文件读取导航点
    waypoints = read_waypoints_from_csv('/home/davinci-mini/racecar/src/racecar/scripts/test.csv')
    # waypoints = read_waypoints_fr


    # 将导航点转换为 PoseStamped 消息
    poses = []
    for point in waypoints:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp.sec = 0
        pose.pose.position.x = point["x"]
        pose.pose.position.y = point["y"]
        pose.pose.position.z = point["z"]
        pose.pose.orientation.w = point["w"]
        poses.append(pose)

    client.send_goal(poses)

    rclpy.spin(client)

if __name__ == '__main__':
    main()