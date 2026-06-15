#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from nav2_msgs.msg import Costmap
from std_msgs.msg import Bool
import time

class InflationProbe(Node):
    def __init__(self):
        super().__init__('pengzhang')

        # ---- 可配置参数（支持在 launch/YAML 中 override） ----
        self.declare_parameter('global_costmap_topic', '/global_costmap/global_costmap/costmap')
        self.declare_parameter('local_costmap_topic',  '/local_costmap/local_costmap/costmap')
        self.declare_parameter('min_inflated_ratio',   0.001)  # 膨胀像素(1..252)占比阈值
        self.declare_parameter('stable_frames',        5)      # 连续满足条件的帧数
        self.declare_parameter('timeout_sec',          20.0)   # 超时（秒）
        self.declare_parameter('run_once',             True)   # 就绪后是否自动退出

        self.global_topic = self.get_parameter('global_costmap_topic').get_parameter_value().string_value
        self.local_topic  = self.get_parameter('local_costmap_topic').get_parameter_value().string_value
        self.min_ratio    = float(self.get_parameter('min_inflated_ratio').value)
        self.k_frames     = int(self.get_parameter('stable_frames').value)
        self.timeout_sec  = float(self.get_parameter('timeout_sec').value)
        self.run_once     = bool(self.get_parameter('run_once').value)

        # ---- QoS：可靠、非持久 ----
        qos = QoSProfile(depth=1,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.VOLATILE)

        # 订阅 costmap
        self.g_hist = []
        self.l_hist = []
        self.got_g = False
        self.got_l = False
        self.g_ready = False
        self.l_ready = False

        self.sub_g = self.create_subscription(Costmap, self.global_topic, self._g_cb, qos)
        self.sub_l = self.create_subscription(Costmap, self.local_topic,  self._l_cb, qos)

        # 发布 readiness
        self.ready_pub = self.create_publisher(Bool, '/inflation_ready', 1)

        # 定时检查
        self.start_time = time.time()
        self.timer = self.create_timer(0.2, self._tick)

        self.get_logger().info(
            f'[Probe] Watching inflation on:\n'
            f'  global: {self.global_topic}\n'
            f'  local : {self.local_topic}\n'
            f'  min_inflated_ratio={self.min_ratio}, stable_frames={self.k_frames}, timeout={self.timeout_sec}s'
        )

    @staticmethod
    def _inflated_ratio(data):
        # 1..252 看作“膨胀区像素”，0=free，≥253=lethal/inscribed
        if not data:
            return 0.0
        total = len(data)
        inflated = 0
        # data 是 python array('B') 或 list[int]
        for v in data:
            if 1 <= v <= 252:
                inflated += 1
        return inflated / float(total)

    def _update_hist(self, msg, hist_name):
        ratio = self._inflated_ratio(msg.data)
        hist = getattr(self, hist_name)
        hist.append(ratio)
        if len(hist) > self.k_frames:
            hist.pop(0)
        # 判定：连续 k 帧比例都 ≥ 阈值 即认为稳定
        if len(hist) == self.k_frames and all(x >= self.min_ratio for x in hist):
            return True, ratio
        return False, ratio

    def _g_cb(self, msg: Costmap):
        self.got_g = True
        ready, ratio = self._update_hist(msg, 'g_hist')
        self.g_ready = ready

    def _l_cb(self, msg: Costmap):
        self.got_l = True
        ready, ratio = self._update_hist(msg, 'l_hist')
        self.l_ready = ready

    def _publish_ready(self, value: bool):
        msg = Bool()
        msg.data = value
        self.ready_pub.publish(msg)

    def _tick(self):
        now = time.time()
        # 打印首次收到
        if self.got_g and self.got_l and (len(self.g_hist) == 1 or len(self.l_hist) == 1):
            self.get_logger().info('[Probe] Received first costmap frames.')

        # 就绪判定
        if self.g_ready and self.l_ready:
            self.get_logger().info('[Probe] Costmap inflation: READY (global & local)')
            self._publish_ready(True)
            if self.run_once:
                # 只发一次就退出（比赛里也可把 run_once=false 当后台心跳用）
                rclpy.shutdown()
            else:
                # 保持运行，不再频繁打印
                self.destroy_timer(self.timer)
            return

        # 超时处理
        if (now - self.start_time) > self.timeout_sec:
            self.get_logger().warn('[Probe] Inflation not stable before timeout.')
            self._publish_ready(False)
            if self.run_once:
                rclpy.shutdown()
            else:
                self.destroy_timer(self.timer)

def main():
    rclpy.init()
    node = InflationProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
