#!/usr/bin/env python3
import os
import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

class MapSco(Node):
    def __init__(self):
        super().__init__('map_sco')

        # 可配置：open.py 的路径（可在 launch/命令行覆盖）
        self.declare_parameter('open_script_path', '/racecar/src/racecar/scripts/open.py')
        self.open_script_path = self.get_parameter('open_script_path').get_parameter_value().string_value

        # 订阅 /map_sco
        self.sub = self.create_subscription(Float64, '/map_sco', self.map_flag_cb, 10)

        # （可选）完成后复位为 0
        self.reset_pub = self.create_publisher(Float64, '/map_sco', 10)

        self.get_logger().info('启动 map 保存、关闭、开启程序（ROS2）')

    def map_flag_cb(self, msg: Float64):
        if msg.data == 1.0:
            self.get_logger().info('map_save_begin.............................................')

            if not os.path.isfile(self.open_script_path):
                self.get_logger().error(f'open.py 不存在: {self.open_script_path}')
                return

            try:
                # 调用外部脚本：python3 /racecar/src/racecar/src/open.py
                subprocess.run(['python3', self.open_script_path], check=True)
                self.get_logger().info('open.py 执行完成')
            except subprocess.CalledProcessError as e:
                self.get_logger().error(f'open.py 执行失败，返回码 {e.returncode}')
            except Exception as e:
                self.get_logger().error(f'执行 open.py 异常: {e!r}')

            # （可选）复位：发布 0.0，防止重复触发
            reset = Float64()
            reset.data = 0.0
            self.reset_pub.publish(reset)

def main(args=None):
    rclpy.init(args=args)
    node = MapSco()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
