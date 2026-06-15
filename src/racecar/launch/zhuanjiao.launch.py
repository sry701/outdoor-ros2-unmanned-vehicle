from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='racecar',                # ← 换成你的包名
            executable='zhuanjiao',    # ← 与 CMakeLists 安装名一致
            name='zhuanjiao',
            output='screen',
            parameters=[
                # —— 运行与 PWM 设定（和你原来的相同语义）——
                {'run': 0},
                {'speed_3': 1550},
                {'speed_0': 1550},
                {'angular_3': 45},
                {'angular_0': 90},

                # —— PWM->SI 标定（按你车辆实测调整）——
                {'v_max_fwd': 3.0},            # 2000 PWM 对应的最大前进速度（m/s）
                {'v_max_rev': 1.5},            # 1000 PWM 对应的最大倒车速度（m/s）
                {'steer_max_angle_deg': 60.0}, # 90±60 度为舵机线性区
                {'steer_max_rad': 1.2},        # 对应 ±1.2 rad/s（或你希望给控制器的角速度）

                # —— 话题名（与现有系统对齐，可按需改）——
                {'cmd_topic_si': '/cmd_vel'},
                {'cmd_topic_pwm': '/car_cmd_vel_pwm'},
                {'zone_topic': 'zone_topic'},
            ]
        )
    ])
