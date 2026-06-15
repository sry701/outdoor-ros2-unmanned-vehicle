from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ---- 可调启动参数（按需改/命令行覆盖）----
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic', default_value='/odom_combined',
        description='Odometry topic for controller')
    path_topic_arg = DeclareLaunchArgument(
        'path_topic', default_value='/pure_pursuit_path',
        description='Global path topic published by goal_loop_ros2')
    cmd_topic_arg = DeclareLaunchArgument(
        'cmd_topic', default_value='/car_cmd_vel',  # 你的底盘驱动订阅这个
        description='Command topic to the driver')
    nav_flag_arg = DeclareLaunchArgument(
        'nav_flag', default_value='1.0',            # 置 1 才会运行控制循环；若你走 /StartNav 触发，可以改成 0
        description='Set 1.0 to start immediately')

    controller = Node(
        package='racecar',
        executable='zhuizong',  # ← 你的ROS2可执行名
        name='zhuizong',
        output='screen',
        parameters=[{
            # --- 话题/坐标系 ---
            'odom_topic':     LaunchConfiguration('odom_topic'),
            'path_topic':     LaunchConfiguration('path_topic'),
            'cmd_topic':      LaunchConfiguration('cmd_topic'),
            'map_frame':      'map',
            'odom_frame':     'odom_combined',

            # --- 你的控制参数（照ROS1）---
            'baseSpeed':      40.0,
            'baseAngle':      0.0,
            'Angle_gain_p':  -3.5,
            'Angle_gain_d':  -3.0,
            'Lfw':            1.0,
            'vp_max_base':    40.0,
            'vp_min':         40.0,

            'Kp_s':           500.0,
            'angular_stop':   84,
            'speed_stop':     1300,

            # 控制循环开关：1.0 立即运行；0.0 等待 /StartNav 话题触发
            'nav_flag':       LaunchConfiguration('nav_flag'),
        }]
    )

    return LaunchDescription([
        odom_topic_arg, path_topic_arg, cmd_topic_arg, nav_flag_arg,
        controller
    ])
