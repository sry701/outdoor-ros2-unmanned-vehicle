from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 已有参数
    args = [
        DeclareLaunchArgument('speed', default_value='1545'),
        DeclareLaunchArgument('low', default_value='12'),
        DeclareLaunchArgument('kp', default_value='1.70'),
        DeclareLaunchArgument('ki', default_value='0.0'),
        DeclareLaunchArgument('kd', default_value='0.56'),
        DeclareLaunchArgument('Kp_s', default_value='150.0'),
        DeclareLaunchArgument('max_right_dis', default_value='1.5'),
        DeclareLaunchArgument('topic', default_value='/car_cmd_vel'),
        DeclareLaunchArgument('rate1', default_value='0.8'),
        DeclareLaunchArgument('rate2', default_value='2.2'),
        DeclareLaunchArgument('rate3', default_value='0.75'),
        DeclareLaunchArgument('run', default_value='1'),
        DeclareLaunchArgument('stop_angle', default_value='75'),

        # === 新增：zone4 参数 ===
        DeclareLaunchArgument('zone4_turn_deg', default_value='120'),
        DeclareLaunchArgument('zone4_speed_pwm', default_value='1540'),
    ]

    return LaunchDescription(args + [
        Node(
            package='racecar',
            executable='lx10',
            name='lx10',
            output='screen',
            parameters=[{
                'speed': LaunchConfiguration('speed'),
                'low': LaunchConfiguration('low'),
                'kp': LaunchConfiguration('kp'),
                'ki': LaunchConfiguration('ki'),
                'kd': LaunchConfiguration('kd'),
                'Kp_s': LaunchConfiguration('Kp_s'),
                'max_right_dis': LaunchConfiguration('max_right_dis'),
                'topic': LaunchConfiguration('topic'),
                'rate1': LaunchConfiguration('rate1'),
                'rate2': LaunchConfiguration('rate2'),
                'rate3': LaunchConfiguration('rate3'),
                'run': LaunchConfiguration('run'),
                'stop_angle': LaunchConfiguration('stop_angle'),

                # === 新增：zone4 参数传递 ===
                'zone4_turn_deg': LaunchConfiguration('zone4_turn_deg'),
                'zone4_speed_pwm': LaunchConfiguration('zone4_speed_pwm'),
            }]
        )
    ])
