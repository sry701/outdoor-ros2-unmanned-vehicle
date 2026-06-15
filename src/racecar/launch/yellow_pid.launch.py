from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='racecar',
            executable='demo02_yellow',
            name='demo02_yellow',
            parameters=[
                {'lower_h': 18},
                {'lower_s': 70},
                {'lower_v': 91},
                {'upper_h': 172},
                {'upper_s': 193},
                {'upper_v': 255}
            ]
        ),
        Node(
            package='racecar',
            executable='car_yellow_pid',
            name='car_yellow_pid',
            parameters=[
                {'kp': 22.0},
                {'kd': 0.0},
                {'normal_speed': 0.45},
                {'slow_speed': 0.4},
                {'max_steering_angle': 0.5},
                {'run': 1}
            ]
        )
    ])