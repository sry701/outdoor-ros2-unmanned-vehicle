# launch/dingwei.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def f(name: str):
    # 把 LaunchConfiguration 转成 float，供数值参数使用
    return PythonExpression(['float(', LaunchConfiguration(name), ')'])

def generate_launch_description():
    args = [
        # 区域1
        DeclareLaunchArgument('x1_min', default_value='1.0'),
        DeclareLaunchArgument('y1_min', default_value='1.0'),
        DeclareLaunchArgument('x1_max', default_value='3.0'),
        DeclareLaunchArgument('y1_max', default_value='4.0'),
        # 区域2
        DeclareLaunchArgument('x2_min', default_value='-8.0'),
        DeclareLaunchArgument('y2_min', default_value='-1.0'),
        DeclareLaunchArgument('x2_max', default_value='-6.0'),
        DeclareLaunchArgument('y2_max', default_value='1.0'),
        # 区域3
        DeclareLaunchArgument('x3_min', default_value='-3.0'),
        DeclareLaunchArgument('y3_min', default_value='0.0'),
        DeclareLaunchArgument('x3_max', default_value='3.0'),
        DeclareLaunchArgument('y3_max', default_value='2.0'),

        # === 新增：区域4（直角弯） ===
        DeclareLaunchArgument('x4_min', default_value='-12.5'),
        DeclareLaunchArgument('y4_min', default_value='3.6'),
        DeclareLaunchArgument('x4_max', default_value='-9.5'),
        DeclareLaunchArgument('y4_max', default_value='5.4'),
        # TF 帧名（字符串，原样传）
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        # 包名 / 可执行名 / 节点名
        DeclareLaunchArgument('pkg',       default_value='racecar'),
        DeclareLaunchArgument('exec',      default_value='dingwei'),
        DeclareLaunchArgument('node_name', default_value='dingwei'),
        # 如需 namespace，可加：
        # DeclareLaunchArgument('ns', default_value='')
    ]

    node = Node(
        package=LaunchConfiguration('pkg'),
        executable=LaunchConfiguration('exec'),
        name=LaunchConfiguration('node_name'),
        # namespace=LaunchConfiguration('ns'),
        output='screen',
        parameters=[{
            # 数值参数：用 f('param') 转 float
            'x1_min': f('x1_min'), 'y1_min': f('y1_min'),
            'x1_max': f('x1_max'), 'y1_max': f('y1_max'),
            'x2_min': f('x2_min'), 'y2_min': f('y2_min'),
            'x2_max': f('x2_max'), 'y2_max': f('y2_max'),
            'x3_min': f('x3_min'), 'y3_min': f('y3_min'),
            'x3_max': f('x3_max'), 'y3_max': f('y3_max'),
            'x4_min': f('x4_min'), 'y4_min': f('y4_min'),
            'x4_max': f('x4_max'), 'y4_max': f('y4_max'),
            
            # 字符串参数：直接传
            'map_frame': LaunchConfiguration('map_frame'),
            'base_frame': LaunchConfiguration('base_frame'),
        }],
        # 如需 remap：
        # remappings=[('zone_topic','/zone_topic')],
    )

    return LaunchDescription(args + [node])
