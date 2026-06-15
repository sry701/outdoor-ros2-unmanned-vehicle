#!/usr/bin/env python3
import subprocess
import sys

# 要关闭的可执行名（ROS2 下 cartographer_ros 提供的可执行）
TARGETS = [
    'cartographer_node',
    'cartographer_occupancy_grid_node'
]

def pkill(target: str) -> int:
    """
    优先尝试优雅退出（SIGTERM），若还在则再 SIGKILL。
    返回总共杀掉的进程数量（粗略统计）。
    """
    killed = 0

    # 先发 SIGTERM（给程序机会清理）
    # -f: 根据完整命令行匹配；-x: 只匹配准确的进程名（两者二选一）
    # 这里用 -f 更稳，因为很多时候命令行里会带上可执行名
    subprocess.run(['pkill', '-f', '-TERM', target], check=False)

    # 检查是否还有残留
    try:
        out = subprocess.check_output(f"pgrep -f {target}", shell=True, text=True).strip()
        if out:
            # 还在，强杀
            subprocess.run(['pkill', '-f', '-KILL', target], check=False)
            killed = len(out.splitlines())
    except subprocess.CalledProcessError:
        # pgrep 未找到，说明都结束了
        pass

    return killed

def main():
    total = 0

    # ========== 如需优雅退出并保存 pbstream，再杀进程，可在此处调用服务 ==========
    # 例如（仅示意，未开启）：
    # 1) ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
    # 2) ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/tmp/map.pbstream', include_unfinished_submaps: true}"
    # 注意：要确保消息类型、服务名与你的实际运行一致，且需要 rclpy 或 subprocess 调 ros2 service call。
    # ======================================================================

    for name in TARGETS:
        n = pkill(name)
        total += n
        print(f"[kill.py] tried to stop '{name}', killed ~{n} process(es).")

    if total == 0:
        print("[kill.py] No cartographer processes were found.")
        sys.exit(0)
    else:
        print(f"[kill.py] Finished. Total killed: {total}")
        sys.exit(0)

if __name__ == '__main__':
    main()
