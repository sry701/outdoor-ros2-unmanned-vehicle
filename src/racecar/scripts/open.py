#!/usr/bin/env python3
import os
import threading
import time
import subprocess

# === 按需修改为你的实际路径 ===
MAP_SAVE_SCRIPT = "/home/davinci-mini/racecar/src/racecar/map/save.sh"
KILL_SCRIPT     = "/racecar/src/racecar/scripts/kill.py"

# 新增：改为同时打开这两个脚本
GOAL_LOOP1_PY   = "/racecar/src/racecar/scripts/goal_loop1.py"
POSEINITIAL_PY  = "/racecar/src/racecar/scripts/poseinitial.py"

def run_cmd(cmd, tag):
    print(f"[{tag}] START: {cmd}")
    try:
        ret = subprocess.run(cmd, shell=isinstance(cmd, str), check=True)
        print(f"[{tag}] DONE, returncode={ret.returncode}")
    except subprocess.CalledProcessError as e:
        print(f"[{tag}] FAILED, returncode={e.returncode}")
    except Exception as e:
        print(f"[{tag}] EXCEPTION: {e!r}")

def worker_save_map():
    if not os.path.isfile(MAP_SAVE_SCRIPT):
        print(f"[save_map] 脚本不存在: {MAP_SAVE_SCRIPT}")
        return
    if not os.access(MAP_SAVE_SCRIPT, os.X_OK):
        os.chmod(MAP_SAVE_SCRIPT, 0o755)
    run_cmd(['bash', MAP_SAVE_SCRIPT], tag="save_map")
    print("成功保存地图")

def worker_kill_cart():
    time.sleep(2.5)
    if not os.path.isfile(KILL_SCRIPT):
        print(f"[kill_cart] kill.py 不存在: {KILL_SCRIPT}")
        return
    run_cmd(['python3', KILL_SCRIPT], tag="kill_cart")
    print("关闭Cartographer建图")

# 原先只开一个 goal_loop 的线程，这里改成两个并行线程：poseinitial + goal_loop1
def worker_start_poseinitial():
    # 先稍早一点开 initialpose（有助于 AMCL 就位）
    time.sleep(2.0)
    if not os.path.isfile(POSEINITIAL_PY):
        print(f"[poseinitial] 脚本不存在: {POSEINITIAL_PY}")
        return
    run_cmd(['python3', POSEINITIAL_PY], tag="poseinitial")
    print("poseinitial 已启动")

def worker_start_goal_loop1():
    # 再开路径发布（ComputePathThroughPoses -> /pure_pursuit_path）
    time.sleep(2.3)
    if not os.path.isfile(GOAL_LOOP1_PY):
        print(f"[goal_loop1] 脚本不存在: {GOAL_LOOP1_PY}")
        return
    run_cmd(['python3', GOAL_LOOP1_PY], tag="goal_loop1")
    print("goal_loop1 已启动")

if __name__ == '__main__':
    print("进程开始（ROS2 版）")
    t0 = threading.Thread(target=worker_save_map)
    t1 = threading.Thread(target=worker_kill_cart)
    t2 = threading.Thread(target=worker_start_poseinitial)
    t3 = threading.Thread(target=worker_start_goal_loop1)
    for t in (t0, t1, t2, t3):
        t.start()
    print("线程已启动")
    for t in (t0, t1, t2, t3):
        t.join()
    print("进程结束")
