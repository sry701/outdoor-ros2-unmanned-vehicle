#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
goal_loop1.py — CSV waypoint loop (ROS 2, Humble+)

What it does
------------
• Load ORIGINAL waypoints from a CSV (map frame, columns: x,y[,qz,qw])
• Ask Nav2 "ComputePathThroughPoses" once to generate a global Path (optional)
• Re-publish the Path periodically with fresh timestamps (for pure pursuit etc.)
• Progress printout uses ONLY the ORIGINAL CSV waypoints:
    - "→ target original waypoint k / N, distance d m"
    - "✅ reached original waypoint k / N"
• When near the final waypoint, optionally publish /arrfinal = 1.0 (once)

Key difference vs older script
------------------------------
Previously, the progress was computed against the dense global path
(contains hundreds of interpolated points). Now it's computed against
your ORIGINAL CSV waypoints only — precisely what you asked for.

Author: ChatGPT (GPT-5 Thinking)
"""

import csv
import math
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float64

from nav2_msgs.action import ComputePathThroughPoses

from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


# -------------------------- helpers --------------------------

def yaw_to_qzw(yaw: float):
    """
    Convert yaw (rad) to quaternion (z, w). x=y=0 for 2D ground robot.
    """
    half = yaw * 0.5
    import math as _m
    return _m.sin(half), _m.cos(half)


def make_pose_stamped(x: float, y: float, frame_id: str, qz: Optional[float] = None, qw: Optional[float] = None) -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = frame_id
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.position.z = 0.0
    if qz is None or qw is None:
        # default: yaw=0
        ps.pose.orientation.z = 0.0
        ps.pose.orientation.w = 1.0
    else:
        ps.pose.orientation.z = float(qz)
        ps.pose.orientation.w = float(qw)
    return ps


# -------------------------- main node --------------------------

class GoalLoopROS2(Node):
    def __init__(self):
        super().__init__('goal_loop_ros2')

        # ---------- parameters ----------
        self.declare_parameter('csv_path', 'waypoints.csv')  # CSV path; columns: x,y[,qz,qw]
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('path_topic', '/plan')        # Topic for Path republishing
        self.declare_parameter('repub_hz', 5.0)              # Re-publish frequency [Hz]

        # Initial pose (optional)
        self.declare_parameter('use_initialpose', True)
        self.declare_parameter('init_x', 0.0)
        self.declare_parameter('init_y', 0.0)
        self.declare_parameter('init_yaw', 0.0)              # radians; used if qz/qw not supplied

        # "Arrived" logic
        self.declare_parameter('arrfinal_on_finish', True)   # publish /arrfinal when final waypoint reached
        self.declare_parameter('finish_dist_thresh', 0.60)   # meters to consider "finish reached"
        self.declare_parameter('waypoint_reach_thresh', 0.70)# meters to consider each ORIGINAL waypoint reached

        # Misc (optional)
        self.declare_parameter('publish_start_nav_on_ready', False)  # publish /StartNav = 1.0 once we have a path

        # ---------- read parameters ----------
        self.csv_path: str = self.get_parameter('csv_path').get_parameter_value().string_value
        self.map_frame: str = self.get_parameter('map_frame').get_parameter_value().string_value
        self.base_frame: str = self.get_parameter('base_frame').get_parameter_value().string_value
        self.path_topic: str = self.get_parameter('path_topic').get_parameter_value().string_value
        self.repub_hz: float = float(self.get_parameter('repub_hz').value)

        self.use_initialpose: bool = bool(self.get_parameter('use_initialpose').value)
        self.init_x: float = float(self.get_parameter('init_x').value)
        self.init_y: float = float(self.get_parameter('init_y').value)
        self.init_yaw: float = float(self.get_parameter('init_yaw').value)

        self.arrfinal_on_finish: bool = bool(self.get_parameter('arrfinal_on_finish').value)
        self.finish_dist_thresh: float = float(self.get_parameter('finish_dist_thresh').value)
        self.waypoint_reach_thresh: float = float(self.get_parameter('waypoint_reach_thresh').value)

        self.publish_start_nav_on_ready: bool = bool(self.get_parameter('publish_start_nav_on_ready').value)

        # ---------- pubs ----------
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.path_pub = self.create_publisher(Path, self.path_topic, qos)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        self.start_nav_pub = self.create_publisher(Float64, '/StartNav', 1)
        self.arrfinal_pub  = self.create_publisher(Float64, '/arrfinal', 1)

        # ---------- tf ----------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------- Nav2 action client ----------
        self.client = ActionClient(self, ComputePathThroughPoses, 'compute_path_through_poses')

        # ---------- load CSV waypoints ----------
        self.waypoints: List[PoseStamped] = self.load_csv_waypoints(self.csv_path, self.map_frame)
        if len(self.waypoints) == 0:
            self.get_logger().error(f'CSV has no valid waypoints: {self.csv_path}')
            raise SystemExit(1)
        self.get_logger().info(f'Loaded ORIGINAL waypoints: {len(self.waypoints)}')

        # ---------- initial pose (optional) ----------
        if self.use_initialpose:
            self.publish_initialpose(self.init_x, self.init_y, self.init_yaw)

        # ---------- planning / state ----------
        self.global_path: Optional[Path] = None
        self.sent_start = False
        self.sent_arrfinal = False

        # ORIGINAL waypoint progress
        self.wpt_idx: int = 0  # index of next target waypoint (0-based)

        # request path at startup
        self._request_global_path_once()

        # periodic re-pub + progress report
        period = 1.0 / max(0.1, self.repub_hz)
        self.timer = self.create_timer(period, self._tick)

        self.get_logger().info('goal_loop1 node started.')

    # ---------- CSV ----------
    def load_csv_waypoints(self, path: str, frame_id: str) -> List[PoseStamped]:
        """
        CSV format:
            x,y
            x,y,qz,qw
        Any header row will be ignored if non-numeric.
        """
        wpts: List[PoseStamped] = []
        try:
            with open(path, 'r', encoding='utf-8') as f:
                reader = csv.reader(f)
                for row in reader:
                    if not row:
                        continue
                    try:
                        x = float(row[0].strip())
                        y = float(row[1].strip())
                    except Exception:
                        # possibly header
                        continue
                    qz = qw = None
                    if len(row) >= 4:
                        try:
                            qz = float(row[2].strip())
                            qw = float(row[3].strip())
                        except Exception:
                            qz = qw = None
                    wpts.append(make_pose_stamped(x, y, frame_id, qz, qw))
        except FileNotFoundError:
            self.get_logger().error(f'CSV not found: {path}')
        except Exception as e:
            self.get_logger().error(f'CSV read error: {e}')
        return wpts

    # ---------- initial pose ----------
    def publish_initialpose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)

        qz, qw = yaw_to_qzw(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        # Some reasonable small covariance on x,y,yaw for AMCL
        msg.pose.covariance = [
            0.25, 0.0,  0.0,  0.0, 0.0, 0.0,
            0.0,  0.25, 0.0,  0.0, 0.0, 0.0,
            0.0,  0.0,  0.01, 0.0, 0.0, 0.0,
            0.0,  0.0,  0.0,  0.01,0.0, 0.0,
            0.0,  0.0,  0.0,  0.0, 0.01,0.0,
            0.0,  0.0,  0.0,  0.0, 0.0, 0.05
        ]
        self.initialpose_pub.publish(msg)
        self.get_logger().info('Published initial pose.')

    # ---------- plan once ----------
    def _request_global_path_once(self):
        # try to get current pose for 'start'
        start_pose = None
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            start_pose = PoseStamped()
            start_pose.header.frame_id = self.map_frame
            start_pose.pose.position.x = tf.transform.translation.x
            start_pose.pose.position.y = tf.transform.translation.y
            start_pose.pose.orientation = tf.transform.rotation
        except Exception:
            # fallback: use first waypoint as start
            start_pose = self.waypoints[0]

        if not self.client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('compute_path_through_poses action not available; '
                                   'will fall back to publishing the CSV waypoints as a Path.')
            # fallback path: just connect the original waypoints
            self.global_path = self._assemble_path_from_waypoints(self.waypoints)
            return

        goal_msg = ComputePathThroughPoses.Goal()
        goal_msg.goals = self.waypoints
        goal_msg.start = start_pose  # available in Humble+

        send_future = self.client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 refused the goal; using CSV waypoints as Path.')
            self.global_path = self._assemble_path_from_waypoints(self.waypoints)
            return
        self.get_logger().info('Nav2 accepted goal, computing path...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            result = future.result().result
            path: Path = result.path
            if path is not None and len(path.poses) > 0:
                self.global_path = path
                self.get_logger().info(f'Got Nav2 path with {len(path.poses)} poses.')
            else:
                self.get_logger().warn('Nav2 returned empty path; using CSV waypoints as Path.')
                self.global_path = self._assemble_path_from_waypoints(self.waypoints)
        except Exception as e:
            self.get_logger().warn(f'Path result error: {e}; using CSV waypoints as Path.')
            self.global_path = self._assemble_path_from_waypoints(self.waypoints)

    def _assemble_path_from_waypoints(self, wpts: List[PoseStamped]) -> Path:
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(wpts)
        return path

    # ---------- timer tick ----------
    def _tick(self):
        # Path republish with fresh timestamps
        if self.global_path is not None:
            self._repub_path(self.global_path)

            # /StartNav once (optional)
            if self.publish_start_nav_on_ready and not self.sent_start:
                self.start_nav_pub.publish(Float64(data=1.0))
                self.sent_start = True
                self.get_logger().info('Published /StartNav = 1.0')

        # waypoint-based progress report
        self.report_progress()

    def _repub_path(self, path: Path):
        now = self.get_clock().now().to_msg()
        path.header.stamp = now
        for ps in path.poses:
            ps.header.stamp = now
            ps.header.frame_id = self.map_frame
        self.path_pub.publish(path)

    # ---------- progress using ORIGINAL waypoints ----------
    def report_progress(self):
        """Print progress relative to ORIGINAL CSV waypoints only."""
        if len(self.waypoints) == 0:
            return

        # robot current position in map
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            rx = tf.transform.translation.x
            ry = tf.transform.translation.y
        except (LookupException, ConnectivityException, ExtrapolationException):
            return

        total = len(self.waypoints)

        # Consume all waypoints within reach threshold (handles fast passes)
        advanced = False
        while self.wpt_idx < total:
            wpt = self.waypoints[self.wpt_idx].pose.position
            dx = rx - wpt.x
            dy = ry - wpt.y
            dist = math.hypot(dx, dy)

            if dist > self.waypoint_reach_thresh:
                # Not yet reached — print where we're heading
                self.get_logger().info(
                    f'→ 目标原始路点 {self.wpt_idx + 1}/{total}，距离 {dist:.2f} m'
                )
                break

            # Reached current waypoint
            self.get_logger().info(
                f'✅ 已到达原始路点 {self.wpt_idx + 1}/{total} '
                f'(x={wpt.x:.2f}, y={wpt.y:.2f})'
            )
            self.wpt_idx += 1
            advanced = True

        # Final reached: publish /arrfinal once when near last point
        if self.arrfinal_on_finish and not self.sent_arrfinal and self.wpt_idx >= total:
            last = self.waypoints[-1].pose.position
            d_last = math.hypot(rx - last.x, ry - last.y)
            if d_last <= self.finish_dist_thresh:
                self.arrfinal_pub.publish(Float64(data=1.0))
                self.sent_arrfinal = True
                self.get_logger().info('已到达最后一个“原始路点”，发布 /arrfinal = 1.0')

        # Optional: if we just advanced several waypoints at once, also print the next target
        if advanced and self.wpt_idx < total:
            wpt = self.waypoints[self.wpt_idx].pose.position
            dnext = math.hypot(rx - wpt.x, ry - wpt.y)
            self.get_logger().info(
                f'→ 下一个原始路点 {self.wpt_idx + 1}/{total}，当前距离 {dnext:.2f} m'
            )


# -------------------------- entrypoint --------------------------

def main():
    rclpy.init()
    node = GoalLoopROS2()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
