#!/usr/bin/env python3
"""Pick and place balls separately using the /pick_and_place action server.

Examples:
  # Pick and place all 3 balls one by one to their separate drop markers:
  ros2 run arm_pick_place pick_balls.py

  # Pick and place a single ball by name:
  ros2 run arm_pick_place pick_balls.py ball_2
  ros2 run arm_pick_place pick_balls.py --ros-args -p balls:="['ball_2']"

  # Pick a single ball and place it at a custom (x, y, z) position:
  ros2 run arm_pick_place pick_balls.py ball_1 --drop 0.12 0.10 0.03
"""
import argparse
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_pick_place.action import PickAndPlace

# Default world coordinates from arm_gazebo/worlds/pick_place.sdf
DEFAULT_BALL_POSES = {
    'ball_1': (0.15, 0.00, 0.02),
    'ball_2': (0.17, -0.08, 0.02),
    'ball_3': (0.10, -0.12, 0.02),
}

DEFAULT_DROP_POSES = {
    'ball_1': (0.13, 0.09, 0.028),
    'ball_2': (0.07, 0.155, 0.028),
    'ball_3': (0.00, 0.15, 0.028),
}

PHASE_NAMES = {
    0: 'moving to ball',
    1: 'gripping',
    2: 'moving to drop spot',
    3: 'dropping',
}


def make_pose(x, y, z):
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    p.position.z = float(z)
    p.orientation.w = 1.0
    return p


class BallPickPlaceClient(Node):
    def __init__(self):
        super().__init__('ball_pick_place_client')
        self.declare_parameter('balls', ['ball_1', 'ball_2', 'ball_3'])
        self.declare_parameter('use_live_poses', True)
        self.declare_parameter('pose_wait_s', 3.5)
        self.declare_parameter('tip_z_offset', 0.006)
        self.declare_parameter('min_pick_z', 0.025)
        self.declare_parameter('return_home', True)
        for idx, b in enumerate(('ball_1', 'ball_2', 'ball_3'), start=1):
            self.declare_parameter(f'drop_{idx}', list(DEFAULT_DROP_POSES[b]))

        self.live_poses = {}
        self.create_subscription(TFMessage, '/world/pick_place/pose/info', self._on_poses, 10)
        self.client = ActionClient(self, PickAndPlace, '/pick_and_place')
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self._last_status = None

    def _on_poses(self, msg):
        for t in msg.transforms:
            name = t.child_frame_id.split('::')[-1]
            if name in DEFAULT_BALL_POSES:
                v = t.transform.translation
                self.live_poses[name] = (v.x, v.y, v.z)

    def wait_for_ball_poses(self, target_balls):
        if not self.get_parameter('use_live_poses').value:
            return
        deadline = time.time() + float(self.get_parameter('pose_wait_s').value)
        while rclpy.ok() and time.time() < deadline:
            if all(b in self.live_poses for b in target_balls):
                return
            rclpy.spin_once(self, timeout_sec=0.1)

    def get_pick_pose(self, ball_name):
        z_off = float(self.get_parameter('tip_z_offset').value)
        min_z = float(self.get_parameter('min_pick_z').value)
        if ball_name in self.live_poses:
            x, y, z = self.live_poses[ball_name]
            source = 'live Gazebo pose'
        else:
            x, y, z = DEFAULT_BALL_POSES[ball_name]
            source = 'default SDF pose'
        pick_z = max(min_z, z + z_off)
        self.get_logger().info(
            f'{ball_name}: using {source} ({x:.3f}, {y:.3f}, {z:.3f}) -> pick z={pick_z:.3f}')
        return make_pose(x, y, pick_z)

    def get_drop_pose(self, ball_name, cli_drop=None):
        if cli_drop is not None:
            return make_pose(*cli_drop)
        idx = {'ball_1': 1, 'ball_2': 2, 'ball_3': 3}.get(ball_name)
        if idx is not None:
            coords = list(self.get_parameter(f'drop_{idx}').value)
            if len(coords) == 3:
                return make_pose(*coords)
        return make_pose(*DEFAULT_DROP_POSES[ball_name])

    def _on_feedback(self, ball_name, msg):
        fb = msg.feedback
        if fb.status != self._last_status:
            self._last_status = fb.status
            label = PHASE_NAMES.get(fb.status, f'phase {fb.status}')
            self.get_logger().info(f'[{ball_name}] {label} (dist {fb.distance} mm)')

    def pick_and_place_ball(self, ball_name, cli_drop=None):
        goal = PickAndPlace.Goal()
        goal.pick_pose = self.get_pick_pose(ball_name)
        goal.drop_pose = self.get_drop_pose(ball_name, cli_drop=cli_drop)
        dp = goal.drop_pose.position
        self.get_logger().info(
            f'[{ball_name}] sending goal -> drop ({dp.x:.3f}, {dp.y:.3f}, {dp.z:.3f})')

        self._last_status = None
        send_fut = self.client.send_goal_async(
            goal, feedback_callback=lambda m: self._on_feedback(ball_name, m))
        rclpy.spin_until_future_complete(self, send_fut)
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().error(f'[{ball_name}] goal rejected by /pick_and_place server')
            return False

        res_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        wrapped = res_fut.result()
        ok = (wrapped is not None
              and wrapped.status == GoalStatus.STATUS_SUCCEEDED
              and wrapped.result.success)
        if ok:
            self.get_logger().info(f'[{ball_name}] completed successfully')
        else:
            self.get_logger().error(f'[{ball_name}] failed (status={getattr(wrapped, "status", None)})')
        return ok

    def go_home(self):
        if not self.get_parameter('return_home').value:
            return
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [0.0, 0.0, 0.0, 0.0, 0.0]
        pt.time_from_start = Duration(sec=2, nanosec=0)
        msg.points = [pt]
        self.traj_pub.publish(msg)
        self.get_logger().info('Returning arm to home pose')
        time.sleep(0.3)


def main():
    raw_args = remove_ros_args(args=sys.argv)[1:]
    parser = argparse.ArgumentParser(description='Pick and place balls separately.')
    parser.add_argument('balls', nargs='*', help='Ball name(s): ball_1 ball_2 ball_3')
    parser.add_argument('--drop', nargs=3, type=float, metavar=('X', 'Y', 'Z'),
                        help='Custom drop pose (x y z) when picking a single ball')
    parsed = parser.parse_args(raw_args)

    rclpy.init(args=sys.argv)
    node = BallPickPlaceClient()
    exit_code = 0
    try:
        target_balls = parsed.balls if parsed.balls else list(node.get_parameter('balls').value)
        unknown = [b for b in target_balls if b not in DEFAULT_BALL_POSES]
        if unknown:
            node.get_logger().error(
                f'Unknown ball(s): {unknown}. Valid names: {list(DEFAULT_BALL_POSES)}')
            return 1
        if parsed.drop is not None and len(target_balls) != 1:
            node.get_logger().error('--drop can only be used when picking a single ball')
            return 1

        if not node.client.wait_for_server(timeout_sec=10.0):
            node.get_logger().error(
                'Action server /pick_and_place not available. '
                'Start it with: ros2 launch arm_pick_place server.launch.py lab:=3')
            return 1

        node.wait_for_ball_poses(target_balls)
        for ball in target_balls:
            if not node.pick_and_place_ball(ball, cli_drop=parsed.drop):
                exit_code = 1
                break
        if exit_code == 0:
            node.go_home()
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
