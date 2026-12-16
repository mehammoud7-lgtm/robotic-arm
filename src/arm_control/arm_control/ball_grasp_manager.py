#!/usr/bin/env python3
"""Simulation helper: when the gripper closes (gripper_joint > threshold) near a ball, rigidly attach the
ball to the gripper (Gazebo DetachableJoint); when it opens, release it. Ball positions come from Gazebo
via /world/pick_place/pose/info, the gripper tip from TF (base_link -> tool_tip)."""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


class BallGraspManager(Node):
    def __init__(self):
        super().__init__('ball_grasp_manager')
        self.declare_parameter('balls', ['ball_1', 'ball_2', 'ball_3'])
        self.declare_parameter('attach_distance', 0.055)
        self.declare_parameter('close_threshold', 0.60)
        self.declare_parameter('gripper_joint', 'gripper_joint')
        self.balls = list(self.get_parameter('balls').value)
        self.dist = float(self.get_parameter('attach_distance').value)
        self.thr = float(self.get_parameter('close_threshold').value)
        self.gj = self.get_parameter('gripper_joint').value
        self.pos, self.grip, self.held = {}, 0.0, None
        self.js_seen = False
        self.detach_ticks = 0
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)
        self.att = {b: self.create_publisher(Empty, f'/{b}/attach', 10) for b in self.balls}
        self.det = {b: self.create_publisher(Empty, f'/{b}/detach', 10) for b in self.balls}
        self.create_subscription(TFMessage, '/world/pick_place/pose/info', self.on_poses, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'ball grasp manager ready, balls: {self.balls}')

    def on_poses(self, msg):
        for t in msg.transforms:
            name = t.child_frame_id.split('::')[-1]
            if name in self.balls:
                v = t.transform.translation
                self.pos[name] = (v.x, v.y, v.z)

    def on_js(self, msg):
        if self.gj in msg.name:
            self.grip = msg.position[msg.name.index(self.gj)]
            self.js_seen = True

    def tick(self):
        closed = self.js_seen and (self.grip > self.thr)
        if not closed and self.held is None:
            # Guard against Gazebo DetachableJoint attaching balls on spawn/reset
            # on gz-sim versions where <initial_attach>false</initial_attach> is ignored.
            if self.js_seen and (self.detach_ticks < 100 or self.detach_ticks % 10 == 0):
                for b in self.balls:
                    self.det[b].publish(Empty())
                if self.detach_ticks == 0:
                    self.get_logger().info('ensuring all balls start detached')
            if self.js_seen:
                self.detach_ticks += 1
        if closed and self.held is None:
            try:
                t = self.tf_buf.lookup_transform('base_link', 'tool_tip', Time()).transform.translation
            except Exception:  # noqa  (TF not ready yet)
                return
            tip = (t.x, t.y, t.z)
            cand = [(math.dist(tip, p), b) for b, p in self.pos.items()]
            if not cand:
                self.get_logger().warn('gripper closed but NO ball poses received from Gazebo '
                                       '(check /world/pick_place/pose/info and the ros_gz_bridge)',
                                       throttle_duration_sec=2.0)
                return
            d, b = min(cand)
            if d < self.dist:
                self.att[b].publish(Empty())
                self.held = b
                self.get_logger().info(f'gripped {b} (distance {d * 1000:.0f} mm)')
            else:
                self.get_logger().warn(f'gripper closed but nearest ball {b} is {d * 1000:.0f} mm away '
                                       f'(limit {self.dist * 1000:.0f}); tip={tip}, ball={self.pos[b]}',
                                       throttle_duration_sec=2.0)
        elif not closed and self.held is not None:
            self.det[self.held].publish(Empty())
            self.get_logger().info(f'released {self.held}')
            self.held = None


def main():
    rclpy.init()
    node = BallGraspManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
