#!/usr/bin/env python3
"""Publishes a looping demo of waypoints to /arm_controller/joint_trajectory."""
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

WAYPOINTS = [  # joint1, joint2, joint3, joint4 (rad)
    [0.0, 0.0, 0.0, 0.0],
    [0.8, 0.5, -0.5, 0.3],
    [-0.8, 0.8, -0.8, 0.0],
    [0.0, 1.0, -1.2, -0.5],
]


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.declare_parameter('joint_names', ['joint1', 'joint2', 'joint3', 'joint4'])
        self.declare_parameter('period', 3.0)
        self.names = list(self.get_parameter('joint_names').value)
        period = float(self.get_parameter('period').value)
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.i = 0
        self.create_timer(period, lambda: self.step(period))

    def step(self, period):
        msg = JointTrajectory()
        msg.joint_names = self.names
        pt = JointTrajectoryPoint()
        pt.positions = WAYPOINTS[self.i % len(WAYPOINTS)]
        pt.time_from_start = Duration(sec=int(period * 0.8), nanosec=int((period * 0.8 % 1) * 1e9))
        msg.points = [pt]
        self.pub.publish(msg)
        self.get_logger().info(f'sent waypoint {self.i % len(WAYPOINTS)}: {pt.positions}')
        self.i += 1


def main():
    rclpy.init()
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
