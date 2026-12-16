#!/usr/bin/env python3
"""Subscribes to /arm_controller/joint_trajectory, converts radians -> servo degrees
(clamped 0..180) and sends one text line per command:  S,<j1>,<j2>,<j3>,<j4>,<grip>\\n
Joints missing from a message keep their last value. Without a serial port the node keeps
running in dry-run mode and just logs what it would send."""
import math

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        d = self.declare_parameter
        d('port', '/dev/ttyUSB0')
        d('baud', 115200)
        d('joint_names', ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint'])
        d('signs', [1.0, 1.0, 1.0, 1.0])             # flip a servo's direction with -1
        d('center_deg', [90.0, 90.0, 90.0, 90.0])    # servo angle for joint angle 0
        d('gripper_open_deg', 20.0)                  # servo angle at gripper_joint = 0
        d('gripper_closed_deg', 100.0)               # servo angle at gripper_joint = 1
        d('dry_run', False)
        g = self.get_parameter
        self.names = list(g('joint_names').value)
        self.signs = list(g('signs').value)
        self.center = list(g('center_deg').value)
        self.g_open = float(g('gripper_open_deg').value)
        self.g_closed = float(g('gripper_closed_deg').value)
        self.last = {n: 0.0 for n in self.names}

        self.ser = None
        if not g('dry_run').value and serial is not None:
            try:
                self.ser = serial.Serial(g('port').value, int(g('baud').value), timeout=0.1)
                self.get_logger().info(f"opened {g('port').value} @ {g('baud').value}")
            except Exception as e:  # noqa
                self.get_logger().warn(f'cannot open serial port ({e}); running in dry-run mode')
        else:
            self.get_logger().warn('dry-run mode: nothing is sent to hardware')
        self.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', self.cb, 10)

    @staticmethod
    def clamp(v):
        return int(max(0, min(180, round(v))))

    def cb(self, msg):
        if not msg.points:
            return
        for n, p in zip(msg.joint_names, msg.points[-1].positions):
            if n in self.last:
                self.last[n] = p
        degs = [self.clamp(self.center[i] + self.signs[i] * math.degrees(self.last[self.names[i]]))
                for i in range(4)]
        q = max(0.0, min(1.0, self.last[self.names[4]]))
        degs.append(self.clamp(self.g_open + q * (self.g_closed - self.g_open)))
        line = 'S,' + ','.join(str(v) for v in degs) + '\n'
        if self.ser:
            try:
                self.ser.write(line.encode())
            except Exception as e:  # noqa
                self.get_logger().error(f'serial write failed: {e}')
        else:
            self.get_logger().info(f'[dry-run] {line.strip()}')


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
