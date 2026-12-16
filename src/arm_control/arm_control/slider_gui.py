#!/usr/bin/env python3
"""Tk slider GUI -> /arm_controller/joint_trajectory (works with sim, RViz and real servos)."""
import math
import threading
import tkinter as tk

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']


class GuiNode(Node):
    def __init__(self):
        super().__init__('slider_gui')
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def send(self, values, t=0.4):
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in values]
        pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points = [pt]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = GuiNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    root = tk.Tk()
    root.title('Arm sliders')
    scales, auto = [], tk.BooleanVar(value=True)

    def values():
        v = [math.radians(s.get()) for s in scales[:4]]
        return v + [scales[4].get()]

    def on_change(_=None):
        if auto.get():
            node.send(values())

    for name in JOINTS:
        grip = name == 'gripper_joint'
        tk.Label(root, text=name + (' (0 open .. 1 closed)' if grip else ' (deg)')).pack(anchor='w', padx=8)
        s = tk.Scale(root, from_=0 if grip else -180, to=1 if grip else 180,
                     resolution=0.01 if grip else 1, orient='horizontal', length=380, command=on_change)
        s.pack(padx=8)
        scales.append(s)

    def home():
        for s in scales:
            s.set(0)
        node.send([0] * 5, 1.0)

    tk.Checkbutton(root, text='Send on change', variable=auto).pack()
    tk.Button(root, text='Send', command=lambda: node.send(values())).pack(side='left', padx=8, pady=8)
    tk.Button(root, text='Home', command=home).pack(side='left', pady=8)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
