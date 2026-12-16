#!/usr/bin/env python3
"""Pick-and-place action server with analytical FK / IK for a 4-DOF arm + gripper.

Geometry (metres, from the lab figure):
  base 7.1 + L1 10  -> shoulder axis height H = 0.171
  L2 = 0.128, L3 = 0.07, gripper = 0.11
Joints: q1 base yaw (Z), q2 shoulder pitch, q3 elbow pitch, q4 wrist pitch.
Pitch angles are measured from the horizontal, positive = up. All zeros => arm
fully stretched forward: (x, y, z) = (0.308, 0, 0.171).
Adjust the *_sign / *_offset parameters if your servo zero/direction differs.
"""
import math
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_pick_place.action import PickAndPlace

# (H = base + L1, L2, L3, gripper) per lab; select with parameter `lab`
DIMS = {2: (0.08 + 0.12, 0.15, 0.09, 0.06), 3: (0.071 + 0.10, 0.128, 0.07, 0.11)}


# ----------------------------------------------------------------- kinematics
def fk(q1, q2, q3, q4, dims=DIMS[2]):
    """Joint angles (rad) -> tool-tip (x, y, z) in the base frame (m).

    Equivalent to T = Rz(q1) * Tz(H) * Ry-planar chain; written in closed form.
    """
    H, L2, L3, LG = dims
    a2, a3, a4 = q2, q2 + q3, q2 + q3 + q4
    r = L2 * math.cos(a2) + L3 * math.cos(a3) + LG * math.cos(a4)
    z = H + L2 * math.sin(a2) + L3 * math.sin(a3) + LG * math.sin(a4)
    return r * math.cos(q1), r * math.sin(q1), z


def ik(x, y, z, phi=-math.pi / 2, elbow=+1, dims=DIMS[2]):
    """Tool-tip (x, y, z) + desired gripper pitch phi -> (q1..q4), or None.

    phi = -pi/2 means gripper pointing straight down. elbow = +/-1 picks the
    elbow configuration. Returns None if the target is unreachable.
    """
    H, L2, L3, LG = dims
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    rw = r - LG * math.cos(phi)            # wrist point (strip off gripper)
    zw = z - H - LG * math.sin(phi)
    d2 = rw * rw + zw * zw
    c3 = (d2 - L2 ** 2 - L3 ** 2) / (2 * L2 * L3)
    if abs(c3) > 1.0:                      # r > L2+L3 or too close
        return None
    q3 = elbow * math.acos(c3)
    q2 = math.atan2(zw, rw) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q4 = phi - q2 - q3
    return q1, q2, q3, q4


# ----------------------------------------------------------------- node
class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        d = self.declare_parameter
        d('lab', 2)
        d('joint_names', ['joint1', 'joint2', 'joint3', 'joint4'])
        d('gripper_joint', 'gripper_joint')
        d('gripper_open', 0.0)
        d('gripper_closed', 0.88)
        d('signs', [1.0, 1.0, 1.0, 1.0])
        d('offsets', [0.0, 0.0, 0.0, 0.0])
        d('approach_pitch_deg', -90.0)
        d('elbow', -1)   # -1 = elbow-up: small wrist angles, fits 180-degree servos
        d('tolerance_mm', 6.0)
        d('move_time_s', 3.0)
        d('timeout_s', 15.0)
        d('gripper_time_s', 1.5)
        d('approach_height', 0.06)
        d('grasp_settle_s', 0.35)

        g = self.get_parameter
        self.dims = DIMS[int(g('lab').value)]
        self.joints = list(g('joint_names').value)
        self.grip = g('gripper_joint').value
        self.signs = list(g('signs').value)
        self.offsets = list(g('offsets').value)

        self.cb = ReentrantCallbackGroup()
        self.js = {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 10,
                                 callback_group=self.cb)
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.server = ActionServer(
            self, PickAndPlace, '/pick_and_place',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb)
        self.get_logger().info('pick_and_place action server ready')

    # servo <-> model angle conversion
    def to_servo(self, q):
        return [s * v + o for s, v, o in zip(self.signs, q, self.offsets)]

    def to_model(self, p):
        return [s * (v - o) for s, v, o in zip(self.signs, p, self.offsets)]

    def on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.js[n] = p

    def current_xyz(self):
        if not all(j in self.js for j in self.joints):
            return None
        q = self.to_model([self.js[j] for j in self.joints])
        return fk(*q, dims=self.dims)

    def solve(self, pose):
        phi = math.radians(self.get_parameter('approach_pitch_deg').value)
        p = pose.position
        return ik(p.x, p.y, p.z, phi, self.get_parameter('elbow').value, self.dims)

    def on_goal(self, goal):
        for pose in (goal.pick_pose, goal.drop_pose):
            if self.solve(pose) is None:
                self.get_logger().error('Rejected: target unreachable (IK failed)')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ---------------- commands
    def send(self, joint_names, positions, t):
        msg = JointTrajectory()
        msg.joint_names = joint_names
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in positions]
        pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        msg.points = [pt]
        self.pub.publish(msg)

    def safe_hover(self, pose):
        """Return a reachable pose `approach_height` above `pose`, stepping down if needed."""
        h = float(self.get_parameter('approach_height').value)
        for scale in (1.0, 0.67, 0.33, 0.0):
            cand = Pose()
            cand.position.x = pose.position.x
            cand.position.y = pose.position.y
            cand.position.z = pose.position.z + h * scale
            cand.orientation = pose.orientation
            if self.solve(cand) is not None:
                return cand
        return pose

    def move_to(self, pose, gh, status, fb, gripper_pos, duration_s=None):
        """Publish IK solution, stream feedback until arrival. Returns True/False/None(cancel)."""
        q = self.solve(pose)
        if q is None:
            return False
        t = float(duration_s if duration_s is not None else self.get_parameter('move_time_s').value)
        tol = self.get_parameter('tolerance_mm').value
        self.send(self.joints + [self.grip], self.to_servo(q) + [gripper_pos], t)
        tgt = (pose.position.x, pose.position.y, pose.position.z)
        t0 = time.time()
        while rclpy.ok():
            if gh.is_cancel_requested:
                return None
            cur = self.current_xyz()
            if cur is not None:
                dist = math.dist(cur, tgt) * 1000.0
                fb.status, fb.distance = status, int(round(dist))
                gh.publish_feedback(fb)
                self.get_logger().info(f'phase {status}: tip {cur[0]:.3f},{cur[1]:.3f},{cur[2]:.3f} dist {dist:.0f} mm', throttle_duration_sec=1.0)
                if dist < tol:
                    return True
            if time.time() - t0 > self.get_parameter('timeout_s').value:
                cur = self.current_xyz()
                self.get_logger().error(
                    f'Timeout waiting for arm to arrive at {tgt} (phase {status}, cur={cur})')
                return False
            time.sleep(0.1)
        return False

    def actuate_gripper(self, pose, gh, status, fb, value):
        """Hold arm at `pose`, command gripper, wait for it to finish and settle."""
        q = self.to_servo(self.solve(pose))
        self.send(self.joints + [self.grip], q + [value], 0.5)
        fb.status, fb.distance = status, 0
        t0 = time.time()
        wait = self.get_parameter('gripper_time_s').value
        while time.time() - t0 < wait:
            if gh.is_cancel_requested:
                return False
            gh.publish_feedback(fb)
            if self.grip in self.js and abs(self.js[self.grip] - value) < 0.08:
                break                       # joint_states says gripper done
            time.sleep(0.1)
        # Allow ball_grasp_manager (20 Hz) and Gazebo DetachableJoint to attach/detach before moving
        settle_end = time.time() + float(self.get_parameter('grasp_settle_s').value)
        while time.time() < settle_end:
            if gh.is_cancel_requested:
                return False
            time.sleep(0.05)
        return True

    # ---------------- state machine
    def execute(self, gh):
        goal, fb, res = gh.request, PickAndPlace.Feedback(), PickAndPlace.Result()
        op = self.get_parameter('gripper_open').value
        cl = self.get_parameter('gripper_closed').value
        pre_pick = self.safe_hover(goal.pick_pose)
        pre_drop = self.safe_hover(goal.drop_pose)
        t_full = float(self.get_parameter('move_time_s').value)
        t_vert = min(t_full, max(1.0, t_full * 0.45))

        def finish(ok, cancelled=False):
            if cancelled:
                gh.canceled()
            elif ok:
                gh.succeed()
            else:
                gh.abort()
            res.success = ok
            return res

        steps = [
            lambda: self.move_to(pre_pick, gh, 0, fb, op, t_full),        # 0 approach above
            lambda: self.move_to(goal.pick_pose, gh, 0, fb, op, t_vert),  # 0 lower to ball
            lambda: self.actuate_gripper(goal.pick_pose, gh, 1, fb, cl),  # 1 grip
            lambda: self.move_to(pre_pick, gh, 2, fb, cl, t_vert),        # 2 lift
            lambda: self.move_to(pre_drop, gh, 2, fb, cl, t_full),        # 2 carry above drop
            lambda: self.move_to(goal.drop_pose, gh, 2, fb, cl, t_vert),  # 2 lower to drop
            lambda: self.actuate_gripper(goal.drop_pose, gh, 3, fb, op),  # 3 release
            lambda: self.move_to(pre_drop, gh, 3, fb, op, t_vert),        # 3 retreat clear
        ]
        for step in steps:
            r = step()
            if r is None or gh.is_cancel_requested:
                return finish(False, cancelled=True)
            if not r:
                return finish(False)
        return finish(True)


def main():
    rclpy.init()
    node = PickAndPlaceServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
