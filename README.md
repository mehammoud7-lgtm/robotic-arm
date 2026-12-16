# 4-DOF Robotic Arm — URDF, Gazebo, RViz2, Servo hardware bridge, Pick-and-Place (Labs 2 + 3)

Workspace layout (`src/`):

| Package | Purpose |
|---|---|
| `arm_description` | xacro URDF (links with visual/collision/inertial), ros2_control + controller config, RViz config |
| `arm_gazebo` | `gz sim` + ros2_control + robot_state_publisher + RViz2 bringup |
| `arm_control` | `trajectory_publisher` (demo node) and `slider_gui` (Tk sliders) |
| `arm_hardware_bridge` | `serial_bridge` node + Arduino firmware |
| `arm_pick_place` | Lab 3: `PickAndPlace.action` + action server with FK/IK |

## Dependencies (Ubuntu 24.04 / WSL2, ROS 2 Jazzy)
```bash
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  python3-serial python3-tk python3-colcon-common-extensions
```
## Build
```bash
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build && source install/setup.bash
```
## Run (Lab 2)
```bash
# 1. URDF check only (RViz2 + joint sliders from joint_state_publisher_gui)
ros2 launch arm_description display.launch.py
# 2. Simulation: Gazebo + RViz2 (fixed frame base_link). /joint_states comes from Gazebo, so RViz follows it
ros2 launch arm_gazebo sim.launch.py
# 3. Command the arm: demo node OR GUI (both publish /arm_controller/joint_trajectory)
ros2 run arm_control trajectory_publisher
ros2 run arm_control slider_gui
# 4. Real servos (see Hardware); add -p dry_run:=true to test without a board
ros2 run arm_hardware_bridge serial_bridge --ros-args -p port:=/dev/ttyUSB0
```
One command on `/arm_controller/joint_trajectory` moves Gazebo, RViz2 and the servos together.
Manual test: `ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [joint1, joint2], points: [{positions: [1.0, 0.5], time_from_start: {sec: 2}}]}"`

## Arm model
Dimensions (`lab:=2`, default): base 8 cm, L1 12 cm, L2 15 cm, L3 9 cm, gripper 6 cm
(`lab:=3` uses the Lab 3 dimensions: 7.1 / 10 / 12.8 / 7 / 11 cm).
Chain: `base_link -joint1(yaw)-> link1 -joint2-> link2 -joint3-> link3 -joint4-> end_effector`,
plus `gripper_joint` (finger, 0 open..1 closed) and a fixed `tool_tip`.
Pitch joints rotate about −Y, so **positive angle = up**; all zeros = arm stretched forward.

## Hardware: transport and message format
- Transport: USB serial, 115200 baud, via `pyserial`.
- Message (one ASCII line per command): `S,<joint1>,<joint2>,<joint3>,<joint4>,<gripper>\n`, integer servo degrees 0–180.
- Conversion: `servo = center(90) + sign * degrees(q)`, clamped to 0..180 (parameters `signs`, `center_deg`).
  Gripper: `gripper_open_deg + q*(gripper_closed_deg-gripper_open_deg)`.
- Firmware: `arm_hardware_bridge/firmware/arm_servo_receiver/arm_servo_receiver.ino` (Arduino Uno/Nano, `Servo.h`, slew-limited, replies `OK`).

| Board pin | Connects to |
|---|---|
| D3 | Servo 1 signal (joint1, base rotation) |
| D5 | Servo 2 signal (joint2, shoulder) |
| D6 | Servo 3 signal (joint3, elbow) |
| D9 | Servo 4 signal (joint4, wrist) |
| D10 | Servo 5 signal (gripper) |
| GND | Servo GND **and** external 5 V supply GND (common ground) |

Power the servos from an external 5–6 V supply, never from the board's 5 V pin. Only 2 servos are required.
**WSL2:** USB is not visible by default. Install `usbipd-win` on Windows, then
`usbipd list`, `usbipd bind --busid <ID>`, `usbipd attach --wsl --busid <ID>`; the port appears as `/dev/ttyUSB0` or `/dev/ttyACM0`.
GUIs (RViz2, Gazebo, Tk) need WSLg (Windows 11 / recent Windows 10).

## Balls in the simulation
`sim.launch.py` loads `arm_gazebo/worlds/pick_place.sdf`: ground, three balls
(r = 2 cm): `ball_1` red (0.15, 0.0), `ball_2` blue (0.17, -0.08), `ball_3` yellow (0.10, -0.12),
and three matching separate drop markers: `drop_marker_1` (0.13, 0.09), `drop_marker_2` (0.07, 0.155), `drop_marker_3` (0.00, 0.15).
Grasping is a virtual grasp: `ball_grasp_manager` watches `gripper_joint` and the tool tip; when the gripper closes
(> 0.5) within 5 cm of a ball it attaches it to the gripper (Gazebo DetachableJoint), and it releases it when the gripper opens.
Use `balls:=false` to disable it. Restart the sim to reset the balls. Pick/drop with the slider GUI (set gripper to 1) or Lab 3 below.

## Lab 3: autonomous pick-and-place
```bash
ros2 launch arm_gazebo sim.launch.py lab:=3          # or lab:=2
ros2 launch arm_pick_place server.launch.py lab:=3
```
Pick and place **all 3 balls separately** (one by one onto their separate drop markers, lifting clear between moves):
```bash
ros2 run arm_pick_place pick_balls.py
```
Pick and place **a single ball** by name (`ball_1`, `ball_2`, or `ball_3`), optionally with a custom `--drop X Y Z`:
```bash
ros2 run arm_pick_place pick_balls.py ball_2
ros2 run arm_pick_place pick_balls.py ball_3 --drop 0.00 0.15 0.028
```
Or send a manual `/pick_and_place` action goal directly:
```bash
ros2 action send_goal /pick_and_place arm_pick_place/action/PickAndPlace \
 "{pick_pose: {position: {x: 0.15, y: 0.0, z: 0.026}, orientation: {w: 1.0}},
   drop_pose: {position: {x: 0.13, y: 0.09, z: 0.028}, orientation: {w: 1.0}}}" --feedback
```
Keep `lab` the same in the sim and the server. Phases: 0 move to pick, 1 grip, 2 carry, 3 release; result `success`.

### Kinematics (bonus write-up)
DH (modified): joint1 `a=0, α=0, d=H, θ=q1`; joint2 `a=0, α=+90°, d=0, θ=q2`; joint3 `a=L2`; joint4 `a=L3`; tool `a=Lg`; H = base + L1.
FK: with a2=q2, a3=q2+q3, a4=q2+q3+q4: `r = L2cos a2 + L3cos a3 + Lg cos a4`, `z = H + L2 sin a2 + L3 sin a3 + Lg sin a4`, `x=r cos q1`, `y=r sin q1`.
IK: `q1=atan2(y,x)`; with gripper pitch φ (default −90°, pointing down) the wrist point is `rw=r−Lg cosφ`, `zw=z−H−Lg sinφ`;
`cos q3=(rw²+zw²−L2²−L3²)/(2 L2 L3)` (|·|>1 ⇒ unreachable, goal rejected); `q2=atan2(zw,rw)−atan2(L3 sin q3, L2+L3 cos q3)`; `q4=φ−q2−q3`.
Verified: the URDF tip position equals FK, and IK(FK(q)) = q (for both labs).
Note: servos span only 180°, so IK solutions with |q| > 90° are clamped on real hardware; pick reachable targets / tune `signs`, `center_deg`.
