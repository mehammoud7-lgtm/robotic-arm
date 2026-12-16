"""Gazebo (gz sim) + ros2_control + robot_state_publisher + RViz2.
/joint_states comes from joint_state_broadcaster, so RViz2 follows Gazebo."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('arm_description')
    gz_share = get_package_share_directory('arm_gazebo')
    xacro = os.path.join(gz_share, 'urdf', 'arm_sim.urdf.xacro')
    lab = LaunchConfiguration('lab')
    balls_arg = LaunchConfiguration('balls')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro, ' lab:=', lab, ' balls:=', balls_arg]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items())

    balls = ['ball_1', 'ball_2', 'ball_3']
    ball_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', condition=IfCondition(LaunchConfiguration('balls')),
        arguments=['/world/pick_place/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'] +
                  [f'/{b}/{k}@std_msgs/msg/Empty]gz.msgs.Empty' for b in balls for k in ('attach', 'detach')])
    grasp = Node(package='arm_control', executable='ball_grasp_manager', output='screen',
                 condition=IfCondition(LaunchConfiguration('balls')), parameters=[{'use_sim_time': True}])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'arm', '-z', '0.0'])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-manager', '/controller_manager'])
    rviz = Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(desc_share, 'rviz', 'arm.rviz')],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('lab', default_value='2'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('balls', default_value='true'),
        DeclareLaunchArgument('world', default_value=os.path.join(
            get_package_share_directory('arm_gazebo'), 'worlds', 'pick_place.sdf')),
        gz, rsp, clock, ball_bridge, grasp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
        rviz,
    ])
