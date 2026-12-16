"""URDF-only check: RViz2 + joint_state_publisher_gui (no Gazebo)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('arm_description')
    xacro = os.path.join(share, 'urdf', 'arm.urdf.xacro')
    lab = LaunchConfiguration('lab')
    desc = ParameterValue(Command([FindExecutable(name='xacro'), ' ', xacro, ' lab:=', lab]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('lab', default_value='2'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': desc}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'arm.rviz')]),
    ])
