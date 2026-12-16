from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lab', default_value='2'),
        Node(package='arm_pick_place', executable='pick_and_place_server.py', output='screen',
             parameters=[{'lab': ParameterValue(LaunchConfiguration('lab'), value_type=int)}]),
    ])
