"""Publish the model with movable joints. Open RViz separately to look at it."""
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution(
        [FindPackageShare('wonder_dash_description'), 'urdf', 'wonder_dash.urdf.xacro'])
    urdf = Command([FindExecutable(name='xacro'), ' ', model])
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher'),
    ])
