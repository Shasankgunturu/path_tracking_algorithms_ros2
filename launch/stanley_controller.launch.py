#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Declare launch arguments
    waypoints_file_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value='/home/shasankgunturu/10x/waypoints.txt',
        description='Path to waypoints file'
    )

    max_linear_velocity_arg = DeclareLaunchArgument(
        'max_linear_velocity',
        default_value='1.0',
        description='Maximum linear velocity (m/s)'
    )

    max_angular_velocity_arg = DeclareLaunchArgument(
        'max_angular_velocity',
        default_value='1.0',
        description='Maximum angular velocity (rad/s)'
    )

    steering_gain_arg = DeclareLaunchArgument(
        'steering_to_angular_gain',
        default_value='0.5',
        description='Gain for converting steering to angular velocity'
    )

    # Stanley controller node
    stanley_node = Node(
        package='simple_controllers',
        executable='stanley_node',
        name='stanley_controller',
        output='screen',
        parameters=[{
            'waypoints_file': LaunchConfiguration('waypoints_file'),
            'max_linear_velocity': LaunchConfiguration('max_linear_velocity'),
            'max_angular_velocity': LaunchConfiguration('max_angular_velocity'),
            'steering_to_angular_gain': LaunchConfiguration('steering_to_angular_gain'),
            'stanley_K': 0.0925,
            'stanley_max_throttle': 3.0,
            'stanley_kd': 2.0,
            'wheelbase': 0.5,
            'control_frequency': 10.0
        }]
    )

    return LaunchDescription([
        waypoints_file_arg,
        max_linear_velocity_arg,
        max_angular_velocity_arg,
        steering_gain_arg,
        stanley_node
    ])