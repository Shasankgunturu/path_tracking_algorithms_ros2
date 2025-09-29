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
        default_value='0.5',
        description='Maximum linear velocity (m/s)'
    )

    max_angular_velocity_arg = DeclareLaunchArgument(
        'max_angular_velocity',
        default_value='0.8',
        description='Maximum angular velocity (rad/s)'
    )

    lookahead_distance_arg = DeclareLaunchArgument(
        'lookahead_distance',
        default_value='0.3',
        description='Lookahead distance for Pure Pursuit (m)'
    )

    output_dir_arg = DeclareLaunchArgument(
        'output_dir',
        default_value='./trajectory_data',
        description='Directory to save recorded trajectory data'
    )

    # Pure Pursuit controller node
    pure_pursuit_node = Node(
        package='simple_controllers',
        executable='pure_pursuit_node',
        name='pure_pursuit_controller',
        output='screen',
        parameters=[{
            'waypoints_file': LaunchConfiguration('waypoints_file'),
            'max_linear_velocity': LaunchConfiguration('max_linear_velocity'),
            'max_angular_velocity': LaunchConfiguration('max_angular_velocity'),
            'lookahead_distance': LaunchConfiguration('lookahead_distance'),
            'pure_pursuit_max_throttle': 0.5,
            'pure_pursuit_kd': 2.0,
            'pure_pursuit_L': 3.0,
            'steering_to_angular_gain': 0.5,
            'wheelbase': 0.5,
            'control_frequency': 50.0
        }]
    )

    # Path recorder node
    path_recorder_node = Node(
        package='simple_controllers',
        executable='path_recorder_node',
        name='path_recorder',
        output='screen',
        parameters=[{
            'output_directory': LaunchConfiguration('output_dir'),
            'recording_frequency': 10.0,
            'auto_save_interval': 5.0
        }]
    )

    return LaunchDescription([
        waypoints_file_arg,
        max_linear_velocity_arg,
        max_angular_velocity_arg,
        lookahead_distance_arg,
        output_dir_arg,
        pure_pursuit_node,
        path_recorder_node
    ])