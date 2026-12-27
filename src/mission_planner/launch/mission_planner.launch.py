"""mission_planner: missions in, Nav2 navigate_to_pose goals out."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('goal_frame', default_value='map'),
        DeclareLaunchArgument('robot_frame', default_value='base_link'),
        Node(
            package='mission_planner',
            executable='mission_planner',
            name='mission_planner',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'goal_frame': LaunchConfiguration('goal_frame'),
                'robot_frame': LaunchConfiguration('robot_frame'),
            }],
        ),
    ])
