"""
nav2_mppi.launch.py
-------------------
Launches Nav2 with the MPPI controller, consuming the occupancy map from
/occupancy_grid (published by simple_elevation_mapping_cupy).

Localization: fake (static map->odom TF). No AMCL / laser scan required.
Goal input:   RViz2 Nav2 panel ("2D Nav Goal" button).
Output:       /cmd_vel (nav_msgs/Twist)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString


def generate_launch_description():
    pkg_share = get_package_share_directory('nav2_mppi_navigation')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # ── Launch arguments ─────────────────────────────────────────────────
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use /clock from simulation')
    declare_map_frame = DeclareLaunchArgument(
        'map_frame', default_value='map',
        description='Global map frame')
    declare_odom_frame = DeclareLaunchArgument(
        'odom_frame', default_value='odom',
        description='Odometry frame')
    declare_base_frame = DeclareLaunchArgument(
        'base_frame', default_value='base_link',
        description='Robot base frame')
    declare_occ_topic = DeclareLaunchArgument(
        'occupancy_grid_topic', default_value='/occupancy_grid',
        description='OccupancyGrid topic from elevation_mapping_cupy')
    declare_odom_topic = DeclareLaunchArgument(
        'odom_topic', default_value='/odom',
        description='nav_msgs/Odometry for speed feedback (/odom is the '
                    'vehicle contract; /odom_ground_truth in ground_truth sim)')
    declare_pointcloud_topic = DeclareLaunchArgument(
        'pointcloud_topic', default_value='/depth/points',
        description='PointCloud2 the collision monitor watches; it gates '
                    '/cmd_vel and stops the robot if this topic is silent')

    declare_use_composition = DeclareLaunchArgument(
        'use_composition', default_value='True',
        description='Run the Nav2 servers in one process (True) or in one '
                    'process each (False, needs more CPU)')

    params_file = os.path.join(pkg_share, 'config', 'nav2_mppi_params.yaml')
    configured_params = ReplaceString(
        source_file=params_file,
        replacements={
            '<map_frame>': LaunchConfiguration('map_frame'),
            '<odom_frame>': LaunchConfiguration('odom_frame'),
            '<base_frame>': LaunchConfiguration('base_frame'),
            '<occupancy_grid_topic>': LaunchConfiguration(
                'occupancy_grid_topic'),
            '<odom_topic>': LaunchConfiguration('odom_topic'),
            '<pointcloud_topic>': LaunchConfiguration('pointcloud_topic'),
        },
    )

    # The process the servers are loaded into; each keeps its own threads. The
    # costmaps are created inside the servers and read the process parameters.
    nav2_container = Node(
        condition=IfCondition(LaunchConfiguration('use_composition')),
        package='rclcpp_components',
        executable='component_container_isolated',
        name='nav2_container',
        parameters=[configured_params],
        # Nav2 1.3.14 crashes at every exit when this library is unloaded
        # first (ros-navigation/navigation2#6690, fixed after 1.3.14).
        additional_env={'LD_PRELOAD': 'libnav2_lifecycle_manager_core.so'},
        output='screen',
    )

    # ── Nav2 navigation stack (no map_server; costmap reads /occupancy_grid) ─
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': configured_params,
            'use_composition': LaunchConfiguration('use_composition'),
            'use_respawn': 'False',
            'use_collision_monitor': 'False',
        }.items(),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map_frame,
        declare_odom_frame,
        declare_base_frame,
        declare_occ_topic,
        declare_odom_topic,
        declare_pointcloud_topic,
        declare_use_composition,
        nav2_container,
        nav2_launch,
    ])
