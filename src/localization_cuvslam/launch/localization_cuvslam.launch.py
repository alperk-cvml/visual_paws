"""cuVSLAM stereo odometry on /odom_slam, with the EKFs of the localization package.

``localization_mode`` means what it means in localization.launch.py:
ground_truth starts the tracker only, slam adds the local and the global EKF,
offline_video makes the tracker own map->base_link.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node

# Handed to the node as they are: name, default, description
NODE_ARGUMENTS = (
    ('left_image_topic', '/stereo/left/image_rect', 'Left rectified picture'),
    ('right_image_topic', '/stereo/right/image_rect', 'Right rectified picture, same stamp'),
    ('left_camera_info_topic', '/stereo/left/camera_info', 'Left camera_info'),
    ('right_camera_info_topic', '/stereo/right/camera_info', 'Right camera_info, P[3] = -fx * baseline'),
    ('max_speed', '1.0', 'm/s the camera never exceeds: limit for a jump, and for the way made while lost'),
    ('max_turn_rate', '3.0', 'rad/s, the same for turns'),
    ('map_frame', 'map', 'Map frame ID'),
    ('base_frame', 'base_link', 'Base link frame ID'),
    ('odom_frame', 'odom', 'Level frame that gives roll and pitch of the map at the first pose'),
    ('use_sim_time', 'true', 'Use simulation (Gazebo) clock'),
)


def generate_launch_description():
    mode = LaunchConfiguration('localization_mode')
    config = os.path.join(get_package_share_directory('localization_cuvslam'), 'config')
    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    nodes = [Node(
        package='localization_cuvslam', executable='cuvslam_node', name='cuvslam_node',
        output='screen',
        parameters=[{
            **{name: LaunchConfiguration(name) for name, _, _ in NODE_ARGUMENTS},
            'publish_tf': EqualsSubstitution(mode, 'offline_video'),
        }])]
    for name, output in (('local', '/odom'), ('global', '/odometry/global')):
        nodes.append(Node(
            package='robot_localization', executable='ekf_node', name=f'ekf_{name}_filter',
            output='screen',
            parameters=[os.path.join(config, f'ekf_{name}.yaml'), use_sim_time],
            remappings=[('odometry/filtered', output)],
            condition=IfCondition(EqualsSubstitution(mode, 'slam'))))

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, default, text in NODE_ARGUMENTS),
        DeclareLaunchArgument(
            'localization_mode', default_value='ground_truth',
            choices=['ground_truth', 'slam', 'offline_video']),
        *nodes,
    ])
