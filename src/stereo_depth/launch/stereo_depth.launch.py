"""Simulated ZED depth source, an optional second backend, and scoring.

The main node (``backend``) publishes the canonical /depth/image_raw,
/depth/confidence and /depth/camera_info consumed downstream. With
``compare_backend`` set, a second node publishes the other backend under
/stereo_depth/<backend>/ for side-by-side scoring only (nothing downstream
reads it). ``evaluate`` scores everything published against the Gazebo
ground truth per range bin and checks each backend against its own limits in
``config/thresholds.json``.

String sentinels stand in for "unset" because ros2 launch rejects empty
argument values: compare_backend:=none, summary_path:=none.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BACKENDS = ('gt_noise', 'sgbm')


def _nodes(context):
    get = lambda name: LaunchConfiguration(name).perform(context).strip()  # noqa: E731
    backend = get('backend')
    compare = get('compare_backend')
    if backend not in BACKENDS:
        raise ValueError(f'backend must be one of {BACKENDS}')
    if compare not in BACKENDS + ('none',):
        raise ValueError(f"compare_backend must be one of {BACKENDS} or 'none'")
    common = {
        'use_sim_time': get('use_sim_time').lower() == 'true',
        'publish_downscale': int(get('publish_downscale')),
        'target_fps': float(get('target_fps')),
        'seed': int(get('seed')),
    }
    nodes = [Node(
        package='stereo_depth', executable='stereo_depth', name='stereo_depth',
        output='screen', parameters=[dict(common, backend=backend)])]
    estimates, estimate_backends = ['/depth/image_raw'], [backend]
    if compare != 'none' and compare != backend:
        prefix = f'/stereo_depth/{compare}'
        nodes.append(Node(
            package='stereo_depth', executable='stereo_depth',
            name=f'stereo_depth_{compare}', output='screen',
            parameters=[dict(
                common, backend=compare,
                output_depth_topic=f'{prefix}/image_raw',
                output_confidence_topic=f'{prefix}/confidence',
                output_camera_info_topic=f'{prefix}/camera_info')]))
        estimates.append(f'{prefix}/image_raw')
        estimate_backends.append(compare)
    if get('evaluate').lower() == 'true':
        summary = get('summary_path')
        nodes.append(Node(
            package='stereo_depth', executable='depth_evaluation',
            name='depth_evaluation', output='screen',
            parameters=[{
                'use_sim_time': common['use_sim_time'],
                'reference_topic': get('reference_topic'),
                'estimate_topics': estimates,
                'estimate_backends': estimate_backends,
                'thresholds_path': os.path.join(
                    get_package_share_directory('stereo_depth'), 'config', 'thresholds.json'),
                'summary_path': '' if summary == 'none' else summary,
            }]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='gt_noise',
                              description='gt_noise | sgbm, publishes /depth/*'),
        DeclareLaunchArgument('compare_backend', default_value='none',
                              description="second backend for scoring only, or 'none'"),
        DeclareLaunchArgument('publish_downscale', default_value='2',
                              description='subsample depth + intrinsics by this factor '
                                          '(ZED wrapper pub_downscale_factor)'),
        DeclareLaunchArgument('target_fps', default_value='0.0',
                              description='max output rate, 0 = every frame'),
        DeclareLaunchArgument('seed', default_value='-1',
                              description='noise seed, -1 = nondeterministic'),
        DeclareLaunchArgument('evaluate', default_value='true',
                              description='score outputs against ground truth'),
        DeclareLaunchArgument('reference_topic', default_value='/stereo/depth_gt/image_raw'),
        DeclareLaunchArgument('summary_path', default_value='none',
                              description="JSON written on shutdown, or 'none'"),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_nodes),
    ])
