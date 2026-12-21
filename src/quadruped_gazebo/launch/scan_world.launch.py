"""Launch the quadruped in a world generated from a scanned mesh (PLY).

Per-scan settings (flatten_regions, spawn, ...) can live next to the scan
in <scan>.yaml; launch arguments override them. The world is generated on
first launch (about a minute for a 1M-triangle
scan) and reused while the scan and options are unchanged. See
quadruped_gazebo/scan_world.py for what the conversion does.

Usage:
    ros2 launch quadruped_gazebo scan_world.launch.py \
        scan:=/work/ws/scans/house.ply camera_rig:=stereo
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

from quadruped_gazebo.scan_world import generate_scan_world


def _generate_and_include(context, package_share: Path):
    scan = Path(LaunchConfiguration("scan").perform(context))
    output_root = Path(LaunchConfiguration("output_dir").perform(context))
    # Only arguments actually set: the rest come from the scan's sidecar
    # YAML (<scan>.yaml, e.g. flatten_regions) or the defaults.
    options = {}
    up_axis = LaunchConfiguration("up_axis").perform(context).strip()
    if up_axis:
        options["up_axis"] = up_axis
    spawn_value = LaunchConfiguration("spawn").perform(context).strip()
    if spawn_value not in {"", "auto"}:
        options["spawn"] = [float(v) for v in spawn_value.split(",")]
    flatten = LaunchConfiguration("flatten").perform(context).strip()
    if flatten:
        options["flatten_regions"] = [
            [float(v) for v in box.split(",")] for box in flatten.split(";") if box.strip()
        ]
    force = LaunchConfiguration("regenerate").perform(context).lower() == "true"

    artifacts = generate_scan_world(scan, output_root / scan.stem, options, force)
    x, y, z = artifacts["spawn"]["position"]
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(package_share / "launch" / "gazebo.launch.py")),
        launch_arguments={
            "world": str(artifacts["world"]),
            "x_pose": str(x),
            "y_pose": str(y),
            "z_pose": str(z),
            "yaw_pose": str(artifacts["spawn"]["yaw"]),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "localization_mode": LaunchConfiguration("localization_mode"),
            "camera_mast_height": LaunchConfiguration("camera_mast_height"),
            "camera_rig": LaunchConfiguration("camera_rig"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )
    state = "Reusing" if artifacts["reused"] else "Generated"
    return [
        LogInfo(msg=f"{state} scan world {artifacts['world']} (spawn {x:.2f}, {y:.2f})"),
        include,
    ]


def generate_launch_description() -> LaunchDescription:
    package_share = Path(get_package_share_directory("quadruped_gazebo"))
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scan",
                default_value="/work/ws/scans/house.ply",
                description="Binary PLY triangle mesh of the environment (metres)",
            ),
            DeclareLaunchArgument(
                "output_dir",
                default_value="/work/ws/scans/worlds",
                description="Generated worlds go to <output_dir>/<scan name>/",
            ),
            DeclareLaunchArgument(
                "up_axis", default_value="", choices=["", "y", "z"],
                description="Axis the scan treats as up; empty: sidecar YAML or 'y'",
            ),
            DeclareLaunchArgument(
                "spawn", default_value="auto",
                description="'auto' (most free floor) or 'x,y,yaw' in the generated world",
            ),
            DeclareLaunchArgument(
                "flatten", default_value="",
                description=(
                    "Boxes 'x0,y0,x1,y1;...' pressed onto the floor (see "
                    "low_bumps in the world's manifest.json); empty: sidecar "
                    "YAML's flatten_regions"
                ),
            ),
            DeclareLaunchArgument(
                "regenerate", default_value="false",
                description="Regenerate even if the cached world matches",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "localization_mode", default_value="ground_truth",
                choices=["ground_truth", "lko", "slam"],
            ),
            DeclareLaunchArgument("camera_mast_height", default_value="0.0"),
            DeclareLaunchArgument(
                "camera_rig", default_value="stereo", choices=["mono", "stereo"]
            ),
            DeclareLaunchArgument("headless", default_value="false"),
            OpaqueFunction(function=_generate_and_include, args=[package_share]),
        ]
    )
