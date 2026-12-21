#!/usr/bin/env python3
"""Turn a scanned PLY mesh into a Gazebo world directory.

Example:
    generate_scan_world.py scans/house.ply scans/worlds/house

Writes world.sdf, the visual and collision meshes, a ground texture,
manifest.json (spawn pose, floor levelling and cleanup report, and
low_bumps: isolated 3-15 cm geometry the gait cannot step over, often scan
drift artifacts; press them flat with --flatten after checking them) and
preview.png (free floor in green, obstacles dark, low bumps orange, spawn
red).
Options for one scan can live next to it in <scan>.yaml (e.g.
scans/house.yaml with flatten_regions); flags given here override it.
The SDF holds absolute paths: generate where Gazebo will run (inside the
container), or let scan_world.launch.py do it.
"""

import argparse
import json

from quadruped_gazebo.scan_world import DEFAULT_OPTIONS, generate_scan_world


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    parser.add_argument("scan", help="binary PLY triangle mesh, metres")
    parser.add_argument("output_dir")
    parser.add_argument("--up-axis", choices=["y", "z"],
                        help=f"default: {DEFAULT_OPTIONS['up_axis']}")
    parser.add_argument("--no-align-walls", action="store_true",
                        help="keep the scan's yaw instead of aligning walls to x/y")
    parser.add_argument("--spawn", metavar="X,Y,YAW",
                        help="spawn pose override in the generated world")
    parser.add_argument("--flatten", metavar="X0,Y0,X1,Y1", action="append", default=[],
                        help="press geometry below 15 cm in this box onto the floor "
                             "(scan artifacts listed under low_bumps); repeatable")
    parser.add_argument("--uncolored-rgb", metavar="R,G,B",
                        help="vertex colour the scanner uses for 'no colour' (default: detect)")
    parser.add_argument("--collision-max-height", type=float,
                        help=f"default: {DEFAULT_OPTIONS['collision_max_height']} m")
    parser.add_argument("--collision-cell", type=float,
                        help=f"default: {DEFAULT_OPTIONS['collision_cell']} m")
    parser.add_argument("--palette-size", type=int,
                        help=f"default: {DEFAULT_OPTIONS['palette_size']}")
    parser.add_argument("--force", action="store_true", help="ignore the cached world")
    args = parser.parse_args()

    # Only flags actually given, so the scan's sidecar YAML is not masked.
    given = {
        "up_axis": args.up_axis,
        "collision_max_height": args.collision_max_height,
        "collision_cell": args.collision_cell,
        "palette_size": args.palette_size,
    }
    options = {key: value for key, value in given.items() if value is not None}
    if args.no_align_walls:
        options["align_walls"] = False
    if args.flatten:
        options["flatten_regions"] = [[float(v) for v in box.split(",")] for box in args.flatten]
    if args.spawn:
        options["spawn"] = [float(v) for v in args.spawn.split(",")]
    if args.uncolored_rgb:
        options["uncolored_rgb"] = [int(v) for v in args.uncolored_rgb.split(",")]
    result = generate_scan_world(args.scan, args.output_dir, options, args.force)
    manifest = json.loads(result["manifest"].read_text(encoding="utf-8"))
    print(json.dumps(
        {"world": str(result["world"]), "reused": result["reused"],
         "spawn": manifest["spawn"], "report": manifest["report"]},
        indent=2, sort_keys=True,
    ))


if __name__ == "__main__":
    main()
