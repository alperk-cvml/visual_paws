# Visual Paws

A modular ROS 2 navigation stack for a 12-DOF quadruped that sees primarily through cameras. It is built for real outdoor deployment on a Spot Micro-class robot. A stereo camera provides depth, a GPU elevation map turns it into terrain, and Nav2 + MPPI plan over a traversability costmap. ORB-SLAM3 stereo-inertial localization is planned. There is no LiDAR.

Built on ROS 2 Jazzy · Gazebo Harmonic · CycloneDDS · Docker · NVIDIA CUDA. Target hardware: NVIDIA Jetson Orin Nano / NX (JetPack 6.x).

![Robot walking through a scanned-world doorway while the elevation map builds live](https://github.com/alperk-cvml/visual_paws/releases/download/v0.3/first-walk-clip.gif)

*Gazebo stage generated from a phone-scanned room, leg-odometry localization, live elevation mapping (RViz, left) alongside the sim (right). Hosted as a [release asset](https://github.com/alperk-cvml/visual_paws/releases/tag/v0.3) rather than committed to the repo, to keep git history free of large binaries.*

## Status

**Phase 2: switching perception to stereo.**

| Stereo step | State |
|---|---|
| 1. Simulated ZED 2i rig in Gazebo (driver frame names, `/stereo/*` topics, 200 Hz camera IMU, textured benchmark world) | done |
| 2. `stereo_depth`: simulated ZED depth (ground truth + ZED-like error model, or OpenCV SGBM), scored per range bin against ground truth | done |
| Nav2 + MPPI driving the robot on the stereo sim | done |
| 3. ZED driver container (`zed_camera`) for the real camera | planned |
| 4. ORB-SLAM3 on stereo (RGBD first, then stereo-inertial) | planned |
| 5. Offline stereo bench from ZED SVO2 recordings; fit the sim error model to real data | planned |
| 6. Elevation mapping tuned to stereo range and confidence | planned |

The earlier **monocular depth path** (Metric3D V2 and the scale-probe work) is **on hold**. Its modules still build and its profiles still run, see [Monocular profiles](#monocular-profiles-on-hold).

The ZED SDK cannot ingest Gazebo images. In simulation, depth therefore comes from ground truth passed through a ZED-like error model, and the SGBM backend gives a pessimistic bound. Real ZED depth should fall between the two.

## Getting Started

### Prerequisites

- **Docker & Docker Compose** (v2.20+, for `include` support)
- **NVIDIA Container Toolkit** (GPU containers and GPU rendering in Gazebo)
- **tmux** (one terminal session per container)
- **The elevation mapping sources**, a git submodule: clone with `--recurse-submodules`, or run `git submodule update --init` in an existing clone
- **Host network buffers for CycloneDDS.** Images and point clouds are large UDP payloads, and with the kernel's default socket buffers and IP fragment limits they get dropped. Run this once per boot (it uses `sudo`, and `sysctl -w` doesn't survive a reboot):
  ```bash
  ./network_buffer_setup.sh
  ```
  It raises the socket send/receive buffer limits (`net.core.{r,w}mem_{max,default}`) to 2 GiB and the IP fragmentation thresholds (`net.ipv4.ipfrag_{high,low}_thresh`) to 128 MiB.

### 1. X11 authorization (GUIs)

To let containers open Gazebo, RViz and the ORB-SLAM3 viewer:

```bash
xhost +local:docker
XAUTH=/tmp/.docker.xauth
touch $XAUTH
xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f $XAUTH nmerge -
```

### 2. Run the stereo simulation

```bash
docker compose --env-file stereo-sim.env \
  -f docker-compose-stereo-sim.yaml up -d --build
tmux attach -t quadruped_test_controller   # W/A/S/D move/strafe, Q/E rotate, ESC quit
```

This starts Gazebo with the simulated ZED 2i on the textured `v0_geometry` benchmark, plus the gait controller, keyboard teleop, leg odometry, RViz and the depth path. Localization is leg-kinematics odometry: `quadruped_leg_odometry` owns `odom→base_link` and publishes `/odom_lko`, while Gazebo publishes only a static `map→odom` and `/odom_ground_truth` for comparison (`LOCALIZATION_MODE=lko`).

```
/stereo/depth_gt/image_raw ─→ stereo_depth ─→ /depth/{image_raw,confidence,camera_info}
                               (ZED-like error model)
/depth/image_raw ─→ depth_image_proc ─→ /depth/points ─→ elevation_mapping_cupy
```

Useful switches in `stereo-sim.env`:

| Variable | Default | Effect |
|---|---|---|
| `STEREO_DEPTH_BACKEND` | `gt_noise` | Depth source, which feeds the elevation map: `gt_noise` (GT + error model) or `sgbm` (OpenCV matcher on the rendered pair; use the `sgbm-stress.env` overlay) |
| `STEREO_DEPTH_COMPARE_BACKEND` | `none` | Score a second backend side by side under `/stereo_depth/<backend>/`; it never reaches the map |
| `STEREO_DEPTH_EVALUATE` | `false` | Per-range-bin error table every 10 s, checked against the backend's own limits; JSON written to `build/stereo_depth/evaluation.json` on `docker compose stop` |
| `STEREO_DEPTH_PUBLISH_DOWNSCALE` | `2` | 1280×720 → 640×360 depth, like the ZED wrapper's downscale factor |
| `LOCALIZATION_MODE` | `lko` | `lko`: leg odometry owns `odom→base_link`. Set `ground_truth` (and `LKO_PUBLISH_TF=false`) for drift-free Gazebo poses |

See [`src/stereo_depth/README.md`](src/stereo_depth/README.md) for the error model and measured results.

### 3. Autonomous navigation (Nav2 + MPPI)

```bash
docker compose --env-file stereo-sim.env \
  -f docker-compose-stereo-sim-nav.yaml up -d --build
```

This is the same stack plus `nav2_mppi_navigation`. Nav2 reads the graded traversability grid that elevation mapping publishes on `/occupancy_grid` and sends `/cmd_vel` to the gait controller. Send goals from RViz with **Nav2 Goal**. Don't drive with the keyboard while Nav2 is driving, because both publish `/cmd_vel`. See [`documentation/mppi_controller.md`](documentation/mppi_controller.md).

The full stack is slow on a desktop: Gazebo ran at about 0.2× real time with everything running (measured 2026-12-14). The likely cost is physics on the 131k-triangle terrain mesh, not rendering.

### 4. Walk a scanned environment

A phone scan of a real home or office can replace the benchmark world. Copy the scan, a binary PLY triangle mesh in metres, to `scans/house.ply`. `scans/` is gitignored, because scans of homes are private. Then add the `scan-world.env` overlay to either stereo profile:

```bash
docker compose --env-file stereo-sim.env --env-file scan-world.env \
  -f docker-compose-stereo-sim.yaml up -d --build
```

On first launch `scan_world.launch.py` turns the scan into a world under `scans/worlds/house/`. This takes about 1.5 min for a 1M-triangle scan, and later launches reuse it until the scan or its options change. The conversion does this:

- Rotates the scan to z-up and aligns its walls with x and y.
- Removes small floating fragments.
- Levels the floor that scan drift left uneven, so a 10 cm drift step becomes flat floor.
- Bakes the vertex colours into materials, and fills uncoloured patches with procedural texture so stereo has something to match.
- Builds a flat ground plane plus a decimated collision mesh for physics.
- Picks a spawn point with the most free floor around it.

Open `scans/worlds/house/preview.png` and `manifest.json` after the first run. The manifest's `low_bumps` lists isolated 3–15 cm geometry on the floor, which the gait cannot step over (it lifts its feet 20 mm). Some of these are drift artifacts; others are real objects. To press one flat, add its box to `scans/house.yaml`, next to the scan:

```yaml
flatten_regions:
  - [-1.61, -4.13, -1.05, -3.57]   # [x0, y0, x1, y1] in the generated world
```

The same options work offline with `src/quadruped_gazebo/scripts/generate_scan_world.py` (`--help` lists them). Phone scans rarely capture the ceiling, so the sky shows through it and through other unscanned holes.

### 5. Monitor and interact (tmux)

`tmux-attach.sh` opens one tmux session per running container:

```bash
./tmux-attach.sh            # create sessions and attach to quadruped_gazebo
./tmux-attach.sh --detach   # create sessions without attaching
tmux ls                     # list sessions
tmux attach -t <container>  # e.g. stereo_depth, elevation_mapping_cupy
```

Detach with `Ctrl+b, d`.

## Profiles

Each entry point pairs a compose file with an env file. The env file is the single source of truth for that profile's topic names, frame IDs and mode switches.

| Compose file | Env file | Purpose |
|---|---|---|
| `docker-compose-stereo-sim.yaml` | `stereo-sim.env` | ZED 2i sim rig → simulated ZED depth → elevation map |
| `docker-compose-stereo-sim-nav.yaml` | `stereo-sim.env` | The above plus Nav2 + MPPI |
| either stereo compose file | `stereo-sim.env` + `sgbm-stress.env` | Stress run: SGBM depth feeds the elevation map instead of `gt_noise` |
| either stereo compose file | `stereo-sim.env` + `scan-world.env` | The same stacks in a world generated from a scanned mesh (`scans/`, gitignored) |
| `docker-compose-simulation-benchmark.yaml` | `simulation-benchmark.env` | Deterministic `v0_geometry` world with the mono rig and Gazebo GT depth |
| `docker-compose.yaml` | none (or `offline-video.env`) | Root stack with Gazebo defaults (mono rig; also runs `monocular_depth`) |
| `docker-compose-camera-pipeline.yaml` | `offline-video.env` | Monocular, on hold: recorded video → depth → SLAM → elevation map, no Gazebo |
| `docker-compose-depth-comparison.yaml` | `depth-comparison.env` | Monocular, on hold: Gazebo GT vs. monocular depth models |
| `docker-compose-depth-scale-probe.yaml` | `depth-scale-probe.env` | Monocular, on hold: ground-plane depth-scale probe |
| `docker-compose-odometry-scale-probe.yaml` | `odometry-scale-probe.env` | Monocular, on hold: odometry-based depth-scale probe |

The root `docker-compose.yaml` keeps the mono rig as its default. It also runs `monocular_depth` on `/depth/image_raw`, and only one node may publish that topic, so never combine `monocular_depth` with a stereo depth source.

Benchmark worlds are seeded. `SIM_BENCHMARK_SEED=config` uses the scenario YAML's seed (`42`). Pass an integer to generate a different, reproducible world:

```bash
SIM_BENCHMARK_SEED=43 docker compose --env-file stereo-sim.env \
  -f docker-compose-stereo-sim.yaml up -d
```

See [`documentation/simulation_benchmark.md`](documentation/simulation_benchmark.md).

### Monocular profiles (on hold)

These belong to the paused monocular path. They are kept runnable, and the notes on where that work stopped are in [CLAUDE.md](CLAUDE.md#monocular-depth-scale-on-hold).

**Offline video** (recorded video → Metric3D V2 → ORB-SLAM3 → elevation map). Place the video at `videos/INPUT.MOV`, or set `VIDEO_PATH`. Set `FX`/`FY`/`CX`/`CY` in `offline-video.env` to the recording camera's calibration, because Metric3D derives metric scale from `fx`.
```bash
docker compose --env-file offline-video.env up -d --build
```

**Depth model comparison** (Gazebo GT vs. Depth Anything V2 VKITTI / Hypersim and Metric3D V2 on identical frames, published under `/depth_compare/<key>/`). See [`src/depth_comparison/README.md`](src/depth_comparison/README.md).
```bash
docker compose --env-file depth-comparison.env \
  -f docker-compose-depth-comparison.yaml up -d --build
```

**Depth-scale probes** estimate Metric3D's per-frame scale error, either from the ground plane ([doc](documentation/ground_plane_estimation.md)) or from motion against leg odometry ([doc](documentation/odometry_scale_estimation.md)):
```bash
docker compose --env-file depth-scale-probe.env \
  -f docker-compose-depth-scale-probe.yaml up -d --build
docker compose --env-file odometry-scale-probe.env \
  -f docker-compose-odometry-scale-probe.yaml up -d --build
```

## Architecture

```
Perception    ZED 2i (planned) / Gazebo GT + stereo_depth ─→ /depth/* ─→ depth_image_proc ─→ /depth/points
Mapping       elevation_mapping_cupy ─→ /elevation_map, /occupancy_grid (traversability)
Localization  leg odometry + ORB-SLAM3 + IMU ─→ robot_localization EKF ─→ /odom, map→odom
Planning      Nav2 (MPPI, Omni motion model) ─→ /cmd_vel
Locomotion    Bézier-swing trot / crawl with whole-body IK (Phase 3: RL policy)
```

Everything above `/odom` + the traversability costmap is vehicle-agnostic, so other platforms (Ackermann, tracked, USV) only need their own odometry source and drive controller.

For the full pipeline, TF tree, topic contracts and design principles, see [CLAUDE.md](CLAUDE.md) and [`documentation/architecture.md`](documentation/architecture.md).

### Containers

| Container | Role |
|---|---|
| `quadruped_gazebo` | Physics sim, robot spawn, sensors; `camera_rig:=mono\|stereo` |
| `stereo_depth` | Simulated ZED depth (`gt_noise` / `sgbm`) and per-range-bin depth evaluation |
| `depth_image_proc` | Depth image → `PointCloud2` |
| `elevation_mapping_cupy` | GPU elevation map and traversability grid |
| `nav2_mppi_navigation` | Nav2 + MPPI local planner |
| `quadruped_gait_controller` | Spot Micro Bézier-swing gait (trot / crawl) with whole-body IK |
| `quadruped_leg_odometry` | Leg kinematics + IMU odometry (`/odom_lko`) |
| `localization` | ORB-SLAM3 + `robot_localization` EKF |
| `quadruped_test_controller` | Keyboard teleop |
| `rviz` | RViz2 (`RVIZ_CONFIG` selects the mono or stereo layout) |
| `lidar_odometry` | KISS-ICP odometry from any point cloud |
| `monocular_depth` | Metric3D V2 depth (on hold) |
| `depth_comparison` | N monocular depth models on identical frames (on hold) |
| `video_camera_sim` | Recorded video as camera topics (on hold) |
| `ground_plane_estimation`, `odometry_scale_estimation`, `pointcloud_scale_correction` | Monocular depth-scale probes and correction (on hold) |

## Development

Compose files use `include:` to pull in each module's own `docker-compose.yaml` from `src/`, so a module can be worked on alone while the profiles orchestrate the whole stack. All containers use host networking and `ipc: host` for DDS discovery. Topic names and frame IDs are remappable through each module's compose variables.

Inside a container:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select <pkg>
source install/setup.bash
```

### Adding a module

1. Create `src/<module>/` with `package.xml`, `Dockerfile`, `docker-compose.yaml`, and `setup.py` or `CMakeLists.txt`.
2. End the Dockerfile with a non-root `USER` matching the host UID/GID. All modules build into the same bind-mounted workspace, so a root container breaks the others' builds. The block to copy is in [CLAUDE.md](CLAUDE.md#non-root-container-user-required).
3. Include the module in the root `docker-compose.yaml` and in any profile that needs it.
4. Add the container name to the `CONTAINERS` array in `tmux-attach.sh`.
5. Add a launch smoke test (node starts, required topics appear within 10 s).

Vendored code (`src/elevation_mapping_cupy_pkg/elevation_mapping_cupy/`, `src/localization/ORB_SLAM3/`) is not edited in place. Change its behaviour through parameters, wrapper nodes, or a documented patch file in a `patches/` directory.
