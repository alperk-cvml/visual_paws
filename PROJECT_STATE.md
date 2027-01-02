# Visual Paws — Project State Summary

**Snapshot date:** 2026-12-18  
**Branch / HEAD:** `main` @ `bff6040` (`Merge pull request #11 from alperk-cvml/stereo-setup`) + uncommitted scanned-world (`scan_world`) changes in working tree

---

## 1. Executive Summary

**Visual Paws** is a modular, Dockerized ROS 2 Jazzy navigation stack for a 12-DOF Spot Micro-class quadruped targeting outdoor deployment on an NVIDIA Jetson Orin Nano/NX with **camera-only perception** (no LiDAR).

**Current phase:** **Phase 2 — Perception pivoted to stereo (Stereolabs ZED 2i, 2.1 mm lens).**

- **What works end to end today (simulation):** Gazebo Harmonic with a simulated ZED 2i stereo rig → `stereo_depth` (ZED-like disparity error model or OpenCV SGBM) → `depth_image_proc` → GPU `elevation_mapping_cupy` (graded traversability occupancy grid) → Nav2 + MPPI autonomous navigation → Spot Micro Bézier-swing gait controller. Runs on both the deterministic procedural `v0_geometry` benchmark and (via uncommitted work in the working tree) real home/office environments imported from phone PLY scans.
- **What is on hold:** The earlier monocular perception track (Metric3D V2, multi-model `depth_comparison`, offline iPhone video replay, and kinetic scale probes via ground plane and KISS-ICP vs. leg odometry). All monocular packages remain in the repository and buildable, but are no longer the production depth path.
- **What is next:** Hardware ZED 2i driver container (`zed_camera`), ORB-SLAM3 stereo / stereo-inertial localization (and switching the local EKF from Gazebo ground truth to `/odom_lko`), SVO2 offline bench to fit the simulated depth error model to real camera data, and reconciling elevation-mapping grid/confidence settings.

---

## 2. Target Platform & Core Stack

| Dimension | Specification / Choice |
|---|---|
| **Robot** | 12-DOF Spot Micro-class quadruped (2.82 kg, 0.186 × 0.078 m hip pivots, 0.16 m stand height, 20 mm trot foot lift) |
| **Compute** | NVIDIA Jetson Orin Nano / NX (ARM64, JetPack 6.x, L4T r36.x) |
| **Primary sensor** | Stereolabs ZED 2i stereo camera (2.1 mm lens, 12 cm baseline, ~101°×69° FOV @ HD720, fx ≈ 528 px, 200 Hz onboard IMU, rated 0.3–20 m; useful 5 cm-grid mapping range ~3.5 m) |
| **Middleware & Sim** | ROS 2 Jazzy · Gazebo Harmonic · CycloneDDS (`rmw_cyclonedds_cpp`) · Docker Compose v2 (`include:` federation, host networking + `ipc: host`) |
| **Architecture principle** | Modular, vehicle-agnostic above `/odom` + traversability costmap; AI restricted to perception (if needed) and Phase 3 RL locomotion |

---

## 3. Development Phases & Stereo Roadmap

### Overall Phases

| Phase | Goal | Status |
|---|---|---|
| **Phase 1** | Sim baseline: Spot Micro Bézier gait, Gazebo ground-truth localization, elevation-map navigation | **Complete** |
| **Phase 2** | Real-world-ready perception (stereo depth), traversability routing, real localization (LKO + ORB-SLAM3 + EKF) | **In progress** |
| **Phase 3** | Perceptive locomotion on hardware via Isaac Lab RL policy exported to TensorRT (`quadruped_rl_controller`) | **Planned** (not started) |

### Active Stereo Pipeline Checklist

| Step | Scope | Status |
|---|---|---|
| **Step 0** | Architecture & docs pivoted to ZED 2i stereo; monocular path placed on hold | **Done** |
| **Step 1** | Simulated ZED 2i rig in Gazebo (`camera_rig:=stereo`), driver-matching TF frames, `/stereo/*` topics, 200 Hz camera IMU, procedural textures on `v0_geometry`, `GAIT_BODY_X=-0.011` CoM trim | **Done** |
| **Step 2** | `stereo_depth`: simulated ZED depth (`gt_noise` disparity error model + `sgbm` pessimistic bound) + per-range-bin `depth_evaluation`, wired into elevation mapping | **Done** |
| **Stereo Nav** | Nav2 + MPPI driving the quadruped on the stereo sim (`docker-compose-stereo-sim-nav.yaml`) with graded traversability costmap and active collision monitor | **Done** |
| **Scan World** | Phone-scan PLY → levelled Gazebo world (`scan_world.py`, `scan_world.launch.py`, `scan-world.env`) | **Implemented & validated** (uncommitted on `main`) |
| **Step 3** | `zed_camera` container (Jazzy + ZED SDK + `zed-ros2-wrapper`, USB passthrough, no TF published, remapped to canonical `/stereo/*` & `/depth/*`) | **Planned** |
| **Step 4** | Localization on stereo: ORB-SLAM3 RGBD first, then `STEREO` / `IMU_STEREO` in `orbslam3_rgbd_node`; switch local EKF to `/odom_lko` | **Planned** |
| **Step 5** | Offline stereo bench from ZED SVO2 recordings; fit `gt_noise` parameters (`σ_d`, correlation length, dropout) to real ZED data | **Planned** |
| **Step 6** | Elevation mapping tuned to stereo confidence/variance and ~3.5 m range; reconcile map size/resolution config | **Planned** |

---

## 4. Subsystem-by-Subsystem State

### 4.1 Simulation & Worlds (`src/quadruped_gazebo/`)
- **Robot model:** Spot Micro URDF (`urdf/quadruped.urdf.xacro`) with 12 `ros2_control` position joints, `camera_rig:=mono|stereo` switch, and unit-tested geometry consistency against `quadruped_kinematics` and stereo rig intrinsics/frames (`test_stereo_rig.py`).
- **Benchmark worlds:** Deterministic procedural `v0_geometry` outdoor benchmark (`benchmark_generator.py`, seed 42) with tileable procedural textures (`textures:=true` for stereo matching).
- **Scanned real-world environments (uncommitted):** `scan_world.py` / `scan_world.launch.py` / `scripts/generate_scan_world.py` converts binary PLY meshes (e.g. phone scans in gitignored `scans/`) into cached Gazebo OBJ worlds with per-chunk floor levelling, `z = 0` ground snapping, sRGB palette materials + procedural texture fill, flat floor + decimated obstacle collision mesh, and clearance-based auto-spawn. Validated 2026-12-15 on a 1.1M-triangle home scan (floor RMS reduced 61 → 6 mm; robot trotted cleanly at ≤ 2.5° roll/pitch).
- **Performance bottleneck:** GPU rendering works via GLX (`llvmpipe` override removed in `3745ea3`), but full stereo-sim + Nav2 runs at **~0.20× real time** (0.38× without RViz/Nav2/`stereo_depth`). GPU utilization is low (11–18%); Gazebo's main thread is CPU/physics-bound (~82% of one core) on the 131k-triangle benchmark collision mesh. Headless EGL still requires pointing `__EGL_VENDOR_LIBRARY_FILENAMES` at the snap-injected NVIDIA vendor JSON.

### 4.2 Stereo Perception (`src/stereo_depth/`)
- **Contract:** Publishes `/depth/image_raw` (`32FC1`, metres, `NaN` = unmeasured, `±inf` = out of range), `/depth/confidence` (ZED 1..100 scale, higher = less confident), and `/depth/camera_info` at 640×360 (`STEREO_DEPTH_PUBLISH_DOWNSCALE=2`).
- **Backends:**
  - `gt_noise` (default): Disparity-space noise (`σ_d = 0.25 px`, spatially correlated), occlusion, and disparity-jump edge dropout/noise (~30 ms/frame). Parameters are assumptions until SVO2 fitting (Step 5).
  - `sgbm`: OpenCV SGBM matcher on rendered stereo images (pessimistic bound; optional side-by-side scoring via `STEREO_DEPTH_COMPARE_BACKEND=sgbm`).
- **Evaluation (`depth_evaluation`):** Exact-stamp per-range-bin metrics (completeness, bias, MAE, RMSE, AbsRel). Headless check (2026-11-19): `gt_noise` RMSE tracks theoretical `σ_Z` (32 mm @ 2–3 m, 89 mm @ 3–5 m, bias ≤ 2 cm to 10 m, completeness ≥ 0.89 to 5 m); `sgbm` RMSE is 3–4× worse with +8 cm bias at 3–5 m.
- **Not yet built:** `src/zed_camera/` hardware driver container; surface normals (`/depth/surface_normals`).

### 4.3 Point Cloud & Mapping (`src/dept_image_proc/`, `src/elevation_mapping_cupy_pkg/`)
- `depth_image_proc` converts `/depth/image_raw` + `/depth/camera_info` → `/depth/points` in the source optical frame with original timestamps preserved.
- `elevation_mapping_cupy` (vendored ANYbotics upstream under `src/elevation_mapping_cupy_pkg/repo` + wrapper `simple_elevation_mapping_cupy`) builds GPU elevation, variance, and CNN traversability layers.
- **Map size:** `elevation_mapping.yaml` runs **`map_length: 8.0` m at `resolution: 0.05` m** (in `map` frame). The compose defaults `MAP_LENGTH_X/Y` and `MAP_RESOLUTION` are not read by the node. Open problem (2026-12-29): with `sgbm` depth, Nav2 around the easy passage timed out in 4 of 7 runs on this map, and in 1 of 3 on 8 m / 0.10 m, so cell size alone is not the cause (20 m maps passed 5 of 5; too few runs to rule out a map effect). SGBM height spikes become false lethal cells on open floor, and the global plan flips between routes (17-20 flips in the two recorded failures, 3-9 in the passes). Cutting depth off at 2.5 m did not remove the false cells.
- **Traversability grid:** `grid_map_visualization.yaml` publishes a graded `/occupancy_grid` from the CNN `traversability` layer with `data_min: 0.85` (≤ ~1.5 cm step free) and `data_max: 0.55` (≥ ~5 cm step or, on 5 cm cells, ~15° slope lethal; 10° was lethal on 10 cm cells), tuned to Spot Micro's 20 mm foot clearance. A dedicated `src/traversability_estimation/` package does **not** exist yet.
- Legacy package `src/elevation_mapping/` remains in `src/` (superseded by `elevation_mapping_cupy_pkg`).

### 4.4 Planning & Control (`src/nav2_mppi_navigation/`)
- Integrated and running on the stereo sim (`docker-compose-stereo-sim-nav.yaml`).
- **MPPI:** 1800 rollouts, 56 steps × 0.05 s (2.8 s horizon), `open_loop: true` (avoids lag-induced speed pinning), velocity/acceleration limits matched to the gait (`vx_max: 0.2`, `vx_min: -0.2`, `wz_max: 1.0`, `ax_max: 0.6`, `az_max: 2.5`), `odom_topic` and `pointcloud_topic` parameterized at launch.
- **Costmaps:** Local 4×4 m and global 15×15 m rolling windows at 0.05 m resolution, `trinary_costmap: false` (preserves graded traversability costs), footprint `0.40 × 0.30 m`, inflation radius `0.55 m`.
- **Collision monitor:** Active in command chain (`velocity_smoother → collision_monitor → /cmd_vel`) with a `0.46 × 0.36 m` stop box filtering the live depth point cloud (`z ∈ [-0.11, 0.5]` m in `base_link`).
- **Open items:** Motion model is still `DiffDrive` (`vy_max: 0.0`) rather than `Omni`; global planner is `NavfnPlanner` rather than `SmacPlannerLattice`; QGroundControl/MAVLink bridge is planned.

### 4.5 Kinematics & Locomotion (`src/quadruped_kinematics/`, `src/quadruped_gait_controller/`, `src/quadruped_test_controller/`)
- `quadruped_kinematics`: Pure-numpy Spot Micro geometry (`SPOT_MICRO`), closed-form leg IK/FK/Jacobian, whole-body IK, and `JOINT_ORDER` contract. Tested directly against `quadruped.urdf.xacro`.
- `quadruped_gait_controller`: 100 Hz Bézier-swing `trot` (0.4 s cycle, duty 0.60, 20 mm lift; default) and `walk` (1.4 s crawl, duty 0.75, 20 mm lift, CoM shift). Publishes joint commands only. `GAIT_BODY_X=-0.011` compensates for the 229 g ZED 2i on the head.
- `quadruped_test_controller`: Keyboard teleop (`W/A/S/D`, `Q/E`) in tmux.
- `src/mechdog_gazebo/` holds legacy URDF files.

### 4.6 Localization (`src/quadruped_leg_odometry/`, `src/localization/`)
- **Leg kinematics odometry (`quadruped_leg_odometry`):** Computes `/odom_lko` from `/joint_states` + IMU (kinematic stance detection + Jacobian foot velocity averaging, inflated covariances during low stance support). Implemented and unit-tested.
- **ORB-SLAM3 (`localization`):** C++ node currently supports `MONOCULAR` and `RGBD` modes; `STEREO` and `IMU_STEREO` are not yet implemented (Step 4).
- **Dual EKF (`robot_localization`):** Local EKF (50 Hz, `odom→base_link`) and Global EKF (30 Hz, `map→odom`) are configured, **but** `ekf_local.yaml` still fuses `/odom_ground_truth` (`/odom_lko` velocity-fusion block is ready but commented out). The stereo sim currently runs in `LOCALIZATION_MODE=ground_truth` (Gazebo GT odometry + static `map→odom`).

### 4.7 Paused Monocular Track (On Hold — Kept Buildable)
Kept runnable for reference and diagnostics; not part of the active stereo path:
- `src/monocular_depth/` — Metric3D V2 inference (~1.2–1.5 s/frame on RTX 2060; shares repo-root `compat/mmcv/` shim).
- `src/depth_comparison/` — Runs Gazebo GT, DA-V2 (VKITTI, Hypersim), and Metric3D-S on identical frames.
- `src/video_camera_sim/` — Replays recorded video files as ROS camera topics.
- `src/ground_plane_estimation/` — RANSAC ground-plane depth-scale probe (Alternative 1; also usable as a ~1.0 calibration sanity check on stereo depth).
- `src/lidar_odometry/` — KISS-ICP odometry from any `PointCloud2` (used in Alternative 2 and for multi-vehicle lidar support).
- `src/odometry_scale_estimation/` — Sliding-window chord-length scale probe comparing `/odom_lidar` vs. `/odom_lko` (Alternative 2).
- `src/pointcloud_scale_correction/` — Scalar/affine point-cloud scale correction with EMA/median smoothing and stale policies.

---

## 5. Launch Profiles

| Compose File | Env File(s) | Track | Purpose |
|---|---|---|---|
| `docker-compose-stereo-sim.yaml` | `stereo-sim.env` | **Active (Stereo)** | ZED 2i sim rig + `stereo_depth` + `depth_image_proc` + `elevation_mapping_cupy` + gait + teleop + RViz |
| `docker-compose-stereo-sim-nav.yaml` | `stereo-sim.env` | **Active (Stereo)** | Above + `nav2_mppi_navigation` |
| Either stereo compose file | `stereo-sim.env` + `scan-world.env` | **Active (Uncommitted)** | Stereo sim / nav inside a phone-scanned PLY world |
| `docker-compose-simulation-benchmark.yaml` | `simulation-benchmark.env` | Legacy sim | Deterministic `v0_geometry` world with mono rig and Gazebo GT depth |
| `docker-compose.yaml` | *(none)* | Root default | Mono rig + Gazebo + `monocular_depth` (cannot be combined with `stereo_depth` due to `/depth/image_raw` conflict) |
| `docker-compose-camera-pipeline.yaml` | `offline-video.env` | On hold (Mono) | Recorded video → Metric3D → ORB-SLAM3 → elevation map |
| `docker-compose-depth-comparison.yaml` | `depth-comparison.env` | On hold (Mono) | Side-by-side Gazebo GT vs. DA-V2 vs. Metric3D-S |
| `docker-compose-depth-scale-probe.yaml` | `depth-scale-probe.env` | On hold (Mono) | Ground-plane scale probe (Alternative 1) |
| `docker-compose-odometry-scale-probe.yaml` | `odometry-scale-probe.env` | On hold (Mono) | KISS-ICP vs. LKO scale probe (Alternative 2) |

---

## 6. Uncommitted Working Tree Changes

As of 2026-12-18, `main` has unstaged modifications and new files implementing the scanned-world feature (validated locally, not yet committed):

- **Modified:** `.gitignore`, `CLAUDE.md`, `README.md`, `src/quadruped_gazebo/CMakeLists.txt`, `src/quadruped_gazebo/package.xml`, `src/quadruped_gazebo/quadruped_gazebo/benchmark_generator.py`, `src/rviz/config/stereo.rviz`, `src/rviz/config/visual_paws.rviz`
- **Untracked:** `scan-world.env`, `src/quadruped_gazebo/launch/scan_world.launch.py`, `src/quadruped_gazebo/quadruped_gazebo/scan_world.py`, `src/quadruped_gazebo/scripts/generate_scan_world.py`, `src/quadruped_gazebo/test/test_scan_world.py`

---

## 7. Testing, Packaging & Repo Hygiene

- **Automated tests:** 25 test files across 11 packages (`quadruped_kinematics`, `quadruped_gait_controller`, `quadruped_leg_odometry`, `quadruped_gazebo`, `stereo_depth`, `monocular_depth`, `depth_comparison`, `ground_plane_estimation`, `lidar_odometry`, `odometry_scale_estimation`, `pointcloud_scale_correction`), separating pure-numpy unit tests from ROS node smoke tests.
- **CI:** No `.github/` workflow is configured yet — tests are run locally.
- **Container conventions:** Every Dockerfile must end with a non-root `USER` at host UID/GID (`1000:1000`) to avoid poisoning the shared `/work/ws/{build,install,log}` bind mount. Note that several newer dev/measurement containers currently use `osrf/ros:jazzy-desktop-full` rather than Jetson `dustynv/ros:jazzy-*-l4t-r36.4.0` images and will need ARM64/Jetson base verification before hardware deployment.
- **Vendored code boundaries:** Upstream `elevation_mapping_cupy` (`src/elevation_mapping_cupy_pkg/repo/`) and `ORB_SLAM3` (`src/localization/ORB_SLAM3/` if present) are treated as immutable third-party trees.

---

## 8. Open Decisions & Immediate Next Steps

1. **Commit or branch the `scan_world` work** currently sitting uncommitted on `main`.
2. **Stereo Step 3 (`zed_camera`):** Build and pin the ZED SDK + `zed-ros2-wrapper` container for ROS 2 Jazzy / JetPack 6; update sim rig intrinsics and IMU extrinsics once hardware calibration is read.
3. **Stereo Step 4 (Localization):** Wire ORB-SLAM3 onto stereo topics (RGBD first, then `STEREO` / `IMU_STEREO`) and switch `ekf_local.yaml` from `/odom_ground_truth` to `/odom_lko`.
4. **Stereo Step 5 (Real-data calibration):** Record ZED SVO2 footage at robot height and fit `stereo_depth`'s `gt_noise` parameters to real residuals.
5. **Stereo Step 6 (Mapping & Traversability):** Fix Nav2 on the 8 m / 5 cm map with `sgbm` depth, feed stereo confidence into variance weighting, and decide whether to keep the CNN traversability layer or implement standalone `traversability_estimation`.
6. **Navigation & Sim tuning:** Switch MPPI from `DiffDrive` to `Omni` (`vy_max: 0.25`) if lateral stepping is desired; optionally decimate the 131k-triangle `v0_geometry` collision mesh to improve Gazebo RTF above 0.20×; decide when to drop `monocular_depth` from root `docker-compose.yaml` so stereo can become the default rig.
