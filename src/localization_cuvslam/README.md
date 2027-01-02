# localization_cuvslam

A second localization backend: stereo visual odometry on [NVIDIA cuVSLAM](https://github.com/nvidia-isaac/cuVSLAM). It takes the place of the ORB-SLAM3 node of `src/localization` and publishes the same, so nothing downstream changes:

| Topic | Content |
|---|---|
| `/odom_slam` | `nav_msgs/Odometry`, `map` → `base_link`. The map starts at the first camera pose (x forward, y left, z up), level like `odom` ([below](#level-start)). No twist |
| TF `map` → `base_link` | Only with `localization_mode:=offline_video` |

Input: a rectified pair with equal stamps (`/stereo/{left,right}/image_rect`: mono8, or any colour `cv_bridge` can turn grey) and both `camera_info`. Intrinsics and baseline come from `P`; there is no settings file. The place of the camera on the robot comes from TF, through the `frame_id` of the left picture, which must be an optical frame.

Give it at least 10 pairs per second. At 5 Hz single poses go wrong by 25 to 30 cm in turns.

| Pictures, same 400 pairs | Error | Processor time | GPU memory |
|---|---|---|---|
| 1280x720 | 0.22 cm | 49 ms/s | 376 MB |
| 640x360 | 0.43 cm | 35 ms/s | 238 MB |

The node does not reduce pictures itself: that saved no processor time. The ZED wrapper can publish them smaller (`pub_resolution: CUSTOM`, `pub_downscale_factor: 2.0`).

The IMU is not used. In a simulated mine it made the path worse: drift over 10 m went from 0.2 % to 1.8 %.

## Which backend

| | `localization` (ORB-SLAM3) | `localization_cuvslam` |
|---|---|---|
| Runs on | CPU | NVIDIA GPU, very little CPU |
| Input | One camera, or one camera and a depth image | Stereo pair, no depth image needed |
| Loop closure | Yes | Not used here yet: cuVSLAM has it as a separate part, but on a 90 m round it cost more and the pose was no better |
| After a loss | New map, placed by the last pose and the local odometry since then | Goes on from the last good pose |
| Licence of the library | GPL-3.0 | NVIDIA Community License, NVIDIA hardware only |

Run one of them, never both: they publish the same topic.

## Level start

cuVSLAM starts the map along the camera, however the robot leans at that moment, and a leaning map tilts the flat ground ahead. At the first pose the node reads `odom -> base_link` for that picture and turns the map by its roll and pitch, so `map` is level like `odom`. Origin and heading stay those of the first picture. In `slam` mode it waits up to 0.5 s for that transform, once; without it, and in `offline_video` mode, the map starts along the camera. `map` starts only as level as `odom -> base_link` is at that picture.

## Lost tracking

- No pose is published while tracking is lost, and the node warns. (cuVSLAM itself reports only every other black picture as lost. For the rest it repeats the last pose with a covariance of zero, which the node counts as lost too.)
- Afterwards cuVSLAM goes on from the last good pose. What the robot did meanwhile is missing in every later pose, so the covariance stays larger from then on: by `(max_speed · time lost)²` for the position and `(max_turn_rate · time lost)²` for the heading.
- cuVSLAM does not notice when a single pose goes wrong. The node checks every step: one faster than `max_speed` or `max_turn_rate` is a jump. The node then warns and raises the covariance by the square of the step.
- One gap: while the pictures show nothing usable but are not black, cuVSLAM may hold the last pose without saying so, and neither a warning nor the covariance shows it. To cuVSLAM this looks the same as a robot that stands still; counting the landmarks it finds again could tell them apart in a later step.

A jump is published all the same, because its error stays in every later pose and holding one message back would only hide it. A warning, and a covariance that says "do not trust this", is what a filter can use.

The global EKF does use it (`odom1` in `ekf_global.yaml`). The larger the covariance, the more slowly it follows, but it gets there in the end: `/odom_slam` is its only independent position in the map. The same is true with ORB-SLAM3. With a made-up jump of 1 m in `/odom_slam`:

| Position variance after the jump | EKF followed after 1 s | after 5 s |
|---|---|---|
| 0.05 (normal) | 0.96 m | 1.00 m |
| 1.05 | 0.31 m | 0.95 m |
| 4.05 | 0.09 m | 0.68 m |

## Run

```bash
LOCALIZATION_MODE=slam docker compose -f src/localization_cuvslam/docker-compose.yaml up --build
```

Beside the stereo simulation, which has no other source of `/odom_slam`:

```bash
docker compose --env-file stereo-sim.env -f docker-compose-stereo-sim.yaml up -d --build
docker compose --env-file stereo-sim.env -f src/localization_cuvslam/docker-compose.yaml up -d --build
```

`LOCALIZATION_MODE` means what it means in `src/localization`: `ground_truth` (tracker only), `slam` (with the local and the global EKF, same settings files) or `offline_video`.

| Parameter | Default | |
|---|---|---|
| `max_speed` | 1.0 m/s | See above. Keep it well above what the robot reaches (0.3 m/s in the Nav2 settings) |
| `max_turn_rate` | 3.0 rad/s | The same for turns (the gait clamps at 1.2 rad/s, but the body shakes) |

Tests: `colcon test --packages-select localization_cuvslam`. `test_stereo_rules` needs neither a GPU nor cuVSLAM; `test_node_smoke` runs the real node and is skipped without a GPU.

The Dockerfile also has a part for the Jetson Orin (arm64, JetPack 6). It follows NVIDIA's package names and checksums, but it has not been built or run yet.

## Licence

This package is Apache-2.0. cuVSLAM and the CUDA libraries are not in this repository: the Dockerfile downloads them from NVIDIA, with fixed versions and, for cuVSLAM, a checksum. The [NVIDIA Community License](https://github.com/nvidia-isaac/cuVSLAM/blob/main/LICENSE) allows commercial use, on NVIDIA hardware only. Whoever passes a built image on must pass the licence on with it; it is in the image as `/opt/cuvslam/LICENSE`. Do not link cuVSLAM and ORB-SLAM3 (GPL-3.0) into one program.
